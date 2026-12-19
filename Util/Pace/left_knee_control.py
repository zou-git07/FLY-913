"""Operate the armed NaoRL left-knee or leg sequence through B-Human Debug."""
import argparse
import re
import socket
import struct
import threading
import time


PREFIX = "module:MotionEngine:pace"
STATUS = re.compile(rb"PACE_LEFT_KNEE\s+(\d+)\s+(\d+)\s+([01])(?:\s+(-?\d+)\s+([01])(?:\s+([01]))?)?")
MAX_PACKET = 16 * 1024 * 1024


def exact(connection, count):
    data = bytearray()
    while len(data) < count:
        piece = connection.recv(count - len(data))
        if not piece:
            raise ConnectionError("B-Human closed the debug connection")
        data.extend(piece)
    return bytes(data)


def packet(connection):
    count, = struct.unpack("<I", exact(connection, 4))
    if count > MAX_PACKET:
        raise ValueError("Invalid B-Human Debug packet size")
    return exact(connection, count) if count else b""


def messages(queue):
    if len(queue) < 8:
        return
    used, high = struct.unpack_from("<II", queue)
    if used != len(queue) - 8 or high >> 28:
        raise ValueError("Invalid B-Human Debug queue")
    index = 8
    while index + 4 <= len(queue):
        word, = struct.unpack_from("<I", queue, index)
        end = index + 4 + (word >> 8)
        if end > len(queue):
            raise ValueError("Incomplete B-Human Debug message")
        yield word & 0xff, queue[index + 4:end]
        index = end
    if index != len(queue):
        raise ValueError("Trailing partial B-Human Debug header")


def send(connection, entries):
    payload = b"".join(struct.pack("<I", (len(data) << 8) | ident) + data
                       for ident, data in entries)
    connection.sendall(struct.pack("<III", len(payload) + 8, len(payload), 0) + payload)


def text(value):
    data = value.encode("ascii")
    return struct.pack("<I", len(data)) + data


def request(connection, base, *commands):
    entries = []
    for command in commands:
        entries.extend(((base + 16, text("Motion")),
                        (base + 6, text(PREFIX + command) + b"\x01")))
    send(connection, entries)


def handshake(connection):
    send(connection, [(0, b"")])
    until = time.monotonic() + 2.
    while time.monotonic() < until:
        for ident, data in messages(packet(connection)):
            if ident == 0 and len(data) == 1:
                return data[0]
        connection.sendall(b"\x00" * 4)
    raise TimeoutError("B-Human Debug did not report its message ID offset")


def read_status(connection, base, *commands, send_lock=None):
    def send_status():
        request(connection, base, *commands, "LeftKneeStatus")

    if send_lock is None:
        send_status()
    else:
        with send_lock:
            send_status()
    until = time.monotonic() + 2.
    while time.monotonic() < until:
        for ident, data in messages(packet(connection)):
            if ident == base + 15:
                status = STATUS.search(data.replace(b'"', b''))
                if status:
                    return tuple(int(value) for value in status.groups() if value is not None)
        if send_lock is None:
            connection.sendall(b"\x00" * 4)
        else:
            with send_lock:
                connection.sendall(b"\x00" * 4)
    raise TimeoutError("The armed Motion module did not respond")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host")
    parser.add_argument("action", choices=("status", "start", "abort"))
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--sequence", action="store_true", help="Require the 11-joint sequential mode")
    modes.add_argument("--formal", action="store_true", help="Require the simultaneous formal mode")
    modes.add_argument("--formal-sequence", action="store_true", help="Require formal sweeps one joint at a time")
    args = parser.parse_args()
    try:
        with socket.create_connection((args.host, 9999), timeout=2.) as connection:
            connection.settimeout(2.)
            base = handshake(connection)
            if args.action == "abort":
                request(connection, base, "AbortLeftKnee")
                print("Abort sent. Verify Motion state in the logger.")
                return
            status = read_status(connection, base)
            state, reason, stand = status[:3]
            remote_sequence = len(status) >= 5 and status[4] == 1
            remote_formal = len(status) == 6 and status[5] == 1
            print(f"state={state} reason={reason} stand={stand} sequence={int(remote_sequence)} "
                  f"formal={int(remote_formal)}", flush=True)
            if args.action == "status":
                return
            if ((args.sequence or args.formal_sequence) != remote_sequence or
                    (args.formal or args.formal_sequence) != remote_formal):
                parser.exit(2, "Requested mode differs from the armed robot mode.\n")
            if (state != 0 and (state, reason) != (10, 4)) or stand != 1:
                parser.exit(2, "Motion is neither idle nor retryable in an eligible stand phase.\n")
            stop_lease = threading.Event()
            send_lock = threading.Lock()

            def renew_lease():
                while not stop_lease.wait(.12):
                    try:
                        with send_lock:
                            request(connection, base, "LeftKneeKeepAlive")
                    except OSError:
                        return

            worker = threading.Thread(target=renew_lease, daemon=True)
            try:
                request(connection, base, "LeftKneeKeepAlive", "StartLeftKnee")
                worker.start()
                deadline = time.monotonic() + (465 if args.formal_sequence else
                                               440 if args.sequence else 85 if args.formal else 48)
                previous = None
                accepted = False
                started = time.monotonic()
                while time.monotonic() < deadline:
                    current = read_status(connection, base, send_lock=send_lock)
                    state, reason, stand = current[:3]
                    if current != previous:
                        joint = f" joint_index={current[3]}" if remote_sequence and len(current) >= 5 else ""
                        print(f"state={state} reason={reason} stand={stand}{joint}", flush=True)
                        previous = current
                    if state == 8:
                        return
                    if state in (9, 10) and (state, reason) != (10, 4):
                        parser.exit(2, f"Motion ended the trial with state={state} reason={reason}.\n")
                    if (state, reason) == (10, 4) and (time.monotonic() - started > 2. or accepted):
                        parser.exit(2, "Motion timed out waiting for a stable starting pose.\n")
                    accepted = accepted or state == 3
                    time.sleep(.12)
                raise TimeoutError("Trial did not finish before the host deadline")
            except (OSError, ValueError, KeyboardInterrupt):
                try:
                    with send_lock:
                        request(connection, base, "AbortLeftKnee")
                except OSError:
                    pass
                raise
            finally:
                stop_lease.set()
                if worker.ident is not None:
                    worker.join()
    except (OSError, ValueError, KeyboardInterrupt) as error:
        parser.exit(2, f"Trial controller stopped: {error}\n")


if __name__ == "__main__":
    main()
