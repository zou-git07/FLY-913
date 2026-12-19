#!/usr/bin/env bash
# Deploy & operate the independent NAO V6 Step Response mode on fly16 (10.0.70.16).
# Does NOT run automatically; invoke `deploy` only after operator confirms robot safety.
set -euo pipefail

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
robot=10.0.70.16
controller="$repo/Util/Pace/step_control.py"
action=${1:-status}
shift || true

case "$action" in
  deploy)
    /usr/bin/python3 "$controller" sync_config
    cmake --build "$repo/Build/Linux/CMake/Develop" --target Nao
    ssh_dir=$(mktemp -d /tmp/fly16-step.XXXXXX)
    trap 'rm -f -- "$ssh_dir/known_hosts" "$ssh_dir/key"; rmdir -- "$ssh_dir"' EXIT
    ssh-keyscan -T 5 -t ed25519 "$robot" > "$ssh_dir/known_hosts" 2>/dev/null
    fingerprint=$(ssh-keygen -lf "$ssh_dir/known_hosts" | awk '{print $2}')
    if [[ "$fingerprint" != SHA256:5ONETpE921HrzX/66anbcYLTrI6bl0DeNippVRm35fg ]]; then
      printf 'fly16 的 SSH 指纹与已确认记录不符，部署已停止。\n' >&2
      exit 1
    fi
    install -m 600 "$repo/Install/Keys/id_rsa_nao" "$ssh_dir/key"
    ssh_options=(-o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=yes
                 -o "UserKnownHostsFile=$ssh_dir/known_hosts" -o IdentitiesOnly=yes -i "$ssh_dir/key")
    remote="nao@$robot"
    stage=$(ssh "${ssh_options[@]}" "$remote" 'mktemp -d /home/nao/.pace-step-deploy.XXXXXX')
    scp -O "${ssh_options[@]}" -r "$repo/Build/Linux/Nao/Develop/bhuman" \
      "$repo/Config/Scenarios/NaoRL" "$remote:$stage/"
    ssh "${ssh_options[@]}" "$remote" "sh -se -- '$stage'" <<'REMOTE'
stage=$1
config="$HOME/Config"
test -x "$stage/bhuman"
test -f "$stage/NaoRL/threads.cfg"
test -f "$stage/NaoRL/paceStep.cfg"
test -f "$config/settings.cfg"
install -m 755 "$stage/bhuman" "$config/.bhuman.pace-step-new"
mkdir -p "$config/Scenarios/NaoRL"
cp -a "$stage/NaoRL/." "$config/Scenarios/NaoRL/"
sed -i 's/^scenario =.*/scenario = NaoRL;/' "$config/settings.cfg"
drop_in="$HOME/.config/systemd/user/bhuman.service.d"
mkdir -p "$drop_in"
cat > "$drop_in/90-pace-formal-sequence.conf" <<CONFIG
[Service]
Environment=BH_NAORL_PACE_LOG=1
Environment=BH_NAORL_PACE_STEP=1
UnsetEnvironment=BH_NAORL_PACE_FORMAL BH_NAORL_PACE_FORMAL_SEQUENCE BH_NAORL_PACE_LEG_SEQUENCE BH_NAORL_PACE_LEFT_KNEE BH_NAORL_PACE_PHASE_SCHEME
CONFIG
systemctl --user daemon-reload
systemctl --user stop bhuman.service
mv -f "$config/.bhuman.pace-step-new" "$config/bhuman"
systemctl --user start bhuman.service
systemctl --user is-active bhuman.service
"$HOME/bin/setvolume" 30
rm -rf -- "$stage"
REMOTE
    ;;
  dry_run|sync_config|reload_config|status|abort|pause|recover|single_step|single_amplitude|single_joint|batch|resume|export)
    exec /usr/bin/python3 "$controller" "$action" "$@"
    ;;
  *)
    printf '用法：%s [deploy|dry_run|sync_config|status|single_step|single_amplitude|single_joint|batch|resume|pause|recover|abort|export]\n' "$0" >&2
    exit 2
    ;;
esac
