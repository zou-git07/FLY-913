// Standalone offline verification & dry-run generator for PaceStep.h.
// Compiles against the exact same C++ header used by MotionEngine on NAO V6.
#include "Tools/Motion/PaceStep.h"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace
{
  using namespace PaceStep;

  SensorSnapshot nominalSnapshot(unsigned nowMs, const std::array<double, numActuators>& prevTarget,
                                 const std::array<double, numActuators>& actual)
  {
    SensorSnapshot s;
    s.nowMs = nowMs;
    s.standAllowed = true;
    s.sensorsFresh = true;
    s.actualRad = actual;
    s.previousTargetRad = prevTarget;
    s.temperatureC.fill(32);
    s.currentMa.fill(120);
    s.statusRegular.fill(1);
    s.fsrLeftKg = 0.04;
    s.fsrRightKg = 0.05;
    s.rollRad = 0.01;
    s.pitchRad = 0.02;
    s.gyroNormRadS = 0.01;
    return s;
  }

  bool assertCheck(bool cond, const std::string& msg)
  {
    if(!cond)
    {
      std::cerr << "[FAIL] " << msg << "\n";
      return false;
    }
    return true;
  }

  bool runFaultTests(const Config& cfg)
  {
    bool ok = true;
    const std::array<double, numActuators> standAngles = {
      0.0, 0.0, -0.05, 0.0, 0.0, 0.0, 0.0, -0.05, 0.0, 0.0, 0.0
    };

    auto makeReadyInStep = [&](Controller& ctrl, unsigned& nowMs, std::array<double, numActuators>& prevTarget)
    {
      ctrl = Controller{};
      ctrl.config = cfg;
      ctrl.limits = defaultJointLimits();
      nowMs = 1000;
      ctrl.refreshLease(nowMs);
      TrialRequest req;
      req.jointIndex = 3; // LKneePitch
      req.amplitudeIndex = 2; // 3.0 deg
      req.repeats = 1;
      req.autoRecover = true;
      prevTarget = standAngles;
      ok &= assertCheck(ctrl.startTrial(req, standAngles, 0.12, -0.12, nowMs), "startTrial for fault test");

      // Advance through initialization and baseline into positive_step frame 10.
      for(int k = 0; k < 2000; ++k)
      {
        nowMs += 12;
        ctrl.refreshLease(nowMs);
        auto snap = nominalSnapshot(nowMs, prevTarget, prevTarget);
        auto out = ctrl.update(snap);
        ok &= assertCheck(out.ownsRequest, "ownsRequest during setup");
        prevTarget = out.legTargetsRad;
        if(out.phase == positive_step && out.holdFrame >= 10)
          break;
      }
      ok &= assertCheck(ctrl.phase == positive_step, "reached positive_step before fault injection");
    };

    // 1. Watchdog timeout
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      makeReadyInStep(ctrl, nowMs, prev);
      nowMs += 12;
      ctrl.leaseTimeMs = nowMs - (cfg.safety.watchdogTimeoutMs + 10);
      auto out = ctrl.update(nominalSnapshot(nowMs, prev, prev));
      ok &= assertCheck(out.phase == aborted && out.reason == reasonWatchdogTimeout &&
                        (out.faultMask & faultWatchdog) != 0 && out.ownsRequest,
                        "fault test: watchdog timeout holds pose safely");
    }

    // 2. Frame gap > maxFrameGapMs
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      makeReadyInStep(ctrl, nowMs, prev);
      nowMs += cfg.safety.maxFrameGapMs + 15;
      ctrl.refreshLease(nowMs);
      auto out = ctrl.update(nominalSnapshot(nowMs, prev, prev));
      ok &= assertCheck(out.phase == aborted && (out.faultMask & faultFrameGap) != 0 && out.ownsRequest,
                        "fault test: frame gap");
    }

    // 3. Over-temperature
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      makeReadyInStep(ctrl, nowMs, prev);
      nowMs += 12;
      ctrl.refreshLease(nowMs);
      auto snap = nominalSnapshot(nowMs, prev, prev);
      snap.temperatureC[7] = cfg.safety.maxTemperatureC + 2;
      auto out = ctrl.update(snap);
      ok &= assertCheck(out.phase == aborted && (out.faultMask & faultTemp) != 0 && out.ownsRequest,
                        "fault test: joint over-temperature");
    }

    // 4. Over-current (signed negative current preserved!)
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      Config c = cfg;
      c.safety.maxCurrentMa = 1200;
      makeReadyInStep(ctrl, nowMs, prev);
      ctrl.config.safety.maxCurrentMa = c.safety.maxCurrentMa;
      nowMs += 12;
      ctrl.refreshLease(nowMs);
      auto snap = nominalSnapshot(nowMs, prev, prev);
      snap.currentMa[3] = -(c.safety.maxCurrentMa + 100);
      auto out = ctrl.update(snap);
      ok &= assertCheck(out.phase == aborted && (out.faultMask & faultCurrent) != 0 && out.ownsRequest,
                        "fault test: over-current (signed)");
    }

    // 5. Bad joint status
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      makeReadyInStep(ctrl, nowMs, prev);
      nowMs += 12;
      ctrl.refreshLease(nowMs);
      auto snap = nominalSnapshot(nowMs, prev, prev);
      snap.statusRegular[0] = 0;
      auto out = ctrl.update(snap);
      ok &= assertCheck(out.phase == aborted && (out.faultMask & faultStatus) != 0 && out.ownsRequest,
                        "fault test: joint status anomaly");
    }

    // 6. FSR ground contact anomaly
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      makeReadyInStep(ctrl, nowMs, prev);
      nowMs += 12;
      ctrl.refreshLease(nowMs);
      auto snap = nominalSnapshot(nowMs, prev, prev);
      snap.fsrLeftKg = cfg.safety.maxFsrKg + 0.1;
      auto out = ctrl.update(snap);
      ok &= assertCheck(out.phase == aborted && (out.faultMask & faultFsr) != 0 && out.ownsRequest,
                        "fault test: FSR contact");
    }

    // 7. Base sway (relative tilt + gyro)
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      makeReadyInStep(ctrl, nowMs, prev);
      ctrl.config.safety.maxRelTiltDeg = 1.0;
      ctrl.config.safety.maxGyroRadS = 0.15;
      nowMs += 12;
      ctrl.refreshLease(nowMs);
      auto snap = nominalSnapshot(nowMs, prev, prev);
      snap.pitchRad += (1.0 + 0.5) * std::numbers::pi / 180.;
      snap.gyroNormRadS = 0.15 + 0.1;
      auto out = ctrl.update(snap);
      ok &= assertCheck(out.phase == aborted && (out.faultMask & faultTilt) != 0 &&
                        (out.faultMask & faultGyro) != 0 && out.ownsRequest,
                        "fault test: base sway (tilt + gyro)");
    }

    // 8. Inactive joint tracking error
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      makeReadyInStep(ctrl, nowMs, prev);
      nowMs += 12;
      ctrl.refreshLease(nowMs);
      auto snap = nominalSnapshot(nowMs, prev, prev);
      snap.actualRad[1] = prev[1] + (cfg.safety.maxTrackingErrorDeg + 0.5) * std::numbers::pi / 180.;
      auto out = ctrl.update(snap);
      ok &= assertCheck(out.phase == aborted && (out.faultMask & faultTracking) != 0 && out.ownsRequest,
                        "fault test: inactive joint tracking error");
    }

    // 9. Active joint tracking error AFTER grace window
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      makeReadyInStep(ctrl, nowMs, prev);
      // Advance past grace window
      for(unsigned k = 0; k < cfg.safety.trackingGraceFrames + 2; ++k)
      {
        nowMs += 12;
        ctrl.refreshLease(nowMs);
        auto out = ctrl.update(nominalSnapshot(nowMs, prev, prev));
        prev = out.legTargetsRad;
      }
      nowMs += 12;
      ctrl.refreshLease(nowMs);
      auto snap = nominalSnapshot(nowMs, prev, prev);
      snap.actualRad[3] = prev[3] - (cfg.safety.maxTrackingErrorDeg + 0.3) * std::numbers::pi / 180.;
      auto out = ctrl.update(snap);
      ok &= assertCheck(out.phase == aborted && (out.faultMask & faultTracking) != 0 && out.ownsRequest,
                        "fault test: active joint post-grace tracking error");
    }

    // 10. Operator abort -> holds pose safely -> smooth recovery to initial stand -> finished
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      makeReadyInStep(ctrl, nowMs, prev);
      const auto heldBeforeAbort = prev;
      ctrl.requestAbort();
      nowMs += 12;
      ctrl.refreshLease(nowMs);
      auto out = ctrl.update(nominalSnapshot(nowMs, prev, prev));
      ok &= assertCheck(out.phase == aborted && out.reason == reasonOperatorAbort && out.ownsRequest &&
                        out.legTargetsRad == heldBeforeAbort,
                        "fault test: operator abort holds exact last target");
      ok &= assertCheck(ctrl.requestRecover(nowMs), "fault test: recover from aborted");
      for(int k = 0; k < 2000; ++k)
      {
        nowMs += 12;
        ctrl.refreshLease(nowMs);
        out = ctrl.update(nominalSnapshot(nowMs, prev, prev));
        prev = out.legTargetsRad;
        if(out.phase == finished)
          break;
      }
      ok &= assertCheck(ctrl.phase == finished, "fault test: smooth recovery reaches finished");
    }

    // 11. Out-of-limits target rejection at startTrial
    {
      Controller ctrl;
      ctrl.config = cfg;
      ctrl.limits = defaultJointLimits();
      ctrl.refreshLease(1000);
      TrialRequest bad;
      bad.jointIndex = 3; // LKneePitch q0=45.84 deg, max=121.04 deg
      bad.customAmplitudeDeg = 90.0; // 45.84 + 90 > 121.04!
      bad.repeats = 1;
      ok &= assertCheck(!ctrl.startTrial(bad, standAngles, 0.12, -0.12, 1000),
                        "fault test: out-of-limits trial rejected");
    }

    // 12. Ownership loss (FallDownState / standAllowed=false) yields control immediately
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      makeReadyInStep(ctrl, nowMs, prev);
      nowMs += 12;
      ctrl.refreshLease(nowMs);
      auto snap = nominalSnapshot(nowMs, prev, prev);
      snap.standAllowed = false;
      auto out = ctrl.update(snap);
      ok &= assertCheck(out.phase == aborted && out.reason == reasonOwnershipLost && !out.ownsRequest,
                        "fault test: ownership loss yields control to MotionEngine safety");
    }

    // 13. Mid-trial pause returns safely to q0 before entering rest
    {
      Controller ctrl;
      unsigned nowMs = 0;
      std::array<double, numActuators> prev{};
      makeReadyInStep(ctrl, nowMs, prev);
      ctrl.requestPause();
      bool sawReturn = false;
      for(int k = 0; k < 300; ++k)
      {
        nowMs += 12;
        ctrl.refreshLease(nowMs);
        auto out = ctrl.update(nominalSnapshot(nowMs, prev, prev));
        prev = out.legTargetsRad;
        if(out.phase == positive_return)
          sawReturn = true;
        if(out.phase == rest)
          break;
      }
      ok &= assertCheck(sawReturn && ctrl.phase == rest && prev == cfg.referenceAnglesRad,
                        "fault test: pause finishes return to q0 before rest");
    }

    return ok;
  }
}

int main(int argc, char** argv)
{
  std::string cfgPath = "Config/Scenarios/NaoRL/paceStep.cfg";
  std::string dryRunOutPath;
  for(int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if(arg == "--config" && i + 1 < argc)
      cfgPath = argv[++i];
    else if(arg == "--dry-run-jsonl" && i + 1 < argc)
      dryRunOutPath = argv[++i];
  }

  Config cfg;
  if(!loadConfigFile(cfgPath, cfg))
  {
    std::cerr << "[FAIL] Could not load config: " << cfgPath << "\n";
    return 1;
  }
  const auto limits = defaultJointLimits();
  if(!validateConfig(cfg, limits))
  {
    std::cerr << "[FAIL] Config validation failed (limits / ankle combined envelope).\n";
    return 1;
  }

  // Run all 13 fault-injection / safety / pause / recovery unit tests.
  if(!runFaultTests(cfg))
  {
    std::cerr << "[FAIL] One or more safety fault tests failed.\n";
    return 2;
  }
  std::cout << "[PASS] All 13 safety/fault/pause/recovery tests passed.\n";

  // Run full 11-joint batch dry-run in config joint_order, exporting synthetic raw frames if requested.
  std::ofstream outFile;
  if(!dryRunOutPath.empty())
  {
    outFile.open(dryRunOutPath, std::ios::trunc);
    if(!outFile.is_open())
    {
      std::cerr << "[FAIL] Could not open dry-run output: " << dryRunOutPath << "\n";
      return 3;
    }
  }

  Controller ctrl;
  ctrl.config = cfg;
  ctrl.limits = limits;

  const std::array<double, numActuators> standAngles = {
    0.0, 0.0, -0.053648, 0.0, 0.0, 0.0,
    0.0, -0.055266, 0.0, 0.0, 0.0
  };
  std::array<double, numActuators> prevTarget = standAngles;
  std::array<double, numActuators> simActual = standAngles;

  // Deterministic realistic 11/12/13 ms jitter pattern (no fake frame_id * 12ms!).
  constexpr std::array<int64_t, 10> dtPatternNs = {
    12016000, 11982000, 12041000, 11120000, 12895000,
    12008000, 12022000, 11991000, 12105000, 11970000
  };
  int64_t clockNs = 100000000000LL; // 100 s monotonic uptime
  unsigned frameId = 100;
  unsigned cmdSeq = 100;

  unsigned outwardCount = 0;
  unsigned returnCount = 0;
  unsigned lastStepId = 0;
  std::array<double, numActuators> lastStepTarget = cfg.referenceAnglesRad;
  bool trajectoryChecksOk = true;

  auto emitJsonLine = [&](const FrameOutput& out, int64_t recNs, int64_t sndBeginNs, int64_t sndEndNs,
                          const std::array<double, numActuators>& actualNow)
  {
    if(!outFile.is_open())
      return;
    outFile << std::setprecision(10)
            << "{\"frame_id\":" << frameId
            << ",\"sensor_frame_id\":" << frameId
            << ",\"command_id\":" << cmdSeq
            << ",\"sensor_receive_time_ns\":" << recNs
            << ",\"command_send_time_ns\":" << sndBeginNs
            << ",\"command_send_end_time_ns\":" << sndEndNs
            << ",\"trial_id\":" << out.trialId
            << ",\"step_id\":" << out.stepId
            << ",\"active_joint_index\":" << out.activeJointIndex
            << ",\"active_joint\":" << (out.activeJointIndex >= 0 ? ("\"" + std::string(jointNames[static_cast<std::size_t>(out.activeJointIndex)]) + "\"") : "null")
            << ",\"amplitude_deg\":" << out.amplitudeDeg
            << ",\"direction\":" << out.direction
            << ",\"repeat_id\":" << out.repeatId
            << ",\"phase\":\"" << phaseName(out.phase) << "\""
            << ",\"step_type\":\"" << stepTypeName(out.stepType) << "\""
            << ",\"hold_frame\":" << out.holdFrame
            << ",\"hold_target\":" << out.holdTarget
            << ",\"reason\":" << out.reason
            << ",\"fault_mask\":" << out.faultMask
            << ",\"q_reference\":[";
    for(std::size_t i = 0; i < numActuators; ++i)
      outFile << (i ? "," : "") << cfg.referenceAnglesRad[i];
    outFile << "],\"q_requested\":[";
    for(std::size_t i = 0; i < numActuators; ++i)
      outFile << (i ? "," : "") << out.legTargetsRad[i];
    outFile << "],\"q_target\":[";
    for(std::size_t i = 0; i < numActuators; ++i)
      outFile << (i ? "," : "") << out.legTargetsRad[i];
    outFile << "],\"q_actual\":[";
    for(std::size_t i = 0; i < numActuators; ++i)
      outFile << (i ? "," : "") << actualNow[i];
    outFile << "],\"stiffness\":[";
    for(std::size_t i = 0; i < numActuators; ++i)
      outFile << (i ? "," : "") << (cfg.legStiffnessPercent * 0.01);
    outFile << "],\"current\":[";
    for(std::size_t i = 0; i < numActuators; ++i)
      outFile << (i ? "," : "") << (i % 2 == 0 ? 0.064 : -0.048);
    outFile << "],\"temperature\":[";
    for(std::size_t i = 0; i < numActuators; ++i)
      outFile << (i ? "," : "") << 30;
    outFile << "],\"status\":[0,0,0,0,0,0,0,0,0,0,0]"
            << ",\"offsets\":[0,0,0,0,0,0,0,0,0,0,0]"
            << ",\"gyro\":[0.002,-0.003,0.001]"
            << ",\"acc\":[0.05,-0.02,-9.81]"
            << ",\"angle\":[0.01,0.02]"
            << ",\"fsr_left\":[0.01,0.01,0.01,0.01]"
            << ",\"fsr_right\":[0.01,0.01,0.01,0.01]"
            << ",\"battery_level\":0.92,\"battery_current_a\":-1.45,\"battery_temperature\":0.32,\"battery_charging\":false,\"cpu_temperature_c\":52.0"
            << ",\"fresh_feedback\":true,\"complete_send\":true,\"synthetic_dry_run\":true}\n";
  };

  for(std::size_t orderPos = 0; orderPos < cfg.jointOrder.size(); ++orderPos)
  {
    const int jIdx = cfg.jointOrder[orderPos];
    const bool isLast = (orderPos + 1 == cfg.jointOrder.size());
    const unsigned nowMs = static_cast<unsigned>(clockNs / 1000000LL);
    ctrl.refreshLease(nowMs);
    TrialRequest req;
    req.jointIndex = jIdx;
    req.amplitudeIndex = -1; // all configured amplitudes
    req.repeats = 0;         // config default (5)
    req.autoRecover = isLast;
    if(!assertCheck(ctrl.startTrial(req, prevTarget, 0.12, -0.12, nowMs),
                    std::string("startTrial for ") + jointNames[static_cast<std::size_t>(jIdx)]))
      return 4;

    while(true)
    {
      clockNs += dtPatternNs[frameId % dtPatternNs.size()];
      ++frameId;
      ++cmdSeq;
      const int64_t recNs = clockNs;
      const int64_t sndBeginNs = recNs + 880000; // +0.88 ms processing
      const int64_t sndEndNs = sndBeginNs + 35000; // +35 us send()
      const unsigned tMs = static_cast<unsigned>(recNs / 1000000LL);
      ctrl.refreshLease(tMs);

      // Causal plant: sensor measured BEFORE this frame's command tracks previous target with 1-step lag.
      const auto actualBeforeCmd = simActual;
      auto snap = nominalSnapshot(tMs, prevTarget, actualBeforeCmd);
      auto out = ctrl.update(snap);
      if(!assertCheck(out.ownsRequest && out.phase != aborted,
                      "unexpected abort during dry-run"))
        return 5;

      // Verify step invariants!
      if(out.phase == positive_step || out.phase == positive_return ||
         out.phase == negative_step || out.phase == negative_return)
      {
        // Inactive joints must strictly equal q0!
        for(std::size_t i = 0; i < numActuators; ++i)
        {
          if(static_cast<int>(i) != jIdx)
            trajectoryChecksOk &= assertCheck(out.legTargetsRad[i] == cfg.referenceAnglesRad[i],
                                              "inactive joint deviated from q0");
        }
        // Check step transition count & forbid direct +A <-> -A jump!
        if(out.stepId != lastStepId)
        {
          if(out.stepType == outward)
            ++outwardCount;
          else if(out.stepType == returnStep)
            ++returnCount;

          const double qPrev = lastStepTarget[static_cast<std::size_t>(jIdx)];
          const double qNow = out.legTargetsRad[static_cast<std::size_t>(jIdx)];
          const double q0 = cfg.referenceAnglesRad[static_cast<std::size_t>(jIdx)];
          // Either qPrev == q0 (outward) OR qNow == q0 (return); never direct +A <-> -A!
          trajectoryChecksOk &= assertCheck(
            (std::abs(qPrev - q0) < 1e-12 && std::abs(qNow - q0) > 1e-6) ||
            (std::abs(qPrev - q0) > 1e-6 && std::abs(qNow - q0) < 1e-12),
            "forbidden direct +A <-> -A jump or zero-delta step detected");

          lastStepId = out.stepId;
          lastStepTarget = out.legTargetsRad;
        }
      }
      else
      {
        lastStepTarget = out.legTargetsRad;
      }

      emitJsonLine(out, recNs, sndBeginNs, sndEndNs, actualBeforeCmd);

      // Simple first-order plant lag solely to keep synthetic sensor plausible during dry-run.
      for(std::size_t i = 0; i < numActuators; ++i)
        simActual[i] = 0.65 * simActual[i] + 0.35 * out.legTargetsRad[i];
      prevTarget = out.legTargetsRad;

      if(!isLast && out.phase == rest)
        break;
      if(isLast && out.phase == finished)
        break;
    }
  }

  trajectoryChecksOk &= assertCheck(outwardCount == 330, "expected 330 outward steps");
  trajectoryChecksOk &= assertCheck(returnCount == 330, "expected 330 return steps");
  if(!trajectoryChecksOk)
  {
    std::cerr << "[FAIL] Dry-run trajectory invariants failed.\n";
    return 6;
  }

  std::cout << "[PASS] Full 11-joint dry-run passed: outward=" << outwardCount
            << ", return=" << returnCount << ", total_steps=" << (outwardCount + returnCount)
            << ", total_frames=" << (frameId - 100) << "\n";
  return 0;
}
