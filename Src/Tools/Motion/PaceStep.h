#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

/**
 * Independent single-joint step-response state machine and safety validator.
 * Shared by MotionEngine (on NAO V6) and the offline dry-run / fault-injection test suite.
 *
 * Coordinate convention: B-Human joint-request radians.
 * HipYawPitch coupling: index 0 is LHipYawPitch; MotionEngine mirrors RHipYawPitch = LHipYawPitch,
 * and NaoProvider transmits only the single physical LoLA slot (index 7).
 */
namespace PaceStep
{
  constexpr std::size_t numActuators = 11;
  constexpr std::size_t maxAmplitudesPerJoint = 8;

  constexpr std::array<const char*, numActuators> jointNames = {
    "LHipYawPitch", "LHipRoll", "LHipPitch", "LKneePitch", "LAnklePitch", "LAnkleRoll",
    "RHipRoll", "RHipPitch", "RKneePitch", "RAnklePitch", "RAnkleRoll"
  };

  // LoLA wire slot indices (out of 25 NAO V6 LoLA joints) matching NaoProvider::jointMappings.
  constexpr std::array<int, numActuators> lolaJointIndices = {
    7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17
  };

  enum Phase : unsigned
  {
    idle = 0,
    initialization = 1,
    baseline = 2,
    positive_step = 3,
    positive_return = 4,
    negative_step = 5,
    negative_return = 6,
    rest = 7,
    recovery = 8,
    finished = 9,
    aborted = 10,
  };

  enum StepType : unsigned
  {
    hold = 0,
    outward = 1,
    returnStep = 2,
  };

  enum AbortReason : unsigned
  {
    reasonNone = 0,
    reasonOwnershipLost = 1,
    reasonOperatorAbort = 2,
    reasonInvalidConfig = 3,
    reasonSensorOrSafetyFault = 5,
    reasonWatchdogTimeout = 6,
  };

  enum FaultBit : unsigned
  {
    faultNone = 0,
    faultOwnership = 1u << 0,
    faultOperatorAbort = 1u << 1,
    faultWatchdog = 1u << 2,
    faultFrameGap = 1u << 3,
    faultLimit = 1u << 4,
    faultTemp = 1u << 5,
    faultCurrent = 1u << 6,
    faultStatus = 1u << 7,
    faultFsr = 1u << 8,
    faultTilt = 1u << 9,
    faultGyro = 1u << 10,
    faultTracking = 1u << 11,
    faultConfig = 1u << 12,
  };

  inline const char* phaseName(unsigned phase)
  {
    switch(phase)
    {
      case idle: return "idle";
      case initialization: return "initialization";
      case baseline: return "baseline";
      case positive_step: return "positive_step";
      case positive_return: return "positive_return";
      case negative_step: return "negative_step";
      case negative_return: return "negative_return";
      case rest: return "rest";
      case recovery: return "recovery";
      case finished: return "finished";
      case aborted: return "aborted";
      default: return "unknown";
    }
  }

  inline const char* stepTypeName(unsigned type)
  {
    switch(type)
    {
      case hold: return "hold";
      case outward: return "outward";
      case returnStep: return "return";
      default: return "unknown";
    }
  }

  inline double smooth(double t)
  {
    t = std::clamp(t, 0., 1.);
    return t * t * t * (10. + t * (-15. + 6. * t));
  }

  inline int findJointIndex(const std::string& name)
  {
    for(std::size_t i = 0; i < numActuators; ++i)
      if(name == jointNames[i])
        return static_cast<int>(i);
    return -1;
  }

  struct JointLimitRange
  {
    double minRad = 0.;
    double maxRad = 0.;

    bool isInside(double angleRad, double marginRad = 0.) const
    {
      return std::isfinite(angleRad) && angleRad >= minRad + marginRad && angleRad <= maxRad - marginRad;
    }
  };

  // Default NAO V6 B-Human joint limits (matching Config/Robots/Default/jointLimits.cfg).
  inline std::array<JointLimitRange, numActuators> defaultJointLimits()
  {
    constexpr double deg = std::numbers::pi / 180.;
    return {{
      {-65.62 * deg, 42.44 * deg},  // LHipYawPitch
      {-21.74 * deg, 45.29 * deg},  // LHipRoll
      {-93.00 * deg, 27.73 * deg},  // LHipPitch
      {-5.29 * deg, 121.04 * deg},  // LKneePitch
      {-68.15 * deg, 52.86 * deg},  // LAnklePitch
      {-22.79 * deg, 44.06 * deg},  // LAnkleRoll
      {-45.29 * deg, 21.74 * deg},  // RHipRoll
      {-93.00 * deg, 27.73 * deg},  // RHipPitch
      {-5.90 * deg, 121.47 * deg},  // RKneePitch
      {-67.97 * deg, 53.40 * deg},  // RAnklePitch
      {-44.06 * deg, 22.80 * deg},  // RAnkleRoll
    }};
  }

  /**
   * Conservative NAO V6 coupled ankle Pitch-Roll mechanical envelope check.
   * SoftBank NAO V6 restricts extreme AnkleRoll when AnklePitch approaches either end-stop
   * (plantarflexion < -45 deg or dorsiflexion > +30 deg).
   */
  inline bool isInsideAnkleCombinedLimit(bool isLeft, double pitchRad, double rollRad, double marginRad = 0.)
  {
    if(!std::isfinite(pitchRad) || !std::isfinite(rollRad))
      return false;
    constexpr double deg = std::numbers::pi / 180.;
    const double pDeg = pitchRad / deg;
    const double rDeg = (isLeft ? rollRad : -rollRad) / deg;
    const double mDeg = marginRad / deg;
    if(pDeg < -68.0 + mDeg || pDeg > 52.8 - mDeg)
      return false;
    double rMin = -22.79;
    double rMax = 44.06;
    if(pDeg < -45.0)
    {
      const double frac = std::clamp((-45.0 - pDeg) / 23.15, 0., 1.);
      rMin = -22.79 * (1. - 0.85 * frac);
      rMax = 44.06 * (1. - 0.85 * frac);
    }
    else if(pDeg > 30.0)
    {
      const double frac = std::clamp((pDeg - 30.0) / 22.86, 0., 1.);
      rMin = -22.79 * (1. - 0.70 * frac);
      rMax = 44.06 * (1. - 0.70 * frac);
    }
    return rDeg >= rMin + mDeg && rDeg <= rMax - mDeg;
  }

  struct SafetyConfig
  {
    unsigned watchdogTimeoutMs = 750;
    unsigned maxFrameGapMs = 50;
    double limitMarginDeg = 1.0;
    bool enableSensorChecks = true;
    int maxTemperatureC = 60;
    int maxCurrentMa = 1200; // Existing repo trial threshold; 0 disables current abort check.
    double maxFsrKg = 0.15;
    double maxAbsTiltDeg = 7.0;
    double maxRelTiltDeg = 1.0;
    double maxGyroRadS = 0.15;
    double maxTrackingErrorDeg = 2.0;
    unsigned trackingGraceFrames = 25;
  };

  struct Config
  {
    int legStiffnessPercent = 100;
    double armOutwardRad = 0.30;
    double armTransitionSeconds = 8.0;
    double legTransitionSeconds = 8.0;
    unsigned baselineFrames = 200; // >= 2.0 s at 12 ms nominal
    unsigned holdFrames = 84;      // ~1008 ms at 12 ms nominal
    unsigned postHoldFrames = 84;
    unsigned repeatsPerAmplitude = 5;

    // Fixed reference target q0 in B-Human joint-request radians (matches Chirp formal center).
    std::array<double, numActuators> referenceAnglesRad = {
      0.0, 0.31, -0.40, 0.80, -0.40, 0.0,
      -0.31, -0.40, 0.80, -0.40, 0.0
    };

    // Per-joint configured amplitudes in degrees.
    std::array<std::vector<double>, numActuators> amplitudesDeg = {{
      {1.0, 1.5, 2.0}, // LHipYawPitch
      {1.0, 1.5, 2.0}, // LHipRoll
      {1.0, 2.0, 3.0}, // LHipPitch
      {1.0, 2.0, 3.0}, // LKneePitch
      {1.0, 2.0, 3.0}, // LAnklePitch
      {1.0, 1.5, 2.0}, // LAnkleRoll
      {1.0, 1.5, 2.0}, // RHipRoll
      {1.0, 2.0, 3.0}, // RHipPitch
      {1.0, 2.0, 3.0}, // RKneePitch
      {1.0, 2.0, 3.0}, // RAnklePitch
      {1.0, 1.5, 2.0}, // RAnkleRoll
    }};

    // Batch joint execution order (indices into jointNames).
    std::vector<int> jointOrder = {0, 1, 6, 2, 7, 3, 8, 4, 9, 5, 10};

    SafetyConfig safety;
  };

  inline std::string trim(const std::string& s)
  {
    const auto begin = s.find_first_not_of(" \t\r\n");
    if(begin == std::string::npos)
      return "";
    const auto end = s.find_last_not_of(" \t\r\n");
    return s.substr(begin, end - begin + 1);
  }

  /**
   * Load key=value robot config file (Config/Scenarios/NaoRL/paceStep.cfg).
   * Lines starting with '#' are comments. Returns false if file cannot be opened or has invalid syntax.
   */
  inline bool loadConfigFile(const std::string& path, Config& out)
  {
    std::ifstream file(path);
    if(!file.is_open())
      return false;
    Config cfg = out;
    std::string line;
    while(std::getline(file, line))
    {
      const auto hash = line.find('#');
      if(hash != std::string::npos)
        line = line.substr(0, hash);
      line = trim(line);
      if(line.empty())
        continue;
      const auto eq = line.find('=');
      if(eq == std::string::npos)
        return false;
      const std::string key = trim(line.substr(0, eq));
      const std::string val = trim(line.substr(eq + 1));
      try
      {
        if(key == "leg_stiffness_percent") cfg.legStiffnessPercent = std::stoi(val);
        else if(key == "arm_outward_rad") cfg.armOutwardRad = std::stod(val);
        else if(key == "arm_transition_seconds") cfg.armTransitionSeconds = std::stod(val);
        else if(key == "leg_transition_seconds") cfg.legTransitionSeconds = std::stod(val);
        else if(key == "baseline_frames") cfg.baselineFrames = static_cast<unsigned>(std::stoul(val));
        else if(key == "hold_frames") cfg.holdFrames = static_cast<unsigned>(std::stoul(val));
        else if(key == "post_hold_frames") cfg.postHoldFrames = static_cast<unsigned>(std::stoul(val));
        else if(key == "repeats_per_amplitude") cfg.repeatsPerAmplitude = static_cast<unsigned>(std::stoul(val));
        else if(key == "watchdog_timeout_ms") cfg.safety.watchdogTimeoutMs = static_cast<unsigned>(std::stoul(val));
        else if(key == "max_frame_gap_ms") cfg.safety.maxFrameGapMs = static_cast<unsigned>(std::stoul(val));
        else if(key == "limit_margin_deg") cfg.safety.limitMarginDeg = std::stod(val);
        else if(key == "enable_sensor_checks") cfg.safety.enableSensorChecks = (val == "1" || val == "true");
        else if(key == "max_temperature_c") cfg.safety.maxTemperatureC = std::stoi(val);
        else if(key == "max_current_ma") cfg.safety.maxCurrentMa = std::stoi(val);
        else if(key == "max_fsr_kg") cfg.safety.maxFsrKg = std::stod(val);
        else if(key == "max_abs_tilt_deg") cfg.safety.maxAbsTiltDeg = std::stod(val);
        else if(key == "max_rel_tilt_deg") cfg.safety.maxRelTiltDeg = std::stod(val);
        else if(key == "max_gyro_rad_s") cfg.safety.maxGyroRadS = std::stod(val);
        else if(key == "max_tracking_error_deg") cfg.safety.maxTrackingErrorDeg = std::stod(val);
        else if(key == "tracking_grace_frames") cfg.safety.trackingGraceFrames = static_cast<unsigned>(std::stoul(val));
        else if(key == "joint_order")
        {
          cfg.jointOrder.clear();
          std::stringstream ss(val);
          std::string item;
          while(std::getline(ss, item, ','))
          {
            const int idx = findJointIndex(trim(item));
            if(idx < 0)
              return false;
            cfg.jointOrder.push_back(idx);
          }
        }
        else if(key.rfind("q0_rad.", 0) == 0)
        {
          const int idx = findJointIndex(key.substr(7));
          if(idx < 0)
            return false;
          cfg.referenceAnglesRad[static_cast<std::size_t>(idx)] = std::stod(val);
        }
        else if(key.rfind("amplitudes_deg.", 0) == 0)
        {
          const int idx = findJointIndex(key.substr(15));
          if(idx < 0)
            return false;
          std::vector<double> amps;
          std::stringstream ss(val);
          std::string item;
          while(std::getline(ss, item, ','))
          {
            const std::string t = trim(item);
            if(!t.empty())
              amps.push_back(std::stod(t));
          }
          if(amps.empty() || amps.size() > maxAmplitudesPerJoint)
            return false;
          cfg.amplitudesDeg[static_cast<std::size_t>(idx)] = std::move(amps);
        }
      }
      catch(...)
      {
        return false;
      }
    }
    out = std::move(cfg);
    return true;
  }

  inline bool validateConfig(const Config& cfg, const std::array<JointLimitRange, numActuators>& limits)
  {
    if(cfg.legStiffnessPercent <= 0 || cfg.legStiffnessPercent > 100)
      return false;
    if(cfg.holdFrames == 0 || cfg.baselineFrames == 0 || cfg.repeatsPerAmplitude == 0)
      return false;
    if(cfg.armTransitionSeconds <= 0. || cfg.legTransitionSeconds <= 0.)
      return false;
    if(cfg.jointOrder.empty())
      return false;

    constexpr double deg = std::numbers::pi / 180.;
    const double marginRad = cfg.safety.limitMarginDeg * deg;

    for(std::size_t i = 0; i < numActuators; ++i)
    {
      const double q0 = cfg.referenceAnglesRad[i];
      if(!limits[i].isInside(q0, marginRad))
        return false;
      if(cfg.amplitudesDeg[i].empty())
        return false;
      for(double ampDeg : cfg.amplitudesDeg[i])
      {
        if(!std::isfinite(ampDeg) || ampDeg <= 0.)
          return false;
        const double ampRad = ampDeg * deg;
        if(!limits[i].isInside(q0 + ampRad, marginRad) || !limits[i].isInside(q0 - ampRad, marginRad))
          return false;
      }
    }

    // Check coupled ankle pitch-roll limits at q0 and all single-joint +/- extremes.
    const auto checkAnkle = [&](bool isLeft, std::size_t pitchIdx, std::size_t rollIdx)
    {
      const double p0 = cfg.referenceAnglesRad[pitchIdx];
      const double r0 = cfg.referenceAnglesRad[rollIdx];
      if(!isInsideAnkleCombinedLimit(isLeft, p0, r0, marginRad))
        return false;
      for(double ap : cfg.amplitudesDeg[pitchIdx])
      {
        if(!isInsideAnkleCombinedLimit(isLeft, p0 + ap * deg, r0, marginRad) ||
           !isInsideAnkleCombinedLimit(isLeft, p0 - ap * deg, r0, marginRad))
          return false;
      }
      for(double ar : cfg.amplitudesDeg[rollIdx])
      {
        if(!isInsideAnkleCombinedLimit(isLeft, p0, r0 + ar * deg, marginRad) ||
           !isInsideAnkleCombinedLimit(isLeft, p0, r0 - ar * deg, marginRad))
          return false;
      }
      return true;
    };
    if(!checkAnkle(true, 4, 5) || !checkAnkle(false, 9, 10))
      return false;

    return true;
  }

  struct SensorSnapshot
  {
    unsigned nowMs = 0;
    bool standAllowed = true;
    bool sensorsFresh = true;
    std::array<double, numActuators> actualRad{};
    std::array<double, numActuators> previousTargetRad{};
    std::array<int, numActuators> temperatureC{};
    std::array<int, numActuators> currentMa{};
    std::array<int, numActuators> statusRegular{}; // 1 if regular, 0 otherwise
    double fsrLeftKg = 0.;
    double fsrRightKg = 0.;
    double rollRad = 0.;
    double pitchRad = 0.;
    double gyroNormRadS = 0.;
  };

  struct TrialRequest
  {
    int jointIndex = -1;       // 0..10
    int amplitudeIndex = -1;   // -1 => run all configured amplitudes for this joint; >=0 => single amplitude index
    double customAmplitudeDeg = 0.; // > 0 overrides amplitudeIndex with single custom amplitude
    unsigned repeats = 0;      // 0 => use config.repeatsPerAmplitude
    unsigned holdFrames = 0;   // 0 => use config.holdFrames
    unsigned baselineFrames = 0; // 0 => use config.baselineFrames
    bool autoRecover = true;   // true => transition to recovery->finished after trial; false => pause in rest at q0
  };

  struct FrameOutput
  {
    bool ownsRequest = false;
    Phase phase = idle;
    StepType stepType = hold;
    unsigned reason = reasonNone;
    unsigned faultMask = faultNone;
    int activeJointIndex = -1;
    unsigned trialId = 0;
    unsigned stepId = 0;
    unsigned repeatId = 0;
    int direction = 0; // +1 for positive half-cycle, -1 for negative half-cycle, 0 otherwise
    double amplitudeDeg = 0.;
    unsigned holdFrame = 0;
    unsigned holdTarget = 0;
    double experimentTimeS = 0.;
    std::array<double, numActuators> legTargetsRad{};
    double leftShoulderRollRad = 0.;
    double rightShoulderRollRad = 0.;
  };

  class Controller
  {
  public:
    Config config;
    std::array<JointLimitRange, numActuators> limits = defaultJointLimits();

    Phase phase = idle;
    StepType stepType = hold;
    unsigned reason = reasonNone;
    unsigned faultMask = faultNone;

    bool ownsPose = false;
    unsigned startTimeMs = 0;
    unsigned phaseStartMs = 0;
    unsigned lastFrameMs = 0;
    unsigned leaseTimeMs = 0;
    bool initializedAtReference = false;

    std::array<double, numActuators> initialLegAnglesRad{};
    std::array<double, numActuators> lastGeneratedLegRad{};
    std::array<double, numActuators> recoveryStartLegRad{};
    double initialLeftShoulderRad = 0.;
    double initialRightShoulderRad = 0.;
    double lastLeftShoulderRad = 0.;
    double lastRightShoulderRad = 0.;
    double recoveryStartLeftShoulderRad = 0.;
    double recoveryStartRightShoulderRad = 0.;

    bool hasTorsoRef = false;
    double refRollRad = 0.;
    double refPitchRad = 0.;

    // Current trial queue / state
    int activeJointIndex = -1;
    std::vector<double> activeAmplitudesDeg;
    std::size_t ampCursor = 0;
    unsigned repeatsTarget = 0;
    unsigned repeatCursor = 0; // 1-based while running
    unsigned holdFramesTarget = 84;
    unsigned baselineFramesTarget = 200;
    unsigned holdFrameCounter = 0;
    unsigned trialId = 0;
    unsigned stepId = 0;
    bool autoRecoverAfterTrial = true;
    bool pauseRequested = false;

    void refreshLease(unsigned nowMs)
    {
      leaseTimeMs = nowMs;
    }

    bool canAcceptTrial() const
    {
      return phase == idle || phase == rest || phase == finished;
    }

    /**
     * Arm and start a new trial (from idle, finished, or rest at q0).
     * Never modifies q0 from measured angles; q0 always comes strictly from config.referenceAnglesRad.
     */
    bool startTrial(const TrialRequest& req,
                    const std::array<double, numActuators>& currentLegTargetRad,
                    double currentLeftShoulderRad,
                    double currentRightShoulderRad,
                    unsigned nowMs)
    {
      if(!canAcceptTrial())
        return false;
      if(!validateConfig(config, limits))
      {
        phase = aborted;
        reason = reasonInvalidConfig;
        faultMask |= faultConfig;
        return false;
      }
      if(req.jointIndex < 0 || req.jointIndex >= static_cast<int>(numActuators))
      {
        reason = reasonInvalidConfig;
        faultMask |= faultConfig;
        return false;
      }

      std::vector<double> amps;
      if(req.customAmplitudeDeg > 0.)
      {
        amps.push_back(req.customAmplitudeDeg);
      }
      else if(req.amplitudeIndex >= 0)
      {
        const auto& jointAmps = config.amplitudesDeg[static_cast<std::size_t>(req.jointIndex)];
        if(static_cast<std::size_t>(req.amplitudeIndex) >= jointAmps.size())
          return false;
        amps.push_back(jointAmps[static_cast<std::size_t>(req.amplitudeIndex)]);
      }
      else
      {
        amps = config.amplitudesDeg[static_cast<std::size_t>(req.jointIndex)];
      }

      // Validate every requested amplitude against limits + ankle combined limit.
      constexpr double deg = std::numbers::pi / 180.;
      const double marginRad = config.safety.limitMarginDeg * deg;
      const std::size_t jIdx = static_cast<std::size_t>(req.jointIndex);
      const double q0 = config.referenceAnglesRad[jIdx];
      for(double aDeg : amps)
      {
        if(!std::isfinite(aDeg) || aDeg <= 0.)
          return false;
        const double aRad = aDeg * deg;
        if(!limits[jIdx].isInside(q0 + aRad, marginRad) || !limits[jIdx].isInside(q0 - aRad, marginRad))
          return false;
        if(jIdx == 4 || jIdx == 5)
        {
          const double p = jIdx == 4 ? q0 + aRad : config.referenceAnglesRad[4];
          const double pNeg = jIdx == 4 ? q0 - aRad : config.referenceAnglesRad[4];
          const double r = jIdx == 5 ? q0 + aRad : config.referenceAnglesRad[5];
          const double rNeg = jIdx == 5 ? q0 - aRad : config.referenceAnglesRad[5];
          if(!isInsideAnkleCombinedLimit(true, p, r, marginRad) || !isInsideAnkleCombinedLimit(true, pNeg, rNeg, marginRad))
            return false;
        }
        if(jIdx == 9 || jIdx == 10)
        {
          const double p = jIdx == 9 ? q0 + aRad : config.referenceAnglesRad[9];
          const double pNeg = jIdx == 9 ? q0 - aRad : config.referenceAnglesRad[9];
          const double r = jIdx == 10 ? q0 + aRad : config.referenceAnglesRad[10];
          const double rNeg = jIdx == 10 ? q0 - aRad : config.referenceAnglesRad[10];
          if(!isInsideAnkleCombinedLimit(false, p, r, marginRad) || !isInsideAnkleCombinedLimit(false, pNeg, rNeg, marginRad))
            return false;
        }
      }

      activeJointIndex = req.jointIndex;
      activeAmplitudesDeg = std::move(amps);
      ampCursor = 0;
      repeatsTarget = req.repeats > 0 ? req.repeats : config.repeatsPerAmplitude;
      repeatCursor = 0;
      holdFramesTarget = req.holdFrames > 0 ? req.holdFrames : config.holdFrames;
      baselineFramesTarget = req.baselineFrames > 0 ? req.baselineFrames : config.baselineFrames;
      autoRecoverAfterTrial = req.autoRecover;
      pauseRequested = false;
      ++trialId;
      reason = reasonNone;
      faultMask = faultNone;

      if(!initializedAtReference)
      {
        initialLegAnglesRad = currentLegTargetRad;
        lastGeneratedLegRad = currentLegTargetRad;
        initialLeftShoulderRad = currentLeftShoulderRad;
        initialRightShoulderRad = currentRightShoulderRad;
        lastLeftShoulderRad = currentLeftShoulderRad;
        lastRightShoulderRad = currentRightShoulderRad;
        startTimeMs = nowMs;
        phaseStartMs = nowMs;
        lastFrameMs = nowMs;
        ownsPose = true;
        hasTorsoRef = false;
        phase = initialization;
        stepType = hold;
        holdFrameCounter = 0;
      }
      else
      {
        // Already safely held at q0 in rest; enter baseline directly with zero jump.
        phase = baseline;
        stepType = hold;
        holdFrameCounter = 0;
        phaseStartMs = nowMs;
        lastFrameMs = nowMs;
        ownsPose = true;
      }
      return true;
    }

    void requestPause()
    {
      if(phase == baseline || phase == positive_step || phase == positive_return ||
         phase == negative_step || phase == negative_return)
        pauseRequested = true;
    }

    void requestAbort()
    {
      if(phase != idle && phase != finished && phase != aborted)
      {
        phase = aborted;
        stepType = hold;
        reason = reasonOperatorAbort;
        faultMask |= faultOperatorAbort;
      }
    }

    bool requestRecover(unsigned nowMs)
    {
      if(!ownsPose)
        return false;
      if(phase == rest || phase == aborted)
      {
        recoveryStartLegRad = lastGeneratedLegRad;
        recoveryStartLeftShoulderRad = lastLeftShoulderRad;
        recoveryStartRightShoulderRad = lastRightShoulderRad;
        phase = recovery;
        stepType = hold;
        phaseStartMs = nowMs;
        holdFrameCounter = 0;
        activeJointIndex = -1;
        return true;
      }
      return false;
    }

    FrameOutput update(const SensorSnapshot& s)
    {
      FrameOutput out;
      if(phase == idle)
        return out;

      const unsigned frameGap = s.nowMs >= lastFrameMs ? (s.nowMs - lastFrameMs) : 0;
      lastFrameMs = s.nowMs;

      // Highest priority: B-Human existing fall/disconnect/sit-down ownership loss.
      if(!s.standAllowed)
      {
        phase = aborted;
        stepType = hold;
        reason = reasonOwnershipLost;
        faultMask |= faultOwnership;
        ownsPose = false;
        initializedAtReference = false;
        out.ownsRequest = false;
        out.phase = phase;
        out.reason = reason;
        out.faultMask = faultMask;
        return out;
      }

      const auto holdSafe = [&]()
      {
        out.ownsRequest = ownsPose;
        out.phase = phase;
        out.stepType = hold;
        out.reason = reason;
        out.faultMask = faultMask;
        out.activeJointIndex = activeJointIndex;
        out.trialId = trialId;
        out.stepId = stepId;
        out.repeatId = repeatCursor;
        out.direction = 0;
        out.amplitudeDeg = (ampCursor < activeAmplitudesDeg.size()) ? activeAmplitudesDeg[ampCursor] : 0.;
        out.holdFrame = holdFrameCounter;
        out.holdTarget = holdFramesTarget;
        out.experimentTimeS = (s.nowMs - startTimeMs) * 0.001;
        out.legTargetsRad = lastGeneratedLegRad;
        out.leftShoulderRollRad = lastLeftShoulderRad;
        out.rightShoulderRollRad = lastRightShoulderRad;
        return out;
      };

      if(phase == aborted || phase == finished)
        return holdSafe();

      // Watchdog check while actively executing or resting under host control.
      if(leaseTimeMs == 0 || (s.nowMs >= leaseTimeMs && s.nowMs - leaseTimeMs > config.safety.watchdogTimeoutMs))
      {
        phase = aborted;
        stepType = hold;
        reason = reasonWatchdogTimeout;
        faultMask |= faultWatchdog;
        return holdSafe();
      }

      // Runtime safety checks (skip strict tracking/sway during smooth init/recovery, still check temp/current/status/limits).
      const unsigned detectedFaults = checkSafety(s, frameGap);
      if(detectedFaults != faultNone)
      {
        phase = aborted;
        stepType = hold;
        reason = reasonSensorOrSafetyFault;
        faultMask |= detectedFaults;
        return holdSafe();
      }

      // State machine update.
      if(phase == initialization)
      {
        const double elapsed = (s.nowMs - phaseStartMs) * 0.001;
        const double totalInit = config.armTransitionSeconds + config.legTransitionSeconds;
        const double armBlend = smooth(elapsed / config.armTransitionSeconds);
        const double legBlend = smooth((elapsed - config.armTransitionSeconds) / config.legTransitionSeconds);

        for(std::size_t i = 0; i < numActuators; ++i)
          lastGeneratedLegRad[i] = initialLegAnglesRad[i] + (config.referenceAnglesRad[i] - initialLegAnglesRad[i]) * legBlend;
        lastLeftShoulderRad = initialLeftShoulderRad + (config.armOutwardRad - initialLeftShoulderRad) * armBlend;
        lastRightShoulderRad = initialRightShoulderRad + (-config.armOutwardRad - initialRightShoulderRad) * armBlend;

        if(elapsed >= totalInit)
        {
          initializedAtReference = true;
          lastGeneratedLegRad = config.referenceAnglesRad;
          lastLeftShoulderRad = config.armOutwardRad;
          lastRightShoulderRad = -config.armOutwardRad;
          phase = baseline;
          stepType = hold;
          holdFrameCounter = 0;
          phaseStartMs = s.nowMs;
        }
      }
      else if(phase == baseline)
      {
        lastGeneratedLegRad = config.referenceAnglesRad;
        lastLeftShoulderRad = config.armOutwardRad;
        lastRightShoulderRad = -config.armOutwardRad;
        if(!hasTorsoRef && holdFrameCounter >= baselineFramesTarget / 2)
        {
          hasTorsoRef = true;
          refRollRad = s.rollRad;
          refPitchRad = s.pitchRad;
        }
        if(holdFrameCounter >= baselineFramesTarget)
        {
          if(pauseRequested)
          {
            pauseRequested = false;
            phase = rest;
            stepType = hold;
            holdFrameCounter = 0;
          }
          else
          {
            // Enter first outward positive step cleanly on the very next frame (single-frame switch).
            ampCursor = 0;
            repeatCursor = 1;
            enterStepPhase(positive_step, outward, +1);
          }
        }
        else
        {
          ++holdFrameCounter;
        }
      }
      else if(phase == positive_step || phase == positive_return ||
              phase == negative_step || phase == negative_return)
      {
        // Note: holdFrameCounter counts how many frames this step has ALREADY been output.
        if(holdFrameCounter >= holdFramesTarget)
        {
          if(phase == positive_step)
          {
            enterStepPhase(positive_return, returnStep, +1);
          }
          else if(phase == positive_return)
          {
            if(pauseRequested)
            {
              // Already safely returned to q0; pause here without jumping to negative_step.
              pauseRequested = false;
              phase = rest;
              stepType = hold;
              holdFrameCounter = 0;
              lastGeneratedLegRad = config.referenceAnglesRad;
            }
            else
            {
              enterStepPhase(negative_step, outward, -1);
            }
          }
          else if(phase == negative_step)
          {
            enterStepPhase(negative_return, returnStep, -1);
          }
          else // negative_return finished
          {
            if(pauseRequested)
            {
              pauseRequested = false;
              phase = rest;
              stepType = hold;
              holdFrameCounter = 0;
              lastGeneratedLegRad = config.referenceAnglesRad;
            }
            else if(repeatCursor < repeatsTarget)
            {
              ++repeatCursor;
              enterStepPhase(positive_step, outward, +1);
            }
            else if(ampCursor + 1 < activeAmplitudesDeg.size())
            {
              ++ampCursor;
              repeatCursor = 1;
              enterStepPhase(positive_step, outward, +1);
            }
            else
            {
              // Trial complete; all joints are back at exact q0.
              lastGeneratedLegRad = config.referenceAnglesRad;
              if(autoRecoverAfterTrial)
              {
                recoveryStartLegRad = lastGeneratedLegRad;
                recoveryStartLeftShoulderRad = lastLeftShoulderRad;
                recoveryStartRightShoulderRad = lastRightShoulderRad;
                phase = recovery;
                stepType = hold;
                phaseStartMs = s.nowMs;
                holdFrameCounter = 0;
                activeJointIndex = -1;
              }
              else
              {
                phase = rest;
                stepType = hold;
                holdFrameCounter = 0;
              }
            }
          }
        }
        else
        {
          // Continue holding exact target for this step (zero interpolation/filtering).
          applyCurrentStepTarget();
          ++holdFrameCounter;
        }
      }
      else if(phase == rest)
      {
        lastGeneratedLegRad = config.referenceAnglesRad;
        lastLeftShoulderRad = config.armOutwardRad;
        lastRightShoulderRad = -config.armOutwardRad;
        stepType = hold;
        ++holdFrameCounter;
      }
      else if(phase == recovery)
      {
        const double elapsed = (s.nowMs - phaseStartMs) * 0.001;
        const double legBlend = smooth(elapsed / config.legTransitionSeconds);
        const double armBlend = smooth((elapsed - config.legTransitionSeconds) / config.armTransitionSeconds);
        for(std::size_t i = 0; i < numActuators; ++i)
          lastGeneratedLegRad[i] = recoveryStartLegRad[i] + (initialLegAnglesRad[i] - recoveryStartLegRad[i]) * legBlend;
        lastLeftShoulderRad = recoveryStartLeftShoulderRad + (initialLeftShoulderRad - recoveryStartLeftShoulderRad) * armBlend;
        lastRightShoulderRad = recoveryStartRightShoulderRad + (initialRightShoulderRad - recoveryStartRightShoulderRad) * armBlend;

        if(elapsed >= config.legTransitionSeconds + config.armTransitionSeconds)
        {
          lastGeneratedLegRad = initialLegAnglesRad;
          lastLeftShoulderRad = initialLeftShoulderRad;
          lastRightShoulderRad = initialRightShoulderRad;
          if(holdFrameCounter >= config.postHoldFrames)
          {
            initializedAtReference = false;
            phase = finished;
            stepType = hold;
          }
          else
          {
            ++holdFrameCounter;
          }
        }
      }

      // Verify generated leg targets against joint limits before emitting.
      constexpr double deg = std::numbers::pi / 180.;
      const double marginRad = config.safety.limitMarginDeg * deg;
      for(std::size_t i = 0; i < numActuators; ++i)
      {
        if(!limits[i].isInside(lastGeneratedLegRad[i], marginRad * 0.5))
        {
          phase = aborted;
          stepType = hold;
          reason = reasonSensorOrSafetyFault;
          faultMask |= faultLimit;
          lastGeneratedLegRad = config.referenceAnglesRad;
          return holdSafe();
        }
      }

      out.ownsRequest = true;
      out.phase = phase;
      out.stepType = stepType;
      out.reason = reason;
      out.faultMask = faultMask;
      out.activeJointIndex = activeJointIndex;
      out.trialId = trialId;
      out.stepId = (phase == positive_step || phase == positive_return ||
                    phase == negative_step || phase == negative_return) ? stepId : 0;
      out.repeatId = (phase == positive_step || phase == positive_return ||
                      phase == negative_step || phase == negative_return) ? repeatCursor : 0;
      out.direction = (phase == positive_step || phase == positive_return) ? +1 :
                      (phase == negative_step || phase == negative_return) ? -1 : 0;
      out.amplitudeDeg = (phase == positive_step || phase == positive_return ||
                          phase == negative_step || phase == negative_return) &&
                         ampCursor < activeAmplitudesDeg.size() ? activeAmplitudesDeg[ampCursor] : 0.;
      out.holdFrame = holdFrameCounter > 0 ? holdFrameCounter - 1 : 0;
      out.holdTarget = (phase == baseline) ? baselineFramesTarget : holdFramesTarget;
      out.experimentTimeS = (s.nowMs - startTimeMs) * 0.001;
      out.legTargetsRad = lastGeneratedLegRad;
      out.leftShoulderRollRad = lastLeftShoulderRad;
      out.rightShoulderRollRad = lastRightShoulderRad;
      return out;
    }

  private:
    void enterStepPhase(Phase nextPhase, StepType nextType, int /*dir*/)
    {
      phase = nextPhase;
      stepType = nextType;
      ++stepId;
      holdFrameCounter = 1; // Frame 0 of the new step is emitted on THIS frame!
      applyCurrentStepTarget();
    }

    void applyCurrentStepTarget()
    {
      lastGeneratedLegRad = config.referenceAnglesRad;
      lastLeftShoulderRad = config.armOutwardRad;
      lastRightShoulderRad = -config.armOutwardRad;
      if(activeJointIndex < 0 || activeJointIndex >= static_cast<int>(numActuators) ||
         ampCursor >= activeAmplitudesDeg.size())
        return;
      const std::size_t idx = static_cast<std::size_t>(activeJointIndex);
      const double ampRad = activeAmplitudesDeg[ampCursor] * std::numbers::pi / 180.;
      if(phase == positive_step)
        lastGeneratedLegRad[idx] = config.referenceAnglesRad[idx] + ampRad;
      else if(phase == negative_step)
        lastGeneratedLegRad[idx] = config.referenceAnglesRad[idx] - ampRad;
      else
        lastGeneratedLegRad[idx] = config.referenceAnglesRad[idx];
    }

    unsigned checkSafety(const SensorSnapshot& s, unsigned frameGap) const
    {
      if(!config.safety.enableSensorChecks)
        return faultNone;

      unsigned mask = faultNone;
      constexpr double deg = std::numbers::pi / 180.;

      if(frameGap > config.safety.maxFrameGapMs)
        mask |= faultFrameGap;
      if(!s.sensorsFresh)
        mask |= faultStatus;

      const bool inActiveStep = (phase == positive_step || phase == positive_return ||
                                 phase == negative_step || phase == negative_return);
      const bool inStepOrBaseline = inActiveStep || phase == baseline || phase == rest;
      const double activeAmpRad = (inActiveStep && ampCursor < activeAmplitudesDeg.size())
                                  ? activeAmplitudesDeg[ampCursor] * deg : 0.;

      for(std::size_t i = 0; i < numActuators; ++i)
      {
        if(!std::isfinite(s.actualRad[i]) || !limits[i].isInside(s.actualRad[i], 0.))
          mask |= faultLimit;
        if(s.statusRegular[i] == 0)
          mask |= faultStatus;
        if(s.temperatureC[i] <= 0 || s.temperatureC[i] > config.safety.maxTemperatureC)
          mask |= faultTemp;
        if(config.safety.maxCurrentMa > 0 && std::abs(s.currentMa[i]) > config.safety.maxCurrentMa)
          mask |= faultCurrent;

        if(inStepOrBaseline && std::isfinite(s.previousTargetRad[i]))
        {
          const double err = std::abs(s.actualRad[i] - s.previousTargetRad[i]);
          double thresh = config.safety.maxTrackingErrorDeg * deg;
          if(inActiveStep && static_cast<int>(i) == activeJointIndex &&
             holdFrameCounter <= config.safety.trackingGraceFrames)
          {
            thresh += activeAmpRad;
          }
          if(err > thresh)
            mask |= faultTracking;
        }
      }

      if(config.safety.maxFsrKg > 0.)
      {
        if(!std::isfinite(s.fsrLeftKg) || !std::isfinite(s.fsrRightKg) ||
           std::abs(s.fsrLeftKg) > config.safety.maxFsrKg ||
           std::abs(s.fsrRightKg) > config.safety.maxFsrKg)
          mask |= faultFsr;
      }

      if(config.safety.maxAbsTiltDeg > 0.)
      {
        const double maxAbs = config.safety.maxAbsTiltDeg * deg;
        if(!std::isfinite(s.rollRad) || !std::isfinite(s.pitchRad) ||
           std::abs(s.rollRad) > maxAbs || std::abs(s.pitchRad) > maxAbs)
          mask |= faultTilt;
      }

      if(hasTorsoRef && inStepOrBaseline && config.safety.maxRelTiltDeg > 0.)
      {
        const double maxRel = config.safety.maxRelTiltDeg * deg;
        if(std::abs(s.rollRad - refRollRad) > maxRel || std::abs(s.pitchRad - refPitchRad) > maxRel)
          mask |= faultTilt;
      }

      if(inStepOrBaseline && config.safety.maxGyroRadS > 0.)
      {
        if(!std::isfinite(s.gyroNormRadS) || s.gyroNormRadS > config.safety.maxGyroRadS)
          mask |= faultGyro;
      }

      return mask;
    }
  };
}
