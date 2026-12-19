#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

/** Position excitation shared by Motion and the offline trajectory generator. */
namespace PaceSweep
{
  enum State { idle, prepare, moveToInitialPose, stableCheck, preRecord, excitation,
               returnToInitialPose, postRecord, finished, abort, error };

  struct Joint
  {
    double center;
    double amplitude;
    double phase;
    double direction;
  };

  constexpr double duration = 30.;
  constexpr double fadeTime = 1.;
  constexpr double startHz = 0.1;
  constexpr double trialEndHz = 0.5;
  constexpr double trialAmplitude = std::numbers::pi / 360.;
  constexpr double trialCenterSeconds = 1.;
  constexpr double trialPreSeconds = 3.;
  constexpr double trialReturnSeconds = 1.;
  constexpr double trialPostSeconds = 3.;
  constexpr double trialSweepStart = trialCenterSeconds + trialPreSeconds;
  constexpr double trialReturnStart = trialSweepStart + duration;
  constexpr double trialPostStart = trialReturnStart + trialReturnSeconds;
  constexpr double trialSlotSeconds = trialPostStart + trialPostSeconds;
  constexpr std::array jointNames = {"LHipYawPitch", "LHipRoll", "LHipPitch", "LKneePitch",
                                    "LAnklePitch", "LAnkleRoll", "RHipRoll", "RHipPitch",
                                    "RKneePitch", "RAnklePitch", "RAnkleRoll"};

  inline double smooth(double t)
  {
    t = std::clamp(t, 0., 1.);
    return t * t * t * (10. + t * (-15. + 6. * t));
  }

  inline double envelope(double t, double sweepDuration = duration)
  {
    return smooth(std::min(t, sweepDuration - t) / fadeTime);
  }

  inline double target(const Joint& joint, double t, double endHz, double sweepDuration = duration)
  {
    const double phase = 2. * std::numbers::pi *
                         (startHz * t + (endHz - startHz) * t * t / (2. * sweepDuration));
    return joint.center + joint.direction * joint.amplitude * envelope(t, sweepDuration) * std::sin(phase + joint.phase);
  }

  // Candidate only. Angles are radians in the B-Human joint request coordinates.
  constexpr std::array<Joint, 11> candidate = {{
    {0., 0.005, 0., 1.},
    {0.31, 0.010, 0.1, 1.},
    {-0.40, 0.015, 0.3, 1.},
    {0.80, 0.015, 0.7, 1.},
    {-0.40, 0.010, 1.1, 1.},
    {0., 0.010, 1.4, 1.},
    {-0.31, 0.010, 0.1, -1.},
    {-0.40, 0.015, 0.3, 1.},
    {0.80, 0.015, 0.7, 1.},
    {-0.40, 0.010, 1.1, 1.},
    {0., 0.010, 1.4, -1.},
  }};
  constexpr double formalEndHz = 4.;
  constexpr double formalSequenceEndHz = 4.;
  constexpr double formalDuration = 30.;
  constexpr double formalArmSeconds = 8.;
  constexpr double formalCenterSeconds = 8.;
  constexpr double formalSweepStart = formalArmSeconds + formalCenterSeconds + trialPreSeconds;
  constexpr double formalReturnStart = formalSweepStart + formalDuration;
  constexpr double formalArmReturnStart = formalReturnStart + formalCenterSeconds;
  constexpr double formalPostStart = formalArmReturnStart + formalArmSeconds;
  constexpr double formalShoulderRoll = .30;
  constexpr double formalEnd = formalPostStart + trialPostSeconds;
  // Calibrated fly16 leg posture from the preceding suspended trial, frame 2030.
  constexpr std::array formalStandingReference = {
    .001576, .000042, -.053648, -.001576, -.000042, .000042,
    .001576, -.055266, .000042, .000042, .003110
  };
  constexpr std::array formalAmplitudeDegrees = {2., 2., 3., 3., 3., 2., 2., 3., 3., 3., 2.};

  enum class FormalPhase { sequential, schemeA, schemeB };

  // Phases are in B-Human joint-command coordinates, in jointNames order.
  constexpr std::array phaseDegreesA = {0., 0., 0., 0., 0., 0., 180., 180., 180., 180., 180.};
  constexpr std::array phaseDegreesB = {90., 90., 0., 180., 0., 270., 270., 180., 0., 180., 90.};

  inline Joint formalJoint(std::size_t index, FormalPhase phase)
  {
    Joint joint = candidate[index];
    joint.amplitude = formalAmplitudeDegrees[index] * std::numbers::pi / 180.;
    if(phase != FormalPhase::sequential)
    {
      const auto& degrees = phase == FormalPhase::schemeA ? phaseDegreesA : phaseDegreesB;
      joint.phase = degrees[index] * std::numbers::pi / 180.;
      joint.direction = 1.;
    }
    return joint;
  }

  constexpr double formalPreparation = formalArmSeconds + formalCenterSeconds;
  constexpr double formalSlot = trialPreSeconds + duration + trialPostSeconds;
  constexpr double formalSequenceReturn = formalPreparation + jointNames.size() * formalSlot;
  constexpr double formalSequenceEnd = formalSequenceReturn + formalCenterSeconds + formalArmSeconds + trialPostSeconds;

  struct FormalFrame
  {
    State state;
    int index;
    double sweepTime;
    double returnStart;
  };

  inline FormalFrame formalFrame(double elapsed, bool sequential)
  {
    const double returnStart = sequential ? formalSequenceReturn : formalReturnStart;
    if(elapsed < formalPreparation)
      return {moveToInitialPose, -1, 0., returnStart};
    if(elapsed < returnStart)
    {
      const double time = elapsed - formalPreparation;
      const int index = sequential ? static_cast<int>(time / formalSlot) : -1;
      const double t = time - (sequential ? index * formalSlot : 0.) - trialPreSeconds;
      const auto state = t < 0. ? preRecord : t < (sequential ? duration : formalDuration) ? excitation : postRecord;
      return {state, index, t, returnStart};
    }
    const double postStart = returnStart + formalCenterSeconds + formalArmSeconds;
    const auto state = elapsed < postStart ? returnToInitialPose :
                       elapsed < postStart + trialPostSeconds ? postRecord : finished;
    return {state, -1, 0., returnStart};
  }

  inline double formalTarget(std::size_t index, double elapsed, double initial, const FormalFrame& frame, FormalPhase phase)
  {
    const Joint joint = formalJoint(index, phase);
    if(frame.state == moveToInitialPose)
      return initial + (joint.center - initial) * smooth((elapsed - formalArmSeconds) / formalCenterSeconds);
    if(elapsed >= frame.returnStart)
      return joint.center + (initial - joint.center) * smooth((elapsed - frame.returnStart) / formalCenterSeconds);
    if(frame.state == excitation && (frame.index < 0 || static_cast<int>(index) == frame.index))
      return target(joint, frame.sweepTime, frame.index < 0 ? formalEndHz : formalSequenceEndHz,
                    frame.index < 0 ? formalDuration : duration);
    return joint.center;
  }

  inline double formalArmTarget(double elapsed, double initial, double outward, const FormalFrame& frame)
  {
    const double blend = smooth(elapsed / formalArmSeconds) *
                         (1. - smooth((elapsed - frame.returnStart - formalCenterSeconds) / formalArmSeconds));
    return initial + (outward - initial) * blend;
  }
}
