/**
 * @file MotionEngine.cpp
 *
 * This file implements a module that instructs other modules to create motions.
 *
 * @author Arne Hasselbring
 */

#include "MotionEngine.h"
#include <limits>
#include <cstdlib>
#include "Representations/Infrastructure/SensorData/FsrSensorData.h"
#include "Representations/Infrastructure/SensorData/JointSensorData.h"
#include "Debugging/Annotation.h"
#include "Framework/Settings.h"
#include "Platform/BHAssert.h"
#include "Platform/File.h"
#include "Platform/SystemCall.h"
#include "Debugging/Debugging.h"
#include "Math/BHMath.h"
#include "Math/Rotation.h"
#include "Tools/Motion/MotionUtilities.h"
#include "Modules/Infrastructure/InterThreadProviders/PerceptionProviders.h"

MAKE_MODULE(MotionEngine);

static constexpr int paceLegStiffness = 100;

static void applyPaceLegStiffness(StiffnessData& stiffnessData, int stiffness = paceLegStiffness)
{
  for(int i = Joints::firstLegJoint; i < Joints::numOfJoints; ++i)
    stiffnessData.stiffnesses[i] = stiffness;
}

#ifdef TARGET_ROBOT
static bool isPhysicalPaceStepEnabled()
{
  static const bool stepMode = std::getenv("BH_NAORL_PACE_STEP") != nullptr;
  static const bool sequence = std::getenv("BH_NAORL_PACE_LEG_SEQUENCE") != nullptr;
  static const bool simultaneous = std::getenv("BH_NAORL_PACE_FORMAL") != nullptr;
  static const bool formalSequence = std::getenv("BH_NAORL_PACE_FORMAL_SEQUENCE") != nullptr;
  static const bool single = std::getenv("BH_NAORL_PACE_LEFT_KNEE") != nullptr;
  static const int modeCount = static_cast<int>(stepMode) + static_cast<int>(simultaneous) +
                               static_cast<int>(formalSequence) + static_cast<int>(sequence) +
                               static_cast<int>(single);
  return stepMode && modeCount == 1 && std::getenv("BH_NAORL_PACE_LOG") != nullptr &&
         Global::getSettings().scenario == "NaoRL";
}

static bool isPhysicalPaceEnabled()
{
  static const bool stepMode = std::getenv("BH_NAORL_PACE_STEP") != nullptr;
  static const bool sequence = std::getenv("BH_NAORL_PACE_LEG_SEQUENCE") != nullptr;
  static const bool simultaneous = std::getenv("BH_NAORL_PACE_FORMAL") != nullptr;
  static const bool formalSequence = std::getenv("BH_NAORL_PACE_FORMAL_SEQUENCE") != nullptr;
  static const bool single = std::getenv("BH_NAORL_PACE_LEFT_KNEE") != nullptr;
  static const bool available = static_cast<int>(stepMode) + static_cast<int>(simultaneous) +
                                static_cast<int>(formalSequence) + static_cast<int>(sequence) +
                                static_cast<int>(single) == 1 &&
                                std::getenv("BH_NAORL_PACE_LOG") != nullptr;
  return available && Global::getSettings().scenario == "NaoRL";
}
#endif

MotionEngine::MotionEngine()
{
  playDeadGenerator.createPhase = [this](const MotionRequest&, const MotionPhase& lastPhase) -> std::unique_ptr<MotionPhase>
  {
    if(lastPhase.type != MotionPhase::playDead &&
       lastPhase.type != MotionPhase::fall &&
       !motionInfo.isKeyframeMotion(KeyframeMotionRequest::sitDown) &&
       !motionInfo.isKeyframeMotion(KeyframeMotionRequest::keeperJumpLeft) &&
       !motionInfo.isKeyframeMotion(KeyframeMotionRequest::genuflectStand) &&
       !motionInfo.isKeyframeMotion(KeyframeMotionRequest::genuflectStandDefender))
    {
      KeyframeMotionRequest request;
      request.keyframeMotion = KeyframeMotionRequest::sitDown;
      request.mirror = false;
      return theKeyframeMotionGenerator.createPhase(request, lastPhase);
    }
    return std::make_unique<PlayDeadPhase>(lastPhase, *this);
  };

  generators[MotionRequest::playDead] = &playDeadGenerator;
  generators[MotionRequest::stand] = &theStandGenerator;
  generators[MotionRequest::walkAtAbsoluteSpeed] = &theWalkAtAbsoluteSpeedGenerator;
  generators[MotionRequest::walkAtRelativeSpeed] = &theWalkAtRelativeSpeedGenerator;
  generators[MotionRequest::walkToPose] = &theWalkToPoseGenerator;
  generators[MotionRequest::walkToBallAndKick] = &theWalkToBallAndKickGenerator;
  generators[MotionRequest::dribble] = &theDribbleGenerator;
  generators[MotionRequest::dive] = &theDiveGenerator;
  generators[MotionRequest::special] = &theSpecialGenerator;
  generators[MotionRequest::replayWalk] = &theReplayWalkRequestGenerator;
  generators[MotionRequest::photoMode] = &thePhotoModeGenerator;
  generators[MotionRequest::freeBallHolding] = &theFreeBallHoldingGenerator;

  phase = std::make_unique<PlayDeadPhase>(*this);
}

void MotionEngine::update(JointRequest& jointRequest)
{
  ASSERT(phase);

  const JointRequest lastRequest = jointRequest;

  //1. update the current MotionPhase
  // Update the state of the currently active phase.
  phase->update();

  // Get oldest timestamp of lower, upper and cognition. If one thread stopped, the robot shall sit down
  std::vector<unsigned> behaviorTimeStamps = { theCognitionFrameInfo.time, theUpperFrameInfo.time };
  if(Global::getSettings().robotType == Settings::RobotType::nao)
    behaviorTimeStamps.push_back(theLowerFrameInfo.time);
  const unsigned int oldestBehaviorTimestamp = *std::min_element(std::begin(behaviorTimeStamps), std::end(behaviorTimeStamps));

  // Check if Cognition stopped or the IMU has an offset.
  if(oldestBehaviorTimestamp != lastCognitionTime && !theGyroOffset.isIMUBad && theGyroOffset.offsetCheckFinished)
    forceSitDown = false;
  else if(SystemCall::getMode() == SystemCall::physicalRobot &&
          !forceSitDown &&
          (theGyroOffset.isIMUBad || // Gyro has offsets
           (theFrameInfo.time > 110000 &&
            theFrameInfo.getTimeSince(oldestBehaviorTimestamp) > emergencySitDownDelay))) // No new camera images
  {
    forceSitDown = true;
    if(!theGyroOffset.isIMUBad)
    {
      OUTPUT_ERROR("No data from Cognition to Motion for more than " << ((emergencySitDownDelay + 500) / 1000) << " seconds.");
      SystemCall::playSound("siren", true);
      SystemCall::say("No cognition dae ta", true);
    }
    else
      OUTPUT_ERROR("Gyro values have high offsets!");
  }
  else if(!theGyroOffset.offsetCheckFinished)  // Gyro offsets could not be checked yet
    forceSitDown = true;
  lastCognitionTime = oldestBehaviorTimestamp;

  // Integrate special cases into the motion request.
  MotionRequest motionRequest = theMotionRequest;
  if(forceSitDown)
    motionRequest.motion = MotionRequest::playDead;

  // 2.1 check if a FallPhase should start ...
  const bool getUp = motionRequest.motion != MotionRequest::playDead && motionRequest.motion != MotionRequest::dive &&
                     ((theFallDownState.state == FallDownState::fallen && (phase->type == MotionPhase::fall || phase->type == MotionPhase::playDead)) || theFallDownState.state == FallDownState::squatting) &&
                     !((phase->type == MotionPhase::getUp || phase->type == MotionPhase::stand) && theFallDownState.state == FallDownState::squatting); // If we got this combination, then the robot finished the get up and is hold tilted
  if(getUp)
  {
    motionRequest.motion = (phase->type == MotionPhase::fall || phase->type == MotionPhase::playDead || phase->type == MotionPhase::keyframeMotion || phase->type == MotionPhase::getUp) ? MotionRequest::stand : MotionRequest::playDead;
    motionRequest.standHigh = false;
  }

  // Check if the fall engine should intervene (this can happen during phases).
  if(phase->type != MotionPhase::fall && theFallGenerator.shouldCatchFall(motionRequest))
    phase = theFallGenerator.createPhase();
  else if(phase->type != MotionPhase::freeze && theFreezeGenerator.shouldHandleBodyDisconnect(*phase))
    phase = Global::getSettings().robotType == Settings::RobotType::t1 ? std::make_unique<PlayDeadPhase>(*this) : theFreezeGenerator.createPhase();

  // 2.1 Check if the phase is done, i.e. a new phase has to be started.
  else if(phase->isDone(motionRequest) || (motionRequest.motion == MotionRequest::playDead && forcePlayDead && phase->type != MotionPhase::playDead))
  {
    // Update motion info.
    if(motionInfo.isKicking() && (phase->type == MotionPhase::kick || phase->type == MotionPhase::walk))
    {
      motionInfo.lastKickType = static_cast<KickInfo::KickType>(phase->kickType);
      motionInfo.lastKickTimestamp = theFrameInfo.time;
      ASSERT(motionInfo.lastKickType < KickInfo::numOfKickTypes);
      if(motionInfo.lastKickType >= KickInfo::numOfKickTypes)
      {
        ANNOTATION("MotionEngine", "Invalid Kick Type");
        OUTPUT_ERROR("MotionEngine: Invalid Kick Type");
      }
    }
    // Safe information about the start time
    motionInfo.lastMotionPhaseStarted = theFrameInfo.time;
    motionInfo.getUpTryCounter = 0;
    motionInfo.odometryAtLastPhaseSwitch = theOdometryDataPreview;
    motionInfo.odometryRequestAtLastPhaseSwitch = theOdometryTranslationRequest;

    // Check if we want to save the last phase
    theReplayWalkRequestGenerator.savePhase(*phase);
    std::unique_ptr<MotionPhase> newPhase = std::unique_ptr<MotionPhase>();

    // 2.2 create a new MotionPhase based on the MotionRequest
    // Create the next phase according to the request or get up if necessary.

    //should we intercept the ball?
    if(motionRequest.shouldInterceptBall && motionRequest.motion != MotionRequest::dive)
    {
      newPhase = theInterceptBallGenerator.createPhase(motionRequest, *phase);
    }
    // if the robot is in the getUp movement the movement has to be completed
    if(getUp)
    {
      // set get up motion as new motion phase
      newPhase = theGetUpGenerator.createPhase(*phase);
    }
    // if the  newPhase is a nullpointer e.g. no motion phase was set
    if(!newPhase)
    {
      newPhase = generators[motionRequest.motion]->createPhase(motionRequest, *phase); // no, execute MotionRequest
    }
    // should the robot intentionally walk out of the ball line?
    if(motionRequest.isWalking() && motionRequest.shouldWalkOutOfBallLine && !getUp && newPhase->type != MotionPhase::fall)
    {
      // set new motion phase
      auto walkOutRequest = theWalkOutOfBallDirection.createPhase(motionRequest, *phase, *newPhase);
      // if the walkOutRequest is not a nullpointer
      if(walkOutRequest)
      {
        // walk intentionally out of the ball line
        newPhase = std::move(walkOutRequest);
      }
    }

    ASSERT(newPhase);

    // 2.3 create a new MotionPhase based on the previous one
    // Check if the previous phase has a mandatory continuation phase given the just created next phase.
    // 2.4 decide which one to use (follow up MotionPhases are prioritized)
    std::unique_ptr<MotionPhase> tempPhase;
    auto nextPhase = phase->createNextPhase(*newPhase);
    if(nextPhase && !(motionRequest.motion == MotionRequest::playDead && forcePlayDead))
      tempPhase = std::move(nextPhase);
    else
      tempPhase = std::move(newPhase);

    tempPhase->setLastPhase(phase);
    phase = std::move(tempPhase);

    // If walk phase then safe information about the swing foot
    if(phase->type == MotionPhase::walk)
      motionInfo.walkPhaseIsLeftPhase = theWalkGenerator.wasLastPhaseLeftPhase(*phase);
  }

  // The calcJoints methods should not write directly into the actual JointRequest,
  // otherwise accessing theJointRequest for the old angles will have unexpected behavior.
  JointRequest newJoints;
  newJoints.angles.fill(JointAngles::ignore);

  Pose2f odometryOffset;
  const bool standAllowed = !forceSitDown && !getUp &&
                            phase->type == MotionPhase::stand && motionRequest.motion == MotionRequest::stand;
  const bool paceOwnsRequest = updatePace(newJoints, lastRequest, standAllowed);
  if(phase->type == MotionPhase::stand && motionInfo.executedPhase != MotionPhase::stand)
    motionInfo.lastStandTimeStamp = theFrameInfo.time;
  motionInfo.executedPhase = phase->type;
  if(!paceOwnsRequest)
  {
    // Calculate limbs that can be controlled independently from the body.
    // 3. calculate head angles (if current MotionPhase allows it)
    const unsigned freeLimbs = phase->freeLimbs();
    theHeadMotionGenerator.calcJoints(freeLimbs & bit(MotionPhase::head), newJoints, headMotionInfo, motionRequest, theOdometryDataPreview);
    // 4. calculate the current arm joint angles (if current MotionPhase allows it)
    calcArmJoints(Arms::left, freeLimbs & bit(MotionPhase::leftArm), newJoints);
    calcArmJoints(Arms::right, freeLimbs & bit(MotionPhase::rightArm), newJoints);

    // Create the final joint request.
    // 5. calculate the current(other) joint angles
    phase->calcJoints(motionRequest, newJoints, odometryOffset, motionInfo);
#ifdef TARGET_ROBOT
    // Use walking/configured leg stiffness during suspended PACE tests instead of WalkStiffnessRegulator's pickedUpStiffness/StandHigh override.
    if(standAllowed && isPhysicalPaceEnabled())
      applyPaceLegStiffness(newJoints.stiffnessData,
                            isPhysicalPaceStepEnabled() ? paceStep.config.legStiffnessPercent : paceLegStiffness);
#endif
  }

  if(phase->type != MotionPhase::walk)
    motionInfo.speed = Pose2f(0_deg, 0.f, 0.f);

  // Copy the new joint request into the final one (in order to convert ignore, off and useDefault).
  MotionUtilities::copy(newJoints, jointRequest, theStiffnessSettings, static_cast<Joints::Joint>(0),
                        static_cast<Joints::Joint>(Joints::numOfJoints));

  // 6. some extra handling
  // Check and clip joint angles.
#ifndef NDEBUG
  bool fail = false;
#endif
  FOREACH_ENUM(Joints::Joint, joint)
  {
    if(!std::isfinite(jointRequest.angles[joint]) || jointRequest.angles[joint] == JointAngles::ignore)
    {
#ifndef NDEBUG
      OUTPUT_ERROR("Joint " << TypeRegistry::getEnumName(joint) << " is invalid.");
      fail = true;
#endif
    }
    else if(theHeadMotionRequest.mode == HeadMotionRequest::calibrationMode && (joint == Joints::headPitch || joint == Joints::headYaw))
    {
      continue;
    }
    else
      theJointLimits.limits[joint].clamp(jointRequest.angles[joint]);
  }
#ifndef NDEBUG
  if(fail | !jointRequest.stiffnessData.isValid(false))
  {
    OUTPUT_ERROR("Active phase: " << TypeRegistry::getEnumName(phase->type));
    FAIL("Some joints are invalid.");
  }
#endif

  // Set stiffness of broken joints to 0.
  for(const Joints::Joint joint : theDamageConfigurationBody.jointsToEraseStiffness)
    jointRequest.stiffnessData.stiffnesses[joint] = 0;

  for(const Joints::Joint joint : theJointPlay.getJointsWithSensorJump(JointPlay::broken))
  {
    if(brokenJointsReducesStiffnessList.end() != std::find(brokenJointsReducesStiffnessList.begin(), brokenJointsReducesStiffnessList.end(), joint))
      jointRequest.stiffnessData.stiffnesses[joint] = std::min(jointRequest.stiffnessData.stiffnesses[joint], brokenJointAutomaticStiffness);
  }

  // Let the request of turned off joints track the measurement.
  FOREACH_ENUM(Joints::Joint, joint)
  {
    if(jointRequest.stiffnessData.stiffnesses[joint] == 0)
      jointRequest.angles[joint] = SystemCall::getMode() == SystemCall::simulatedRobot && lastRequest.angles[joint] != JointAngles::ignore && lastRequest.angles[joint] != JointAngles::off ? lastRequest.angles[joint] : theJointAngles.angles[joint];
  }

  // Set this unused timestamp.
  jointRequest.timestamp = theFrameInfo.time;

  // Construct odometry update for this frame.
  if(theFallDownState.state == FallDownState::falling || theFallDownState.state == FallDownState::fallen)
    odometryOffset.rotation = 0_deg; // Postpone rotation change until being upright again to avoid huge variances in the self locator.
  else
    odometryOffset.rotation = Angle::normalize(Rotation::Euler::getZAngle(theInertialData.orientation3D) - odometryData.rotation);
  odometryData += odometryOffset;
}

void MotionEngine::calcArmJoints(Arms::Arm arm, bool setJoints, JointRequest& jointRequest)
{
  if(!setJoints)
  {
    armMotionInfo.armMotion[arm] = ArmMotionInfo::none;
    return;
  }

  ArmMotionRequest armMotionRequest = theArmMotionRequest;
  if(theArmMotionRequest.armMotion[arm] == ArmMotionRequest::none)
  {
    if(armMotionInfo.armMotion[arm] == ArmMotionRequest::keyFrame && !armMotionInfo.isFree[arm])
    {
      armMotionRequest.armMotion[arm] = ArmMotionRequest::keyFrame;
      armMotionRequest.armKeyFrameRequest.arms[arm].motion = ArmKeyFrameRequest::reverse;
    }
  }

  switch(armMotionRequest.armMotion[arm])
  {
    case ArmMotionRequest::keyFrame:
      theArmKeyFrameGenerator.calcJoints(arm, armMotionRequest, jointRequest, armMotionInfo);
      break;
    case ArmMotionRequest::pointAt:
      thePointAtGenerator.calcJoints(arm, armMotionRequest, jointRequest, armMotionInfo);
      break;
    default:
      armMotionInfo.armMotion[arm] = ArmMotionInfo::none;
      break;
  }
}

bool PlayDeadPhase::isDone(const MotionRequest& motionRequest) const
{
  return motionRequest.motion != MotionRequest::playDead &&
         (SystemCall::getMode() == SystemCall::simulatedRobot
          || Global::getSettings().robotType == Settings::nao
          || engine.theGameState.playerState == GameState::PlayerState::penalizedManual);
}

void PlayDeadPhase::calcJoints(const MotionRequest&, JointRequest& jointRequest, Pose2f&, MotionInfo& motionInfo)
{
  jointRequest.angles = engine.theJointAngles.angles;
  jointRequest.stiffnessData.stiffnesses.fill(0);
  motionInfo.isMotionStable = false;
}

std::unique_ptr<MotionPhase> PlayDeadPhase::createNextPhase(const MotionPhase& defaultNextPhase) const
{
  if(!(std::abs(engine.theInertialData.angle.y()) < engine.uprightAngle.y() && std::abs(engine.theInertialData.angle.x()) < engine.uprightAngle.x()))
  {
    if(engine.theFrameInfo.getTimeSince(uprightWarningTimestamp) > engine.uprightWarningTime)
      SystemCall::say("Please hold my upper! body! upright");
    return std::make_unique<PlayDeadPhase>(*this, engine);
  }

  if(defaultNextPhase.type == MotionPhase::stand)
    return std::unique_ptr<MotionPhase>();
  MotionRequest request = engine.theMotionRequest;
  request.motion = MotionRequest::stand;
  request.standHigh = false;
  return engine.theStandGenerator.createPhase(request, *this);
}

void PlayDeadPhase::update()
{
  if(engine.theMotionRequest.motion == MotionRequest::playDead)
    uprightWarningTimestamp = engine.theFrameInfo.time;
}

PlayDeadPhase::PlayDeadPhase(const MotionPhase& lastPhase, const MotionEngine& engine) :
  MotionPhase(MotionPhase::playDead),
  engine(engine)
{
  if(lastPhase.type == MotionPhase::playDead)
  {
    const auto& lastPlayDeadPhase = static_cast<const PlayDeadPhase&>(lastPhase);
    uprightWarningTimestamp = engine.theFrameInfo.getTimeSince(lastPlayDeadPhase.uprightWarningTimestamp) > engine.uprightWarningTime ?
                              engine.theFrameInfo.time :
                              lastPlayDeadPhase.uprightWarningTimestamp;
  }
}

bool MotionEngine::updatePace(JointRequest& output, const JointRequest& previous, bool standAllowed)
{
#ifdef TARGET_ROBOT
  return updatePhysicalPace(output, previous, standAllowed);
#else
  using namespace PaceSweep;
  if(Global::getSettings().scenario != "NaoRL" || SystemCall::getMode() != SystemCall::simulatedRobot)
    return false;

  constexpr std::array<Joints::Joint, candidate.size()> joints = {
    Joints::lHipYawPitch, Joints::lHipRoll, Joints::lHipPitch, Joints::lKneePitch, Joints::lAnklePitch,
    Joints::lAnkleRoll, Joints::rHipRoll, Joints::rHipPitch, Joints::rKneePitch,
    Joints::rAnklePitch, Joints::rAnkleRoll
  };

  paceFrame.frameTime = theFrameInfo.time;
  paceFrame.ownsRequest = false;
  paceFrame.envelope = 0.f;
  paceFrame.frequencyHz = 0.f;
  int selectedJoint = -1;
  float endHz = 2.f;
  MODIFY("module:MotionEngine:paceJoint", selectedJoint);
  MODIFY("module:MotionEngine:paceEndHz", endHz);
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStart")
  {
    if(paceFrame.state == idle && standAllowed)
    {
      paceJoint = selectedJoint;
      paceEndHz = endHz;
      paceFrame.state = prepare;
      paceStart = theFrameInfo.time;
      paceInitial = previous;
      paceInitial.stiffnessData = theStiffnessSettings;
      applyPaceLegStiffness(paceInitial.stiffnessData);
      paceFrame.generated = paceInitial;
    }
  }
  if(paceFrame.state == idle || paceFrame.state == error)
    return false;

  paceFrame.experimentTime = static_cast<float>(theFrameInfo.time - paceStart) * 0.001f;
  if(!standAllowed)
  {
    paceFrame.state = PaceSweep::abort;
    paceFrame.reason = 1; // MotionEngine safety or stand ownership changed.
    return false;
  }

  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceAbort")
  {
    paceFrame.state = PaceSweep::abort;
    paceFrame.reason = 2; // Operator requested hold.
  }
  if(paceFrame.state == PaceSweep::abort || paceFrame.state == finished)
  {
    if(paceFrame.reason == 1)
      return false;
    output = paceFrame.generated;
    paceFrame.ownsRequest = true;
    return true;
  }

  if(paceFrame.state == prepare)
  {
    bool valid = (paceEndHz == 2.f || paceEndHz == 4.f || paceEndHz == 6.f) &&
                 paceJoint >= -1 && paceJoint < static_cast<int>(joints.size());
    for(size_t i = 0; i < joints.size(); ++i)
    {
      const auto joint = joints[i];
      const auto& limit = theJointLimits.limits[joint];
      const auto& spec = candidate[i];
      valid = valid && paceInitial.stiffnessData.stiffnesses[joint] > 0 &&
              std::isfinite(paceInitial.angles[joint]) && limit.isInside(paceInitial.angles[joint]) &&
              spec.center - spec.amplitude >= limit.min && spec.center + spec.amplitude <= limit.max;
    }
    if(!valid)
    {
      paceFrame.state = error;
      paceFrame.reason = 3;
      return false;
    }
  }

  const auto t = paceFrame.experimentTime;
  constexpr float moveSeconds = 4.f;
  constexpr float preSeconds = 3.f;
  constexpr float returnSeconds = 4.f;
  constexpr float postSeconds = 3.f;
  if(t >= moveSeconds && !paceReady)
  {
    bool stable = theInertialData.gyro.cast<float>().norm() <= 0.02f;
    for(size_t i = 0; i < joints.size(); ++i)
      stable = stable && std::abs(static_cast<double>(theJointAngles.angles[joints[i]]) - candidate[i].center) <= 0.05;
    if(!stable)
      paceStableSince = 0;
    else if(!paceStableSince)
      paceStableSince = theFrameInfo.time;
    else if(theFrameInfo.time - paceStableSince >= 2000)
      paceReady = theFrameInfo.time;
    if(!paceReady && t >= moveSeconds + 10.f)
    {
      paceFrame.state = PaceSweep::abort;
      paceFrame.reason = 4; // Simulator did not settle.
      output = paceFrame.generated;
      paceFrame.ownsRequest = true;
      return true;
    }
  }
  const auto sweepStart = paceReady ? (paceReady - paceStart) * 0.001 + preSeconds :
                                    std::numeric_limits<double>::infinity();
  const auto returnStart = sweepStart + duration;
  const auto postStart = returnStart + returnSeconds;
  const auto sweepTime = t - sweepStart;
  output = paceInitial;

  if(t > 0.f && t < moveSeconds)
    paceFrame.state = moveToInitialPose;
  else if(t >= moveSeconds && !paceReady)
    paceFrame.state = stableCheck;
  else if(paceReady && t < sweepStart)
    paceFrame.state = preRecord;
  else if(t >= sweepStart && t < returnStart)
    paceFrame.state = excitation;
  else if(t >= returnStart && t < postStart)
    paceFrame.state = returnToInitialPose;
  else if(t >= postStart)
    paceFrame.state = t < postStart + postSeconds ? postRecord : finished;

  if(paceFrame.state == excitation)
  {
    paceFrame.envelope = static_cast<float>(envelope(sweepTime));
    paceFrame.frequencyHz = static_cast<float>(startHz + (paceEndHz - startHz) * sweepTime / duration);
  }
  for(size_t i = 0; i < joints.size(); ++i)
  {
    const auto joint = joints[i];
    const auto& spec = candidate[i];
    if(paceFrame.state == excitation && (paceJoint < 0 || paceJoint == static_cast<int>(i)))
      output.angles[joint] = static_cast<float>(target(spec, sweepTime, paceEndHz));
    else
    {
      const double blend = smooth(t / moveSeconds) * (1. - smooth((t - returnStart) / returnSeconds));
      const double initial = paceInitial.angles[joint];
      output.angles[joint] = static_cast<float>(initial + blend * (spec.center - initial));
    }
  }
  output.angles[Joints::rHipYawPitch] = output.angles[Joints::lHipYawPitch];
  output.stiffnessData.stiffnesses[Joints::rHipYawPitch] = output.stiffnessData.stiffnesses[Joints::lHipYawPitch];
  paceFrame.generated = output;
  paceFrame.ownsRequest = true;
  return true;
#endif
}

#ifdef TARGET_ROBOT
bool MotionEngine::updatePhysicalStep(JointRequest& output, const JointRequest& previous, bool standAllowed)
{
  using namespace PaceStep;
  constexpr std::array<Joints::Joint, numActuators> actuators = {
    Joints::lHipYawPitch, Joints::lHipRoll, Joints::lHipPitch, Joints::lKneePitch, Joints::lAnklePitch,
    Joints::lAnkleRoll, Joints::rHipRoll, Joints::rHipPitch, Joints::rKneePitch, Joints::rAnklePitch, Joints::rAnkleRoll
  };

  const auto reloadConfig = [&]()
  {
    const char* envPath = std::getenv("BH_NAORL_PACE_STEP_CONFIG");
    const std::string cfgPath = envPath && envPath[0] ? std::string(envPath)
                                                      : std::string(File::getBHDir()) + "/Config/Scenarios/NaoRL/paceStep.cfg";
    Config cfg;
    paceStepConfigLoaded = loadConfigFile(cfgPath, cfg);
    paceStep.config = cfg;
    for(std::size_t i = 0; i < numActuators; ++i)
    {
      const auto& lim = theJointLimits.limits[actuators[i]];
      paceStep.limits[i] = {static_cast<double>(lim.min), static_cast<double>(lim.max)};
    }
    paceStepConfigAttempted = true;
  };

  if(!paceStepConfigAttempted)
    reloadConfig();

  const unsigned now = theFrameInfo.time;
  paceFrame.frameTime = now;
  paceFrame.stepMode = true;
  paceFrame.ownsRequest = false;
  paceFrame.envelope = 0.f;
  paceFrame.frequencyHz = 0.f;
  paceFrame.stepReference.fill(0.f);
  for(std::size_t i = 0; i < numActuators; ++i)
    paceFrame.stepReference[actuators[i]] = static_cast<float>(paceStep.config.referenceAnglesRad[i]);
  paceFrame.stepReference[Joints::rHipYawPitch] = paceFrame.stepReference[Joints::lHipYawPitch];

  // Debug parameter selection (uses standard B-Human DebugRequest protocol).
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectJoint0") paceStepCmdJoint = 0;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectJoint1") paceStepCmdJoint = 1;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectJoint2") paceStepCmdJoint = 2;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectJoint3") paceStepCmdJoint = 3;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectJoint4") paceStepCmdJoint = 4;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectJoint5") paceStepCmdJoint = 5;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectJoint6") paceStepCmdJoint = 6;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectJoint7") paceStepCmdJoint = 7;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectJoint8") paceStepCmdJoint = 8;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectJoint9") paceStepCmdJoint = 9;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectJoint10") paceStepCmdJoint = 10;

  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectAmpAll") paceStepCmdAmpIdx = -1;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectAmp0") paceStepCmdAmpIdx = 0;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectAmp1") paceStepCmdAmpIdx = 1;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectAmp2") paceStepCmdAmpIdx = 2;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectAmp3") paceStepCmdAmpIdx = 3;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectAmp4") paceStepCmdAmpIdx = 4;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectAmp5") paceStepCmdAmpIdx = 5;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectAmp6") paceStepCmdAmpIdx = 6;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepSelectAmp7") paceStepCmdAmpIdx = 7;

  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepRepeats1") paceStepCmdRepeats = 1;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepRepeatsConfig") paceStepCmdRepeats = 0;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepAutoRecoverOn") paceStepCmdAutoRecover = true;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepAutoRecoverOff") paceStepCmdAutoRecover = false;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepReloadConfig")
  {
    if(paceStep.phase == PaceStep::idle || paceStep.phase == PaceStep::finished)
      reloadConfig();
  }
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepKeepAlive")
    paceStep.refreshLease(now);

  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepStatus")
  {
    const double curAmp = (paceStep.ampCursor < paceStep.activeAmplitudesDeg.size()) ? paceStep.activeAmplitudesDeg[paceStep.ampCursor] : 0.;
    OUTPUT_TEXT("PACE_STEP " << static_cast<unsigned>(paceStep.phase) << " " << paceStep.reason << " "
                << paceStep.faultMask << " " << static_cast<int>(standAllowed) << " "
                << paceStep.activeJointIndex << " " << paceStep.trialId << " " << paceStep.stepId << " "
                << paceStep.repeatCursor << " " << static_cast<unsigned>(paceStep.stepType) << " "
                << curAmp << " " << static_cast<int>(paceStepConfigLoaded) << " "
                << paceStep.config.legStiffnessPercent);
  }

  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepPause")
    paceStep.requestPause();
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepAbort")
    paceStep.requestAbort();
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepRecover")
    paceStep.requestRecover(now);

  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStepStart")
  {
    const bool leaseOk = paceStep.leaseTimeMs != 0 && now >= paceStep.leaseTimeMs &&
                         now - paceStep.leaseTimeMs <= paceStep.config.safety.watchdogTimeoutMs;
    if(standAllowed && leaseOk && paceStep.canAcceptTrial())
    {
      bool validPrev = previous.stiffnessData.stiffnesses[Joints::lShoulderRoll] > 0 &&
                       previous.stiffnessData.stiffnesses[Joints::rShoulderRoll] > 0 &&
                       std::isfinite(previous.angles[Joints::lShoulderRoll]) &&
                       std::isfinite(previous.angles[Joints::rShoulderRoll]);
      std::array<double, numActuators> curLegs{};
      for(std::size_t i = 0; i < numActuators; ++i)
      {
        const auto joint = actuators[i];
        validPrev = validPrev && previous.stiffnessData.stiffnesses[joint] > 0 &&
                    std::isfinite(previous.angles[joint]) &&
                    theJointLimits.limits[joint].isInside(previous.angles[joint]);
        curLegs[i] = static_cast<double>(previous.angles[joint]);
      }
      if(validPrev)
      {
        if(!paceStep.initializedAtReference)
        {
          paceInitial = previous;
          paceInitial.stiffnessData = theStiffnessSettings;
          applyPaceLegStiffness(paceInitial.stiffnessData, paceStep.config.legStiffnessPercent);
        }
        TrialRequest req;
        req.jointIndex = paceStepCmdJoint;
        req.amplitudeIndex = paceStepCmdAmpIdx;
        req.repeats = paceStepCmdRepeats;
        req.autoRecover = paceStepCmdAutoRecover;
        paceStep.startTrial(req, curLegs,
                            static_cast<double>(previous.angles[Joints::lShoulderRoll]),
                            static_cast<double>(previous.angles[Joints::rShoulderRoll]),
                            now);
      }
    }
  }

  if(paceStep.phase == PaceStep::idle)
    return false;

  SensorSnapshot snap;
  snap.nowMs = now;
  snap.standAllowed = standAllowed &&
                      theFallDownState.state != FallDownState::falling &&
                      theFallDownState.state != FallDownState::fallen &&
                      theFallDownState.state != FallDownState::squatting;

  auto& board = Blackboard::getInstance();
  if(board.exists("FsrSensorData") && board.exists("JointSensorData"))
  {
    const auto& fsr = static_cast<const FsrSensorData&>(board["FsrSensorData"]);
    const auto& sensors = static_cast<const JointSensorData&>(board["JointSensorData"]);
    snap.sensorsFresh = (sensors.timestamp == now);
    snap.fsrLeftKg = static_cast<double>(fsr.totals[Legs::left]);
    snap.fsrRightKg = static_cast<double>(fsr.totals[Legs::right]);
    snap.rollRad = static_cast<double>(theInertialData.angle.x());
    snap.pitchRad = static_cast<double>(theInertialData.angle.y());
    snap.gyroNormRadS = static_cast<double>(theInertialData.gyro.cast<float>().norm());
    for(std::size_t i = 0; i < numActuators; ++i)
    {
      const auto joint = actuators[i];
      snap.actualRad[i] = static_cast<double>(theJointAngles.angles[joint]);
      snap.previousTargetRad[i] = static_cast<double>(previous.angles[joint]);
      snap.temperatureC[i] = static_cast<int>(sensors.temperatures[joint]);
      snap.currentMa[i] = static_cast<int>(sensors.currents[joint]);
      snap.statusRegular[i] = (sensors.status[joint] == JointSensorData::regular) ? 1 : 0;
    }
  }
  else
  {
    snap.sensorsFresh = false;
  }

  const FrameOutput res = paceStep.update(snap);

  paceFrame.state = static_cast<unsigned>(res.phase);
  paceFrame.stepPhase = static_cast<unsigned>(res.phase);
  paceFrame.stepType = static_cast<unsigned>(res.stepType);
  paceFrame.stepId = res.stepId;
  paceFrame.stepTrialId = res.trialId;
  paceFrame.stepRepeatId = res.repeatId;
  paceFrame.stepDirection = res.direction;
  paceFrame.stepAmplitudeDeg = static_cast<float>(res.amplitudeDeg);
  paceFrame.stepHoldFrame = res.holdFrame;
  paceFrame.stepHoldTarget = res.holdTarget;
  paceFrame.stepFaultMask = res.faultMask;
  paceFrame.reason = res.reason;
  paceFrame.activeTrialIndex = res.activeJointIndex;
  paceFrame.experimentTime = static_cast<float>(res.experimentTimeS);
  paceFrame.ownsRequest = res.ownsRequest;

  if(!res.ownsRequest)
    return false;

  output = paceInitial;
  for(std::size_t i = 0; i < numActuators; ++i)
    output.angles[actuators[i]] = static_cast<float>(res.legTargetsRad[i]);
  output.angles[Joints::rHipYawPitch] = output.angles[Joints::lHipYawPitch];
  output.stiffnessData.stiffnesses[Joints::rHipYawPitch] = output.stiffnessData.stiffnesses[Joints::lHipYawPitch];
  output.angles[Joints::lShoulderRoll] = static_cast<float>(res.leftShoulderRollRad);
  output.angles[Joints::rShoulderRoll] = static_cast<float>(res.rightShoulderRollRad);
  paceFrame.generated = output;
  return true;
}

bool MotionEngine::updatePhysicalPace(JointRequest& output, const JointRequest& previous, bool standAllowed)
{
  if(isPhysicalPaceStepEnabled())
    return updatePhysicalStep(output, previous, standAllowed);

  using namespace PaceSweep;
  static const bool sequence = std::getenv("BH_NAORL_PACE_LEG_SEQUENCE") != nullptr;
  static const bool simultaneous = std::getenv("BH_NAORL_PACE_FORMAL") != nullptr;
  static const bool formalSequence = std::getenv("BH_NAORL_PACE_FORMAL_SEQUENCE") != nullptr;
  static const bool formal = simultaneous || formalSequence;
  if(!isPhysicalPaceEnabled())
    return false;

  constexpr std::array<Joints::Joint, jointNames.size()> actuators = {
    Joints::lHipYawPitch, Joints::lHipRoll, Joints::lHipPitch, Joints::lKneePitch, Joints::lAnklePitch,
    Joints::lAnkleRoll, Joints::rHipRoll, Joints::rHipPitch, Joints::rKneePitch, Joints::rAnklePitch, Joints::rAnkleRoll
  };
  const size_t index = sequence ? pacePhysicalIndex : 3;
  const auto activeJoint = actuators[index];
  const unsigned now = theFrameInfo.time;
  paceFrame.frameTime = now;
  paceFrame.envelope = 0.f;
  paceFrame.frequencyHz = 0.f;
  paceFrame.ownsRequest = false;

  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceLeftKneeStatus")
    OUTPUT_TEXT("PACE_LEFT_KNEE " << paceFrame.state << " " << paceFrame.reason << " "
                << static_cast<int>(standAllowed) << " " << (formal ? paceFrame.activeTrialIndex : static_cast<int>(index))
                << " " << static_cast<int>(sequence || formalSequence) << " " << static_cast<int>(formal));
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceLeftKneeKeepAlive")
    paceLease = now;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceStartLeftKnee")
  {
    // Retry only a run that never took ownership of the pose.
    const bool canStart = paceFrame.state == idle || (paceFrame.state == error && !paceReady);
    if(canStart && standAllowed && paceLease && now - paceLease <= 750)
    {
      paceFrame.state = stableCheck;
      paceFrame.reason = 0;
      paceStableSince = 0;
      paceStart = now;
      paceLastFrame = now;
    }
  }
  if(paceFrame.state == idle || paceFrame.state == error)
    return false;

  paceFrame.activeTrialIndex = formal ? -1 : static_cast<int>(index);
  paceFrame.experimentTime = static_cast<float>((now - paceStart) * .001);
  const unsigned frameGap = now - paceLastFrame;
  paceLastFrame = now;
  // Existing fall, disconnect, sit-down, and intentional motion requests take precedence.
  if(!standAllowed || theFallDownState.state == FallDownState::falling ||
     theFallDownState.state == FallDownState::fallen ||
     theFallDownState.state == FallDownState::squatting)
  {
    paceFrame.state = PaceSweep::abort;
    paceFrame.reason = 1;
    return false;
  }

  const bool ownsPose = paceReady != 0;
  DEBUG_RESPONSE_ONCE("module:MotionEngine:paceAbortLeftKnee")
  {
    paceFrame.state = PaceSweep::abort;
    paceFrame.reason = 2;
  }
  const auto hold = [&]()
  {
    if(!ownsPose || paceFrame.reason == 1)
      return false;
    output = paceFrame.generated;
    paceFrame.ownsRequest = true;
    return true;
  };
  if(paceFrame.state == PaceSweep::abort || paceFrame.state == finished)
    return hold();
  if(now - paceLease > 750)
  {
    paceFrame.state = PaceSweep::abort;
    paceFrame.reason = 6;
    return hold();
  }

  if(formal)
  {
    static const char* scheme = std::getenv("BH_NAORL_PACE_PHASE_SCHEME");
    const auto phase = formalSequence ? FormalPhase::sequential :
                       scheme && scheme[0] == 'A' && scheme[1] == '\0' ? FormalPhase::schemeA : FormalPhase::schemeB;
    if(!ownsPose)
    {
      const auto validCommand = [&](Joints::Joint joint)
      {
        return previous.stiffnessData.stiffnesses[joint] > 0 &&
               theStiffnessSettings.stiffnesses[joint] > 0 &&
               std::isfinite(previous.angles[joint]) &&
               theJointLimits.limits[joint].isInside(previous.angles[joint]);
      };
      bool valid = validCommand(Joints::lShoulderRoll) && validCommand(Joints::rShoulderRoll) &&
                   theJointLimits.limits[Joints::lShoulderRoll].isInside(static_cast<float>(formalShoulderRoll)) &&
                   theJointLimits.limits[Joints::rShoulderRoll].isInside(static_cast<float>(-formalShoulderRoll));
      for(size_t i = 0; i < actuators.size(); ++i)
      {
        const auto joint = actuators[i];
        const auto spec = formalJoint(i, phase);
        const auto& limit = theJointLimits.limits[joint];
        valid = valid && validCommand(joint) &&
                spec.center - spec.amplitude >= limit.min &&
                spec.center + spec.amplitude <= limit.max;
      }
      if(!valid)
      {
        paceFrame.state = error;
        paceFrame.reason = 3;
        return false;
      }

      // The operator confirms the fixture and starting condition before sending Start.
      paceReady = now;
      paceInitial = previous;
      paceInitial.stiffnessData = theStiffnessSettings;
      applyPaceLegStiffness(paceInitial.stiffnessData);
    }
    const double elapsed = (now - paceReady) * .001;
    const auto frame = formalFrame(elapsed, formalSequence);
    output = paceInitial;
    paceFrame.state = frame.state;
    paceFrame.activeTrialIndex = frame.index;
    if(frame.state == excitation)
    {
      const double sweepDuration = formalSequence ? duration : formalDuration;
      paceFrame.envelope = static_cast<float>(envelope(frame.sweepTime, sweepDuration));
      const double endHz = formalSequence ? formalSequenceEndHz : formalEndHz;
      paceFrame.frequencyHz = static_cast<float>(startHz + (endHz - startHz) * frame.sweepTime / sweepDuration);
    }
    for(size_t i = 0; i < actuators.size(); ++i)
    {
      const auto joint = actuators[i];
      output.angles[joint] = static_cast<float>(formalTarget(i, elapsed, static_cast<double>(paceInitial.angles[joint]), frame, phase));
    }
    output.angles[Joints::rHipYawPitch] = output.angles[Joints::lHipYawPitch];
    for(const auto joint : {Joints::lShoulderRoll, Joints::rShoulderRoll})
    {
      const double outward = joint == Joints::lShoulderRoll ? formalShoulderRoll : -formalShoulderRoll;
      output.angles[joint] = static_cast<float>(formalArmTarget(elapsed, static_cast<double>(paceInitial.angles[joint]), outward, frame));
    }
    paceFrame.generated = output;
    paceFrame.ownsRequest = true;
    return true;
  }

  auto& board = Blackboard::getInstance();
  if(!board.exists("FsrSensorData") || !board.exists("JointSensorData"))
  {
    paceFrame.state = PaceSweep::abort;
    paceFrame.reason = 5;
    return hold();
  }
  const auto& fsr = static_cast<const FsrSensorData&>(board["FsrSensorData"]);
  const auto& sensors = static_cast<const JointSensorData&>(board["JointSensorData"]);
  const Angle actual = theJointAngles.angles[activeJoint];
  const Angle requested = previous.angles[activeJoint];
  const auto& jointLimit = theJointLimits.limits[activeJoint];
  const Angle roll = theInertialData.angle.x();
  const Angle pitch = theInertialData.angle.y();
  const float gyro = theInertialData.gyro.cast<float>().norm();
  const bool jointValid = sensors.timestamp == now &&
                         sensors.status[activeJoint] == JointSensorData::regular &&
                         sensors.temperatures[activeJoint] > 0 && sensors.temperatures[activeJoint] <= 60 &&
                         std::abs(static_cast<int>(sensors.currents[activeJoint])) <= 1200 &&
                         previous.stiffnessData.stiffnesses[activeJoint] > 0 &&
                         std::isfinite(actual) && std::isfinite(requested) &&
                         jointLimit.isInside(actual) && jointLimit.isInside(requested);
  const bool noContact = std::all_of(fsr.totals.begin(), fsr.totals.end(), [](float total)
  {
    return std::isfinite(total) && std::abs(total) <= .15f;
  });
  const bool upright = std::abs(roll) <= 7_deg && std::abs(pitch) <= 7_deg;

  if(!ownsPose)
  {
    const bool settled = jointValid && noContact && upright && gyro <= .04f && frameGap <= 50 &&
                         std::abs(actual - requested) <= .25_deg &&
                         jointLimit.isInside(actual - 1_deg) && jointLimit.isInside(actual + 1_deg);
    if(!settled)
      paceStableSince = 0;
    else if(!paceStableSince)
      paceStableSince = now;
    else if(now - paceStableSince >= 2000)
    {
      paceReady = now;
      paceInitial = previous;
      paceInitial.stiffnessData = theStiffnessSettings;
      applyPaceLegStiffness(paceInitial.stiffnessData);
      paceFrame.generated = paceInitial;
      paceJointCenter = actual;
      paceReferenceRoll = roll;
      paceReferencePitch = pitch;
      paceFrame.state = moveToInitialPose;
      output = paceInitial;
      paceFrame.ownsRequest = true;
      return true;
    }
    if(now - paceStart >= 10000)
    {
      paceFrame.state = error;
      paceFrame.reason = 4;
    }
    return false;
  }

  if(!jointValid || !noContact || !upright || !(gyro <= .15f) || frameGap > 50 ||
     std::abs(roll - paceReferenceRoll) > 1_deg || std::abs(pitch - paceReferencePitch) > 1_deg ||
     std::abs(actual - requested) > 2_deg)
  {
    paceFrame.state = PaceSweep::abort;
    paceFrame.reason = 5;
    return hold();
  }

  const double elapsed = (now - paceReady) * .001;
  const double t = elapsed - trialSweepStart;
  output = paceInitial;
  const double initial = static_cast<double>(paceInitial.angles[activeJoint]);
  const double center = static_cast<double>(paceJointCenter);
  if(elapsed < trialCenterSeconds)
  {
    paceFrame.state = moveToInitialPose;
    output.angles[activeJoint] = static_cast<float>(initial + smooth(elapsed / trialCenterSeconds) * (center - initial));
  }
  else if(t < 0.)
  {
    paceFrame.state = preRecord;
    output.angles[activeJoint] = paceJointCenter;
  }
  else if(t < duration)
  {
    paceFrame.state = excitation;
    const Joint joint{center, trialAmplitude, 0., 1.};
    output.angles[activeJoint] = static_cast<float>(target(joint, t, trialEndHz));
    paceFrame.envelope = static_cast<float>(envelope(t));
    paceFrame.frequencyHz = static_cast<float>(startHz + (trialEndHz - startHz) * t / duration);
  }
  else if(sequence && elapsed < trialPostStart)
  {
    paceFrame.state = returnToInitialPose;
    const double blend = smooth((elapsed - trialReturnStart) / trialReturnSeconds);
    output.angles[activeJoint] = static_cast<float>(center + blend * (initial - center));
  }
  else if(sequence && elapsed >= trialSlotSeconds && index + 1 < actuators.size())
  {
    const auto next = actuators[index + 1];
    const Angle nextMeasured = theJointAngles.angles[next];
    const auto& nextLimit = theJointLimits.limits[next];
    // The next slot starts at the same whole-body reference used throughout the pause.
    if(std::abs(nextMeasured - paceInitial.angles[next]) > .25_deg ||
       !(gyro <= .04f) ||
       !nextLimit.isInside(nextMeasured - 1_deg) || !nextLimit.isInside(nextMeasured + 1_deg) ||
       paceInitial.stiffnessData.stiffnesses[next] <= 0 ||
       sensors.status[next] != JointSensorData::regular ||
       sensors.temperatures[next] == 0 || sensors.temperatures[next] > 60 ||
       std::abs(static_cast<int>(sensors.currents[next])) > 1200)
    {
      paceFrame.state = PaceSweep::abort;
      paceFrame.reason = 7;
      return hold();
    }
    ++pacePhysicalIndex;
    paceReady = now;
    paceJointCenter = nextMeasured;
    paceFrame.activeTrialIndex = static_cast<int>(pacePhysicalIndex);
    paceFrame.state = moveToInitialPose;
  }
  else
  {
    const double end = sequence ? trialSlotSeconds : trialSweepStart + duration + trialPostSeconds;
    paceFrame.state = elapsed < end ? postRecord : finished;
    if(!sequence)
      output.angles[activeJoint] = paceJointCenter;
  }

  if(activeJoint == Joints::lHipYawPitch)
    output.angles[Joints::rHipYawPitch] = output.angles[Joints::lHipYawPitch];
  paceFrame.generated = output;
  paceFrame.ownsRequest = true;
  return true;
}
#endif
