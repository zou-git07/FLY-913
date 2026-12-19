#pragma once

#include "Representations/Infrastructure/JointRequest.h"

STREAMABLE(PaceMotionFrame,
{,
  (unsigned)(0) frameTime,
  (unsigned)(0) state,
  (float)(0.f) experimentTime,
  (float)(0.f) envelope,
  (float)(0.f) frequencyHz,
  (unsigned)(0) reason,
  (bool)(false) ownsRequest,
  (JointRequest) generated,
  (int)(-1) activeTrialIndex,
  // Step response mode metadata (unused / default when running Chirp modes).
  (bool)(false) stepMode,
  (unsigned)(0) stepPhase,
  (unsigned)(0) stepType,
  (unsigned)(0) stepId,
  (unsigned)(0) stepTrialId,
  (unsigned)(0) stepRepeatId,
  (int)(0) stepDirection,
  (float)(0.f) stepAmplitudeDeg,
  (unsigned)(0) stepHoldFrame,
  (unsigned)(0) stepHoldTarget,
  (unsigned)(0) stepFaultMask,
  (ENUM_INDEXED_ARRAY(float, Joints::Joint)) stepReference,
});
