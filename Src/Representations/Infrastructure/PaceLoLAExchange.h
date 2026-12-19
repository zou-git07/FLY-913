#pragma once

#include "Representations/Infrastructure/JointAngles.h"

/** Filled at the socket boundary, after Motion modules and before Logger. */
STREAMABLE(PaceLoLAExchange,
{,
  (unsigned)(0) sensorSequence,
  (unsigned)(0) commandSequence,
  (unsigned)(0) motionFrameTime,
  (double)(0.) receiveUs,
  (double)(0.) sendBeginUs,
  (double)(0.) sendEndUs,
  (unsigned)(0) receiveSec,
  (unsigned)(0) receiveNsec,
  (unsigned)(0) sendBeginSec,
  (unsigned)(0) sendBeginNsec,
  (unsigned)(0) sendEndSec,
  (unsigned)(0) sendEndNsec,
  (bool)(false) freshFeedback,
  (bool)(false) jointStatusAvailable,
  (bool)(false) completeSend,
  (ENUM_INDEXED_ARRAY(float, Joints::Joint)) rawPosition,
  (ENUM_INDEXED_ARRAY(float, Joints::Joint)) rawTarget,
  (ENUM_INDEXED_ARRAY(float, Joints::Joint)) normalizedStiffness,
});
