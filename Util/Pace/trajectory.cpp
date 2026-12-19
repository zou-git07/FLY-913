#include "Tools/Motion/PaceSweep.h"
#include <iomanip>
#include <iostream>
#include <string_view>

int main(int argc, char** argv)
{
  using namespace PaceSweep;
  if(argc < 2 || argc > 3)
  {
    std::cerr << "Usage: trajectory identification|validation|left-knee|leg-sequence|formal|formal-full|formal-sequence [A|B]\n";
    return 2;
  }
  const std::string_view mode = argv[1];
  const bool validation = mode == "validation";
  const bool leftKnee = mode == "left-knee";
  const bool sequence = mode == "leg-sequence";
  const bool formalSequence = mode == "formal-sequence";
  const bool formalFull = mode == "formal-full" || formalSequence;
  const bool formal = mode == "formal" || formalFull;
  if(!validation && !leftKnee && !sequence && !formal && mode != "identification")
    return 2;
  const std::string_view scheme = argc == 3 ? argv[2] : "B";
  if((argc == 3 && (!formal || formalSequence)) || (scheme != "A" && scheme != "B"))
    return 2;
  const auto phase = formalSequence ? FormalPhase::sequential :
                     scheme == "A" ? FormalPhase::schemeA : FormalPhase::schemeB;
  const double endHz = leftKnee || sequence ? trialEndHz : validation ? 1.6 : formalSequence ? formalSequenceEndHz : formal ? formalEndHz : 2.;
  const double sweepDuration = formal && !formalSequence ? formalDuration : duration;
  constexpr auto names = jointNames;
  std::cout << "time_s,state,envelope,frequency_hz";
  for(const auto* name : names)
    std::cout << ',' << name;
  if(sequence || formalSequence)
    std::cout << ",active_joint_index";
  if(formalFull)
    std::cout << ",LShoulderRoll,RShoulderRoll";
  std::cout << '\n' << std::setprecision(12);
  constexpr double dt = .012;
  const int finalFrame = formalFull ? static_cast<int>(std::ceil((formalSequence ? formalSequenceEnd : formalEnd) / dt)) :
                         sequence ? static_cast<int>(std::llround(trialSlotSeconds * names.size() / dt)) :
                         formal ? static_cast<int>(std::ceil((sweepDuration + 6.) / dt)) - 1 : 3000;
  for(int i = 0; i <= finalFrame; ++i)
  {
    const double time = i * dt;
    const auto slot = std::min(static_cast<size_t>(time / trialSlotSeconds), names.size() - 1);
    const double elapsed = time - slot * trialSlotSeconds;
    const auto frame = formalFrame(time, formalSequence);
    const double t = formalFull ? frame.sweepTime : sequence ? elapsed - trialSweepStart : time - 3.;
    const auto state = formalFull ? frame.state :
      sequence ?
      (elapsed < trialCenterSeconds ? moveToInitialPose : t < 0. ? preRecord :
       t < duration ? excitation : elapsed < trialPostStart ? returnToInitialPose : postRecord) :
      (i < 250 ? preRecord : t < sweepDuration ? excitation : postRecord);
    const bool sweep = state == excitation;
    std::cout << time << ',' << state << ',' << (sweep ? envelope(t, sweepDuration) : 0.)
              << ',' << (sweep ? startHz + (endHz - startHz) * t / sweepDuration : 0.);
    for(size_t j = 0; j < candidate.size(); ++j)
    {
      auto joint = formal ? formalJoint(j, phase) : candidate[j];
      if(sequence || leftKnee)
      {
        // Centers are offline model references. Hardware would use its stable pose.
        joint.amplitude = (sequence ? j == slot : std::string_view(names[j]) == "LKneePitch") ? trialAmplitude : 0.;
        joint.phase = 0.;
      }
      else if(validation)
      {
        joint.amplitude *= .8;
        joint.phase += .5;
      }
      std::cout << ',' << (formalFull ? formalTarget(j, time, formalStandingReference[j], frame, phase) :
                           sweep ? target(joint, t, endHz, sweepDuration) : joint.center);
    }
    if(sequence || formalSequence)
      std::cout << ',' << (formalSequence ? frame.index : static_cast<int>(slot));
    if(formalFull)
      std::cout << ',' << formalArmTarget(time, .09353, formalShoulderRoll, frame)
                << ',' << formalArmTarget(time, -.09822, -formalShoulderRoll, frame);
    std::cout << '\n';
  }
}
