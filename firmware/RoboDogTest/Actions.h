// FS90 action sequencer. Call tick once per 20 ms PWM command frame.
#pragma once
#include "Motion.h"
#include "ActionFrames.h"

enum class ActionId { Run, Crouch, Bow, Paw };

struct ActionPlayer {
  void start(ActionId id, const float current[8], int cycles = 8) {
    action = id;
    at = 0;
    for (int j = 0; j < 8; ++j) from[j] = current[j];
    switch (action) {
      case ActionId::Run:    select(runFrames); break;
      case ActionId::Crouch: select(crouchFrames); break;
      case ActionId::Bow:    select(bowFrames); break;
      case ActionId::Paw:    select(pawFrames); break;
    }
    cycles = cycles < 1 ? 1 : cycles > 40 ? 40 : cycles;
    motionTicks = frames * (action == ActionId::Run ? cycles + 2 : 1);
  }
  bool tick(float out[8]) {
    if (!table || at >= actionEntryTicks + motionTicks) {
      for (int j = 0; j < 8; ++j) out[j] = homePose[j];
      return true;
    }
    const int frame = at++ - actionEntryTicks;
    if (frame < 0) {
      const float gain = smooth(float(at) / actionEntryTicks);
      for (int j = 0; j < 8; ++j) out[j] = from[j] + gain * (homePose[j] - from[j]);
    } else {
      const float gain = action == ActionId::Run ?
        smooth(fminf(1.f, fminf(float(frame+1) / frames, float(motionTicks-1-frame) / frames))) : 1.f;
      const auto &row = table[frame % frames];
      for (int j = 0; j < 8; ++j) out[j] = homePose[j] + gain * (.01f * row[j] - homePose[j]);
    }
    return at == actionEntryTicks + motionTicks;
  }
 private:
  ActionId action = ActionId::Run;
  float from[8]{};
  const int16_t (*table)[8] = nullptr;
  int at = 0, frames = 0, motionTicks = 0;
  template <unsigned N> void select(const int16_t (&rows)[N][8]) { table=rows; frames=N; }
  static float smooth(float value) { return value * value * (3.f - 2.f * value); }
};
