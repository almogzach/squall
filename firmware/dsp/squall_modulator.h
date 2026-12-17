// Copyright 2026 The Squall authors.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
//
// See http://creativecommons.org/licenses/MIT/ for more information.
//
// -----------------------------------------------------------------------------
//
// Squall modulation layer: clock tracker, Branch and Bend generators, Sonar
// gate. It runs in the audio interrupt, between the stock trigger generator and
// the stock granular processor, and only writes per-grain instructions
// (GrainMod) into the trigger stream. With every parameter assigned to Random,
// or every attenurandomizer at noon or clockwise, it changes nothing.

#ifndef BEADS_DSP_SQUALL_MODULATOR_H_
#define BEADS_DSP_SQUALL_MODULATOR_H_

#include "stmlib/stmlib.h"
#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/units.h"
#include "stmlib/utils/gate_flags.h"

#include "squall/dsp/granular_player.h"
#include "squall/dsp/squall_state.h"
#include "squall/dsp/trigger_generator.h"

namespace beads {

// Small, self-contained random generator so that Squall never shifts the
// sequence of stmlib::Random used by the stock code.
class SquallRandom {
 public:
  inline void Seed(uint32_t seed) { state_ = seed ? seed : 0x5a17a11u; }
  inline uint32_t Next() {
    uint32_t x = state_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    state_ = x;
    return x;
  }
  inline float NextFloat() {  // [0, 1)
    return float(Next() >> 8) / 16777216.0f;
  }
  inline float NextCentered() {  // [-1, 1)
    return 2.0f * NextFloat() - 1.0f;
  }

 private:
  uint32_t state_;
};

class SquallClock {
 public:
  void Init(float sample_rate);

  // Advances by one sample. Returns true on a clock tick.
  bool Tick(bool external, stmlib::GateFlags flags, float internal_frequency);

  inline float period() const { return period_; }

 private:
  float sample_rate_;
  float phase_;
  float period_;
  int since_edge_;
};

class SquallBranch {
 public:
  enum { kNumSteps = 16 };

  void Init();
  void Reseed(uint8_t seed);

  // Moves to the next step and writes one value in [-1, 1] per parameter.
  void Next(const SquallState& state, float* values);

  inline uint8_t seed() const { return seed_; }
  inline int branch() const { return branch_; }
  inline int step() const { return step_; }
  inline float base(int parameter, int step) const {
    return base_[parameter][step];
  }

  // Exposed for tests.
  static int SourceIndex(int branch, int step);
  static float Sign(int branch);

 private:
  int NextBranch(int num_branches, int path);
  float NewValue(int parameter, int index);

  float base_[SQUALL_PARAMETER_LAST][kNumSteps];
  int step_;
  int branch_;
  int direction_;
  int last_side_branch_;
  uint8_t seed_;
  bool seeded_;
  SquallRandom random_;
};

// Snaps a pitch offset (semitones) to the nearest note of a Squall scale.
float SquallQuantize(float semitones, int scale);

class SquallModulator {
 public:
  void Init();
  void SetSampleRate(float sample_rate);

  // Granular mode. Rewrites the trigger stream in place, fills one Sonar gate
  // value per sample and says whether the active grains must be faded out
  // (start of a Bend silence on SHAPE).
  void Process(
      const SquallState& state,
      const Parameters& parameters,
      const stmlib::GateFlags* seed_input,
      int ratio,
      TriggerGenerator::Output* triggers,
      bool* sonar_gate,
      bool* fade_all,
      size_t size);

  inline const SquallBranch& branch() const { return branch_; }

 private:
  struct BendEvent {
    int ticks_left;
    float position;
    float jump;
    bool reverse;
  };

  void ComputeDepths(const SquallState& state, const Parameters& parameters);
  bool RollBend(const SquallState& state, bool* fade_all);
  void ComputeGrain(
      const SquallState& state,
      const Parameters& parameters,
      GrainMod* mod);
  float BaseValue(const Parameters& parameters, int parameter) const;

  float sample_rate_;
  float pulse_length_;
  int sonar_countdown_;
  int repeat_counter_;
  int repeats_since_tick_;

  bool active_[SQUALL_PARAMETER_LAST];
  float depth_[SQUALL_PARAMETER_LAST];  // 0 to 1. Pitch: 1 = 24 semitones.

  BendEvent bend_[SQUALL_PARAMETER_LAST];
  float branch_values_[SQUALL_PARAMETER_LAST];

  SquallClock clock_;
  SquallBranch branch_;
  SquallRandom random_;
};

}  // namespace beads

#endif  // BEADS_DSP_SQUALL_MODULATOR_H_
