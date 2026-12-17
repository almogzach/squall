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
// Squall modulation layer.

#include "squall/dsp/squall_modulator.h"

#include <algorithm>
#include <cmath>

namespace beads {

using namespace std;
using namespace stmlib;

static const float kClockRates[kSquallNumClockRates] = {
  1.0f, 2.0f, 4.0f, 8.0f
};
static const int kBendLengths[kSquallNumBendLengths] = { 1, 2, 4, 8 };
static const int kBendDivisions[kSquallNumBendDivisions] = {
  2, 3, 4, 6, 8, 16
};

// One bit per semitone, bit 0 = root.
static const uint16_t kScaleMasks[kSquallNumScales] = {
  0x0fff,  // Chromatic.
  (1 << 0) | (1 << 2) | (1 << 4) | (1 << 5) | (1 << 7) | (1 << 9) | (1 << 11),
  (1 << 0) | (1 << 2) | (1 << 3) | (1 << 5) | (1 << 7) | (1 << 8) | (1 << 10),
  (1 << 0) | (1 << 2) | (1 << 4) | (1 << 7) | (1 << 9),   // Major pentatonic.
  (1 << 0) | (1 << 3) | (1 << 5) | (1 << 7) | (1 << 10),  // Minor pentatonic.
  (1 << 0) | (1 << 7),  // Fifths and octaves.
  (1 << 0),             // Octaves.
};

const float kMinRepeatInterval = 64.0f;  // samples
const float kSonarPulseDuration = 0.01f;  // s

// -----------------------------------------------------------------------------
// Clock.

void SquallClock::Init(float sample_rate) {
  sample_rate_ = sample_rate;
  phase_ = 0.0f;
  period_ = sample_rate * 0.25f;
  since_edge_ = 0;
}

bool SquallClock::Tick(
    bool external,
    GateFlags flags,
    float internal_frequency) {
  if (since_edge_ < (1 << 30)) {
    ++since_edge_;
  }
  if (external) {
    if (flags & GATE_FLAG_RISING) {
      if (since_edge_ >= 16 && since_edge_ <= int(sample_rate_ * 4.0f)) {
        period_ = float(since_edge_);
      }
      since_edge_ = 0;
      return true;
    }
    return false;
  }
  phase_ += internal_frequency / sample_rate_;
  if (phase_ >= 1.0f) {
    phase_ -= 1.0f;
    period_ = sample_rate_ / internal_frequency;
    return true;
  }
  return false;
}

// -----------------------------------------------------------------------------
// Branch.

void SquallBranch::Init() {
  Reseed(1);
}

void SquallBranch::Reseed(uint8_t seed) {
  seed_ = seed;
  random_.Seed((0x9e3779b1u * (uint32_t(seed) + 1u)) ^ 0x6d2b79f5u);
  float walk = 0.0f;
  for (int s = 0; s < kNumSteps; ++s) {
    for (int p = 0; p < SQUALL_PARAMETER_PITCH; ++p) {
      base_[p][s] = random_.NextCentered();
    }
    // Pitch moves mostly by small steps, so that the line sounds like a melody
    // rather than a scatter.
    walk += 0.5f * random_.NextCentered();
    CONSTRAIN(walk, -1.0f, 1.0f);
    base_[SQUALL_PARAMETER_PITCH][s] = walk;
  }
  step_ = 0;
  branch_ = 0;
  direction_ = 1;
  last_side_branch_ = 0;
}

/* static */
int SquallBranch::SourceIndex(int branch, int step) {
  step &= kNumSteps - 1;
  switch (branch) {
    case 1: return (step + 4) & (kNumSteps - 1);    // Rotated.
    case 2: return kNumSteps - 1 - step;            // Retrograde.
    case 3: return step;                            // Inversion.
    case 4: return (step * 3) & (kNumSteps - 1);    // Skipping.
    case 5: return kNumSteps - 1 - step;            // Retrograde inversion.
    case 6: return (step + 8) & (kNumSteps - 1);    // Rotated inversion.
    default: return step;                           // Trunk.
  }
}

/* static */
float SquallBranch::Sign(int branch) {
  return (branch == 3 || branch == 5 || branch == 6) ? -1.0f : 1.0f;
}

float SquallBranch::NewValue(int parameter, int index) {
  if (parameter == SQUALL_PARAMETER_PITCH) {
    const int previous = (index + kNumSteps - 1) & (kNumSteps - 1);
    float v = base_[parameter][previous] + 0.5f * random_.NextCentered();
    CONSTRAIN(v, -1.0f, 1.0f);
    return v;
  }
  return random_.NextCentered();
}

int SquallBranch::NextBranch(int num_branches, int path) {
  if (num_branches <= 1) {
    return 0;
  }
  switch (path) {
    case SQUALL_PATH_PING_PONG:
      {
        int next = branch_ + direction_;
        if (next >= num_branches) {
          direction_ = -1;
          next = num_branches - 2;
        } else if (next < 0) {
          direction_ = 1;
          next = 1;
        }
        return next;
      }

    case SQUALL_PATH_TRUNK:
      if (branch_ != 0) {
        return 0;
      }
      last_side_branch_ = last_side_branch_ % (num_branches - 1) + 1;
      return last_side_branch_;

    case SQUALL_PATH_RANDOM:
      return int(random_.Next() % uint32_t(num_branches));

    case SQUALL_PATH_FORWARD:
    default:
      return (branch_ + 1) % num_branches;
  }
}

void SquallBranch::Next(const SquallState& state, float* values) {
  int num_branches = state.branches;
  CONSTRAIN(num_branches, 1, kSquallMaxBranches);
  if (branch_ >= num_branches) {
    branch_ = 0;
    direction_ = 1;
  }

  const int index = SourceIndex(branch_, step_);

  // Mutation rewrites the trunk itself, so the line keeps evolving.
  const float mutation = float(state.mutation) / 255.0f;
  if (mutation > 0.0f && random_.NextFloat() < mutation * mutation) {
    for (int p = 0; p < SQUALL_PARAMETER_LAST; ++p) {
      if (p == SQUALL_PARAMETER_PITCH || random_.NextFloat() < 0.5f) {
        base_[p][index] = NewValue(p, index);
      }
    }
  }

  const float sign = Sign(branch_);
  for (int p = 0; p < SQUALL_PARAMETER_LAST; ++p) {
    values[p] = sign * base_[p][index];
  }

  ++step_;
  if (step_ >= kNumSteps) {
    step_ = 0;
    branch_ = NextBranch(num_branches, state.path);
  }
}

// -----------------------------------------------------------------------------
// Scale quantizer.

float SquallQuantize(float semitones, int scale) {
  if (scale < 0 || scale >= kSquallNumScales) {
    scale = 0;
  }
  const uint16_t mask = kScaleMasks[scale];
  const int x = int(floorf(semitones + 0.5f));
  for (int d = 0; d <= 12; ++d) {
    int best = 0;
    bool found = false;
    float best_distance = 1000.0f;
    for (int side = 0; side < 2; ++side) {
      const int candidate = side ? x + d : x - d;
      const int pitch_class = ((candidate % 12) + 12) % 12;
      if (mask & (1 << pitch_class)) {
        const float distance = fabsf(float(candidate) - semitones);
        if (distance < best_distance) {
          best_distance = distance;
          best = candidate;
          found = true;
        }
      }
    }
    if (found) {
      return float(best);
    }
  }
  return float(x);
}

// -----------------------------------------------------------------------------
// Modulator.

void SquallModulator::Init() {
  branch_.Init();
  random_.Seed(0x2545f491u);
  SetSampleRate(48000.0f);
}

void SquallModulator::SetSampleRate(float sample_rate) {
  sample_rate_ = sample_rate;
  pulse_length_ = sample_rate * kSonarPulseDuration;
  sonar_countdown_ = 0;
  repeat_counter_ = 0;
  repeats_since_tick_ = 0;
  clock_.Init(sample_rate);
  for (int p = 0; p < SQUALL_PARAMETER_LAST; ++p) {
    bend_[p].ticks_left = 0;
    bend_[p].position = 0.0f;
    bend_[p].jump = 0.0f;
    bend_[p].reverse = false;
    active_[p] = false;
    depth_[p] = 0.0f;
    branch_values_[p] = 0.0f;
  }
}

static inline const RandomizedParameter& GetParameter(
    const Parameters& parameters,
    int parameter) {
  switch (parameter) {
    case SQUALL_PARAMETER_TIME: return parameters.time;
    case SQUALL_PARAMETER_SIZE: return parameters.size;
    case SQUALL_PARAMETER_SHAPE: return parameters.shape;
    default: return parameters.pitch;
  }
}

void SquallModulator::ComputeDepths(
    const SquallState& state,
    const Parameters& parameters) {
  for (int p = 0; p < SQUALL_PARAMETER_LAST; ++p) {
    const RandomizedParameter& rp = GetParameter(parameters, p);
    const int generator = state.generator[p];
    // The counter-clockwise half of the attenurandomizer, where stock Beads
    // uses its peaky (or CV-controlled) randomness, drives the generator.
    const bool active = generator != SQUALL_GENERATOR_RANDOM && \
        rp.attenuverter < 0.0f;
    float depth = -rp.attenuverter;
    if (rp.has_cv) {
      const float cv = std::max(rp.cv, 0.0f);
      depth *= p == SQUALL_PARAMETER_PITCH ? cv / 24.0f : cv;
    }
    CONSTRAIN(depth, 0.0f, 1.0f);
    active_[p] = active;
    depth_[p] = active ? depth : 0.0f;
    if (!active || generator != SQUALL_GENERATOR_BEND) {
      bend_[p].ticks_left = 0;
    }
  }
}

bool SquallModulator::RollBend(const SquallState& state, bool* fade_all) {
  bool started = false;
  for (int p = 0; p < SQUALL_PARAMETER_LAST; ++p) {
    if (!active_[p] || state.generator[p] != SQUALL_GENERATOR_BEND) {
      continue;
    }
    BendEvent* e = &bend_[p];
    if (e->ticks_left > 0) {
      --e->ticks_left;
    }
    if (e->ticks_left == 0 && random_.NextFloat() < depth_[p]) {
      e->ticks_left = kBendLengths[state.bend_length];
      e->position = random_.NextFloat();
      switch (state.bend_pitch) {
        case 0: e->jump = -12.0f; break;
        case 2: e->jump = 12.0f; break;
        default: e->jump = random_.NextFloat() < 0.5f ? -12.0f : 12.0f; break;
      }
      e->reverse = random_.NextFloat() < 0.33f;
      started = true;
      if (p == SQUALL_PARAMETER_SHAPE) {
        *fade_all = true;
      }
    }
  }
  return started;
}

float SquallModulator::BaseValue(
    const Parameters& parameters,
    int parameter) const {
  return GetParameter(parameters, parameter).base;
}

void SquallModulator::ComputeGrain(
    const SquallState& state,
    const Parameters& parameters,
    GrainMod* mod) {
  for (int p = 0; p < SQUALL_PARAMETER_LAST; ++p) {
    if (!active_[p]) {
      continue;
    }
    const float base = BaseValue(parameters, p);
    float value = base;
    if (state.generator[p] == SQUALL_GENERATOR_BRANCH) {
      const float g = branch_values_[p];
      if (p == SQUALL_PARAMETER_PITCH) {
        value = base + SquallQuantize(depth_[p] * 24.0f * g, state.scale());
      } else {
        value = base + depth_[p] * g;
      }
    } else {
      const BendEvent& e = bend_[p];
      if (e.ticks_left > 0) {
        if (p == SQUALL_PARAMETER_TIME) {
          value = e.position;
        } else if (p == SQUALL_PARAMETER_PITCH) {
          value = base + e.jump;
          mod->reverse = e.reverse;
        }
      }
    }
    if (p != SQUALL_PARAMETER_PITCH) {
      CONSTRAIN(value, 0.0f, 1.0f);
    }
    mod->mask |= uint8_t(1 << p);
    mod->value[p] = value;
  }
}

void SquallModulator::Process(
    const SquallState& state,
    const Parameters& parameters,
    const GateFlags* seed_input,
    int ratio,
    TriggerGenerator::Output* triggers,
    bool* sonar_gate,
    bool* fade_all,
    size_t size) {
  *fade_all = false;
  if (state.seed != branch_.seed()) {
    branch_.Reseed(state.seed);
  }
  ComputeDepths(state, parameters);

  bool any_active = false;
  bool any_bend = false;
  bool any_branch = false;
  for (int p = 0; p < SQUALL_PARAMETER_LAST; ++p) {
    any_active = any_active || active_[p];
    any_bend = any_bend || \
        (active_[p] && state.generator[p] == SQUALL_GENERATOR_BEND);
    any_branch = any_branch || \
        (active_[p] && state.generator[p] == SQUALL_GENERATOR_BRANCH);
  }
  const int sonar_source = state.sonar_source;
  const bool sonar = sonar_source != SQUALL_SONAR_GRAINS;
  const bool need_clock = any_bend || sonar_source == SQUALL_SONAR_CLOCK || \
      sonar_source == SQUALL_SONAR_BEND;
  const bool need_branch = any_branch || sonar_source == SQUALL_SONAR_BRANCH;

  // Fast path: nothing clocked. Only the samples with a trigger need work,
  // and with Squall idle that work is clearing the grain instructions.
  if (!need_clock) {
    for (size_t i = 0; i < size; ++i) {
      TriggerGenerator::Output* t = &triggers[i];
      if (t->trigger) {
        t->mod.Clear();
        if (need_branch) {
          branch_.Next(state, branch_values_);
          if (any_active) {
            ComputeGrain(state, parameters, &t->mod);
          }
          if (sonar_source == SQUALL_SONAR_BRANCH && \
              branch_values_[SQUALL_PARAMETER_PITCH] > 0.0f) {
            sonar_countdown_ = int(pulse_length_);
          }
        }
      }
      if (sonar) {
        sonar_gate[i] = sonar_countdown_ > 0;
        if (sonar_countdown_ > 0) {
          --sonar_countdown_;
        }
      }
    }
    return;
  }

  const float internal_frequency = kClockRates[state.clock_rate()];
  const bool size_bend = active_[SQUALL_PARAMETER_SIZE] && \
      state.generator[SQUALL_PARAMETER_SIZE] == SQUALL_GENERATOR_BEND;
  const bool shape_bend = active_[SQUALL_PARAMETER_SHAPE] && \
      state.generator[SQUALL_PARAMETER_SHAPE] == SQUALL_GENERATOR_BEND;
  const float inv_ratio = 1.0f / float(ratio);
  const int division = kBendDivisions[state.bend_division];

  for (size_t i = 0; i < size; ++i) {
    TriggerGenerator::Output* t = &triggers[i];
    const GateFlags flags = seed_input ? seed_input[i] : GATE_FLAG_LOW;
    const bool tick = clock_.Tick(seed_input != NULL, flags, internal_frequency);

    bool fresh = t->trigger;
    bool repeat = false;

    if (tick) {
      const bool started = RollBend(state, fade_all);
      if (sonar_source == SQUALL_SONAR_CLOCK || \
          (sonar_source == SQUALL_SONAR_BEND && started)) {
        sonar_countdown_ = int(pulse_length_);
      }
    }

    float max_duration = 0.0f;
    if (size_bend && bend_[SQUALL_PARAMETER_SIZE].ticks_left > 0) {
      float interval = clock_.period() / float(division);
      if (interval < kMinRepeatInterval) {
        interval = kMinRepeatInterval;
      }
      if (tick) {
        if (!fresh) {
          t->fractional_sample = 0.0f;
        }
        fresh = true;
        repeat_counter_ = 0;
        repeats_since_tick_ = 0;
      } else {
        fresh = false;
        ++repeat_counter_;
        // One fresh grain and (division - 1) repeats per tick, so a repeat
        // never lands right before the next tick when the clock jitters.
        if (float(repeat_counter_) >= interval && \
            repeats_since_tick_ < division - 1) {
          repeat_counter_ = 0;
          ++repeats_since_tick_;
          repeat = true;
        }
      }
      max_duration = interval * inv_ratio;
    }

    if (shape_bend && bend_[SQUALL_PARAMETER_SHAPE].ticks_left > 0) {
      fresh = false;
      repeat = false;
    }

    if (fresh || repeat) {
      t->mod.Clear();
      if (fresh) {
        if (need_branch) {
          branch_.Next(state, branch_values_);
          if (sonar_source == SQUALL_SONAR_BRANCH && \
              branch_values_[SQUALL_PARAMETER_PITCH] > 0.0f) {
            sonar_countdown_ = int(pulse_length_);
          }
        }
        ComputeGrain(state, parameters, &t->mod);
      } else {
        t->mod.repeat = true;
        t->fractional_sample = 0.0f;
      }
      t->mod.max_duration = max_duration;
    }
    t->trigger = fresh || repeat;

    if (sonar) {
      sonar_gate[i] = sonar_countdown_ > 0;
      if (sonar_countdown_ > 0) {
        --sonar_countdown_;
      }
    }
  }
}

}  // namespace beads
