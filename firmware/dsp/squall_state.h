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
// Squall settings. They live in the 14 bytes that stock Beads keeps as padding
// at the end of its State record, so the record keeps its stock size and stock
// firmware can still read the settings sector after a downgrade.

#ifndef BEADS_DSP_SQUALL_STATE_H_
#define BEADS_DSP_SQUALL_STATE_H_

#include <stdint.h>

namespace beads {

enum SquallParameter {
  SQUALL_PARAMETER_TIME,
  SQUALL_PARAMETER_SIZE,
  SQUALL_PARAMETER_SHAPE,
  SQUALL_PARAMETER_PITCH,
  SQUALL_PARAMETER_LAST
};

enum SquallGenerator {
  SQUALL_GENERATOR_RANDOM,  // Stock behaviour.
  SQUALL_GENERATOR_BRANCH,
  SQUALL_GENERATOR_BEND,
  SQUALL_GENERATOR_LAST
};

enum SquallSonarSource {
  SQUALL_SONAR_GRAINS,  // Stock grain gate.
  SQUALL_SONAR_BRANCH,
  SQUALL_SONAR_BEND,
  SQUALL_SONAR_CLOCK,
  SQUALL_SONAR_LAST
};

enum SquallPath {
  SQUALL_PATH_FORWARD,
  SQUALL_PATH_PING_PONG,
  SQUALL_PATH_TRUNK,
  SQUALL_PATH_RANDOM,
  SQUALL_PATH_LAST
};

const uint8_t kSquallMagic = 0x51;  // Format 1.
const int kSquallMaxBranches = 7;
const int kSquallNumScales = 7;
const int kSquallNumBendLengths = 4;
const int kSquallNumBendDivisions = 6;
const int kSquallNumBendPitchModes = 3;
const int kSquallNumClockRates = 4;

struct SquallState {
  uint8_t magic;
  uint8_t generator[SQUALL_PARAMETER_LAST];
  uint8_t branches;       // 1 to 7.
  uint8_t mutation;       // 0 to 255.
  uint8_t path;           // SquallPath.
  uint8_t bend_length;    // Index into 1, 2, 4, 8 ticks.
  uint8_t bend_division;  // Index into 1/2, 1/3, 1/4, 1/6, 1/8, 1/16.
  uint8_t bend_pitch;     // 0 down, 1 both, 2 up.
  uint8_t sonar_source;   // SquallSonarSource.
  uint8_t scale_and_rate; // Low nibble: scale. High nibble: internal clock.
  uint8_t seed;           // Branch seed.

  inline uint8_t scale() const { return scale_and_rate & 0x0f; }
  inline uint8_t clock_rate() const { return scale_and_rate >> 4; }
  inline void set_scale(uint8_t s) {
    scale_and_rate = (scale_and_rate & 0xf0) | (s & 0x0f);
  }
  inline void set_clock_rate(uint8_t r) {
    scale_and_rate = (scale_and_rate & 0x0f) | uint8_t(r << 4);
  }

  inline void SetDefaults() {
    magic = kSquallMagic;
    for (int i = 0; i < SQUALL_PARAMETER_LAST; ++i) {
      generator[i] = SQUALL_GENERATOR_RANDOM;
    }
    branches = 3;
    mutation = 16;
    path = SQUALL_PATH_FORWARD;
    bend_length = 0;
    bend_division = 2;
    bend_pitch = 1;
    sonar_source = SQUALL_SONAR_GRAINS;
    scale_and_rate = 0;
    set_scale(4);       // Minor pentatonic.
    set_clock_rate(2);  // 4 Hz.
    seed = 1;
  }

  // Returns true if the record had to be reset or repaired.
  inline bool Sanitize() {
    if (magic != kSquallMagic) {
      SetDefaults();
      return true;
    }
    bool repaired = false;
    for (int i = 0; i < SQUALL_PARAMETER_LAST; ++i) {
      if (generator[i] >= SQUALL_GENERATOR_LAST) {
        generator[i] = SQUALL_GENERATOR_RANDOM;
        repaired = true;
      }
    }
    if (branches < 1 || branches > kSquallMaxBranches) {
      branches = 3;
      repaired = true;
    }
    if (path >= SQUALL_PATH_LAST) { path = 0; repaired = true; }
    if (bend_length >= kSquallNumBendLengths) {
      bend_length = 0;
      repaired = true;
    }
    if (bend_division >= kSquallNumBendDivisions) {
      bend_division = 2;
      repaired = true;
    }
    if (bend_pitch >= kSquallNumBendPitchModes) {
      bend_pitch = 1;
      repaired = true;
    }
    if (sonar_source >= SQUALL_SONAR_LAST) {
      sonar_source = 0;
      repaired = true;
    }
    if (scale() >= kSquallNumScales) { set_scale(4); repaired = true; }
    if (clock_rate() >= kSquallNumClockRates) {
      set_clock_rate(2);
      repaired = true;
    }
    return repaired;
  }
};

// Per-grain instructions computed by the Squall modulator at the moment a grain
// is triggered, and carried to the granular player with the trigger.
struct GrainMod {
  uint8_t mask;        // Bit n set: value[n] replaces the stock value.
  bool repeat;         // Replay the previous grain (Bend on SIZE).
  bool reverse;        // Flip the playback direction (Bend on PITCH).
  float max_duration;  // Cap on grain duration in processing samples. 0: none.
  float value[SQUALL_PARAMETER_LAST];  // TIME/SIZE/SHAPE: 0-1. PITCH: semitones.

  inline void Clear() {
    mask = 0;
    repeat = false;
    reverse = false;
    max_duration = 0.0f;
  }

  inline bool has(SquallParameter p) const {
    return mask & (1 << p);
  }
};

}  // namespace beads

#endif  // BEADS_DSP_SQUALL_STATE_H_
