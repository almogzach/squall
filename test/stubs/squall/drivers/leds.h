// Host stub of the Beads LED driver, for UI tests.
#ifndef SQUALL_TEST_STUB_LEDS_H_
#define SQUALL_TEST_STUB_LEDS_H_
#include "stmlib/stmlib.h"
namespace beads {
enum Led {
  LED_MEDIA_R, LED_MEDIA_G, LED_MEDIA_B, LED_FREEZE, LED_SEED, LED_VU_METER,
  LED_ASSIGN_1, LED_ASSIGN_2, LED_ASSIGN_3, LED_LAST
};
class Leds {
 public:
  struct Color { uint8_t r; uint8_t g; uint8_t b; };
  bool Init() { Clear(); return true; }
  void Write() { }
  void Clear() { for (int i = 0; i < LED_LAST; ++i) intensity_[i] = 0; }
  void set(Led led, uint8_t v) { intensity_[led] = v; }
  void set_media(Color c) {
    intensity_[LED_MEDIA_R] = c.r; intensity_[LED_MEDIA_G] = c.g;
    intensity_[LED_MEDIA_B] = c.b;
  }
  void set_meter(float) { }
  void set_media(Color c, float a) {
    c.r = uint8_t(float(c.r) * a * a); c.g = uint8_t(float(c.g) * a);
    c.b = uint8_t(float(c.b) * a); set_media(c);
  }
  uint8_t intensity(Led led) const { return intensity_[led]; }
 private:
  uint8_t intensity_[LED_LAST];
};
}  // namespace beads
#endif
