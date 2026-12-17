#ifndef SQUALL_TEST_STUB_CALIBRATOR_H_
#define SQUALL_TEST_STUB_CALIBRATOR_H_
#include "stmlib/stmlib.h"
namespace beads {
enum CvAdcChannel { CV_ADC_CHANNEL_PITCH, CV_ADC_CHANNEL_DENSITY };
class Calibrator {
 public:
  void Start() { ++starts; }
  void CalibrateOffsets() { }
  bool Calibrate(CvAdcChannel, int, float) { return true; }
  int starts = 0;
};
}  // namespace beads
#endif
