#include "calibrated_scale.h"

#include <cassert>

int main()
{
  ModFirmWare::CalibratedScale scale;
  assert(scale.empty());
  assert(scale(10) == 0);

  scale.addCalibrationPoint(5, 2700);
  scale.addCalibrationPoint(35, 500);
  assert(!scale.empty());
  assert(scale(-10) == 2700);
  assert(scale(5) == 2700);
  assert(scale(20) == 1600);
  assert(scale(35) == 500);
  assert(scale(50) == 500);

  scale.clearCalibration();
  assert(scale.empty());
  scale.addCalibrationPoint(500, 500);
  scale.addCalibrationPoint(2700, 2700);
  assert(scale(100) == 500);
  assert(scale(1600) == 1600);
  assert(scale(3000) == 2700);
}
