#pragma once
#include "mpu6050.h"
#include <cstdint>

struct HC_Result {
  double hc1 {};
  double hc2 {};
  double hc3 {};
};

class Run {
  public:
    Run();
    HC_Result HC_SRO4();
    void MPU_6050();
    void FIT0450();

  private:
    mpu6050_dev_t mpu {};
    std::int64_t heading_last_us {};
    double heading {};
};