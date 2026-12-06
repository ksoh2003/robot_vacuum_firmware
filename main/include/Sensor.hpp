#pragma once
#include "mpu6050.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include <cstdint>

class Sensor {
  public:
    Sensor();

    float ReadCm(int sensorIndex);   // SENSOR_LEFT45 / FRONT / RIGHT45, 실패 시 -1

    float GetHeading();         // 0~360, 반시계 방향 +
    float GetTotalRotation();   // 누적 회전 각도 (배율 보정용)

    // 정지 중 자이로 영점 재측정 (온도 드리프트 보정)
    void StartBiasUpdate();
    void FinishBiasUpdate();

    int  GetEncoderCount();     // ClearEncoder 이후 카운트 (항상 0 이상)
    void ClearEncoder();

  private:
    float ReadDistanceCm(gpio_num_t trigPin, gpio_num_t echoPin);

    void StartGyro();
    static void GyroTask(void* parameter);
    void UpdateHeading();

    void StartEncoder();

    mpu6050_dev_t mpu {};
    volatile float gyroBiasZ {0.0f};
    volatile float heading {0.0f};        // GyroTask 가 갱신
    volatile float totalRotation {0.0f};

    // 영점 재측정용
    volatile bool  collectingBias {false};
    volatile float biasSum {0.0f};
    volatile int   biasSamples {0};
    std::int64_t lastGyroTimeUs {0};

    pcnt_unit_handle_t encoderUnit {nullptr};
};
