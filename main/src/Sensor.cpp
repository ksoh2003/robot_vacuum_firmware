#include "Sensor.hpp"
#include "Config.hpp"
#include <iostream>
#include <cmath>
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

Sensor::Sensor() {
  gpio_num_t trigPins[3] = { PIN_HC_LEFT_TRIG, PIN_HC_FRONT_TRIG, PIN_HC_RIGHT_TRIG };
  gpio_num_t echoPins[3] = { PIN_HC_LEFT_ECHO, PIN_HC_FRONT_ECHO, PIN_HC_RIGHT_ECHO };

  for (int i = 0; i < 3; i++) {
    gpio_reset_pin(trigPins[i]);
    gpio_reset_pin(echoPins[i]);
    gpio_set_direction(trigPins[i], GPIO_MODE_OUTPUT);
    gpio_set_direction(echoPins[i], GPIO_MODE_INPUT);
    gpio_set_level(trigPins[i], 0);
  }

  StartEncoder();
  StartGyro();
}

float Sensor::ReadDistanceCm(gpio_num_t trigPin, gpio_num_t echoPin) {
  gpio_set_level(trigPin, 1);
  esp_rom_delay_us(10);
  gpio_set_level(trigPin, 0);

  std::int64_t waitStart = esp_timer_get_time();
  while (gpio_get_level(echoPin) == 0) {
    if (esp_timer_get_time() - waitStart > 5000) return -1.0f;
  }

  std::int64_t echoStart = esp_timer_get_time();
  while (gpio_get_level(echoPin) == 1) {
    if (esp_timer_get_time() - echoStart > 25000) return -1.0f;   // 약 4m 초과
  }
  std::int64_t echoEnd = esp_timer_get_time();

  float distance = (echoEnd - echoStart) * 0.0343f / 2.0f;   // 음속, 왕복

  esp_rom_delay_us(2000);   // 다음 센서의 메아리 간섭 방지
  return distance;
}

float Sensor::ReadCm(int sensorIndex) {
  if (sensorIndex == SENSOR_LEFT45)  return ReadDistanceCm(PIN_HC_LEFT_TRIG,  PIN_HC_LEFT_ECHO);
  if (sensorIndex == SENSOR_RIGHT45) return ReadDistanceCm(PIN_HC_RIGHT_TRIG, PIN_HC_RIGHT_ECHO);
  return ReadDistanceCm(PIN_HC_FRONT_TRIG, PIN_HC_FRONT_ECHO);
}

void Sensor::StartGyro() {
  mpu6050_init_desc(&mpu, MPU6050_I2C_ADDRESS_LOW, I2C_NUM_0, PIN_MPU_SDA, PIN_MPU_SCL);
  mpu6050_init(&mpu);

  float accelBias[3] = {};
  float gyroBias[3] = {};
  mpu6050_calibrate(&mpu, accelBias, gyroBias);

  // calibrate 가 바꾼 설정 복원
  mpu6050_set_clock_source(&mpu, MPU6050_CLOCK_PLL_X);
  mpu6050_set_dlpf_mode(&mpu, MPU6050_DLPF_3);   // 42Hz, 모터 진동 제거
  mpu6050_set_rate(&mpu, 9);                     // 100Hz (GyroTask 주기와 맞춤)

  // 예열 (켜진 직후 온도 변화로 영점이 흔들림)
  vTaskDelay(pdMS_TO_TICKS(1500));

  std::cout << "[Sensor] 자이로 영점 측정 중... 로봇을 움직이지 마세요" << std::endl;
  float sum = 0.0f;
  int samples = 200;
  for (int i = 0; i < samples; i++) {
    mpu6050_rotation_t gyro {};
    mpu6050_get_rotation(&mpu, &gyro);
    sum += gyro.z;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  gyroBiasZ = sum / samples;

  heading = 0.0f;   // 부팅 시 방향 = 북
  lastGyroTimeUs = esp_timer_get_time();

  xTaskCreate(GyroTask, "GyroTask", 3072, this, 10, nullptr);
}

void Sensor::GyroTask(void* parameter) {
  Sensor* sensor = static_cast<Sensor*>(parameter);
  while (true) {
    sensor->UpdateHeading();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// 각속도를 적분해 heading 갱신
void Sensor::UpdateHeading() {
  mpu6050_rotation_t gyro {};
  if (mpu6050_get_rotation(&mpu, &gyro) != ESP_OK) return;

  std::int64_t nowUs = esp_timer_get_time();
  float dt = (nowUs - lastGyroTimeUs) / 1000000.0f;
  lastGyroTimeUs = nowUs;

  if (collectingBias) {
    biasSum = biasSum + gyro.z;
    biasSamples = biasSamples + 1;
  }

  float speed = (gyro.z - gyroBiasZ) * GYRO_DIRECTION * GYRO_SCALE;
  if (std::fabs(speed) < GYRO_DEADBAND_DPS) speed = 0.0f;   // 노이즈 제거

  totalRotation = totalRotation + speed * dt;

  float newHeading = heading + speed * dt;
  if (newHeading >= 360.0f) newHeading -= 360.0f;
  if (newHeading < 0.0f)    newHeading += 360.0f;
  heading = newHeading;
}

float Sensor::GetHeading() {
  return heading;
}

float Sensor::GetTotalRotation() {
  return totalRotation;
}

// 정지 중 Start ~ Finish 사이에 모은 값의 평균으로 영점 갱신
void Sensor::StartBiasUpdate() {
  biasSum = 0.0f;
  biasSamples = 0;
  collectingBias = true;
}

void Sensor::FinishBiasUpdate() {
  collectingBias = false;
  vTaskDelay(pdMS_TO_TICKS(20));   // GyroTask 의 진행 중 갱신 대기

  if (biasSamples < 10) return;

  float average = biasSum / biasSamples;

  if (std::fabs(average - gyroBiasZ) > 1.0f) return;   // 아직 움직이는 중이었음

  // 30% 만 반영 (노이즈 완화)
  gyroBiasZ = gyroBiasZ * 0.7f + average * 0.3f;
}

void Sensor::StartEncoder() {
  pcnt_unit_config_t unitConfig = {};
  unitConfig.high_limit = 32767;
  unitConfig.low_limit  = -32768;
  unitConfig.flags.accum_count = true;   // 한계 넘어도 누적
  pcnt_new_unit(&unitConfig, &encoderUnit);

  pcnt_chan_config_t chConfig = {};
  chConfig.edge_gpio_num  = PIN_ENCODER_A;
  chConfig.level_gpio_num = PIN_ENCODER_B;
  pcnt_channel_handle_t channel;
  pcnt_new_channel(encoderUnit, &chConfig, &channel);
  pcnt_channel_set_edge_action(channel, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

  pcnt_unit_add_watch_point(encoderUnit, 32767);
  pcnt_unit_add_watch_point(encoderUnit, -32768);

  pcnt_unit_enable(encoderUnit);
  pcnt_unit_clear_count(encoderUnit);
  pcnt_unit_start(encoderUnit);
}

int Sensor::GetEncoderCount() {
  int count = 0;
  pcnt_unit_get_count(encoderUnit, &count);
  if (count < 0) count = -count;   // 배선 방향 무관하게 (후진 없음)
  return count;
}

void Sensor::ClearEncoder() {
  pcnt_unit_clear_count(encoderUnit);
}
