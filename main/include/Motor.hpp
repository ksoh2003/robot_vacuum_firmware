#pragma once
// 바퀴 모터 3개 + 흡입 모터(PWM). 후진 없음.
// 회전은 한쪽 전방 바퀴만 구동 (반대로 돌면 TurnLeft/TurnRight 핀 교체)
#include "driver/gpio.h"

class Motor {
  public:
    Motor();

    void Forward();
    void ForwardSteer(bool leftOn, bool rightOn);  // 직진 중 방향 보정
    void TurnLeft();
    void TurnRight();
    void Stop();

    void VacuumMotor(int percent);                 // 0~100

  private:
    void SetWheels(bool left, bool right, bool rear);
    void SetOneMotor(gpio_num_t pinA, gpio_num_t pinB, bool on);
    void SetupOutputPin(gpio_num_t pin);
};
