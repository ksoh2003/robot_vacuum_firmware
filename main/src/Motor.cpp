#include "Motor.hpp"
#include "Config.hpp"
#include "driver/gpio.h"
#include "driver/ledc.h"

const int PWM_FREQ = 20000;   // MD10C 최대
const int DUTY_100 = 1024;    // 10비트

Motor::Motor() {
  SetupOutputPin(PIN_LEFT_IN_A);
  SetupOutputPin(PIN_LEFT_IN_B);
  SetupOutputPin(PIN_RIGHT_IN_A);
  SetupOutputPin(PIN_RIGHT_IN_B);
  SetupOutputPin(PIN_REAR_IN_A);
  SetupOutputPin(PIN_REAR_IN_B);

  Stop();

  SetupOutputPin(PIN_VACUUM_DIR);   // Low = 정방향

  ledc_timer_config_t timer = {};
  timer.speed_mode      = LEDC_LOW_SPEED_MODE;
  timer.timer_num       = LEDC_TIMER_0;
  timer.duty_resolution = LEDC_TIMER_10_BIT;
  timer.freq_hz         = PWM_FREQ;
  timer.clk_cfg         = LEDC_AUTO_CLK;
  ledc_timer_config(&timer);

  ledc_channel_config_t ch = {};
  ch.gpio_num   = PIN_VACUUM_PWM;
  ch.speed_mode = LEDC_LOW_SPEED_MODE;
  ch.channel    = LEDC_CHANNEL_0;
  ch.timer_sel  = LEDC_TIMER_0;
  ch.duty       = 0;
  ledc_channel_config(&ch);
}

void Motor::SetupOutputPin(gpio_num_t pin) {
  gpio_reset_pin(pin);
  gpio_set_direction(pin, GPIO_MODE_OUTPUT);
  gpio_set_level(pin, 0);
}

void Motor::SetOneMotor(gpio_num_t pinA, gpio_num_t pinB, bool on) {
  gpio_set_level(pinB, 0);           // 후진 없음
  gpio_set_level(pinA, on ? 1 : 0);
}

void Motor::SetWheels(bool left, bool right, bool rear) {
  SetOneMotor(PIN_LEFT_IN_A,  PIN_LEFT_IN_B,  left);
  SetOneMotor(PIN_RIGHT_IN_A, PIN_RIGHT_IN_B, right);
  SetOneMotor(PIN_REAR_IN_A,  PIN_REAR_IN_B,  rear);
}

void Motor::Forward() {
  SetWheels(true, true, true);
}

void Motor::ForwardSteer(bool leftOn, bool rightOn) {
  SetWheels(leftOn, rightOn, true);
}

void Motor::TurnLeft() {
  SetWheels(false, true, false);
}

void Motor::TurnRight() {
  SetWheels(true, false, false);
}

void Motor::Stop() {
  SetWheels(false, false, false);
}

void Motor::VacuumMotor(int percent) {
  if (percent < 0)   percent = 0;
  if (percent > 100) percent = 100;

  int duty = percent * DUTY_100 / 100;
  ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}
