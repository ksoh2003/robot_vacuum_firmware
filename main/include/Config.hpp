#pragma once
#include "driver/gpio.h"

// 로봇 크기
const float WHEEL_DIAMETER_CM   = 6.0f;
const float PI_VALUE            = 3.14159265f;
const float WHEEL_ROUND_CM      = WHEEL_DIAMETER_CM * PI_VALUE;
const float ENCODER_COUNT_PER_ROUND = 1920.0f;

const float ROBOT_RADIUS_CM     = 15.0f;   // 실측 후 수정

// 맵: 셀 크기 = 흡입구 지름(3cm)
const float CELL_SIZE_CM        = 3.0f;
const float ENCODER_COUNT_PER_CELL = ENCODER_COUNT_PER_ROUND * CELL_SIZE_CM / WHEEL_ROUND_CM;
const int ROBOT_RADIUS_CELLS    = (int)(ROBOT_RADIUS_CM / CELL_SIZE_CM);

const int MAP_START_SIZE        = 60;
const int MAP_GROW_STEP         = 30;
const int MAP_MAX_CELLS         = 40000;   // 2B/셀 -> 80KB (ESP32 RAM 한계)

const signed char AREA_UNKNOWN  = 0;
const signed char AREA_EMPTY    = 1;
const signed char AREA_OBSTACLE = 2;

// 센서
const float SENSOR_MAX_TRUST_CM = 100.0f;  // 이보다 멀면 장애물로 기록 안 함
const float FRONT_STOP_CM       = 6.0f;    // 몸체 앞 끝 기준 정지 거리
const int   SENSOR_BEAM_HALF_CELLS = 2;    // 빔 퍼짐 폭(좌우)

// 초음파 장착 위치(로봇 중심 기준 앞/왼쪽 cm)와 각도(왼쪽 +). 실측 후 수정
const int SENSOR_LEFT45  = 0;
const int SENSOR_FRONT   = 1;
const int SENSOR_RIGHT45 = 2;
const float SENSOR_MOUNT_FORWARD_CM[3] = { 13.0f, 15.0f, 13.0f };
const float SENSOR_MOUNT_LEFT_CM[3]    = {  7.5f,  0.0f, -7.5f };
const float SENSOR_ANGLE_DEG[3]        = { 45.0f,  0.0f, -45.0f };

// 자이로: 각도가 반대로 움직이면 -1.0f
const float GYRO_DIRECTION      = 1.0f;
// 배율 보정: TEST_MODE=true 로 업로드 -> 손으로 왼쪽 10바퀴 -> GYRO_SCALE = 3600 / 출력값
const bool  GYRO_SCALE_TEST_MODE = false;
const float GYRO_SCALE          = 1.0f;
const float GYRO_DEADBAND_DPS   = 0.5f;    // 도/초, 이하 노이즈로 무시
const int   GYRO_BIAS_UPDATE_MS = 300;     // 정지 시 영점 재측정 시간
const float TURN_TOLERANCE_DEG  = 3.0f;
const float STRAIGHT_FIX_DEG    = 2.0f;

// 핀 (초음파: LEFT = 좌측 45도, FRONT = 정면, RIGHT = 우측 45도)
const gpio_num_t PIN_HC_LEFT_TRIG   = GPIO_NUM_4;
const gpio_num_t PIN_HC_LEFT_ECHO   = GPIO_NUM_34;
const gpio_num_t PIN_HC_RIGHT_TRIG  = GPIO_NUM_13;
const gpio_num_t PIN_HC_RIGHT_ECHO  = GPIO_NUM_35;
const gpio_num_t PIN_HC_FRONT_TRIG  = GPIO_NUM_14;
const gpio_num_t PIN_HC_FRONT_ECHO  = GPIO_NUM_36;

const gpio_num_t PIN_MPU_SDA        = GPIO_NUM_16;
const gpio_num_t PIN_MPU_SCL        = GPIO_NUM_17;

const gpio_num_t PIN_ENCODER_A      = GPIO_NUM_32;
const gpio_num_t PIN_ENCODER_B      = GPIO_NUM_33;

// 바퀴 모터: (IN_A, IN_B) = (1,0) 정회전, (0,0) 정지. 반대로 돌면 A/B 핀 교체
const gpio_num_t PIN_LEFT_IN_A      = GPIO_NUM_21;  // 전방 왼쪽
const gpio_num_t PIN_LEFT_IN_B      = GPIO_NUM_22;
const gpio_num_t PIN_RIGHT_IN_A     = GPIO_NUM_23;  // 전방 오른쪽
const gpio_num_t PIN_RIGHT_IN_B     = GPIO_NUM_25;
const gpio_num_t PIN_REAR_IN_A      = GPIO_NUM_26;  // 후방 구동 (엔코더)
const gpio_num_t PIN_REAR_IN_B      = GPIO_NUM_27;

const gpio_num_t PIN_VACUUM_PWM     = GPIO_NUM_18;
const gpio_num_t PIN_VACUUM_DIR     = GPIO_NUM_19;

// BOOT 버튼. 부팅 후 REMAP_WAIT_MS 안에 누르면 저장된 맵 삭제 후 재매핑
// (누른 채 리셋하면 다운로드 모드로 들어가므로 주의)
const gpio_num_t PIN_REMAP_BUTTON   = GPIO_NUM_0;
const int REMAP_WAIT_MS             = 3000;

const int VACUUM_POWER_PERCENT  = 70;
