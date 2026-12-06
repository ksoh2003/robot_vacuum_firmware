// 부팅 -> (3초 안에 BOOT 누르면 맵 삭제) -> 맵 불러오기 또는 매핑·저장 -> 청소
#include <iostream>
#include "Config.hpp"
#include "Map.hpp"
#include "MapStorage.hpp"
#include "Motor.hpp"
#include "Robot.hpp"
#include "Sensor.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "i2cdev.h"
#include "esp_heap_caps.h"

static void PrintMemory(const char* label) {
  std::cout << "[Memory] " << label
            << " 남은 힙: " << heap_caps_get_free_size(MALLOC_CAP_8BIT)
            << " B, 가장 큰 연속 블록: " << heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)
            << " B, RobotTask 스택 여유: " << uxTaskGetStackHighWaterMark(nullptr) << " B" << std::endl;
}

// GPIO0 은 리셋 순간에만 부팅 모드 핀이므로, 부팅 후 대기 시간 동안 눌림을 확인
static bool WaitRemapButton() {
  gpio_config_t config = {};
  config.pin_bit_mask = 1ULL << PIN_REMAP_BUTTON;
  config.mode = GPIO_MODE_INPUT;
  config.pull_up_en = GPIO_PULLUP_ENABLE;
  gpio_config(&config);

  std::cout << "다시 매핑하려면 " << REMAP_WAIT_MS / 1000 << "초 안에 BOOT 버튼을 누르세요..." << std::endl;
  for (int waited = 0; waited < REMAP_WAIT_MS; waited += 20) {
    if (gpio_get_level(PIN_REMAP_BUTTON) == 0) {
      std::cout << "BOOT 버튼 감지 -> 다시 매핑합니다. 버튼을 놓고 로봇을 움직이지 마세요." << std::endl;
      while (gpio_get_level(PIN_REMAP_BUTTON) == 0) {
        vTaskDelay(pdMS_TO_TICKS(20));
      }
      vTaskDelay(pdMS_TO_TICKS(1000));   // 흔들림 멈춘 뒤 자이로 영점 측정
      return true;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
  return false;
}

// app_main 스택이 작아 별도 태스크에서 실행
static void RobotTask(void* parameter) {
  bool remap = WaitRemapButton();

  i2cdev_init();

  static Motor motor;
  static Sensor sensor;    // 생성 시 자이로 영점 측정 (움직이지 말 것)
  static Map map;
  static Robot robot(motor, sensor, map);

  PrintMemory("초기화 직후");

  if (GYRO_SCALE_TEST_MODE) {
    std::cout << "[자이로 테스트] 로봇을 손으로 왼쪽으로 정확히 10바퀴 돌리세요" << std::endl;
    while (true) {
      std::cout << "누적 회전 각도: " << sensor.GetTotalRotation() << std::endl;
      vTaskDelay(pdMS_TO_TICKS(500));
    }
  }

  if (remap) {
    EraseMapInFlash();
  }

  if (LoadMapFromFlash(map)) {
    std::cout << "저장된 맵으로 청소를 시작합니다." << std::endl;
  } else {
    std::cout << "저장된 맵이 없어 매핑을 시작합니다." << std::endl;
    robot.StartMapping();
    SaveMapToFlash(map);
  }
  PrintMemory("맵 준비 완료");

  vTaskDelay(pdMS_TO_TICKS(1000));
  robot.StartCleaning();

  PrintMemory("청소 완료");
  std::cout << "모든 작업 완료" << std::endl;
  vTaskDelete(nullptr);
}

extern "C" void app_main() {
  std::cout << "Robot Vacuum Start" << std::endl;
  xTaskCreate(RobotTask, "RobotTask", 8192, nullptr, 5, nullptr);
}
