#include "Robot.hpp"
#include "Config.hpp"
#include <iostream>
#include <cmath>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

Robot::Robot(Motor& motor, Sensor& sensor, Map& map)
    : motor(motor), sensor(sensor), map(map) {
}

// -180~180, + 면 왼쪽으로 더 돌아야 함
float Robot::AngleError(float targetDeg) {
  float error = targetDeg - sensor.GetHeading();
  while (error > 180.0f)   error -= 360.0f;
  while (error <= -180.0f) error += 360.0f;
  return error;
}

void Robot::TurnTo(int newDir) {
  float target = newDir * 90.0f;

  // ON/OFF 모터라 오버슈트가 생기므로 최대 3회 재보정
  for (int attempt = 0; attempt < 3; attempt++) {
    std::int64_t startUs = esp_timer_get_time();

    while (true) {
      float error = AngleError(target);
      if (std::fabs(error) <= TURN_TOLERANCE_DEG) break;

      if (error > 0) motor.TurnLeft();
      else           motor.TurnRight();

      if (esp_timer_get_time() - startUs > 8000000) {
        std::cout << "[Move] 회전 시간 초과" << std::endl;
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(10));
    }

    StopAndSettle();

    if (std::fabs(AngleError(target)) <= TURN_TOLERANCE_DEG * 2) break;
  }

  dir = newDir;
}

// 장애물 감지·다음 칸 위험·바퀴 막힘 시 조기 정지
int Robot::DriveCells(int cells, bool mapping) {
  if (cells <= 0) return 0;

  float targetHeading = dir * 90.0f;
  int moved = 0;

  sensor.ClearEncoder();
  motor.Forward();

  int lastCount = 0;
  bool checkLeftNext = true;
  std::int64_t lastMoveUs = esp_timer_get_time();

  while (true) {
    int count = sensor.GetEncoderCount();

    int passed = (int)(count / ENCODER_COUNT_PER_CELL);
    while (moved < passed) {
      moved++;
      posX += DIR_X[dir];
      posY += DIR_Y[dir];
      OnEnterCell(mapping);
    }
    if (moved >= cells) break;

    if (!map.IsSafe(posX + DIR_X[dir], posY + DIR_Y[dir])) break;

    // 측정 1회 최대 ~30ms 라 45도 센서는 좌/우 번갈아 확인
    float front = sensor.ReadCm(SENSOR_FRONT);
    if (IsObstacleInPath(SENSOR_FRONT, front)) {
      std::cout << "[Move] 정면 장애물! 정지" << std::endl;
      MarkSensorBeam(SENSOR_FRONT, front);
      break;
    }

    int sideSensor = (checkLeftNext ? SENSOR_LEFT45 : SENSOR_RIGHT45);
    checkLeftNext = !checkLeftNext;
    float side = sensor.ReadCm(sideSensor);
    if (IsObstacleInPath(sideSensor, side)) {
      std::cout << "[Move] 대각선 앞 장애물! 정지" << std::endl;
      MarkSensorBeam(sideSensor, side);
      break;
    }

    // 1초간 엔코더 변화 없음 = 센서에 안 보이는 낮은 장애물
    if (count != lastCount) {
      lastCount = count;
      lastMoveUs = esp_timer_get_time();
    } else if (esp_timer_get_time() - lastMoveUs > 1000000) {
      std::cout << "[Move] 바퀴가 막힘! 정지" << std::endl;
      map.SetState(posX + DIR_X[dir] * (ROBOT_RADIUS_CELLS + 1),
                   posY + DIR_Y[dir] * (ROBOT_RADIUS_CELLS + 1), AREA_OBSTACLE);
      break;
    }

    float error = AngleError(targetHeading);
    if (error > STRAIGHT_FIX_DEG) {
      motor.ForwardSteer(false, true);
    } else if (error < -STRAIGHT_FIX_DEG) {
      motor.ForwardSteer(true, false);
    } else {
      motor.Forward();
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }

  StopAndSettle();

  // 관성 이동 반영 (반 칸 이상이면 한 칸)
  int finalCells = (int)((sensor.GetEncoderCount() + ENCODER_COUNT_PER_CELL / 2) / ENCODER_COUNT_PER_CELL);
  while (moved < finalCells) {
    moved++;
    posX += DIR_X[dir];
    posY += DIR_Y[dir];
    OnEnterCell(mapping);
  }

  return moved;
}

void Robot::StopAndSettle() {
  motor.Stop();
  vTaskDelay(pdMS_TO_TICKS(200));

  sensor.StartBiasUpdate();
  vTaskDelay(pdMS_TO_TICKS(GYRO_BIAS_UPDATE_MS));
  sensor.FinishBiasUpdate();
}

// 몸체 폭 안 + 앞 끝에서 FRONT_STOP_CM 이내면 막힘 (옆벽에는 멈추지 않도록)
bool Robot::IsObstacleInPath(int sensorIndex, float distanceCm) {
  if (distanceCm < 0) return false;

  float forwardCm, leftCm;
  SensorHitPoint(sensorIndex, distanceCm, forwardCm, leftCm);

  bool insideBodyWidth = std::fabs(leftCm) <= ROBOT_RADIUS_CM + 1.0f;
  bool tooClose = forwardCm < ROBOT_RADIUS_CM + FRONT_STOP_CM;
  return insideBodyWidth && tooClose;
}

// 흡입구가 로봇 중앙에 있다고 가정
void Robot::OnEnterCell(bool mapping) {
  if (mapping) {
    MarkRobotBodyEmpty();
    ScanAround();
  } else {
    map.SetCleaned(posX, posY);
  }
}

// 같은 방향이 연속되면 묶어서 한 번에 직진. 막히면 false
bool Robot::FollowPath(std::vector<int>& pathDirs, bool mapping) {
  int i = 0;
  int total = pathDirs.size();

  while (i < total) {
    int moveDir = pathDirs[i];
    int run = 1;
    while (i + run < total && pathDirs[i + run] == moveDir) {
      run++;
    }

    TurnTo(moveDir);
    int moved = DriveCells(run, mapping);
    if (moved != run) return false;

    i += run;
  }
  return true;
}

bool Robot::GoHome(bool mapping) {
  for (int attempt = 0; attempt < 10; attempt++) {
    if (posX == 0 && posY == 0) {
      TurnTo(DIR_NORTH);
      std::cout << "[Move] 시작 위치 도착" << std::endl;
      return true;
    }

    std::vector<int> path;
    int goalX = 0, goalY = 0;
    if (!map.FindPath(posX, posY, GOAL_POSITION, 0, 0, path, goalX, goalY)) {
      std::cout << "[Move] 시작 위치로 가는 길이 없음" << std::endl;
      return false;
    }
    FollowPath(path, mapping);
  }
  return false;
}
