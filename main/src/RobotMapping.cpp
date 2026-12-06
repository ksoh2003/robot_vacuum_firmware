// 프런티어 탐색: 미탐색 칸과 맞닿은 가장 가까운 빈칸으로 이동하며 기록, 없으면 종료
#include "Robot.hpp"
#include "Config.hpp"
#include <iostream>
#include <cmath>

const int MAPPING_MAX_LOOPS = 5000;

void Robot::MarkRobotBodyEmpty() {
  int r = ROBOT_RADIUS_CELLS;
  for (int dy = -r; dy <= r; dy++) {
    for (int dx = -r; dx <= r; dx++) {
      if (dx * dx + dy * dy > r * r) continue;
      map.MarkEmptyIfUnknown(posX + dx, posY + dy);
    }
  }
}

// 센서 빔 위 distanceCm 지점의 로봇 기준 좌표 (앞 cm, 왼쪽 cm)
void Robot::SensorHitPoint(int sensorIndex, float distanceCm, float& forwardCm, float& leftCm) {
  float angleRad = SENSOR_ANGLE_DEG[sensorIndex] * PI_VALUE / 180.0f;
  forwardCm = SENSOR_MOUNT_FORWARD_CM[sensorIndex] + std::cos(angleRad) * distanceCm;
  leftCm    = SENSOR_MOUNT_LEFT_CM[sensorIndex]    + std::sin(angleRad) * distanceCm;
}

// 빔을 반 칸씩 따라가며 빈공간 기록, 끝 지점은 장애물
void Robot::MarkSensorBeam(int sensorIndex, float distanceCm) {
  if (distanceCm < 0) return;

  bool seeObstacle = (distanceCm <= SENSOR_MAX_TRUST_CM);
  if (!seeObstacle) distanceCm = SENSOR_MAX_TRUST_CM;

  // 로봇 기준 앞/왼쪽 -> 맵 방향
  int leftDir = TurnLeftDir(dir);
  float frontX = DIR_X[dir],     frontY = DIR_Y[dir];
  float leftX  = DIR_X[leftDir], leftY  = DIR_Y[leftDir];

  float robotXcm = posX * CELL_SIZE_CM;
  float robotYcm = posY * CELL_SIZE_CM;

  // 빔 폭 방향 (빔과 수직)
  float angleRad = SENSOR_ANGLE_DEG[sensorIndex] * PI_VALUE / 180.0f;
  float sideForward = -std::sin(angleRad);
  float sideLeft    =  std::cos(angleRad);

  // 장애물 2칸 앞까지 빈공간
  float freeEnd = distanceCm - CELL_SIZE_CM * 2;
  for (float t = 0.0f; t <= freeEnd; t += CELL_SIZE_CM / 2) {
    float forwardCm, leftCm;
    SensorHitPoint(sensorIndex, t, forwardCm, leftCm);

    for (int side = -SENSOR_BEAM_HALF_CELLS; side <= SENSOR_BEAM_HALF_CELLS; side++) {
      float f = forwardCm + sideForward * side * CELL_SIZE_CM;
      float l = leftCm    + sideLeft    * side * CELL_SIZE_CM;

      float xCm = robotXcm + frontX * f + leftX * l;
      float yCm = robotYcm + frontY * f + leftY * l;
      map.MarkEmptyIfUnknown((int)std::lround(xCm / CELL_SIZE_CM),
                             (int)std::lround(yCm / CELL_SIZE_CM));
    }
  }

  if (seeObstacle) {
    float forwardCm, leftCm;
    SensorHitPoint(sensorIndex, distanceCm, forwardCm, leftCm);
    float xCm = robotXcm + frontX * forwardCm + leftX * leftCm;
    float yCm = robotYcm + frontY * forwardCm + leftY * leftCm;
    map.SetState((int)std::lround(xCm / CELL_SIZE_CM),
                 (int)std::lround(yCm / CELL_SIZE_CM), AREA_OBSTACLE);
  }
}

void Robot::ScanAround() {
  MarkSensorBeam(SENSOR_LEFT45,  sensor.ReadCm(SENSOR_LEFT45));
  MarkSensorBeam(SENSOR_FRONT,   sensor.ReadCm(SENSOR_FRONT));
  MarkSensorBeam(SENSOR_RIGHT45, sensor.ReadCm(SENSOR_RIGHT45));
}

void Robot::StartMapping() {
  std::cout << "========== 매핑 시작 ==========" << std::endl;

  posX = 0;
  posY = 0;
  dir = DIR_NORTH;

  // 센서가 정면 ±45도만 보므로 4방향으로 돌며 360도 스캔
  MarkRobotBodyEmpty();
  ScanAround();
  TurnTo(DIR_WEST);
  ScanAround();
  TurnTo(DIR_SOUTH);
  ScanAround();
  TurnTo(DIR_EAST);
  ScanAround();

  int failCount = 0;

  for (int loop = 0; loop < MAPPING_MAX_LOOPS; loop++) {
    std::vector<int> path;
    int goalX = 0, goalY = 0;

    bool found = map.FindPath(posX, posY, GOAL_FRONTIER, 0, 0, path, goalX, goalY);
    if (!found) {
      std::cout << "[Mapping] 더 탐색할 곳이 없음" << std::endl;
      break;
    }

    int beforeX = posX;
    int beforeY = posY;

    bool arrived = FollowPath(path, true);

    if (arrived) {
      failCount = 0;
      continue;
    }

    if (posX == beforeX && posY == beforeY) {
      failCount++;
    } else {
      failCount = 0;
    }

    // 3회 연속 제자리면 목표를 장애물로 처리
    if (failCount >= 3) {
      std::cout << "[Mapping] (" << goalX << ", " << goalY << ") 도달 불가 -> 제외" << std::endl;
      map.SetState(goalX, goalY, AREA_OBSTACLE);
      failCount = 0;
    }
  }

  std::cout << "[Mapping] 빈공간 " << map.CountState(AREA_EMPTY)
            << " 칸, 장애물 " << map.CountState(AREA_OBSTACLE) << " 칸" << std::endl;

  GoHome(true);
  map.Print(posX, posY);
  std::cout << "========== 매핑 끝 ==========" << std::endl;
}
