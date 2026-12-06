// 지그재그 청소: 직진 -> 옆 줄로 이동 -> 막히면 BFS 로 가장 가까운 미청소 칸
#include "Robot.hpp"
#include "Config.hpp"
#include <iostream>

const int CLEANING_MAX_LOOPS = 20000;

bool Robot::IsCleanable(int x, int y) {
  return map.IsSafe(x, y) && !map.IsCleaned(x, y);
}

int Robot::CountCleanableAhead(int fromX, int fromY, int lookDir) {
  int count = 0;
  int x = fromX + DIR_X[lookDir];
  int y = fromY + DIR_Y[lookDir];
  while (IsCleanable(x, y)) {
    count++;
    x += DIR_X[lookDir];
    y += DIR_Y[lookDir];
  }
  return count;
}

int Robot::CountCleanedCells() {
  int count = 0;
  for (int i = 0; i < (int)map.map.size(); i++) {
    if (map.map[i].clearState) count++;
  }
  return count;
}

void Robot::StartCleaning() {
  std::cout << "========== 청소 시작 ==========" << std::endl;

  posX = 0;
  posY = 0;
  dir = DIR_NORTH;
  map.ResetAllCleaned();
  map.SetCleaned(posX, posY);

  motor.VacuumMotor(VACUUM_POWER_PERCENT);

  int laneDir = DIR_NORTH;
  int sideDir = DIR_EAST;

  int failCount = 0;
  int lastCleaned = CountCleanedCells();

  for (int loop = 0; loop < CLEANING_MAX_LOOPS; loop++) {
    int ahead = CountCleanableAhead(posX, posY, laneDir);
    if (ahead > 0) {
      TurnTo(laneDir);
      DriveCells(ahead, false);
    }
    else if (IsCleanable(posX + DIR_X[sideDir], posY + DIR_Y[sideDir])) {
      TurnTo(sideDir);
      DriveCells(1, false);
      laneDir = OppositeDir(laneDir);
    }
    else {
      std::vector<int> path;
      int goalX = 0, goalY = 0;
      bool found = map.FindPath(posX, posY, GOAL_UNCLEANED, 0, 0, path, goalX, goalY);
      if (!found) {
        std::cout << "[Cleaning] 청소할 곳이 더 없음" << std::endl;
        break;
      }

      FollowPath(path, false);

      // 가장 길게 이어진 방향을 진행 방향으로, 좌/우 중 많은 쪽을 옆 방향으로
      int bestLength = -1;
      for (int d = 0; d < 4; d++) {
        int length = CountCleanableAhead(posX, posY, d);
        if (length > bestLength) {
          bestLength = length;
          laneDir = d;
        }
      }
      int leftDir = TurnLeftDir(laneDir);
      int rightDir = TurnRightDir(laneDir);
      if (CountCleanableAhead(posX, posY, leftDir) > CountCleanableAhead(posX, posY, rightDir)) {
        sideDir = leftDir;
      } else {
        sideDir = rightDir;
      }

      // 3회 연속 진전 없으면 목표 칸 포기
      int cleanedNow = CountCleanedCells();
      if (cleanedNow == lastCleaned) {
        failCount++;
        if (failCount >= 3) {
          std::cout << "[Cleaning] (" << goalX << ", " << goalY << ") 도달 불가 -> 건너뜀" << std::endl;
          map.SetCleaned(goalX, goalY);
          failCount = 0;
        }
      } else {
        failCount = 0;
      }
    }

    lastCleaned = CountCleanedCells();
  }

  motor.VacuumMotor(0);
  std::cout << "[Cleaning] 청소한 칸: " << CountCleanedCells() << std::endl;

  GoHome(false);
  map.Print(posX, posY);
  std::cout << "========== 청소 끝 ==========" << std::endl;
}
