#pragma once
// 2D 격자 맵. 시작 위치가 (0,0), x+ = 동, y+ = 북.
// index = (y - minY) * width + (x - minX)
#include <vector>
#include <cstdint>

struct AreaObj {
  bool clearState {false};
  std::int8_t areaState {0};        // AREA_UNKNOWN / EMPTY / OBSTACLE
};

// 왼쪽 90도 회전 = +1 (자이로 각도와 같은 방향)
const int DIR_NORTH = 0;
const int DIR_WEST  = 1;
const int DIR_SOUTH = 2;
const int DIR_EAST  = 3;
const int DIR_X[4] = { 0, -1, 0, 1 };
const int DIR_Y[4] = { 1,  0, -1, 0 };

int TurnLeftDir(int dir);
int TurnRightDir(int dir);
int OppositeDir(int dir);

// FindPath 목표 종류
const int GOAL_FRONTIER  = 0;   // 미탐색 칸과 맞닿은 빈칸
const int GOAL_UNCLEANED = 1;
const int GOAL_POSITION  = 2;

class Map {
  public:
    Map();

    std::vector<AreaObj> map;
    int width  {0};
    int height {0};
    int minX   {0};
    int minY   {0};

    bool IsInside(int x, int y);
    int  ToIndex(int x, int y);
    int  IndexToX(int index);
    int  IndexToY(int index);

    std::int8_t GetState(int x, int y);              // 맵 밖이면 UNKNOWN
    bool SetState(int x, int y, std::int8_t state);  // 맵 밖이면 확장 후 기록
    void MarkEmptyIfUnknown(int x, int y);
    bool IsCleaned(int x, int y);
    void SetCleaned(int x, int y);
    void ResetAllCleaned();

    bool IsSafe(int x, int y);   // 로봇 몸체가 장애물과 겹치지 않는가

    // BFS. 성공 시 pathDirs 에 칸 단위 이동 방향 목록
    bool FindPath(int startX, int startY, int goalType,
                  int targetX, int targetY,
                  std::vector<int>& pathDirs, int& goalX, int& goalY);

    int  CountState(std::int8_t state);
    void Print(int robotX, int robotY);
    bool Reset(int newWidth, int newHeight, int newMinX, int newMinY);  // 메모리 부족 시 false

  private:
    std::vector<std::int8_t> bfsCameFrom;   // MAP_MAX_CELLS 로 미리 할당

    bool MapResizePlus(int addLeft, int addRight, int addDown, int addUp);
    bool IsGoal(int x, int y, int goalType, int targetX, int targetY);
};
