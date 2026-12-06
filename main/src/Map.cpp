#include "Map.hpp"
#include "Config.hpp"
#include <iostream>
#include <queue>
#include <algorithm>
#include <string>
#include "esp_heap_caps.h"

int TurnLeftDir(int dir)  { return (dir + 1) % 4; }
int TurnRightDir(int dir) { return (dir + 3) % 4; }
int OppositeDir(int dir)  { return (dir + 2) % 4; }

Map::Map() {
  // 힙 단편화 전에 BFS 버퍼를 최대 크기로 미리 할당
  bfsCameFrom.resize(MAP_MAX_CELLS);

  Reset(MAP_START_SIZE, MAP_START_SIZE, -MAP_START_SIZE / 2, -MAP_START_SIZE / 2);
}

bool Map::Reset(int newWidth, int newHeight, int newMinX, int newMinY) {
  std::vector<AreaObj> empty;
  map.swap(empty);   // clear() 와 달리 메모리까지 반환

  int needBytes = newWidth * newHeight * (int)sizeof(AreaObj);
  int freeBlock = (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  if (newWidth * newHeight > MAP_MAX_CELLS || needBytes + 4096 > freeBlock) {
    std::cout << "[Map] 메모리 부족, 맵을 만들 수 없음" << std::endl;
    width = height = minX = minY = 0;
    return false;
  }

  width  = newWidth;
  height = newHeight;
  minX   = newMinX;
  minY   = newMinY;

  map.resize(width * height);
  return true;
}

bool Map::IsInside(int x, int y) {
  if (x < minX || x >= minX + width)  return false;
  if (y < minY || y >= minY + height) return false;
  return true;
}

int Map::ToIndex(int x, int y) {
  if (!IsInside(x, y)) return -1;
  return (y - minY) * width + (x - minX);
}

int Map::IndexToX(int index) {
  return index % width + minX;
}

int Map::IndexToY(int index) {
  return index / width + minY;
}

std::int8_t Map::GetState(int x, int y) {
  int index = ToIndex(x, y);
  if (index < 0) return AREA_UNKNOWN;
  return map[index].areaState;
}

bool Map::SetState(int x, int y, std::int8_t state) {
  if (!IsInside(x, y)) {
    int addLeft = 0, addRight = 0, addDown = 0, addUp = 0;

    if (x < minX)           addLeft  = (minX - x) + MAP_GROW_STEP;
    if (x >= minX + width)  addRight = (x - (minX + width) + 1) + MAP_GROW_STEP;
    if (y < minY)           addDown  = (minY - y) + MAP_GROW_STEP;
    if (y >= minY + height) addUp    = (y - (minY + height) + 1) + MAP_GROW_STEP;

    if (!MapResizePlus(addLeft, addRight, addDown, addUp)) {
      return false;
    }
  }

  map[ToIndex(x, y)].areaState = state;
  return true;
}

void Map::MarkEmptyIfUnknown(int x, int y) {
  if (GetState(x, y) == AREA_UNKNOWN) {
    SetState(x, y, AREA_EMPTY);
  }
}

bool Map::IsCleaned(int x, int y) {
  int index = ToIndex(x, y);
  if (index < 0) return false;
  return map[index].clearState;
}

void Map::SetCleaned(int x, int y) {
  int index = ToIndex(x, y);
  if (index < 0) return;
  map[index].clearState = true;
}

void Map::ResetAllCleaned() {
  for (int i = 0; i < (int)map.size(); i++) {
    map[i].clearState = false;
  }
}

int Map::CountState(std::int8_t state) {
  int count = 0;
  for (int i = 0; i < (int)map.size(); i++) {
    if (map[i].areaState == state) count++;
  }
  return count;
}

// 새 vector 를 만들어 같은 좌표로 복사 후 교체
bool Map::MapResizePlus(int addLeft, int addRight, int addDown, int addUp) {
  int newWidth  = width  + addLeft + addRight;
  int newHeight = height + addDown + addUp;
  int newMinX   = minX - addLeft;
  int newMinY   = minY - addDown;

  if (newWidth * newHeight > MAP_MAX_CELLS) {
    std::cout << "[Map] 최대 크기 도달, 맵을 늘릴 수 없음" << std::endl;
    return false;
  }

  int needBytes = newWidth * newHeight * (int)sizeof(AreaObj);
  int freeBlock = (int)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  if (needBytes + 4096 > freeBlock) {
    std::cout << "[Map] 메모리 부족, 맵을 늘릴 수 없음" << std::endl;
    return false;
  }

  std::vector<AreaObj> newMap(newWidth * newHeight);

  for (int oldIndex = 0; oldIndex < (int)map.size(); oldIndex++) {
    int x = IndexToX(oldIndex);
    int y = IndexToY(oldIndex);
    int newIndex = (y - newMinY) * newWidth + (x - newMinX);
    newMap[newIndex] = map[oldIndex];
  }

  map.swap(newMap);
  width  = newWidth;
  height = newHeight;
  minX   = newMinX;
  minY   = newMinY;

  std::cout << "[Map] 맵 확장: " << width << " x " << height << " 칸" << std::endl;
  return true;
}

bool Map::IsSafe(int x, int y) {
  if (GetState(x, y) != AREA_EMPTY) return false;

  int r = ROBOT_RADIUS_CELLS;
  for (int dy = -r; dy <= r; dy++) {
    for (int dx = -r; dx <= r; dx++) {
      if (dx * dx + dy * dy > r * r) continue;
      if (GetState(x + dx, y + dy) == AREA_OBSTACLE) return false;
    }
  }
  return true;
}

bool Map::IsGoal(int x, int y, int goalType, int targetX, int targetY) {
  if (goalType == GOAL_POSITION) {
    return (x == targetX && y == targetY);
  }

  if (goalType == GOAL_UNCLEANED) {
    return !IsCleaned(x, y);
  }

  // GOAL_FRONTIER: 맵 안의 미탐색 칸과 인접
  for (int d = 0; d < 4; d++) {
    int nx = x + DIR_X[d];
    int ny = y + DIR_Y[d];
    if (IsInside(nx, ny) && GetState(nx, ny) == AREA_UNKNOWN) return true;
  }
  return false;
}

bool Map::FindPath(int startX, int startY, int goalType,
                   int targetX, int targetY,
                   std::vector<int>& pathDirs, int& goalX, int& goalY) {
  pathDirs.clear();

  int startIndex = ToIndex(startX, startY);
  if (startIndex < 0) return false;

  // -1 = 미방문, 0~3 = 들어온 방향, 4 = 시작
  std::vector<std::int8_t>& cameFrom = bfsCameFrom;
  for (int i = 0; i < (int)map.size(); i++) {
    cameFrom[i] = -1;
  }
  std::queue<int> waiting;

  cameFrom[startIndex] = 4;
  waiting.push(startIndex);

  int foundIndex = -1;

  while (!waiting.empty()) {
    int index = waiting.front();
    waiting.pop();

    int x = IndexToX(index);
    int y = IndexToY(index);

    // 시작 칸은 목표에서 제외 (무한 반복 방지)
    if (index != startIndex && IsGoal(x, y, goalType, targetX, targetY)) {
      foundIndex = index;
      break;
    }

    for (int d = 0; d < 4; d++) {
      int nx = x + DIR_X[d];
      int ny = y + DIR_Y[d];
      int nIndex = ToIndex(nx, ny);

      if (nIndex < 0) continue;
      if (cameFrom[nIndex] != -1) continue;
      if (!IsSafe(nx, ny)) continue;

      cameFrom[nIndex] = d;
      waiting.push(nIndex);
    }
  }

  if (foundIndex < 0) return false;

  goalX = IndexToX(foundIndex);
  goalY = IndexToY(foundIndex);

  int x = goalX;
  int y = goalY;
  while (!(x == startX && y == startY)) {
    int d = cameFrom[ToIndex(x, y)];
    pathDirs.push_back(d);
    x -= DIR_X[d];
    y -= DIR_Y[d];
  }

  std::reverse(pathDirs.begin(), pathDirs.end());
  return true;
}

// R = 로봇, # = 장애물, . = 빈공간, o = 청소 완료, 공백 = 미탐색
void Map::Print(int robotX, int robotY) {
  std::cout << "----- MAP " << width << " x " << height
            << " (x:" << minX << "~" << minX + width - 1
            << ", y:" << minY << "~" << minY + height - 1 << ") -----" << std::endl;

  for (int y = minY + height - 1; y >= minY; y--) {
    std::string line;
    for (int x = minX; x < minX + width; x++) {
      if (x == robotX && y == robotY) {
        line += 'R';
        continue;
      }
      std::int8_t state = GetState(x, y);
      if (state == AREA_OBSTACLE)   line += '#';
      else if (state == AREA_EMPTY) line += IsCleaned(x, y) ? 'o' : '.';
      else                          line += ' ';
    }
    std::cout << line << std::endl;
  }
}
