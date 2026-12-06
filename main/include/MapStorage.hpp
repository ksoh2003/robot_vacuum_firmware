#pragma once
// 맵을 플래시 "mapdata" 파티션(partitions.csv)에 저장. clearState 는 저장 안 함.
#include "Map.hpp"

bool SaveMapToFlash(Map& map);
bool LoadMapFromFlash(Map& map);   // 없거나 손상 시 false
void EraseMapInFlash();
