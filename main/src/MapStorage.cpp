#include "MapStorage.hpp"
#include "Config.hpp"
#include <iostream>
#include <cstdint>
#include "esp_partition.h"

const std::uint32_t MAP_MAGIC = 0x4D415031;   // 'MAP1'
const int FLASH_SECTOR_SIZE = 4096;           // 플래시 삭제 단위
const int CHUNK_SIZE = 1024;

struct MapFileHeader {
  std::uint32_t magic;
  std::int32_t  width;
  std::int32_t  height;
  std::int32_t  minX;
  std::int32_t  minY;
  std::uint32_t cellCount;
  std::uint32_t checksum;
};

static const esp_partition_t* FindMapPartition() {
  const esp_partition_t* part =
      esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "mapdata");
  if (part == nullptr) {
    std::cout << "[Storage] mapdata 파티션이 없습니다. partitions.csv 를 확인하세요." << std::endl;
  }
  return part;
}

static std::uint32_t MakeChecksum(Map& map) {
  std::uint32_t sum = 0;
  for (int i = 0; i < (int)map.map.size(); i++) {
    sum = sum * 31 + (std::uint8_t)map.map[i].areaState;
  }
  return sum;
}

bool SaveMapToFlash(Map& map) {
  const esp_partition_t* part = FindMapPartition();
  if (part == nullptr) return false;

  MapFileHeader header {};
  header.magic     = MAP_MAGIC;
  header.width     = map.width;
  header.height    = map.height;
  header.minX      = map.minX;
  header.minY      = map.minY;
  header.cellCount = map.map.size();
  header.checksum  = MakeChecksum(map);

  int totalBytes = sizeof(header) + header.cellCount;
  if (totalBytes > (int)part->size) {
    std::cout << "[Storage] 맵이 파티션보다 큽니다." << std::endl;
    return false;
  }

  int eraseBytes = ((totalBytes + FLASH_SECTOR_SIZE - 1) / FLASH_SECTOR_SIZE) * FLASH_SECTOR_SIZE;
  if (esp_partition_erase_range(part, 0, eraseBytes) != ESP_OK) return false;

  if (esp_partition_write(part, 0, &header, sizeof(header)) != ESP_OK) return false;

  std::uint8_t buffer[CHUNK_SIZE];
  int offset = sizeof(header);
  int index = 0;
  while (index < (int)header.cellCount) {
    int count = 0;
    while (count < CHUNK_SIZE && index < (int)header.cellCount) {
      buffer[count] = (std::uint8_t)map.map[index].areaState;
      count++;
      index++;
    }
    if (esp_partition_write(part, offset, buffer, count) != ESP_OK) return false;
    offset += count;
  }

  std::cout << "[Storage] 맵 저장 완료 (" << header.cellCount << " 칸)" << std::endl;
  return true;
}

bool LoadMapFromFlash(Map& map) {
  const esp_partition_t* part = FindMapPartition();
  if (part == nullptr) return false;

  MapFileHeader header {};
  if (esp_partition_read(part, 0, &header, sizeof(header)) != ESP_OK) return false;

  if (header.magic != MAP_MAGIC) {
    std::cout << "[Storage] 저장된 맵 없음" << std::endl;
    return false;
  }

  if (header.width <= 0 || header.height <= 0 ||
      header.cellCount != (std::uint32_t)(header.width * header.height) ||
      header.cellCount > (std::uint32_t)MAP_MAX_CELLS) {
    std::cout << "[Storage] 맵 헤더가 잘못됨" << std::endl;
    return false;
  }

  if (!map.Reset(header.width, header.height, header.minX, header.minY)) {
    std::cout << "[Storage] 메모리가 부족해 맵을 불러올 수 없음" << std::endl;
    map.Reset(MAP_START_SIZE, MAP_START_SIZE, -MAP_START_SIZE / 2, -MAP_START_SIZE / 2);
    return false;
  }

  std::uint8_t buffer[CHUNK_SIZE];
  int offset = sizeof(header);
  int index = 0;
  while (index < (int)header.cellCount) {
    int count = header.cellCount - index;
    if (count > CHUNK_SIZE) count = CHUNK_SIZE;

    if (esp_partition_read(part, offset, buffer, count) != ESP_OK) return false;

    for (int i = 0; i < count; i++) {
      map.map[index].areaState  = (std::int8_t)buffer[i];
      map.map[index].clearState = false;
      index++;
    }
    offset += count;
  }

  if (MakeChecksum(map) != header.checksum) {
    std::cout << "[Storage] 맵 데이터가 손상됨" << std::endl;
    map.Reset(MAP_START_SIZE, MAP_START_SIZE, -MAP_START_SIZE / 2, -MAP_START_SIZE / 2);
    return false;
  }

  std::cout << "[Storage] 맵 불러오기 완료 (" << map.width << " x " << map.height << ")" << std::endl;
  return true;
}

void EraseMapInFlash() {
  const esp_partition_t* part = FindMapPartition();
  if (part == nullptr) return;
  esp_partition_erase_range(part, 0, FLASH_SECTOR_SIZE);   // 헤더만 지우면 "맵 없음"
  std::cout << "[Storage] 저장된 맵 삭제" << std::endl;
}
