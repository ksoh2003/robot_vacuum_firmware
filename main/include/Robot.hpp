#pragma once
// 위치: 엔코더(칸 단위), 방향: 자이로(4방향).
// 청소 시작 시 로봇을 매핑 시작 위치·방향에 두어야 함.
#include <vector>
#include "Map.hpp"
#include "Motor.hpp"
#include "Sensor.hpp"

class Robot {
  public:
    Robot(Motor& motor, Sensor& sensor, Map& map);

    void StartMapping();
    void StartCleaning();

  private:
    Motor&  motor;
    Sensor& sensor;
    Map&    map;

    int posX {0};
    int posY {0};
    int dir  {DIR_NORTH};

    // RobotMove.cpp
    void TurnTo(int newDir);
    int  DriveCells(int cells, bool mapping);   // 실제 이동한 칸 수 반환
    bool FollowPath(std::vector<int>& pathDirs, bool mapping);
    bool GoHome(bool mapping);
    void OnEnterCell(bool mapping);
    float AngleError(float targetDeg);
    void StopAndSettle();   // 정지 + 관성 대기 + 영점 재측정
    bool IsObstacleInPath(int sensorIndex, float distanceCm);

    // RobotMapping.cpp
    void MarkRobotBodyEmpty();
    void ScanAround();
    void SensorHitPoint(int sensorIndex, float distanceCm, float& forwardCm, float& leftCm);
    void MarkSensorBeam(int sensorIndex, float distanceCm);

    // RobotCleaning.cpp
    bool IsCleanable(int x, int y);
    int  CountCleanableAhead(int fromX, int fromY, int lookDir);
    int  CountCleanedCells();
};
