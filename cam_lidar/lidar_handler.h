// --- START OF FILE lidar_handler.h ---
#pragma once
#include <LDS_LDROBOT_LD14P.h>
#include <vector>

// 外部对象声明
extern LDS_LDROBOT_LD14P lidar;
extern HardwareSerial LidarSerial;

// 数据结构，用于缓存一圈的雷达数据
struct LidarPoint {
  float angle_deg;
  float distance_mm;
};
extern std::vector<LidarPoint> g_lidarScanPoints;
extern bool g_lidarScanComplete;

// 函数声明
void setupLidar();
void processLidar(); // 在主循环中调用
int lidar_serial_read_callback();
size_t lidar_serial_write_callback(const uint8_t * buffer, size_t length);
void lidar_scan_point_callback(float angle_deg, float distance_mm, float quality, bool scan_completed);

// --- END OF FILE lidar_handler.h ---