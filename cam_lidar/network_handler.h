// --- START OF FILE network_handler.h ---

#pragma once
#include <WebSocketsClient.h>
#include "config_manager.h"
#include "lidar_handler.h"

// 全局对象声明
extern WebSocketsClient webSocket;
extern Configuration g_config;

// 函数声明
bool setupWiFi();
void setupWebSocket();
void sendLidarDataViaWebSocket();
void sendLidarDataViaWebSocket_Binary();
void webSocketEvent(WStype_t type, uint8_t * payload, size_t length);

// 二进制数据包结构
#pragma pack(push, 1)
struct LidarPacketHeader {
  uint16_t scan_id;       // 扫描帧的ID
  uint16_t chunk_idx;     // 当前分片的索引
  uint16_t total_chunks;  // 总分片数
  uint16_t point_count;   // 这个分片包含的点数
};

struct LidarPacketPoint {
  float angle_deg;
  uint16_t distance_mm;
};
#pragma pack(pop)