// --- START OF FILE network_handler.h ---

#pragma once
#include <WebSocketsClient.h>
#include "mpu_handler.h"
#include "config_manager.h"

// --- 全局对象声明 ---
extern WebSocketsClient webSocket;
extern IMUData g_imuData;
extern Configuration g_config;

// --- 函数声明 ---
// WiFi设置
bool setupWiFi();

// WebSocket设置和处理
void setupWebSocket();
void webSocketEvent(WStype_t type, uint8_t * payload, size_t length);
void sendSensorDataViaWebSocket();

// 连接管理
void updateNetworkStatus(); // 职责变为调用 webSocket.loop()

// 全局变量声明
extern bool g_isMoving;
extern unsigned long g_lastMoveCommandTime;
extern bool isServerConnected; // 将连接状态变量声明为 extern