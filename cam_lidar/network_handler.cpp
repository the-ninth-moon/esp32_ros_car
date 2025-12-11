// --- START OF FILE network_handler.cpp ---

#include <WiFi.h>
#include <ArduinoJson.h>
#include <WebSocketsClient.h>
#include "network_handler.h"
#include "config.h"
#include <math.h>

// 全局变量
extern Configuration g_config;
static uint16_t scan_id_counter = 0;
static bool ws_connected = false;

bool setupWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(g_config.ssid.c_str(), g_config.password.c_str()); 
  Serial.print("Connecting to WiFi...");
  unsigned long startAttemptTime = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < WIFI_CONNECT_TIMEOUT) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nFailed to connect to STA.");
    return false;
  } else {
    Serial.println("\nWiFi connected!");
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
    return true;
  }
}

void webSocketEvent(WStype_t type, uint8_t * payload, size_t length) {
  switch(type) {
    case WStype_DISCONNECTED:
      Serial.println("[WebSocket] Disconnected!");
      ws_connected = false;
      break;
    case WStype_CONNECTED:
      Serial.printf("[WebSocket] Connected to: %s\n", payload);
      ws_connected = true;
      // 发送初始化消息
      webSocket.sendTXT("{\"id\":\"ESP32_LIDAR\",\"type\":\"connected\"}");
      break;
    case WStype_TEXT:
      Serial.printf("[WebSocket] Received text: %s\n", payload);
      break;
    case WStype_BIN:
      Serial.printf("[WebSocket] Received binary data: %u bytes\n", length);
      break;
    case WStype_PING:
      Serial.println("[WebSocket] Received ping");
      break;
    case WStype_PONG:
      Serial.println("[WebSocket] Received pong");
      break;
  }
}

void setupWebSocket() {
  // 配置WebSocket连接
  // 注意：server_port 应该是 WebSocket 服务器的端口
  webSocket.begin(g_config.server_ip.c_str(), g_config.server_port, "/");
  
  // 设置事件回调
  webSocket.onEvent(webSocketEvent);
  
  // 设置重连间隔（毫秒）
  webSocket.setReconnectInterval(5000);
  
  // 启用心跳（可选，帮助保持连接）
  webSocket.enableHeartbeat(15000, 3000, 2);
  
  Serial.println("WebSocket client initialized.");
}

void sendLidarDataViaWebSocket() {
  if (!ws_connected || g_lidarScanPoints.empty()) {
    g_lidarScanPoints.clear();
    return;
  }

  // 分包逻辑
  const int MAX_POINTS_PER_CHUNK = 80;

  int total_points = g_lidarScanPoints.size();
  int total_chunks = ceil((float)total_points / MAX_POINTS_PER_CHUNK);

  scan_id_counter++;

  for (int i = 0; i < total_chunks; ++i) {
    DynamicJsonDocument doc(2048);

    doc["id"] = "ESP32_LIDAR";
    doc["type"] = "lidar_scan_chunk";
    doc["scan_id"] = scan_id_counter;
    doc["chunk_idx"] = i;
    doc["total_chunks"] = total_chunks;

    JsonArray data = doc.createNestedArray("data");
    
    int start_index = i * MAX_POINTS_PER_CHUNK;
    int end_index = min(start_index + MAX_POINTS_PER_CHUNK, total_points);

    for (int j = start_index; j < end_index; ++j) {
      data.add(g_lidarScanPoints[j].angle_deg);
      data.add(g_lidarScanPoints[j].distance_mm);
    }
    
    String output;
    serializeJson(doc, output);
    
    // 通过WebSocket发送JSON文本
    webSocket.sendTXT(output);
    
    // 在分包之间加入微小的延迟
    delay(1); 
  }

  g_lidarScanPoints.clear();
}