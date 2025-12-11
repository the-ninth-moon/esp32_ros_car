// --- START OF FILE cam_lidar.ino ---

// 核心库
#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsClient.h>
#include <LDS_LDROBOT_LD14P.h>
#include <WebServer.h>    
#include <Preferences.h>  

// 自定义模块
#include "config.h"
#include "config_manager.h"
#include "network_handler.h"
#include "lidar_handler.h"

// --- config.h 中 extern 变量的定义 ---
const unsigned long WIFI_CONNECT_TIMEOUT = 10000;
const char* AP_SSID = "esp-lidar-setup";
const char* AP_PASSWORD = "password";
const uint16_t SERVER_PORT = 8888; // WebSocket服务器端口

extern WebServer server;
extern const char* HTML_HEADER;
extern const char* HTML_FOOTER;

// --- 全局配置变量 ---
Configuration g_config; 

// --- 全局对象定义 ---
WebSocketsClient webSocket;  // 改用WebSocket客户端
LDS_LDROBOT_LD14P lidar;
HardwareSerial LidarSerial(LIDAR_SERIAL_PORT);

void setup() {
  Serial.begin(115200);
  
  // 检查是否设置了强制AP模式的标志位
  Preferences prefs;
  prefs.begin("car-config", false);
  bool force_ap = prefs.getBool("force_ap", false);
  if (force_ap) {
    prefs.putBool("force_ap", false);
    prefs.end();
    Serial.println("Force AP flag is set. Starting Configuration Portal.");
    startConfigurationPortal(g_config);
  }
  prefs.end();
  
  Serial.println("\n--- ESP32 LiDAR Hub (WebSocket) Booting Up ---");

  // 1. 加载配置
  if (!loadConfiguration(g_config)) {
    Serial.println("No valid configuration found. Starting Configuration Portal.");
    startConfigurationPortal(g_config);
  }

  // 2. 连接WiFi
  Serial.println("Configuration loaded:");
  Serial.print("  SSID: "); Serial.println(g_config.ssid);
  Serial.print("  Server IP: "); Serial.println(g_config.server_ip);
  
  if (!setupWiFi()) {
    Serial.println("WiFi connection failed. Starting Configuration Portal.");
    startConfigurationPortal(g_config);
  }
  
  // 在STA模式下启动Web服务器以提供重新配置入口
  extern void handleReconfigureRequest();
  server.on("/", [](){
    String page = HTML_HEADER;
    page += "<h1>Device is Online</h1>";
    page += "<p>Current Server IP: " + g_config.server_ip + "</p>";
    page += "<p>WebSocket Port: " + String(g_config.server_port) + "</p>";
    page += "<form action='/reconfigure' method='POST'>";
    page += "<input type='submit' value='Change Settings (Reboot to AP Mode)'>";
    page += "</form>";
    page += HTML_FOOTER;
    server.send(200, "text/html", page);
  });
  server.on("/reconfigure", HTTP_POST, handleReconfigureRequest);
  server.begin();
  Serial.println("HTTP server started for reconfiguration.");
  
  // 3. 初始化WebSocket通信
  setupWebSocket();
  
  // 4. 初始化雷达
  setupLidar();

  Serial.println("--- Setup Complete, Entering Main Loop ---");
}

void loop() {
  // WebSocket需要在loop中持续调用以处理连接和消息
  webSocket.loop();
  
  server.handleClient();
  processLidar();

  if (g_lidarScanComplete) {
    sendLidarDataViaWebSocket();
    g_lidarScanComplete = false; 
  }
}