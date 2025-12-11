// --- START OF FILE config.h ---

#pragma once

// --- WiFi & Network Settings ---
extern const unsigned long WIFI_CONNECT_TIMEOUT;

// --- Server Settings ---
extern const uint16_t SERVER_PORT;

// --- Access Point (AP) Mode Settings ---
extern const char* AP_SSID;
extern const char* AP_PASSWORD;

// --- LiDAR Pin Definitions ---
// 使用 HardwareSerial 1 (在大多数ESP32开发板上是安全的)
// 如果引脚冲突，可以改为 2
#define LIDAR_SERIAL_PORT 1 
#define LIDAR_RX_PIN 11
#define LIDAR_TX_PIN 10