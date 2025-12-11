// --- START OF FILE lidar_handler.cpp ---
#include "lidar_handler.h"
#include "config.h"
#include <Arduino.h>

// 全局变量定义
std::vector<LidarPoint> g_lidarScanPoints;
bool g_lidarScanComplete = false;

// 调试用的计数器和定时器
unsigned long g_lastBytePrintTime = 0;
int g_byteCount = 0;

void setupLidar() {
  Serial.print("LiDAR model: ");
  Serial.println(lidar.getModelName());
  
  LidarSerial.setRxBufferSize(2048); // 稍微增大缓冲区以防万一
  
  // *** 根据您的反馈修改波特率 ***
  uint32_t baud_rate = 115200; 
  Serial.printf("Attempting to begin LidarSerial on RX:%d, TX:%d at %d baud.\n", LIDAR_RX_PIN, LIDAR_TX_PIN, baud_rate);

  LidarSerial.begin(baud_rate, SERIAL_8N1, LIDAR_RX_PIN, LIDAR_TX_PIN);
  
  // 预分配内存以提高效率
  g_lidarScanPoints.reserve(400); 

  lidar.setScanPointCallback(lidar_scan_point_callback);
  lidar.setSerialWriteCallback(lidar_serial_write_callback);
  lidar.setSerialReadCallback(lidar_serial_read_callback);
  lidar.init();

  Serial.println("Attempting to start LiDAR...");
  LDS::result_t result = lidar.start();
  if (result == LDS::RESULT_OK) {
    Serial.println("LiDAR start command sent successfully.");
  } else {
    Serial.print("LiDAR failed to start: ");
    Serial.println(lidar.resultCodeToString(result));
  }
}

// 在主循环中不断调用
void processLidar() {
  lidar.loop();
}

// --- 回调函数实现 ---

// *** 添加了底层字节打印的读取回调 ***
int lidar_serial_read_callback() {
  int byte = LidarSerial.read();
  
  // 如果读到了数据 (返回值不是 -1)
  if (byte != -1) {
    // 打印原始字节的十六进制值，方便查看协议帧
    // Serial.printf("%02X ", byte); 
    // g_byteCount++;

    // // 每隔一段时间换行，避免刷屏太快
    // if (millis() - g_lastBytePrintTime > 1000) {
    //     Serial.printf("\n(Received %d bytes in the last second)\n", g_byteCount);
    //     g_byteCount = 0;
    //     g_lastBytePrintTime = millis();
    // }
  }
  return byte;
}

size_t lidar_serial_write_callback(const uint8_t * buffer, size_t length) {
  // 打印发送给雷达的命令，用于调试
  Serial.print("--> Sending to LiDAR: ");
  for(size_t i=0; i < length; i++) {
    Serial.printf("%02X ", buffer[i]);
  }
  Serial.println();
  return LidarSerial.write(buffer, length);
}

// *** 添加了解析后数据点打印的回调 ***
void lidar_scan_point_callback(float angle_deg, float distance_mm, float quality, bool scan_completed) {
  // 静态变量，只在第一次调用时初始化
  static int point_counter = 0;
  static unsigned long last_point_print_time = 0;

  // 我们只收集有效的数据点 (quality > 0 且 distance > 0)
  if (quality > 0 && distance_mm > 0) {
    g_lidarScanPoints.push_back({angle_deg, distance_mm});
    point_counter++;
  }

  // 为了避免串口刷屏太快，每隔一段时间打印一次收到的点的信息
  if (millis() - last_point_print_time > 2000) { // 每2秒打印一次
    // Serial.printf("[DEBUG] LiDAR Point Callback: Last point received -> Angle: %.2f deg, Dist: %.2f mm, Quality: %.0f. Total points in buffer: %d\n",
    //               angle_deg, distance_mm, quality, g_lidarScanPoints.size());
    last_point_print_time = millis();
  }

  // 当一整圈扫描完成时
  if (scan_completed) {
    // Serial.printf(">>> LiDAR SCAN COMPLETE! Total points in this scan: %d. Flag set for WebSocket.\n", point_counter);
    g_lidarScanComplete = true; // 设置标志位，让主循环去发送数据
    point_counter = 0; // 重置计数器
  }
}

// --- END OF FILE lidar_handler.cpp ---