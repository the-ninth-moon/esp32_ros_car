// --- 核心库 ---
#include <Adafruit_MPU6050.h> 
#include <Adafruit_Sensor.h>  
#include <AsyncUDP.h>

// --- 自定义模块 ---
#include "config.h"
#include "config_manager.h"
#include "motor_control.h"
#include "mpu_handler.h"
#include "network_handler.h"
#include "odometry.h"
#include <WebServer.h>
#include <Preferences.h>  
// --- 全局配置变量 ---
Configuration g_config;

// --- config.h 中 extern 变量的定义 ---
const unsigned long WIFI_CONNECT_TIMEOUT = 10000;
const char* AP_SSID = "espcar-setup";
const char* AP_PASSWORD = "password";
const uint16_t SERVER_PORT = 8888;
const int PWM_FREQ = 5000;
const int PWM_RESOLUTION = 8;
const int MAX_PWM_VALUE = 255;
const int MPU_CALIBRATION_SAMPLES = 1000; // 校准采样次数可以减少，因为速度更快
const float MPU_ALPHA = 0.2;
const float ACCEL_SCALE_FACTOR = 16384.0; // 不再使用，但为保持兼容性而保留
const float GYRO_SCALE_FACTOR = 131.0;   // 不再使用，但为保持兼容性而保留
const unsigned long SENSOR_SEND_INTERVAL = 15;//发送频率15ms
const unsigned long ODOMETRY_UPDATE_INTERVAL = 25;//发送频率25ms一次
const unsigned long COMMAND_TIMEOUT = 500;
const int PULSES_PER_REVOLUTION = 288; 
const float WHEEL_DIAMETER = 0.060;
const float WHEEL_TRACK = 0.198;
const float WHEEL_BASE = 0.145;


// --- 全局对象定义 ---
AsyncUDP udp;
Adafruit_MPU6050 mpu;
IMUData g_imuData;

// --- 全局状态变量 ---
unsigned long g_lastSensorSendTime = 0;
unsigned long g_lastOdomUpdateTime = 0;
bool g_isMoving = false;
unsigned long g_lastMoveCommandTime = 0;


// 全局变量声明 (这些变量在 odometry.cpp 中定义，需要在这里声明才能访问)
extern volatile long g_encoder_lf_counts;
extern volatile long g_encoder_lb_counts;
extern volatile long g_encoder_rf_counts;
extern volatile long g_encoder_rb_counts;

extern WebServer server; // 声明在config_manager.cpp中定义的server对象
extern const char* HTML_HEADER;
extern const char* HTML_FOOTER;

void setup() {
  Serial.begin(115200);
  Serial.println("\n--- ESP32 Mecanum Car (websocket) Booting Up ---"); // <<< MODIFIED: Title

  // <<< 新增: 检查是否设置了强制AP模式的标志位 >>>
  Preferences prefs;
  prefs.begin("car-config", false);
  bool force_ap = prefs.getBool("force_ap", false);
  if (force_ap) {
    prefs.putBool("force_ap", false); // 清除标志位，避免下次也进入
    prefs.end();
    Serial.println("Force AP flag is set. Starting Configuration Portal.");
    startConfigurationPortal(g_config);
  }
  prefs.end();


  // 1. 初始化硬件
  setupMotors();
  setupMPU(mpu); 
  setupOdometry();
  // 2. 加载配置并连接网络
  if (!loadConfiguration(g_config)) {
    Serial.println("No valid configuration found. Starting Configuration Portal.");
    startConfigurationPortal(g_config);
  }

  Serial.println("Configuration loaded:");
  Serial.print("  SSID: "); Serial.println(g_config.ssid);
  Serial.print("  Server IP: "); Serial.println(g_config.server_ip); // <<< MODIFIED: Text and variable
  
  if (!setupWiFi()) {
    Serial.println("WiFi connection failed with saved credentials. Starting Configuration Portal.");
    startConfigurationPortal(g_config);
  }
  //在STA模式下启动Web服务器以提供重新配置入口 >>>
  extern void handleReconfigureRequest(); // 声明我们刚刚在config_manager.cpp中创建的函数
  server.on("/", [](){
    String page = HTML_HEADER;
    page += "<h1>Device is Online</h1><p>Current Server IP: " + g_config.server_ip + "</p>";
    page += "<form action='/reconfigure' method='POST'><input type='submit' value='Change Settings (Reboot to AP Mode)'></form>";
    page += HTML_FOOTER;
    server.send(200, "text/html", page);
  });
  server.on("/reconfigure", HTTP_POST, handleReconfigureRequest);
  server.begin();
  Serial.println("HTTP server started for reconfiguration.");

  // 3. 设置UDP通信
  setupWebSocket();
  Serial.println("--- Setup Complete, Entering Main Loop ---");
}

void loop() {
  server.handleClient();
  
  // 持续高频处理MPU数据
  processMPUData(mpu, g_imuData);

  // 定期更新里程计
  if (millis() - g_lastOdomUpdateTime >= ODOMETRY_UPDATE_INTERVAL) {
      g_lastOdomUpdateTime = millis();
      updateOdometry();
  }

  // 安全停止机制
  if (g_isMoving && (millis() - g_lastMoveCommandTime > COMMAND_TIMEOUT)) {
    Serial.println("Command timeout! Stopping motors for safety.");
    stopMotors();
    g_isMoving = false;
  }

  // 定期通过WebSocket发送传感器数据
  if (millis() - g_lastSensorSendTime >= SENSOR_SEND_INTERVAL) {
    g_lastSensorSendTime = millis();
    sendSensorDataViaWebSocket();
  }

  // 更新网络状态 (现在只调用 webSocket.loop())
  updateNetworkStatus();
  
  delay(1);
}