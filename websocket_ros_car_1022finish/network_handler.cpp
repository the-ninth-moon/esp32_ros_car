// --- START OF FILE network_handler.cpp ---

#include <WiFi.h>
#include <ArduinoJson.h>
#include <WebSocketsClient.h> // <<< 引入头文件
#include "network_handler.h"
#include "config.h"
#include "motor_control.h"
#include "odometry.h"
#include "config_manager.h"

// --- 全局变量 ---
extern Configuration g_config;
WebSocketsClient webSocket; // <<< 定义 WebSocket 对象

// --- 连接状态管理 ---
bool isServerConnected = false;
unsigned long lastDataSendTime = 0;
const unsigned long DATA_SEND_INTERVAL = 15; // 约66Hz发送传感器数据 (可根据需要调整)


// --- WiFi Setup (unchanged) ---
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


// --- WebSocket Logic ---

void handleRosCommand(JsonObject& doc) {
    // 1. 从ROS消息中获取物理速度 (单位: m/s, rad/s)
    float ros_vx = doc["linear"]["x"];   // ROS: x轴向前
    float ros_vy = doc["linear"]["y"];   // ROS: y轴向左
    float ros_vrot = doc["angular"]["z"]; // ROS: z轴逆时针

    // 2. 坐标系转换：从ROS坐标系 (x向前, y向左)
    //    转换为我们的车体坐标系 (y向前, x向右)
    float car_vy = ros_vx;
    float car_vx = -ros_vy;

    // 3. 增加一个小的死区
    const float LINEAR_DEADZONE = 0.01;  // m/s
    const float ANGULAR_DEADZONE = 0.02; // rad/s

    if (abs(car_vx) < LINEAR_DEADZONE && abs(car_vy) < LINEAR_DEADZONE && abs(ros_vrot) < ANGULAR_DEADZONE) {
        stopMotors();
        g_isMoving = false;
    } else {
        // 4. 直接将物理速度传递给 move 函数
        move(car_vx, car_vy, ros_vrot);
        g_isMoving = true;
        g_lastMoveCommandTime = millis();
    }
}


// WebSocket事件处理函数
void webSocketEvent(WStype_t type, uint8_t * payload, size_t length) {
    switch(type) {
        case WStype_DISCONNECTED:
            Serial.println("✗ WebSocket Disconnected!");
            isServerConnected = false;
            stopMotors(); // 安全措施：断开连接时停车
            g_isMoving = false;
            break;

        case WStype_CONNECTED:
            Serial.print("✓ WebSocket Connected to url: ");
            Serial.println((char *)payload);
            isServerConnected = true;
            // 可选：连接成功后发送一个身份识别消息
            webSocket.sendTXT("{\"id\":\"ESP32_CONTROL\",\"op\":\"identification\"}");
            break;

        case WStype_TEXT:
            {
                // Serial.printf("Received TEXT: %s\n", payload);
                StaticJsonDocument<256> doc;
                DeserializationError error = deserializeJson(doc, payload, length);
                if (error) {
                    Serial.print("deserializeJson() failed: ");
                    Serial.println(error.c_str());
                    return;
                }

                const char* op = doc["op"];
                if (op == nullptr) {
                    Serial.println("Received packet without 'op' field");
                    return;
                }

                JsonObject root = doc.as<JsonObject>();

                if (strcmp(op, "cmd_vel") == 0) {
                    handleRosCommand(root);
                }
                // WebSocket内置ping/pong，我们不再需要应用层心跳
                // 可以保留ack用于确认关键消息，但这里暂时简化
                else {
                    Serial.print("Unknown operation: ");
                    Serial.println(op);
                }
            }
            break;
            
        case WStype_PING:
            // pong will be sent automatically
            Serial.println("Received PING");
            break;
        case WStype_PONG:
            // answer to a ping we send
            Serial.println("Received PONG");
            break;
        default:
            break;
    }
}

void setupWebSocket() {
    // 设置WebSocket服务器地址和端口
    webSocket.begin(g_config.server_ip.c_str(), g_config.server_port, "/");

    // 设置事件处理函数
    webSocket.onEvent(webSocketEvent);

    // 设置重连间隔 (毫秒)
    webSocket.setReconnectInterval(5000);

    // 可选：启用心跳（协议层，非应用层）
    // (interval, timeout, repeats)
    webSocket.enableHeartbeat(15000, 3000, 3);
    
    Serial.println("WebSocket Client configured.");
}


// 全局变量声明，确保我们可以从这里访问到它们
extern volatile long g_encoder_lf_counts;
extern volatile long g_encoder_lb_counts;
extern volatile long g_encoder_rf_counts;
extern volatile long g_encoder_rb_counts;


void sendSensorDataViaWebSocket() {
    if (!isServerConnected) return;

    // 控制发送频率
    unsigned long currentTime = millis();
    if (currentTime - lastDataSendTime < DATA_SEND_INTERVAL) {
        return;
    }
    lastDataSendTime = currentTime;

    StaticJsonDocument<512> doc;

    doc["id"] = "ESP32_CONTROL";
    doc["type"] = "sensor_data";

    JsonObject data = doc.createNestedObject("data");

    JsonObject imu = data.createNestedObject("imu");
    imu["ax"] = g_imuData.ax;
    imu["ay"] = g_imuData.ay;
    imu["az"] = g_imuData.az;
    imu["gx"] = g_imuData.gx;
    imu["gy"] = g_imuData.gy;
    imu["gz"] = g_imuData.gz;


    JsonObject encoders = data.createNestedObject("encoders");

    noInterrupts();
    encoders["lf"] = g_encoder_lf_counts;
    encoders["lb"] = g_encoder_lb_counts;
    encoders["rf"] = g_encoder_rf_counts;
    encoders["rb"] = g_encoder_rb_counts;
    interrupts();

    String output;
    serializeJson(doc, output);
    
    // 发送数据
    webSocket.sendTXT(output);
}


// 在主循环中调用此函数
void updateNetworkStatus() {
    // 关键：必须在主循环中频繁调用loop()来处理WebSocket事件
    webSocket.loop();
}