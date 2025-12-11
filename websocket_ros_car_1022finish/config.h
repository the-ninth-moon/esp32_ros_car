#pragma once

// --- WiFi & Network Settings ---
extern const char* STA_SSID;
extern const char* STA_PASSWORD;
extern const unsigned long WIFI_CONNECT_TIMEOUT;

extern const char* AP_SSID;
extern const char* AP_PASSWORD;

// --- UDP Server Settings --- // <<< MODIFIED: Comment
extern const uint16_t SERVER_PORT;  // <<< RENAMED from WEBSOCKET_PORT

// --- Motor Pin Definitions ---
#define MOTOR_STBY 23

// --- 左侧车轮组 -> 全部连接到ESP32开发板的左侧排针 ---
// 左前轮电机
#define MOTOR_LF_PWM 25 // Pin D25
#define MOTOR_LF_IN1 26 // Pin D26
#define MOTOR_LF_IN2 27 // Pin D27
// 左后轮电机
#define MOTOR_LB_PWM 33 // Pin D33
#define MOTOR_LB_IN1 32 // Pin D32
#define MOTOR_LB_IN2 14 // Pin D14

// --- 右侧车轮组 -> 全部连接到ESP32开发板的右侧排针 ---
// 右前轮电机
#define MOTOR_RF_PWM 19 // Pin D19
#define MOTOR_RF_IN1 18 // Pin D18
#define MOTOR_RF_IN2 5  // Pin D5
// 右后轮电机
#define MOTOR_RB_PWM 4  // Pin D4
#define MOTOR_RB_IN1 16 // Pin RX2 <--- 注意！这是GPIO 16
#define MOTOR_RB_IN2 17 // Pin TX2 <--- 注意！这是GPIO 17

// --- Encoder and Odometry Settings ---
// --- 编码器引脚定义 ---
// 左侧编码器 -> 连接到左侧排针
#define ENCODER_LF_A_PIN 34 // Pin D34
#define ENCODER_LF_B_PIN 35 // Pin D35
#define ENCODER_LB_A_PIN 39 // Pin UN / SVN <--- 注意！这是GPIO 39
#define ENCODER_LB_B_PIN 36 // Pin UP / SVP <--- 注意！这是GPIO 36

// 右侧编码器 -> 连接到右侧排针 (有两个例外)
#define ENCODER_RF_A_PIN 15 // Pin D15
#define ENCODER_RF_B_PIN 2  // Pin D2
// 这两个引脚借用左侧排针末端空余位置，以保证右侧其它引脚功能可靠
#define ENCODER_RB_A_PIN 13 // Pin D13 (物理上在左侧, 用于右后轮)
#define ENCODER_RB_B_PIN 3 // Pin RX0 (物理上在左侧, 用于右后轮)

// --- PWM Settings ---
extern const int PWM_FREQ;
extern const int PWM_RESOLUTION;
extern const int MAX_PWM_VALUE;

// --- MPU9250 Settings ---
extern const int MPU_CALIBRATION_SAMPLES;
extern const float MPU_ALPHA;
extern const float ACCEL_SCALE_FACTOR; 
extern const float GYRO_SCALE_FACTOR;

// --- Control Logic Timings ---
extern const unsigned long SENSOR_SEND_INTERVAL;
extern const unsigned long COMMAND_TIMEOUT;

#define PI 3.14159265358979323846


extern const int PULSES_PER_REVOLUTION; 
extern const float WHEEL_DIAMETER;
extern const float WHEEL_TRACK;
extern const float WHEEL_BASE;
extern const unsigned long ODOMETRY_UPDATE_INTERVAL;