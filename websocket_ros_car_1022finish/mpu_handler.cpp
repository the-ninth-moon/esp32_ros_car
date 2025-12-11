#include "mpu_handler.h"
#include "config.h"
#include <Adafruit_Sensor.h> // 需要包含这个头文件

// --- 内部变量 ---
// 用于校准偏移
static float ax_offset = 0.0, ay_offset = 0.0, az_offset = 0.0;
static float gx_offset = 0.0, gy_offset = 0.0, gz_offset = 0.0;
// 用于低通滤波
static float ax_filtered = 0.0, ay_filtered = 0.0, az_filtered = 0.0;
static float gx_filtered = 0.0, gy_filtered = 0.0, gz_filtered = 0.0;

// <<< NEW: MPU6050 校准函数 >>>
void calibrateMPU(Adafruit_MPU6050 &mpu) {
  Serial.println("Calibrating MPU6050... Keep the robot perfectly still and level!");
  
  float ax_sum = 0.0, ay_sum = 0.0, az_sum = 0.0;
  float gx_sum = 0.0, gy_sum = 0.0, gz_sum = 0.0;
  
  sensors_event_t a, g, temp;

  for (int i = 0; i < MPU_CALIBRATION_SAMPLES; i++) {
    mpu.getEvent(&a, &g, &temp);
    ax_sum += a.acceleration.x;
    ay_sum += a.acceleration.y;
    az_sum += a.acceleration.z;
    gx_sum += g.gyro.x;
    gy_sum += g.gyro.y;
    gz_sum += g.gyro.z;
    delay(3);
  }

  ax_offset = ax_sum / MPU_CALIBRATION_SAMPLES;
  ay_offset = ay_sum / MPU_CALIBRATION_SAMPLES;
  // 直接使用库里定义的 SENSORS_GRAVITY_STANDARD 宏
  az_offset = (az_sum / MPU_CALIBRATION_SAMPLES) - SENSORS_GRAVITY_STANDARD; 
  gx_offset = gx_sum / MPU_CALIBRATION_SAMPLES;
  gy_offset = gy_sum / MPU_CALIBRATION_SAMPLES;
  gz_offset = gz_sum / MPU_CALIBRATION_SAMPLES;

  Serial.println("Calibration complete!");
  Serial.printf("Offsets (raw units) -> aX:%.2f, aY:%.2f, aZ:%.2f, gX:%.2f, gY:%.2f, gZ:%.2f\n", 
                ax_offset, ay_offset, az_offset, gx_offset, gy_offset, gz_offset);
}

// <<< MODIFIED: MPU6050 设置函数 >>>
void setupMPU(Adafruit_MPU6050 &mpu) {
  Wire.begin();
  
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip. Please check your wiring. Halting.");
    while (1) {
      delay(10);
    }
  }
  Serial.println("MPU6050 Found!");

  // 执行校准
  calibrateMPU(mpu);
}

// <<< MODIFIED: MPU6050 数据处理函数 >>>
void processMPUData(Adafruit_MPU6050 &mpu, IMUData &data) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    // 1. 应用校准偏移量
    float ax_cal = a.acceleration.x - ax_offset;
    float ay_cal = a.acceleration.y - ay_offset;
    float az_cal = a.acceleration.z - az_offset;
    float gx_cal = g.gyro.x - gx_offset;
    float gy_cal = g.gyro.y - gy_offset;
    float gz_cal = g.gyro.z - gz_offset;

    // 2. 将单位转换为 g 和 degrees/sec，以匹配 IMUData 结构体
    // 直接使用库里定义的 SENSORS_GRAVITY_STANDARD 宏
    float ax_g = ax_cal / SENSORS_GRAVITY_STANDARD;
    float ay_g = ay_cal / SENSORS_GRAVITY_STANDARD;
    float az_g = az_cal / SENSORS_GRAVITY_STANDARD;
    // 直接使用 Arduino.h 里定义的 RAD_TO_DEG 宏
    float gx_dps = gx_cal * RAD_TO_DEG;
    float gy_dps = gy_cal * RAD_TO_DEG;
    float gz_dps = gz_cal * RAD_TO_DEG;

    // 3. 应用额外的软件低通滤波器 (保持原有逻辑)
    ax_filtered = (MPU_ALPHA * ax_g) + ((1.0 - MPU_ALPHA) * ax_filtered);
    ay_filtered = (MPU_ALPHA * ay_g) + ((1.0 - MPU_ALPHA) * ay_filtered);
    az_filtered = (MPU_ALPHA * az_g) + ((1.0 - MPU_ALPHA) * az_filtered);
    gx_filtered = (MPU_ALPHA * gx_dps) + ((1.0 - MPU_ALPHA) * gx_filtered);
    gy_filtered = (MPU_ALPHA * gy_dps) + ((1.0 - MPU_ALPHA) * gy_filtered);
    gz_filtered = (MPU_ALPHA * gz_dps) + ((1.0 - MPU_ALPHA) * gz_filtered);

    // 4. 将最终结果存入结构体
    data.ax = ax_filtered;
    data.ay = ay_filtered;
    data.az = az_filtered;
    data.gx = gx_filtered;
    data.gy = gy_filtered;
    data.gz = gz_filtered;
}