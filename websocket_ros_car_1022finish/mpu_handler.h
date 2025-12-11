#pragma once
#include <Arduino.h>
// #include <MPU9250.h> // <<< REMOVED
#include <Adafruit_MPU6050.h> // <<< ADDED

// 结构体，用于存储处理后的有物理意义的数据
// 我们仍然使用 g 和 dps 作为标准单位，以便项目其他部分无需修改
struct IMUData {
  float ax, ay, az; // 加速度 (g)
  float gx, gy, gz; // 角速度 (°/s)
};

void setupMPU(Adafruit_MPU6050 &mpu); 
void processMPUData(Adafruit_MPU6050 &mpu, IMUData &data);