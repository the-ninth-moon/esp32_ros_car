#pragma once

#include <Arduino.h>

// 结构体，用于存储小车的速度和位置
struct OdomData {
  float vx;       // X轴线速度 (m/s)
  float vy;       // Y轴线速度 (m/s)
  float v_rot;    // Z轴角速度 (rad/s)
  float x_pos;    // X坐标 (m)
  float y_pos;    // Y坐标 (m)
  float theta;    // 航向角 (rad)
};

void setupOdometry();
void updateOdometry();
OdomData getOdometryData();