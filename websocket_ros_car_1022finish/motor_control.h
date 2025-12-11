#pragma once
#include <Arduino.h>

void setupMotors();
void stopMotors();
void move(float vx, float vy, float v_rot);