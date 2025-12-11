#include "motor_control.h"
#include "config.h"
#include <Arduino.h>

const int MOTOR_LF_PWM_CHANNEL = 0;
const int MOTOR_LB_PWM_CHANNEL = 1;
const int MOTOR_RF_PWM_CHANNEL = 2;
const int MOTOR_RB_PWM_CHANNEL = 3;

void setMotor(int channel, int in1_pin, int in2_pin, int speed) {
  // 将速度值限制在PWM范围内
  int pwm_value = constrain(abs(speed), 0, MAX_PWM_VALUE);

  if (speed > 0) {
    digitalWrite(in1_pin, HIGH);
    digitalWrite(in2_pin, LOW);
  } else if (speed < 0) {
    digitalWrite(in1_pin, LOW);
    digitalWrite(in2_pin, HIGH);
  } else {
    digitalWrite(in1_pin, LOW);
    digitalWrite(in2_pin, LOW);
  }
  ledcWrite(channel, pwm_value);
}

void setupMotors() {
  pinMode(MOTOR_STBY, OUTPUT);
  pinMode(MOTOR_LF_IN1, OUTPUT); pinMode(MOTOR_LF_IN2, OUTPUT);
  pinMode(MOTOR_LB_IN1, OUTPUT); pinMode(MOTOR_LB_IN2, OUTPUT);
  pinMode(MOTOR_RF_IN1, OUTPUT); pinMode(MOTOR_RF_IN2, OUTPUT);
  pinMode(MOTOR_RB_IN1, OUTPUT); pinMode(MOTOR_RB_IN2, OUTPUT);
  
  ledcSetup(MOTOR_LF_PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(MOTOR_LF_PWM, MOTOR_LF_PWM_CHANNEL);

  ledcSetup(MOTOR_LB_PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(MOTOR_LB_PWM, MOTOR_LB_PWM_CHANNEL);

  ledcSetup(MOTOR_RF_PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(MOTOR_RF_PWM, MOTOR_RF_PWM_CHANNEL);
  
  ledcSetup(MOTOR_RB_PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(MOTOR_RB_PWM, MOTOR_RB_PWM_CHANNEL);
  
  stopMotors();
}

void stopMotors() {
  digitalWrite(MOTOR_STBY, LOW);
  ledcWrite(MOTOR_LF_PWM_CHANNEL, 0);
  ledcWrite(MOTOR_LB_PWM_CHANNEL, 0);
  ledcWrite(MOTOR_RF_PWM_CHANNEL, 0);
  ledcWrite(MOTOR_RB_PWM_CHANNEL, 0);
}


// <<< --- START OF MODIFICATIONS --- >>>

/**
 * @brief 根据车体的物理速度指令驱动小车运动 (物理模型)
 * @param vx 车体坐标系下的 X 轴线速度 (m/s, 向右为正)
 * @param vy 车体坐标系下的 Y 轴线速度 (m/s, 向前为正)
 * @param v_rot 绕车体中心 Z 轴的角速度 (rad/s, 逆时针为正)
 */
void move(float vx, float vy, float v_rot) {
    digitalWrite(MOTOR_STBY, HIGH);
    
    // =========================================================================
    // 关键标定参数: 将轮子目标线速度(m/s)转换为PWM占空比的比例系数.
    // 这个值需要通过实验来确定:
    // 1. 先设置一个估计值 (例如 500.0)。
    // 2. 发送一个纯前进指令, e.g., move(0, 0.2, 0) -> 目标速度0.2 m/s。
    // 3. 通过里程计测量小车的实际稳定速度。
    // 4. 调整此参数直到实际速度接近目标速度。 (新系数 = 旧系数 * 目标速度 / 实际速度)
    // =========================================================================
    const float MPS_TO_PWM_SCALE = 250; // <<<--- ！！重要！！请根据你的电机和电压进行标定

    // 1. 完整的逆运动学解算: 计算每个轮子的目标线速度 (m/s)
    //    这里的 v_rot 是 rad/s, 需要乘以半径才能得到旋转贡献的线速度
    const float l_xy = (WHEEL_TRACK + WHEEL_BASE) / 2.0;
    float v_lf = vy - vx - l_xy * v_rot; // 左前轮
    float v_rf = vy + vx + l_xy * v_rot; // 右前轮
    float v_lb = vy + vx - l_xy * v_rot; // 左后轮
    float v_rb = vy - vx + l_xy * v_rot; // 右后轮

    // 2. 将各轮的目标线速度(m/s)转换为PWM值
    int pwm_lf = (int)(v_lf * MPS_TO_PWM_SCALE);
    int pwm_rf = (int)(v_rf * MPS_TO_PWM_SCALE);
    int pwm_lb = (int)(v_lb * MPS_TO_PWM_SCALE);
    int pwm_rb = (int)(v_rb * MPS_TO_PWM_SCALE);

    // 3. 归一化PWM值: 如果有任何一个轮子的计算PWM值超过了最大值，
    //    则按比例缩放所有轮子的PWM值，以保持运动方向的正确性。
    int max_abs_pwm = 0;
    if (abs(pwm_lf) > max_abs_pwm) max_abs_pwm = abs(pwm_lf);
    if (abs(pwm_rf) > max_abs_pwm) max_abs_pwm = abs(pwm_rf);
    if (abs(pwm_lb) > max_abs_pwm) max_abs_pwm = abs(pwm_lb);
    if (abs(pwm_rb) > max_abs_pwm) max_abs_pwm = abs(pwm_rb);

    if (max_abs_pwm > MAX_PWM_VALUE) {
        float scale = (float)MAX_PWM_VALUE / max_abs_pwm;
        pwm_lf = (int)(pwm_lf * scale);
        pwm_rf = (int)(pwm_rf * scale);
        pwm_lb = (int)(pwm_lb * scale);
        pwm_rb = (int)(pwm_rb * scale);
    }
    
    // 4. 驱动电机
    setMotor(MOTOR_LF_PWM_CHANNEL, MOTOR_LF_IN1, MOTOR_LF_IN2, pwm_lf);
    setMotor(MOTOR_RF_PWM_CHANNEL, MOTOR_RF_IN1, MOTOR_RF_IN2, pwm_rf);
    setMotor(MOTOR_LB_PWM_CHANNEL, MOTOR_LB_IN1, MOTOR_LB_IN2, pwm_lb);
    setMotor(MOTOR_RB_PWM_CHANNEL, MOTOR_RB_IN1, MOTOR_RB_IN2, pwm_rb);
}

// <<< --- END OF MODIFICATIONS --- >>>