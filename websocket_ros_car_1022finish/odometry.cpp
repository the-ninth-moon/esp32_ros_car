#include "odometry.h"
#include "config.h"

// --- 全局变量 ---
// 存储每个编码器计数的变量，必须是 volatile
volatile long g_encoder_lf_counts = 0;
volatile long g_encoder_lb_counts = 0;
volatile long g_encoder_rf_counts = 0;
volatile long g_encoder_rb_counts = 0;

// 上次计算时的时间和计数值
unsigned long g_prev_odom_update_time = 0;
long g_prev_lf_counts = 0;
long g_prev_lb_counts = 0;
long g_prev_rf_counts = 0;
long g_prev_rb_counts = 0;

// 里程计数据
OdomData g_odom_data = {0};

// 轮子周长 和 每次脉冲代表的距离
const float WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * PI;
const float DISTANCE_PER_PULSE = WHEEL_CIRCUMFERENCE / PULSES_PER_REVOLUTION;

// --- 中断服务程序 (ISR) ---
// 当 A 相电平变化时触发
// 通过读取 B 相电平判断方向
// 这个逻辑可能需要根据你的编码器和电机接线来调整 ++ 和 --
void IRAM_ATTR isr_lf() {
  if (digitalRead(ENCODER_LF_A_PIN) != digitalRead(ENCODER_LF_B_PIN)) {
    g_encoder_lf_counts--;
  } else {
    g_encoder_lf_counts++;
  }
}

void IRAM_ATTR isr_lb() {
  if (digitalRead(ENCODER_LB_A_PIN) != digitalRead(ENCODER_LB_B_PIN)) {
    g_encoder_lb_counts--;
  } else {
    g_encoder_lb_counts++;
  }
}

void IRAM_ATTR isr_rf() {
  // 注意：右侧电机通常与左侧反向，所以ISR逻辑可能相反
  if (digitalRead(ENCODER_RF_A_PIN) == digitalRead(ENCODER_RF_B_PIN)) {
    g_encoder_rf_counts--;
  } else {
    g_encoder_rf_counts++;
  }
}

void IRAM_ATTR isr_rb() {
  // 注意：右侧电机通常与左侧反向，所以ISR逻辑可能相反
  if (digitalRead(ENCODER_RB_A_PIN) == digitalRead(ENCODER_RB_B_PIN)) {
    g_encoder_rb_counts--;
  } else {
    g_encoder_rb_counts++;
  }
}


// --- 函数实现 ---

void setupOdometry() {
  // 设置所有编码器引脚为上拉输入模式
  pinMode(ENCODER_LF_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_LF_B_PIN, INPUT_PULLUP);
  pinMode(ENCODER_LB_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_LB_B_PIN, INPUT_PULLUP);
  pinMode(ENCODER_RF_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_RF_B_PIN, INPUT_PULLUP);
  pinMode(ENCODER_RB_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_RB_B_PIN, INPUT_PULLUP);
  
  // 为每个轮子的 A 相引脚附加中断，触发方式为 CHANGE (上升沿和下降沿都触发)
  attachInterrupt(digitalPinToInterrupt(ENCODER_LF_A_PIN), isr_lf, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LB_A_PIN), isr_lb, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RF_A_PIN), isr_rf, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RB_A_PIN), isr_rb, CHANGE);
  
  g_prev_odom_update_time = millis();
}

void updateOdometry() {
    unsigned long current_time = millis();
    float dt = (current_time - g_prev_odom_update_time) / 1000.0; // 时间差 (秒)
    if (dt < 0.01) return; // 避免 dt 过小导致速度计算异常

    // --- 1. 计算每个轮子的速度 ---
    
    // 读取脉冲数 (需要暂时关闭中断以保证原子读取)
    noInterrupts();
    long lf_counts = g_encoder_lf_counts;
    long lb_counts = g_encoder_lb_counts;
    long rf_counts = g_encoder_rf_counts;
    long rb_counts = g_encoder_rb_counts;
    interrupts();
    

    // 计算时间间隔内的脉冲增量
    long lf_delta = lf_counts - g_prev_lf_counts;
    long lb_delta = lb_counts - g_prev_lb_counts;
    long rf_delta = rf_counts - g_prev_rf_counts;
    long rb_delta = rb_counts - g_prev_rb_counts;
    
    // 计算每个轮子的线速度 (m/s)。方向已包含在脉冲增量的正负号中
    float v_lf = (lf_delta * DISTANCE_PER_PULSE) / dt;
    float v_lb = (lb_delta * DISTANCE_PER_PULSE) / dt;
    float v_rf = (rf_delta * DISTANCE_PER_PULSE) / dt;
    float v_rb = (rb_delta * DISTANCE_PER_PULSE) / dt;
    // 更新上次计数值
    g_prev_lf_counts = lf_counts;
    g_prev_lb_counts = lb_counts;
    g_prev_rf_counts = rf_counts;
    g_prev_rb_counts = rb_counts;
    
    // --- 2. 正向运动学解算: 从轮速计算车体速度 ---
    // <<< MODIFIED: 严格匹配逆运动学公式
    g_odom_data.vy = ( v_lf + v_rf + v_lb + v_rb) / 4.0;
    g_odom_data.vx = (-v_lf + v_rf + v_lb - v_rb) / 4.0;
    // 注意: 这个分母(WHEEL_TRACK + WHEEL_BASE)只是一个近似值，你可能需要微调它来让旋转速度匹配实际情况
    g_odom_data.v_rot = (-v_lf + v_rf - v_lb + v_rb) / (2.0 * (WHEEL_TRACK + WHEEL_BASE));
    // Serial.printf("Wheel Speeds (m/s) -> v_lf: %.3f, v_lb: %.3f, v_rf: %.3f, v_rb: %.3f,v_ry: %.3f, v_rx: %.3f\n",
    //                v_lf, v_lb, v_rf, v_rb,g_odom_data.vy,g_odom_data.vx);
    // --- 3. 积分计算位置和姿态 ---
    // (省略位置积分，因为对于速度控制，通常只关心速度)
    // 如果需要，可以取消注释
    /*
    float delta_x = (g_odom_data.vx * cos(g_odom_data.theta) - g_odom_data.vy * sin(g_odom_data.theta)) * dt;
    float delta_y = (g_odom_data.vx * sin(g_odom_data.theta) + g_odom_data.vy * cos(g_odom_data.theta)) * dt;
    float delta_theta = g_odom_data.v_rot * dt;

    g_odom_data.x_pos += delta_x;
    g_odom_data.y_pos += delta_y;
    g_odom_data.theta += delta_theta;
    
    if (g_odom_data.theta > PI) g_odom_data.theta -= 2 * PI;
    if (g_odom_data.theta < -PI) g_odom_data.theta += 2 * PI;
    */

    g_prev_odom_update_time = current_time;
}

OdomData getOdometryData() {
    return g_odom_data;
}