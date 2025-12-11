// --- START OF FILE config_manager.h ---

#pragma once
#include <Arduino.h>

// 结构体，用于保存所有可配置的参数
struct Configuration {
  String ssid;
  String password;
  String server_ip;       // <<< RENAMED from websocket_host
  uint16_t server_port;   // <<< RENAMED from websocket_port
};

// 从NVS加载配置
bool loadConfiguration(Configuration &config);

// 将配置保存到NVS
void saveConfiguration(const Configuration &config);

// 启动配置门户 (AP模式 + Web服务器)
// 这个函数会进入一个死循环，直到配置被提交，然后重启ESP
void startConfigurationPortal(Configuration &config);