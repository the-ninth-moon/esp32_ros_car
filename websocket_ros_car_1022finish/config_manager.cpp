// --- START OF FILE config_manager.cpp ---

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include "config_manager.h"
#include "config.h" // 引入AP模式的SSID等

Preferences preferences;
WebServer server(80);
Configuration* p_active_config; 

// --- HTML & CSS for the configuration page ---
const char* HTML_HEADER = "<!DOCTYPE html><html><head><title>ESP32 Car Setup</title><meta name=\"viewport\" content=\"width=device-width, initial-scale=1\"><style>body{font-family:Arial,sans-serif;background-color:#f4f4f4;margin:0;padding:20px;}h1{text-align:center;color:#333;}form{background-color:#fff;padding:20px;border-radius:8px;box-shadow:0 2px 4px rgba(0,0,0,0.1);max-width:400px;margin:0 auto;}label{display:block;margin-bottom:8px;font-weight:bold;}input[type=text],input[type=password]{width:calc(100% - 22px);padding:10px;margin-bottom:20px;border:1px solid #ddd;border-radius:4px;}input[type=submit]{background-color:#4CAF50;color:white;padding:14px 20px;margin:8px 0;border:none;border-radius:4px;cursor:pointer;width:100%;font-size:16px;}input[type=submit]:hover{background-color:#45a049;}.msg{padding:10px;background-color:#e7f3fe;border-left:6px solid #2196F3;margin-bottom:15px;}</style></head><body><h1>ESP32 Mecanum Car Setup</h1>";
// <<< MODIFIED: Cleaned up the form HTML
const char* HTML_FORM = "<form action=\"/save\" method=\"POST\"><label for=\"ssid\">WiFi SSID:</label><input type=\"text\" id=\"ssid\" name=\"ssid\" placeholder=\"Your WiFi Name\" required><label for=\"password\">WiFi Password:</label><input type=\"password\" id=\"password\" name=\"password\" placeholder=\"Your WiFi Password\"><label for=\"server_ip\">Server IP:</label><input type=\"text\" id=\"server_ip\" name=\"server_ip\" placeholder=\"e.g., 192.168.1.100\" required><input type=\"submit\" value=\"Save and Restart\"></form>";
const char* HTML_FOOTER = "</body></html>";
const char* HTML_SUCCESS = "<div class=\"msg\">Settings saved successfully! The device will now restart and try to connect. You can close this page.</div>";


// --- Function Implementations ---

bool loadConfiguration(Configuration &config) {
  preferences.begin("car-config", true); // true for read-only
  config.ssid = preferences.getString("ssid", "");
  config.password = preferences.getString("password", "");
  config.server_ip = preferences.getString("server_ip", ""); // <<< MODIFIED: Key and variable
  config.server_port = SERVER_PORT;                         // <<< MODIFIED: Use new constant
  preferences.end();

  // 如果SSID或Server IP为空，则认为配置无效
  if (config.ssid.length() == 0 || config.server_ip.length() == 0) { // <<< MODIFIED: Variable
    return false;
  }
  return true;
}

void saveConfiguration(const Configuration &config) {
  preferences.begin("car-config", false); // false for read-write
  preferences.putString("ssid", config.ssid);
  preferences.putString("password", config.password);
  preferences.putString("server_ip", config.server_ip); // <<< MODIFIED: Key and variable
  preferences.end();
}

void handleRoot() {
  String page = HTML_HEADER;
  page += HTML_FORM;
  page += HTML_FOOTER;
  server.send(200, "text/html", page);
}

void handleSave() {
  // 从POST请求中获取表单数据
  p_active_config->ssid = server.arg("ssid");
  p_active_config->password = server.arg("password");
  p_active_config->server_ip = server.arg("server_ip"); // <<< MODIFIED: Variable and form field name
  
  // 保存配置
  saveConfiguration(*p_active_config);

  // 显示成功信息并准备重启
  String page = HTML_HEADER;
  page += HTML_SUCCESS;
  page += HTML_FOOTER;
  server.send(200, "text/html", page);

  delay(3000); 
  ESP.restart();
}

void startConfigurationPortal(Configuration &config) {
  p_active_config = &config; 
  Serial.println("\nStarting Configuration Portal...");
  
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  IPAddress apIP = WiFi.softAPIP();
  Serial.print("AP IP address: ");
  Serial.println(apIP);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/save", HTTP_POST, handleSave);

  server.begin();
  Serial.println("Web server started. Connect to the AP and open the IP in a browser.");

  while (true) {
    server.handleClient();
    delay(1);
  }
}

void handleReconfigureRequest() {
  // 保存一个标志位，告诉下次启动时要进入AP模式
  preferences.begin("car-config", false);
  preferences.putBool("force_ap", true);
  preferences.end();
  
  String page = HTML_HEADER;
  page += "<div class=\"msg\">Rebooting into Configuration Mode in 3 seconds...</div>";
  page += HTML_FOOTER;
  server.send(200, "text/html", page);

  delay(3000);
  ESP.restart();
}