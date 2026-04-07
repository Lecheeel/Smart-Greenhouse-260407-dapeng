/**
 * 智能大棚控制系统 - STM32F103C8T6 主控
 * 
 * 功能：
 * 1. 读取传感器数据（土壤湿度、光照强度、温湿度）
 * 2. 每500ms通过硬件串口2(USART2)上报JSON数据到ESP32
 * 3. 接收ESP32控制指令，控制继电器和LED
 * 
 * 通信协议：
 * - 上报格式: {"soil":1234,"light":2345,"temp":25.5,"humi":65.0,"fan":0,"pump":0,"spray":0,"led":0}
 * - 控制指令: CMD:设备ID:状态\n (如 CMD:FAN:1\n)
 */

#include <Arduino.h>
#include <DHT.h>
#include <ArduinoJson.h>

// ==================== 引脚定义 ====================
// 传感器引脚
#define PIN_SOIL_MOISTURE   PA0     // 土壤湿度传感器 (ADC)
#define PIN_LIGHT_SENSOR    PA1     // 光照强度传感器 (ADC)
#define PIN_DHT11           PB10    // DHT11温湿度传感器

// 硬件串口2引脚 (USART2)
// PA2 = USART2_TX -> ESP32 RX / TTL调试器 RX
// PA3 = USART2_RX -> ESP32 TX / TTL调试器 TX
// 使用 Serial2 对象，无需额外定义引脚

// 继电器引脚 (高电平触发)
#define PIN_RELAY_FAN       PB12    // 继电器1 - 风扇
#define PIN_RELAY_PUMP      PB13    // 继电器2 - 水泵
#define PIN_RELAY_SPRAY     PB14    // 继电器3 - 喷雾器

// LED补光灯
#define PIN_LED_LIGHT       PC13    // LED补光灯

// ==================== 常量定义 ====================
#define SERIAL_BAUD_RATE    115200  // 串口波特率
#define UPLOAD_INTERVAL     500     // 数据上报间隔 (ms)
#define DHT_TYPE            DHT11   // DHT传感器类型

// ==================== 全局对象 ====================
// 使用硬件串口Serial2 (USART2: PA2=TX, PA3=RX)
// 比SoftwareSerial更稳定，支持高波特率
#define espSerial Serial2
DHT dht(PIN_DHT11, DHT_TYPE);

// ==================== 全局变量 ====================
// 传感器数据
uint16_t soilMoisture = 0;      // 土壤湿度ADC值 (0-4095)
uint16_t lightIntensity = 0;    // 光照强度ADC值 (0-4095)
float temperature = 0.0;        // 温度 (℃)
float humidity = 0.0;           // 湿度 (%)

// 设备状态 (HIGH=开, LOW=关)
bool fanState = false;
bool pumpState = false;
bool sprayState = false;
bool ledState = false;

// 定时器
unsigned long lastUploadTime = 0;

// 串口接收缓冲区
String cmdBuffer = "";

// ==================== 函数声明 ====================
void readSensors();
void sendDataToESP32();
void processSerialInput();
void parseCommand(String cmd);
void executeCommand(String device, int state);
void setDeviceState(uint8_t pin, bool state);

// ==================== 初始化函数 ====================
void setup() {
    // 初始化硬件串口2 (USART2: PA2=TX, PA3=RX)
    Serial2.begin(SERIAL_BAUD_RATE);
    delay(1000);
    
    // 初始化DHT11传感器
    dht.begin();
    
    // 配置ADC输入引脚
    pinMode(PIN_SOIL_MOISTURE, INPUT_ANALOG);
    pinMode(PIN_LIGHT_SENSOR, INPUT_ANALOG);
    
    // 配置继电器输出引脚 (初始状态为关闭)
    pinMode(PIN_RELAY_FAN, OUTPUT);
    pinMode(PIN_RELAY_PUMP, OUTPUT);
    pinMode(PIN_RELAY_SPRAY, OUTPUT);
    digitalWrite(PIN_RELAY_FAN, LOW);
    digitalWrite(PIN_RELAY_PUMP, LOW);
    digitalWrite(PIN_RELAY_SPRAY, LOW);
    
    // 配置LED补光灯输出引脚 (初始状态为关闭)
    pinMode(PIN_LED_LIGHT, OUTPUT);
    digitalWrite(PIN_LED_LIGHT, LOW);
    
    // 等待传感器稳定
    delay(2000);
}

// ==================== 主循环 ====================
void loop() {
    // 处理串口接收数据
    processSerialInput();
    
    // 定时上报传感器数据 (每500ms)
    unsigned long currentTime = millis();
    if (currentTime - lastUploadTime >= UPLOAD_INTERVAL) {
        lastUploadTime = currentTime;
        readSensors();
        sendDataToESP32();
    }
}

// ==================== 读取传感器数据 ====================
void readSensors() {
    // 读取土壤湿度 (ADC 12位精度: 0-4095)
    soilMoisture = analogRead(PIN_SOIL_MOISTURE);
    
    // 读取光照强度 (ADC 12位精度: 0-4095)
    lightIntensity = analogRead(PIN_LIGHT_SENSOR);
    
    // 读取DHT11温湿度
    float newHumidity = dht.readHumidity();
    float newTemperature = dht.readTemperature();
    
    // 检查DHT11读取是否有效
    if (!isnan(newHumidity) && !isnan(newTemperature)) {
        humidity = newHumidity;
        temperature = newTemperature;
    }
    // 如果读取失败，保持上次的有效值
}

// ==================== 发送数据到ESP32 ====================
void sendDataToESP32() {
    // 使用ArduinoJson构建JSON
    StaticJsonDocument<200> doc;
    
    // 传感器数据
    doc["soil"] = soilMoisture;
    doc["light"] = lightIntensity;
    doc["temp"] = temperature;
    doc["humi"] = humidity;
    
    // 设备状态 (1=开, 0=关)
    doc["fan"] = fanState ? 1 : 0;
    doc["pump"] = pumpState ? 1 : 0;
    doc["spray"] = sprayState ? 1 : 0;
    doc["led"] = ledState ? 1 : 0;
    
    // 序列化并发送
    serializeJson(doc, espSerial);
    espSerial.println();  // 添加换行符作为消息结束标志
}

// ==================== 处理串口输入 ====================
void processSerialInput() {
    while (espSerial.available()) {
        char c = espSerial.read();
        
        if (c == '\n') {
            // 收到完整命令，进行解析
            cmdBuffer.trim();
            if (cmdBuffer.length() > 0) {
                parseCommand(cmdBuffer);
            }
            cmdBuffer = "";
        } else if (c != '\r') {
            // 添加到缓冲区 (忽略回车符)
            cmdBuffer += c;
            
            // 防止缓冲区溢出
            if (cmdBuffer.length() > 32) {
                cmdBuffer = "";
            }
        }
    }
}

// ==================== 解析控制指令 ====================
/**
 * 指令格式: CMD:设备ID:状态
 * 示例:
 *   CMD:FAN:1   -> 打开风扇
 *   CMD:PUMP:0  -> 关闭水泵
 *   CMD:SPRAY:1 -> 打开喷雾器
 *   CMD:LED:1   -> 打开补光灯
 */
void parseCommand(String cmd) {
    // 检查是否以 "CMD:" 开头
    if (!cmd.startsWith("CMD:")) {
        return;
    }
    
    // 去掉 "CMD:" 前缀
    cmd = cmd.substring(4);
    
    // 查找设备ID和状态的分隔符
    int colonIndex = cmd.indexOf(':');
    if (colonIndex == -1) {
        return;
    }
    
    // 提取设备ID和状态
    String device = cmd.substring(0, colonIndex);
    String stateStr = cmd.substring(colonIndex + 1);
    int state = stateStr.toInt();
    
    // 执行控制命令
    executeCommand(device, state);
}

// ==================== 执行控制命令 ====================
void executeCommand(String device, int state) {
    bool newState = (state != 0);  // 非0即为开启
    
    if (device == "FAN") {
        fanState = newState;
        setDeviceState(PIN_RELAY_FAN, fanState);
    } 
    else if (device == "PUMP") {
        pumpState = newState;
        setDeviceState(PIN_RELAY_PUMP, pumpState);
    } 
    else if (device == "SPRAY") {
        sprayState = newState;
        setDeviceState(PIN_RELAY_SPRAY, sprayState);
    } 
    else if (device == "LED") {
        ledState = newState;
        setDeviceState(PIN_LED_LIGHT, ledState);
    }
}

// ==================== 设置设备状态 ====================
void setDeviceState(uint8_t pin, bool state) {
    // 高电平触发: state=true -> HIGH, state=false -> LOW
    digitalWrite(pin, state ? HIGH : LOW);
}
