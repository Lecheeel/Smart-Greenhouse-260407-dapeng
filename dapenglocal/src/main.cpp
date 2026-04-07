#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <DHT.h>

// ==========================================
// 1. 硬件引脚定义
// ==========================================
#define PIN_OLED_SDA PB9
#define PIN_OLED_SCL PB8
#define PIN_DHT PC15
#define PIN_LIGHT PA1
#define PIN_SOIL PA0
#define PIN_LED_FILL PB10
#define PIN_LED_STATUS PC13
// [新增] 继电器引脚
#define PIN_RELAY PB11

// ==========================================
// 2. 传感器校准与阈值参数
// ==========================================

// 光照: 200(亮) -> 1015(暗)
#define LIGHT_MIN 10
#define LIGHT_MAX 1200

// 土壤: 1021(干) -> 900(湿)
#define SOIL_DRY 1021
#define SOIL_WET 900

// 系统配置
#define LIGHT_THRESHOLD 60            // 光照低于此值开启补光
#define FILL_LIGHT_MIN_DURATION 20000 // 补光灯最小开启20秒
#define UPDATE_INTERVAL 500           // 0.5秒刷新一次
#define BLINK_INTERVAL 500            // 状态灯闪烁间隔

// [新增] 自动浇水阈值
#define SOIL_THRESHOLD_LOW 20 // 土壤湿度低于 20% 开启继电器

// ==========================================
// 3. 全局对象
// ==========================================
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
DHT dht(PIN_DHT, DHT11);

struct SystemState
{
  float temp;
  float humi;
  int lightRaw;
  int lightPercent;
  int soilRaw;
  int soilPercent;
  bool dhtError;

  // 补光灯状态
  bool fillLightOn;
  uint32_t fillLightStartTime;

  // [新增] 继电器(水泵)状态
  bool relayOn;

  uint32_t uptime;
};
SystemState sysState;

// ==========================================
// 4. 函数声明
// ==========================================
void initHardware();
void readSensors();
void updateDisplay();
void printDebug();
int readAnalogSmooth(uint8_t pin, uint8_t samples);

void setup()
{
  initHardware();
}

void loop()
{
  static unsigned long lastUpdate = 0;
  static unsigned long lastBlink = 0;
  static bool statusLedState = false;
  unsigned long currentMillis = millis();

  // --- 任务1: 传感器读取与逻辑控制 ---
  if (currentMillis - lastUpdate >= UPDATE_INTERVAL)
  {
    lastUpdate = currentMillis;
    sysState.uptime = currentMillis / 1000;

    readSensors();

    // ------------------------------------------------
    // 逻辑 A: 自动补光 (带最小开启时长保护)
    // ------------------------------------------------
    if (sysState.lightPercent < LIGHT_THRESHOLD)
    {
      if (!sysState.fillLightOn)
      {
        sysState.fillLightStartTime = currentMillis;
      }
      sysState.fillLightOn = true;
      digitalWrite(PIN_LED_FILL, HIGH);
    }
    else
    {
      if (sysState.fillLightOn &&
          (currentMillis - sysState.fillLightStartTime) >= FILL_LIGHT_MIN_DURATION)
      {
        sysState.fillLightOn = false;
        digitalWrite(PIN_LED_FILL, LOW);
      }
    }

    // ------------------------------------------------
    // 逻辑 B: [新增] 自动浇水 (继电器控制)
    // ------------------------------------------------
    // 低电平开启，高电平关闭
    if (sysState.soilPercent < SOIL_THRESHOLD_LOW)
    {
      sysState.relayOn = true;
      digitalWrite(PIN_RELAY, LOW); // 导通 (Active LOW)
    }
    else
    {
      sysState.relayOn = false;
      digitalWrite(PIN_RELAY, HIGH); // 关闭
    }

    updateDisplay();
    printDebug();
  }

  // --- 任务2: 状态灯闪烁 (仅当补光灯开启时) ---
  if (sysState.fillLightOn)
  {
    if (currentMillis - lastBlink >= BLINK_INTERVAL)
    {
      lastBlink = currentMillis;
      statusLedState = !statusLedState;
      digitalWrite(PIN_LED_STATUS, statusLedState ? LOW : HIGH);
    }
  }
  else
  {
    digitalWrite(PIN_LED_STATUS, HIGH); // 平时熄灭
  }
}

// ==========================================
// 功能函数实现
// ==========================================

void initHardware()
{
  Serial.begin(115200);
  unsigned long st = millis();
  while (!Serial && millis() - st < 2000)
    ;

  pinMode(PIN_LIGHT, INPUT);
  pinMode(PIN_SOIL, INPUT);

  // LED 初始化
  pinMode(PIN_LED_FILL, OUTPUT);
  pinMode(PIN_LED_STATUS, OUTPUT);
  digitalWrite(PIN_LED_FILL, LOW);
  digitalWrite(PIN_LED_STATUS, HIGH);

  // [新增] 继电器初始化 (默认高电平关闭)
  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, HIGH);

  Wire.setSDA(PIN_OLED_SDA);
  Wire.setSCL(PIN_OLED_SCL);
  Wire.begin();
  u8g2.begin();
  dht.begin();
}

void readSensors()
{
  sysState.temp = dht.readTemperature();
  sysState.humi = dht.readHumidity();
  sysState.dhtError = isnan(sysState.temp) || isnan(sysState.humi);

  sysState.lightRaw = readAnalogSmooth(PIN_LIGHT, 20);
  sysState.soilRaw = readAnalogSmooth(PIN_SOIL, 50);

  long lightMapped = map(sysState.lightRaw, LIGHT_MIN, LIGHT_MAX, 100, 0);
  sysState.lightPercent = constrain(lightMapped, 0, 100);

  long soilMapped = map(sysState.soilRaw, SOIL_DRY, SOIL_WET, 0, 100);
  sysState.soilPercent = constrain(soilMapped, 0, 100);
}

int readAnalogSmooth(uint8_t pin, uint8_t samples)
{
  long sum = 0;
  for (int i = 0; i < samples; i++)
  {
    sum += analogRead(pin);
    delay(1);
  }
  return (int)(sum / samples);
}

// U8g2 显示界面 (已更新布局以显示继电器状态)
void updateDisplay()
{
  u8g2.clearBuffer();

  // 1. 顶部标题栏
  u8g2.setFont(u8g2_font_ncenB08_tr);
  u8g2.drawStr(15, 12, "ENV MONITOR");
  u8g2.drawHLine(0, 14, 128);

  // 2. 传感器数据区
  u8g2.setFont(u8g2_font_6x12_tf);

  // 左侧: DHT11
  if (!sysState.dhtError)
  {
    u8g2.setCursor(0, 28);
    u8g2.print("T: ");
    u8g2.print(sysState.temp, 1);
    u8g2.print("C");
    u8g2.setCursor(0, 40);
    u8g2.print("H: ");
    u8g2.print(sysState.humi, 1);
    u8g2.print("%");
  }
  else
  {
    u8g2.drawStr(0, 28, "DHT Error!");
  }

  // 右侧: 模拟传感器
  u8g2.setCursor(64, 28);
  u8g2.print("L: ");
  u8g2.print(sysState.lightPercent);
  u8g2.print("%");

  u8g2.setCursor(64, 40);
  u8g2.print("S: ");
  u8g2.print(sysState.soilPercent);
  u8g2.print("%");

  // 3. 底部状态栏 (调整布局以容纳两个设备状态)
  u8g2.drawHLine(0, 52, 128);
  u8g2.setFont(u8g2_font_u8glib_4_tf); // 极小字体

  // 显示补光灯状态
  u8g2.setCursor(0, 62);
  u8g2.print("Fill: ");
  u8g2.print(sysState.fillLightOn ? "ON" : "OFF");

  // [新增] 显示水泵(继电器)状态
  u8g2.setCursor(45, 62);
  u8g2.print("Pump: ");
  u8g2.print(sysState.relayOn ? "ON" : "OFF");

  // 缩短原始值显示，放在最右侧
  u8g2.setCursor(90, 62);
  u8g2.print("S:");
  u8g2.print(sysState.soilRaw); // 只显示土壤原始值，方便调试水泵

  u8g2.sendBuffer();
}

void printDebug()
{
  Serial.printf("\n[%lu] Sensor Update\n", sysState.uptime);
  Serial.printf("Temp: %.1f C, Humi: %.1f %%\n", sysState.temp, sysState.humi);
  Serial.printf("Light: %d%% (Raw:%d) | Soil: %d%% (Raw:%d)\n",
                sysState.lightPercent, sysState.lightRaw,
                sysState.soilPercent, sysState.soilRaw);

  // 打印设备状态
  Serial.printf("Devices -> Fill-Light: %s | Pump(Relay): %s\n",
                sysState.fillLightOn ? "ON" : "OFF",
                sysState.relayOn ? "ON" : "OFF");

  if (sysState.fillLightOn)
  {
    unsigned long currentTime = millis();
    unsigned long elapsed = (currentTime - sysState.fillLightStartTime) / 1000;
    unsigned long remaining = (FILL_LIGHT_MIN_DURATION - (currentTime - sysState.fillLightStartTime)) / 1000;
    Serial.printf("Fill-Light Timer: %lus elapsed, %lus min remain\n", elapsed, remaining > 0 ? remaining : 0);
  }
  Serial.println("-------------------------");
}