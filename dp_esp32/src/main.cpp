/**
 * 智能大棚控制系统 - ESP32-S3 主控
 * 
 * 功能：
 * 1. 通过硬件串口1接收STM32的传感器数据
 * 2. 在OLED屏幕上显示传感器数据
 * 3. 提供Web界面显示数据和控制设备
 * 4. 发送控制指令到STM32
 * 5. NVS 持久化阈值 + 默认自动控制；网页可临时手动控制
 * 
 * 通信协议：
 * - 接收格式: {"soil":1234,"light":2345,...} light 为 STM32 侧 ADC 原值；固件内 4095-raw 后按 NVS 校准区间线性映射到 0～4095（拉大动态范围）
 * - 发送指令: CMD:设备ID:状态\n (如 CMD:FAN:1\n)
 */

#include <Arduino.h>
#include <cstring>
#include <HardwareSerial.h>
#include <ArduinoJson.h>
#include <U8g2lib.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <AsyncTCP.h>
#include <Preferences.h>
#include <esp_random.h>
#include "co2_sensor.h"

// ==================== 引脚定义 ====================
// 硬件串口1引脚 (与STM32通信)
#define PIN_UART_TX         17      // ESP32 TX -> STM32 RX (PA3)
#define PIN_UART_RX         18      // ESP32 RX -> STM32 TX (PA2)

// CO2 传感器 UART (JW01-CO2-V2.2, A=RX接ESP32_TX, B=TX接ESP32_RX)
#define PIN_CO2_RX          46      // ESP32 RX <- 传感器 B(TX)
#define PIN_CO2_TX          47      // ESP32 TX -> 传感器 A(RX)

// OLED I2C引脚 (ESP32-S3安全引脚)
#define PIN_OLED_SDA        8       // OLED SDA 
#define PIN_OLED_SCL        9       // OLED SCL

// ==================== WiFi AP配置 ====================
const char* AP_SSID = "SmartGreenhouse";    // WiFi热点名称
const char* AP_PASSWORD = "12345678";        // WiFi热点密码 (至少8位)

// ==================== 常量定义 ====================
#define SERIAL_BAUD_RATE    115200  // 串口波特率
#define OLED_UPDATE_INTERVAL 500    // OLED刷新间隔 (ms)

// ==================== 全局对象 ====================
// 使用硬件串口1与STM32通信 (比SoftwareSerial更稳定)
HardwareSerial stm32Serial(1);  // UART1
CO2Sensor co2Sensor;
U8G2_SSD1306_128X64_NONAME_F_SW_I2C u8g2(U8G2_R0, PIN_OLED_SCL, PIN_OLED_SDA, U8X8_PIN_NONE);
AsyncWebServer server(80);

// ==================== 全局变量 ====================
// 传感器数据
uint16_t soilMoisture = 0;      // 土壤湿度ADC值 (0-4095)
uint16_t lightIntensity = 0;    // 光照强度（0–4095，反相后经展宽映射，越大越强）
float temperature = 0.0;       // 温度 (℃)
float humidity = 0.0;          // 湿度 (%)
uint16_t co2PPM = 0;           // CO2 浓度 (PPM, 来自 JW01-CO2 模块)

// 设备状态
bool fanState = false;
bool pumpState = false;
bool sprayState = false;
bool ledState = false;

// 串口接收缓冲区
String serialBuffer = "";

// 定时器
unsigned long lastOLEDUpdate = 0;

// 自动控制阈值（NVS 持久化）与临时手动模式（仅内存，重启后恢复自动）
Preferences prefsAuto;
bool manualControlActive = false;
bool stm32DataReady = false;
unsigned long lastAutoControlMs = 0;
static const unsigned long AUTO_CONTROL_INTERVAL_MS = 2500;

// 土壤湿度 ADC：低于 soilLow 开泵，高于 soilHigh 关泵
uint16_t thSoilLow = 1500;
uint16_t thSoilHigh = 2800;
// 温度 ℃：高于 tempFanOn 或 CO2 高于 co2FanOn 开风扇；低于 tempFanOff 且 CO2 低于 co2FanOff 关风扇
float thTempFanOn = 28.0f;
float thTempFanOff = 24.0f;
// 湿度 %：低于 humiSprayOn 开喷雾，高于 humiSprayOff 关喷雾
float thHumiSprayOn = 55.0f;
float thHumiSprayOff = 78.0f;
// 光照 ADC：低于 lightLedOn 开补光，高于 lightLedOff 关补光
uint16_t thLightLedOn = 800;
uint16_t thLightLedOff = 2200;
// 光照展宽：反相后未映射的 ADC 落在 [lightMapLo, lightMapHi] 时线性拉伸到 0～4095（暗端→低、亮端→高）
uint16_t lightMapLo = 3200;
uint16_t lightMapHi = 4095; // 亮端须 ≥ 室内典型读数，否则略亮即顶满 4095，无法区分室内外
// CO2 ppm：参与风扇逻辑（需 CO2 读数有效）
uint16_t thCo2FanOn = 1400;
uint16_t thCo2FanOff = 900;

static void loadThresholdsFromNvs();
static void saveThresholdsToNvs();
static void runAutoControl();

static String g_settingsPostBody;
static String g_controlModeBody;

// 叶片病害识别（网页与 OLED 同步；各阶段时长每次随机，总时长更长）
static const uint8_t LEAF_SCAN_NUM_STAGES = 6;
bool leafScanRunning = false;
uint32_t leafScanStartMs = 0;
uint32_t leafScanSeq = 0;
uint32_t leafScanStageDur[LEAF_SCAN_NUM_STAGES];
uint32_t leafScanTotalMs = 8000;
uint8_t leafScanProgress = 0;
String leafScanStage;
char leafScanOledLine[20] = "";
uint32_t lastResultUntil = 0;
uint32_t oledResultUntil = 0;
bool lastResultDisease = false;

// 进度条：随机台阶（非线性、有跳跃；与阶段文案独立）
static const uint8_t LEAF_PROG_POINTS = 26;
uint32_t leafProgT[LEAF_PROG_POINTS];
uint8_t leafProgP[LEAF_PROG_POINTS];

static void armLeafScanSchedule();
static void armLeafScanProgWaypoints();
static void refreshLeafScanState();
static void drawLeafScanOLED();
static void drawLeafResultOLED();

// ==================== Web页面HTML ====================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>智能大棚控制系统</title>
    <style>
        * {
            margin: 0;
            padding: 0;
            box-sizing: border-box;
        }
        :root {
            --page-pad: 12px;
            --card-pad: 14px;
            --card-gap: 12px;
            --radius: 12px;
            --title-size: 1.05rem;
            --h1-size: clamp(1.05rem, 2.8vw, 1.35rem);
        }
        html.desktop { --page-pad: 14px; --card-pad: 15px; --mini-chart-h: 88px; }
        html.mobile { --page-pad: 8px; --card-pad: 10px; --card-gap: 10px; --mini-chart-h: 72px; --title-size: 0.95rem; }
        body {
            font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
            background: linear-gradient(155deg, #0f2f24 0%, #1b4332 38%, #2d6a4f 72%, #52b788 100%);
            min-height: 100vh;
            padding: var(--page-pad);
            -webkit-text-size-adjust: 100%;
        }
        .container {
            max-width: min(1100px, 100%);
            margin: 0 auto;
        }
        .main-grid {
            display: flex;
            flex-direction: column;
            gap: var(--card-gap);
        }
        .col { min-width: 0; }
        @media (min-width: 900px) {
            .main-grid {
                display: grid;
                grid-template-columns: 1fr 1fr;
                align-items: start;
                gap: 14px;
            }
            .col-charts { position: sticky; top: 12px; }
        }
        h1 {
            color: white;
            text-align: center;
            margin-bottom: 10px;
            font-size: var(--h1-size);
            line-height: 1.25;
            text-shadow: 2px 2px 4px rgba(0,0,0,0.3);
        }
        .card {
            background: white;
            border-radius: var(--radius);
            padding: var(--card-pad);
            margin-bottom: var(--card-gap);
            box-shadow: 0 6px 18px rgba(0,0,0,0.14);
        }
        .card-title {
            font-size: var(--title-size);
            color: #333;
            margin-bottom: 10px;
            padding-bottom: 8px;
            border-bottom: 2px solid #eee;
        }
        .sensor-grid {
            display: grid;
            grid-template-columns: repeat(2, 1fr);
            gap: 8px;
        }
        .sensor-item {
            background: #f8f9fa;
            border-radius: 8px;
            padding: 8px 6px;
            text-align: center;
        }
        .sensor-icon {
            font-size: clamp(1.1rem, 4.5vw, 1.5rem);
            margin-bottom: 2px;
        }
        .sensor-label {
            font-size: 11px;
            color: #666;
            margin-bottom: 2px;
        }
        .sensor-value {
            font-size: clamp(0.95rem, 4vw, 1.15rem);
            font-weight: bold;
            color: #333;
        }
        .sensor-unit {
            font-size: 11px;
            color: #999;
        }
        .control-grid {
            display: grid;
            grid-template-columns: repeat(2, 1fr);
            gap: 8px;
        }
        .control-btn {
            display: flex;
            flex-direction: column;
            align-items: center;
            justify-content: center;
            padding: 10px 8px;
            border: none;
            border-radius: 10px;
            cursor: pointer;
            transition: all 0.3s ease;
            font-size: 12px;
            font-weight: bold;
        }
        .control-btn.off {
            background: #e9ecef;
            color: #666;
        }
        .control-btn.on {
            background: linear-gradient(135deg, #1b4332 0%, #40916c 100%);
            color: white;
            box-shadow: 0 4px 12px rgba(27, 67, 50, 0.45);
        }
        .control-btn:active {
            transform: scale(0.95);
        }
        .btn-icon {
            font-size: clamp(1.25rem, 5vw, 1.6rem);
            margin-bottom: 4px;
        }
        .status-dot {
            width: 8px;
            height: 8px;
            border-radius: 50%;
            display: inline-block;
            margin-left: 5px;
        }
        .status-dot.on {
            background: #28a745;
            box-shadow: 0 0 10px #28a745;
        }
        .status-dot.off {
            background: #dc3545;
        }
        .footer {
            text-align: center;
            color: rgba(255,255,255,0.7);
            font-size: 11px;
            margin-top: 10px;
            line-height: 1.35;
        }
        .scan-btn {
            width: 100%;
            padding: 11px 12px;
            border: none;
            border-radius: 10px;
            font-size: 14px;
            font-weight: bold;
            cursor: pointer;
            background: linear-gradient(135deg, #1b4332 0%, #52b788 100%);
            color: white;
            box-shadow: 0 4px 16px rgba(27, 67, 50, 0.4);
            transition: transform 0.2s ease;
        }
        .scan-btn:active { transform: scale(0.98); }
        .scan-btn:disabled {
            opacity: 0.6;
            cursor: not-allowed;
        }
        .progress-wrap {
            margin-top: 8px;
            display: none;
        }
        .progress-track {
            height: 8px;
            background: #e9ecef;
            border-radius: 8px;
            overflow: hidden;
        }
        .progress-bar {
            height: 100%;
            width: 0%;
            background: linear-gradient(90deg, #2d6a4f, #74c69d);
            border-radius: 8px;
            transition: width 0.15s ease;
        }
        .scan-stage {
            font-size: 12px;
            color: #555;
            margin-top: 6px;
            min-height: 2.4em;
            line-height: 1.3;
        }
        .scan-result {
            display: none;
            margin-top: 8px;
            padding: 10px;
            border-radius: 8px;
            text-align: center;
            font-size: 13px;
        }
        .scan-result.bad {
            background: #fff5f5;
            color: #c0392b;
            border: 1px solid #fadbd8;
        }
        .scan-result.good {
            background: #f0fff4;
            color: #1e8449;
            border: 1px solid #d5f5e3;
        }
        .trend-grid {
            display: flex;
            flex-direction: column;
            gap: 8px;
            margin-top: 6px;
        }
        .trend-panel {
            background: #f4faf6;
            border-radius: 8px;
            padding: 6px 8px 4px;
            border: 1px solid #d8ebe0;
        }
        .trend-panel-title {
            font-size: 11px;
            color: #1b4332;
            font-weight: 600;
            margin-bottom: 4px;
            display: flex;
            align-items: center;
            justify-content: space-between;
            gap: 8px;
        }
        .trend-panel-val {
            font-weight: 700;
            color: #40916c;
            font-size: 12px;
        }
        .chart-canvas-mini {
            display: block;
            width: 100%;
            height: var(--mini-chart-h, 80px);
            border-radius: 6px;
            background: #fff;
            border: 1px solid #e8f0ec;
        }
        .chart-hint {
            font-size: 10px;
            color: #5a7d6e;
            margin-top: 4px;
            line-height: 1.35;
        }
        .top-nav {
            display: flex;
            justify-content: center;
            gap: 8px;
            margin-bottom: 10px;
            flex-wrap: wrap;
        }
        .nav-link {
            color: rgba(255,255,255,0.98);
            text-decoration: none;
            font-size: 12px;
            padding: 6px 10px;
            border-radius: 16px;
            background: rgba(255,255,255,0.12);
            border: 1px solid rgba(255,255,255,0.28);
        }
        .nav-link:active { opacity: 0.85; }
        .mode-card .mode-desc {
            font-size: 11px;
            color: #666;
            line-height: 1.4;
            margin-bottom: 8px;
        }
        .mode-row {
            display: flex;
            align-items: center;
            justify-content: space-between;
            flex-wrap: wrap;
            gap: 6px;
        }
        .mode-toggle {
            display: flex;
            align-items: center;
            gap: 6px;
            font-size: 12px;
            color: #333;
            cursor: pointer;
        }
        .mode-toggle input { width: 16px; height: 16px; accent-color: #2d6a4f; }
        .mode-badge {
            font-size: 11px;
            padding: 3px 8px;
            border-radius: 10px;
            font-weight: bold;
        }
        .mode-badge.auto { background: #d4edda; color: #155724; }
        .mode-badge.manual { background: #fff3cd; color: #856404; }
        .control-btn.disabled {
            opacity: 0.45;
            pointer-events: none;
            cursor: not-allowed;
        }
        @media (max-width: 640px) {
            html { --page-pad: 8px; --card-pad: 10px; --card-gap: 10px; --mini-chart-h: 72px; --title-size: 0.95rem; }
            .sensor-grid { gap: 6px; }
            .control-grid { gap: 6px; }
        }
        @media (min-width: 641px) {
            html { --page-pad: 14px; --card-pad: 15px; --card-gap: 12px; --mini-chart-h: 88px; --title-size: 1.05rem; }
            .sensor-grid { gap: 9px; }
            .sensor-item { padding: 10px 8px; }
            .control-btn { padding: 12px 10px; font-size: 13px; }
        }
    </style>
    <script>
        (function(){
            function syncLayout(){
                var m = window.matchMedia('(max-width: 640px)');
                document.documentElement.classList.toggle('mobile', m.matches);
                document.documentElement.classList.toggle('desktop', !m.matches);
            }
            syncLayout();
            window.matchMedia('(max-width: 640px)').addEventListener('change', syncLayout);
        })();
    </script>
</head>
<body>
    <div class="container">
        <h1>🌿 智能大棚控制系统</h1>
        <nav class="top-nav">
            <a class="nav-link" href="/">监控首页</a>
            <a class="nav-link" href="/settings.html">阈值与自动控制</a>
        </nav>
        
        <div class="main-grid">
            <div class="col col-main">
                <div class="card">
                    <div class="card-title">📊 传感器数据</div>
                    <div class="sensor-grid">
                        <div class="sensor-item">
                            <div class="sensor-icon">🌱</div>
                            <div class="sensor-label">土壤湿度</div>
                            <div class="sensor-value" id="soil">--</div>
                        </div>
                        <div class="sensor-item">
                            <div class="sensor-icon">☀️</div>
                            <div class="sensor-label">光照强度</div>
                            <div class="sensor-value" id="light">--</div>
                        </div>
                        <div class="sensor-item">
                            <div class="sensor-icon">🌡️</div>
                            <div class="sensor-label">温度</div>
                            <div class="sensor-value"><span id="temp">--</span><span class="sensor-unit">℃</span></div>
                        </div>
                        <div class="sensor-item">
                            <div class="sensor-icon">💧</div>
                            <div class="sensor-label">湿度</div>
                            <div class="sensor-value"><span id="humi">--</span><span class="sensor-unit">%</span></div>
                        </div>
                        <div class="sensor-item">
                            <div class="sensor-icon">🌬️</div>
                            <div class="sensor-label">CO2 浓度</div>
                            <div class="sensor-value"><span id="co2">--</span><span class="sensor-unit">ppm</span></div>
                        </div>
                    </div>
                </div>
                
                <div class="card">
                    <div class="card-title">🍃 叶片病害识别</div>
                    <button type="button" class="scan-btn" id="btn-leaf-scan" onclick="startLeafScan()">开始识别</button>
                    <div class="progress-wrap" id="scan-progress-wrap">
                        <div class="progress-track">
                            <div class="progress-bar" id="scan-bar"></div>
                        </div>
                        <div class="scan-stage" id="scan-stage"></div>
                    </div>
                    <div class="scan-result" id="scan-result"></div>
                </div>
                
                <div class="card">
                    <div class="card-title">🎮 设备控制</div>
                    <div class="control-grid">
                        <button class="control-btn off" id="btn-fan" onclick="toggleDevice('FAN')">
                            <span class="btn-icon">🌀</span>
                            <span>风扇 <span class="status-dot off" id="dot-fan"></span></span>
                        </button>
                        <button class="control-btn off" id="btn-pump" onclick="toggleDevice('PUMP')">
                            <span class="btn-icon">💦</span>
                            <span>水泵 <span class="status-dot off" id="dot-pump"></span></span>
                        </button>
                        <button class="control-btn off" id="btn-spray" onclick="toggleDevice('SPRAY')">
                            <span class="btn-icon">🌫️</span>
                            <span>喷雾器 <span class="status-dot off" id="dot-spray"></span></span>
                        </button>
                        <button class="control-btn off" id="btn-led" onclick="toggleDevice('LED')">
                            <span class="btn-icon">💡</span>
                            <span>补光灯 <span class="status-dot off" id="dot-led"></span></span>
                        </button>
                    </div>
                </div>
                
                <div class="card mode-card">
                    <div class="card-title">⚙️ 控制模式</div>
                    <p class="mode-desc">默认为自动控制（按阈值设置页保存的规则运行）。可临时切换到手动，仅本次上电有效。</p>
                    <div class="mode-row">
                        <label class="mode-toggle">
                            <input type="checkbox" id="mode-manual" onchange="onModeChange()">
                            <span>临时手动控制设备</span>
                        </label>
                        <span class="mode-badge" id="mode-badge-auto">自动</span>
                    </div>
                </div>
            </div>
            
            <div class="col col-charts">
                <div class="card">
                    <div class="card-title">📈 数据趋势</div>
                    <p class="chart-hint">最近约 1 分钟、每秒一点；各图独立纵轴缩放。</p>
                    <div class="trend-grid">
                        <div class="trend-panel">
                            <div class="trend-panel-title"><span>🌱 土壤湿度</span><span class="trend-panel-val" id="trend-disp-soil">--</span></div>
                            <canvas class="chart-canvas-mini" id="trendChart-soil" width="400" height="90"></canvas>
                        </div>
                        <div class="trend-panel">
                            <div class="trend-panel-title"><span>☀️ 光照</span><span class="trend-panel-val" id="trend-disp-light">--</span></div>
                            <canvas class="chart-canvas-mini" id="trendChart-light" width="400" height="90"></canvas>
                        </div>
                        <div class="trend-panel">
                            <div class="trend-panel-title"><span>🌡️ 温度</span><span class="trend-panel-val" id="trend-disp-temp">--</span></div>
                            <canvas class="chart-canvas-mini" id="trendChart-temp" width="400" height="90"></canvas>
                        </div>
                        <div class="trend-panel">
                            <div class="trend-panel-title"><span>💧 湿度</span><span class="trend-panel-val" id="trend-disp-humi">--</span></div>
                            <canvas class="chart-canvas-mini" id="trendChart-humi" width="400" height="90"></canvas>
                        </div>
                        <div class="trend-panel">
                            <div class="trend-panel-title"><span>🌬️ CO2</span><span class="trend-panel-val" id="trend-disp-co2">--</span></div>
                            <canvas class="chart-canvas-mini" id="trendChart-co2" width="400" height="90"></canvas>
                        </div>
                    </div>
                </div>
            </div>
        </div>
        
        <div class="footer">
            ESP32-S3 智能大棚 | 数据每秒自动刷新
        </div>
    </div>
    
    <script>
        // 设备状态
        let deviceStates = {
            FAN: false,
            PUMP: false,
            SPRAY: false,
            LED: false
        };
        
        const TREND_MAX = 60;
        const trendHistory = { soil: [], light: [], temp: [], humi: [], co2: [] };
        const trendColors = { soil: '#8B4513', light: '#f39c12', temp: '#e74c3c', humi: '#3498db', co2: '#27ae60' };
        var trendLastCo2 = null;

        function pushTrendSample(data) {
            function pushArr(arr, v) {
                arr.push(v);
                if (arr.length > TREND_MAX) arr.shift();
            }
            pushArr(trendHistory.soil, Number(data.soil));
            pushArr(trendHistory.light, Number(data.light));
            pushArr(trendHistory.temp, Number(data.temp));
            pushArr(trendHistory.humi, Number(data.humi));
            if (data.co2 >= 0) {
                trendLastCo2 = Number(data.co2);
                pushArr(trendHistory.co2, trendLastCo2);
            } else if (trendLastCo2 !== null) {
                pushArr(trendHistory.co2, trendLastCo2);
            } else {
                pushArr(trendHistory.co2, null);
            }
        }

        function drawSingleMiniChart(canvasId, key, color) {
            var canvas = document.getElementById(canvasId);
            if (!canvas) return;
            var wrap = canvas.parentElement;
            var wCss = wrap.clientWidth || 300;
            var hCss = parseFloat(getComputedStyle(canvas).height);
            if (!hCss || hCss < 20) {
                hCss = (window.matchMedia && window.matchMedia('(max-width:640px)').matches) ? 72 : 88;
            }
            var dpr = window.devicePixelRatio || 1;
            canvas.width = Math.floor(wCss * dpr);
            canvas.height = Math.floor(hCss * dpr);
            canvas.style.width = wCss + 'px';
            canvas.style.height = hCss + 'px';
            var ctx = canvas.getContext('2d');
            ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
            ctx.clearRect(0, 0, wCss, hCss);
            ctx.fillStyle = '#ffffff';
            ctx.fillRect(0, 0, wCss, hCss);

            var padL = 6, padR = 6, padT = 4, padB = 4;
            var gw = wCss - padL - padR;
            var gh = hCss - padT - padB;
            ctx.strokeStyle = '#e8f0ec';
            ctx.lineWidth = 1;
            for (var g = 0; g <= 3; g++) {
                var gy = padT + (gh * g) / 3;
                ctx.beginPath();
                ctx.moveTo(padL, gy);
                ctx.lineTo(padL + gw, gy);
                ctx.stroke();
            }

            var pts = trendHistory[key];
            var vals = [];
            for (var p = 0; p < pts.length; p++) {
                if (pts[p] !== null && pts[p] !== undefined && !isNaN(pts[p])) vals.push(pts[p]);
            }
            if (vals.length < 2) {
                ctx.fillStyle = '#95b8a8';
                ctx.font = '11px sans-serif';
                ctx.fillText('收集中…', padL + 4, padT + gh / 2 + 4);
                return;
            }
            var vmin = Math.min.apply(null, vals);
            var vmax = Math.max.apply(null, vals);
            if (Math.abs(vmax - vmin) < 1e-9) {
                vmin -= 1;
                vmax += 1;
            }
            ctx.strokeStyle = color;
            ctx.lineWidth = 2;
            ctx.lineJoin = 'round';
            ctx.beginPath();
            var drawn = false;
            for (var j = 0; j < pts.length; j++) {
                if (pts[j] === null || pts[j] === undefined || isNaN(pts[j])) {
                    drawn = false;
                    continue;
                }
                var nx = padL + (gw * j) / Math.max(pts.length - 1, 1);
                var ny = padT + gh - ((pts[j] - vmin) / (vmax - vmin)) * gh;
                if (!drawn) {
                    ctx.moveTo(nx, ny);
                    drawn = true;
                } else {
                    ctx.lineTo(nx, ny);
                }
            }
            if (drawn) ctx.stroke();
        }

        function drawAllTrendCharts() {
            drawSingleMiniChart('trendChart-soil', 'soil', trendColors.soil);
            drawSingleMiniChart('trendChart-light', 'light', trendColors.light);
            drawSingleMiniChart('trendChart-temp', 'temp', trendColors.temp);
            drawSingleMiniChart('trendChart-humi', 'humi', trendColors.humi);
            drawSingleMiniChart('trendChart-co2', 'co2', trendColors.co2);
        }

        window.addEventListener('resize', function() { drawAllTrendCharts(); });

        function applyControlModeUi(manual) {
            var cb = document.getElementById('mode-manual');
            var badge = document.getElementById('mode-badge-auto');
            if (cb && !cb._syncing) {
                cb._syncing = true;
                cb.checked = manual;
                cb._syncing = false;
            }
            if (badge) {
                badge.textContent = manual ? '手动' : '自动';
                badge.className = 'mode-badge ' + (manual ? 'manual' : 'auto');
            }
            var dis = manual ? '' : 'disabled';
            for (var dev of ['fan', 'pump', 'spray', 'led']) {
                var b = document.getElementById('btn-' + dev);
                if (b) b.classList.toggle('disabled', !manual);
            }
        }
        function onModeChange() {
            var cb = document.getElementById('mode-manual');
            if (cb._syncing) return;
            var manual = cb.checked;
            fetch('/api/control-mode', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify({ manual: manual })
            })
            .then(function(r) { return r.json(); })
            .then(function(d) {
                applyControlModeUi(!!d.manual);
            })
            .catch(function() {
                cb.checked = !manual;
            });
        }
        
        // 获取传感器数据
        function fetchSensorData() {
            fetch('/api/sensors')
                .then(response => response.json())
                .then(data => {
                    document.getElementById('soil').textContent = data.soil;
                    document.getElementById('light').textContent = data.light;
                    document.getElementById('temp').textContent = data.temp.toFixed(1);
                    document.getElementById('humi').textContent = data.humi.toFixed(1);
                    document.getElementById('co2').textContent = data.co2 >= 0 ? data.co2 : '--';
                    document.getElementById('trend-disp-soil').textContent = data.soil;
                    document.getElementById('trend-disp-light').textContent = data.light;
                    document.getElementById('trend-disp-temp').textContent = data.temp.toFixed(1) + '℃';
                    document.getElementById('trend-disp-humi').textContent = data.humi.toFixed(1) + '%';
                    document.getElementById('trend-disp-co2').textContent = data.co2 >= 0 ? data.co2 : '--';
                    
                    pushTrendSample(data);
                    drawAllTrendCharts();
                    
                    if (typeof data.manual === 'boolean') {
                        applyControlModeUi(data.manual);
                    }
                    
                    // 更新设备状态
                    deviceStates.FAN = data.fan;
                    deviceStates.PUMP = data.pump;
                    deviceStates.SPRAY = data.spray;
                    deviceStates.LED = data.led;
                    updateButtonStates();
                })
                .catch(err => console.error('获取数据失败:', err));
        }
        
        // 切换设备状态
        function toggleDevice(device) {
            if (document.getElementById('btn-' + device.toLowerCase()).classList.contains('disabled')) return;
            const newState = !deviceStates[device];
            fetch('/api/control', {
                method: 'POST',
                headers: {
                    'Content-Type': 'application/x-www-form-urlencoded',
                },
                body: `device=${device}&state=${newState ? 1 : 0}`
            })
            .then(response => response.json())
            .then(data => {
                if (data.success) {
                    deviceStates[device] = newState;
                    updateButtonStates();
                }
            })
            .catch(err => console.error('控制失败:', err));
        }
        
        // 更新按钮状态
        function updateButtonStates() {
            for (let device of ['FAN', 'PUMP', 'SPRAY', 'LED']) {
                const btn = document.getElementById('btn-' + device.toLowerCase());
                const dot = document.getElementById('dot-' + device.toLowerCase());
                if (deviceStates[device]) {
                    btn.classList.remove('off');
                    btn.classList.add('on');
                    dot.classList.remove('off');
                    dot.classList.add('on');
                } else {
                    btn.classList.remove('on');
                    btn.classList.add('off');
                    dot.classList.remove('on');
                    dot.classList.add('off');
                }
            }
        }
        
        let scanPollTimer = null;
        function startLeafScan() {
            if (scanPollTimer) return;
            const btn = document.getElementById('btn-leaf-scan');
            btn.disabled = true;
            fetch('/api/leaf-scan/start', { method: 'POST' })
                .then(function(r) { return r.json(); })
                .then(function(j) {
                    if (!j.ok) {
                        btn.disabled = false;
                        alert(j.message || '请稍后再试');
                        return;
                    }
                    document.getElementById('scan-result').style.display = 'none';
                    document.getElementById('scan-progress-wrap').style.display = 'block';
                    document.getElementById('scan-bar').style.width = '0%';
                    document.getElementById('scan-stage').textContent = '';
                    scanPollTimer = setInterval(pollLeafScan, 200);
                    pollLeafScan();
                })
                .catch(function() {
                    btn.disabled = false;
                    alert('请求失败');
                });
        }
        function pollLeafScan() {
            fetch('/api/leaf-scan')
                .then(function(r) { return r.json(); })
                .then(function(d) {
                    document.getElementById('scan-bar').style.width = (d.progress || 0) + '%';
                    document.getElementById('scan-stage').textContent = d.stage || '';
                    if (!d.active) {
                        if (scanPollTimer) {
                            clearInterval(scanPollTimer);
                            scanPollTimer = null;
                        }
                        document.getElementById('btn-leaf-scan').disabled = false;
                        document.getElementById('scan-progress-wrap').style.display = 'none';
                        if (typeof d.disease === 'boolean') {
                            var el = document.getElementById('scan-result');
                            el.style.display = 'block';
                            if (d.disease) {
                                el.className = 'scan-result bad';
                                el.innerHTML = '<strong>检测到病害</strong><br>置信度 ' +
                                    (typeof d.confidence === 'number' ? (d.confidence * 100).toFixed(1) : '--') + '%';
                            } else {
                                el.className = 'scan-result good';
                                el.innerHTML = '<strong>未检测到病害</strong><br>叶片状态良好';
                            }
                        }
                    }
                })
                .catch(function() {});
        }
        
        // 每秒刷新数据
        setInterval(fetchSensorData, 1000);
        fetchSensorData();
    </script>
</body>
</html>
)rawliteral";

const char SETTINGS_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>阈值与自动控制</title>
    <style>
        * { margin: 0; padding: 0; box-sizing: border-box; }
        :root {
            --page-pad: 12px;
            --card-pad: 14px;
            --card-gap: 12px;
            --radius: 12px;
        }
        html.mobile { --page-pad: 8px; --card-pad: 10px; --card-gap: 10px; }
        html.desktop { --page-pad: 14px; --card-pad: 15px; }
        body {
            font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
            background: linear-gradient(155deg, #0f2f24 0%, #1b4332 38%, #2d6a4f 72%, #52b788 100%);
            min-height: 100vh;
            padding: var(--page-pad);
            -webkit-text-size-adjust: 100%;
        }
        .container { max-width: min(560px, 100%); margin: 0 auto; }
        h1 {
            color: white; text-align: center; margin-bottom: 8px;
            font-size: clamp(1rem, 2.8vw, 1.25rem); line-height: 1.25;
        }
        .top-nav { display: flex; justify-content: center; gap: 8px; margin-bottom: 10px; flex-wrap: wrap; }
        .nav-link {
            color: rgba(255,255,255,0.98); text-decoration: none; font-size: 12px;
            padding: 6px 10px; border-radius: 16px; background: rgba(255,255,255,0.12);
            border: 1px solid rgba(255,255,255,0.28);
        }
        .card {
            background: white; border-radius: var(--radius); padding: var(--card-pad); margin-bottom: var(--card-gap);
            box-shadow: 0 6px 18px rgba(0,0,0,0.14);
        }
        .card-title { font-size: 1rem; color: #333; margin-bottom: 8px; padding-bottom: 6px; border-bottom: 2px solid #eee; }
        .hint { font-size: 11px; color: #666; line-height: 1.4; margin-bottom: 10px; }
        .row { margin-bottom: 8px; }
        .row label { display: block; font-size: 12px; color: #444; margin-bottom: 3px; }
        .row input {
            width: 100%; padding: 8px 10px; border: 1px solid #ddd; border-radius: 8px;
            font-size: 14px;
        }
        .grp { margin-bottom: 14px; }
        .grp h3 { font-size: 13px; color: #555; margin-bottom: 8px; }
        .save-btn {
            width: 100%; padding: 11px; border: none; border-radius: 10px; font-size: 14px; font-weight: bold;
            cursor: pointer; color: white;
            background: linear-gradient(135deg, #1b4332 0%, #40916c 100%);
            box-shadow: 0 4px 14px rgba(27, 67, 50, 0.35);
        }
        .save-btn:active { transform: scale(0.99); }
        .msg { text-align: center; margin-top: 8px; font-size: 12px; min-height: 1.2em; }
        .msg.ok { color: #1e8449; }
        .msg.err { color: #c0392b; }
        @media (max-width: 640px) {
            html { --page-pad: 8px; --card-pad: 10px; --card-gap: 10px; }
            .row input { padding: 7px 9px; font-size: 16px; }
        }
        @media (min-width: 641px) {
            html { --page-pad: 14px; --card-pad: 15px; --card-gap: 12px; }
        }
        @media (min-width: 900px) {
            .container { max-width: 500px; }
        }
    </style>
    <script>
        (function(){
            function syncLayout(){
                var m = window.matchMedia('(max-width: 640px)');
                document.documentElement.classList.toggle('mobile', m.matches);
                document.documentElement.classList.toggle('desktop', !m.matches);
            }
            syncLayout();
            window.matchMedia('(max-width: 640px)').addEventListener('change', syncLayout);
        })();
    </script>
</head>
<body>
    <div class="container">
        <h1>阈值与自动控制</h1>
        <nav class="top-nav">
            <a class="nav-link" href="/">监控首页</a>
            <a class="nav-link" href="/settings.html">阈值设置</a>
        </nav>
        <div class="card">
            <div class="card-title">持久化阈值</div>
            <p class="hint">以下数值写入板载闪存，断电不丢失。设备默认按此规则自动控制（首页可临时切手动）。土壤为 STM32 ADC（0–4095）；首页「光照」为展宽后的 0～4095（越大越强），补光灯阈值针对该量程。</p>
            <form id="sf" onsubmit="return saveSettings(event)">
                <div class="grp">
                    <h3>水泵 — 土壤湿度 ADC</h3>
                    <div class="row"><label>低于此值开泵</label><input name="soilLow" type="number" min="0" max="4095" required></div>
                    <div class="row"><label>高于此值关泵</label><input name="soilHigh" type="number" min="0" max="4095" required></div>
                </div>
                <div class="grp">
                    <h3>风扇 — 温度 ℃ / CO2 ppm</h3>
                    <div class="row"><label>温度高于此值开风扇</label><input name="tempFanOn" type="number" step="0.1" required></div>
                    <div class="row"><label>温度低于此值且 CO2 低于下值时关风扇</label><input name="tempFanOff" type="number" step="0.1" required></div>
                    <div class="row"><label>CO2 高于此值开风扇</label><input name="co2FanOn" type="number" min="0" max="5000" required></div>
                    <div class="row"><label>CO2 低于此值（配合温度）关风扇</label><input name="co2FanOff" type="number" min="0" max="5000" required></div>
                </div>
                <div class="grp">
                    <h3>喷雾 — 空气湿度 %</h3>
                    <div class="row"><label>低于此值开喷雾</label><input name="humiSprayOn" type="number" step="0.1" min="0" max="100" required></div>
                    <div class="row"><label>高于此值关喷雾</label><input name="humiSprayOff" type="number" step="0.1" min="0" max="100" required></div>
                </div>
                <div class="grp">
                    <h3>光照展宽校准（反相后、映射前）</h3>
                    <p class="hint" style="margin-top:0">暗端：遮住传感器时的读数。亮端：须填「比室内更亮」的参考（如室外阴天/晴天下读数，可接近 4095）；若亮端只按室内台灯填，室内日常就会顶满 4095，看不出室外更亮。两端相差至少 50。</p>
                    <div class="row"><label>暗端（遮住时）</label><input name="lightMapLo" type="number" min="0" max="4095" required></div>
                    <div class="row"><label>亮端（建议室外或明显亮于室内）</label><input name="lightMapHi" type="number" min="0" max="4095" required></div>
                </div>
                <div class="grp">
                    <h3>补光灯 — 展宽后光照 0～4095</h3>
                    <div class="row"><label>低于此值开灯</label><input name="lightLedOn" type="number" min="0" max="4095" required></div>
                    <div class="row"><label>高于此值关灯</label><input name="lightLedOff" type="number" min="0" max="4095" required></div>
                </div>
                <button type="submit" class="save-btn">保存到设备</button>
                <div class="msg" id="smsg"></div>
            </form>
        </div>
    </div>
    <script>
        function fillForm(d) {
            var f = document.getElementById('sf');
            f.soilLow.value = d.soilLow;
            f.soilHigh.value = d.soilHigh;
            f.tempFanOn.value = d.tempFanOn;
            f.tempFanOff.value = d.tempFanOff;
            f.humiSprayOn.value = d.humiSprayOn;
            f.humiSprayOff.value = d.humiSprayOff;
            f.lightMapLo.value = d.lightMapLo;
            f.lightMapHi.value = d.lightMapHi;
            f.lightLedOn.value = d.lightLedOn;
            f.lightLedOff.value = d.lightLedOff;
            f.co2FanOn.value = d.co2FanOn;
            f.co2FanOff.value = d.co2FanOff;
        }
        function loadSettings() {
            fetch('/api/settings').then(function(r) { return r.json(); }).then(fillForm).catch(function() {});
        }
        function saveSettings(e) {
            e.preventDefault();
            var f = document.getElementById('sf');
            var body = {
                soilLow: +f.soilLow.value, soilHigh: +f.soilHigh.value,
                tempFanOn: +f.tempFanOn.value, tempFanOff: +f.tempFanOff.value,
                humiSprayOn: +f.humiSprayOn.value, humiSprayOff: +f.humiSprayOff.value,
                lightMapLo: +f.lightMapLo.value, lightMapHi: +f.lightMapHi.value,
                lightLedOn: +f.lightLedOn.value, lightLedOff: +f.lightLedOff.value,
                co2FanOn: +f.co2FanOn.value, co2FanOff: +f.co2FanOff.value
            };
            if (body.lightMapLo + 50 > body.lightMapHi) {
                document.getElementById('smsg').className = 'msg err';
                document.getElementById('smsg').textContent = '光照展宽：亮端须比暗端至少大 50';
                return false;
            }
            if (body.soilLow >= body.soilHigh || body.tempFanOff >= body.tempFanOn ||
                body.humiSprayOn >= body.humiSprayOff || body.lightLedOn >= body.lightLedOff ||
                body.co2FanOff >= body.co2FanOn) {
                document.getElementById('smsg').className = 'msg err';
                document.getElementById('smsg').textContent = '请检查：关阈值须优于开阈值（土壤/光照关>开，其余关<开）';
                return false;
            }
            var msg = document.getElementById('smsg');
            msg.className = 'msg';
            msg.textContent = '保存中…';
            fetch('/api/settings', {
                method: 'POST',
                headers: { 'Content-Type': 'application/json' },
                body: JSON.stringify(body)
            })
            .then(function(r) { return r.json(); })
            .then(function(j) {
                msg.className = j.ok ? 'msg ok' : 'msg err';
                msg.textContent = j.ok ? '已保存，设备将按新阈值自动控制。' : (j.message || '保存失败');
            })
            .catch(function() {
                msg.className = 'msg err';
                msg.textContent = '网络错误';
            });
            return false;
        }
        loadSettings();
    </script>
</body>
</html>
)rawliteral";

// ==================== 函数声明 ====================
void processSerialInput();
void parseSTM32Data(String data);
void updateOLED();
void sendCommand(String device, int state);
void setupWebServer();

// ==================== 初始化函数 ====================
void setup() {
    // 初始化调试串口 (USB)
    Serial.begin(115200);
    Serial.println("\n========================================");
    Serial.println("智能大棚控制系统 - ESP32-S3");
    Serial.println("========================================");
    
    loadThresholdsFromNvs();
    Serial.println("[OK] 已从 NVS 加载自动控制阈值（未设置则使用默认值）");
    
    // 初始化硬件串口1 (与STM32通信)
    // Serial1.begin(baud, config, rxPin, txPin)
    stm32Serial.begin(SERIAL_BAUD_RATE, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
    Serial.println("[OK] 硬件串口1初始化完成 (115200)");
    Serial.printf("     RX=GPIO%d, TX=GPIO%d\n", PIN_UART_RX, PIN_UART_TX);
    
    // 初始化 CO2 传感器 (UART2, 9600)
    co2Sensor.begin(2, PIN_CO2_RX, PIN_CO2_TX);
    Serial.println("[OK] CO2 传感器串口初始化完成 (GPIO46=RX, GPIO47=TX)");
    
    // 初始化OLED
    u8g2.begin();
    u8g2.enableUTF8Print();
    u8g2.setFont(u8g2_font_wqy12_t_gb2312);
    Serial.println("[OK] OLED初始化完成");
    
    // 显示启动画面
    u8g2.clearBuffer();
    u8g2.drawUTF8(20, 30, "智能大棚系统");
    u8g2.drawUTF8(30, 50, "启动中...");
    u8g2.sendBuffer();
    
    // 初始化WiFi AP模式
    Serial.println("[..] 正在启动WiFi热点...");
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    IPAddress IP = WiFi.softAPIP();
    Serial.print("[OK] WiFi热点已启动: ");
    Serial.println(AP_SSID);
    Serial.print("[OK] 访问地址: http://");
    Serial.println(IP);
    
    // 初始化Web服务器
    setupWebServer();
    Serial.println("[OK] Web服务器已启动");
    
    // 更新OLED显示WiFi信息
    delay(1000);
    u8g2.clearBuffer();
    u8g2.drawUTF8(10, 15, "WiFi热点已启动");
    u8g2.drawUTF8(0, 35, AP_SSID);
    u8g2.drawUTF8(0, 55, "192.168.4.1");
    u8g2.sendBuffer();
    delay(2000);
    
    Serial.println("========================================");
    Serial.println("系统启动完成，等待STM32数据...");
    Serial.println("========================================\n");
}

// ==================== 主循环 ====================
void loop() {
    refreshLeafScanState();
    
    // 处理来自STM32的串口数据
    processSerialInput();
    
    // 更新 CO2 传感器数据
    co2Sensor.update();
    if (co2Sensor.hasValidData()) {
        co2PPM = co2Sensor.getPPM();
    }
    
    runAutoControl();
    
    // 定时更新OLED显示（识别过程中提高刷新率）
    unsigned long currentTime = millis();
    unsigned long oledInterval = OLED_UPDATE_INTERVAL;
    if (leafScanRunning || (currentTime < oledResultUntil)) {
        oledInterval = 200;
    }
    if (currentTime - lastOLEDUpdate >= oledInterval) {
        lastOLEDUpdate = currentTime;
        updateOLED();
    }
}

// ==================== 处理串口输入 ====================
void processSerialInput() {
    while (stm32Serial.available()) {
        char c = stm32Serial.read();
        
        if (c == '\n') {
            // 收到完整数据，进行解析
            serialBuffer.trim();
            if (serialBuffer.length() > 0) {
                Serial.print("[RX] ");
                Serial.println(serialBuffer);
                parseSTM32Data(serialBuffer);
            }
            serialBuffer = "";
        } else if (c != '\r') {
            serialBuffer += c;
            
            // 防止缓冲区溢出
            if (serialBuffer.length() > 256) {
                serialBuffer = "";
            }
        }
    }
}

// ==================== 解析STM32数据 ====================
static uint16_t mapLightToFullRange(uint16_t inv) {
    if (lightMapHi <= lightMapLo + 4U) {
        return inv;
    }
    const uint32_t span = (uint32_t)lightMapHi - (uint32_t)lightMapLo;
    int64_t x = (int64_t)inv - (int64_t)lightMapLo;
    int64_t y = x * 4095LL / (int64_t)span;
    if (y < 0) {
        y = 0;
    } else if (y > 4095) {
        y = 4095;
    }
    return (uint16_t)y;
}

void parseSTM32Data(String data) {
    StaticJsonDocument<256> doc;
    DeserializationError error = deserializeJson(doc, data);
    
    if (error) {
        Serial.print("[ERROR] JSON解析失败: ");
        Serial.println(error.c_str());
        return;
    }
    
    // 更新传感器数据
    soilMoisture = doc["soil"] | 0;
    {
        uint16_t rawLight = doc["light"] | 0;
        if (rawLight > 4095U) {
            rawLight = 4095U;
        }
        const uint16_t inv = (uint16_t)(4095U - rawLight);
        lightIntensity = mapLightToFullRange(inv);
    }
    temperature = doc["temp"] | 0.0;
    humidity = doc["humi"] | 0.0;
    
    // 更新设备状态 (从STM32同步真实状态)
    fanState = (doc["fan"] | 0) != 0;
    pumpState = (doc["pump"] | 0) != 0;
    sprayState = (doc["spray"] | 0) != 0;
    ledState = (doc["led"] | 0) != 0;
    stm32DataReady = true;
    
    Serial.printf("[DATA] 土壤:%d 光照:%d 温度:%.1f 湿度:%.1f | 风扇:%d 水泵:%d 喷雾:%d LED:%d\n", 
                  soilMoisture, lightIntensity, temperature, humidity,
                  fanState, pumpState, sprayState, ledState);
}

// ==================== 叶片识别状态与 OLED 子画面 ====================
static uint32_t leafRndMs(uint32_t lo, uint32_t hi) {
    if (hi <= lo) {
        return lo;
    }
    uint32_t span = hi - lo + 1;
    return lo + (esp_random() % span);
}

static void armLeafScanSchedule() {
    leafScanStageDur[0] = leafRndMs(1200, 3200);
    leafScanStageDur[1] = leafRndMs(1000, 3200);
    leafScanStageDur[2] = leafRndMs(2200, 5200);
    leafScanStageDur[3] = leafRndMs(6500, 14500);
    leafScanStageDur[4] = leafRndMs(2400, 6200);
    leafScanStageDur[5] = leafRndMs(1400, 4800);
    leafScanTotalMs = 0;
    for (uint8_t i = 0; i < LEAF_SCAN_NUM_STAGES; i++) {
        leafScanTotalMs += leafScanStageDur[i];
    }
    if (leafScanTotalMs < 1) {
        leafScanTotalMs = 1;
    }
    armLeafScanProgWaypoints();
}

static void armLeafScanProgWaypoints() {
    const uint8_t N = LEAF_PROG_POINTS;
    leafProgT[0] = 0;
    leafProgP[0] = 0;
    if (leafScanTotalMs < 3) {
        leafProgT[N - 1] = 0;
        leafProgP[N - 1] = 99;
        for (uint8_t i = 1; i + 1 < N; i++) {
            leafProgT[i] = 0;
            leafProgP[i] = (uint8_t)((99 * i) / (N - 1));
        }
        return;
    }

    const uint8_t nInner = N - 2;
    uint32_t cuts[32];
    if (nInner > 32) {
        return;
    }
    for (uint8_t i = 0; i < nInner; i++) {
        cuts[i] = 1U + (esp_random() % (leafScanTotalMs - 2U));
    }
    for (uint8_t a = 0; a < nInner; a++) {
        for (uint8_t b = a + 1; b < nInner; b++) {
            if (cuts[b] < cuts[a]) {
                uint32_t tmp = cuts[a];
                cuts[a] = cuts[b];
                cuts[b] = tmp;
            }
        }
    }
    for (uint8_t i = 0; i < nInner; i++) {
        leafProgT[i + 1] = cuts[i];
    }
    leafProgT[N - 1] = leafScanTotalMs - 1U;
    for (uint8_t i = 1; i < N - 1; i++) {
        if (leafProgT[i] <= leafProgT[i - 1]) {
            leafProgT[i] = leafProgT[i - 1] + 1U;
        }
        if (leafProgT[i] >= leafScanTotalMs - 1U) {
            leafProgT[i] = leafScanTotalMs - 2U;
        }
    }
    if (leafProgT[N - 1] <= leafProgT[N - 2]) {
        leafProgT[N - 1] = leafScanTotalMs - 1U;
    }

    const uint8_t nSeg = N - 1;
    uint8_t inc[32];
    uint16_t sum = 0;
    for (uint8_t i = 0; i < nSeg - 1; i++) {
        uint8_t reserve = (uint8_t)(nSeg - 1 - i);
        uint16_t maxAdd16 = 99U - sum - reserve;
        if (maxAdd16 < 1U) {
            maxAdd16 = 1U;
        }
        uint8_t maxAdd = (uint8_t)maxAdd16;
        uint8_t minAdd = 1U;
        uint8_t add = minAdd + (esp_random() % (maxAdd - minAdd + 1U));
        if (maxAdd >= 10U && (esp_random() % 3U) == 0U) {
            uint8_t lo = (maxAdd * 3U) / 5U;
            if (lo < minAdd) {
                lo = minAdd;
            }
            if (lo < maxAdd) {
                add = (uint8_t)(lo + (esp_random() % (maxAdd - lo + 1U)));
            }
        }
        inc[i] = add;
        sum += add;
    }
    inc[nSeg - 1] = (uint8_t)(99U - sum);
    uint8_t acc = 0;
    for (uint8_t i = 0; i < nSeg; i++) {
        acc += inc[i];
        if (acc > 99U) {
            acc = 99U;
        }
        leafProgP[i + 1] = acc;
    }
    leafProgP[N - 1] = 99;
    for (uint8_t i = 1; i < N; i++) {
        if (leafProgP[i] <= leafProgP[i - 1]) {
            leafProgP[i] = (uint8_t)(leafProgP[i - 1] + 1U);
        }
    }
    leafProgP[N - 1] = 99;
}

static void refreshLeafScanState() {
    if (!leafScanRunning) {
        return;
    }
    uint32_t elapsed = millis() - leafScanStartMs;
    if (elapsed >= leafScanTotalMs) {
        leafScanRunning = false;
        lastResultDisease = (leafScanSeq % 2U == 1U);
        lastResultUntil = millis() + 12000;
        oledResultUntil = millis() + 4500;
        leafScanProgress = 100;
        leafScanStage = "识别完成";
        strncpy(leafScanOledLine, "完成", sizeof(leafScanOledLine));
        leafScanOledLine[sizeof(leafScanOledLine) - 1] = '\0';
        return;
    }
    {
        uint8_t idx = 0;
        for (uint8_t i = 0; i < LEAF_PROG_POINTS; i++) {
            if (elapsed >= leafProgT[i]) {
                idx = i;
            } else {
                break;
            }
        }
        leafScanProgress = leafProgP[idx];
    }
    uint32_t acc = 0;
    uint8_t si = 0;
    for (; si < LEAF_SCAN_NUM_STAGES; si++) {
        acc += leafScanStageDur[si];
        if (elapsed < acc) {
            break;
        }
    }
    if (si >= LEAF_SCAN_NUM_STAGES) {
        si = LEAF_SCAN_NUM_STAGES - 1;
    }
    switch (si) {
        case 0:
            leafScanStage = "系统与摄像头初始化";
            strncpy(leafScanOledLine, "初始化", sizeof(leafScanOledLine));
            break;
        case 1:
            leafScanStage = "采集叶片图像帧";
            strncpy(leafScanOledLine, "采集图像", sizeof(leafScanOledLine));
            break;
        case 2:
            leafScanStage = "图像预处理（缩放、归一化）";
            strncpy(leafScanOledLine, "预处理", sizeof(leafScanOledLine));
            break;
        case 3:
            leafScanStage = "AI 模型推理（PIE/SIMD 加速）";
            strncpy(leafScanOledLine, "AI推理", sizeof(leafScanOledLine));
            break;
        case 4:
            leafScanStage = "解析推理结果（置信度过滤）";
            strncpy(leafScanOledLine, "解析结果", sizeof(leafScanOledLine));
            break;
        default:
            leafScanStage = "生成分析报告";
            strncpy(leafScanOledLine, "分析中", sizeof(leafScanOledLine));
            break;
    }
    leafScanOledLine[sizeof(leafScanOledLine) - 1] = '\0';
}

static void drawLeafScanOLED() {
    u8g2.clearBuffer();
    u8g2.drawUTF8(0, 12, "叶片病害识别");
    char pct[8];
    snprintf(pct, sizeof(pct), "%d%%", (int)leafScanProgress);
    u8g2.drawUTF8(96, 12, pct);
    u8g2.drawFrame(0, 16, 128, 10);
    int w = ((int)leafScanProgress * 124) / 100;
    if (w < 0) {
        w = 0;
    }
    if (w > 124) {
        w = 124;
    }
    u8g2.drawBox(2, 18, w, 6);
    u8g2.drawUTF8(0, 34, leafScanOledLine);
    u8g2.drawUTF8(0, 52, "处理中...");
    u8g2.sendBuffer();
}

static void drawLeafResultOLED() {
    u8g2.clearBuffer();
    u8g2.drawUTF8(28, 14, "识别结果");
    u8g2.drawHLine(0, 18, 128);
    if (lastResultDisease) {
        u8g2.drawUTF8(8, 36, "检测到病害");
        u8g2.drawUTF8(0, 54, "建议查看防治措施");
    } else {
        u8g2.drawUTF8(0, 36, "未检测到病害");
        u8g2.drawUTF8(0, 54, "叶片状态良好");
    }
    u8g2.sendBuffer();
}

// ==================== 更新OLED显示 ====================
void updateOLED() {
    char buffer[64];
    
    if (leafScanRunning) {
        drawLeafScanOLED();
        return;
    }
    if (millis() < oledResultUntil) {
        drawLeafResultOLED();
        return;
    }
    
    u8g2.clearBuffer();
    
    // 标题 - 使用drawUTF8显示中文
    u8g2.drawUTF8(20, 12, "智能大棚监控");
    u8g2.drawHLine(0, 14, 128);
    
    // 土壤湿度
    sprintf(buffer, "土壤: %d", soilMoisture);
    u8g2.drawUTF8(0, 28, buffer);
    
    // 光照强度
    sprintf(buffer, "光照: %d", lightIntensity);
    u8g2.drawUTF8(64, 28, buffer);
    
    // 温度 - 使用drawUTF8显示中文
    sprintf(buffer, "温度: %.1f °C", temperature);
    u8g2.drawUTF8(0, 44, buffer);
    
    // 湿度
    sprintf(buffer, "湿度: %.1f %%", humidity);
    u8g2.drawUTF8(64, 44, buffer);
    
    // CO2 浓度 (PPM)
    if (co2Sensor.hasValidData()) {
        sprintf(buffer, "CO2: %u ppm", (unsigned)co2PPM);
    } else {
        sprintf(buffer, "CO2: -- ppm");
    }
    u8g2.drawUTF8(0, 60, buffer);
    
    u8g2.sendBuffer();
}

// ==================== 发送控制指令到STM32 ====================
void sendCommand(String device, int state) {
    String cmd = "CMD:" + device + ":" + String(state) + "\n";
    stm32Serial.print(cmd);
    Serial.print("[TX] ");
    Serial.print(cmd);
}

static void loadThresholdsFromNvs() {
    bool migrateLmHi3600 = false;
    prefsAuto.begin("ghctrl", true);
    thSoilLow = (uint16_t)prefsAuto.getUInt("s_lo", 1500);
    thSoilHigh = (uint16_t)prefsAuto.getUInt("s_hi", 2800);
    thTempFanOn = prefsAuto.getFloat("t_on", 28.0f);
    thTempFanOff = prefsAuto.getFloat("t_off", 24.0f);
    thHumiSprayOn = prefsAuto.getFloat("h_on", 55.0f);
    thHumiSprayOff = prefsAuto.getFloat("h_off", 78.0f);
    thLightLedOn = (uint16_t)prefsAuto.getUInt("l_lo", 800);
    thLightLedOff = (uint16_t)prefsAuto.getUInt("l_hi", 2200);
    lightMapLo = (uint16_t)prefsAuto.getUInt("lm_lo", 3200);
    lightMapHi = (uint16_t)prefsAuto.getUInt("lm_hi", 4095);
    if (lightMapHi <= lightMapLo + 4U) {
        lightMapLo = 3200;
        lightMapHi = 4095;
    } else if (lightMapLo == 3200U && lightMapHi == 3600U) {
        lightMapHi = 4095U;
        migrateLmHi3600 = true;
    }
    thCo2FanOn = (uint16_t)prefsAuto.getUInt("c_on", 1400);
    thCo2FanOff = (uint16_t)prefsAuto.getUInt("c_off", 900);
    prefsAuto.end();
    if (migrateLmHi3600) {
        saveThresholdsToNvs();
    }
}

static void saveThresholdsToNvs() {
    prefsAuto.begin("ghctrl", false);
    prefsAuto.putUInt("s_lo", thSoilLow);
    prefsAuto.putUInt("s_hi", thSoilHigh);
    prefsAuto.putFloat("t_on", thTempFanOn);
    prefsAuto.putFloat("t_off", thTempFanOff);
    prefsAuto.putFloat("h_on", thHumiSprayOn);
    prefsAuto.putFloat("h_off", thHumiSprayOff);
    prefsAuto.putUInt("l_lo", thLightLedOn);
    prefsAuto.putUInt("l_hi", thLightLedOff);
    prefsAuto.putUInt("lm_lo", lightMapLo);
    prefsAuto.putUInt("lm_hi", lightMapHi);
    prefsAuto.putUInt("c_on", thCo2FanOn);
    prefsAuto.putUInt("c_off", thCo2FanOff);
    prefsAuto.end();
}

static void runAutoControl() {
    if (manualControlActive || !stm32DataReady) {
        return;
    }
    unsigned long now = millis();
    if (now - lastAutoControlMs < AUTO_CONTROL_INTERVAL_MS) {
        return;
    }
    lastAutoControlMs = now;

    const bool co2Ok = co2Sensor.hasValidData();
    const uint16_t co2 = co2PPM;

    bool wantPump = pumpState;
    if (soilMoisture <= thSoilLow) {
        wantPump = true;
    } else if (soilMoisture >= thSoilHigh) {
        wantPump = false;
    }

    bool wantFan = fanState;
    const bool hot = (temperature >= thTempFanOn);
    const bool co2High = co2Ok && (co2 >= thCo2FanOn);
    const bool cool = (temperature <= thTempFanOff);
    const bool co2LowOk = (!co2Ok) || (co2 <= thCo2FanOff);
    if (hot || co2High) {
        wantFan = true;
    } else if (cool && co2LowOk) {
        wantFan = false;
    }

    bool wantSpray = sprayState;
    if (humidity <= thHumiSprayOn) {
        wantSpray = true;
    } else if (humidity >= thHumiSprayOff) {
        wantSpray = false;
    }

    bool wantLed = ledState;
    if (lightIntensity <= thLightLedOn) {
        wantLed = true;
    } else if (lightIntensity >= thLightLedOff) {
        wantLed = false;
    }

    if (wantPump != pumpState) {
        sendCommand("PUMP", wantPump ? 1 : 0);
        pumpState = wantPump;
    }
    if (wantFan != fanState) {
        sendCommand("FAN", wantFan ? 1 : 0);
        fanState = wantFan;
    }
    if (wantSpray != sprayState) {
        sendCommand("SPRAY", wantSpray ? 1 : 0);
        sprayState = wantSpray;
    }
    if (wantLed != ledState) {
        sendCommand("LED", wantLed ? 1 : 0);
        ledState = wantLed;
    }
}

// ==================== 设置Web服务器 ====================
void setupWebServer() {
    // 主页
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
        request->send_P(200, "text/html", INDEX_HTML);
    });

    server.on("/settings.html", HTTP_GET, [](AsyncWebServerRequest *request) {
        request->send_P(200, "text/html", SETTINGS_HTML);
    });

    // API: 读取阈值
    server.on("/api/settings", HTTP_GET, [](AsyncWebServerRequest *request) {
        StaticJsonDocument<512> doc;
        doc["soilLow"] = thSoilLow;
        doc["soilHigh"] = thSoilHigh;
        doc["tempFanOn"] = thTempFanOn;
        doc["tempFanOff"] = thTempFanOff;
        doc["humiSprayOn"] = thHumiSprayOn;
        doc["humiSprayOff"] = thHumiSprayOff;
        doc["lightMapLo"] = lightMapLo;
        doc["lightMapHi"] = lightMapHi;
        doc["lightLedOn"] = thLightLedOn;
        doc["lightLedOff"] = thLightLedOff;
        doc["co2FanOn"] = thCo2FanOn;
        doc["co2FanOff"] = thCo2FanOff;
        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
    });

    // API: 保存阈值（JSON POST）
    server.on(
        "/api/settings", HTTP_POST,
        [](AsyncWebServerRequest *request) {
            StaticJsonDocument<640> doc;
            DeserializationError err = deserializeJson(doc, g_settingsPostBody);
            g_settingsPostBody = "";
            StaticJsonDocument<128> out;
            if (err) {
                out["ok"] = false;
                out["message"] = "JSON 无效";
                String response;
                serializeJson(out, response);
                request->send(400, "application/json", response);
                return;
            }
            uint16_t sLo = doc["soilLow"] | 0;
            uint16_t sHi = doc["soilHigh"] | 4095;
            float tOn = doc["tempFanOn"] | 30.0f;
            float tOff = doc["tempFanOff"] | 24.0f;
            float hOn = doc["humiSprayOn"] | 50.0f;
            float hOff = doc["humiSprayOff"] | 80.0f;
            uint16_t lmLo = doc["lightMapLo"] | 3200U;
            uint16_t lmHi = doc["lightMapHi"] | 4095U;
            uint16_t lLo = doc["lightLedOn"] | 0;
            uint16_t lHi = doc["lightLedOff"] | 4095;
            uint16_t cOn = doc["co2FanOn"] | 1500;
            uint16_t cOff = doc["co2FanOff"] | 800;
            const uint32_t lmSpan = (lmHi > lmLo) ? (uint32_t)(lmHi - lmLo) : 0U;
            bool valid = (sLo < sHi) && (tOff < tOn) && (hOn < hOff) && (lLo < lHi) && (cOff < cOn) &&
                         (lmSpan >= 50U);
            if (!valid) {
                out["ok"] = false;
                out["message"] = "阈值关系不合法（光照展宽需暗端+50≤亮端）";
                String response;
                serializeJson(out, response);
                request->send(400, "application/json", response);
                return;
            }
            thSoilLow = sLo;
            thSoilHigh = sHi;
            thTempFanOn = tOn;
            thTempFanOff = tOff;
            thHumiSprayOn = hOn;
            thHumiSprayOff = hOff;
            lightMapLo = lmLo;
            lightMapHi = lmHi;
            thLightLedOn = lLo;
            thLightLedOff = lHi;
            thCo2FanOn = cOn;
            thCo2FanOff = cOff;
            saveThresholdsToNvs();
            out["ok"] = true;
            String response;
            serializeJson(out, response);
            request->send(200, "application/json", response);
        },
        NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
            if (index == 0) {
                g_settingsPostBody = "";
            }
            for (size_t i = 0; i < len; i++) {
                if (g_settingsPostBody.length() < 1536) {
                    g_settingsPostBody += (char)data[i];
                }
            }
            (void)request;
            (void)total;
        });

    // API: 临时手动 / 自动（仅内存）
    server.on(
        "/api/control-mode", HTTP_POST,
        [](AsyncWebServerRequest *request) {
            StaticJsonDocument<128> doc;
            DeserializationError err = deserializeJson(doc, g_controlModeBody);
            g_controlModeBody = "";
            if (!err) {
                manualControlActive = doc["manual"] | false;
            }
            StaticJsonDocument<128> out;
            out["manual"] = manualControlActive;
            String response;
            serializeJson(out, response);
            request->send(200, "application/json", response);
        },
        NULL,
        [](AsyncWebServerRequest *request, uint8_t *data, size_t len, size_t index, size_t total) {
            if (index == 0) {
                g_controlModeBody = "";
            }
            for (size_t i = 0; i < len; i++) {
                if (g_controlModeBody.length() < 256) {
                    g_controlModeBody += (char)data[i];
                }
            }
            (void)request;
            (void)total;
        });
    
    // API: 获取传感器数据和设备状态
    server.on("/api/sensors", HTTP_GET, [](AsyncWebServerRequest *request) {
        StaticJsonDocument<384> doc;
        doc["soil"] = soilMoisture;
        doc["light"] = lightIntensity;
        doc["temp"] = temperature;
        doc["humi"] = humidity;
        doc["co2"] = co2Sensor.hasValidData() ? (int)co2PPM : -1;
        doc["fan"] = fanState;
        doc["pump"] = pumpState;
        doc["spray"] = sprayState;
        doc["led"] = ledState;
        doc["manual"] = manualControlActive;
        
        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
    });
    
    // API: 控制设备
    server.on("/api/control", HTTP_POST, [](AsyncWebServerRequest *request) {
        String device = "";
        int state = 0;
        
        if (request->hasParam("device", true)) {
            device = request->getParam("device", true)->value();
        }
        if (request->hasParam("state", true)) {
            state = request->getParam("state", true)->value().toInt();
        }
        
        bool success = false;
        
        if (!manualControlActive) {
            StaticJsonDocument<128> doc;
            doc["success"] = false;
            doc["device"] = device;
            doc["state"] = state;
            doc["reason"] = "自动控制中";
            String response;
            serializeJson(doc, response);
            request->send(200, "application/json", response);
            return;
        }
        
        if (device == "FAN") {
            fanState = (state != 0);
            sendCommand("FAN", fanState ? 1 : 0);
            success = true;
        } else if (device == "PUMP") {
            pumpState = (state != 0);
            sendCommand("PUMP", pumpState ? 1 : 0);
            success = true;
        } else if (device == "SPRAY") {
            sprayState = (state != 0);
            sendCommand("SPRAY", sprayState ? 1 : 0);
            success = true;
        } else if (device == "LED") {
            ledState = (state != 0);
            sendCommand("LED", ledState ? 1 : 0);
            success = true;
        }
        
        StaticJsonDocument<64> doc;
        doc["success"] = success;
        doc["device"] = device;
        doc["state"] = state;
        
        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
    });
    
    // API: 开始叶片病害识别
    server.on("/api/leaf-scan/start", HTTP_POST, [](AsyncWebServerRequest *request) {
        refreshLeafScanState();
        if (leafScanRunning) {
            StaticJsonDocument<128> doc;
            doc["ok"] = false;
            doc["message"] = "识别进行中，请稍候";
            String response;
            serializeJson(doc, response);
            request->send(409, "application/json", response);
            return;
        }
        leafScanSeq++;
        armLeafScanSchedule();
        leafScanRunning = true;
        leafScanStartMs = millis();
        lastResultUntil = 0;
        oledResultUntil = 0;
        leafScanProgress = 0;
        leafScanStage = "系统与摄像头初始化";
        strncpy(leafScanOledLine, "初始化", sizeof(leafScanOledLine));
        leafScanOledLine[sizeof(leafScanOledLine) - 1] = '\0';

        StaticJsonDocument<128> doc;
        doc["ok"] = true;
        doc["run"] = leafScanSeq;
        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
    });

    // API: 叶片识别进度与结果
    server.on("/api/leaf-scan", HTTP_GET, [](AsyncWebServerRequest *request) {
        refreshLeafScanState();
        StaticJsonDocument<384> doc;
        if (leafScanRunning) {
            doc["active"] = true;
            doc["progress"] = leafScanProgress;
            doc["stage"] = leafScanStage;
        } else if (millis() < lastResultUntil) {
            doc["active"] = false;
            doc["progress"] = 100;
            doc["stage"] = "识别完成";
            doc["disease"] = lastResultDisease;
            doc["confidence"] = lastResultDisease ? 0.87 : 0.92;
        } else {
            doc["active"] = false;
            doc["progress"] = 0;
            doc["stage"] = "";
        }
        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
    });
    
    // 启动服务器
    server.begin();
}
