# 智能大棚控制系统（Smart Greenhouse）

基于 **STM32F103** 与 **ESP32-S3** 双 MCU 的温室环境监测与执行机构控制项目。STM32 负责模拟量采集、温湿度与继电器驱动；ESP32 负责 Wi‑Fi 人机界面、二氧化碳浓度读取、光照数据处理与自动控制策略，并通过 UART 与 STM32 协同工作。

仓库内另含单机演示固件 **`dapenglocal`**（仅 STM32 + OLED，不接 ESP32）。

---

## 目录结构

| 路径 | 说明 |
|------|------|
| `dp_stm32/` | STM32F103C8：传感器与执行端，PlatformIO + ST-Link |
| `dp_esp32/` | ESP32-S3：网关、网页、OLED、CO₂、NVS 阈值 |
| `dapenglocal/` | STM32 单机版：本地 OLED、补光/浇水逻辑、USB CDC |
| `硬件接口与原理说明.tex` | 硬件接口与原理说明（XeLaTeX） |
| `答辩手册.tex` | 答辩相关材料 |
| `SCH_Schematic1_2026-03-27.pdf` | 原理图 |

---

## 系统硬件结构

双板通过 **UART** 交叉连接（TX↔RX），**必须共地**。ESP32 额外连接 OLED（I2C）与 JW01 CO₂ 模块（独立 UART）。

```mermaid
flowchart TB
    subgraph STM32["STM32F103C8（dp_stm32）"]
        ADC1["土壤湿度 PA0\nADC"]
        ADC2["光照 PA1\nADC"]
        DHT["DHT11 PB10"]
        U2["USART2\nPA2 TX / PA3 RX"]
        R1["继电器 PB12\n风扇"]
        R2["继电器 PB13\n水泵"]
        R3["继电器 PB14\n喷雾"]
        LED["补光 PC13"]
    end

    subgraph ESP32["ESP32-S3（dp_esp32）"]
        U1["UART1\nGPIO17 TX / GPIO18 RX"]
        CO2["JW01 CO₂\nUART2 GPIO47/46\n9600 8N1"]
        OLED["SSD1306 OLED\n软件 I2C GPIO8/9"]
        RF["Wi‑Fi AP\nSmartGreenhouse"]
        WEB["HTTP :80\nAsyncWebServer"]
    end

    Phone["手机/笔记本\n浏览器"]

    U2 <-->|115200 8N1\nJSON 上行 / CMD 下行| U1
    CO2 --> ESP32
    OLED --> ESP32
    RF <--> Phone
    WEB <--> Phone
```

### 引脚速查

| 功能 | STM32（`dp_stm32`） | ESP32-S3（`dp_esp32`） |
|------|---------------------|------------------------|
| 互连串口 | `Serial2`：PA2=TX → ESP32 RX18；PA3=RX ← ESP32 TX17 | GPIO18=RX，GPIO17=TX |
| 土壤 / 光照 | PA0、PA1 模拟输入 | — |
| 温湿度 | PB10 DHT11 | — |
| CO₂ | — | GPIO46 RX、GPIO47 TX（JW01） |
| 显示 | — | GPIO8 SDA、GPIO9 SCL（软件 I2C） |
| 执行 | PB12/13/14 继电器高电平触发；PC13 补光 | 控制经串口下发 |

> **`dapenglocal`** 使用不同布线（如 PB8/PB9 I2C、PB11 继电器低电平有效等），与联机方案不混用同一套接线表。

---

## 数据流向

整体数据流：**传感器 → STM32 采样 → JSON 经 UART 至 ESP32 → 展宽/合并 CO₂ → OLED 与网页展示；控制决策在 ESP32 → `CMD:` 文本经 UART 至 STM32 → GPIO 驱动继电器与补光灯**。

```mermaid
flowchart LR
    subgraph Sense["采集"]
        S1[土壤 ADC]
        S2[光照 ADC]
        S3[DHT11]
    end

    subgraph MCU1["STM32"]
        J[JSON 一行 +\n]
        G[GPIO 继电器/补光]
    end

    subgraph MCU2["ESP32"]
        Map[光照反相 +\n区间映射 0–4095]
        Merge[合并 CO₂]
        UI[OLED + Web]
        Auto[自动控制\nrunAutoControl]
        NVS[(NVS ghctrl)]
    end

    S1 --> MCU1
    S2 --> MCU1
    S3 --> MCU1
    J -->|UART↑| Map
    Map --> Merge
    Merge --> UI
    NVS <--> Auto
    UI --> Auto
    Auto -->|UART↓ CMD:| G
```

### 光照在 ESP32 上的含义

- STM32 上报的 `light` 为 **12 位 ADC 原值（0–4095）**。
- ESP32 固件内先做 **反相** `inv = 4095 - raw`，再按 NVS 中的 **`lightMapLo` / `lightMapHi`** 将 `inv` 线性映射到 **0–4095**，得到「越大表示越亮」的 `lightIntensity`，用于界面与补光灯阈值。详见 `dp_esp32/src/main.cpp` 中映射逻辑与注释。

---

## 通信协议

### STM32 → ESP32（上行）

- **物理**：115200，8N1，一行 JSON + 换行 `\n` 结束。
- **字段示例**：

```json
{"soil":1234,"light":2345,"temp":25.5,"humi":65.0,"fan":0,"pump":0,"spray":0,"led":0}
```

| 字段 | 含义 |
|------|------|
| `soil`, `light` | 土壤 / 光照 ADC（`light` 在 ESP32 侧会再映射） |
| `temp`, `humi` | 温度（℃）、湿度（%） |
| `fan`, `pump`, `spray`, `led` | 当前四路状态（0/1） |

### ESP32 → STM32（下行）

- **格式**：`CMD:<设备>:<状态>\n`，状态非 0 为开启。
- **设备**：`FAN`、`PUMP`、`SPRAY`、`LED`。
- **示例**：`CMD:FAN:1\n` 打开风扇。

### CO₂（仅 ESP32）

- JW01 模块：**9600 8N1**，6 字节帧解析为 PPM（实现见 `dp_esp32/src/co2_sensor.cpp`）。

---

## 软件流程概览

### ESP32 主流程（概念）

```mermaid
flowchart TD
    A[上电 setup] --> B[UART1 / CO₂ / OLED / NVS]
    B --> C[WiFi.softAP\nSSID SmartGreenhouse]
    C --> D[HTTP 服务启动]
    D --> E[loop: 读串口 JSON\n更新传感器状态]
    E --> F[CO₂ update]
    F --> G[OLED 刷新]
    G --> H[runAutoControl\n约每 2.5s]
    H --> E
```

### 自动控制逻辑（简化）

前提：**非手动模式**、**已收到过 STM32 数据**（`stm32DataReady`）。周期约 **2500 ms**。滞回关系以源码为准。

```mermaid
flowchart TD
    M{手动模式?} -->|是| X[跳过自动]
    M -->|否| P[水泵: 土壤 ≤ 低阈值开\n≥ 高阈值关]
    P --> F[风扇: 温度高或 CO₂高则开\n温度低且 CO₂低则关]
    F --> S[喷雾: 湿度低开高关]
    S --> L[补光: 展宽光照低开高关]
    L --> C[状态变化则 sendCommand]
```

### NVS 持久化（命名空间 `ghctrl`）

阈值保存在 Flash，断电不丢失。主要键：`s_lo`/`s_hi` 土壤，`t_on`/`t_off` 风扇温度，`h_on`/`h_off` 喷雾湿度，`l_lo`/`l_hi` 补光（针对展宽后光照），`lm_lo`/`lm_hi` 光照映射区间，`c_on`/`c_off` CO₂ 参与风扇。

**临时手动模式**（`/api/control-mode`）仅保存在内存，**重启后恢复自动控制**。

---

## HTTP API（ESP32）

| 方法 | 路径 | 说明 |
|------|------|------|
| GET | `/` | 监控主页（内嵌 HTML） |
| GET | `/settings.html` | 阈值设置页 |
| GET | `/api/settings` | 读取当前阈值 JSON |
| POST | `/api/settings` | 保存阈值（JSON body，校验通过后写 NVS） |
| POST | `/api/control-mode` | `{"manual": true/false}` 切换手动/自动 |
| GET | `/api/sensors` | 传感器与设备状态；CO₂ 无效时为 `-1` |
| POST | `/api/control` | 表单 `device`、`state`；**仅手动模式下**下发 `CMD` |
| POST | `/api/leaf-scan/start` | 启动「叶片病害识别」流程 |
| GET | `/api/leaf-scan` | 查询进度与模拟结果 |

---

## 编译与烧录

### 环境

- [PlatformIO](https://platformio.org/)（VS Code 插件或 CLI）

### STM32（`dp_stm32`）

```bash
cd dp_stm32
pio run -t upload
```

- 默认 `upload_protocol = stlink`，请连接 ST-Link。

### ESP32-S3（`dp_esp32`）

```bash
cd dp_esp32
pio run -t upload
pio device monitor
```

- 监视波特率：115200（`platformio.ini` 中 `monitor_speed`）。

### 使用方式

1. 烧录 `dp_stm32` 与 `dp_esp32`，按上文连接 UART 与共地。
2. 手机或电脑连接 Wi‑Fi：**SSID `SmartGreenhouse`**，密码 **`12345678`**（定义于 `dp_esp32/src/main.cpp`，可按需修改后重新编译）。
3. 浏览器访问 ESP32 AP 网关地址（通常为 `192.168.4.1`，以串口打印或手机网络详情为准）。

---

## 演示功能说明：叶片病害识别

网页与 OLED 上的「叶片病害识别」为 **固件内模拟流程**（多阶段文案与随机化进度/结果），**不包含真实摄像头采集或云端推理**。用于界面与答辩演示；若需真实 AI 识别，需在硬件与算法上另行扩展。

---

## 相关文档

- 更细的接口与原理叙述见仓库根目录 **`硬件接口与原理说明.tex`**（可用 XeLaTeX 编译）。
- 原理图：**`SCH_Schematic1_2026-03-27.pdf`**。

---

## 许可证与声明

本项目为毕业设计相关代码与文档；第三方库遵循其各自许可证（见各 `platformio.ini` 中 `lib_deps`）。
