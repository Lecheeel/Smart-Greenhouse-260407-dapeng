/**
 * JW01-CO2-V2.2 二氧化碳传感器模块
 *
 * 通讯: UART 9600 8N1
 * 数据帧: 6 字节 [地址0x2C, CO2高, CO2低, 满量程高, 满量程低, 校验和]
 * CO2(PPM) = B2*256 + B3, 校验和 = (B1+B2+B3+B4+B5) & 0xFF
 */

#ifndef CO2_SENSOR_H
#define CO2_SENSOR_H

#include <Arduino.h>

// 帧长与协议常量
#define CO2_FRAME_LEN      6
#define CO2_MODULE_ADDR    0x2C

// 无效/未就绪时的返回值
#define CO2_INVALID_PPM    0xFFFF

/**
 * CO2 传感器驱动类
 * 使用 ESP32 硬件串口读取 JW01-CO2 模块的 6 字节数据帧并解析 PPM
 */
class CO2Sensor {
public:
    /**
     * 初始化传感器
     * @param uartNum  硬件串口编号 (如 2 表示 UART2)
     * @param rxPin    ESP32 RX 引脚 (接传感器 B/TX)
     * @param txPin    ESP32 TX 引脚 (接传感器 A/RX)
     * @return true 成功
     */
    bool begin(int uartNum, int rxPin, int txPin);

    /**
     * 在 loop 中调用，处理串口数据并更新内部 PPM
     * 应尽量频繁调用以保证不丢帧
     */
    void update();

    /**
     * 获取最近一次有效 CO2 浓度 (PPM)
     * @return 350~2000 为有效范围，CO2_INVALID_PPM 表示尚未收到有效数据
     */
    uint16_t getPPM() const { return ppm_; }

    /**
     * 是否已至少收到过一帧有效数据
     */
    bool hasValidData() const { return has_valid_; }

    /**
     * 获取最后一次原始帧的满量程 (B4*256+B5)，可选用于调试
     */
    uint16_t getFullScale() const { return full_scale_; }

private:
    bool parseFrame();
    HardwareSerial* serial_ = nullptr;
    uint8_t buf_[CO2_FRAME_LEN];
    uint8_t idx_ = 0;
    uint16_t ppm_ = CO2_INVALID_PPM;
    uint16_t full_scale_ = 0;
    bool has_valid_ = false;
};

#endif // CO2_SENSOR_H
