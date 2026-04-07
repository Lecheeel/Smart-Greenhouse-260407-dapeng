/**
 * JW01-CO2-V2.2 二氧化碳传感器模块 - 实现
 */

 #include "co2_sensor.h"

 // 使用 UART2 与 CO2 模块通信
 static HardwareSerial co2Serial(2);
 
 bool CO2Sensor::begin(int uartNum, int rxPin, int txPin) {
     (void)uartNum; // 固定使用已声明的 co2Serial(UART2)
     co2Serial.begin(9600, SERIAL_8N1, rxPin, txPin);
     serial_ = &co2Serial;
     idx_ = 0;
     ppm_ = CO2_INVALID_PPM;
     full_scale_ = 0;
     has_valid_ = false;
     return true;
 }
 
void CO2Sensor::update() {
    if (!serial_) return;

    while (serial_->available()) {
        uint8_t b = serial_->read();

        if (idx_ == 0) {
            if (b == CO2_MODULE_ADDR) {
                buf_[idx_++] = b;
            }
            continue;
        }

        buf_[idx_++] = b;
        if (idx_ >= CO2_FRAME_LEN) {
            idx_ = 0;
            if (parseFrame()) {
                ppm_ = (uint16_t)buf_[1] * 256u + (uint16_t)buf_[2];
                full_scale_ = (uint16_t)buf_[3] * 256u + (uint16_t)buf_[4];
                has_valid_ = true;
            }
        }
    }
}
bool CO2Sensor::parseFrame() {
    uint8_t sum = 0;
    for (int i = 0; i < CO2_FRAME_LEN - 1; i++) {
        sum += buf_[i];
    }
    return (sum & 0xFF) == buf_[CO2_FRAME_LEN - 1];
}
