#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>

static constexpr uint8_t PCA9548A_ADDR = 0x70;
static constexpr uint8_t DRV2605L_ADDR = 0x5A;

// DRV2605L 关键寄存器定义
static constexpr uint8_t DRV_REG_STATUS       = 0x00;
static constexpr uint8_t DRV_REG_MODE         = 0x01;
static constexpr uint8_t DRV_REG_RTPIN        = 0x02;
static constexpr uint8_t DRV_REG_FEEDBACK     = 0x1A;
static constexpr uint8_t DRV_REG_CONTROL1     = 0x1B;
static constexpr uint8_t DRV_REG_CONTROL2     = 0x1C;
static constexpr uint8_t DRV_REG_CONTROL3     = 0x1D;
static constexpr uint8_t DRV_REG_RATEDV       = 0x16;
static constexpr uint8_t DRV_REG_CLAMPV       = 0x17;
static constexpr uint8_t DRV_REG_AUTOCALCOMP  = 0x18;
static constexpr uint8_t DRV_REG_AUTOCALBEMF  = 0x19;
static constexpr uint8_t DRV_REG_GO           = 0x0C;

inline bool pca_select_channel(TwoWire& bus, uint8_t ch) {
    if (ch > 7) return false;
    bus.beginTransmission(PCA9548A_ADDR);
    bus.write(1 << ch);
    return bus.endTransmission() == 0;
}

inline bool drv_probe(TwoWire& bus) {
    bus.beginTransmission(DRV2605L_ADDR);
    return bus.endTransmission() == 0;
}

inline void drv_write_reg(TwoWire& bus, uint8_t reg, uint8_t val) {
    bus.beginTransmission(DRV2605L_ADDR);
    bus.write(reg);
    bus.write(val);
    bus.endTransmission();
}

inline uint8_t drv_read_reg(TwoWire& bus, uint8_t reg) {
    bus.beginTransmission(DRV2605L_ADDR);
    bus.write(reg);
    bus.endTransmission(false);
    bus.requestFrom(DRV2605L_ADDR, (uint8_t)1);
    return bus.available() ? bus.read() : 0xFF;
}

// 对 1030 LRA (2.0V RMS, ~180Hz) 执行首次装机闭环自动谐振校准并存入 NVS
inline bool drv_init_and_calibrate_channel(
    TwoWire& bus,
    uint8_t mux_ch,
    Preferences& prefs,
    bool force_recal = false
) {
    if (!pca_select_channel(bus, mux_ch)) {
        return false;
    }
    delay(2);
    if (!drv_probe(bus)) {
        return false;
    }

    // 退出待机
    drv_write_reg(bus, DRV_REG_MODE, 0x00);
    delay(2);

    // 设置 N_ERM_LRA = 1 (bit7=1 选择 LRA 闭环模式), FB_BRAKE=2, LOOP_GAIN=2
    drv_write_reg(bus, DRV_REG_FEEDBACK, 0xB6);
    // 1030 扁平线性马达额定电压约 2.0V RMS -> 0x53, 过驱动钳位约 2.5V -> 0x89
    drv_write_reg(bus, DRV_REG_RATEDV, 0x53);
    drv_write_reg(bus, DRV_REG_CLAMPV, 0x89);
    // DRIVE_TIME 匹配 180Hz 谐振周期 (~2.7ms 半周期)
    drv_write_reg(bus, DRV_REG_CONTROL1, 0x93);

    char key_comp[12], key_bemf[12], key_fb[12];
    snprintf(key_comp, sizeof(key_comp), "c_comp_%u", mux_ch);
    snprintf(key_bemf, sizeof(key_bemf), "c_bemf_%u", mux_ch);
    snprintf(key_fb,   sizeof(key_fb),   "c_fb_%u",   mux_ch);

    if (!force_recal && prefs.isKey(key_comp)) {
        drv_write_reg(bus, DRV_REG_AUTOCALCOMP, prefs.getUChar(key_comp, 0x0C));
        drv_write_reg(bus, DRV_REG_AUTOCALBEMF, prefs.getUChar(key_bemf, 0x6E));
        drv_write_reg(bus, DRV_REG_FEEDBACK,    prefs.getUChar(key_fb,   0xB6));
    } else {
        // 进入 Auto-Calibration 模式 (MODE = 0x07)
        drv_write_reg(bus, DRV_REG_MODE, 0x07);
        drv_write_reg(bus, DRV_REG_GO, 0x01);
        uint32_t t0 = millis();
        while ((drv_read_reg(bus, DRV_REG_GO) & 0x01) && (millis() - t0 < 1200)) {
            delay(10);
        }
        uint8_t status = drv_read_reg(bus, DRV_REG_STATUS);
        if ((status & 0x08) == 0) {  // DIAG_RESULT == 0 表示自动校准成功
            prefs.putUChar(key_comp, drv_read_reg(bus, DRV_REG_AUTOCALCOMP));
            prefs.putUChar(key_bemf, drv_read_reg(bus, DRV_REG_AUTOCALBEMF));
            prefs.putUChar(key_fb,   drv_read_reg(bus, DRV_REG_FEEDBACK));
        }
    }

    // 配置 CONTROL3: DATA_FORMAT_RTP = 1 (bit3=1 无符号单向 0x00..0xFF = 0..100%)
    // LRA_OPEN_LOOP = 0 (bit0=0 启用 LRA 闭环自动谐振追踪)
    uint8_t ctrl3 = drv_read_reg(bus, DRV_REG_CONTROL3);
    ctrl3 |= (1 << 3);   // DATA_FORMAT_RTP = Unsigned
    ctrl3 &= ~(1 << 0);  // LRA_OPEN_LOOP = 0
    drv_write_reg(bus, DRV_REG_CONTROL3, ctrl3);

    // 清零 RTP 寄存器并切换至 RTP 实时播放模式 (MODE = 0x05)
    drv_write_reg(bus, DRV_REG_RTPIN, 0x00);
    drv_write_reg(bus, DRV_REG_MODE, 0x05);
    return true;
}
