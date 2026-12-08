#pragma once
#ifdef ARDUINO
#include <Arduino.h>
#else
#include <cstddef>
#include <cstdint>
#endif

// TouchWorld 双向定长二进制协议 (兼容 2x3 六路黄金阵列与 3x3 九路完整阵列)
static constexpr uint16_t TW_DOWNLINK_MAGIC = 0xAA55;
static constexpr uint16_t TW_UPLINK_MAGIC   = 0x55AA;
static constexpr uint32_t TW_WATCHDOG_MS    = 300;   // 300ms 断连失效安全阈值

enum TwMode : uint8_t {
    TW_MODE_CRUISE       = 0,  // 默认静默虚拟盲道巡航
    TW_MODE_PROBE        = 1,  // 停步平举主动摸地形
    TW_MODE_VOICE_MAGNET = 2,  // 十字极简语音问答 + 微目标触觉磁吸
    TW_MODE_RETURN       = 3,  // 双击空间面包屑原路返航
    TW_MODE_CALIB        = 4   // 30秒自适应皮肤阈值校准
};

enum TwButtonEvent : uint8_t {
    TW_BTN_NONE          = 0,
    TW_BTN_SINGLE_CLICK  = 1,  // 单击：开机航向零位校准 / 确认
    TW_BTN_DOUBLE_CLICK  = 2,  // 双击：切换空间面包屑一键返航
    TW_BTN_LONG_PRESS    = 3,  // 长按按下：启动近场语音采集
    TW_BTN_LONG_RELEASE  = 4   // 长按松开：结束语音采集并触发 VLM 推理
};

#pragma pack(push, 1)
// Host -> Glove 下行触觉控制帧 (固定 20 Bytes, 50Hz)
struct TwDownlinkFrame {
    uint16_t magic;            // 0xAA55 (Little-Endian)
    uint8_t  seq;              // 递增序列号 0..255
    uint8_t  mode;             // TwMode
    uint8_t  rtp_amp[9];       // 9槽位无符号 RTP 幅值 (0..127); 2x3阵列使用 [0..2]远排 + [6..8]近排
    uint8_t  tremor_mask;      // bit0..2 标记左/中/右列是否处于 9Hz TrustGuard 盲区微颤态
    uint8_t  pulse_flags;      // 辅助节律标记
    uint8_t  reserved_flag;    // 扩展标志
    uint8_t  reserved[3];      // 对齐预留
    uint8_t  crc8;             // CRC-8 (poly 0x07) 覆盖前 19 字节
};

// Glove -> Host 上行姿态与遥测帧 (固定 24 Bytes, 100Hz)
struct TwUplinkFrame {
    uint16_t magic;            // 0x55AA (Little-Endian)
    uint8_t  seq;              // 递增序列号
    uint8_t  btn_event;        // TwButtonEvent
    float    qw;               // BNO085 AR/VR Stabilized 四元数 W
    float    qx;               // 四元数 X
    float    qy;               // 四元数 Y
    float    qz;               // 四元数 Z
    uint16_t vbat_mv;          // 锂电池实时电压 (mV)
    uint8_t  imu_accuracy;     // BNO085 校准精度等级 (0..3)
    uint8_t  crc8;             // CRC-8 (poly 0x07) 覆盖前 23 字节
};
#pragma pack(pop)

static_assert(sizeof(TwDownlinkFrame) == 20, "TwDownlinkFrame must be 20 bytes");
static_assert(sizeof(TwUplinkFrame) == 24, "TwUplinkFrame must be 24 bytes");

inline uint8_t tw_crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; ++b) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

inline bool tw_is_newer_seq(uint8_t incoming, uint8_t last_seq, bool initialized) {
    if (!initialized) return true;
    uint8_t diff = (uint8_t)(incoming - last_seq);
    return (diff > 0) && (diff < 192);
}
