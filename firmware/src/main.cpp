#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <Preferences.h>
#include "SparkFun_BNO08x_Arduino_Library.h"
#include "protocol_crc8.h"
#include "lra_autocalib.h"

// ================= 硬件引脚分配 (严格避开 GPIO 0/3/45/46 Strapping 脚) =================
static constexpr int PIN_I2C0_SDA = 8;   // Wire:  专供 PCA9548A + 6x DRV2605L
static constexpr int PIN_I2C0_SCL = 9;
static constexpr int PIN_I2C1_SDA = 6;   // Wire1: 专供 GY-BNO085 100Hz 四元数
static constexpr int PIN_I2C1_SCL = 7;
static constexpr int PIN_IMU_INT  = 5;
static constexpr int PIN_IMU_RST  = 4;
static constexpr int PIN_BTN_IDX  = 1;   // 食指侧防水轻触盲操键 (低电平有效)
static constexpr int PIN_VBAT_ADC = 2;   // 2x 100k 分压采样锂电电压

// ================= 默认 Wi-Fi / UDP 配置 (支持 NVS 热改与 SoftAP 现场兜底) =================
static constexpr const char* DEFAULT_WIFI_SSID = "TouchWorld_5G";
static constexpr const char* DEFAULT_WIFI_PASS = "touchworld2026";
static constexpr const char* SOFTAP_SSID       = "TouchWorld-Glove";
static constexpr const char* SOFTAP_PASS       = "touchworld2026";
static constexpr uint16_t LOCAL_UDP_PORT       = 5505;
static constexpr uint16_t HOST_UDP_PORT        = 5506;

// 2x3 黄金阵列映射：协议 9 槽位中 [0,1,2] 对应远排 M1..M3 (SD0..SD2)，[6,7,8] 对应近排 M7..M9 (SD3..SD5)
static constexpr uint8_t ACTIVE_LRA_COUNT = 6;
static constexpr uint8_t PROTO_SLOT_FOR_CH[ACTIVE_LRA_COUNT] = {0, 1, 2, 6, 7, 8};

WiFiUDP udp;
BNO08x imu;
Preferences prefs;

IPAddress g_host_ip(192, 168, 4, 2);
bool      g_softap_active = false;
bool      g_imu_online    = false;
bool      g_lra_online[ACTIVE_LRA_COUNT] = {false};
uint8_t   g_lra_online_mask = 0;

// 跨任务共享状态
static portMUX_TYPE state_mux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t g_last_valid_pkt_ms = 0;
volatile bool     g_link_alive        = false;
volatile bool     g_alert_played      = true;   // 开机未连上时不误报，连上后断连才报
uint8_t           g_target_amp[ACTIVE_LRA_COUNT] = {0};
uint8_t           g_applied_amp[ACTIVE_LRA_COUNT] = {255, 255, 255, 255, 255, 255};
uint8_t           g_last_down_seq     = 0;
bool              g_seq_init          = false;
uint8_t           g_current_mode      = TW_MODE_CRUISE;
uint8_t           g_tremor_mask       = 0;
uint8_t           g_pulse_flags       = 0;
uint32_t          g_rx_pkt_count      = 0;

// 非阻塞 300ms 断连失效安全告警时序机 (长160-停70-短80-停70-长160 -> 彻底静默)
struct FailsafeSequencer {
    static constexpr uint8_t NUM_STEPS = 5;

    bool     active    = false;
    uint8_t  step      = 0;
    uint32_t step_t0   = 0;

    void start(uint32_t now_ms) {
        active  = true;
        step    = 0;
        step_t0 = now_ms;
    }

    void cancel() {
        active = false;
    }

    bool fill_amplitudes(uint32_t now_ms, uint8_t out_amps[ACTIVE_LRA_COUNT]) {
        if (!active) return false;
        static const uint16_t kDurMs[NUM_STEPS] = {160, 70, 80, 70, 160};
        static const uint8_t  kLevels[NUM_STEPS] = {96,  0,  96, 0,  96};
        while (active && (now_ms - step_t0 >= kDurMs[step])) {
            step_t0 += kDurMs[step];
            step++;
            if (step >= NUM_STEPS) {
                active = false;
                memset(out_amps, 0, ACTIVE_LRA_COUNT);
                return true;
            }
        }
        memset(out_amps, kLevels[step], ACTIVE_LRA_COUNT);
        return true;
    }
} failsafe_seq;

// 食指单键盲操状态机 (支持单击、双击、长按语音按下/松开)
struct BlindButtonFSM {
    bool     last_raw        = true;
    bool     stable_pressed  = false;
    uint32_t last_edge_ms    = 0;
    uint32_t press_start_ms  = 0;
    uint32_t last_release_ms = 0;
    uint8_t  click_count     = 0;
    bool     long_active     = false;

    TwButtonEvent poll(uint32_t now_ms) {
        bool raw = (digitalRead(PIN_BTN_IDX) == LOW);
        if (raw != last_raw) {
            last_edge_ms = now_ms;
            last_raw = raw;
        }
        if ((now_ms - last_edge_ms) >= 18 && raw != stable_pressed) {
            stable_pressed = raw;
            if (stable_pressed) {
                press_start_ms = now_ms;
                long_active = false;
            } else {
                if (long_active) {
                    long_active = false;
                    click_count = 0;
                    return TW_BTN_LONG_RELEASE;
                }
                click_count++;
                last_release_ms = now_ms;
            }
        }
        if (stable_pressed && !long_active && (now_ms - press_start_ms >= 420)) {
            long_active = true;
            click_count = 0;
            return TW_BTN_LONG_PRESS;
        }
        if (!stable_pressed && click_count > 0 && (now_ms - last_release_ms >= 240)) {
            uint8_t c = click_count;
            click_count = 0;
            return (c >= 2) ? TW_BTN_DOUBLE_CLICK : TW_BTN_SINGLE_CLICK;
        }
        return TW_BTN_NONE;
    }
} btn_fsm;

// 将协议 0..127 幅值线性映射至 DRV2605L 无符号单向 RTP 全量程 (0x00=0% .. 0xFF=100%)
inline uint8_t map_protocol_amp_to_drv_unsigned_rtp(uint8_t proto_amp) {
    if (proto_amp == 0) return 0x00;
    uint16_t clamped = min<uint8_t>(proto_amp, 127);
    return static_cast<uint8_t>((clamped * 255U) / 127U);
}

// 写入单路 DRV2605L RTP 幅值（仅在幅值变化时发起 I2C 传输，将总线耗时压到 0.4ms 内）
void apply_lra_amplitudes(const uint8_t amps[ACTIVE_LRA_COUNT], bool force_write = false) {
    for (uint8_t ch = 0; ch < ACTIVE_LRA_COUNT; ++ch) {
        if (!g_lra_online[ch]) continue;
        uint8_t rtp_reg_val = map_protocol_amp_to_drv_unsigned_rtp(amps[ch]);
        if (force_write || rtp_reg_val != g_applied_amp[ch]) {
            pca_select_channel(Wire, ch);
            drv_write_reg(Wire, DRV_REG_RTPIN, rtp_reg_val);
            g_applied_amp[ch] = rtp_reg_val;
        }
    }
}

// 开机就绪双短促触觉提示（中列 M2/M8 轻震两次，方便视障者盲判就绪）
void play_boot_ready_chime() {
    uint8_t pulse[ACTIVE_LRA_COUNT] = {0, 42, 0, 0, 42, 0};
    uint8_t zero[ACTIVE_LRA_COUNT]  = {0};
    for (int i = 0; i < 2; ++i) {
        apply_lra_amplitudes(pulse, true);
        delay(45);
        apply_lra_amplitudes(zero, true);
        delay(65);
    }
}

uint16_t read_vbat_mv() {
    uint32_t mv_pin = analogReadMilliVolts(PIN_VBAT_ADC);
    return static_cast<uint16_t>(mv_pin * 2);  // 100k + 100k 等比分压
}

void init_network() {
    String ssid = prefs.getString("wifi_ssid", DEFAULT_WIFI_SSID);
    String pass = prefs.getString("wifi_pass", DEFAULT_WIFI_PASS);
    String host_str = prefs.getString("host_ip", "");
    if (host_str.length() > 0) {
        g_host_ip.fromString(host_str);
    }

    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);  // 禁用省电睡眠以将 UDP 抖动压到 3ms 以内
    WiFi.begin(ssid.c_str(), pass.c_str());

    uint32_t t_wifi = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - t_wifi < 5500)) {
        delay(100);
    }

    if (WiFi.status() != WL_CONNECTED) {
        // 现场无预设路由器时自动启用 SoftAP 兜底热点
        WiFi.mode(WIFI_AP);
        WiFi.setSleep(false);
        WiFi.softAP(SOFTAP_SSID, SOFTAP_PASS);
        g_softap_active = true;
        g_host_ip = IPAddress(192, 168, 4, 2);
    } else {
        g_softap_active = false;
    }
    udp.begin(LOCAL_UDP_PORT);
}

void poll_serial_cli(uint16_t vbat_mv, uint8_t imu_acc) {
    static char line_buf[96];
    static size_t line_len = 0;

    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') continue;
        if (c == '\n') {
            line_buf[line_len] = '\0';
            String cmd(line_buf);
            cmd.trim();
            line_len = 0;
            if (cmd.length() == 0) continue;

            if (cmd.equalsIgnoreCase("STATUS")) {
                Serial.printf(
                    "{\"vbat_mv\":%u,\"imu_ok\":%d,\"imu_acc\":%u,\"lra_mask\":\"0x%02X\","
                    "\"link_alive\":%d,\"mode\":%u,\"rx_pkts\":%lu,\"softap\":%d,\"ip\":\"%s\"}\n",
                    vbat_mv, g_imu_online ? 1 : 0, imu_acc, g_lra_online_mask,
                    g_link_alive ? 1 : 0, g_current_mode, (unsigned long)g_rx_pkt_count,
                    g_softap_active ? 1 : 0,
                    (g_softap_active ? WiFi.softAPIP() : WiFi.localIP()).toString().c_str()
                );
            } else if (cmd.equalsIgnoreCase("RECAL")) {
                for (uint8_t ch = 0; ch < ACTIVE_LRA_COUNT; ++ch) {
                    g_lra_online[ch] = drv_init_and_calibrate_channel(Wire, ch, prefs, true);
                }
                play_boot_ready_chime();
                Serial.println("{\"status\":\"recalibrated\"}");
            } else if (cmd.startsWith("HOST ")) {
                String ip_str = cmd.substring(5);
                ip_str.trim();
                IPAddress next_ip;
                if (next_ip.fromString(ip_str)) {
                    g_host_ip = next_ip;
                    prefs.putString("host_ip", ip_str);
                    Serial.printf("{\"host_ip\":\"%s\"}\n", ip_str.c_str());
                }
            } else if (cmd.startsWith("WIFI ")) {
                int sp = cmd.indexOf(' ', 5);
                if (sp > 5) {
                    String s = cmd.substring(5, sp);
                    String p = cmd.substring(sp + 1);
                    s.trim();
                    p.trim();
                    prefs.putString("wifi_ssid", s);
                    prefs.putString("wifi_pass", p);
                    Serial.println("{\"wifi_saved\":true,\"reboot_required\":true}");
                }
            }
        } else if (line_len + 1 < sizeof(line_buf)) {
            line_buf[line_len++] = c;
        }
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_BTN_IDX, INPUT_PULLUP);
    analogReadResolution(12);

    // 1. 初始化独立双硬件 I2C 总线 (400kHz Fast Mode)
    Wire.begin(PIN_I2C0_SDA, PIN_I2C0_SCL, 400000);
    Wire1.begin(PIN_I2C1_SDA, PIN_I2C1_SCL, 400000);

    // 2. 初始化并校准 6 路 DRV2605L + 1030 LRA (开机同时按住食指键可强制重跑谐振校准)
    prefs.begin("touchworld", false);
    bool force_recal = (digitalRead(PIN_BTN_IDX) == LOW);
    g_lra_online_mask = 0;
    for (uint8_t ch = 0; ch < ACTIVE_LRA_COUNT; ++ch) {
        g_lra_online[ch] = drv_init_and_calibrate_channel(Wire, ch, prefs, force_recal);
        if (g_lra_online[ch]) {
            g_lra_online_mask |= (1 << ch);
        }
    }

    // 3. 初始化独立 Wire1 上的 GY-BNO085 九轴融合传感器 (开启 100Hz AR/VR 稳定四元数)
    if (imu.begin(0x4A, Wire1, PIN_IMU_INT, PIN_IMU_RST) ||
        imu.begin(0x4B, Wire1, PIN_IMU_INT, PIN_IMU_RST)) {
        imu.enableARVRStabilizedRotationVector(10);  // 10ms = 100Hz
        g_imu_online = true;
    }

    // 4. 启动低延迟 Wi-Fi STA 或 SoftAP 兜底热点
    init_network();

    // 5. 轻震提示系统就绪
    play_boot_ready_chime();
}

void loop() {
    static uint32_t last_uplink_ms = 0;
    static uint8_t  uplink_seq     = 0;
    static float    qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;
    static uint8_t  imu_acc        = 0;

    uint32_t now_ms = millis();

    // A. 接收并校验上位机 50Hz 下行触觉帧 (20 Bytes)
    int pkt_size = udp.parsePacket();
    while (pkt_size > 0) {
        if (pkt_size == sizeof(TwDownlinkFrame)) {
            TwDownlinkFrame frame;
            udp.read(reinterpret_cast<uint8_t*>(&frame), sizeof(frame));
            uint8_t calc_crc = tw_crc8(reinterpret_cast<const uint8_t*>(&frame), sizeof(frame) - 1);
            if (frame.magic == TW_DOWNLINK_MAGIC && calc_crc == frame.crc8) {
                if (tw_is_newer_seq(frame.seq, g_last_down_seq, g_seq_init)) {
                    g_last_down_seq = frame.seq;
                    g_seq_init      = true;
                    g_host_ip       = udp.remoteIP();
                    failsafe_seq.cancel();

                    portENTER_CRITICAL(&state_mux);
                    for (uint8_t ch = 0; ch < ACTIVE_LRA_COUNT; ++ch) {
                        g_target_amp[ch] = frame.rtp_amp[PROTO_SLOT_FOR_CH[ch]];
                    }
                    g_current_mode      = frame.mode;
                    g_tremor_mask       = frame.tremor_mask;
                    g_pulse_flags       = frame.pulse_flags;
                    g_last_valid_pkt_ms = now_ms;
                    g_link_alive        = true;
                    g_alert_played      = false;
                    g_rx_pkt_count++;
                    portEXIT_CRITICAL(&state_mux);
                }
            }
        } else {
            uint8_t dump[64];
            udp.read(dump, min<int>(pkt_size, sizeof(dump)));
        }
        pkt_size = udp.parsePacket();
    }

    // B. 300ms 硬件通信看门狗检测与非阻塞马达刷新
    uint8_t local_amps[ACTIVE_LRA_COUNT] = {0};

    portENTER_CRITICAL(&state_mux);
    if (g_link_alive && (now_ms - g_last_valid_pkt_ms > TW_WATCHDOG_MS)) {
        g_link_alive = false;
        memset(g_target_amp, 0, sizeof(g_target_amp));
        if (!g_alert_played) {
            g_alert_played = true;
            failsafe_seq.start(now_ms);
        }
    }
    memcpy(local_amps, g_target_amp, sizeof(local_amps));
    portEXIT_CRITICAL(&state_mux);

    if (failsafe_seq.fill_amplitudes(now_ms, local_amps)) {
        apply_lra_amplitudes(local_amps, false);
    } else {
        apply_lra_amplitudes(local_amps, false);
    }

    // C. 独立 Wire1 总线非阻塞读取 BNO085 100Hz 四元数
    if (g_imu_online) {
        if (imu.wasReset()) {
            imu.enableARVRStabilizedRotationVector(10);
        }
        if (imu.getSensorEvent() &&
            imu.getSensorEventID() == SENSOR_REPORTID_AR_VR_STABILIZED_ROTATION_VECTOR) {
            qw      = imu.getQuatReal();
            qx      = imu.getQuatI();
            qy      = imu.getQuatJ();
            qz      = imu.getQuatK();
            imu_acc = imu.getQuatAccuracy();
        }
    }

    // D. 轮询食指盲操键并以 100Hz 发送 24 Byte 上行遥测帧
    uint16_t vbat_mv = read_vbat_mv();
    TwButtonEvent evt = btn_fsm.poll(now_ms);
    if (evt != TW_BTN_NONE || (now_ms - last_uplink_ms >= 10)) {
        last_uplink_ms = now_ms;
        TwUplinkFrame up;
        up.magic        = TW_UPLINK_MAGIC;
        up.seq          = ++uplink_seq;
        up.btn_event    = static_cast<uint8_t>(evt);
        up.qw           = qw;
        up.qx           = qx;
        up.qy           = qy;
        up.qz           = qz;
        up.vbat_mv      = vbat_mv;
        up.imu_accuracy = imu_acc;
        up.crc8         = tw_crc8(reinterpret_cast<const uint8_t*>(&up), sizeof(up) - 1);

        if (g_softap_active || WiFi.status() == WL_CONNECTED) {
            udp.beginPacket(g_host_ip, HOST_UDP_PORT);
            udp.write(reinterpret_cast<const uint8_t*>(&up), sizeof(up));
            udp.endPacket();
        }
    }

    // E. USB-CDC 串口工程诊断与配置命令行
    poll_serial_cli(vbat_mv, imu_acc);
}
