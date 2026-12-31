#pragma once
#include <stdint.h>
#include <stddef.h>

// Shared Apogee3 LoRa Protocol (433 MHz, SX1278 / Ra-02)
static constexpr long APG_LORA_FREQ_HZ   = 433E6;
static constexpr uint8_t APG_SYNC_WORD   = 0xA3;
static constexpr uint8_t APG_MAGIC_0     = 0xA3;
static constexpr uint8_t APG_MAGIC_1     = 0x5A;

// Node IDs
enum ApgNodeId : uint8_t {
    NODE_GS = 0x01,  // Ground Station (ESP32)
    NODE_LP = 0x02,  // Launch Pad (ESP32)
    NODE_FC = 0x03,  // Flight Computer / Mainboard (STM32F405)
    NODE_BROADCAST = 0xFF
};

// Packet Types
enum ApgMsgType : uint8_t {
    MSG_FC_TELEMETRY = 0x10,
    MSG_LP_STATUS    = 0x20,
    MSG_LP_CMD       = 0x30,
    MSG_ACK          = 0x40
};

// Launch Pad States
enum LpState : uint8_t {
    LP_IDLE      = 0,  // Powered, not loaded -> blink Yellow
    LP_LOADED    = 1,  // Rocket loaded (commanded) -> blink Red
    LP_COUNTDOWN = 2,  // Countdown active -> alternate Red & Yellow every 1 s
    LP_LAUNCHED  = 3,  // 1 s after countdown hits 0 -> Green
    LP_ABORTED   = 4   // Countdown aborted -> back to Loaded/Idle
};

// Launch Pad Commands (sent GS -> LP)
enum LpCmd : uint8_t {
    CMD_PING      = 0x01,
    CMD_SET_IDLE  = 0x02,
    CMD_SET_LOAD  = 0x03,
    CMD_COUNTDOWN = 0x04,  // param = countdown seconds (1..120)
    CMD_ABORT     = 0x05
};

// Flight Computer States
enum FcState : uint8_t {
    FC_PAD_IDLE        = 0,
    FC_BOOST           = 1,
    FC_COAST           = 2,
    FC_APOGEE_DETECTED = 3,
    FC_DESCENT         = 4,
    FC_LANDED          = 5
};

#pragma pack(push, 1)
struct ApgHeader {
    uint8_t  magic0;
    uint8_t  magic1;
    uint8_t  src;
    uint8_t  dst;
    uint8_t  type;
    uint16_t seq;
    uint8_t  len;
};

struct FcTelemetryPayload {
    uint32_t uptime_ms;
    uint8_t  state;          // FcState
    int32_t  rel_alt_cm;     // Altitude relative to ground baseline (cm)
    int32_t  max_alt_cm;     // Running peak altitude (cm)
    int32_t  press_pa;       // Barometric pressure (Pa)
    int16_t  temp_c_x100;    // Temperature (C * 100)
    int16_t  ax_mg, ay_mg, az_mg;  // Accel (milli-g)
    int16_t  gx_dps10, gy_dps10, gz_dps10; // Gyro (deg/s * 10)
    int32_t  lat_e7, lon_e7; // GPS lat/lon (* 1e7)
    uint8_t  gps_sats;
    uint16_t vbat_mv;
    uint8_t  flags;          // bit0=SD ok, bit1=Flash ok, bit2=BMP ok, bit3=IMU ok, bit4=MAG ok, bit5=Apogee flag
};

struct LpCmdPayload {
    uint8_t cmd;    // LpCmd
    uint8_t param;  // e.g., countdown seconds
};

struct LpStatusPayload {
    uint32_t uptime_ms;
    uint8_t  state;             // LpState
    uint8_t  countdown_rem_s;   // Remaining countdown seconds (0 if not counting)
    uint16_t vbat_mv;
    uint8_t  last_cmd;
};

struct AckPayload {
    uint16_t ack_seq;
    uint8_t  status;  // 0 = OK, non-zero = rejected/error
    uint8_t  state;
};
#pragma pack(pop)

// CRC-16/CCITT-FALSE
static inline uint16_t apg_crc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
        }
    }
    return crc;
}

static inline size_t apg_build_packet(
    uint8_t* out_buf, size_t max_len,
    uint8_t src, uint8_t dst, uint8_t type, uint16_t seq,
    const void* payload, uint8_t payload_len
) {
    const size_t total = sizeof(ApgHeader) + payload_len + 2;
    if (total > max_len) return 0;

    ApgHeader hdr{ APG_MAGIC_0, APG_MAGIC_1, src, dst, type, seq, payload_len };
    uint8_t* p = out_buf;
    for (size_t i = 0; i < sizeof(ApgHeader); i++) p[i] = reinterpret_cast<const uint8_t*>(&hdr)[i];
    if (payload && payload_len > 0) {
        const uint8_t* pl = static_cast<const uint8_t*>(payload);
        for (size_t i = 0; i < payload_len; i++) p[sizeof(ApgHeader) + i] = pl[i];
    }
    const uint16_t crc = apg_crc16(out_buf, sizeof(ApgHeader) + payload_len);
    out_buf[sizeof(ApgHeader) + payload_len]     = static_cast<uint8_t>(crc & 0xFF);
    out_buf[sizeof(ApgHeader) + payload_len + 1] = static_cast<uint8_t>((crc >> 8) & 0xFF);
    return total;
}

static inline bool apg_parse_packet(
    const uint8_t* buf, size_t len,
    ApgHeader& hdr_out, const uint8_t*& payload_out
) {
    if (len < sizeof(ApgHeader) + 2) return false;
    const ApgHeader* hdr = reinterpret_cast<const ApgHeader*>(buf);
    if (hdr->magic0 != APG_MAGIC_0 || hdr->magic1 != APG_MAGIC_1) return false;
    if (sizeof(ApgHeader) + hdr->len + 2 != len) return false;

    const uint16_t calc_crc = apg_crc16(buf, sizeof(ApgHeader) + hdr->len);
    const uint16_t recv_crc = static_cast<uint16_t>(buf[sizeof(ApgHeader) + hdr->len])
                            | (static_cast<uint16_t>(buf[sizeof(ApgHeader) + hdr->len + 1]) << 8);
    if (calc_crc != recv_crc) return false;

    hdr_out = *hdr;
    payload_out = buf + sizeof(ApgHeader);
    return true;
}
