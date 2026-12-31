/*
 * Apogee3 Ground Station — ESP32-WROOM-32UE
 * Hardware pinout matches Apogee_Ground_Station.kicad_sch:
 *   SX1278 / Ra-02 LoRa: NSS=IO5, SCK=IO18, MISO=IO19, MOSI=IO23, RST=IO14, DIO0=IO26
 *   USB-C (CH340C):      UART0 (115200 baud) for power, upload & PC serial console
 *
 * Serial Commands (send newline-terminated):
 *   PING               -> Ping Launch Pad
 *   IDLE               -> Set Launch Pad state to IDLE (blink Yellow)
 *   LOAD               -> Set Launch Pad state to LOADED (blink Red)
 *   COUNTDOWN <sec>    -> Arm/prepare countdown (1..120 s) — requires CONFIRM within 10 s
 *   CONFIRM            -> Confirm pending COUNTDOWN command
 *   ABORT              -> Immediately abort countdown on Launch Pad
 *   STATUS             -> Print Ground Station link & last FC/LP RSSI/age
 */

#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <stdlib.h>
#include <string.h>
#include "apogee_protocol.h"

// ---------------- Pin Definitions ----------------
static constexpr int PIN_LORA_NSS  = 5;
static constexpr int PIN_LORA_SCK  = 18;
static constexpr int PIN_LORA_MISO = 19;
static constexpr int PIN_LORA_MOSI = 23;
static constexpr int PIN_LORA_RST  = 14;
static constexpr int PIN_LORA_DIO0 = 26;

// ---------------- State ----------------
static uint16_t cmdSeq = 0;
static bool     pendingCountdown = false;
static uint8_t  pendingCountdownSec = 10;
static uint32_t pendingExpireMs = 0;

static uint32_t lastFcRxMs = 0;
static uint32_t lastLpRxMs = 0;
static int      lastFcRssi = 0;
static int      lastLpRssi = 0;

static char serialBuf[64];
static uint8_t serialLen = 0;

static const char* fcStateName(uint8_t s) {
    switch (s) {
        case FC_PAD_IDLE:        return "PAD_IDLE";
        case FC_BOOST:           return "BOOST";
        case FC_COAST:           return "COAST";
        case FC_APOGEE_DETECTED: return "APOGEE";
        case FC_DESCENT:         return "DESCENT";
        case FC_LANDED:          return "LANDED";
        default:                 return "UNKNOWN";
    }
}

static const char* lpStateName(uint8_t s) {
    switch (s) {
        case LP_IDLE:      return "IDLE";
        case LP_LOADED:    return "LOADED";
        case LP_COUNTDOWN: return "COUNTDOWN";
        case LP_LAUNCHED:  return "LAUNCHED";
        case LP_ABORTED:   return "ABORTED";
        default:           return "UNKNOWN";
    }
}

static void sendLpCommand(uint8_t cmd, uint8_t param = 0) {
    LpCmdPayload pl{ cmd, param };
    uint8_t pkt[32];
    uint16_t seq = cmdSeq++;
    size_t n = apg_build_packet(pkt, sizeof(pkt), NODE_GS, NODE_LP, MSG_LP_CMD, seq, &pl, sizeof(pl));
    if (n == 0) return;

    LoRa.beginPacket();
    LoRa.write(pkt, n);
    LoRa.endPacket();
    LoRa.receive();

    Serial.print("[TX->LP] seq="); Serial.print(seq);
    Serial.print(" cmd="); Serial.print(cmd);
    Serial.print(" param="); Serial.println(param);
}

static void handleSerialCommand(const char* line) {
    if (strcmp(line, "PING") == 0) {
        sendLpCommand(CMD_PING, 0);
    } else if (strcmp(line, "IDLE") == 0) {
        pendingCountdown = false;
        sendLpCommand(CMD_SET_IDLE, 0);
    } else if (strcmp(line, "LOAD") == 0) {
        pendingCountdown = false;
        sendLpCommand(CMD_SET_LOAD, 0);
    } else if (strncmp(line, "COUNTDOWN", 9) == 0) {
        int secs = 10;
        if (strlen(line) > 10) secs = atoi(line + 10);
        if (secs < 1 || secs > 120) {
            Serial.println("[ERR] Countdown must be 1..120 seconds.");
            return;
        }
        pendingCountdown = true;
        pendingCountdownSec = static_cast<uint8_t>(secs);
        pendingExpireMs = millis() + 10000;
        Serial.print("[SAFE] Type CONFIRM within 10 s to start ");
        Serial.print(pendingCountdownSec);
        Serial.println(" s countdown (or ABORT to cancel).");
    } else if (strcmp(line, "CONFIRM") == 0) {
        if (!pendingCountdown || millis() > pendingExpireMs) {
            pendingCountdown = false;
            Serial.println("[ERR] No active countdown pending (expired or not armed).");
            return;
        }
        pendingCountdown = false;
        sendLpCommand(CMD_COUNTDOWN, pendingCountdownSec);
    } else if (strcmp(line, "ABORT") == 0) {
        pendingCountdown = false;
        sendLpCommand(CMD_ABORT, 0);
    } else if (strcmp(line, "STATUS") == 0) {
        Serial.print("[GS] pwr=USB-C");
        Serial.print(" | FC_last_ms="); Serial.print(lastFcRxMs ? (millis() - lastFcRxMs) : 0);
        Serial.print(" rssi="); Serial.print(lastFcRssi);
        Serial.print(" | LP_last_ms="); Serial.print(lastLpRxMs ? (millis() - lastLpRxMs) : 0);
        Serial.print(" rssi="); Serial.println(lastLpRssi);
    } else if (strlen(line) > 0) {
        Serial.println("Commands: PING | IDLE | LOAD | COUNTDOWN <sec> | CONFIRM | ABORT | STATUS");
    }
}

static void pollSerial() {
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r' || c == '\n') {
            serialBuf[serialLen] = '\0';
            if (serialLen > 0) handleSerialCommand(serialBuf);
            serialLen = 0;
        } else if (serialLen + 1 < sizeof(serialBuf)) {
            serialBuf[serialLen++] = (c >= 'a' && c <= 'z') ? char(c - 32) : c;
        }
    }
}

static void pollLoRa() {
    int pktSize = LoRa.parsePacket();
    if (pktSize <= 0) return;

    uint8_t buf[128];
    int n = 0;
    while (LoRa.available() && n < static_cast<int>(sizeof(buf))) {
        buf[n++] = static_cast<uint8_t>(LoRa.read());
    }
    int rssi = LoRa.packetRssi();

    ApgHeader hdr{};
    const uint8_t* pl = nullptr;
    if (!apg_parse_packet(buf, static_cast<size_t>(n), hdr, pl)) {
        return;
    }
    if (hdr.dst != NODE_GS && hdr.dst != NODE_BROADCAST) return;

    if (hdr.src == NODE_FC && hdr.type == MSG_FC_TELEMETRY && hdr.len == sizeof(FcTelemetryPayload)) {
        FcTelemetryPayload t{};
        memcpy(&t, pl, sizeof(t));
        lastFcRxMs = millis();
        lastFcRssi = rssi;
        Serial.print("FC,seq="); Serial.print(hdr.seq);
        Serial.print(",rssi="); Serial.print(rssi);
        Serial.print(",t="); Serial.print(t.uptime_ms);
        Serial.print(",st="); Serial.print(fcStateName(t.state));
        Serial.print(",alt="); Serial.print(t.rel_alt_cm / 100.0f, 2);
        Serial.print(",max="); Serial.print(t.max_alt_cm / 100.0f, 2);
        Serial.print(",P="); Serial.print(t.press_pa);
        Serial.print(",T="); Serial.print(t.temp_c_x100 / 100.0f, 2);
        Serial.print(",ax="); Serial.print(t.ax_mg / 1000.0f, 2);
        Serial.print(",ay="); Serial.print(t.ay_mg / 1000.0f, 2);
        Serial.print(",az="); Serial.print(t.az_mg / 1000.0f, 2);
        Serial.print(",lat="); Serial.print(t.lat_e7 / 1e7, 6);
        Serial.print(",lon="); Serial.print(t.lon_e7 / 1e7, 6);
        Serial.print(",sat="); Serial.print(t.gps_sats);
        Serial.print(",vbat="); Serial.print(t.vbat_mv / 1000.0f, 2);
        Serial.print(",flg=0x"); Serial.println(t.flags, HEX);
    } else if (hdr.src == NODE_LP && hdr.type == MSG_LP_STATUS && hdr.len == sizeof(LpStatusPayload)) {
        LpStatusPayload s{};
        memcpy(&s, pl, sizeof(s));
        lastLpRxMs = millis();
        lastLpRssi = rssi;
        Serial.print("LP,seq="); Serial.print(hdr.seq);
        Serial.print(",rssi="); Serial.print(rssi);
        Serial.print(",st="); Serial.print(lpStateName(s.state));
        Serial.print(",cd="); Serial.print(s.countdown_rem_s);
        Serial.print(",vbat="); Serial.print(s.vbat_mv / 1000.0f, 2);
        Serial.print(",last_cmd="); Serial.println(s.last_cmd);
    } else if (hdr.src == NODE_LP && hdr.type == MSG_ACK && hdr.len == sizeof(AckPayload)) {
        AckPayload a{};
        memcpy(&a, pl, sizeof(a));
        lastLpRxMs = millis();
        lastLpRssi = rssi;
        Serial.print("LP_ACK,ack_seq="); Serial.print(a.ack_seq);
        Serial.print(",status="); Serial.print(a.status);
        Serial.print(",st="); Serial.print(lpStateName(a.state));
        Serial.print(",rssi="); Serial.println(rssi);
    }
}

void setup() {
    Serial.begin(115200);
    delay(200);

    SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
    LoRa.setSPI(SPI);
    LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);

    if (!LoRa.begin(APG_LORA_FREQ_HZ)) {
        Serial.println("[ERR] SX1278 LoRa init failed! Check J9/J10 wiring.");
        while (true) { delay(1000); }
    }
    LoRa.setSyncWord(APG_SYNC_WORD);
    LoRa.setSpreadingFactor(7);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setTxPower(17);
    LoRa.receive();

    Serial.println("APOGEE3 Ground Station Ready (433 MHz).");
    Serial.println("Commands: PING | IDLE | LOAD | COUNTDOWN <sec> | CONFIRM | ABORT | STATUS");
}

void loop() {
    pollSerial();
    pollLoRa();
    if (pendingCountdown && millis() > pendingExpireMs) {
        pendingCountdown = false;
        Serial.println("[SAFE] Pending COUNTDOWN confirmation expired.");
    }
}
