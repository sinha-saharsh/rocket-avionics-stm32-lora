/*
 * Apogee3 Launch Pad — ESP32-WROOM-32UE
 * Hardware pinout matches Apogee3_Launchpad.kicad_sch:
 *   SX1278 / Ra-02 LoRa: NSS=IO5, SCK=IO18, MISO=IO19, MOSI=IO23, RST=IO14, DIO0=IO26
 *   VBAT_ADC:            IO34 (100k/27k divider)
 *   Buzzer:              IO27 (Q7 2N7002 low-side driver)
 *   Indicator LED Rail (J5, active HIGH gates):
 *     LED_RED_PIN    = IO13 (Q10 / J5.2)
 *     LED_YELLOW_PIN = IO4  (Q9  / J5.3)
 *     LED_GREEN_PIN  = IO33 (Q8  / J5.4)
 *   (Swap LED_RED_PIN / LED_YELLOW_PIN below if your physical LED rail differs.)
 *
 * State Machine (software-controlled from Ground Station):
 *   LP_IDLE      : Powered, not loaded -> blink Yellow (500 ms)
 *   LP_LOADED    : LOAD command received -> blink Red (500 ms)
 *   LP_COUNTDOWN : COUNTDOWN received -> alternate Red & Yellow every 1 s + buzzer tick
 *   LP_LAUNCHED  : 1 s after countdown hits 0 -> Green ON + onLaunchSequenceComplete() hook
 *   LP_ABORTED   : ABORT cancels countdown immediately and reverts to LP_LOADED
 *
 * NOTE: Hardware actuator/ignition output control is intentionally left unimplemented
 * as an abstract callback stub (onLaunchSequenceComplete).
 */

#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <string.h>
#include "apogee_protocol.h"

// ---------------- Pin Definitions ----------------
static constexpr int PIN_LORA_NSS   = 5;
static constexpr int PIN_LORA_SCK   = 18;
static constexpr int PIN_LORA_MISO  = 19;
static constexpr int PIN_LORA_MOSI  = 23;
static constexpr int PIN_LORA_RST   = 14;
static constexpr int PIN_LORA_DIO0  = 26;
static constexpr int PIN_VBAT_ADC   = 34;
static constexpr int PIN_BUZZ       = 27;

// Standard color convention matching J5 silkscreen (3V3  R  Y  G)
static constexpr int LED_RED_PIN    = 13;  // Q10 / J5.2
static constexpr int LED_YELLOW_PIN = 4;   // Q9  / J5.3
static constexpr int LED_GREEN_PIN  = 33;  // Q8  / J5.4

// R5=100k, R6=27k
static constexpr float VBAT_DIV_RATIO = (100.0f + 27.0f) / 27.0f;

// ---------------- State ----------------
static LpState  lpState          = LP_IDLE;
static uint8_t  countdownRemS    = 0;
static uint32_t lastTickMs       = 0;
static bool     countdownDone    = false;
static uint32_t launchedDelayMs  = 0;
static uint8_t  lastCmd          = 0;
static uint16_t statusSeq        = 0;
static uint32_t lastStatusMs     = 0;
static uint32_t lastBlinkMs      = 0;
static bool     blinkOn          = false;
static bool     altPhaseRed      = true;

static void setLeds(bool red, bool yellow, bool green) {
    digitalWrite(LED_RED_PIN,    red    ? HIGH : LOW);
    digitalWrite(LED_YELLOW_PIN, yellow ? HIGH : LOW);
    digitalWrite(LED_GREEN_PIN,  green  ? HIGH : LOW);
}

static bool     buzzActive = false;
static uint16_t buzzDurMs  = 0;
static uint32_t buzzStartMs = 0;

static void buzzShort(uint16_t ms = 80) {
    if (ms == 0) return;
    buzzActive  = true;
    buzzDurMs   = ms;
    buzzStartMs = millis();
    digitalWrite(PIN_BUZZ, HIGH);
}

static void updateBuzzer() {
    if (buzzActive && (millis() - buzzStartMs >= buzzDurMs)) {
        digitalWrite(PIN_BUZZ, LOW);
        buzzActive = false;
    }
}

static uint16_t readVbatMv() {
    uint32_t raw = analogRead(PIN_VBAT_ADC);
    float v = (raw / 4095.0f) * 3.3f * VBAT_DIV_RATIO;
    return static_cast<uint16_t>(lroundf(v * 1000.0f));
}

static void sendAck(uint16_t ackSeq, uint8_t status) {
    AckPayload pl{ ackSeq, status, static_cast<uint8_t>(lpState) };
    uint8_t pkt[32];
    size_t n = apg_build_packet(pkt, sizeof(pkt), NODE_LP, NODE_GS, MSG_ACK, statusSeq++, &pl, sizeof(pl));
    if (n == 0) return;
    LoRa.beginPacket();
    LoRa.write(pkt, n);
    LoRa.endPacket();
    LoRa.receive();
}

static void sendStatus() {
    LpStatusPayload pl{};
    pl.uptime_ms       = millis();
    pl.state           = static_cast<uint8_t>(lpState);
    pl.countdown_rem_s = countdownRemS;
    pl.vbat_mv         = readVbatMv();
    pl.last_cmd        = lastCmd;

    uint8_t pkt[32];
    size_t n = apg_build_packet(pkt, sizeof(pkt), NODE_LP, NODE_GS, MSG_LP_STATUS, statusSeq++, &pl, sizeof(pl));
    if (n == 0) return;
    LoRa.beginPacket();
    LoRa.write(pkt, n);
    LoRa.endPacket();
    LoRa.receive();
}

// ---------------- Ignition Outputs ----------------
static constexpr int      FIRE_PIN_1       = 25;
static constexpr int      FIRE_PIN_2       = 32;
static constexpr uint32_t FIRE_DURATION_MS = 5000;

static bool     fireActive  = false;
static uint32_t fireStartMs = 0;

static void stopFire() {
    digitalWrite(FIRE_PIN_1, LOW);
    digitalWrite(FIRE_PIN_2, LOW);
    fireActive = false;
}

static void initFire() {
    stopFire();
    pinMode(FIRE_PIN_1, OUTPUT);
    pinMode(FIRE_PIN_2, OUTPUT);
}

static void startFire() {
    fireActive  = true;
    fireStartMs = millis();
    digitalWrite(FIRE_PIN_1, HIGH);
    digitalWrite(FIRE_PIN_2, HIGH);
}

// Stops after 5 s, or as soon as the state leaves LAUNCHED (abort / idle / load)
static void updateFire() {
    if (fireActive && (lpState != LP_LAUNCHED || millis() - fireStartMs >= FIRE_DURATION_MS)) {
        stopFire();
    }
}

// ---------------- Event Callback Stub ----------------
// Called 1 second after countdown reaches 0.

static void onLaunchSequenceComplete() {
        lpState = LP_LAUNCHED;
    startFire();                 // <-- add this
    setLeds(false, false, true); // Green ON
    buzzShort(250);
    sendStatus();
    Serial.println("[LP] State -> LAUNCHED.");
}

static void handleCommand(uint16_t seq, const LpCmdPayload& c) {
    lastCmd = c.cmd;
    uint8_t status = 0;

    switch (c.cmd) {
        case CMD_PING:
            break;

        case CMD_SET_IDLE:
            lpState = LP_IDLE;
            countdownRemS = 0;
            countdownDone = false;
            break;

        case CMD_SET_LOAD:
            if (lpState != LP_COUNTDOWN) {
                lpState = LP_LOADED;
                countdownRemS = 0;
                countdownDone = false;
            } else {
                status = 1; // busy counting down
            }
            break;

        case CMD_COUNTDOWN:
            if (lpState == LP_LOADED && c.param >= 1 && c.param <= 120) {
                lpState = LP_COUNTDOWN;
                countdownRemS = c.param;
                countdownDone = false;
                lastTickMs = millis();
                altPhaseRed = true;
                setLeds(true, false, false);
                buzzShort(120);
            } else {
                status = 2; // must be in LP_LOADED first, param 1..120
            }
            break;

        case CMD_ABORT:
            countdownRemS = 0;
            countdownDone = false;
            lpState = (lpState == LP_IDLE) ? LP_IDLE : LP_LOADED;
            buzzShort(300);
            break;

        default:
            status = 3; // unknown cmd
            break;
    }

    sendAck(seq, status);
    sendStatus();
}

static void pollLoRa() {
    int pktSize = LoRa.parsePacket();
    if (pktSize <= 0) return;

    uint8_t buf[64];
    int n = 0;
    while (LoRa.available() && n < static_cast<int>(sizeof(buf))) {
        buf[n++] = static_cast<uint8_t>(LoRa.read());
    }

    ApgHeader hdr{};
    const uint8_t* pl = nullptr;
    if (!apg_parse_packet(buf, static_cast<size_t>(n), hdr, pl)) return;
    if (hdr.src != NODE_GS || hdr.dst != NODE_LP || hdr.type != MSG_LP_CMD) return;
    if (hdr.len != sizeof(LpCmdPayload)) return;

    LpCmdPayload cmd{};
    memcpy(&cmd, pl, sizeof(cmd));
    handleCommand(hdr.seq, cmd);
}

static void updateStateAndLeds() {
    const uint32_t now = millis();

    switch (lpState) {
        case LP_IDLE:
            if (now - lastBlinkMs >= 500) {
                lastBlinkMs = now;
                blinkOn = !blinkOn;
                setLeds(false, blinkOn, false); // Blink Yellow
            }
            break;

        case LP_LOADED:
        case LP_ABORTED:
            if (now - lastBlinkMs >= 500) {
                lastBlinkMs = now;
                blinkOn = !blinkOn;
                setLeds(blinkOn, false, false); // Blink Red
            }
            break;

        case LP_COUNTDOWN:
            if (!countdownDone) {
                if (now - lastTickMs >= 1000) {
                    lastTickMs = now;
                    altPhaseRed = !altPhaseRed;
                    setLeds(altPhaseRed, !altPhaseRed, false); // Alternate Red / Yellow every 1 s
                    buzzShort(60);

                    if (countdownRemS > 0) countdownRemS--;
                    sendStatus();

                    if (countdownRemS == 0) {
                        countdownDone = true;
                        launchedDelayMs = now;
                    }
                }
            } else {
                // 1 second after countdown reaches 0 -> transition to LAUNCHED
                if (now - launchedDelayMs >= 1000) {
                    onLaunchSequenceComplete();
                }
            }
            break;

        case LP_LAUNCHED:
            setLeds(false, false, true); // Green ON
            break;
    }
}

void setup() {
    initFire();
    Serial.begin(115200);
    analogReadResolution(12);

    pinMode(PIN_BUZZ, OUTPUT);
    pinMode(LED_RED_PIN, OUTPUT);
    pinMode(LED_YELLOW_PIN, OUTPUT);
    pinMode(LED_GREEN_PIN, OUTPUT);
    digitalWrite(PIN_BUZZ, LOW);
    setLeds(false, false, false);

    SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
    LoRa.setSPI(SPI);
    LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);

    if (!LoRa.begin(APG_LORA_FREQ_HZ)) {
        Serial.println("[ERR] SX1278 LoRa init failed! Check J9/J10 wiring.");
        while (true) {
            setLeds(true, true, false);
            delay(250);
            setLeds(false, false, false);
            delay(250);
        }
    }
    LoRa.setSyncWord(APG_SYNC_WORD);
    LoRa.setSpreadingFactor(7);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setTxPower(17);
    LoRa.receive();

    buzzShort(100);
    Serial.println("APOGEE3 Launch Pad Ready (433 MHz). State = IDLE.");
}

void loop() {
    updateFire();        // <-- add: 5 s timeout and abort cut-off
    updateBuzzer();
    pollLoRa();
    updateStateAndLeds();

    if (millis() - lastStatusMs >= 1000) {
        lastStatusMs = millis();
        sendStatus();
    }
}