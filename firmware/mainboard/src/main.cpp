/*
 * Apogee3 Flight Computer (Mainboard) — STM32F405RGT6
 * Hardware pinout matches Apogee_FC_Mainboard.kicad_sch:
 *   I2C1 (BMP390, MPU9250, GY-271): SCL=PB6, SDA=PB7
 *   USART2 (NEO-M8N GPS):           TX=PA2, RX=PA3 (9600 baud)
 *   SPI1 (SX1278 / Ra-02 LoRa):     NSS=PA4, SCK=PA5, MISO=PA6, MOSI=PA7, RST=PC5, DIO0=PB10
 *   SPI2 (W25Q128 16 MB Flash):     CS=PB12, SCK=PB13, MISO=PB14, MOSI=PB15
 *   SPI3 (MicroSD Reader):          CS=PD2,  SCK=PC10, MISO=PC11, MOSI=PC12
 *   Analog / Misc:                  VBAT_ADC=PA0 (100k/27k divider), BUZZ=PB0, USB_VBUS=PA9
 *
 * NOTE: Dynamic apogee-drop detection (max_alt - rel_alt >= 5.0 m) triggers the
 * abstract onApogeeConfirmed() event callback (state flag, telemetry, log, buzzer).
 * Output actuator control is intentionally left unimplemented as a stub hook.
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <LoRa.h>
#include <Adafruit_BMP3XX.h>
#include <TinyGPSPlus.h>
#include <SdFat.h>
#include <math.h>
#include "apogee_protocol.h"

// ---------------- Pin Definitions ----------------
static constexpr uint8_t PIN_I2C_SCL   = PB6;
static constexpr uint8_t PIN_I2C_SDA   = PB7;
static constexpr uint8_t PIN_MPU_INT   = PB8;
static constexpr uint8_t PIN_BMP_INT   = PB9;

static constexpr uint8_t PIN_GPS_TX    = PA2;  // USART2_TX -> GPS RX
static constexpr uint8_t PIN_GPS_RX    = PA3;  // USART2_RX <- GPS TX

static constexpr uint8_t PIN_LORA_NSS  = PA4;
static constexpr uint8_t PIN_LORA_SCK  = PA5;
static constexpr uint8_t PIN_LORA_MISO = PA6;
static constexpr uint8_t PIN_LORA_MOSI = PA7;
static constexpr uint8_t PIN_LORA_RST  = PC5;
static constexpr uint8_t PIN_LORA_DIO0 = PB10;

static constexpr uint8_t PIN_FLASH_CS   = PB12;
static constexpr uint8_t PIN_FLASH_SCK  = PB13;
static constexpr uint8_t PIN_FLASH_MISO = PB14;
static constexpr uint8_t PIN_FLASH_MOSI = PB15;

static constexpr uint8_t PIN_SD_CS   = PD2;
static constexpr uint8_t PIN_SD_SCK  = PC10;
static constexpr uint8_t PIN_SD_MISO = PC11;
static constexpr uint8_t PIN_SD_MOSI = PC12;

static constexpr uint8_t PIN_VBAT_ADC = PA0;
static constexpr uint8_t PIN_BUZZ     = PB0;
static constexpr uint8_t PIN_USB_VBUS = PA9;

// Powerboard VBAT divider: R4=100k, R5=27k
static constexpr float VBAT_DIV_RATIO = (100.0f + 27.0f) / 27.0f;

// ---------------- Flight Detection Tuning ----------------
static constexpr uint32_t LOG_INTERVAL_MS        = 20;     // 50 Hz logging & flight logic
static constexpr uint32_t TELEM_INTERVAL_MS      = 200;    // 5 Hz LoRa telemetry
static constexpr float    LAUNCH_ALT_TRIG_M      = 10.0f;  // Alt rise above pad to enter BOOST
static constexpr float    LAUNCH_ACCEL_TRIG_G    = 2.8f;   // |a| threshold for launch detect
static constexpr uint8_t  LAUNCH_CONFIRM_SAMPLES = 5;
static constexpr float    APOGEE_DROP_M          = 5.0f;   // Trigger when (max_alt - alt) >= 5.0 m
static constexpr uint8_t  APOGEE_CONFIRM_SAMPLES = 5;      // Consecutive samples required
static constexpr float    LANDED_ALT_BAND_M      = 0.8f;
static constexpr uint32_t LANDED_HOLD_MS         = 5000;

// Telemetry flags
static constexpr uint8_t FLAG_SD_OK     = (1u << 0);
static constexpr uint8_t FLAG_FLASH_OK  = (1u << 1);
static constexpr uint8_t FLAG_BMP_OK    = (1u << 2);
static constexpr uint8_t FLAG_IMU_OK    = (1u << 3);
static constexpr uint8_t FLAG_MAG_OK    = (1u << 4);
static constexpr uint8_t FLAG_APOGEE    = (1u << 5);

// ---------------- Peripherals ----------------
static SPIClass spiFlash(PIN_FLASH_MOSI, PIN_FLASH_MISO, PIN_FLASH_SCK);
static SPIClass spiSd(PIN_SD_MOSI, PIN_SD_MISO, PIN_SD_SCK);
static HardwareSerial gpsSerial(PIN_GPS_RX, PIN_GPS_TX);
static Adafruit_BMP3XX bmp;
static TinyGPSPlus gps;
static SdFs sd;
static FsFile sdFile;

// Status flags
static bool okBmp   = false;
static bool okImu   = false;
static bool okMag   = false;
static bool okFlash = false;
static bool okSd    = false;
static bool okLoRa  = false;

static uint8_t mpuAddr = 0x68;
static enum { MAG_NONE, MAG_QMC5883L, MAG_HMC5883L } magType = MAG_NONE;

// ---------------- Flight Record (stored in W25Q128) ----------------
static constexpr uint32_t RECORD_MAGIC      = 0x41504733u; // "APG3"
static constexpr uint32_t FLASH_CAPACITY_B  = 16u * 1024u * 1024u;
static constexpr uint32_t FLASH_RECORD_SIZE = 64u;         // Exactly 64 bytes (4 per 256-B page)

#pragma pack(push, 1)
struct FlashRecord {
    uint32_t magic;
    uint32_t uptime_ms;
    uint8_t  state;
    uint8_t  flags;
    int32_t  press_pa;
    int16_t  temp_c_x100;
    int32_t  rel_alt_cm;
    int32_t  max_alt_cm;
    int16_t  ax_mg, ay_mg, az_mg;
    int16_t  gx_dps10, gy_dps10, gz_dps10;
    int16_t  mx, my, mz;
    int32_t  lat_e7, lon_e7;
    uint8_t  gps_sats;
    uint16_t vbat_mv;
    uint8_t  reserved[11];
};
#pragma pack(pop)
static_assert(sizeof(FlashRecord) == FLASH_RECORD_SIZE, "FlashRecord must be 64 bytes");

static uint32_t flashWriteAddr = 0;

// ---------------- Flight State ----------------
static FcState  fcState          = FC_PAD_IDLE;
static float    baseAltM         = 0.0f;
static float    maxAltM          = 0.0f;
static float    lastAltM         = 0.0f;
static float    landedRefAltM    = 0.0f;
static bool     apogeeConfirmed  = false;
static uint8_t  launchConfirmCnt = 0;
static uint8_t  apogeeConfirmCnt = 0;
static uint32_t landedStartMs    = 0;
static uint32_t lastLogMs        = 0;
static uint32_t lastTelemMs      = 0;
static uint32_t lastBeaconMs     = 0;
static uint16_t telemSeq         = 0;

static char usbCmdBuf[64];
static uint8_t usbCmdLen = 0;

// Live sensor cache
struct SensorSample {
    float pressPa = 0, tempC = 0, absAltM = 0, relAltM = 0;
    int16_t axMg = 0, ayMg = 0, azMg = 0;
    int16_t gxDps10 = 0, gyDps10 = 0, gzDps10 = 0;
    int16_t mx = 0, my = 0, mz = 0;
    int32_t latE7 = 0, lonE7 = 0;
    uint8_t sats = 0;
    uint16_t vbatMv = 0;
} sample;

// ---------------- Non-Blocking Buzzer Helper ----------------
static bool     buzzActive    = false;
static bool     buzzIsOn      = false;
static uint16_t buzzOnMs      = 0;
static uint16_t buzzOffMs     = 0;
static uint8_t  buzzRemaining = 0;
static uint32_t buzzStepMs    = 0;

static void buzzBeep(uint16_t onMs, uint16_t offMs = 0, uint8_t count = 1) {
    if (count == 0 || onMs == 0) return;
    buzzActive    = true;
    buzzIsOn      = true;
    buzzOnMs      = onMs;
    buzzOffMs     = offMs;
    buzzRemaining = count;
    buzzStepMs    = millis();
    digitalWrite(PIN_BUZZ, HIGH);
}

static void updateBuzzer() {
    if (!buzzActive) return;
    const uint32_t now = millis();
    if (buzzIsOn) {
        if (now - buzzStepMs >= buzzOnMs) {
            digitalWrite(PIN_BUZZ, LOW);
            if (--buzzRemaining == 0) {
                buzzActive = false;
            } else if (buzzOffMs == 0) {
                buzzStepMs = now;
                digitalWrite(PIN_BUZZ, HIGH);
            } else {
                buzzIsOn   = false;
                buzzStepMs = now;
            }
        }
    } else if (now - buzzStepMs >= buzzOffMs) {
        buzzIsOn   = true;
        buzzStepMs = now;
        digitalWrite(PIN_BUZZ, HIGH);
    }
}

// ---------------- Apogee Outputs (PC4, PB1) ----------------
#define OUT1_PIN        PC4
#define OUT2_PIN        PB1
#define OUT_DURATION_MS 5000UL

static bool     outputsActive  = false;
static bool     outputsUsed    = false;   // one firing per power-up
static uint32_t outputsStartMs = 0;

static void initOutputs() {
    digitalWrite(OUT1_PIN, LOW);
    digitalWrite(OUT2_PIN, LOW);
    pinMode(OUT1_PIN, OUTPUT);
    pinMode(OUT2_PIN, OUTPUT);
}

static void startOutputs() {
    if (outputsUsed) return;
    outputsUsed    = true;
    outputsActive  = true;
    outputsStartMs = millis();
    digitalWrite(OUT1_PIN, HIGH);
    digitalWrite(OUT2_PIN, HIGH);
}

static void updateOutputs() {
    if (outputsActive && (millis() - outputsStartMs >= OUT_DURATION_MS)) {
        digitalWrite(OUT1_PIN, LOW);
        digitalWrite(OUT2_PIN, LOW);
        outputsActive = false;
    }
}
// ---------------- I2C Register Helpers ----------------
static bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

static bool i2cReadRegs(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t len) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    uint8_t got = Wire.requestFrom(addr, len);
    if (got != len) return false;
    for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
    return true;
}

// ---------------- MPU9250 / MPU6500 Driver ----------------
static bool initImu() {
    for (uint8_t addr : { uint8_t(0x68), uint8_t(0x69) }) {
        uint8_t who = 0;
        if (i2cReadRegs(addr, 0x75, &who, 1) && (who == 0x71 || who == 0x70 || who == 0x73)) {
            mpuAddr = addr;
            i2cWriteReg(mpuAddr, 0x6B, 0x01); // Wake, PLL clock
            delay(10);
            i2cWriteReg(mpuAddr, 0x1C, 0x18); // Accel +/-16 g (2048 LSB/g)
            i2cWriteReg(mpuAddr, 0x1B, 0x18); // Gyro +/-2000 dps (16.4 LSB/dps)
            i2cWriteReg(mpuAddr, 0x1A, 0x03); // DLPF ~44 Hz
            return true;
        }
    }
    return false;
}

static void readImu() {
    if (!okImu) return;
    uint8_t b[14];
    if (!i2cReadRegs(mpuAddr, 0x3B, b, 14)) return;
    int16_t rawAx = int16_t((b[0] << 8) | b[1]);
    int16_t rawAy = int16_t((b[2] << 8) | b[3]);
    int16_t rawAz = int16_t((b[4] << 8) | b[5]);
    int16_t rawGx = int16_t((b[8] << 8) | b[9]);
    int16_t rawGy = int16_t((b[10] << 8) | b[11]);
    int16_t rawGz = int16_t((b[12] << 8) | b[13]);

    sample.axMg = int16_t((int32_t(rawAx) * 1000) / 2048);
    sample.ayMg = int16_t((int32_t(rawAy) * 1000) / 2048);
    sample.azMg = int16_t((int32_t(rawAz) * 1000) / 2048);

    sample.gxDps10 = int16_t((int32_t(rawGx) * 100) / 164);
    sample.gyDps10 = int16_t((int32_t(rawGy) * 100) / 164);
    sample.gzDps10 = int16_t((int32_t(rawGz) * 100) / 164);
}

// ---------------- GY-271 Auto-Detect (QMC5883L / HMC5883L) ----------------
static bool initMag() {
    uint8_t id = 0;
    // Check QMC5883L (0x0D)
    if (i2cReadRegs(0x0D, 0x0D, &id, 1)) {
        i2cWriteReg(0x0D, 0x0B, 0x01); // Set/Reset period
        i2cWriteReg(0x0D, 0x09, 0x1D); // Continuous, 200 Hz, 8G, OSR 512
        magType = MAG_QMC5883L;
        return true;
    }
    // Check HMC5883L (0x1E)
    if (i2cReadRegs(0x1E, 0x0A, &id, 1) && id == 'H') {
        i2cWriteReg(0x1E, 0x00, 0x70); // 8-avg, 15 Hz
        i2cWriteReg(0x1E, 0x01, 0x20); // Gain
        i2cWriteReg(0x1E, 0x02, 0x00); // Continuous
        magType = MAG_HMC5883L;
        return true;
    }
    magType = MAG_NONE;
    return false;
}

static void readMag() {
    if (!okMag) return;
    uint8_t b[6];
    if (magType == MAG_QMC5883L && i2cReadRegs(0x0D, 0x00, b, 6)) {
        sample.mx = int16_t((b[1] << 8) | b[0]);
        sample.my = int16_t((b[3] << 8) | b[2]);
        sample.mz = int16_t((b[5] << 8) | b[4]);
    } else if (magType == MAG_HMC5883L && i2cReadRegs(0x1E, 0x03, b, 6)) {
        // HMC5883L order: X, Z, Y
        sample.mx = int16_t((b[0] << 8) | b[1]);
        sample.mz = int16_t((b[2] << 8) | b[3]);
        sample.my = int16_t((b[4] << 8) | b[5]);
    }
}

// ---------------- W25Q128 Raw SPI Flash Driver ----------------
static void flashSelect(bool en) { digitalWrite(PIN_FLASH_CS, en ? LOW : HIGH); }

static uint8_t flashReadStatus() {
    flashSelect(true);
    spiFlash.transfer(0x05);
    uint8_t st = spiFlash.transfer(0x00);
    flashSelect(false);
    return st;
}

static void flashWaitBusy(uint32_t timeoutMs = 1000) {
    uint32_t t0 = millis();
    while ((flashReadStatus() & 0x01) && (millis() - t0 < timeoutMs)) {}
}

static void flashWriteEnable() {
    flashSelect(true);
    spiFlash.transfer(0x06);
    flashSelect(false);
}

static void flashReadBytes(uint32_t addr, uint8_t* buf, size_t len) {
    flashSelect(true);
    spiFlash.transfer(0x03);
    spiFlash.transfer((addr >> 16) & 0xFF);
    spiFlash.transfer((addr >> 8) & 0xFF);
    spiFlash.transfer(addr & 0xFF);
    for (size_t i = 0; i < len; i++) buf[i] = spiFlash.transfer(0x00);
    flashSelect(false);
}

static bool flashInit() {
    pinMode(PIN_FLASH_CS, OUTPUT);
    flashSelect(false);
    spiFlash.begin();
    spiFlash.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    flashSelect(true);
    spiFlash.transfer(0x9F); // JEDEC ID
    uint8_t mfg  = spiFlash.transfer(0x00);
    uint8_t type = spiFlash.transfer(0x00);
    uint8_t cap  = spiFlash.transfer(0x00);
    flashSelect(false);
    if (mfg != 0xEF || cap != 0x18) return false; // Winbond W25Q128 (0xEF 0x40 0x18)
    (void)type;

    // Scan linearly to find first erased slot (allows resuming after brownout)
    uint32_t lo = 0, hi = FLASH_CAPACITY_B / FLASH_RECORD_SIZE;
    while (lo < hi) {
        uint32_t mid = (lo + hi) / 2;
        uint32_t m = 0;
        flashReadBytes(mid * FLASH_RECORD_SIZE, reinterpret_cast<uint8_t*>(&m), 4);
        if (m == 0xFFFFFFFFu) hi = mid;
        else lo = mid + 1;
    }
    flashWriteAddr = lo * FLASH_RECORD_SIZE;
    return true;
}

static void flashAppendRecord(const FlashRecord& rec) {
    if (!okFlash || flashWriteAddr + FLASH_RECORD_SIZE > FLASH_CAPACITY_B) return;
    flashWriteEnable();
    flashSelect(true);
    spiFlash.transfer(0x02); // Page Program (records are 64-B aligned inside 256-B pages)
    spiFlash.transfer((flashWriteAddr >> 16) & 0xFF);
    spiFlash.transfer((flashWriteAddr >> 8) & 0xFF);
    spiFlash.transfer(flashWriteAddr & 0xFF);
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&rec);
    for (size_t i = 0; i < FLASH_RECORD_SIZE; i++) spiFlash.transfer(p[i]);
    flashSelect(false);
    flashWaitBusy(10);
    flashWriteAddr += FLASH_RECORD_SIZE;
}

static void flashChipErase() {
    if (!okFlash) return;
    Serial.println("ERASING W25Q128 (takes ~20-40 s)...");
    flashWriteEnable();
    flashSelect(true);
    spiFlash.transfer(0xC7);
    flashSelect(false);
    flashWaitBusy(60000);
    flashWriteAddr = 0;
    Serial.println("ERASE DONE.");
}

static void flashDumpCsv() {
    if (!okFlash) { Serial.println("ERR: Flash not detected"); return; }
    Serial.println("uptime_ms,state,flags,press_pa,temp_c,rel_alt_m,max_alt_m,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,mx,my,mz,lat,lon,sats,vbat_v");
    uint32_t count = flashWriteAddr / FLASH_RECORD_SIZE;
    FlashRecord r;
    for (uint32_t i = 0; i < count; i++) {
        flashReadBytes(i * FLASH_RECORD_SIZE, reinterpret_cast<uint8_t*>(&r), sizeof(r));
        if (r.magic != RECORD_MAGIC) continue;
        Serial.print(r.uptime_ms); Serial.print(',');
        Serial.print(r.state); Serial.print(',');
        Serial.print(r.flags); Serial.print(',');
        Serial.print(r.press_pa); Serial.print(',');
        Serial.print(r.temp_c_x100 / 100.0f, 2); Serial.print(',');
        Serial.print(r.rel_alt_cm / 100.0f, 2); Serial.print(',');
        Serial.print(r.max_alt_cm / 100.0f, 2); Serial.print(',');
        Serial.print(r.ax_mg / 1000.0f, 3); Serial.print(',');
        Serial.print(r.ay_mg / 1000.0f, 3); Serial.print(',');
        Serial.print(r.az_mg / 1000.0f, 3); Serial.print(',');
        Serial.print(r.gx_dps10 / 10.0f, 1); Serial.print(',');
        Serial.print(r.gy_dps10 / 10.0f, 1); Serial.print(',');
        Serial.print(r.gz_dps10 / 10.0f, 1); Serial.print(',');
        Serial.print(r.mx); Serial.print(',');
        Serial.print(r.my); Serial.print(',');
        Serial.print(r.mz); Serial.print(',');
        Serial.print(r.lat_e7 / 1e7, 7); Serial.print(',');
        Serial.print(r.lon_e7 / 1e7, 7); Serial.print(',');
        Serial.print(r.gps_sats); Serial.print(',');
        Serial.println(r.vbat_mv / 1000.0f, 2);
    }
    Serial.print("# END_DUMP records=");
    Serial.println(count);
}

// ---------------- MicroSD Setup & Logging ----------------
static bool initSd() {
    SdSpiConfig cfg(PIN_SD_CS, DEDICATED_SPI, SD_SCK_MHZ(8), &spiSd);
    if (!sd.begin(cfg)) return false;

    char fname[16];
    for (int i = 0; i < 1000; i++) {
        snprintf(fname, sizeof(fname), "/FLT_%03d.CSV", i);
        if (!sd.exists(fname)) {
            if (sdFile.open(fname, O_WRONLY | O_CREAT | O_APPEND)) {
                sdFile.println("uptime_ms,state,flags,press_pa,temp_c,rel_alt_m,max_alt_m,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,mx,my,mz,lat,lon,sats,vbat_v");
                sdFile.flush();
                return true;
            }
            return false;
        }
    }
    return false;
}

static void sdAppendRecord(const FlashRecord& r) {
    if (!okSd || !sdFile.isOpen()) return;
    sdFile.print(r.uptime_ms); sdFile.print(',');
    sdFile.print(r.state); sdFile.print(',');
    sdFile.print(r.flags); sdFile.print(',');
    sdFile.print(r.press_pa); sdFile.print(',');
    sdFile.print(r.temp_c_x100 / 100.0f, 2); sdFile.print(',');
    sdFile.print(r.rel_alt_cm / 100.0f, 2); sdFile.print(',');
    sdFile.print(r.max_alt_cm / 100.0f, 2); sdFile.print(',');
    sdFile.print(r.ax_mg / 1000.0f, 3); sdFile.print(',');
    sdFile.print(r.ay_mg / 1000.0f, 3); sdFile.print(',');
    sdFile.print(r.az_mg / 1000.0f, 3); sdFile.print(',');
    sdFile.print(r.gx_dps10 / 10.0f, 1); sdFile.print(',');
    sdFile.print(r.gy_dps10 / 10.0f, 1); sdFile.print(',');
    sdFile.print(r.gz_dps10 / 10.0f, 1); sdFile.print(',');
    sdFile.print(r.mx); sdFile.print(',');
    sdFile.print(r.my); sdFile.print(',');
    sdFile.print(r.mz); sdFile.print(',');
    sdFile.print(r.lat_e7 / 1e7, 7); sdFile.print(',');
    sdFile.print(r.lon_e7 / 1e7, 7); sdFile.print(',');
    sdFile.print(r.gps_sats); sdFile.print(',');
    sdFile.println(r.vbat_mv / 1000.0f, 2);

    static uint16_t flushCnt = 0;
    if (++flushCnt >= 25) { // Flush every ~0.5 s at 50 Hz
        sdFile.flush();
        flushCnt = 0;
    }
}

// ---------------- LoRa Telemetry ----------------
static uint8_t currentFlags() {
    uint8_t f = 0;
    if (okSd)            f |= FLAG_SD_OK;
    if (okFlash)         f |= FLAG_FLASH_OK;
    if (okBmp)           f |= FLAG_BMP_OK;
    if (okImu)           f |= FLAG_IMU_OK;
    if (okMag)           f |= FLAG_MAG_OK;
    if (apogeeConfirmed) f |= FLAG_APOGEE;
    return f;
}

static void sendTelemetry() {
    if (!okLoRa) return;
    FcTelemetryPayload pl{};
    pl.uptime_ms   = millis();
    pl.state       = static_cast<uint8_t>(fcState);
    pl.rel_alt_cm  = static_cast<int32_t>(lroundf(sample.relAltM * 100.0f));
    pl.max_alt_cm  = static_cast<int32_t>(lroundf(maxAltM * 100.0f));
    pl.press_pa    = static_cast<int32_t>(lroundf(sample.pressPa));
    pl.temp_c_x100 = static_cast<int16_t>(lroundf(sample.tempC * 100.0f));
    pl.ax_mg       = sample.axMg;
    pl.ay_mg       = sample.ayMg;
    pl.az_mg       = sample.azMg;
    pl.gx_dps10    = sample.gxDps10;
    pl.gy_dps10    = sample.gyDps10;
    pl.gz_dps10    = sample.gzDps10;
    pl.lat_e7      = sample.latE7;
    pl.lon_e7      = sample.lonE7;
    pl.gps_sats    = sample.sats;
    pl.vbat_mv     = sample.vbatMv;
    pl.flags       = currentFlags();

    uint8_t pkt[96];
    size_t n = apg_build_packet(pkt, sizeof(pkt), NODE_FC, NODE_GS, MSG_FC_TELEMETRY, telemSeq++, &pl, sizeof(pl));
    if (n > 0 && LoRa.beginPacket()) {
        LoRa.write(pkt, n);
        LoRa.endPacket(true); // non-blocking async TX
    }
}

// ---------------- Event Callback Stub ----------------
// Abstract software hook called ONCE when live altitude drops >= 5.0 m below
// the running peak altitude (maxAltM) for APOGEE_CONFIRM_SAMPLES consecutive reads.
static void onApogeeConfirmed() {
    apogeeConfirmed = true;
    fcState = FC_APOGEE_DETECTED;

    startOutputs();          // PC4 and PB1 HIGH for 5 s
    sendTelemetry();
    buzzBeep(150, 80, 2);    // your non-blocking version
}

// ---------------- Flight State Machine ----------------
static void updateFlightState() {
    const float accelMagG = sqrtf(
        (sample.axMg / 1000.0f) * (sample.axMg / 1000.0f) +
        (sample.ayMg / 1000.0f) * (sample.ayMg / 1000.0f) +
        (sample.azMg / 1000.0f) * (sample.azMg / 1000.0f)
    );

    switch (fcState) {
        case FC_PAD_IDLE:
            if (sample.relAltM > LAUNCH_ALT_TRIG_M || (okImu && accelMagG > LAUNCH_ACCEL_TRIG_G)) {
                if (++launchConfirmCnt >= LAUNCH_CONFIRM_SAMPLES) {
                    fcState = FC_BOOST;
                    maxAltM = sample.relAltM;
                    apogeeConfirmCnt = 0;
                }
            } else {
                launchConfirmCnt = 0;
            }
            break;

        case FC_BOOST:
        case FC_COAST:
            // Update running peak altitude whenever the vehicle climbs higher.
            if (sample.relAltM > maxAltM) {
                maxAltM = sample.relAltM;
                apogeeConfirmCnt = 0;
            }
            // Transition to COAST once acceleration drops back near/below 1.2 g.
            if (fcState == FC_BOOST && (!okImu || accelMagG < 1.2f) && sample.relAltM > LAUNCH_ALT_TRIG_M) {
                fcState = FC_COAST;
            }
            // Dynamic apogee-drop detection: no preset target altitude needed.
            // If altitude climbs back within 5 m of maxAltM before confirmation, counter resets.
            if (fcState == FC_COAST && (maxAltM - sample.relAltM) >= APOGEE_DROP_M) {
                if (++apogeeConfirmCnt >= APOGEE_CONFIRM_SAMPLES) {
                    onApogeeConfirmed();
                }
            } else {
                apogeeConfirmCnt = 0;
            }
            break;

        case FC_APOGEE_DETECTED:
            fcState = FC_DESCENT;
            landedStartMs = millis();
            landedRefAltM = sample.relAltM;
            break;

        case FC_DESCENT:
            if (fabsf(sample.relAltM - landedRefAltM) >= LANDED_ALT_BAND_M) {
                landedRefAltM = sample.relAltM;   // still moving: restart timer
                landedStartMs = millis();
            } else if (millis() - landedStartMs >= LANDED_HOLD_MS) {
                fcState = FC_LANDED;
            }
            break;

        case FC_LANDED:
            if (millis() - lastBeaconMs >= 3000) {
                lastBeaconMs = millis();
                buzzBeep(100);
            }
            break;
    }

    lastAltM = sample.relAltM;
}

// ---------------- USB-C Serial Command Handler ----------------
static void handleUsbCmd(const char* cmd) {
    if (strcmp(cmd, "INFO") == 0) {
        Serial.print("APOGEE3 FC | state="); Serial.print(fcState);
        Serial.print(" flags=0x"); Serial.print(currentFlags(), HEX);
        Serial.print(" rel_alt_m="); Serial.print(sample.relAltM, 2);
        Serial.print(" max_alt_m="); Serial.print(maxAltM, 2);
        Serial.print(" vbat_v="); Serial.print(sample.vbatMv / 1000.0f, 2);
        Serial.print(" flash_records="); Serial.print(flashWriteAddr / FLASH_RECORD_SIZE);
        Serial.print("/"); Serial.println(FLASH_CAPACITY_B / FLASH_RECORD_SIZE);
    } else if (strcmp(cmd, "DUMP") == 0) {
        flashDumpCsv();
    } else if (strcmp(cmd, "ERASE") == 0) {
        flashChipErase();
    } else if (strcmp(cmd, "PING") == 0) {
        Serial.println("PONG");
    } else if (strlen(cmd) > 0) {
        Serial.println("Commands: INFO | DUMP | ERASE | PING");
    }
}

static void pollUsbCommands() {
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r' || c == '\n') {
            usbCmdBuf[usbCmdLen] = '\0';
            if (usbCmdLen > 0) handleUsbCmd(usbCmdBuf);
            usbCmdLen = 0;
        } else if (usbCmdLen + 1 < sizeof(usbCmdBuf)) {
            usbCmdBuf[usbCmdLen++] = (c >= 'a' && c <= 'z') ? char(c - 32) : c;
        }
    }
}

// ---------------- Setup & Loop ----------------
void setup() {
    initOutputs();
    pinMode(PIN_BUZZ, OUTPUT);
    digitalWrite(PIN_BUZZ, LOW);
    pinMode(PIN_USB_VBUS, INPUT_PULLDOWN); // Prevents floating PA9 when USB-C is unplugged
    pinMode(PIN_MPU_INT, INPUT);
    pinMode(PIN_BMP_INT, INPUT);

    analogReadResolution(12);
    Serial.begin(115200);
    gpsSerial.begin(9600);

    Wire.setSCL(PIN_I2C_SCL);
    Wire.setSDA(PIN_I2C_SDA);
    Wire.begin();
    Wire.setClock(400000);

    // Sensors
    okBmp = bmp.begin_I2C(0x76, &Wire) || bmp.begin_I2C(0x77, &Wire);
    if (okBmp) {
        bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_4X);
        bmp.setPressureOversampling(BMP3_OVERSAMPLING_8X);
        bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
        bmp.setOutputDataRate(BMP3_ODR_50_HZ);
        float sum = 0.0f;
        uint8_t valid = 0;
        for (int i = 0; i < 30; i++) {
            if (bmp.performReading()) {
                sum += bmp.readAltitude(1013.25f);
                valid++;
            }
            delay(20);
        }
        if (valid > 0) baseAltM = sum / valid;
    }

    okImu = initImu();
    okMag = initMag();

    // Storage
    okFlash = flashInit();
    okSd    = initSd();

    // LoRa (SPI1)
    SPI.setMISO(PIN_LORA_MISO);
    SPI.setMOSI(PIN_LORA_MOSI);
    SPI.setSCLK(PIN_LORA_SCK);
    LoRa.setSPI(SPI);
    LoRa.setPins(PIN_LORA_NSS, PIN_LORA_RST, PIN_LORA_DIO0);
    okLoRa = LoRa.begin(APG_LORA_FREQ_HZ);
    if (okLoRa) {
        LoRa.setSyncWord(APG_SYNC_WORD);
        LoRa.setSpreadingFactor(7);
        LoRa.setSignalBandwidth(125E3);
        LoRa.setTxPower(17);
    }

    // Boot chirp: 2 short beeps = healthy core sensors/storage, 1 long = check INFO
    if (okBmp && okImu && okLoRa) buzzBeep(80, 80, 2);
    else buzzBeep(300, 100, 1);
}

void loop() {
    updateBuzzer();
    updateOutputs();   // turns PC4 and PB1 off after 5 s

    while (gpsSerial.available()) {
        gps.encode(gpsSerial.read());
    }
    pollUsbCommands();

    const uint32_t now = millis();
    if (now - lastLogMs >= LOG_INTERVAL_MS) {
        lastLogMs = now;

        if (okBmp && bmp.performReading()) {
            sample.pressPa = bmp.pressure;
            sample.tempC   = bmp.temperature;
            sample.absAltM = 44330.0f * (1.0f - powf(sample.pressPa / 101325.0f, 0.1903f));
            sample.relAltM = sample.absAltM - baseAltM;
        }
        readImu();
        readMag();

        if (gps.location.isValid()) {
            sample.latE7 = static_cast<int32_t>(lround(gps.location.lat() * 1e7));
            sample.lonE7 = static_cast<int32_t>(lround(gps.location.lng() * 1e7));
        }
        sample.sats = static_cast<uint8_t>(gps.satellites.value());

        const uint32_t adcRaw = analogRead(PIN_VBAT_ADC);
        const float vAdc = (adcRaw / 4095.0f) * 3.3f;
        sample.vbatMv = static_cast<uint16_t>(lroundf(vAdc * VBAT_DIV_RATIO * 1000.0f));

        updateFlightState();

        FlashRecord rec{};
        rec.magic       = RECORD_MAGIC;
        rec.uptime_ms   = now;
        rec.state       = static_cast<uint8_t>(fcState);
        rec.flags       = currentFlags();
        rec.press_pa    = static_cast<int32_t>(lroundf(sample.pressPa));
        rec.temp_c_x100 = static_cast<int16_t>(lroundf(sample.tempC * 100.0f));
        rec.rel_alt_cm  = static_cast<int32_t>(lroundf(sample.relAltM * 100.0f));
        rec.max_alt_cm  = static_cast<int32_t>(lroundf(maxAltM * 100.0f));
        rec.ax_mg       = sample.axMg;
        rec.ay_mg       = sample.ayMg;
        rec.az_mg       = sample.azMg;
        rec.gx_dps10    = sample.gxDps10;
        rec.gy_dps10    = sample.gyDps10;
        rec.gz_dps10    = sample.gzDps10;
        rec.mx          = sample.mx;
        rec.my          = sample.my;
        rec.mz          = sample.mz;
        rec.lat_e7      = sample.latE7;
        rec.lon_e7      = sample.lonE7;
        rec.gps_sats    = sample.sats;
        rec.vbat_mv     = sample.vbatMv;

        flashAppendRecord(rec);
        sdAppendRecord(rec);
    }

    if (now - lastTelemMs >= TELEM_INTERVAL_MS) {
        lastTelemMs = now;
        sendTelemetry();
    }
}