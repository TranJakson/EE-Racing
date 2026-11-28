#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>

// ============================================================================
// 1. SO DO CHAN GPIO & DIA CHI I2C (3x Cam bien Laser VL53L0X)
// ============================================================================
constexpr uint8_t PIN_I2C_SDA      = 21;
constexpr uint8_t PIN_I2C_SCL      = 22;

constexpr uint8_t PIN_XSHUT_LEFT   = 16;
constexpr uint8_t PIN_XSHUT_FRONT  = 15;
constexpr uint8_t PIN_XSHUT_RIGHT  = 4;

constexpr uint8_t ADDR_TOF_LEFT    = 0x30;
constexpr uint8_t ADDR_TOF_FRONT   = 0x31;
constexpr uint8_t ADDR_TOF_RIGHT   = 0x32;
constexpr uint8_t ADDR_TOF_DEFAULT = 0x29;

// ============================================================================
// 2. THONG SO TINH CHINH (Sua cac thong so tai day)
// ============================================================================
constexpr uint32_t DEFAULT_I2C_FREQ_HZ  = 100000; // 100 kHz cho on dinh tren breadboard (doi 400 kHz bang phim '4')
constexpr uint16_t TOF_TIMEOUT_MS       = 500;    // Timeout cho moi lan doc/khoi tao
constexpr uint32_t TOF_TIMING_BUDGET_US = 33000;  // 33 ms/mau (can bang toc do va do chinh xac)
constexpr uint16_t TOF_MAX_RANGE_MM     = 1200;   // Vuot nguong nay coi nhu FAR (trong duong)
constexpr uint16_t WALL_THRESHOLD_MM    = 120;    // Nguong phat hien tuong me cung (mm)
constexpr uint32_t PRINT_PERIOD_MS      = 200;    // Chu ky in thong so (ms)

// ============================================================================
// 3. KHOI TAO & CHAN DOAN XSHUT / I2C
// ============================================================================
enum TofSide : uint8_t {
    TOF_LEFT  = 0,
    TOF_FRONT = 1,
    TOF_RIGHT = 2
};

struct TofChannel {
    VL53L0X*    dev;
    uint8_t     xshutPin;
    uint8_t     addr;
    const char* name;
};

VL53L0X tofLeft, tofFront, tofRight;
bool     tofOk[3]    = {false, false, false};
uint32_t g_i2cFreqHz = DEFAULT_I2C_FREQ_HZ;

TofChannel g_channels[3] = {
    {&tofLeft,  PIN_XSHUT_LEFT,  ADDR_TOF_LEFT,  "LEFT"},
    {&tofFront, PIN_XSHUT_FRONT, ADDR_TOF_FRONT, "FRONT"},
    {&tofRight, PIN_XSHUT_RIGHT, ADDR_TOF_RIGHT, "RIGHT"},
};

// Quet toan bo dia chi I2C dang phan hoi tren bus (0x08..0x77)
int scanI2C(bool verbose) {
    int count = 0;
    if (verbose) Serial.print("[I2C SCAN] Found:");
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            if (verbose) Serial.printf(" 0x%02X", addr);
            ++count;
        }
    }
    if (verbose) {
        if (count == 0) Serial.print(" (none)");
        Serial.println();
    }
    return count;
}

bool probeDefaultAddr() {
    Wire.beginTransmission(ADDR_TOF_DEFAULT);
    return Wire.endTransmission() == 0;
}

uint8_t readReg8(uint8_t i2cAddr, uint8_t reg) {
    Wire.beginTransmission(i2cAddr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return 0xFF;
    if (Wire.requestFrom(i2cAddr, static_cast<uint8_t>(1)) != 1) return 0xFF;
    return static_cast<uint8_t>(Wire.read());
}

uint16_t readReg16Addr16(uint8_t i2cAddr, uint16_t reg16) {
    Wire.beginTransmission(i2cAddr);
    Wire.write(static_cast<uint8_t>(reg16 >> 8));
    Wire.write(static_cast<uint8_t>(reg16 & 0xFF));
    if (Wire.endTransmission(false) != 0) return 0xFFFF;
    if (Wire.requestFrom(i2cAddr, static_cast<uint8_t>(2)) != 2) return 0xFFFF;
    uint16_t hi = static_cast<uint16_t>(Wire.read());
    uint16_t lo = static_cast<uint16_t>(Wire.read());
    return (hi << 8) | lo;
}

// Keo ca 3 chan XSHUT xuong LOW de tat toan bo cam bien truoc khi cap dia chi
void pullAllXshutLow() {
    pinMode(PIN_XSHUT_LEFT,  OUTPUT);
    pinMode(PIN_XSHUT_FRONT, OUTPUT);
    pinMode(PIN_XSHUT_RIGHT, OUTPUT);

    digitalWrite(PIN_XSHUT_LEFT,  LOW);
    digitalWrite(PIN_XSHUT_FRONT, LOW);
    digitalWrite(PIN_XSHUT_RIGHT, LOW);
}

bool initSingleTof(VL53L0X& dev, uint8_t xshutPin, uint8_t addr, const char* name) {
    digitalWrite(xshutPin, HIGH);
    delay(30);
    dev.setTimeout(TOF_TIMEOUT_MS);
    if (!dev.init()) {
        uint8_t id = readReg8(ADDR_TOF_DEFAULT, 0xC0);
        Serial.printf("[INIT] FAIL: %-5s (GPIO %u) | ID=0x%02X | i2c_err=%u | timeout=%s\n",
                      name, xshutPin, id, dev.last_status,
                      dev.timeoutOccurred() ? "YES" : "NO");
        // Keo xuong LOW de cam bien loi khong tranh dia chi 0x29
        digitalWrite(xshutPin, LOW);
        return false;
    }
    dev.setAddress(addr);
    dev.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
    Serial.printf("[INIT] OK  : %-5s (GPIO %2u) -> 0x%02X\n", name, xshutPin, addr);
    return true;
}

// Chay 4 buoc chan doan XSHUT/I2C va khoi tao lan luot 3 cam bien
void runTofDiagnosticsAndInit() {
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(g_i2cFreqHz);

    Serial.println(F("\n========================================================"));
    Serial.printf("3x VL53L0X Diagnostics | I2C=%lu Hz | XSHUT L=%u F=%u R=%u\n",
                  static_cast<unsigned long>(g_i2cFreqHz),
                  PIN_XSHUT_LEFT, PIN_XSHUT_FRONT, PIN_XSHUT_RIGHT);
    Serial.println(F("========================================================"));

    // Check 1: Tat ca 3 XSHUT LOW -> bus I2C phai trong hoan toan
    pullAllXshutLow();
    delay(50);
    Serial.println(F("[CHECK 1] All XSHUT LOW:"));
    int foundWhileLow = scanI2C(true);
    if (foundWhileLow > 0) {
        Serial.println(F("[WARN] Van thay thiet bi du XSHUT=LOW! Kiem tra lai day XSHUT hoac cam nham GPIO1."));
    } else {
        Serial.println(F("[OK] Bus sach khi tat ca XSHUT=LOW."));
    }

    // Check 2: Bat rieng tung cam bien de kiem tra phan hoi 0x29 & Model ID
    Serial.println(F("[CHECK 2] Individual XSHUT probe (expect 0x29):"));
    for (int i = 0; i < 3; ++i) {
        digitalWrite(g_channels[i].xshutPin, HIGH);
        delay(30);
        if (probeDefaultAddr()) {
            uint8_t modelId = readReg8(ADDR_TOF_DEFAULT, 0xC0);
            uint8_t revId   = readReg8(ADDR_TOF_DEFAULT, 0xC2);
            Serial.printf("  [PROBE] %-5s (GPIO %2u): FOUND 0x29 | ID(0xC0)=0x%02X REV(0xC2)=0x%02X\n",
                          g_channels[i].name, g_channels[i].xshutPin, modelId, revId);
            if (modelId != 0xEE) {
                uint16_t l1xId = readReg16Addr16(ADDR_TOF_DEFAULT, 0x010F);
                Serial.printf("    -> [HINT] Khong phai VL53L0X (can 0xEE)! Check VL53L1X (0x010F)=0x%04X%s\n",
                              l1xId, (l1xId == 0xEACC) ? " (DAY LA VL53L1X!)" : "");
            }
        } else {
            Serial.printf("  [PROBE] %-5s (GPIO %2u): NOT FOUND\n",
                          g_channels[i].name, g_channels[i].xshutPin);
        }
        digitalWrite(g_channels[i].xshutPin, LOW);
        delay(25);
    }

    // Check 3: Khoi tao tuan tu va cap dia chi rieng (0x30, 0x31, 0x32)
    Serial.println(F("[CHECK 3] Sequential init & address assignment:"));
    pullAllXshutLow();
    delay(50);
    tofLeft  = VL53L0X();
    tofFront = VL53L0X();
    tofRight = VL53L0X();

    for (int i = 0; i < 3; ++i) {
        tofOk[i] = initSingleTof(*g_channels[i].dev,
                                 g_channels[i].xshutPin,
                                 g_channels[i].addr,
                                 g_channels[i].name);
    }

    // Chi bat che do do lien tuc sau khi ca 3 con da init() xong
    for (int i = 0; i < 3; ++i) {
        if (tofOk[i]) {
            g_channels[i].dev->startContinuous();
        }
    }

    // Check 4: Quet lai bus I2C lan cuoi
    Serial.println(F("[CHECK 4] Final I2C bus scan (expect 0x30 0x31 0x32):"));
    scanI2C(true);
}

// ============================================================================
// 4. HAM DOC KHOANG CACH & PHAT HIEN TUONG
// ============================================================================
/*
 * Doc khoang cach (mm) tu cam bien chi dinh:
 *   > 0  : Khoang cach hop le (mm)
 *  -1    : Cam bien chua khoi tao / tat (OFF)
 *  -2    : Mat phan hoi / timeout (TMO)
 *  -3    : Vuot tam do TOF_MAX_RANGE_MM (FAR)
 */
int16_t docKhoangCachMm(TofSide side) {
    const uint8_t idx = static_cast<uint8_t>(side);
    if (idx >= 3 || !tofOk[idx]) return -1;

    VL53L0X& dev = *g_channels[idx].dev;
    uint16_t mm  = dev.readRangeContinuousMillimeters();
    if (dev.timeoutOccurred()) return -2;
    if (mm == 0 || mm > TOF_MAX_RANGE_MM) return -3;
    return static_cast<int16_t>(mm);
}

inline bool isWallFromMm(int16_t mm, uint16_t nguongMm = WALL_THRESHOLD_MM) {
    return (mm > 0) && (static_cast<uint16_t>(mm) <= nguongMm);
}

// Kiem tra co tuong o huong side hay khong (mac dinh <= WALL_THRESHOLD_MM)
bool coTuong(TofSide side, uint16_t nguongMm = WALL_THRESHOLD_MM) {
    return isWallFromMm(docKhoangCachMm(side), nguongMm);
}

void formatTofReading(int16_t mm, char* buf, size_t bufSize) {
    if (mm == -1)      snprintf(buf, bufSize, " OFF");
    else if (mm == -2) snprintf(buf, bufSize, " TMO");
    else if (mm == -3) snprintf(buf, bufSize, " FAR");
    else               snprintf(buf, bufSize, "%4d", mm);
}

void printTofTelemetry() {
    const int16_t dL = docKhoangCachMm(TOF_LEFT);
    const int16_t dF = docKhoangCachMm(TOF_FRONT);
    const int16_t dR = docKhoangCachMm(TOF_RIGHT);

    char sL[8], sF[8], sR[8];
    formatTofReading(dL, sL, sizeof(sL));
    formatTofReading(dF, sF, sizeof(sF));
    formatTofReading(dR, sR, sizeof(sR));

    Serial.printf("ToF(mm) | L:%s | F:%s | R:%s || Tuong(<=%umm): L:%c F:%c R:%c\n",
                  sL, sF, sR,
                  WALL_THRESHOLD_MM,
                  isWallFromMm(dL) ? 'W' : '.',
                  isWallFromMm(dF) ? 'W' : '.',
                  isWallFromMm(dR) ? 'W' : '.');
}

// ============================================================================
// 5. GIAO DIEN LENH SERIAL MONITOR (115200 baud)
// ============================================================================
bool     g_liveStream = true;
uint32_t g_lastPrintMs = 0;

void printHelp() {
    Serial.println(F("\n--- Lenh Serial Test 3x VL53L0X (115200 baud) ---"));
    Serial.println(F("  t / r : Chay lai 4 buoc chan doan XSHUT + I2C & khoi tao lai"));
    Serial.println(F("  s     : Quet dia chi I2C hien tai"));
    Serial.println(F("  1 / 4 : Doi toc do I2C = 100 kHz / 400 kHz & khoi tao lai"));
    Serial.println(F("  v     : Tam dung / bat lai in lien tuc (de doc log chan doan)"));
    Serial.println(F("  c     : Doc & in khoang cach 1 lan duy nhat"));
    Serial.println(F("  h     : Hien lai menu nay\n"));
}

void handleCommand(char c) {
    switch (c) {
        case 't': case 'T':
        case 'r': case 'R':
            runTofDiagnosticsAndInit();
            break;
        case 's': case 'S':
            scanI2C(true);
            break;
        case '1':
            g_i2cFreqHz = 100000;
            runTofDiagnosticsAndInit();
            break;
        case '4':
            g_i2cFreqHz = 400000;
            runTofDiagnosticsAndInit();
            break;
        case 'v': case 'V':
            g_liveStream = !g_liveStream;
            Serial.printf("[CMD] In lien tuc: %s\n", g_liveStream ? "ON" : "OFF (go 'c' de doc 1 lan)");
            break;
        case 'c': case 'C':
            printTofTelemetry();
            break;
        case 'h': case 'H':
            printHelp();
            break;
        default:
            break;
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    runTofDiagnosticsAndInit();
    printHelp();
    g_lastPrintMs = millis();
}

void loop() {
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c != '\r' && c != '\n' && c != ' ' && c != '\t') {
            handleCommand(c);
        }
    }

    const uint32_t now = millis();
    if (g_liveStream && (now - g_lastPrintMs >= PRINT_PERIOD_MS)) {
        g_lastPrintMs = now;
        printTofTelemetry();
    }
}
