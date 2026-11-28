#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <driver/gpio.h>
#include <math.h>

// ============================================================================
// 1. PINOUT (Identical to esp32_maze_solver — no rewiring needed later!)
// ============================================================================
constexpr uint8_t PIN_I2C_SDA     = 21;
constexpr uint8_t PIN_I2C_SCL     = 22;
constexpr uint32_t I2C_FREQ_HZ    = 400000;

constexpr uint8_t PIN_XSHUT_LEFT  = 16;
constexpr uint8_t PIN_XSHUT_FRONT = 15;
constexpr uint8_t PIN_XSHUT_RIGHT = 4;

constexpr uint8_t ADDR_TOF_LEFT   = 0x30;
constexpr uint8_t ADDR_TOF_FRONT  = 0x31;
constexpr uint8_t ADDR_TOF_RIGHT  = 0x32;

constexpr uint8_t PIN_MOTOR_STBY  = 13;
constexpr uint8_t PIN_MOTOR_PWMA  = 25;
constexpr uint8_t PIN_MOTOR_AIN1  = 26;
constexpr uint8_t PIN_MOTOR_AIN2  = 27;
constexpr uint8_t PIN_MOTOR_PWMB  = 14;
constexpr uint8_t PIN_MOTOR_BIN1  = 32;
constexpr uint8_t PIN_MOTOR_BIN2  = 33;

// Encoders (power encoder VCC from 3.3V!)
constexpr uint8_t PIN_ENC_A_CH1   = 18;
constexpr uint8_t PIN_ENC_A_CH2   = 19;
constexpr uint8_t PIN_ENC_B_CH1   = 23;
constexpr uint8_t PIN_ENC_B_CH2   = 5;

// ============================================================================
// 2. POLARITY & GA12-N20 6VDC 300 RPM + 44mm WHEEL CONSTANTS
// ============================================================================
constexpr bool MOTOR_A_INVERT = false;
constexpr bool MOTOR_B_INVERT = false;
constexpr bool ENC_A_INVERT   = false;
constexpr bool ENC_B_INVERT   = false;

constexpr float WHEEL_DIAMETER_MM      = 44.0f;
constexpr float WHEEL_CIRCUMFERENCE_MM = 3.14159265f * WHEEL_DIAMETER_MM; // 138.23 mm
constexpr float MOTOR_GEAR_RATIO       = 50.0f;
constexpr float ENCODER_PPR_MOTOR      = 7.0f;  // Change to 3.0f if 1 rev = ~600 ticks
constexpr float ENCODER_CPR_WHEEL      = ENCODER_PPR_MOTOR * 4.0f * MOTOR_GEAR_RATIO; // 1400 ticks/rev
constexpr float TICKS_PER_MM           = ENCODER_CPR_WHEEL / WHEEL_CIRCUMFERENCE_MM;

constexpr uint32_t PWM_FREQ_HZ         = 20000;
constexpr uint8_t  PWM_RES_BITS        = 8;
constexpr uint8_t  PWM_CH_A            = 0;
constexpr uint8_t  PWM_CH_B            = 1;
constexpr int      MAX_PWM             = 185; // 185/255 (~72.5%) caps 8.4V full-charge 2S LiPo near ~6.1V for 6V GA12-N20
constexpr int      MIN_PWM             = 60;

// ============================================================================
// 3. 4x QUADRATURE ENCODERS (IRAM_ATTR ISRs + portMUX)
// ============================================================================
constexpr int8_t QEM_TABLE[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
};

portMUX_TYPE g_encMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t g_ticksA = 0;
volatile int32_t g_ticksB = 0;
volatile uint8_t g_stateA = 0;
volatile uint8_t g_stateB = 0;

inline uint8_t readEncA() {
    return (static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_A_CH1))) << 1) |
            static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_A_CH2)));
}

inline uint8_t readEncB() {
    return (static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_B_CH1))) << 1) |
            static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_B_CH2)));
}

void IRAM_ATTR isrEncA() {
    uint8_t curr = readEncA();
    portENTER_CRITICAL_ISR(&g_encMux);
    uint8_t idx = ((g_stateA & 0x03) << 2) | curr;
    g_ticksA += ENC_A_INVERT ? -QEM_TABLE[idx] : QEM_TABLE[idx];
    g_stateA = curr;
    portEXIT_CRITICAL_ISR(&g_encMux);
}

void IRAM_ATTR isrEncB() {
    uint8_t curr = readEncB();
    portENTER_CRITICAL_ISR(&g_encMux);
    uint8_t idx = ((g_stateB & 0x03) << 2) | curr;
    g_ticksB += ENC_B_INVERT ? -QEM_TABLE[idx] : QEM_TABLE[idx];
    g_stateB = curr;
    portEXIT_CRITICAL_ISR(&g_encMux);
}

void initEncoders() {
    pinMode(PIN_ENC_A_CH1, INPUT_PULLUP);
    pinMode(PIN_ENC_A_CH2, INPUT_PULLUP);
    pinMode(PIN_ENC_B_CH1, INPUT_PULLUP);
    pinMode(PIN_ENC_B_CH2, INPUT_PULLUP);

    g_stateA = readEncA();
    g_stateB = readEncB();

    attachInterrupt(digitalPinToInterrupt(PIN_ENC_A_CH1), isrEncA, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_A_CH2), isrEncA, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_B_CH1), isrEncB, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_B_CH2), isrEncB, CHANGE);
}

int32_t getTicksA() {
    portENTER_CRITICAL(&g_encMux);
    int32_t v = g_ticksA;
    portEXIT_CRITICAL(&g_encMux);
    return v;
}

int32_t getTicksB() {
    portENTER_CRITICAL(&g_encMux);
    int32_t v = g_ticksB;
    portEXIT_CRITICAL(&g_encMux);
    return v;
}

void resetEncoders() {
    portENTER_CRITICAL(&g_encMux);
    g_ticksA = 0;
    g_ticksB = 0;
    portEXIT_CRITICAL(&g_encMux);
}

// ============================================================================
// 4. TB6612FNG MOTOR DRIVER (Arduino-ESP32 Core 2.x & 3.x compatible)
// ============================================================================
void initMotors() {
    pinMode(PIN_MOTOR_STBY, OUTPUT);
    pinMode(PIN_MOTOR_AIN1, OUTPUT);
    pinMode(PIN_MOTOR_AIN2, OUTPUT);
    pinMode(PIN_MOTOR_BIN1, OUTPUT);
    pinMode(PIN_MOTOR_BIN2, OUTPUT);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_MOTOR_PWMA, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttach(PIN_MOTOR_PWMB, PWM_FREQ_HZ, PWM_RES_BITS);
#else
    ledcSetup(PWM_CH_A, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcSetup(PWM_CH_B, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(PIN_MOTOR_PWMA, PWM_CH_A);
    ledcAttachPin(PIN_MOTOR_PWMB, PWM_CH_B);
#endif

    digitalWrite(PIN_MOTOR_STBY, HIGH);
}

void writeMotorChannel(uint8_t in1, uint8_t in2, uint8_t pwmPin, uint8_t pwmCh, int pwm) {
    pwm = constrain(pwm, -MAX_PWM, MAX_PWM);
    if (pwm > 0) {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
    } else if (pwm < 0) {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
        pwm = -pwm;
    } else {
        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);
    }

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)pwmCh;
    ledcWrite(pwmPin, static_cast<uint32_t>(pwm));
#else
    (void)pwmPin;
    ledcWrite(pwmCh, static_cast<uint32_t>(pwm));
#endif
}

void setMotorA(int pwm) {
    if (MOTOR_A_INVERT) pwm = -pwm;
    writeMotorChannel(PIN_MOTOR_AIN1, PIN_MOTOR_AIN2, PIN_MOTOR_PWMA, PWM_CH_A, pwm);
}

void setMotorB(int pwm) {
    if (MOTOR_B_INVERT) pwm = -pwm;
    writeMotorChannel(PIN_MOTOR_BIN1, PIN_MOTOR_BIN2, PIN_MOTOR_PWMB, PWM_CH_B, pwm);
}

void coastMotors() {
    setMotorA(0);
    setMotorB(0);
}

void brakeMotors(uint16_t ms = 50) {
    digitalWrite(PIN_MOTOR_AIN1, HIGH);
    digitalWrite(PIN_MOTOR_AIN2, HIGH);
    digitalWrite(PIN_MOTOR_BIN1, HIGH);
    digitalWrite(PIN_MOTOR_BIN2, HIGH);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(PIN_MOTOR_PWMA, 255);
    ledcWrite(PIN_MOTOR_PWMB, 255);
#else
    ledcWrite(PWM_CH_A, 255);
    ledcWrite(PWM_CH_B, 255);
#endif

    if (ms > 0) delay(ms);
    coastMotors();
}

// ============================================================================
// 5. 3x VL53L0X LASER SENSORS (I2C + XSHUT)
// ============================================================================
VL53L0X tofLeft, tofFront, tofRight;
bool tofOk[3] = {false, false, false};

bool initSingleTof(VL53L0X& dev, uint8_t xshutPin, uint8_t addr, const char* name) {
    digitalWrite(xshutPin, HIGH);
    delay(15);
    dev.setTimeout(50);
    if (!dev.init()) {
        Serial.printf("[ToF] FAIL: %s (XSHUT GPIO %u)\n", name, xshutPin);
        return false;
    }
    dev.setAddress(addr);
    dev.setMeasurementTimingBudget(20000);
    dev.startContinuous();
    Serial.printf("[ToF] OK  : %s -> 0x%02X\n", name, addr);
    return true;
}

void initLasers() {
    pinMode(PIN_XSHUT_LEFT, OUTPUT);
    pinMode(PIN_XSHUT_FRONT, OUTPUT);
    pinMode(PIN_XSHUT_RIGHT, OUTPUT);

    digitalWrite(PIN_XSHUT_LEFT, LOW);
    digitalWrite(PIN_XSHUT_FRONT, LOW);
    digitalWrite(PIN_XSHUT_RIGHT, LOW);
    delay(15);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(I2C_FREQ_HZ);

    tofOk[0] = initSingleTof(tofLeft,  PIN_XSHUT_LEFT,  ADDR_TOF_LEFT,  "LEFT");
    tofOk[1] = initSingleTof(tofFront, PIN_XSHUT_FRONT, ADDR_TOF_FRONT, "FRONT");
    tofOk[2] = initSingleTof(tofRight, PIN_XSHUT_RIGHT, ADDR_TOF_RIGHT, "RIGHT");
}

bool readSingleTof(VL53L0X& dev, bool enabled, uint16_t& outMm) {
    if (!enabled) return false;
    uint16_t mm = dev.readRangeContinuousMillimeters();
    if (dev.timeoutOccurred() || mm == 0 || mm > 1200) return false;
    outMm = mm;
    return true;
}

// ============================================================================
// 6. APPLICATION STATE & SERIAL CLI
// ============================================================================
enum MotorSelect : uint8_t { SEL_A = 0, SEL_B, SEL_BOTH };

MotorSelect motorSelect  = SEL_A; // Default: test Motor A + Encoder A
int         targetPwm    = 120;
int         runDir       = 0;     // 0 = stopped, +1 = forward, -1 = reverse
bool        oneRevActive = false;

uint32_t lastPrintMs = 0;
int32_t  prevTicksA  = 0;
int32_t  prevTicksB  = 0;

void applyMotorOutput() {
    const int cmd = runDir * targetPwm;
    if (motorSelect == SEL_A) {
        setMotorA(cmd);
        setMotorB(0);
    } else if (motorSelect == SEL_B) {
        setMotorA(0);
        setMotorB(cmd);
    } else {
        setMotorA(cmd);
        setMotorB(cmd);
    }
}

void printHelp() {
    Serial.println(F("\n=== Step 1: Motor + Encoder + 3x VL53L0X Test ==="));
    Serial.println(F("  w : Forward   | s : Reverse   | x : Stop / Brake"));
    Serial.println(F("  + : PWM +20   | - : PWM -20   (range 60..185)"));
    Serial.println(F("  1 : Run 1 wheel revolution (138.2 mm) & auto-stop"));
    Serial.println(F("  r : Reset encoder ticks to 0"));
    Serial.println(F("  a : Select Motor A (default) | b : Motor B | d : Both A+B"));
    Serial.println(F("  h : Show this menu\n"));
}

void handleCommand(char c) {
    switch (c) {
        case 'w': case 'W':
            oneRevActive = false;
            runDir = 1;
            applyMotorOutput();
            Serial.printf("[CMD] Forward PWM=%d\n", targetPwm);
            break;
        case 's': case 'S':
            oneRevActive = false;
            runDir = -1;
            applyMotorOutput();
            Serial.printf("[CMD] Reverse PWM=%d\n", targetPwm);
            break;
        case 'x': case 'X':
            oneRevActive = false;
            runDir = 0;
            brakeMotors(50);
            Serial.println(F("[CMD] Brake / Stopped"));
            break;
        case '+': case '=':
            targetPwm = constrain(targetPwm + 20, MIN_PWM, MAX_PWM);
            if (runDir != 0) applyMotorOutput();
            Serial.printf("[CMD] PWM=%d\n", targetPwm);
            break;
        case '-': case '_':
            targetPwm = constrain(targetPwm - 20, MIN_PWM, MAX_PWM);
            if (runDir != 0) applyMotorOutput();
            Serial.printf("[CMD] PWM=%d\n", targetPwm);
            break;
        case '1':
            resetEncoders();
            prevTicksA = 0;
            prevTicksB = 0;
            oneRevActive = true;
            runDir = 1;
            applyMotorOutput();
            Serial.printf("[CMD] Running 1 wheel rev (target %.0f ticks)...\n", ENCODER_CPR_WHEEL);
            break;
        case 'r': case 'R':
            resetEncoders();
            prevTicksA = 0;
            prevTicksB = 0;
            Serial.println(F("[CMD] Encoders reset to 0"));
            break;
        case 'a': case 'A':
            motorSelect = SEL_A;
            if (runDir != 0) applyMotorOutput();
            Serial.println(F("[CMD] Selected Motor A"));
            break;
        case 'b': case 'B':
            motorSelect = SEL_B;
            if (runDir != 0) applyMotorOutput();
            Serial.println(F("[CMD] Selected Motor B"));
            break;
        case 'd': case 'D':
            motorSelect = SEL_BOTH;
            if (runDir != 0) applyMotorOutput();
            Serial.println(F("[CMD] Selected BOTH Motors (A+B)"));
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
    delay(250);

    initMotors();
    initEncoders();
    initLasers();

    lastPrintMs = millis();
    printHelp();
}

void loop() {
    if (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c != '\r' && c != '\n' && c != ' ') {
            handleCommand(c);
        }
    }

    // Non-blocking 1-revolution auto-stop check
    if (oneRevActive) {
        int32_t progress = 0;
        if (motorSelect == SEL_A)      progress = abs(getTicksA());
        else if (motorSelect == SEL_B) progress = abs(getTicksB());
        else                           progress = (abs(getTicksA()) + abs(getTicksB())) / 2;

        if (progress >= static_cast<int32_t>(ENCODER_CPR_WHEEL)) {
            brakeMotors(50);
            oneRevActive = false;
            runDir = 0;
            int32_t ta = getTicksA();
            int32_t tb = getTicksB();
            Serial.printf("[1-REV DONE] A=%ld ticks (%.1f mm) | B=%ld ticks (%.1f mm)\n",
                          static_cast<long>(ta), ta / TICKS_PER_MM,
                          static_cast<long>(tb), tb / TICKS_PER_MM);
        }
    }

    // 200 ms live telemetry: Encoders (ticks, mm, RPM) + 3x VL53L0X (L, F, R)
    const uint32_t now = millis();
    if (now - lastPrintMs >= 200) {
        const uint32_t dtMs = now - lastPrintMs;
        lastPrintMs = now;

        const int32_t tA = getTicksA();
        const int32_t tB = getTicksB();

        const float rpmA = (static_cast<float>(tA - prevTicksA) / ENCODER_CPR_WHEEL) * (60000.0f / dtMs);
        const float rpmB = (static_cast<float>(tB - prevTicksB) / ENCODER_CPR_WHEEL) * (60000.0f / dtMs);
        prevTicksA = tA;
        prevTicksB = tB;

        uint16_t dL = 0, dF = 0, dR = 0;
        bool okL = readSingleTof(tofLeft,  tofOk[0], dL);
        bool okF = readSingleTof(tofFront, tofOk[1], dF);
        bool okR = readSingleTof(tofRight, tofOk[2], dR);

        char sL[8], sF[8], sR[8];
        if (okL) snprintf(sL, sizeof(sL), "%4u", dL); else snprintf(sL, sizeof(sL), " ---");
        if (okF) snprintf(sF, sizeof(sF), "%4u", dF); else snprintf(sF, sizeof(sF), " ---");
        if (okR) snprintf(sR, sizeof(sR), "%4u", dR); else snprintf(sR, sizeof(sR), " ---");

        if (motorSelect == SEL_A) {
            Serial.printf("ENC_A: %6ld ticks | %6.1f mm | %6.1f RPM || ToF(mm) L:%s F:%s R:%s\n",
                          static_cast<long>(tA), tA / TICKS_PER_MM, rpmA, sL, sF, sR);
        } else {
            Serial.printf("ENC_A:%6ld(%5.0fRPM) B:%6ld(%5.0fRPM) || ToF(mm) L:%s F:%s R:%s\n",
                          static_cast<long>(tA), rpmA, static_cast<long>(tB), rpmB, sL, sF, sR);
        }
    }
}

