#include <Arduino.h>
#include <driver/gpio.h>
#include <math.h>
#include <stdlib.h>
#include <strings.h>

// ============================================================================
// 1. SO DO CHAN GPIO (TB6612FNG + 2x Encoder GA12-N20)
// ============================================================================
constexpr uint8_t PIN_MOTOR_STBY    = 13; // Chan cho phep driver (HIGH = chay)

constexpr uint8_t PIN_MOTOR_PWMA    = 25; // Motor TRAI (Kenh A)
constexpr uint8_t PIN_MOTOR_AIN1    = 26;
constexpr uint8_t PIN_MOTOR_AIN2    = 27;

constexpr uint8_t PIN_MOTOR_PWMB    = 14; // Motor PHAI (Kenh B)
constexpr uint8_t PIN_MOTOR_BIN1    = 32;
constexpr uint8_t PIN_MOTOR_BIN2    = 33;

// Encoder (LUU Y: Cap VCC cua 2 encoder bang 3.3V!)
constexpr uint8_t PIN_ENC_LEFT_CH1  = 18;
constexpr uint8_t PIN_ENC_LEFT_CH2  = 19;
constexpr uint8_t PIN_ENC_RIGHT_CH1 = 23;
constexpr uint8_t PIN_ENC_RIGHT_CH2 = 5;

// ============================================================================
// 2. THONG SO PHAN CUNG & TINH CHINH (Sua cac thong so tai day)
// ============================================================================
// Neu banh quay nguoc chieu mong muon, doi false -> true tai day (khong can doi day)
constexpr bool MOTOR_LEFT_INVERT  = false;
constexpr bool MOTOR_RIGHT_INVERT = false;
constexpr bool ENC_LEFT_INVERT    = false;
constexpr bool ENC_RIGHT_INVERT   = false;

// Kich thuoc banh & hop so GA12-N20 6V 300 RPM
constexpr float WHEEL_DIAMETER_MM      = 44.0f;
constexpr float WHEEL_CIRCUMFERENCE_MM = 3.14159265f * WHEEL_DIAMETER_MM; // ~138.23 mm
constexpr float MOTOR_GEAR_RATIO       = 50.0f;

// He so xung encoder (7.0f = 1400 ticks/vong; 3.0f = 600 ticks/vong). Doi nhanh qua lenh 'p 3' / 'p 7'
float g_encoderPprMotor = 7.0f;

// Gioi han PWM an toan cho motor 6V (khi cap nguon 6.8V - 9V)
constexpr uint32_t PWM_FREQ_HZ   = 20000;
constexpr uint8_t  PWM_RES_BITS  = 8;
constexpr uint8_t  PWM_CH_LEFT   = 0;
constexpr uint8_t  PWM_CH_RIGHT  = 1;
constexpr int      DEFAULT_PWM   = 120;
constexpr int      MIN_PWM       = 60;
constexpr int      MAX_PWM       = 185;

// Thong so dieu khien quaySoVong() & dong bo 2 banh
constexpr float    RAMP_DOWN_REVS      = 0.25f; // Giam toc trong 0.25 vong cuoi de phanh chinh xac
constexpr float    SYNC_KP             = 0.60f; // He so bu lech 2 banh (tang neu 2 banh chay lech nhau)
constexpr int      SYNC_MAX_CORR       = 45;    // Bien bu PWM toi da (+/-45) de banh yeu duoi kip banh khoe
constexpr uint32_t STALL_TIMEOUT_MS    = 3000;  // Tu ngat sau 3s neu khong thay xung encoder
constexpr uint16_t BRAKE_HOLD_MS       = 60;    // Thoi gian giu phanh dien truoc khi tha troi
constexpr uint32_t TELEMETRY_PERIOD_MS = 200;   // Chu ky in thong so (ms)

// Tra ve tong so ticks cho 1 vong (360 do) cua truc banh xe
inline float getEncoderCprWheel() {
    return g_encoderPprMotor * 4.0f * MOTOR_GEAR_RATIO;
}

// ============================================================================
// 3. DOC 2 ENCODER 4X QUADRATURE (Ngat phan cung IRAM_ATTR)
// ============================================================================
constexpr int8_t QEM_TABLE[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
};

portMUX_TYPE g_encMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t g_ticksLeft  = 0;
volatile int32_t g_ticksRight = 0;
volatile uint8_t g_stateLeft  = 0;
volatile uint8_t g_stateRight = 0;

inline uint8_t IRAM_ATTR readEncLeft() {
    return (static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_LEFT_CH1))) << 1) |
            static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_LEFT_CH2)));
}

inline uint8_t IRAM_ATTR readEncRight() {
    return (static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_RIGHT_CH1))) << 1) |
            static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_RIGHT_CH2)));
}

void IRAM_ATTR isrEncLeft() {
    uint8_t curr = readEncLeft();
    portENTER_CRITICAL_ISR(&g_encMux);
    uint8_t idx = ((g_stateLeft & 0x03) << 2) | curr;
    g_ticksLeft += ENC_LEFT_INVERT ? -QEM_TABLE[idx] : QEM_TABLE[idx];
    g_stateLeft = curr;
    portEXIT_CRITICAL_ISR(&g_encMux);
}

void IRAM_ATTR isrEncRight() {
    uint8_t curr = readEncRight();
    portENTER_CRITICAL_ISR(&g_encMux);
    uint8_t idx = ((g_stateRight & 0x03) << 2) | curr;
    g_ticksRight += ENC_RIGHT_INVERT ? -QEM_TABLE[idx] : QEM_TABLE[idx];
    g_stateRight = curr;
    portEXIT_CRITICAL_ISR(&g_encMux);
}

// Khoi tao 4 chan ngat encoder
void initEncoders() {
    pinMode(PIN_ENC_LEFT_CH1,  INPUT_PULLUP);
    pinMode(PIN_ENC_LEFT_CH2,  INPUT_PULLUP);
    pinMode(PIN_ENC_RIGHT_CH1, INPUT_PULLUP);
    pinMode(PIN_ENC_RIGHT_CH2, INPUT_PULLUP);

    g_stateLeft  = readEncLeft();
    g_stateRight = readEncRight();

    attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT_CH1),  isrEncLeft,  CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT_CH2),  isrEncLeft,  CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT_CH1), isrEncRight, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT_CH2), isrEncRight, CHANGE);
}

int32_t getTicksLeft() {
    portENTER_CRITICAL(&g_encMux);
    int32_t v = g_ticksLeft;
    portEXIT_CRITICAL(&g_encMux);
    return v;
}

int32_t getTicksRight() {
    portENTER_CRITICAL(&g_encMux);
    int32_t v = g_ticksRight;
    portEXIT_CRITICAL(&g_encMux);
    return v;
}

void resetEncoders() {
    portENTER_CRITICAL(&g_encMux);
    g_ticksLeft  = 0;
    g_ticksRight = 0;
    portEXIT_CRITICAL(&g_encMux);
}

// ============================================================================
// 4. DIEU KHIEN DRIVER TB6612FNG (Tuong thich ESP32 Core 2.x & 3.x)
// ============================================================================
enum MotorSide : uint8_t {
    MOTOR_LEFT  = 0, // Motor Trai (Kenh A)
    MOTOR_RIGHT = 1, // Motor Phai (Kenh B)
    MOTOR_BOTH  = 2  // Ca hai motor (A + B)
};

const char* motorSideName(MotorSide side) {
    if (side == MOTOR_LEFT)  return "TRAI (A)";
    if (side == MOTOR_RIGHT) return "PHAI (B)";
    return "CA HAI (A+B)";
}

void writePwmValue(uint8_t pwmPin, uint8_t pwmCh, uint32_t val) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)pwmCh;
    ledcWrite(pwmPin, val);
#else
    (void)pwmPin;
    ledcWrite(pwmCh, val);
#endif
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
    writePwmValue(pwmPin, pwmCh, static_cast<uint32_t>(pwm));
}

// Khoi tao PWM va cac chan dieu khien TB6612FNG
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
    ledcSetup(PWM_CH_LEFT,  PWM_FREQ_HZ, PWM_RES_BITS);
    ledcSetup(PWM_CH_RIGHT, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(PIN_MOTOR_PWMA, PWM_CH_LEFT);
    ledcAttachPin(PIN_MOTOR_PWMB, PWM_CH_RIGHT);
#endif

    digitalWrite(PIN_MOTOR_STBY, HIGH);
}

// Cap xung PWM cho motor Trai (-MAX_PWM..+MAX_PWM)
void setMotorLeft(int pwm) {
    if (MOTOR_LEFT_INVERT) pwm = -pwm;
    writeMotorChannel(PIN_MOTOR_AIN1, PIN_MOTOR_AIN2, PIN_MOTOR_PWMA, PWM_CH_LEFT, pwm);
}

// Cap xung PWM cho motor Phai (-MAX_PWM..+MAX_PWM)
void setMotorRight(int pwm) {
    if (MOTOR_RIGHT_INVERT) pwm = -pwm;
    writeMotorChannel(PIN_MOTOR_BIN1, PIN_MOTOR_BIN2, PIN_MOTOR_PWMB, PWM_CH_RIGHT, pwm);
}

void brakeMotorLeft() {
    digitalWrite(PIN_MOTOR_AIN1, HIGH);
    digitalWrite(PIN_MOTOR_AIN2, HIGH);
    writePwmValue(PIN_MOTOR_PWMA, PWM_CH_LEFT, 255);
}

void brakeMotorRight() {
    digitalWrite(PIN_MOTOR_BIN1, HIGH);
    digitalWrite(PIN_MOTOR_BIN2, HIGH);
    writePwmValue(PIN_MOTOR_PWMB, PWM_CH_RIGHT, 255);
}

void coastMotors() {
    setMotorLeft(0);
    setMotorRight(0);
}

// Phanh dien ca 2 motor trong ms mili-giay roi tha troi
void brakeMotors(uint16_t ms = BRAKE_HOLD_MS) {
    brakeMotorLeft();
    brakeMotorRight();
    if (ms > 0) delay(ms);
    coastMotors();
}

// ============================================================================
// 5. DIEU KHIEN CHUYEN DONG BANG ENCODER (quaySoVong, diThangMm)
// ============================================================================
int       g_targetPwm       = DEFAULT_PWM;
MotorSide g_motorSelect     = MOTOR_RIGHT;
int       g_runDir          = 0;
int32_t   g_prevTicksLeft   = 0;
int32_t   g_prevTicksRight  = 0;
uint32_t  g_lastTelemetryMs = 0;
bool      g_liveStream      = false;

void printEncoderTelemetry(uint32_t dtMs) {
    const int32_t tL = getTicksLeft();
    const int32_t tR = getTicksRight();
    const float cpr  = getEncoderCprWheel();

    const float safeDt = (dtMs > 0) ? static_cast<float>(dtMs) : static_cast<float>(TELEMETRY_PERIOD_MS);
    const float rpmL   = (static_cast<float>(tL - g_prevTicksLeft)  / cpr) * (60000.0f / safeDt);
    const float rpmR   = (static_cast<float>(tR - g_prevTicksRight) / cpr) * (60000.0f / safeDt);
    g_prevTicksLeft    = tL;
    g_prevTicksRight   = tR;

    Serial.printf("TRAI(A): %6ld ticks (%6.2f v | %5.0f RPM) | PHAI(B): %6ld ticks (%6.2f v | %5.0f RPM)\n",
                  static_cast<long>(tL), tL / cpr, rpmL,
                  static_cast<long>(tR), tR / cpr, rpmR);
}

// Giam toc dan trong doan cuoi de banh xe phanh dung vi tri
int computeRampedPwm(int basePwm, int32_t remaining, int32_t rampTicks) {
    if (remaining >= rampTicks || rampTicks <= 0) return basePwm;
    const int minApproach = MIN_PWM + 5;
    if (basePwm <= minApproach) return basePwm;
    float ratio = static_cast<float>(remaining) / static_cast<float>(rampTicks);
    int scaled  = minApproach + static_cast<int>((basePwm - minApproach) * ratio);
    return constrain(scaled, minApproach, basePwm);
}

// Kiem tra nguoi dung co bam 'x' de dung khan cap khong
bool checkEmergencyStop() {
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == 'x' || c == 'X') {
            return true;
        }
    }
    return false;
}

// Tinh PWM tung buoc cho 1 hoac ca 2 motor (co bu dong bo khi chay MOTOR_BOTH)
int32_t driveMotorsStep(MotorSide side, int dir, int basePwm,
                        int32_t targetTicks, int32_t rampTicks,
                        int32_t doneL, int32_t doneR,
                        bool leftDone, bool rightDone) {
    if (side == MOTOR_LEFT) {
        int outPwm = computeRampedPwm(basePwm, targetTicks - doneL, rampTicks);
        setMotorLeft(dir * outPwm);
        setMotorRight(0);
        return doneL;
    }

    if (side == MOTOR_RIGHT) {
        int outPwm = computeRampedPwm(basePwm, targetTicks - doneR, rampTicks);
        setMotorLeft(0);
        setMotorRight(dir * outPwm);
        return doneR;
    }

    // MOTOR_BOTH: Bu dong bo giua Trai va Phai de 2 banh chay deu va dung cung luc
    int syncCorr = constrain(static_cast<int>((doneR - doneL) * SYNC_KP), -SYNC_MAX_CORR, SYNC_MAX_CORR);
    if (!leftDone) {
        int pL = computeRampedPwm(basePwm, targetTicks - doneL, rampTicks);
        setMotorLeft(dir * constrain(pL + syncCorr, MIN_PWM, MAX_PWM));
    } else {
        brakeMotorLeft();
    }

    if (!rightDone) {
        int pR = computeRampedPwm(basePwm, targetTicks - doneR, rampTicks);
        setMotorRight(dir * constrain(pR - syncCorr, MIN_PWM, MAX_PWM));
    } else {
        brakeMotorRight();
    }

    return doneL + doneR;
}

/*
 * Quay motor dung so vong chi dinh roi tu dong phanh dung.
 * - motorTraiPhai : MOTOR_LEFT, MOTOR_RIGHT hoac MOTOR_BOTH
 * - soVong        : So vong quay (so duong = quay toi, so am = quay nguoc)
 * - pwm           : Toc do PWM (bo trong se dung g_targetPwm)
 * Tra ve true neu hoan thanh, false neu dung khan cap ('x') hoac mat xung encoder.
 */
bool quaySoVong(MotorSide motorTraiPhai, float soVong, int pwm = -1) {
    if (pwm < 0) pwm = g_targetPwm;
    pwm = constrain(pwm, MIN_PWM, MAX_PWM);

    if (fabsf(soVong) < 0.001f) {
        brakeMotors(BRAKE_HOLD_MS);
        return true;
    }

    const int dir             = (soVong > 0.0f) ? 1 : -1;
    const float cpr           = getEncoderCprWheel();
    const int32_t targetTicks = static_cast<int32_t>(lroundf(fabsf(soVong) * cpr));
    const int32_t rampTicks   = static_cast<int32_t>(RAMP_DOWN_REVS * cpr);
    const int32_t startL      = getTicksLeft();
    const int32_t startR      = getTicksRight();

    int32_t lastProgressSum = 0;
    uint32_t lastProgressMs = millis();
    uint32_t lastPrintMs    = millis();

    Serial.printf("[RUN] Motor %s quay %.2f vong (%ld ticks, PWM=%d)... (bam 'x' de dung gap)\n",
                  motorSideName(motorTraiPhai), soVong, static_cast<long>(targetTicks), pwm);

    while (true) {
        if (checkEmergencyStop()) {
            brakeMotors(BRAKE_HOLD_MS);
            g_runDir = 0;
            Serial.println(F("[STOP] Da dung khan cap!"));
            return false;
        }

        const int32_t doneL = abs(getTicksLeft() - startL);
        const int32_t doneR = abs(getTicksRight() - startR);
        const bool leftDone  = (motorTraiPhai == MOTOR_RIGHT) || (doneL >= targetTicks);
        const bool rightDone = (motorTraiPhai == MOTOR_LEFT)  || (doneR >= targetTicks);

        if (leftDone && rightDone) break;

        int32_t progressSum = driveMotorsStep(motorTraiPhai, dir, pwm, targetTicks, rampTicks,
                                              doneL, doneR, leftDone, rightDone);

        const uint32_t now = millis();
        if (progressSum > lastProgressSum) {
            lastProgressSum = progressSum;
            lastProgressMs  = now;
        } else if (now - lastProgressMs >= STALL_TIMEOUT_MS) {
            brakeMotors(BRAKE_HOLD_MS);
            g_runDir = 0;
            Serial.println(F("[WARN] Khong thay xung encoder sau 3s (kiem tra nguon 6.8-9V hoac day encoder)!"));
            return false;
        }

        if (now - lastPrintMs >= TELEMETRY_PERIOD_MS) {
            uint32_t dt = now - lastPrintMs;
            lastPrintMs = now;
            printEncoderTelemetry(dt);
        }

        delay(5);
    }

    brakeMotors(BRAKE_HOLD_MS);
    g_runDir = 0;

    const int32_t finalL = getTicksLeft() - startL;
    const int32_t finalR = getTicksRight() - startR;
    Serial.printf("[DONE] Hoan thanh! Delta Trai=%ld ticks (%.2f v) | Phai=%ld ticks (%.2f v)\n",
                  static_cast<long>(finalL), finalL / cpr,
                  static_cast<long>(finalR), finalR / cpr);
    return true;
}

// Chay thang ca 2 banh theo khoang cach (mm). Vd: diThangMm(180) = di dung 1 o me cung
bool diThangMm(float distanceMm, int pwm = -1) {
    float revs = distanceMm / WHEEL_CIRCUMFERENCE_MM;
    return quaySoVong(MOTOR_BOTH, revs, pwm);
}

// ============================================================================
// 6. GIAO DIEN LENH SERIAL MONITOR (115200 baud)
// ============================================================================
char    g_cmdBuf[40];
uint8_t g_cmdLen = 0;

void applyContinuousOutput() {
    const int cmd = g_runDir * g_targetPwm;
    if (g_motorSelect == MOTOR_LEFT) {
        setMotorLeft(cmd);
        setMotorRight(0);
    } else if (g_motorSelect == MOTOR_RIGHT) {
        setMotorLeft(0);
        setMotorRight(cmd);
    } else {
        setMotorLeft(cmd);
        setMotorRight(cmd);
    }
}

void printHelp() {
    Serial.println(F("\n=== Test Doc Lap: 2x Motor + 2x Encoder + TB6612FNG ==="));
    Serial.printf("  PPR=%.0f (%.0f ticks/vong) | PWM=%d | SYNC_KP=%.2f (max +/-%d)\n",
                  g_encoderPprMotor, getEncoderCprWheel(), g_targetPwm, SYNC_KP, SYNC_MAX_CORR);
    Serial.println(F("  R 10   : Motor PHAI quay 10 vong roi tu dung (R -2 quay nguoc)"));
    Serial.println(F("  L 5    : Motor TRAI quay 5 vong roi tu dung"));
    Serial.println(F("  B 3    : Ca 2 motor quay cung luc 3 vong roi dung"));
    Serial.println(F("  m 180  : Ca 2 motor chay thang 180 mm (1 o me cung)"));
    Serial.println(F("  w/s/x  : Chay lien tuc tien / lui / PHANH KHAN CAP"));
    Serial.println(F("  a/b/d  : Chon motor cho w/s: a=Trai, b=Phai, d=Ca hai"));
    Serial.println(F("  +/-    : Tang/giam PWM 20 (hoac go: pwm 140)"));
    Serial.println(F("  z      : Reset ca 2 encoder ve 0"));
    Serial.println(F("  p 3/7  : Doi he so encoder (3 PPR = 600 ticks, 7 PPR = 1400 ticks)"));
    Serial.println(F("  v      : Bat/tat in lien tuc (mac dinh chi in khi banh quay)"));
    Serial.println(F("  h      : Hien lai menu nay (go lenh + Enter)\n"));
}

void processLineCommand(char* line) {
    while (*line == ' ' || *line == '\t') ++line;
    if (*line == '\0') return;

    char c = line[0];
    if ((c == 'r' || c == 'R' || c == 'l' || c == 'L' || c == 'b' || c == 'B' || c == 'd' || c == 'D') &&
        line[1] != '\0') {
        float rev = strtof(line + 1, nullptr);
        MotorSide side = MOTOR_BOTH;
        if (c == 'l' || c == 'L')      side = MOTOR_LEFT;
        else if (c == 'r' || c == 'R') side = MOTOR_RIGHT;
        quaySoVong(side, rev);
        g_prevTicksLeft   = getTicksLeft();
        g_prevTicksRight  = getTicksRight();
        g_lastTelemetryMs = millis();
        return;
    }

    if ((c == 'm' || c == 'M') && line[1] != '\0') {
        float mm = strtof(line + 1, nullptr);
        diThangMm(mm);
        g_prevTicksLeft   = getTicksLeft();
        g_prevTicksRight  = getTicksRight();
        g_lastTelemetryMs = millis();
        return;
    }

    if (strncasecmp(line, "pwm", 3) == 0) {
        int val = atoi(line + 3);
        g_targetPwm = constrain(val, MIN_PWM, MAX_PWM);
        if (g_runDir != 0) applyContinuousOutput();
        Serial.printf("[CMD] PWM = %d\n", g_targetPwm);
        return;
    }

    if ((c == 'p' || c == 'P') && line[1] != '\0') {
        int ppr = atoi(line + 1);
        if (ppr == 3 || ppr == 7) {
            g_encoderPprMotor = static_cast<float>(ppr);
            Serial.printf("[CMD] Da doi PPR = %d (%.0f ticks/vong)\n", ppr, getEncoderCprWheel());
        } else {
            Serial.println(F("[ERR] Chi ho tro 'p 3' hoac 'p 7'"));
        }
        return;
    }

    switch (c) {
        case 'w': case 'W':
            g_runDir = 1;
            applyContinuousOutput();
            Serial.printf("[CMD] Chay tien %s PWM=%d\n", motorSideName(g_motorSelect), g_targetPwm);
            break;
        case 's': case 'S':
            g_runDir = -1;
            applyContinuousOutput();
            Serial.printf("[CMD] Chay lui %s PWM=%d\n", motorSideName(g_motorSelect), g_targetPwm);
            break;
        case 'x': case 'X':
            g_runDir = 0;
            brakeMotors(BRAKE_HOLD_MS);
            Serial.println(F("[CMD] Brake / Stopped"));
            break;
        case '+': case '=':
            g_targetPwm = constrain(g_targetPwm + 20, MIN_PWM, MAX_PWM);
            if (g_runDir != 0) applyContinuousOutput();
            Serial.printf("[CMD] PWM = %d\n", g_targetPwm);
            break;
        case '-': case '_':
            g_targetPwm = constrain(g_targetPwm - 20, MIN_PWM, MAX_PWM);
            if (g_runDir != 0) applyContinuousOutput();
            Serial.printf("[CMD] PWM = %d\n", g_targetPwm);
            break;
        case 'z': case 'Z':
            resetEncoders();
            g_prevTicksLeft  = 0;
            g_prevTicksRight = 0;
            Serial.println(F("[CMD] Da reset ca 2 encoder ve 0"));
            break;
        case 'a': case 'A':
            g_motorSelect = MOTOR_LEFT;
            if (g_runDir != 0) applyContinuousOutput();
            Serial.println(F("[CMD] Chon Motor TRAI (A)"));
            break;
        case 'b': case 'B':
            g_motorSelect = MOTOR_RIGHT;
            if (g_runDir != 0) applyContinuousOutput();
            Serial.println(F("[CMD] Chon Motor PHAI (B)"));
            break;
        case 'd': case 'D':
            g_motorSelect = MOTOR_BOTH;
            if (g_runDir != 0) applyContinuousOutput();
            Serial.println(F("[CMD] Chon CA HAI Motor (A+B)"));
            break;
        case 'v': case 'V':
            g_liveStream = !g_liveStream;
            Serial.printf("[CMD] Che do in lien tuc: %s\n", g_liveStream ? "ON" : "OFF");
            printEncoderTelemetry(TELEMETRY_PERIOD_MS);
            break;
        case 'h': case 'H':
            printHelp();
            break;
        default:
            Serial.printf("[?] Lenh khong hop le: '%s' (go 'h' xem menu)\n", line);
            break;
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);

    initMotors();
    initEncoders();

    g_lastTelemetryMs = millis();
    printHelp();
}

void loop() {
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == 'x' || c == 'X') {
            g_cmdLen = 0;
            g_runDir = 0;
            brakeMotors(BRAKE_HOLD_MS);
            Serial.println(F("[CMD] Brake / Stopped"));
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (g_cmdLen > 0) {
                g_cmdBuf[g_cmdLen] = '\0';
                processLineCommand(g_cmdBuf);
                g_cmdLen = 0;
            }
        } else if (g_cmdLen < sizeof(g_cmdBuf) - 1) {
            g_cmdBuf[g_cmdLen++] = c;
        }
    }

    const uint32_t now = millis();
    if (now - g_lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
        uint32_t dt = now - g_lastTelemetryMs;
        g_lastTelemetryMs = now;
        const int32_t tL = getTicksLeft();
        const int32_t tR = getTicksRight();
        if (g_liveStream || g_runDir != 0 || tL != g_prevTicksLeft || tR != g_prevTicksRight) {
            printEncoderTelemetry(dt);
        }
    }
}
