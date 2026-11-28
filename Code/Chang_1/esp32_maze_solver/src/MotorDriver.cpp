#include "MotorDriver.h"
#include "config.h"
#include <Arduino.h>

void MotorDriver::begin() {
    pinMode(PIN_MOTOR_STBY, OUTPUT);
    pinMode(PIN_MOTOR_AIN1, OUTPUT);
    pinMode(PIN_MOTOR_AIN2, OUTPUT);
    pinMode(PIN_MOTOR_BIN1, OUTPUT);
    pinMode(PIN_MOTOR_BIN2, OUTPUT);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_MOTOR_PWMA, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttach(PIN_MOTOR_PWMB, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
#else
    ledcSetup(PWM_CH_LEFT, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcSetup(PWM_CH_RIGHT, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(PIN_MOTOR_PWMA, PWM_CH_LEFT);
    ledcAttachPin(PIN_MOTOR_PWMB, PWM_CH_RIGHT);
#endif

    coast();
    enable(true);
}

void MotorDriver::enable(bool enabled) {
    digitalWrite(PIN_MOTOR_STBY, enabled ? HIGH : LOW);
}

void MotorDriver::setMotors(int leftPwm, int rightPwm) {
    if (LEFT_MOTOR_INVERT)  leftPwm  = -leftPwm;
    if (RIGHT_MOTOR_INVERT) rightPwm = -rightPwm;

    leftPwm  = constrain(leftPwm,  -MAX_PWM, MAX_PWM);
    rightPwm = constrain(rightPwm, -MAX_PWM, MAX_PWM);

    writeChannel(PIN_MOTOR_AIN1, PIN_MOTOR_AIN2, PIN_MOTOR_PWMA, PWM_CH_LEFT, leftPwm);
    writeChannel(PIN_MOTOR_BIN1, PIN_MOTOR_BIN2, PIN_MOTOR_PWMB, PWM_CH_RIGHT, rightPwm);
}

void MotorDriver::brake(uint16_t durationMs) {
    // Active short-brake on TB6612FNG: IN1=HIGH, IN2=HIGH, PWM=255
    digitalWrite(PIN_MOTOR_AIN1, HIGH);
    digitalWrite(PIN_MOTOR_AIN2, HIGH);
    digitalWrite(PIN_MOTOR_BIN1, HIGH);
    digitalWrite(PIN_MOTOR_BIN2, HIGH);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(PIN_MOTOR_PWMA, 255);
    ledcWrite(PIN_MOTOR_PWMB, 255);
#else
    ledcWrite(PWM_CH_LEFT, 255);
    ledcWrite(PWM_CH_RIGHT, 255);
#endif

    if (durationMs > 0) {
        delay(durationMs);
    }
    coast();
}

void MotorDriver::coast() {
    digitalWrite(PIN_MOTOR_AIN1, LOW);
    digitalWrite(PIN_MOTOR_AIN2, LOW);
    digitalWrite(PIN_MOTOR_BIN1, LOW);
    digitalWrite(PIN_MOTOR_BIN2, LOW);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(PIN_MOTOR_PWMA, 0);
    ledcWrite(PIN_MOTOR_PWMB, 0);
#else
    ledcWrite(PWM_CH_LEFT, 0);
    ledcWrite(PWM_CH_RIGHT, 0);
#endif
}

void MotorDriver::writeChannel(uint8_t in1, uint8_t in2, uint8_t pwmPin, uint8_t pwmCh, int pwm) {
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

