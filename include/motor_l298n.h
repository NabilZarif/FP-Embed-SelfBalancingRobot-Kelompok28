#pragma once

#include <Arduino.h>
#include "config.h"

/**
 * Driver L298N Dual H-Bridge menggunakan API LEDC Arduino-ESP32 v3.x (`ledcAttach` / `ledcWrite`).
 */
class MotorL298N {
public:
    void begin() {
        pinMode(RobotConfig::PIN_MOTOR_L_IN1, OUTPUT);
        pinMode(RobotConfig::PIN_MOTOR_L_IN2, OUTPUT);
        pinMode(RobotConfig::PIN_MOTOR_R_IN3, OUTPUT);
        pinMode(RobotConfig::PIN_MOTOR_R_IN4, OUTPUT);

        ledcAttach(RobotConfig::PIN_MOTOR_L_PWM, RobotConfig::PWM_FREQ_HZ, RobotConfig::PWM_RES_BITS);
        ledcAttach(RobotConfig::PIN_MOTOR_R_PWM, RobotConfig::PWM_FREQ_HZ, RobotConfig::PWM_RES_BITS);
        stop();
    }

    void setDeadzone(int leftDz, int rightDz) {
        deadzoneL_ = constrain(leftDz, 0, 120);
        deadzoneR_ = constrain(rightDz, 0, 120);
    }

    int deadzoneL() const { return deadzoneL_; }
    int deadzoneR() const { return deadzoneR_; }

    /**
     * Mengatur output motor dengan kompensasi deadzone aktif (dipakai saat balancing).
     * Input cmdL / cmdR dalam rentang -255..+255.
     */
    void driveCompensated(int cmdL, int cmdR) {
        int pwmL = applyDeadzone(cmdL, deadzoneL_);
        int pwmR = applyDeadzone(cmdR, deadzoneR_);
        driveRaw(pwmL, pwmR);
    }

    /**
     * Mengatur PWM mentah tanpa kompensasi deadzone (berguna untuk uji test_motor).
     */
    void driveRaw(int pwmL, int pwmR) {
        lastPwmL_ = constrain(pwmL, -RobotConfig::PWM_MAX, RobotConfig::PWM_MAX);
        lastPwmR_ = constrain(pwmR, -RobotConfig::PWM_MAX, RobotConfig::PWM_MAX);

        applyChannel(lastPwmL_, RobotConfig::INVERT_MOTOR_L,
                     RobotConfig::PIN_MOTOR_L_PWM,
                     RobotConfig::PIN_MOTOR_L_IN1,
                     RobotConfig::PIN_MOTOR_L_IN2);
        applyChannel(lastPwmR_, RobotConfig::INVERT_MOTOR_R,
                     RobotConfig::PIN_MOTOR_R_PWM,
                     RobotConfig::PIN_MOTOR_R_IN3,
                     RobotConfig::PIN_MOTOR_R_IN4);
    }

    void stop() {
        lastPwmL_ = 0;
        lastPwmR_ = 0;
        digitalWrite(RobotConfig::PIN_MOTOR_L_IN1, LOW);
        digitalWrite(RobotConfig::PIN_MOTOR_L_IN2, LOW);
        digitalWrite(RobotConfig::PIN_MOTOR_R_IN3, LOW);
        digitalWrite(RobotConfig::PIN_MOTOR_R_IN4, LOW);
        ledcWrite(RobotConfig::PIN_MOTOR_L_PWM, 0);
        ledcWrite(RobotConfig::PIN_MOTOR_R_PWM, 0);
    }

    int lastPwmL() const { return lastPwmL_; }
    int lastPwmR() const { return lastPwmR_; }

private:
    static int applyDeadzone(int cmd, int dz) {
        if (abs(cmd) < 2) {
            return 0;
        }
        int mag = map(constrain(abs(cmd), 1, RobotConfig::PWM_MAX), 1, RobotConfig::PWM_MAX, dz, RobotConfig::PWM_MAX);
        return (cmd > 0) ? mag : -mag;
    }

    static void applyChannel(int pwm, bool invert, uint8_t pinPwm, uint8_t pinA, uint8_t pinB) {
        int val = invert ? -pwm : pwm;
        if (val > 0) {
            digitalWrite(pinA, HIGH);
            digitalWrite(pinB, LOW);
            ledcWrite(pinPwm, static_cast<uint32_t>(val));
        } else if (val < 0) {
            digitalWrite(pinA, LOW);
            digitalWrite(pinB, HIGH);
            ledcWrite(pinPwm, static_cast<uint32_t>(-val));
        } else {
            digitalWrite(pinA, LOW);
            digitalWrite(pinB, LOW);
            ledcWrite(pinPwm, 0);
        }
    }

    int deadzoneL_ = RobotConfig::DEFAULT_DEADZONE_L;
    int deadzoneR_ = RobotConfig::DEFAULT_DEADZONE_R;
    int lastPwmL_ = 0;
    int lastPwmR_ = 0;
};
