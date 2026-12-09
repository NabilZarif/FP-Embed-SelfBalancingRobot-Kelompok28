#pragma once

#include <Arduino.h>

namespace RobotConfig {

// ============================================================================
// PINOUT ESP32-S3 DEVKITC-1 (Sesuai desain PCB 7x9 cm + MPU-6500 + L298N)
// ============================================================================
// I2C MPU-6500 (pastikan pin NCS/CS di modul MPU-6500 terhubung ke 3.3V untuk mode I2C)
constexpr uint8_t PIN_I2C_SDA = 8;
constexpr uint8_t PIN_I2C_SCL = 9;
constexpr uint32_t I2C_FREQ_HZ = 400000;
constexpr uint8_t MPU6500_ADDR = 0x68; // 0x68 jika AD0=GND, 0x69 jika AD0=3.3V

// Motor Kiri (L298N Channel A)
constexpr uint8_t PIN_MOTOR_L_PWM = 4;  // ENA
constexpr uint8_t PIN_MOTOR_L_IN1 = 5;  // IN1
constexpr uint8_t PIN_MOTOR_L_IN2 = 6;  // IN2

// Motor Kanan (L298N Channel B)
constexpr uint8_t PIN_MOTOR_R_PWM = 7;  // ENB
constexpr uint8_t PIN_MOTOR_R_IN3 = 15; // IN3
constexpr uint8_t PIN_MOTOR_R_IN4 = 16; // IN4

// Jika arah putar motor terbalik saat uji test_motor, ubah ke true
constexpr bool INVERT_MOTOR_L = false;
constexpr bool INVERT_MOTOR_R = false;

// Jika arah kemiringan pitch terbalik saat uji test_imu, ubah ke -1.0f
constexpr float PITCH_SIGN = 1.0f;

// ============================================================================
// PWM & KOMPENSASI MOTOR (L298N + Dinamo Kuning TT pada Baterai 2S 7.4-8.4V)
// ============================================================================
constexpr uint32_t PWM_FREQ_HZ = 1000; // Ideal untuk driver BJT L298N
constexpr uint8_t PWM_RES_BITS = 8;    // Duty cycle 0..255
constexpr int PWM_MAX = 255;

// Deadzone awal (PWM minimum saat motor mulai berputar pada baterai 2S).
// Ukur nilai pastinya dengan `pio run -e test_motor`!
constexpr int DEFAULT_DEADZONE_L = 45;
constexpr int DEFAULT_DEADZONE_R = 45;

// ============================================================================
// KONTROL LOOP & FILTER (200 Hz Deterministik)
// ============================================================================
constexpr uint32_t LOOP_PERIOD_US = 5000; // 5 ms = 200 Hz
constexpr float DT_SEC = 0.005f;
constexpr float COMP_ALPHA = 0.98f;
constexpr float FALL_ANGLE_DEG = 40.0f;   // Safety cut-off jika robot jatuh

// Nilai awal PID (tuning ulang di lapangan karena torsi baterai 2S lebih rendah dari 3S)
constexpr float DEFAULT_KP = 24.0f;
constexpr float DEFAULT_KI = 40.0f;
constexpr float DEFAULT_KD = 1.40f;
constexpr float DEFAULT_SETPOINT_DEG = 0.0f;
constexpr float INTEGRAL_LIMIT = 35.0f;

// ============================================================================
// WI-FI ACCESS POINT (REMOTE CONTROL HP)
// ============================================================================
constexpr const char* WIFI_AP_SSID = "BalancingRobot-S3";
constexpr const char* WIFI_AP_PASS = "12345678"; // Minimal 8 karakter
constexpr uint32_t REMOTE_FAILSAFE_MS = 600;     // Auto-stop jika tidak ada sinyal > 600 ms
constexpr float REMOTE_TILT_DEG = 2.4f;          // Target sudut miring saat maju/mundur
constexpr float REMOTE_TURN_PWM = 55.0f;         // Selisih PWM kiri/kanan saat belok

} // namespace RobotConfig
