#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"

/**
 * Driver ringan I2C untuk MPU-6500 (WHO_AM_I = 0x70) + Complementary Filter.
 * Catatan: jika modul Anda ternyata MPU-6050 (0x68) atau MPU-9250 (0x71),
 * driver tetap mencatat ID terdeteksi dan tetap membaca register standar 0x3B..0x48.
 */
class ImuMpu6500 {
public:
    struct RawSample {
        int16_t ax, ay, az;
        int16_t gx, gy, gz;
    };

    bool begin(uint8_t sda = RobotConfig::PIN_I2C_SDA,
               uint8_t scl = RobotConfig::PIN_I2C_SCL,
               uint8_t addr = RobotConfig::MPU6500_ADDR) {
        addr_ = addr;
        Wire.begin(sda, scl, RobotConfig::I2C_FREQ_HZ);

        // Wake up device (PWR_MGMT_1 = 0x6B -> 0x01: pilih clock PLL X-gyro)
        if (!writeReg(0x6B, 0x01)) {
            return false;
        }
        delay(50);

        whoAmI_ = readReg(0x75);
        // Konfigurasi Gyro DLPF ~41 Hz (CONFIG = 0x1A -> 0x03)
        writeReg(0x1A, 0x03);
        // Gyro full-scale +-500 dps (GYRO_CONFIG = 0x1B -> 0x08 -> 65.5 LSB/(deg/s))
        writeReg(0x1B, 0x08);
        // Accel full-scale +-4g (ACCEL_CONFIG = 0x1C -> 0x08 -> 8192 LSB/g)
        writeReg(0x1C, 0x08);
        // Accel DLPF ~44.8 Hz khusus MPU-6500 (ACCEL_CONFIG2 = 0x1D -> 0x03)
        writeReg(0x1D, 0x03);
        // Sample rate divider = 0 -> 1 kHz internal
        writeReg(0x19, 0x00);

        delay(30);
        return (whoAmI_ == 0x70 || whoAmI_ == 0x68 || whoAmI_ == 0x71);
    }

    uint8_t whoAmI() const { return whoAmI_; }

    bool readRaw(RawSample& out) {
        Wire.beginTransmission(addr_);
        Wire.write(0x3B); // ACCEL_XOUT_H
        if (Wire.endTransmission(false) != 0) {
            return false;
        }
        uint8_t count = Wire.requestFrom(addr_, static_cast<uint8_t>(14));
        if (count != 14) {
            return false;
        }
        out.ax = (Wire.read() << 8) | Wire.read();
        out.ay = (Wire.read() << 8) | Wire.read();
        out.az = (Wire.read() << 8) | Wire.read();
        Wire.read(); Wire.read(); // Skip temperature
        out.gx = (Wire.read() << 8) | Wire.read();
        out.gy = (Wire.read() << 8) | Wire.read();
        out.gz = (Wire.read() << 8) | Wire.read();
        return true;
    }

    /**
     * Kalibrasi offset giroskop (dan inisialisasi sudut awal dari akselerometer).
     * Tahan robot diam selama kalibrasi (~1 detik).
     */
    bool calibrate(uint16_t samples = 300) {
        double sumGy = 0.0;
        double sumPitch = 0.0;
        uint16_t valid = 0;

        for (uint16_t i = 0; i < samples; ++i) {
            RawSample s{};
            if (readRaw(s)) {
                sumGy += static_cast<double>(s.gy) / 65.5;
                sumPitch += computeAccelPitch(s);
                valid++;
            }
            delay(3);
        }
        if (valid < samples / 2) {
            return false;
        }
        gyroBiasDegS_ = static_cast<float>(sumGy / valid);
        filteredPitchDeg_ = static_cast<float>(sumPitch / valid);
        rawAccelPitchDeg_ = filteredPitchDeg_;
        return true;
    }

    /**
     * Update filter komplementer setiap perioda dt detik (200 Hz -> 0.005 s).
     * Mengasumsikan sumbu pitch berputar di sekitar sumbu Y modul MPU-6500.
     * Jika pemasangan modul diputar 90 deg, sesuaikan axis di computeAccelPitch & gy.
     */
    bool update(float dt, float alpha = RobotConfig::COMP_ALPHA) {
        RawSample s{};
        if (!readRaw(s)) {
            return false;
        }
        rawAccelPitchDeg_ = computeAccelPitch(s);
        gyroRateDegS_ = ((static_cast<float>(s.gy) / 65.5f) - gyroBiasDegS_) * RobotConfig::PITCH_SIGN;
        filteredPitchDeg_ = alpha * (filteredPitchDeg_ + gyroRateDegS_ * dt)
                          + (1.0f - alpha) * rawAccelPitchDeg_;
        return true;
    }

    float rawAccelPitchDeg() const { return rawAccelPitchDeg_; }
    float gyroRateDegS() const { return gyroRateDegS_; }
    float filteredPitchDeg() const { return filteredPitchDeg_; }
    float gyroBiasDegS() const { return gyroBiasDegS_; }

private:
    float computeAccelPitch(const RawSample& s) const {
        // Sudut pitch terhadap gravitasi pada bidang X-Z
        float ax = static_cast<float>(s.ax);
        float ay = static_cast<float>(s.ay);
        float az = static_cast<float>(s.az);
        float pitchRad = atan2f(-ax, sqrtf(ay * ay + az * az));
        return (pitchRad * 180.0f / static_cast<float>(M_PI)) * RobotConfig::PITCH_SIGN;
    }

    bool writeReg(uint8_t reg, uint8_t val) {
        Wire.beginTransmission(addr_);
        Wire.write(reg);
        Wire.write(val);
        return Wire.endTransmission() == 0;
    }

    uint8_t readReg(uint8_t reg) {
        Wire.beginTransmission(addr_);
        Wire.write(reg);
        if (Wire.endTransmission(false) != 0) {
            return 0xFF;
        }
        if (Wire.requestFrom(addr_, static_cast<uint8_t>(1)) != 1) {
            return 0xFF;
        }
        return Wire.read();
    }

    uint8_t addr_ = RobotConfig::MPU6500_ADDR;
    uint8_t whoAmI_ = 0xFF;
    float gyroBiasDegS_ = 0.0f;
    float rawAccelPitchDeg_ = 0.0f;
    float gyroRateDegS_ = 0.0f;
    float filteredPitchDeg_ = 0.0f;
};
