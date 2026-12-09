#include <Arduino.h>
#include "config.h"
#include "imu_mpu6500.h"

ImuMpu6500 imu;
bool showRaw = false;
uint32_t lastStepUs = 0;
uint32_t lastPrintMs = 0;

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=== TEST IMU MPU-6500 (I2C GPIO 8/9) ===");

    if (!imu.begin()) {
        Serial.printf("[ERROR] MPU-6500 tidak merespons di I2C 0x%02X! WHO_AM_I=0x%02X\n",
                      RobotConfig::MPU6500_ADDR, imu.whoAmI());
        Serial.println("Cek: VCC->3.3V, GND->GND, SDA->GPIO8, SCL->GPIO9, dan NCS/CS->3.3V.");
        while (true) {
            delay(1000);
        }
    }

    Serial.printf("[OK] IMU terdeteksi! WHO_AM_I = 0x%02X ", imu.whoAmI());
    if (imu.whoAmI() == 0x70) {
        Serial.println("(MPU-6500)");
    } else if (imu.whoAmI() == 0x68) {
        Serial.println("(MPU-6050)");
    } else {
        Serial.println("(Varian MPU kompatibel)");
    }

    Serial.println("Tahan robot diam tegak ~1 detik untuk kalibrasi gyro...");
    if (!imu.calibrate(300)) {
        Serial.println("[ERROR] Gagal kalibrasi IMU!");
        while (true) {
            delay(1000);
        }
    }
    Serial.printf("[OK] Gyro bias Y = %.3f deg/s | Sudut awal = %.2f deg\n",
                  imu.gyroBiasDegS(), imu.filteredPitchDeg());
    Serial.println("Ketik 'r' di Serial untuk toggle tampilan raw accel/gyro, 'c' untuk kalibrasi ulang.");
    Serial.println("Format Serial Plotter: RawPitch,FilteredPitch,GyroRate");

    lastStepUs = micros();
}

void loop() {
    if (Serial.available()) {
        char cmd = static_cast<char>(Serial.read());
        if (cmd == 'r' || cmd == 'R') {
            showRaw = !showRaw;
        } else if (cmd == 'c' || cmd == 'C') {
            Serial.println("Kalibrasi ulang...");
            imu.calibrate(300);
        }
    }

    uint32_t nowUs = micros();
    if (nowUs - lastStepUs >= RobotConfig::LOOP_PERIOD_US) {
        lastStepUs += RobotConfig::LOOP_PERIOD_US;
        imu.update(RobotConfig::DT_SEC, RobotConfig::COMP_ALPHA);
    }

    uint32_t nowMs = millis();
    if (nowMs - lastPrintMs >= 40) { // ~25 Hz agar nyaman dibaca & di-plot
        lastPrintMs = nowMs;
        if (showRaw) {
            ImuMpu6500::RawSample s{};
            if (imu.readRaw(s)) {
                Serial.printf("AX:%d AY:%d AZ:%d | GX:%d GY:%d GZ:%d | Pitch:%.2f\n",
                              s.ax, s.ay, s.az, s.gx, s.gy, s.gz, imu.filteredPitchDeg());
            }
        } else {
            Serial.printf("RawPitch:%.2f,FilteredPitch:%.2f,GyroRate:%.2f\n",
                          imu.rawAccelPitchDeg(), imu.filteredPitchDeg(), imu.gyroRateDegS());
        }
    }
}
