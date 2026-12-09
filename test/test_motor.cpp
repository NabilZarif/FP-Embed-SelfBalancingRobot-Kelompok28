#include <Arduino.h>
#include "config.h"
#include "motor_l298n.h"

MotorL298N motor;

void printHelp() {
    Serial.println("\n=== TEST MOTOR L298N + DINAMO KUNING TT ===");
    Serial.println("Perintah Serial (akhiri dengan Enter):");
    Serial.println("  1       -> Tes arah maju Kiri lalu Kanan (PWM +120)");
    Serial.println("  2       -> Sweep deadzone PWM (20 s/d 100, naik +5 tiap 600 ms)");
    Serial.println("  l<pwm>  -> Set PWM motor kiri saja  (contoh: l100 atau l-100)");
    Serial.println("  r<pwm>  -> Set PWM motor kanan saja (contoh: r100 atau r-100)");
    Serial.println("  b<pwm>  -> Set PWM kedua motor      (contoh: b90 atau b-90)");
    Serial.println("  s       -> STOP kedua motor");
}

void runDirectionTest() {
    Serial.println("[TEST 1] Motor KIRI maju (PWM +120) selama 1.5 detik...");
    motor.driveRaw(120, 0);
    delay(1500);
    motor.stop();
    delay(400);

    Serial.println("[TEST 1] Motor KANAN maju (PWM +120) selama 1.5 detik...");
    motor.driveRaw(0, 120);
    delay(1500);
    motor.stop();
    delay(400);

    Serial.println("[TEST 1] Keduanya maju (PWM +120) selama 1.5 detik...");
    motor.driveRaw(120, 120);
    delay(1500);
    motor.stop();
    Serial.println("Jika arah salah satu roda terbalik, ubah INVERT_MOTOR_L/R di include/config.h.");
}

void runDeadzoneSweep() {
    Serial.println("[TEST 2] Sweep deadzone PWM (20..100). Amati nilai PWM saat roda MULAI berputar!");
    for (int pwm = 20; pwm <= 100; pwm += 5) {
        if (Serial.available()) {
            char c = static_cast<char>(Serial.peek());
            if (c == 's' || c == 'S') {
                Serial.read();
                break;
            }
        }
        Serial.printf("PWM = %d\n", pwm);
        motor.driveRaw(pwm, pwm);
        delay(600);
    }
    motor.stop();
    Serial.println("Catat nilai PWM minimum lalu masukkan ke DEFAULT_DEADZONE_L/R di include/config.h.");
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    motor.begin();
    printHelp();
}

void loop() {
    if (!Serial.available()) {
        return;
    }

    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.isEmpty()) {
        return;
    }

    char cmd = static_cast<char>(tolower(line[0]));
    if (cmd == '1') {
        runDirectionTest();
    } else if (cmd == '2') {
        runDeadzoneSweep();
    } else if (cmd == 's') {
        motor.stop();
        Serial.println("STOP");
    } else if (cmd == 'l') {
        int val = line.substring(1).toInt();
        motor.driveRaw(val, 0);
        Serial.printf("Kiri PWM = %d\n", val);
    } else if (cmd == 'r') {
        int val = line.substring(1).toInt();
        motor.driveRaw(0, val);
        Serial.printf("Kanan PWM = %d\n", val);
    } else if (cmd == 'b') {
        int val = line.substring(1).toInt();
        motor.driveRaw(val, val);
        Serial.printf("Kiri & Kanan PWM = %d\n", val);
    } else {
        printHelp();
    }
}
