# Final Project: Self-Balancing Robot (ESP32-S3 + MPU-6500)

> **Kelompok:** [28]  
> **Praktikum:** Sistem Mikroprosesor dan Sistem Tertanam — Lab B401

## 1. Identitas Kelompok
| No | Nama Lengkap | NRP |
| :-: | :--- | :--- |
| 1 | Elmira Araminta Tansy | 5024241099 |
| 2 | Moh. Nabil Zarif Rofif | 5024241038 |
| 3 | Muhammad Arifin Umasangadji | 5024241083 |
---

## 2. Latar Belakang & Tujuan
Self-Balancing Robot adalah sistem robot beroda dua (*inverted pendulum*) yang secara alami tidak stabil dan mudah terjatuh tanpa kendali aktif. Proyek ini mengimplementasikan sistem kendali umpan balik tertutup (*closed-loop control*) berbasis mikrokontroler ESP32-S3 untuk mempertahankan posisi tegak robot secara mandiri, sekaligus dapat dikendalikan maju, mundur, dan berbelok melalui *remote control* Wi-Fi pada smartphone.

**Target Performa:**
- Berdiri seimbang di garis start (titik biru) tanpa penyangga eksternal.
- Bergerak maju melewati Check Point 1, 2, hingga Check Point 3 di lintasan Bunker/A108.

---

## 3. Spesifikasi Hardware dan Bill of Materials (BOM)

| No | Komponen | Spesifikasi | Jumlah | Estimasi Harga |
| :-: | :--- | :--- | :-: | --: |
| 1 | Mikrokontroler | ESP32-S3 DevKitC-1 (44-pin) | 1 | Rp - |
| 2 | Sensor IMU | MPU-6500 (I2C, `WHO_AM_I = 0x70`) | 1 | Rp - |
| 3 | Motor Driver | L298N Dual H-Bridge | 1 | Rp - |
| 4 | Aktuator | Motor DC Gearbox Kuning TT + Roda Ø65 mm | 2 | Rp - |
| 5 | Regulator Daya | Step-Down Buck Converter LM2596 (output 5.0V) | 1 | Rp 12.500 |
| 6 | Baterai | Baterai Li-Ion 2S 18650 (7.4V–8.4V) + Holder | 3 | Rp 5.000 |
| 7 | Saklar & PCB | Switch KCD1 + PCB Matrix 7×9 cm + Kabel Jumper | 1 set | Rp 32.000  |
| 8 | Sasis / Body | 3D Print PLA 3 Deck + 8× Standoff 55 mm | 1 set | Rp 67.500 |
| 9 | Spacer & Baut | Spacer 4cm, Mut Baut 10mm, dan Mur Baut 40mm | 1 set | Rp 14.200 |
| 10 | Kapasitor Elektrolit | Elco 470µF / 16V atau 1000µF / 16V (Filter ripple motor) | 1 | Rp 500 |
| 11 | Resistor | Resistor 4,7 kΩ | 5 | Rp 500 |
| | | | **Total** | **Rp 132.200** |

---

## 4. Arsitektur Sistem & Wiring Diagram

### 4.1 Blok Diagram Sistem
```mermaid
flowchart LR
    BATT["Baterai 2S (7.4-8.4V)"] --> SW["Switch KCD1"]
    SW --> L298N["L298N Motor Driver (+12V IN)"]
    SW --> BUCK["LM2596 Step-Down (5.0V)"]
    BUCK --> ESP["ESP32-S3 DevKitC-1 (5V)"]
    IMU["MPU-6500 (I2C 3.3V)"] <--> ESP
    HP["Smartphone Web Controller (192.168.4.1)"] <-->|Wi-Fi AP| ESP
    ESP -->|PWM & Arah| L298N
    L298N --> M1["Motor Kiri TT"]
    L298N --> M2["Motor Kanan TT"]
```


### 4.2 Tabel Pinout & Manajemen Daya
Pemisahan jalur daya:
- **Jalur Daya Motor:** Baterai 2S (+) → Switch KCD1 → Terminal `+12V` L298N (memisahkan lonjakan arus motor dari suplai logika).
- **Jalur Daya Logika:** Baterai 2S (+) → Switch KCD1 → `IN+` LM2596 → `OUT+` (disetel **5.0V**) → Pin `5V` ESP32-S3; lalu pin `3V3` ESP32-S3 → `VCC` MPU-6500.
- **Common Ground:** `GND` Baterai, L298N, LM2596, ESP32-S3, dan MPU-6500 wajib terhubung satu titik (*common ground*).

| Modul | Pin Modul | Pin ESP32-S3 | Keterangan |
| :--- | :--- | :--- | :--- |
| MPU-6500 | `VCC` / `NCS` | `3V3` | Mode I2C (3.3V) |
| MPU-6500 | `GND` | `GND` | Common Ground |
| MPU-6500 | `SDA` | `GPIO 8` | Data I2C (400 kHz) |
| MPU-6500 | `SCL` | `GPIO 9` | Clock I2C |
| L298N (Kiri) | `ENA` | `GPIO 4` | PWM Kiri (LEDC 1 kHz, 8-bit) |
| L298N (Kiri) | `IN1` / `IN2` | `GPIO 5` / `GPIO 6` | Arah Motor Kiri |
| L298N (Kanan) | `ENB` | `GPIO 7` | PWM Kanan (LEDC 1 kHz, 8-bit) |
| L298N (Kanan) | `IN3` / `IN4` | `GPIO 15` / `GPIO 16` | Arah Motor Kanan |

---

## 5. Implementasi Metode

### 5.1 Akuisisi & Filtering Data IMU
- Pembacaan MPU-6500 dijalankan secara periodik setiap **5 ms (200 Hz)** di `src/main.cpp`.
- Saat startup, gyro dikalibrasi selama ~1 detik (300 sampel) untuk mengurangi *zero-rate bias*.
- Sudut akselerometer (`atan2(-ax, sqrt(ay^2 + az^2))`) digabung dengan integrasi giroskop menggunakan **Complementary Filter**:
  $$\theta_k = \alpha (\theta_{k-1} + \omega_y \cdot \Delta t) + (1 - \alpha)\,\theta_{\text{accel}}, \quad \alpha = 0.98$$

### 5.2 Sistem Kontrol PID & Kompensasi
- Kontroler PID menghitung sinyal koreksi berdasarkan error sudut `pitch - (baseSetpoint + targetTilt)` dengan batas *anti-windup* pada komponen integral dan *safety cut-off* saat `|pitch| > 40°`.
- Kompensasi *deadzone* memetakan output PID ke rentang `[deadzone..255]` agar roda langsung merespons pada sudut kecil.
- **Parameter Akhir Hasil Tuning:**
  - `Kp` = `[Isi hasil tuning]`
  - `Ki` = `[Isi hasil tuning]`
  - `Kd` = `[Isi hasil tuning]`
  - `baseSetpoint` = `[Isi hasil kalibrasi]`°
  - `deadzone` = `[Isi hasil test_motor]` PWM

---

## 6. Hasil Pengujian & Data Eksperimen

### 6.1 Dokumentasi Hasil Pengujian

Dokumentasi ini berisi proses pengujian Self-Balancing Robot, meliputi:
- Pengujian arah putaran motor kiri dan kanan.
- Pengujian PWM motor untuk menentukan nilai minimum agar roda mulai berputar (deadzone).
- Pengujian respons motor terhadap variasi nilai PWM.
- Pengujian keseimbangan robot menggunakan sensor MPU-6500.
- Pengujian sistem kendali PID dan pergerakan robot pada lintasan.

**Link Dokumentasi Hasil Pengujian dan Video:**

[Klik di sini untuk melihat dokumentasi pengujian Self-Balancing Robot](https://drive.google.com/drive/folders/1X8UT7ltNIBTyUzutm_OxOA6jTyxYw4d4?usp=drive_link)

---

## 7. Analisis Kendala & Evaluasi
- **Deadzone motor & drop tegangan L298N pada baterai 2S:** Diatasi dengan pengukuran *deadzone* melalui `test/test_motor.cpp`, pemetaan kompensasi PWM di `include/motor_l298n.h`, serta menjaga baterai 2S terisi penuh sebelum pengujian agar LM2596 tidak *brownout*.
- **Getaran mekanis & koneksi kabel:** Diatasi dengan menyolder rangkaian di PCB 7×9 cm dan membaut kencang modul MPU-6500.
- **Keterbatasan lain & perbaikan:** [Isi kendala aktual yang ditemui saat perakitan & pengujian].

---

## 8. Kesimpulan & Video Demonstrasi
- **Kesimpulan:** [Isi ringkasan pencapaian performa robot di lintasan].
- **Link Video Demonstrasi:** [Tempel tautan Google Drive / YouTube video uji coba robot]
