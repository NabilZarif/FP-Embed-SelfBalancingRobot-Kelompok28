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
  - `Kp` = `[48]`
  - `Ki` = `[18]`
  - `Kd` = `[1,20]`
  - `Kv` = `[11]`
  - `Kt` = `[-0,20]`
  - `Trim` = `[5,39]`
  - `deadzone` = `[35]` PW5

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

[Klik di sini untuk melihat dokumentasi pengujian Self-Balancing Robot](https://drive.google.com/drive/folders/1NndJfXxrJi5yicOWFsw4c1IpJfCZ2mmp?usp=drive_link)

---


## 7. Analisis Kendala & Evaluasi

Selama proses perakitan, pemrograman, dan pengujian Self-Balancing Robot, terdapat beberapa kendala yang memengaruhi proses pengembangan serta performa robot. Berikut merupakan kendala yang ditemukan beserta evaluasi dan solusi yang dilakukan.

### 7.1 Analisis Kendala

1. **Kesalahan Wiring**
   - Pada tahap awal perakitan ditemukan kesalahan penyambungan kabel antara ESP32-S3, MPU-6500, dan motor driver L298N.
   - Kesalahan wiring menyebabkan beberapa komponen tidak bekerja sesuai fungsinya.
   - **Evaluasi:** Melakukan pengecekan ulang koneksi berdasarkan wiring diagram, memastikan kesesuaian pin, serta memeriksa sambungan VCC, GND, SDA, dan SCL sebelum sistem dijalankan.

2. **Proses Tuning PID Membutuhkan Waktu Lama**
   - Penentuan nilai Kp, Ki, dan Kd membutuhkan beberapa kali percobaan karena respons robot belum stabil pada pengaturan awal.
   - Perubahan parameter PID memengaruhi respons motor dan kemampuan robot dalam mempertahankan keseimbangan.
   - **Evaluasi:** Melakukan tuning secara bertahap dengan mengubah parameter satu per satu serta mengamati respons robot melalui Serial Monitor dan Serial Plotter.

3. **Arah Rangkaian atau Putaran Motor Terbalik**
   - Ditemukan ketidaksesuaian arah putaran motor terhadap arah koreksi yang dibutuhkan robot.
   - Kondisi ini menyebabkan pergerakan motor tidak sesuai dengan respons kemiringan robot.
   - **Evaluasi:** Melakukan pengujian motor kiri dan kanan secara terpisah, kemudian menyesuaikan konfigurasi arah putaran melalui parameter `INVERT_MOTOR_L/R` pada program.

4. **Beberapa Komponen Mengalami Gangguan (Down)**
   - Dalam proses pengujian, beberapa komponen mengalami gangguan sehingga sistem tidak selalu dapat bekerja secara konsisten.
   - Hal ini menghambat proses pengujian dan membutuhkan pemeriksaan ulang terhadap kondisi komponen maupun koneksinya.
   - **Evaluasi:** Melakukan pengecekan komponen secara bertahap, menguji setiap modul secara terpisah, serta memastikan suplai tegangan dan koneksi dalam kondisi baik sebelum pengujian keseluruhan sistem.

5. **Distribusi Titik Berat Robot Tidak Seimbang**
   - Susunan komponen pada setiap deck menyebabkan distribusi massa robot belum merata.
   - Posisi titik berat yang kurang tepat memengaruhi kestabilan robot ketika mempertahankan posisi tegak.
   - **Evaluasi:** Menata ulang posisi baterai dan komponen lainnya agar distribusi beban lebih merata serta memastikan pemasangan setiap komponen terpasang dengan kuat.

6. **Biaya dan Keterbatasan Peralatan**
   - Beberapa peralatan dan komponen pendukung memiliki harga yang relatif mahal sehingga meningkatkan kebutuhan biaya selama proses pengerjaan proyek.
   - Keterbatasan ketersediaan peralatan juga dapat memperlambat proses perakitan dan pengujian.
   - **Evaluasi:** Memanfaatkan peralatan laboratorium yang tersedia, menggunakan komponen secara efisien, serta melakukan perencanaan kebutuhan komponen dan anggaran sejak awal.

### 7.2 Evaluasi Keseluruhan

Berdasarkan proses pengerjaan proyek, keberhasilan pengembangan Self-Balancing Robot tidak hanya bergantung pada pemrograman, tetapi juga dipengaruhi oleh ketepatan wiring, kondisi komponen, konfigurasi arah motor, distribusi titik berat, dan proses tuning PID.

Oleh karena itu, diperlukan pengujian secara bertahap mulai dari pemeriksaan hardware, pengujian motor, kalibrasi sensor MPU-6500, hingga penyesuaian parameter PID. Evaluasi tersebut menjadi dasar perbaikan agar robot dapat bekerja lebih stabil, responsif, dan mampu mempertahankan keseimbangan secara mandiri.


---

## 8. Kesimpulan 
- **Kesimpulan:** Berdasarkan proses perancangan, perakitan, implementasi, dan pengujian Final Project Self-Balancing Robot berbasis ESP32-S3 dan sensor MPU-6500, dapat disimpulkan bahwa proyek ini berhasil melalui tahap realisasi perangkat keras dan implementasi sistem kendali keseimbangan. Robot dirancang menggunakan dua motor DC sebagai aktuator, driver L298N sebagai pengendali motor, serta sensor MPU-6500 sebagai perangkat untuk membaca perubahan percepatan dan kecepatan sudut robot.

Pada sisi perangkat lunak, sistem menggunakan metode **Complementary Filter** untuk menggabungkan data akselerometer dan giroskop dalam memperoleh estimasi sudut kemiringan (*pitch*). Selanjutnya, metode **PID Controller** digunakan untuk menghasilkan sinyal koreksi berdasarkan selisih antara sudut aktual dan setpoint agar motor dapat memberikan respons terhadap perubahan kemiringan robot. Sistem juga dilengkapi dengan kompensasi *deadzone* PWM untuk membantu mengatasi keterbatasan respons awal motor DC.

Berdasarkan hasil konfigurasi dan tuning, diperoleh parameter kendali berupa Kp = 48, Ki = 18, Kd = 1,20, Kv = 12, dan Kt = -0,20, dengan nilai deadzone sebesar 35 PWM. Parameter tersebut digunakan sebagai konfigurasi pengendalian motor dalam proses pengujian robot.

Selama pengerjaan proyek, ditemukan beberapa kendala, seperti kesalahan wiring, arah putaran motor yang terbalik, gangguan pada beberapa komponen, proses tuning PID yang membutuhkan waktu cukup lama, serta distribusi titik berat robot yang belum seimbang. Kendala tersebut menjadi bahan evaluasi untuk melakukan pemeriksaan rangkaian, penyesuaian konfigurasi motor, perbaikan mekanik, dan penyempurnaan parameter kendali.

Secara keseluruhan, proyek ini memberikan pemahaman mengenai penerapan sistem kendali umpan balik tertutup, pengolahan data sensor IMU, penggunaan mikrokontroler ESP32-S3, serta integrasi perangkat keras dan perangkat lunak dalam sistem robotika. Pengembangan selanjutnya diperlukan untuk meningkatkan kestabilan robot, mengoptimalkan distribusi titik berat, dan menyempurnakan respons PID agar robot dapat mempertahankan posisi tegak secara mandiri serta mencapai seluruh Check Point pada lintasan Bunker/A108.
.
