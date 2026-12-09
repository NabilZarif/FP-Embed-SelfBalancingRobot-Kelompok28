#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "config.h"
#include "imu_mpu6500.h"
#include "motor_l298n.h"

ImuMpu6500 imu;
MotorL298N motor;
WebServer server(80);

// Parameter kendali yang bisa di-tuning live lewat Serial maupun HP
struct ControlParams {
    float kp = RobotConfig::DEFAULT_KP;
    float ki = RobotConfig::DEFAULT_KI;
    float kd = RobotConfig::DEFAULT_KD;
    float baseSetpoint = RobotConfig::DEFAULT_SETPOINT_DEG;
    int deadzone = RobotConfig::DEFAULT_DEADZONE_L;
} params;

// State kendali & remote
enum class MoveCmd : uint8_t { STOP, FWD, BWD, LEFT, RIGHT };

MoveCmd activeCmd = MoveCmd::STOP;
uint32_t lastRemoteMs = 0;

float targetTilt = 0.0f;
float turnOffset = 0.0f;
float integralSum = 0.0f;
bool fallen = false;
uint16_t uprightRecoverTicks = 0;
bool plotterEnabled = false;

uint32_t lastLoopUs = 0;
uint32_t lastPlotMs = 0;

const char INDEX_HTML[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Self-Balancing Robot ESP32-S3</title>
<style>
  * { box-sizing: border-box; font-family: system-ui, sans-serif; }
  body { margin: 0; padding: 14px; background: #0f172a; color: #f1f5f9; }
  .wrap { max-width: 420px; margin: 0 auto; display: flex; flex-direction: column; gap: 12px; }
  .card { background: #1e293b; border: 1px solid #334155; border-radius: 12px; padding: 12px; }
  h1 { font-size: 16px; margin: 0 0 8px; color: #38bdf8; text-align: center; }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .stat { background: #0f172a; border-radius: 8px; padding: 8px; text-align: center; }
  .stat small { display: block; color: #94a3b8; font-size: 11px; }
  .stat b { font-size: 16px; font-family: monospace; }
  .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
  .dpad button {
    height: 60px; border: 1px solid #475569; border-radius: 12px;
    background: #334155; color: #fff; font-size: 14px; font-weight: 700;
    touch-action: none; user-select: none;
  }
  .dpad button:active, .dpad button.on { background: #0284c7; border-color: #38bdf8; }
  .dpad .stop { background: #991b1b; border-color: #ef4444; }
  label { display: flex; justify-content: space-between; font-size: 12px; margin-top: 8px; color: #cbd5e1; }
  input[type=number] {
    width: 90px; background: #0f172a; color: #fff; border: 1px solid #475569;
    border-radius: 6px; padding: 4px 6px; font-family: monospace;
  }
  .btn-save {
    width: 100%; margin-top: 10px; padding: 10px; border: 0; border-radius: 8px;
    background: #0284c7; color: #fff; font-weight: 700; font-size: 14px;
  }
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <h1>Self-Balancing Robot Controller</h1>
    <div class="grid2">
      <div class="stat"><small>STATUS</small><b id="st">-</b></div>
      <div class="stat"><small>PITCH (deg)</small><b id="ang">0.0</b></div>
      <div class="stat"><small>PWM KIRI</small><b id="pl">0</b></div>
      <div class="stat"><small>PWM KANAN</small><b id="pr">0</b></div>
    </div>
  </div>

  <div class="card">
    <div class="dpad">
      <div></div><button data-dir="fwd">MAJU</button><div></div>
      <button data-dir="left">KIRI</button>
      <button class="stop" data-dir="stop">STOP</button>
      <button data-dir="right">KANAN</button>
      <div></div><button data-dir="bwd">MUNDUR</button><div></div>
    </div>
  </div>

  <div class="card">
    <h1 style="font-size:14px;margin-bottom:4px;">Live PID & Kalibrasi</h1>
    <label>Kp <input id="kp" type="number" step="0.5"></label>
    <label>Ki <input id="ki" type="number" step="1"></label>
    <label>Kd <input id="kd" type="number" step="0.05"></label>
    <label>Setpoint (deg) <input id="sp" type="number" step="0.1"></label>
    <label>Deadzone PWM <input id="dz" type="number" step="1"></label>
    <button class="btn-save" onclick="saveTune()">Terapkan Parameter</button>
  </div>
</div>

<script>
let holdTimer = null;
let curDir = 'stop';

function sendCmd(dir) {
  fetch('/cmd?dir=' + dir).catch(() => {});
}

function startHold(dir, btn) {
  curDir = dir;
  document.querySelectorAll('.dpad button').forEach(b => b.classList.remove('on'));
  btn.classList.add('on');
  sendCmd(dir);
  clearInterval(holdTimer);
  if (dir !== 'stop') {
    holdTimer = setInterval(() => sendCmd(curDir), 200);
  }
}

function stopHold() {
  clearInterval(holdTimer);
  holdTimer = null;
  curDir = 'stop';
  document.querySelectorAll('.dpad button').forEach(b => b.classList.remove('on'));
  sendCmd('stop');
}

document.querySelectorAll('.dpad button').forEach(btn => {
  const dir = btn.dataset.dir;
  if (dir === 'stop') {
    btn.addEventListener('pointerdown', e => { e.preventDefault(); stopHold(); });
  } else {
    btn.addEventListener('pointerdown', e => { e.preventDefault(); startHold(dir, btn); });
    btn.addEventListener('pointerup', stopHold);
    btn.addEventListener('pointercancel', stopHold);
    btn.addEventListener('pointerleave', () => { if (curDir === dir) stopHold(); });
  }
});

let loadedTune = false;
async function pollState() {
  try {
    const r = await fetch('/state');
    const d = await r.json();
    const st = document.getElementById('st');
    st.textContent = d.fallen ? 'JATUH' : 'SEIMBANG';
    st.style.color = d.fallen ? '#ef4444' : '#22c55e';
    document.getElementById('ang').textContent = d.pitch.toFixed(1);
    document.getElementById('pl').textContent = d.pwmL;
    document.getElementById('pr').textContent = d.pwmR;
    if (!loadedTune) {
      document.getElementById('kp').value = d.kp;
      document.getElementById('ki').value = d.ki;
      document.getElementById('kd').value = d.kd;
      document.getElementById('sp').value = d.sp;
      document.getElementById('dz').value = d.dz;
      loadedTune = true;
    }
  } catch {}
}

function saveTune() {
  const q = new URLSearchParams({
    kp: document.getElementById('kp').value,
    ki: document.getElementById('ki').value,
    kd: document.getElementById('kd').value,
    sp: document.getElementById('sp').value,
    dz: document.getElementById('dz').value
  });
  fetch('/tune?' + q.toString()).catch(() => {});
}

setInterval(pollState, 250);
pollState();
</script>
</body>
</html>)HTML";

MoveCmd parseDir(const String& dir) {
    if (dir == "fwd") return MoveCmd::FWD;
    if (dir == "bwd") return MoveCmd::BWD;
    if (dir == "left") return MoveCmd::LEFT;
    if (dir == "right") return MoveCmd::RIGHT;
    return MoveCmd::STOP;
}

void setupWebServer() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(RobotConfig::WIFI_AP_SSID, RobotConfig::WIFI_AP_PASS);

    server.on("/", HTTP_GET, []() {
        server.send_P(200, "text/html", INDEX_HTML);
    });

    server.on("/cmd", HTTP_GET, []() {
        if (server.hasArg("dir")) {
            activeCmd = parseDir(server.arg("dir"));
            lastRemoteMs = millis();
        }
        server.send(200, "text/plain", "OK");
    });

    server.on("/tune", HTTP_GET, []() {
        if (server.hasArg("kp")) params.kp = server.arg("kp").toFloat();
        if (server.hasArg("ki")) params.ki = server.arg("ki").toFloat();
        if (server.hasArg("kd")) params.kd = server.arg("kd").toFloat();
        if (server.hasArg("sp")) params.baseSetpoint = server.arg("sp").toFloat();
        if (server.hasArg("dz")) {
            params.deadzone = constrain(server.arg("dz").toInt(), 0, 120);
            motor.setDeadzone(params.deadzone, params.deadzone);
        }
        server.send(200, "text/plain", "TUNED");
    });

    server.on("/state", HTTP_GET, []() {
        char json[192];
        snprintf(json, sizeof(json),
                 "{\"fallen\":%s,\"pitch\":%.2f,\"pwmL\":%d,\"pwmR\":%d,"
                 "\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,\"sp\":%.2f,\"dz\":%d}",
                 fallen ? "true" : "false",
                 imu.filteredPitchDeg(),
                 motor.lastPwmL(), motor.lastPwmR(),
                 params.kp, params.ki, params.kd, params.baseSetpoint, params.deadzone);
        server.send(200, "application/json", json);
    });

    server.begin();
}

void handleSerialCommands() {
    if (!Serial.available()) {
        return;
    }
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.isEmpty()) {
        return;
    }

    char cmd = static_cast<char>(tolower(line[0]));
    float val = line.substring(1).toFloat();
    if (cmd == 'p') params.kp = val;
    else if (cmd == 'i') params.ki = val;
    else if (cmd == 'd') params.kd = val;
    else if (cmd == 's') params.baseSetpoint = val;
    else if (cmd == 'z') {
        params.deadzone = constrain(static_cast<int>(val), 0, 120);
        motor.setDeadzone(params.deadzone, params.deadzone);
    } else if (cmd == 't') {
        plotterEnabled = !plotterEnabled;
        Serial.printf("Plotter: %s\n", plotterEnabled ? "ON" : "OFF");
        return;
    } else {
        Serial.println("Perintah: p<Kp> i<Ki> d<Kd> s<Setpoint> z<Deadzone> t(toggle plotter)");
        return;
    }

    Serial.printf("Updated -> Kp=%.2f Ki=%.2f Kd=%.2f Setpoint=%.2f Dz=%d\n",
                  params.kp, params.ki, params.kd, params.baseSetpoint, params.deadzone);
}

void stepControlLoop() {
    if (!imu.update(RobotConfig::DT_SEC, RobotConfig::COMP_ALPHA)) {
        motor.stop();
        return;
    }

    float pitch = imu.filteredPitchDeg();
    float pitchRate = imu.gyroRateDegS();

    // Failsafe remote: hentikan perintah gerak jika tidak ada heartbeat > 600 ms
    if (millis() - lastRemoteMs > RobotConfig::REMOTE_FAILSAFE_MS) {
        activeCmd = MoveCmd::STOP;
    }

    float desiredTilt = 0.0f;
    float desiredTurn = 0.0f;
    if (activeCmd == MoveCmd::FWD) desiredTilt = RobotConfig::REMOTE_TILT_DEG;
    else if (activeCmd == MoveCmd::BWD) desiredTilt = -RobotConfig::REMOTE_TILT_DEG;
    else if (activeCmd == MoveCmd::LEFT) desiredTurn = -RobotConfig::REMOTE_TURN_PWM;
    else if (activeCmd == MoveCmd::RIGHT) desiredTurn = RobotConfig::REMOTE_TURN_PWM;

    targetTilt += (desiredTilt - targetTilt) * 0.08f;
    turnOffset += (desiredTurn - turnOffset) * 0.12f;

    // Deteksi jatuh & auto-rearm saat robot diangkat kembali tegak
    if (fabsf(pitch) > RobotConfig::FALL_ANGLE_DEG) {
        fallen = true;
        uprightRecoverTicks = 0;
    } else if (fallen) {
        if (fabsf(pitch) < 8.0f) {
            if (++uprightRecoverTicks >= 200) { // Tegak stabil ~1 detik
                fallen = false;
                integralSum = 0.0f;
                uprightRecoverTicks = 0;
            }
        } else {
            uprightRecoverTicks = 0;
        }
    }

    if (fallen) {
        integralSum = 0.0f;
        motor.stop();
        return;
    }

    float setpoint = params.baseSetpoint + targetTilt;
    float error = pitch - setpoint;

    integralSum = constrain(integralSum + error * RobotConfig::DT_SEC,
                            -RobotConfig::INTEGRAL_LIMIT,
                            RobotConfig::INTEGRAL_LIMIT);

    float pidOut = params.kp * error + params.ki * integralSum + params.kd * pitchRate;
    int baseCmd = constrain(static_cast<int>(lroundf(pidOut)), -RobotConfig::PWM_MAX, RobotConfig::PWM_MAX);

    int cmdL = constrain(baseCmd + static_cast<int>(lroundf(turnOffset)), -RobotConfig::PWM_MAX, RobotConfig::PWM_MAX);
    int cmdR = constrain(baseCmd - static_cast<int>(lroundf(turnOffset)), -RobotConfig::PWM_MAX, RobotConfig::PWM_MAX);
    motor.driveCompensated(cmdL, cmdR);
}

void setup() {
    Serial.begin(115200);
    delay(600);
    Serial.println("\n=== SELF-BALANCING ROBOT ESP32-S3 (MPU-6500 + L298N) ===");

    motor.begin();
    motor.setDeadzone(params.deadzone, params.deadzone);

    if (!imu.begin()) {
        Serial.printf("[ERROR] MPU-6500 tidak ditemukan di 0x%02X (WHO_AM_I=0x%02X)\n",
                      RobotConfig::MPU6500_ADDR, imu.whoAmI());
        while (true) {
            delay(1000);
        }
    }
    Serial.printf("[OK] IMU WHO_AM_I = 0x%02X. Tahan robot tegak untuk kalibrasi...\n", imu.whoAmI());
    imu.calibrate(300);
    Serial.printf("[OK] Gyro bias = %.3f deg/s\n", imu.gyroBiasDegS());

    setupWebServer();
    Serial.printf("[OK] Wi-Fi AP '%s' aktif. Buka http://%s di HP!\n",
                  RobotConfig::WIFI_AP_SSID, WiFi.softAPIP().toString().c_str());

    lastLoopUs = micros();
}

void loop() {
    uint32_t nowUs = micros();
    if (nowUs - lastLoopUs >= RobotConfig::LOOP_PERIOD_US) {
        // Cegah catch-up burst jika sempat ada jeda panjang
        if (nowUs - lastLoopUs > RobotConfig::LOOP_PERIOD_US * 4) {
            lastLoopUs = nowUs;
        } else {
            lastLoopUs += RobotConfig::LOOP_PERIOD_US;
        }
        stepControlLoop();
    }

    server.handleClient();
    handleSerialCommands();

    if (plotterEnabled && (millis() - lastPlotMs >= 40)) {
        lastPlotMs = millis();
        Serial.printf("RawPitch:%.2f,FilteredPitch:%.2f,Setpoint:%.2f,PWM:%d\n",
                      imu.rawAccelPitchDeg(), imu.filteredPitchDeg(),
                      params.baseSetpoint + targetTilt, motor.lastPwmL());
    }
}
