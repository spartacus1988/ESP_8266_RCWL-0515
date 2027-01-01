#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <user_interface.h>

namespace {

// -----------------------------------------------------------------------------
// Hardware / user settings (Wemos D1 mini / NodeMCU, ESP8266)
// -----------------------------------------------------------------------------

// Sensor input: D0 = GPIO16. This is the only ESP8266 GPIO with an internal
// pull-down (INPUT_PULLDOWN_16), so an unconnected sensor input reads LOW
// (no false motion) and no external resistor is needed for an active HIGH
// sensor. GPIO16 has no interrupts, but the firmware only polls it every 200 ms.
constexpr uint8_t kSensorPin = 16;

// RCWL-0516/RCWL-0515 modules normally output HIGH while motion is detected.
// If your module outputs LOW on detection, change this to LOW and preferably
// move the sensor to a regular pin with INPUT_PULLUP (e.g. D5 = GPIO14):
// GPIO16 has no internal pull-up.
constexpr uint8_t kSensorActiveLevel = HIGH;

// Outputs are wired and controlled the same way as in spartacus1988/esp8266-light:
//   - relay module on D1 = GPIO5, active HIGH by default (kRelayActiveHigh)
//   - built-in blue LED on D4 = GPIO2, active LOW (kLedActiveLow)
// Both outputs always switch together: relay is the lamp, LED is its indicator.
constexpr uint8_t kRelayPin = 5;       // D1 -> relay module IN
constexpr bool kRelayActiveHigh = true; // false if your relay module is active LOW
constexpr uint8_t kLedPin = 2;         // D4 -> built-in LED
constexpr bool kLedActiveLow = true;   // D1 mini / NodeMCU LED lights on LOW

// The light turns on with motion and turns off after 5 minutes without motion.
// Every new motion signal restarts the 5-minute hold time.
constexpr uint32_t kLightHoldMs = 5UL * 60UL * 1000UL;
constexpr uint32_t kLightHoldSeconds = kLightHoldMs / 1000UL;

constexpr uint32_t kSampleIntervalMs = 200;
constexpr uint32_t kSerialHeartbeatMs = 1000;
constexpr uint32_t kSerialBaud = 115200;

// Default AP credentials. They are used on first boot; after that the SSID and
// password can be changed from the web page (or POST /api/wifi) and are stored
// in EEPROM, so they survive reboots and power cycles.
// WPA2 requires a password of 8..63 characters.
constexpr char kDefaultApSsid[] = "RCWL-0515-ESP8266";
constexpr char kDefaultApPassword[] = "presence123";
constexpr uint8_t kApChannel = 1;
constexpr uint8_t kApMaxClients = 4;

// ESP8266 output power is set in dBm (0 ... 20.5). 8.5 dBm is plenty for a
// room and lowers peak current, which helps boards with a weak 3.3 V regulator.
constexpr float kApTxPowerDbm = 8.5f;
constexpr uint32_t kApStatusIntervalMs = 5000;

constexpr uint8_t kApIp0 = 192;
constexpr uint8_t kApIp1 = 168;
constexpr uint8_t kApIp2 = 4;
constexpr uint8_t kApIp3 = 1;

// -----------------------------------------------------------------------------
// State
// -----------------------------------------------------------------------------

struct SensorState {
  bool presence;
  uint8_t rawLevel;
  uint32_t lastSampleMs;
  uint32_t lastChangeMs;
};

struct LightState {
  bool on;
  uint32_t turnedOnMs;    // when the light last changed off -> on
  uint32_t lastMotionMs;  // last sample with motion; hold time counts from here
};

ESP8266WebServer g_server(80);
SensorState g_sensor = {false, LOW, 0, 0};
LightState g_light = {false, 0, 0};

// true  -> motion sensor controls the light (auto / original RCWL logic)
// false -> light is controlled manually from web page or API (like esp8266-light)
bool g_autoMode = true;

uint32_t g_lastHeartbeatMs = 0;
uint32_t g_lastApStatusMs = 0;
float g_txPowerDbm = kApTxPowerDbm;

bool g_restartPending = false;
uint32_t g_restartAtMs = 0;

// Active AP credentials (defaults or values loaded from EEPROM / saved via web).
char g_apSsid[33] = "";
char g_apPassword[64] = "";

bool g_apReconfigPending = false;
uint32_t g_apReconfigAtMs = 0;

// Boot counter kept in RTC user memory (survives software/WDT resets,
// unlike a plain variable; cleared on power loss).
constexpr uint32_t kRtcMagic = 0x0515E826UL;
struct RtcBootData {
  uint32_t magic;
  uint32_t bootCount;
};

// Wi-Fi settings persisted in EEPROM.
constexpr uint32_t kWifiConfigMagic = 0x57494649UL;  // "WIFI"
struct WifiConfig {
  uint32_t magic;
  char ssid[33];
  char password[64];
};

// -----------------------------------------------------------------------------
// LED / relay helpers (same logic as spartacus1988/esp8266-light)
// -----------------------------------------------------------------------------

// Returns the pin level for a requested state.
// activeHigh == true  -> device is ON when pin is HIGH
// activeHigh == false -> device is ON when pin is LOW
constexpr uint8_t levelFor(bool on, bool activeHigh) {
  return (on == activeHigh) ? static_cast<uint8_t>(HIGH) : static_cast<uint8_t>(LOW);
}

void writeOutputs(bool on) {
  // Relay: kRelayActiveHigh tells whether HIGH switches it on.
  digitalWrite(kRelayPin, levelFor(on, kRelayActiveHigh));
  // LED: kLedActiveLow means it lights on LOW, so "active high" is !kLedActiveLow.
  digitalWrite(kLedPin, levelFor(on, !kLedActiveLow));
}

// -----------------------------------------------------------------------------
// Web page (stored in flash, no external resources)
// -----------------------------------------------------------------------------

const char kIndexHtml[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Датчик присутствия RCWL-0515 • ESP8266</title>
<style>
  :root {
    color-scheme: dark;
    --bg: #080d19;
    --border: #26344f;
    --text: #edf3ff;
    --muted: #94a7c8;
    --idle: #38bdf8;
    --active: #fb923c;
    --lamp: #fde047;
    --lamp-deep: #f59e0b;
    --ok: #34d399;
    --error: #f87171;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0;
    min-height: 100vh;
    display: flex;
    align-items: center;
    justify-content: center;
    padding: 24px 16px;
    font-family: ui-sans-serif, system-ui, -apple-system, "Segoe UI", Roboto, Arial, sans-serif;
    color: var(--text);
    background: radial-gradient(circle at 50% 0%, #16223d 0%, var(--bg) 62%);
    transition: background 0.35s ease;
  }
  body.active {
    background: radial-gradient(circle at 50% 0%, #3d2617 0%, var(--bg) 62%);
  }
  .card {
    width: min(100%, 580px);
    padding: 28px;
    border: 1px solid var(--border);
    border-radius: 24px;
    background: linear-gradient(180deg, rgba(21, 31, 53, 0.97), rgba(13, 20, 36, 0.97));
    box-shadow: 0 24px 70px rgba(0, 0, 0, 0.45);
  }
  .eyebrow {
    color: var(--muted);
    font-size: 12px;
    font-weight: 700;
    letter-spacing: 0.12em;
    text-transform: uppercase;
  }
  .status-row {
    display: flex;
    align-items: center;
    gap: 18px;
    margin-top: 22px;
  }
  .dot {
    flex: 0 0 auto;
    width: 54px;
    height: 54px;
    border-radius: 50%;
    background: #64748b;
    box-shadow: 0 0 0 8px rgba(100, 116, 139, 0.14);
    transition: background 0.2s ease, box-shadow 0.2s ease;
  }
  body.has-data:not(.active) .dot {
    background: var(--idle);
    box-shadow: 0 0 0 8px rgba(56, 189, 248, 0.13), 0 0 28px rgba(56, 189, 248, 0.55);
  }
  body.has-data.active .dot {
    background: var(--active);
    box-shadow: 0 0 0 8px rgba(251, 146, 60, 0.16), 0 0 32px rgba(251, 146, 60, 0.65);
    animation: pulse 1.1s ease-in-out infinite;
  }
  @keyframes pulse {
    0%, 100% { transform: scale(1); }
    50% { transform: scale(1.07); }
  }
  .status {
    font-size: clamp(21px, 5vw, 29px);
    line-height: 1.15;
    font-weight: 800;
    letter-spacing: -0.02em;
  }
  .hint {
    min-height: 44px;
    margin: 12px 0 18px;
    color: var(--muted);
    font-size: 15px;
    line-height: 1.45;
  }
  .lamp-panel {
    display: flex;
    align-items: center;
    gap: 22px;
    margin-bottom: 16px;
    padding: 18px 20px;
    border: 1px solid rgba(255, 255, 255, 0.07);
    border-radius: 20px;
    background: rgba(255, 255, 255, 0.035);
    transition: border-color 0.25s ease, background 0.25s ease;
  }
  body.light-on .lamp-panel {
    border-color: rgba(253, 224, 71, 0.38);
    background: rgba(253, 224, 71, 0.07);
  }
  .lamp-dot {
    flex: 0 0 auto;
    width: 96px;
    height: 96px;
    border-radius: 50%;
    background: radial-gradient(circle at 35% 30%, #475569, #1e293b 70%);
    box-shadow: inset 0 0 0 1px rgba(255, 255, 255, 0.08);
    transition: background 0.25s ease, box-shadow 0.25s ease, transform 0.25s ease;
  }
  body.light-on .lamp-dot {
    background: radial-gradient(circle at 35% 30%, #fff7c2 0%, var(--lamp) 36%, var(--lamp-deep) 100%);
    box-shadow: 0 0 0 10px rgba(253, 224, 71, 0.13), 0 0 46px rgba(253, 224, 71, 0.75), inset 0 0 18px rgba(255, 255, 255, 0.55);
    transform: scale(1.03);
  }
  .lamp-info {
    min-width: 0;
  }
  .lamp-title {
    color: var(--muted);
    font-size: 12px;
    font-weight: 700;
    letter-spacing: 0.08em;
    text-transform: uppercase;
  }
  .lamp-status {
    margin: 4px 0 6px;
    font-size: clamp(20px, 4.5vw, 25px);
    line-height: 1.15;
    font-weight: 800;
    letter-spacing: -0.01em;
    transition: color 0.25s ease;
  }
  body.light-on .lamp-status {
    color: var(--lamp);
  }
  .lamp-timer {
    color: var(--muted);
    font-size: 14px;
    line-height: 1.55;
    font-variant-numeric: tabular-nums;
  }
  .actions {
    display: flex;
    flex-wrap: wrap;
    gap: 10px;
    margin: 0 0 14px;
  }
  .btn {
    flex: 1 1 150px;
    display: block;
    padding: 14px 12px;
    border: 0;
    border-radius: 14px;
    text-align: center;
    text-decoration: none;
    font-family: inherit;
    font-size: 15px;
    font-weight: 800;
    letter-spacing: 0.01em;
    color: #08111f;
    background: #38d07a;
    cursor: pointer;
    transition: filter 0.15s ease, transform 0.15s ease;
  }
  .btn:hover { filter: brightness(1.08); }
  .btn:active { transform: scale(0.98); }
  .btn:disabled { opacity: 0.55; cursor: default; filter: none; transform: none; }
  .btn.off { background: #ff5c5c; color: #1a0808; }
  .btn.warn { background: #3a3f4b; color: #eaeef5; }
  .mode-row {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 14px;
    margin: 0 0 10px;
    padding: 12px 16px;
    border: 1px solid rgba(255, 255, 255, 0.07);
    border-radius: 16px;
    background: rgba(255, 255, 255, 0.035);
  }
  .mode-title {
    color: var(--muted);
    font-size: 13px;
    font-weight: 700;
    letter-spacing: 0.06em;
    text-transform: uppercase;
  }
  .mode-toggle {
    display: flex;
    align-items: center;
    gap: 10px;
    font-size: 13px;
    font-weight: 800;
    color: var(--muted);
  }
  .mode-toggle > span { transition: color 0.2s ease; }
  .mode-toggle > span.active { color: var(--text); }
  .switch { position: relative; display: inline-block; width: 52px; height: 28px; flex: 0 0 auto; }
  .switch input { opacity: 0; width: 0; height: 0; }
  .slider {
    position: absolute;
    inset: 0;
    cursor: pointer;
    border-radius: 28px;
    background: #3a3f4b;
    transition: background 0.2s ease;
  }
  .slider:before {
    content: "";
    position: absolute;
    width: 22px;
    height: 22px;
    left: 3px;
    top: 3px;
    border-radius: 50%;
    background: #edf3ff;
    transition: transform 0.2s ease;
  }
  .switch input:checked + .slider { background: #4aa3ff; }
  .switch input:checked + .slider:before { transform: translateX(24px); }
  .switch input:disabled + .slider { opacity: 0.55; cursor: default; }
  .mode-line {
    margin: 0 0 16px;
    color: var(--muted);
    font-size: 14px;
    line-height: 1.45;
  }
  .mode-line b { color: var(--text); }
  .wifi-panel {
    margin-top: 16px;
    padding: 18px 20px;
    border: 1px solid rgba(255, 255, 255, 0.07);
    border-radius: 20px;
    background: rgba(255, 255, 255, 0.035);
  }
  .wifi-title {
    margin-bottom: 12px;
    color: var(--muted);
    font-size: 12px;
    font-weight: 700;
    letter-spacing: 0.08em;
    text-transform: uppercase;
  }
  .field { display: block; margin-bottom: 12px; }
  .field > span {
    display: block;
    margin-bottom: 6px;
    color: var(--muted);
    font-size: 13px;
  }
  .field input {
    width: 100%;
    padding: 12px 14px;
    border: 1px solid var(--border);
    border-radius: 12px;
    background: #0b1324;
    color: var(--text);
    font-family: inherit;
    font-size: 16px;
    outline: none;
  }
  .field input:focus { border-color: #4aa3ff; }
  .pass-wrap { position: relative; }
  .pass-wrap input { padding-right: 52px; }
  .eye-btn {
    position: absolute;
    right: 6px;
    top: 50%;
    transform: translateY(-50%);
    width: 40px;
    height: 40px;
    padding: 0;
    border: 0;
    border-radius: 10px;
    display: flex;
    align-items: center;
    justify-content: center;
    background: transparent;
    color: var(--muted);
    cursor: pointer;
  }
  .eye-btn:hover { color: var(--text); background: rgba(255, 255, 255, 0.06); }
  .eye-btn svg { width: 22px; height: 22px; fill: currentColor; }
  .eye-btn .slash { display: block; }
  .eye-btn.revealed .slash { display: none; }
  .wifi-msg {
    min-height: 20px;
    margin-top: 10px;
    color: var(--muted);
    font-size: 13px;
    line-height: 1.4;
  }
  .wifi-msg.ok { color: var(--ok); }
  .wifi-msg.err { color: var(--error); }
  .grid {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 12px;
  }
  .metric {
    min-width: 0;
    padding: 14px 16px;
    border: 1px solid rgba(255, 255, 255, 0.06);
    border-radius: 16px;
    background: rgba(255, 255, 255, 0.035);
  }
  .label {
    margin-bottom: 6px;
    color: var(--muted);
    font-size: 12px;
    line-height: 1.3;
  }
  .value {
    font-size: 17px;
    font-weight: 700;
    font-variant-numeric: tabular-nums;
    overflow-wrap: anywhere;
  }
  .footer {
    display: flex;
    align-items: flex-start;
    gap: 9px;
    margin-top: 20px;
    color: var(--muted);
    font-size: 13px;
    line-height: 1.4;
  }
  .conn-dot {
    flex: 0 0 auto;
    width: 9px;
    height: 9px;
    margin-top: 4px;
    border-radius: 50%;
    background: #64748b;
  }
  .conn-dot.online {
    background: var(--ok);
    box-shadow: 0 0 10px rgba(52, 211, 153, 0.65);
  }
  .conn-dot.offline {
    background: var(--error);
    box-shadow: 0 0 10px rgba(248, 113, 113, 0.65);
  }
  @media (max-width: 420px) {
    .card { padding: 22px 18px; border-radius: 20px; }
    .grid { grid-template-columns: 1fr; }
    .dot { width: 46px; height: 46px; }
    .lamp-panel { gap: 16px; padding: 16px; }
    .lamp-dot { width: 84px; height: 84px; }
  }
</style>
</head>
<body>
<main class="card">
  <div class="eyebrow">RCWL-0515 • ESP8266</div>
  <div class="status-row">
    <div class="dot" aria-hidden="true"></div>
    <div id="status" class="status" role="status" aria-live="polite">Подключение…</div>
  </div>
  <p id="hint" class="hint">Ожидание данных от платы.</p>
  <div class="lamp-panel">
    <div class="lamp-dot" aria-hidden="true"></div>
    <div class="lamp-info">
      <div class="lamp-title">Свет • реле D1 (GPIO5) + светодиод D4 (GPIO2)</div>
      <div id="lamp-status" class="lamp-status" role="status" aria-live="polite">СВЕТ ВЫКЛЮЧЕН</div>
      <div id="lamp-timer" class="lamp-timer">С момента включения: —</div>
      <div id="lamp-remaining" class="lamp-timer">До выключения: —</div>
    </div>
  </div>
  <div class="actions">
    <button id="btn-on" class="btn" type="button">ВКЛЮЧИТЬ</button>
    <button id="btn-off" class="btn off" type="button">ВЫКЛЮЧИТЬ</button>
  </div>
  <div class="mode-row">
    <span class="mode-title">Режим</span>
    <div class="mode-toggle">
      <span id="mode-manual-label">РУЧНОЙ</span>
      <label class="switch" title="Переключить ручной/автоматический режим">
        <input id="mode-toggle" type="checkbox" aria-label="Автоматический режим по датчику">
        <span class="slider"></span>
      </label>
      <span id="mode-auto-label">АВТО</span>
    </div>
  </div>
  <div id="mode-line" class="mode-line">Режим: —</div>
  <div class="grid">
    <div class="metric">
      <div class="label">Выход датчика (D0 / GPIO16)</div>
      <div id="raw" class="value">—</div>
    </div>
    <div class="metric">
      <div class="label">Последнее изменение</div>
      <div id="age" class="value">—</div>
    </div>
    <div class="metric">
      <div class="label">Свет с момента включения</div>
      <div id="light-on" class="value">—</div>
    </div>
    <div class="metric">
      <div class="label">До выключения света</div>
      <div id="light-left" class="value">—</div>
    </div>
    <div class="metric">
      <div class="label">Время работы платы</div>
      <div id="uptime" class="value">—</div>
    </div>
    <div class="metric">
      <div class="label">Обновление состояния</div>
      <div class="value">каждые 200 мс</div>
    </div>
  </div>
  <div class="wifi-panel">
    <div class="wifi-title">Точка доступа Wi-Fi</div>
    <label class="field">
      <span>Название сети (SSID)</span>
      <input id="ssid-input" type="text" maxlength="32" autocomplete="off" spellcheck="false">
    </label>
    <label class="field">
      <span>Пароль (8–63 символа)</span>
      <div class="pass-wrap">
        <input id="pass-input" type="password" maxlength="63" autocomplete="new-password" spellcheck="false">
        <button id="eye-btn" class="eye-btn" type="button" aria-label="Показать пароль" title="Показать пароль">
          <svg viewBox="0 0 24 24" aria-hidden="true">
            <path d="M12 5C6.5 5 2.7 9.1 1.5 12c1.2 2.9 5 7 10.5 7s9.3-4.1 10.5-7C21.3 9.1 17.5 5 12 5zm0 11.5A4.5 4.5 0 1 1 12 7.5a4.5 4.5 0 0 1 0 9zm0-7A2.5 2.5 0 1 0 12 14a2.5 2.5 0 0 0 0-5z"/>
            <path class="slash" d="M3 3l18 18" stroke="currentColor" stroke-width="2" fill="none" stroke-linecap="round"/>
          </svg>
        </button>
      </div>
    </label>
    <button id="wifi-save" class="btn" type="button" style="width:100%">СОХРАНИТЬ И ПЕРЕЗАПУСТИТЬ WI-FI</button>
    <div id="wifi-msg" class="wifi-msg"></div>
  </div>
  <div class="footer">
    <span id="conn-dot" class="conn-dot"></span>
    <span id="conn-text">Подключение к http://192.168.4.1…</span>
  </div>
  <div class="actions" style="margin-top:16px;margin-bottom:0">
    <a class="btn warn" href="/?reset=1">ПЕРЕЗАГРУЗКА ПЛАТЫ</a>
  </div>
</main>
<script>
(() => {
  'use strict';

  const ui = {
    status: document.getElementById('status'),
    hint: document.getElementById('hint'),
    lampStatus: document.getElementById('lamp-status'),
    lampTimer: document.getElementById('lamp-timer'),
    lampRemaining: document.getElementById('lamp-remaining'),
    raw: document.getElementById('raw'),
    age: document.getElementById('age'),
    lightOn: document.getElementById('light-on'),
    lightLeft: document.getElementById('light-left'),
    uptime: document.getElementById('uptime'),
    modeLine: document.getElementById('mode-line'),
    modeToggle: document.getElementById('mode-toggle'),
    modeManualLabel: document.getElementById('mode-manual-label'),
    modeAutoLabel: document.getElementById('mode-auto-label'),
    btnOn: document.getElementById('btn-on'),
    btnOff: document.getElementById('btn-off'),
    ssidInput: document.getElementById('ssid-input'),
    passInput: document.getElementById('pass-input'),
    eyeBtn: document.getElementById('eye-btn'),
    wifiSave: document.getElementById('wifi-save'),
    wifiMsg: document.getElementById('wifi-msg'),
    connDot: document.getElementById('conn-dot'),
    connText: document.getElementById('conn-text')
  };

  let inFlight = false;
  let failures = 0;
  let modeBusy = false;
  let controlBusy = false;

  function formatSeconds(totalSeconds) {
    const safe = Math.max(0, totalSeconds);
    const days = Math.floor(safe / 86400);
    const hours = Math.floor((safe % 86400) / 3600);
    const minutes = Math.floor((safe % 3600) / 60);
    const seconds = safe % 60;
    if (days > 0) return days + ' д ' + hours + ' ч ' + minutes + ' мин';
    if (hours > 0) return hours + ' ч ' + minutes + ' мин';
    if (minutes > 0) return minutes + ' мин ' + seconds + ' с';
    return seconds + ' с';
  }

  function formatDuration(ms) {
    return formatSeconds(Math.floor(Math.max(0, ms) / 1000));
  }

  function formatRemaining(ms) {
    return formatSeconds(Math.ceil(Math.max(0, ms) / 1000));
  }

  function formatAge(ms) {
    if (ms < 1000) return 'только что';
    if (ms < 60000) return Math.floor(ms / 1000) + ' с назад';
    return formatDuration(ms) + ' назад';
  }

  function showOffline() {
    document.body.classList.remove('has-data', 'active', 'light-on');
    ui.status.textContent = 'НЕТ СВЯЗИ С ПЛАТОЙ';
    ui.hint.textContent = 'Плата не отвечает. Проверьте подключение к точке доступа Wi-Fi и адрес 192.168.4.1.';
    ui.lampStatus.textContent = 'НЕТ ДАННЫХ';
    ui.lampTimer.textContent = 'С момента включения: —';
    ui.lampRemaining.textContent = 'До выключения: —';
    ui.raw.textContent = '—';
    ui.age.textContent = '—';
    ui.lightOn.textContent = '—';
    ui.lightLeft.textContent = '—';
    ui.uptime.textContent = '—';
    ui.modeLine.textContent = 'Режим: —';
    ui.modeManualLabel.classList.remove('active');
    ui.modeAutoLabel.classList.remove('active');
    ui.modeToggle.disabled = true;
    ui.connDot.classList.remove('online');
    ui.connDot.classList.add('offline');
    ui.connText.textContent = 'Нет соединения с платой';
  }

  function render(state) {
    const active = Boolean(state.presence);
    const lightOn = Boolean(state.light);
    const manual = state.mode === 'manual';
    const lightElapsed = lightOn ? (Number(state.light_elapsed_ms) || 0) : 0;
    const holdRemaining = lightOn ? (Number(state.hold_remaining_ms) || 0) : 0;

    document.body.classList.add('has-data');
    document.body.classList.toggle('active', active);
    document.body.classList.toggle('light-on', lightOn);

    ui.status.textContent = active ? 'ДВИЖЕНИЕ ОБНАРУЖЕНО' : 'ДВИЖЕНИЯ НЕТ';
    if (manual) {
      ui.hint.textContent = lightOn
        ? 'Ручной режим: свет включён. Автоуправление по датчику отключено.'
        : 'Ручной режим: свет выключен. Автоуправление по датчику отключено.';
    } else {
      ui.hint.textContent = active
        ? 'Датчик фиксирует движение в зоне обнаружения.'
        : (lightOn
          ? 'Движения нет. Свет продолжает гореть, таймер бездействия идёт.'
          : 'Датчик не обнаруживает движение.');
    }
    ui.modeToggle.disabled = false;
    if (!modeBusy) ui.modeToggle.checked = !manual;
    ui.modeManualLabel.classList.toggle('active', manual);
    ui.modeAutoLabel.classList.toggle('active', !manual);
    ui.modeLine.innerHTML = manual
      ? 'Режим: <b>РУЧНОЙ</b> — свет задаётся кнопками, датчик только отображается'
      : 'Режим: <b>АВТО</b> — светом управляет датчик движения, удержание 5 минут';

    ui.lampStatus.textContent = lightOn ? 'СВЕТ ВКЛЮЧЁН' : 'СВЕТ ВЫКЛЮЧЕН';
    ui.lampTimer.textContent = 'С момента включения: ' + formatDuration(lightElapsed);
    ui.lampRemaining.textContent = (lightOn && !manual)
      ? 'До выключения: ' + formatRemaining(holdRemaining)
      : 'До выключения: —';

    ui.raw.textContent = state.raw ? 'HIGH (1)' : 'LOW (0)';
    ui.age.textContent = formatAge(Number(state.last_change_age_ms) || 0);
    ui.lightOn.textContent = formatDuration(lightElapsed);
    ui.lightLeft.textContent = (lightOn && !manual) ? formatRemaining(holdRemaining) : '—';
    ui.uptime.textContent = formatDuration(Number(state.uptime_ms) || 0);

    ui.connDot.classList.remove('offline');
    ui.connDot.classList.add('online');
    ui.connText.textContent = 'Связь с платой есть • опрос каждые 200 мс';
  }

  async function poll() {
    if (inFlight) return;
    inFlight = true;
    const controller = new AbortController();
    const timeoutId = setTimeout(() => controller.abort(), 1500);

    try {
      const response = await fetch('/api/state', {
        cache: 'no-store',
        signal: controller.signal
      });
      if (!response.ok) throw new Error('HTTP ' + response.status);
      const state = await response.json();
      failures = 0;
      render(state);
    } catch (error) {
      failures += 1;
      if (failures >= 3) showOffline();
    } finally {
      clearTimeout(timeoutId);
      inFlight = false;
    }
  }

  async function control(query) {
    if (controlBusy) return;
    controlBusy = true;
    ui.btnOn.disabled = true;
    ui.btnOff.disabled = true;
    try {
      const response = await fetch('/api?' + query, { cache: 'no-store' });
      if (response.ok) {
        const state = await response.json();
        failures = 0;
        render(state);
      }
    } catch (error) {
    } finally {
      controlBusy = false;
      ui.btnOn.disabled = false;
      ui.btnOff.disabled = false;
    }
  }

  ui.btnOn.addEventListener('click', () => control('relay=on'));
  ui.btnOff.addEventListener('click', () => control('relay=off'));

  ui.modeToggle.addEventListener('change', async () => {
    if (modeBusy) return;
    modeBusy = true;
    ui.modeToggle.disabled = true;
    const wantAuto = ui.modeToggle.checked;
    let state = null;
    try {
      const response = await fetch('/api?mode=' + (wantAuto ? 'auto' : 'manual'), {
        cache: 'no-store'
      });
      if (response.ok) state = await response.json();
    } catch (error) {
    } finally {
      modeBusy = false;
      ui.modeToggle.disabled = false;
    }
    if (state) {
      failures = 0;
      render(state);
    } else {
      poll();
    }
  });

  async function loadWifi() {
    try {
      const response = await fetch('/api/wifi', { cache: 'no-store' });
      if (!response.ok) return;
      const wifi = await response.json();
      if (!wifi.ok) return;
      if (document.activeElement !== ui.ssidInput) ui.ssidInput.value = wifi.ssid || '';
      if (document.activeElement !== ui.passInput) ui.passInput.value = wifi.password || '';
    } catch (error) {
    }
  }

  ui.eyeBtn.addEventListener('click', () => {
    const reveal = ui.passInput.type === 'password';
    ui.passInput.type = reveal ? 'text' : 'password';
    ui.eyeBtn.classList.toggle('revealed', reveal);
    const label = reveal ? 'Скрыть пароль' : 'Показать пароль';
    ui.eyeBtn.setAttribute('aria-label', label);
    ui.eyeBtn.title = label;
  });

  ui.wifiSave.addEventListener('click', async () => {
    const ssid = ui.ssidInput.value;
    const password = ui.passInput.value;
    ui.wifiMsg.className = 'wifi-msg';
    ui.wifiMsg.textContent = '';
    ui.wifiSave.disabled = true;
    const oldLabel = ui.wifiSave.textContent;
    ui.wifiSave.textContent = 'СОХРАНЕНИЕ…';
    try {
      const response = await fetch('/api/wifi', {
        method: 'POST',
        headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
        body: new URLSearchParams({ ssid: ssid, password: password })
      });
      const data = await response.json();
      if (!response.ok || !data.ok) throw new Error(data.error || ('HTTP ' + response.status));
      ui.wifiMsg.className = 'wifi-msg ok';
      ui.wifiMsg.textContent = 'Сохранено. Точка доступа перезапускается — подключитесь к сети «' + data.ssid + '» с новым паролем.';
    } catch (error) {
      ui.wifiMsg.className = 'wifi-msg err';
      ui.wifiMsg.textContent = 'Ошибка: ' + (error.message || error);
    } finally {
      ui.wifiSave.disabled = false;
      ui.wifiSave.textContent = oldLabel;
    }
  });

  loadWifi();
  poll();
  setInterval(poll, 200);
})();
</script>
</body>
</html>
)rawliteral";

// -----------------------------------------------------------------------------
// Logging
// -----------------------------------------------------------------------------

void logLine(uint32_t nowMs, const char* text) {
  char line[224];
  snprintf(line, sizeof(line), "[%6lu.%03lu] %s",
           static_cast<unsigned long>(nowMs / 1000UL),
           static_cast<unsigned long>(nowMs % 1000UL), text);
  Serial.println(line);
}

const char* resetReasonName() {
  const String reason = ESP.getResetReason();
  if (reason == "Power On") return "POWERON";
  if (reason == "External System") return "EXTERNAL_PIN";
  if (reason == "Software/System restart") return "SOFTWARE";
  if (reason == "Software/WDT") return "WDT";
  if (reason == "Software/Exception") return "PANIC";
  if (reason == "Deep-Sleep Wake") return "DEEPSLEEP";
  return "UNKNOWN";
}

void formatMac(char* out, size_t outSize, const uint8_t mac[6]) {
  snprintf(out, outSize, "%02X:%02X:%02X:%02X:%02X:%02X",
           static_cast<unsigned>(mac[0]), static_cast<unsigned>(mac[1]),
           static_cast<unsigned>(mac[2]), static_cast<unsigned>(mac[3]),
           static_cast<unsigned>(mac[4]), static_cast<unsigned>(mac[5]));
}

// Runs in the Wi-Fi event context; keep it short.
void onStationConnected(const WiFiEventSoftAPModeStationConnected& evt) {
  char mac[18];
  char line[96];
  formatMac(mac, sizeof(mac), evt.mac);
  snprintf(line, sizeof(line), "EVENT: client connected mac=%s aid=%u",
           mac, static_cast<unsigned>(evt.aid));
  logLine(millis(), line);
}

void onStationDisconnected(const WiFiEventSoftAPModeStationDisconnected& evt) {
  char mac[18];
  char line[96];
  formatMac(mac, sizeof(mac), evt.mac);
  snprintf(line, sizeof(line), "EVENT: client disconnected mac=%s aid=%u",
           mac, static_cast<unsigned>(evt.aid));
  logLine(millis(), line);
}

void logState(const char* tag, uint32_t nowMs) {
  char line[128];
  snprintf(line, sizeof(line),
           "%s: %s | GPIO%u=%s | uptime=%lu.%03lus",
           tag,
           g_sensor.presence ? "MOTION DETECTED" : "NO MOTION",
           static_cast<unsigned>(kSensorPin),
           g_sensor.rawLevel == HIGH ? "HIGH" : "LOW",
           static_cast<unsigned long>(nowMs / 1000UL),
           static_cast<unsigned long>(nowMs % 1000UL));
  logLine(nowMs, line);
}

void logStatus(uint32_t nowMs) {
  const uint32_t lightOnForMs = g_light.on ? (nowMs - g_light.turnedOnMs) : 0;
  uint32_t holdLeftMs = 0;
  if (g_light.on && g_autoMode) {
    const uint32_t sinceMotionMs = nowMs - g_light.lastMotionMs;
    holdLeftMs = sinceMotionMs < kLightHoldMs ? (kLightHoldMs - sinceMotionMs) : 0;
  }

  char line[224];
  snprintf(line, sizeof(line),
           "STATUS: %s | GPIO%u=%s | light=%s | relay=%s | led=%s | mode=%s | "
           "on_for=%lu.%03lus | off_in=%lu.%03lus | uptime=%lu.%03lus",
           g_sensor.presence ? "MOTION DETECTED" : "NO MOTION",
           static_cast<unsigned>(kSensorPin),
           g_sensor.rawLevel == HIGH ? "HIGH" : "LOW",
           g_light.on ? "ON" : "OFF",
           g_light.on ? "ON" : "OFF",
           g_light.on ? "ON" : "OFF",
           g_autoMode ? "AUTO" : "MANUAL",
           static_cast<unsigned long>(lightOnForMs / 1000UL),
           static_cast<unsigned long>(lightOnForMs % 1000UL),
           static_cast<unsigned long>(holdLeftMs / 1000UL),
           static_cast<unsigned long>(holdLeftMs % 1000UL),
           static_cast<unsigned long>(nowMs / 1000UL),
           static_cast<unsigned long>(nowMs % 1000UL));
  logLine(nowMs, line);
}

void logTxPower(uint32_t nowMs) {
  const int tenths = static_cast<int>(g_txPowerDbm * 10.0f + (g_txPowerDbm >= 0 ? 0.5f : -0.5f));
  char line[96];
  snprintf(line, sizeof(line), "Wi-Fi TX power: %d.%d dBm",
           tenths / 10, (tenths < 0 ? -tenths : tenths) % 10);
  logLine(nowMs, line);
}

// -----------------------------------------------------------------------------
// Light control
// -----------------------------------------------------------------------------

void switchLightOn(uint32_t nowMs) {
  g_light.on = true;
  g_light.turnedOnMs = nowMs;
  writeOutputs(true);
}

void switchLightOff() {
  g_light.on = false;
  g_light.turnedOnMs = 0;
  g_light.lastMotionMs = 0;
  writeOutputs(false);
}

// Called after every sensor sample while in auto mode. While the sensor output
// is active the hold timer is restarted, so the light turns off only after
// kLightHoldMs of no motion. The "since light on" timer starts on the
// off -> on transition and is cleared when the light turns off.
void updateAutoLight(uint32_t nowMs, bool motionStarted) {
  if (!g_autoMode) {
    return;
  }

  if (g_sensor.presence) {
    g_light.lastMotionMs = nowMs;
    if (!g_light.on) {
      switchLightOn(nowMs);
      char line[128];
      snprintf(line, sizeof(line),
               "LIGHT ON: motion detected, hold timer %lu s",
               static_cast<unsigned long>(kLightHoldSeconds));
      logLine(nowMs, line);
    } else if (motionStarted) {
      char line[128];
      snprintf(line, sizeof(line),
               "HOLD RESET: new motion, off in %lu s",
               static_cast<unsigned long>(kLightHoldSeconds));
      logLine(nowMs, line);
    }
  } else if (g_light.on && (nowMs - g_light.lastMotionMs >= kLightHoldMs)) {
    switchLightOff();
    char line[128];
    snprintf(line, sizeof(line),
             "LIGHT OFF: %lu s without motion, timer reset",
             static_cast<unsigned long>(kLightHoldSeconds));
    logLine(nowMs, line);
  }
}

// Manual control (web page / API), like esp8266-light:
// any manual on/off request switches the board to manual mode, where the
// motion sensor only updates the dashboard and does not touch the relay.
void setManualLight(bool on, uint32_t nowMs) {
  if (g_autoMode) {
    g_autoMode = false;
    logLine(nowMs, "MODE: MANUAL (relay and LED controlled by web/API)");
  }
  if (on == g_light.on) {
    return;
  }
  if (on) {
    g_light.lastMotionMs = nowMs;
    switchLightOn(nowMs);
    char line[128];
    snprintf(line, sizeof(line),
             "LIGHT ON: manual control (relay GPIO%u + LED GPIO%u)",
             static_cast<unsigned>(kRelayPin), static_cast<unsigned>(kLedPin));
    logLine(nowMs, line);
  } else {
    switchLightOff();
    logLine(nowMs, "LIGHT OFF: manual control");
  }
}

// Switching back to auto mode lets the motion sensor drive the light again.
void setAutoMode(bool enabled, uint32_t nowMs) {
  if (enabled == g_autoMode) {
    return;
  }
  g_autoMode = enabled;

  if (!enabled) {
    logLine(nowMs, "MODE: MANUAL (relay and LED controlled by web/API)");
    return;
  }

  logLine(nowMs, "MODE: AUTO (motion sensor controls relay and LED)");
  if (g_sensor.presence) {
    g_light.lastMotionMs = nowMs;
    if (!g_light.on) {
      switchLightOn(nowMs);
      char line[128];
      snprintf(line, sizeof(line),
               "LIGHT ON: motion detected, hold timer %lu s",
               static_cast<unsigned long>(kLightHoldSeconds));
      logLine(nowMs, line);
    } else {
      char line[128];
      snprintf(line, sizeof(line),
               "HOLD RESET: new motion, off in %lu s",
               static_cast<unsigned long>(kLightHoldSeconds));
      logLine(nowMs, line);
    }
  } else if (g_light.on) {
    switchLightOff();
    logLine(nowMs, "LIGHT OFF: auto mode enabled, no motion, timer reset");
  }
}

// -----------------------------------------------------------------------------
// Sensor
// -----------------------------------------------------------------------------

void initializeSensor(uint32_t nowMs) {
  g_sensor.rawLevel = static_cast<uint8_t>(digitalRead(kSensorPin));
  g_sensor.presence = (g_sensor.rawLevel == kSensorActiveLevel);
  g_sensor.lastSampleMs = nowMs;
  g_sensor.lastChangeMs = nowMs;
  logState("INITIAL", nowMs);
}

void sampleSensor(uint32_t nowMs) {
  g_sensor.rawLevel = static_cast<uint8_t>(digitalRead(kSensorPin));
  g_sensor.lastSampleMs = nowMs;

  const bool presence = (g_sensor.rawLevel == kSensorActiveLevel);
  bool motionStarted = false;
  if (presence != g_sensor.presence) {
    g_sensor.presence = presence;
    g_sensor.lastChangeMs = nowMs;
    logState("CHANGE", nowMs);
    motionStarted = presence;
  }
  updateAutoLight(nowMs, motionStarted);
}

void initializeLight(uint32_t nowMs) {
  g_light.on = false;
  g_light.turnedOnMs = 0;
  g_light.lastMotionMs = 0;

  if (g_sensor.presence) {
    switchLightOn(nowMs);
    g_light.lastMotionMs = nowMs;
    char line[128];
    snprintf(line, sizeof(line),
             "LIGHT ON: sensor active at startup, hold timer %lu s",
             static_cast<unsigned long>(kLightHoldSeconds));
    logLine(nowMs, line);
  } else {
    writeOutputs(false);
    logLine(nowMs, "LIGHT OFF: waiting for motion");
  }
}

// -----------------------------------------------------------------------------
// Wi-Fi AP configuration (EEPROM-backed)
// -----------------------------------------------------------------------------

bool isValidSsid(const String& ssid) {
  if (ssid.length() == 0 || ssid.length() > 32) {
    return false;
  }
  for (size_t i = 0; i < ssid.length(); ++i) {
    const uint8_t c = static_cast<uint8_t>(ssid[i]);
    if (c < 0x20 || c == 0x7F) {
      return false;
    }
  }
  return true;
}

bool isValidPassword(const String& password) {
  if (password.length() < 8 || password.length() > 63) {
    return false;
  }
  for (size_t i = 0; i < password.length(); ++i) {
    const uint8_t c = static_cast<uint8_t>(password[i]);
    if (c < 0x20 || c > 0x7E) {
      return false;
    }
  }
  return true;
}

void setWifiCredentials(const char* ssid, const char* password) {
  strncpy(g_apSsid, ssid, sizeof(g_apSsid) - 1);
  g_apSsid[sizeof(g_apSsid) - 1] = '\0';
  strncpy(g_apPassword, password, sizeof(g_apPassword) - 1);
  g_apPassword[sizeof(g_apPassword) - 1] = '\0';
}

bool loadWifiConfig() {
  WifiConfig cfg;
  memset(&cfg, 0, sizeof(cfg));
  EEPROM.get(0, cfg);

  const bool ssidOk = cfg.ssid[sizeof(cfg.ssid) - 1] == '\0' &&
                      isValidSsid(String(cfg.ssid));
  const bool passwordOk = cfg.password[sizeof(cfg.password) - 1] == '\0' &&
                          isValidPassword(String(cfg.password));
  if (cfg.magic == kWifiConfigMagic && ssidOk && passwordOk) {
    setWifiCredentials(cfg.ssid, cfg.password);
    return true;
  }

  setWifiCredentials(kDefaultApSsid, kDefaultApPassword);
  return false;
}

bool saveWifiConfig(const String& ssid, const String& password) {
  WifiConfig cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic = kWifiConfigMagic;
  strncpy(cfg.ssid, ssid.c_str(), sizeof(cfg.ssid) - 1);
  strncpy(cfg.password, password.c_str(), sizeof(cfg.password) - 1);
  EEPROM.put(0, cfg);
  return EEPROM.commit();
}

void configureAccessPoint(uint32_t nowMs) {
  const IPAddress apIp(kApIp0, kApIp1, kApIp2, kApIp3);
  const IPAddress subnet(255, 255, 255, 0);
  if (!WiFi.softAPConfig(apIp, apIp, subnet)) {
    logLine(nowMs, "WARNING: failed to configure AP IP address");
  }

  char line[224];
  if (!WiFi.softAP(g_apSsid, g_apPassword, kApChannel, 0, kApMaxClients)) {
    logLine(nowMs, "ERROR: failed to start Wi-Fi access point");
    return;
  }

  const IPAddress ip = WiFi.softAPIP();
  snprintf(line, sizeof(line),
           "Wi-Fi AP started: SSID=\"%s\", password=\"%s\", channel=%u",
           g_apSsid, g_apPassword, static_cast<unsigned>(kApChannel));
  logLine(nowMs, line);

  snprintf(line, sizeof(line), "Open in browser: http://%u.%u.%u.%u/ (AP MAC %s)",
           static_cast<unsigned>(ip[0]),
           static_cast<unsigned>(ip[1]),
           static_cast<unsigned>(ip[2]),
           static_cast<unsigned>(ip[3]),
           WiFi.softAPmacAddress().c_str());
  logLine(nowMs, line);
}

// Escapes a string for inclusion inside JSON quotes.
void jsonEscape(char* dst, size_t dstSize, const char* src) {
  if (dstSize == 0) {
    return;
  }
  size_t out = 0;
  dst[0] = '\0';
  for (const unsigned char* p = reinterpret_cast<const unsigned char*>(src); *p; ++p) {
    char temp[8];
    const char* piece = temp;
    if (*p == '"') {
      piece = "\\\"";
    } else if (*p == '\\') {
      piece = "\\\\";
    } else if (*p == '\n') {
      piece = "\\n";
    } else if (*p == '\r') {
      piece = "\\r";
    } else if (*p == '\t') {
      piece = "\\t";
    } else if (*p < 0x20) {
      snprintf(temp, sizeof(temp), "\\u%04x", static_cast<unsigned>(*p));
    } else {
      temp[0] = static_cast<char>(*p);
      temp[1] = '\0';
    }
    const size_t len = strlen(piece);
    if (out + len >= dstSize) {
      break;
    }
    memcpy(dst + out, piece, len);
    out += len;
    dst[out] = '\0';
  }
}

// -----------------------------------------------------------------------------
// HTTP helpers
// -----------------------------------------------------------------------------

bool parseOnOff(String value) {
  value.trim();
  value.toLowerCase();
  return value == "1" || value == "on" || value == "true" || value == "yes";
}

// Returns 1 for auto, 0 for manual, -1 for an unknown value.
int8_t parseMode(String value) {
  value.trim();
  value.toLowerCase();
  if (value == "auto" || value == "on" || value == "1" || value == "true" || value == "yes") {
    return 1;
  }
  if (value == "manual" || value == "off" || value == "0" || value == "false" || value == "no") {
    return 0;
  }
  return -1;
}

const char* modeName() {
  return g_autoMode ? "auto" : "manual";
}

void buildStateJson(char* json, size_t jsonSize, uint32_t nowMs) {
  const uint32_t lightElapsedMs = g_light.on ? (nowMs - g_light.turnedOnMs) : 0;
  uint32_t holdRemainingMs = 0;
  if (g_light.on && g_autoMode) {
    const uint32_t sinceMotionMs = nowMs - g_light.lastMotionMs;
    holdRemainingMs = sinceMotionMs < kLightHoldMs ? (kLightHoldMs - sinceMotionMs) : 0;
  }
  const IPAddress ip = WiFi.softAPIP();

  snprintf(json, jsonSize,
           "{\"presence\":%s,\"raw\":%u,\"gpio\":%u,"
           "\"last_change_age_ms\":%lu,\"uptime_ms\":%lu,"
           "\"light\":%s,\"relay\":%s,\"mode\":\"%s\","
           "\"light_elapsed_ms\":%lu,\"hold_remaining_ms\":%lu,"
           "\"hold_timeout_ms\":%lu,\"relay_gpio\":%u,\"led_gpio\":%u,"
           "\"ip\":\"%u.%u.%u.%u\"}",
           g_sensor.presence ? "true" : "false",
           static_cast<unsigned>(g_sensor.rawLevel),
           static_cast<unsigned>(kSensorPin),
           static_cast<unsigned long>(nowMs - g_sensor.lastChangeMs),
           static_cast<unsigned long>(nowMs),
           g_light.on ? "true" : "false",
           g_light.on ? "true" : "false",
           modeName(),
           static_cast<unsigned long>(lightElapsedMs),
           static_cast<unsigned long>(holdRemainingMs),
           static_cast<unsigned long>(kLightHoldMs),
           static_cast<unsigned>(kRelayPin),
           static_cast<unsigned>(kLedPin),
           static_cast<unsigned>(ip[0]),
           static_cast<unsigned>(ip[1]),
           static_cast<unsigned>(ip[2]),
           static_cast<unsigned>(ip[3]));
}

void scheduleRestart(uint32_t nowMs) {
  g_restartPending = true;
  g_restartAtMs = nowMs + 300;
}

// -----------------------------------------------------------------------------
// HTTP handlers
// -----------------------------------------------------------------------------

void handleRoot() {
  const uint32_t now = millis();

  if (g_server.hasArg("relay")) {
    setManualLight(parseOnOff(g_server.arg("relay")), now);
    g_server.sendHeader("Location", "/", true);
    g_server.send(303, "text/plain", "");
    return;
  }

  if (g_server.hasArg("mode")) {
    const int8_t mode = parseMode(g_server.arg("mode"));
    if (mode >= 0) {
      setAutoMode(mode == 1, now);
    }
    g_server.sendHeader("Location", "/", true);
    g_server.send(303, "text/plain", "");
    return;
  }

  if (g_server.hasArg("reset")) {
    g_server.sendHeader("Location", "/", true);
    g_server.send(303, "text/plain", "");
    scheduleRestart(now);
    return;
  }

  g_server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  g_server.send_P(200, "text/html; charset=utf-8", kIndexHtml);
}

void handleApi() {
  const uint32_t now = millis();

  if (g_server.hasArg("relay")) {
    setManualLight(parseOnOff(g_server.arg("relay")), now);
  } else if (g_server.hasArg("mode")) {
    const int8_t mode = parseMode(g_server.arg("mode"));
    if (mode >= 0) {
      setAutoMode(mode == 1, now);
    }
  }

  char json[384];
  buildStateJson(json, sizeof(json), millis());
  g_server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  g_server.send(200, "application/json; charset=utf-8", json);

  if (g_server.hasArg("reset")) {
    scheduleRestart(now);
  }
}

void handleState() {
  char json[384];
  buildStateJson(json, sizeof(json), millis());
  g_server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  g_server.send(200, "application/json; charset=utf-8", json);
}

void sendWifiJson(int code, bool ok, const char* ssid, const char* password,
                  const char* error, bool restarting) {
  static char json[768];
  char eSsid[192];
  char ePass[192];
  char eError[192];
  jsonEscape(eSsid, sizeof(eSsid), ssid ? ssid : "");
  jsonEscape(ePass, sizeof(ePass), password ? password : "");
  jsonEscape(eError, sizeof(eError), error ? error : "");

  if (ok) {
    const IPAddress ip = WiFi.softAPIP();
    snprintf(json, sizeof(json),
             "{\"ok\":true,\"ssid\":\"%s\",\"password\":\"%s\","
             "\"ip\":\"%u.%u.%u.%u\",\"restarting\":%s}",
             eSsid, ePass,
             static_cast<unsigned>(ip[0]), static_cast<unsigned>(ip[1]),
             static_cast<unsigned>(ip[2]), static_cast<unsigned>(ip[3]),
             restarting ? "true" : "false");
  } else {
    snprintf(json, sizeof(json), "{\"ok\":false,\"error\":\"%s\"}", eError);
  }

  g_server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
  g_server.send(code, "application/json; charset=utf-8", json);
}

// GET  /api/wifi            -> current SSID and password (for the web form)
// POST /api/wifi (or GET with ?ssid=...&password=...) -> validate, save to
// EEPROM and restart the AP with the new credentials ~700 ms later.
void handleWifi() {
  const uint32_t now = millis();
  const bool hasSsid = g_server.hasArg("ssid");
  const bool hasPassword = g_server.hasArg("password");
  const bool isUpdate = hasSsid || hasPassword || g_server.method() == HTTP_POST;

  if (!isUpdate) {
    sendWifiJson(200, true, g_apSsid, g_apPassword, nullptr, false);
    return;
  }

  if (!hasSsid || !hasPassword) {
    sendWifiJson(400, false, nullptr, nullptr,
                 "Нужны оба поля: ssid и password", false);
    return;
  }

  const String ssid = g_server.arg("ssid");
  const String password = g_server.arg("password");
  if (!isValidSsid(ssid)) {
    sendWifiJson(400, false, nullptr, nullptr,
                 "Имя сети: от 1 до 32 байт, без управляющих символов", false);
    return;
  }
  if (!isValidPassword(password)) {
    sendWifiJson(400, false, nullptr, nullptr,
                 "Пароль: от 8 до 63 печатных ASCII-символов", false);
    return;
  }

  if (!saveWifiConfig(ssid, password)) {
    sendWifiJson(500, false, nullptr, nullptr,
                 "Не удалось сохранить настройки в EEPROM", false);
    return;
  }
  setWifiCredentials(ssid.c_str(), password.c_str());

  char line[160];
  snprintf(line, sizeof(line),
           "CONFIG: Wi-Fi credentials changed via web: SSID=\"%s\"", g_apSsid);
  logLine(now, line);

  sendWifiJson(200, true, g_apSsid, g_apPassword, nullptr, true);

  // Give the HTTP response time to leave the board, then restart the AP with
  // the new SSID/password (connected clients will disconnect).
  g_apReconfigPending = true;
  g_apReconfigAtMs = now + 700;
}

void handleFavicon() {
  g_server.send(204, "text/plain", "");
}

void handleNotFound() {
  g_server.send(404, "text/plain; charset=utf-8", "404 Not Found");
}

void setupWebServer() {
  g_server.on("/", HTTP_GET, handleRoot);
  g_server.on("/api", HTTP_GET, handleApi);
  g_server.on("/api/state", HTTP_GET, handleState);
  g_server.on("/api/wifi", HTTP_GET, handleWifi);
  g_server.on("/api/wifi", HTTP_POST, handleWifi);
  g_server.on("/favicon.ico", HTTP_GET, handleFavicon);
  g_server.onNotFound(handleNotFound);
  g_server.begin();
}

}  // namespace

// -----------------------------------------------------------------------------
// Arduino entry points
// -----------------------------------------------------------------------------

void setup() {
  Serial.begin(kSerialBaud);

  EEPROM.begin(256);
  const bool wifiFromEeprom = loadWifiConfig();

  // Outputs first: set the safe "off" level immediately.
  pinMode(kRelayPin, OUTPUT);
  digitalWrite(kRelayPin, levelFor(false, kRelayActiveHigh));
  pinMode(kLedPin, OUTPUT);
  digitalWrite(kLedPin, levelFor(false, !kLedActiveLow));

  // D0/GPIO16 has an internal pull-down (INPUT_PULLDOWN_16) but no internal
  // pull-up; regular GPIOs (D1..D8) have an internal pull-up but no pull-down.
  if (kSensorActiveLevel == HIGH) {
    pinMode(kSensorPin, kSensorPin == 16 ? INPUT_PULLDOWN_16 : INPUT);
  } else {
    pinMode(kSensorPin, kSensorPin == 16 ? INPUT : INPUT_PULLUP);
  }

  logLine(millis(), "");
  logLine(millis(), "RCWL-0515 presence sensor on ESP8266 (Wemos D1 mini / NodeMCU)");
  logLine(millis(), "Serial: UART0 via USB-UART bridge, 115200 baud");
  logLine(millis(), wifiFromEeprom
                       ? "CONFIG: Wi-Fi settings loaded from EEPROM"
                       : "CONFIG: Wi-Fi settings set to defaults");

  uint32_t bootCount = 1;
  RtcBootData bootData;
  if (ESP.rtcUserMemoryRead(0, reinterpret_cast<uint32_t*>(&bootData), sizeof(bootData)) &&
      bootData.magic == kRtcMagic) {
    bootCount = bootData.bootCount + 1;
  }
  bootData.magic = kRtcMagic;
  bootData.bootCount = bootCount;
  ESP.rtcUserMemoryWrite(0, reinterpret_cast<uint32_t*>(&bootData), sizeof(bootData));

  char line[224];
  const uint32_t rawReason = ESP.getResetInfoPtr() ? ESP.getResetInfoPtr()->reason : 0;
  snprintf(line, sizeof(line), "BOOT: reset_reason=%s (raw=%lu, \"%s\"), boot_count=%lu",
           resetReasonName(), static_cast<unsigned long>(rawReason),
           ESP.getResetReason().c_str(), static_cast<unsigned long>(bootCount));
  logLine(millis(), line);

  snprintf(line, sizeof(line),
           "OUTPUTS: relay=GPIO%u (active %s), LED=GPIO%u (active %s)",
           static_cast<unsigned>(kRelayPin), kRelayActiveHigh ? "HIGH" : "LOW",
           static_cast<unsigned>(kLedPin), kLedActiveLow ? "LOW" : "HIGH");
  logLine(millis(), line);

  initializeSensor(millis());
  initializeLight(millis());
  g_lastHeartbeatMs = millis();

  WiFi.persistent(false);
  WiFi.onSoftAPModeStationConnected(onStationConnected);
  WiFi.onSoftAPModeStationDisconnected(onStationDisconnected);
  WiFi.mode(WIFI_AP);
  logLine(millis(), "Wi-Fi mode set to AP");

  WiFi.setOutputPower(kApTxPowerDbm);
  // ESP8266 Arduino core has no getOutputPower(), so log the requested value.
  g_txPowerDbm = kApTxPowerDbm;
  logTxPower(millis());

  configureAccessPoint(millis());

  setupWebServer();
  g_lastApStatusMs = millis();
  logLine(millis(), "Web server started; page polls /api/state every 200 ms");
}

void loop() {
  g_server.handleClient();

  const uint32_t now = millis();

  if (now - g_sensor.lastSampleMs >= kSampleIntervalMs) {
    sampleSensor(now);
  }

  if (now - g_lastHeartbeatMs >= kSerialHeartbeatMs) {
    g_lastHeartbeatMs = now;
    logStatus(now);
  }

  if (now - g_lastApStatusMs >= kApStatusIntervalMs) {
    g_lastApStatusMs = now;
    const IPAddress ip = WiFi.softAPIP();
    const int tenths = static_cast<int>(g_txPowerDbm * 10.0f + (g_txPowerDbm >= 0 ? 0.5f : -0.5f));
    char line[160];
    snprintf(line, sizeof(line),
             "AP: clients=%u ip=%u.%u.%u.%u tx=%d.%d dBm",
             static_cast<unsigned>(WiFi.softAPgetStationNum()),
             static_cast<unsigned>(ip[0]),
             static_cast<unsigned>(ip[1]),
             static_cast<unsigned>(ip[2]),
             static_cast<unsigned>(ip[3]),
             tenths / 10, (tenths < 0 ? -tenths : tenths) % 10);
    logLine(now, line);
  }

  if (g_apReconfigPending && static_cast<int32_t>(now - g_apReconfigAtMs) >= 0) {
    g_apReconfigPending = false;
    logLine(now, "Wi-Fi AP restarting with new SSID/password");
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.setOutputPower(kApTxPowerDbm);
    g_txPowerDbm = kApTxPowerDbm;
    configureAccessPoint(now);
  }

  if (g_restartPending && static_cast<int32_t>(now - g_restartAtMs) >= 0) {
    logLine(now, "REBOOT: restarting by web request");
    delay(50);
    ESP.restart();
  }

  delay(1);
}
