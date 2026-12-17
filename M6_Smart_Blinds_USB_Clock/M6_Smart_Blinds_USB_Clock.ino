#include <Arduino.h>
#include <AccelStepper.h>
#include <Preferences.h>
#include <RTClib.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <time.h>
#include <sys/time.h>

constexpr uint8_t OPEN_SWITCH = 1;
constexpr uint8_t CLOSED_SWITCH = 2;
constexpr uint8_t IN1 = 39, IN2 = 40, IN3 = 41, IN4 = 42;
constexpr uint8_t SDA_PIN = 8, SCL_PIN = 9;
constexpr uint8_t LIGHT_ADDRESS = 0x23;
constexpr uint8_t LIGHT_HIGH_RES_CONTINUOUS = 0x10;
constexpr int OPEN_DIRECTION = 1; // Change to -1 if Open unwinds your spool.
constexpr float STEP_SPEED = 250; // Half-steps per second, start unloaded.
constexpr long TRAVEL_LIMIT = 7600; // Recalibrate for the finished mechanism.
constexpr long RELEASE_LIMIT = 550;
constexpr uint32_t TRAVEL_TIMEOUT = 35000;
constexpr uint32_t RELEASE_TIMEOUT = 3000;
constexpr uint32_t DEBOUNCE_MS = 25;
constexpr uint32_t LIGHT_HOLD_MS = 3000;
constexpr float BRIGHT_LUX = 250, DARK_LUX = 100;
constexpr char WIFI_NAME[] = "M6-Blinds";
constexpr char WIFI_PASSWORD[] = "blinds-m6";

enum class Mode : uint8_t { Manual, Schedule, Light };
enum class State : uint8_t { Unhomed, Stopped, Opening, Closing, Open, Closed, Fault };
enum class Action : uint8_t { Home, Open, Close, Manual, Schedule, Light, SaveTimes };

struct Request {
  Action action;
  uint16_t openAt;
  uint16_t closeAt;
};

struct Status {
  State state = State::Unhomed;
  Mode mode = Mode::Manual;
  bool openSwitch = false;
  bool closedSwitch = false;
  bool homed = false;
  bool timeValid = false;
  uint16_t minuteOfDay = 0;
  float lux = -1;
  long lastSteps = 0;
  const char* message = "Start with both limit switches released, then choose Home.";
};

AccelStepper motor(AccelStepper::HALF4WIRE, IN1, IN3, IN2, IN4, false);
RTC_DS3231 rtc;
Preferences preferences;
WebServer server(80);
QueueHandle_t commands;
QueueHandle_t snapshots;
std::atomic<bool> stopRequested{false};

Status status;
bool rtcDetected = false;
bool usbClockActive = false;
bool busStarted = false;
bool preferencesReady = false;
uint16_t openAt = 7 * 60 + 30;
uint16_t closeAt = 19 * 60;

uint32_t moveStarted = 0;
uint32_t destinationChanged = 0;
bool destinationSeen = false;
bool waitingForRelease = false;
bool movingToOpen = false;
long startPosition = 0;

bool lightStarted = false;
uint32_t lastLightRead = 0;
float lightSamples[5];
uint8_t sampleCount = 0;
int lightCandidate = 0;
uint32_t lightChanged = 0;
uint32_t lastClockRead = 0;

bool moving() {
  return status.state == State::Opening || status.state == State::Closing;
}

long stepsMoved() {
  return labs(motor.currentPosition() - startPosition);
}

void endMotion(State state, const char* message) {
  if (moving()) status.lastSteps = stepsMoved();
  motor.disableOutputs();
  status.state = state;
  status.message = message;
  if (state == State::Fault) {
    status.homed = false;
    status.mode = Mode::Manual;
    lightCandidate = 0;
  }
}

void sampleLimits() {
  status.openSwitch = digitalRead(OPEN_SWITCH) == HIGH;
  status.closedSwitch = digitalRead(CLOSED_SWITCH) == HIGH;
}

void startMotion(bool targetOpen, uint32_t now) {
  const bool destination = targetOpen ? status.openSwitch : status.closedSwitch;
  const bool otherLimit = targetOpen ? status.closedSwitch : status.openSwitch;
  const State end = targetOpen ? State::Open : State::Closed;
  const State origin = targetOpen ? State::Closed : State::Open;

  if (moving() && movingToOpen == targetOpen) return;

  if (status.openSwitch && status.closedSwitch) {
    endMotion(State::Fault, "Both limits HIGH. Check COM and NC.");
    return;
  }
  if (status.state == end && status.homed) {
    if (!destination) {
      endMotion(State::Fault, "Reached limit released. Check the mechanism and re-home.");
    }
    return;
  }
  if (destination) {
    endMotion(State::Fault, "Target already HIGH. Check wiring and release both switches before Home.");
    return;
  }
  if (otherLimit && status.state != origin) {
    endMotion(State::Fault, "Unexpected limit HIGH. Check wiring and release both switches before Home.");
    return;
  }
  waitingForRelease = otherLimit;
  destinationSeen = false;
  movingToOpen = targetOpen;
  moveStarted = now;
  startPosition = motor.currentPosition();
  motor.enableOutputs();
  motor.setSpeed((targetOpen ? OPEN_DIRECTION : -OPEN_DIRECTION) * STEP_SPEED);
  status.state = targetOpen ? State::Opening : State::Closing;
  status.message = targetOpen ? "Opening." : "Closing.";
}

void updateMotion(uint32_t now) {
  if (status.openSwitch && status.closedSwitch) {
    if (status.state != State::Fault) {
      endMotion(State::Fault, "Both limits HIGH. Check COM and NC.");
    }
    return;
  }
  if (!moving()) return;

  const bool destination = movingToOpen ? status.openSwitch : status.closedSwitch;
  const bool otherLimit = movingToOpen ? status.closedSwitch : status.openSwitch;
  const long steps = stepsMoved();
  if (destination) {
    // Raw HIGH immediately inhibits stepping. Confirm it only after debounce.
    if (!destinationSeen) {
      destinationSeen = true;
      destinationChanged = now;
    }
    if (now - destinationChanged >= DEBOUNCE_MS) {
      endMotion(movingToOpen ? State::Open : State::Closed,
                movingToOpen ? "OPEN limit confirmed." : "CLOSED limit confirmed.");
      status.homed = true;
      return;
    }
  } else {
    destinationSeen = false;
  }
  if (steps >= TRAVEL_LIMIT || now - moveStarted >= TRAVEL_TIMEOUT) {
    endMotion(State::Fault, "Travel budget exceeded. Check the mechanism and limits.");
    return;
  }
  if (waitingForRelease) {
    if (!otherLimit) {
      waitingForRelease = false;
    } else if (steps >= RELEASE_LIMIT || now - moveStarted >= RELEASE_TIMEOUT) {
      endMotion(State::Fault, "Starting limit did not release.");
      return;
    }
  } else if (otherLimit) {
    endMotion(State::Fault, "Opposite limit went HIGH while moving.");
    return;
  }
  if (!destination) motor.runSpeed();
}

uint32_t readRtcUtcSeconds() {
  if (!rtcDetected || rtc.lostPower()) return 0;
  const DateTime date = rtc.now();
  return date.isValid() && date.year() >= 2026 ? date.unixtime() : 0;
}

// A manually set clock is useful while USB power is available.
uint32_t utcSeconds() {
  if (usbClockActive) {
    const time_t seconds = time(nullptr);
    return seconds > 0 ? static_cast<uint32_t>(seconds) : 0;
  }
  return readRtcUtcSeconds();
}

void updateClock(uint32_t now) {
  if (now - lastClockRead < 1000) return;
  lastClockRead = now;
  const time_t utc = static_cast<time_t>(utcSeconds());
  struct tm berlin{};
  status.timeValid = utc != 0 && localtime_r(&utc, &berlin);
  if (status.timeValid) status.minuteOfDay = berlin.tm_hour * 60 + berlin.tm_min;
}

void setClockFromSerial(const char* line) {
  int year, month, day, hour, minute, second;
  char extra;
  if (strlen(line) != 26 ||
      sscanf(line, "SETUTC %4d-%2d-%2d %2d:%2d:%2d%c",
             &year, &month, &day, &hour, &minute, &second, &extra) != 6 ||
      year < 2026 || year > 2099 || month < 1 || month > 12 || day < 1 || day > 31 ||
      hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59) {
    Serial.println("Enter SETUTC YYYY-MM-DD HH:MM:SS using UTC.");
    return;
  }

  const DateTime requested(year, month, day, hour, minute, second);
  if (!requested.isValid()) {
    Serial.println("Invalid calendar date.");
    return;
  }
  const uint32_t requestedUtc = requested.unixtime();
  bool rtcVerified = false;
  if (rtcDetected) {
    rtc.adjust(requested);
    const uint32_t actual = readRtcUtcSeconds();
    rtcVerified = actual >= requestedUtc && actual - requestedUtc <= 2;
  }
  if (rtcVerified) {
    usbClockActive = false;
  } else {
    struct timeval now{};
    now.tv_sec = static_cast<time_t>(requestedUtc);
    if (settimeofday(&now, nullptr) != 0) {
      Serial.println("Could not set the ESP32 clock.");
      return;
    }
    usbClockActive = true;
  }
  Serial.printf("Clock set using %s. The dashboard shows Berlin time.\n",
                usbClockActive ? "USB" : "DS3231");
}

void updateSerial() {
  static char line[40];
  static size_t length = 0;
  static bool overflow = false;
  for (int budget = 32; budget && Serial.available(); --budget) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\r') continue;
    if (ch == '\n') {
      line[length] = '\0';
      if (overflow) Serial.println("Command too long.");
      else if (length) setClockFromSerial(line);
      length = 0;
      overflow = false;
    } else if (length < sizeof(line) - 1) {
      line[length++] = ch;
    } else {
      overflow = true;
    }
  }
}

void updateLux(uint32_t now) {
  if (!busStarted || now - lastLightRead < (lightStarted ? 500 : 2000)) return;
  lastLightRead = now;
  if (!lightStarted) {
    // Start the optional BH1750 in continuous high-resolution mode.
    Wire.beginTransmission(LIGHT_ADDRESS);
    Wire.write(LIGHT_HIGH_RES_CONTINUOUS);
    lightStarted = Wire.endTransmission() == 0;
    return; // Give the first conversion at least 500 ms.
  }
  if (Wire.requestFrom(LIGHT_ADDRESS, static_cast<size_t>(2)) != 2) {
    lightStarted = false;
    sampleCount = 0;
    status.lux = -1;
    lightCandidate = 0;
    return;
  }
  const int high = Wire.read();
  const int low = Wire.read();
  const float lux = ((high << 8) | low) / 1.2f;
  if (sampleCount < 5) {
    lightSamples[sampleCount++] = lux;
  } else {
    std::move(lightSamples + 1, lightSamples + 5, lightSamples);
    lightSamples[4] = lux;
  }
  if (sampleCount == 5) {
    float sorted[5];
    std::copy(lightSamples, lightSamples + 5, sorted);
    std::sort(sorted, sorted + 5);
    status.lux = sorted[2];
  }
}

bool openWindow(uint16_t minute) {
  return openAt < closeAt ? minute >= openAt && minute < closeAt
                          : minute >= openAt || minute < closeAt;
}

void updateAutomaticMode(uint32_t now) {
  if (!status.homed || status.state == State::Fault) return;
  if (status.mode == Mode::Schedule) {
    if (!status.timeValid) {
      if (moving()) endMotion(State::Stopped, "Schedule paused. Set the clock over USB.");
      return;
    }
    if (!moving()) startMotion(openWindow(status.minuteOfDay), now);
  } else if (status.mode == Mode::Light) {
    if (status.lux < 0) {
      if (moving()) endMotion(State::Stopped, "Light mode paused. Check the BH1750.");
      return;
    }
    const int candidate = status.lux >= BRIGHT_LUX ? 1 : status.lux <= DARK_LUX ? -1 : 0;
    if (candidate != lightCandidate) {
      lightCandidate = candidate;
      lightChanged = now;
    }
    if (!moving() && candidate && now - lightChanged >= LIGHT_HOLD_MS) {
      startMotion(candidate > 0, now);
    }
  }
}

void handleRequest(Request request, uint32_t now) {
  switch (request.action) {
    case Action::Home:
      status.mode = Mode::Manual;
      if (moving()) return;
      if (status.state == State::Closed && status.homed && status.closedSwitch) return;
      if (status.openSwitch || status.closedSwitch) {
        status.message = "Home requires both limits LOW. Power motor off and move the blind clear.";
        return;
      }
      status.homed = false;
      startMotion(false, now);
      return;
    case Action::Open:
    case Action::Close:
      status.mode = Mode::Manual;
      if (!status.homed || status.state == State::Fault) {
        status.message = "Run Home before moving with Open or Close.";
      } else if (!moving()) {
        startMotion(request.action == Action::Open, now);
      } else {
        status.message = "Press Stop before changing direction.";
      }
      return;
    case Action::Manual:
      status.mode = Mode::Manual;
      if (moving()) endMotion(State::Stopped, "Stopped. Manual mode.");
      else if (status.state != State::Fault) status.message = "Manual mode.";
      return;
    case Action::Schedule:
    case Action::Light:
      if (!status.homed || status.state == State::Fault || moving()) {
        status.message = "Home and stop the blind before selecting an automatic mode.";
      } else if (request.action == Action::Schedule && !status.timeValid) {
        status.message = "Set the clock over USB to use Schedule.";
      } else if (request.action == Action::Light && status.lux < 0) {
        status.message = "Light mode needs valid BH1750 readings.";
      } else {
        status.mode = request.action == Action::Schedule ? Mode::Schedule : Mode::Light;
        status.message = request.action == Action::Schedule ? "Schedule enabled." : "Light mode enabled.";
        lightCandidate = 0;
      }
      return;
    case Action::SaveTimes:
      openAt = request.openAt;
      closeAt = request.closeAt;
      if (preferencesReady &&
          preferences.putUInt("times", (static_cast<uint32_t>(openAt) << 16) | closeAt) == 4) {
        status.message = "Schedule times saved.";
      } else {
        status.message = "Schedule times set for this boot. Flash save failed.";
      }
      return;
  }
}

constexpr const char* STATE_NAMES[] = {"Unhomed", "Stopped", "Opening", "Closing", "Open", "Closed", "Fault"};
constexpr const char* MODE_NAMES[] = {"Manual", "Schedule", "Light"};

const char PAGE[] = R"HTML(
<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>M6 Smart Blinds</title>
<style>
body{font:1rem system-ui;max-width:38rem;padding:1rem 1.2rem;margin:auto;background:#f6faf9;color:#142a30}
button,input{font:inherit;padding:.45rem;margin:.25rem .25rem .25rem 0}#state{white-space:pre-wrap}
</style>
<h1>M6 Smart Blinds</h1>
<p id="state" aria-live="polite">Connecting...</p>
<h2>Move the blind</h2>
<button onclick="action('home')">Home</button><button onclick="action('open')">Open</button>
<button onclick="action('close')">Close</button><button onclick="action('stop')">Stop</button>
<h2>Mode</h2>
<button onclick="action('manual')">Manual</button><button onclick="action('schedule')">Schedule</button>
<button onclick="action('light')">Light</button>
<h2>Schedule in Berlin time</h2>
<form id="settings">
<label>Open <input type="time" name="open" required></label>
<label>Close <input type="time" name="close" required></label>
<button>Save times</button>
</form>
<p id="reply" aria-live="polite"></p>
<script>
const statusText = document.getElementById('state');
const reply = document.getElementById('reply');
const settings = document.getElementById('settings');
let loaded = false;
async function request(path, fields) {
  try {
    const res = await fetch(path, {method:'POST', body:new URLSearchParams(fields)});
    reply.textContent = await res.text();
  } catch { reply.textContent = 'Could not reach the ESP32.'; }
}
function action(cmd){ request('/move', {cmd}); }
settings.onsubmit = e => { e.preventDefault(); request('/settings', new FormData(settings)); };
async function poll(){
  try {
    const r = await fetch('/state', {cache:'no-store'});
    const s = await r.json();
    statusText.textContent = s.state + ' | ' + s.mode + '\n' +
      'OPEN limit: ' + s.openLimit + '   CLOSED limit: ' + s.closedLimit + '\n' +
      'Berlin clock: ' + s.time + '\nLight: ' + s.light + '\n' +
      'Last move: ' + s.steps + ' half-steps\n' + s.message;
    if (!loaded) {
      settings.elements.open.value = s.openAt;
      settings.elements.close.value = s.closeAt;
      loaded = true;
    }
  } catch { statusText.textContent = 'Connection lost. Rejoin M6-Blinds.'; }
  setTimeout(poll, 400);
}
poll();
</script>
)HTML";

struct Snapshot {
  Status state;
  uint16_t openAt;
  uint16_t closeAt;
};

bool parseTime(const String& time, uint16_t& minute) {
  if (time.length() != 5 || time[2] != ':') return false;
  for (int i : {0, 1, 3, 4}) {
    if (time[i] < '0' || time[i] > '9') return false;
  }
  const int hour = 10 * (time[0] - '0') + time[1] - '0';
  const int mins = 10 * (time[3] - '0') + time[4] - '0';
  if (hour > 23 || mins > 59) return false;
  minute = hour * 60 + mins;
  return true;
}

void queueRequest(Request request) {
  if (xQueueSend(commands, &request, 0) == pdPASS) server.send(202, "text/plain", "Command received.");
  else server.send(503, "text/plain", "Busy. Try again.");
}

void serveState() {
  Snapshot view{};
  if (xQueuePeek(snapshots, &view, 0) != pdPASS) {
    server.send(503, "text/plain", "Starting.");
    return;
  }
  const Status& s = view.state;
  char time[20] = "Time unsynced";
  char light[30] = "BH1750 pending";
  if (s.timeValid) snprintf(time, sizeof(time), "%02u:%02u",
                           unsigned(s.minuteOfDay / 60), unsigned(s.minuteOfDay % 60));
  if (s.lux >= 0) snprintf(light, sizeof(light), "%.1f lx", s.lux);

  // The text values are fixed diagnostic strings, never browser inputs.
  char json[512];
  snprintf(json, sizeof(json),
           "{\"state\":\"%s\",\"mode\":\"%s\",\"openLimit\":\"%s\",\"closedLimit\":\"%s\","
           "\"time\":\"%s\",\"light\":\"%s\",\"steps\":%ld,\"message\":\"%s\","
           "\"openAt\":\"%02u:%02u\",\"closeAt\":\"%02u:%02u\"}",
           STATE_NAMES[static_cast<unsigned>(s.state)], MODE_NAMES[static_cast<unsigned>(s.mode)],
           s.openSwitch ? "HIGH" : "LOW", s.closedSwitch ? "HIGH" : "LOW", time, light,
           s.lastSteps, s.message, unsigned(view.openAt / 60), unsigned(view.openAt % 60),
           unsigned(view.closeAt / 60), unsigned(view.closeAt % 60));
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void serveMove() {
  const String cmd = server.arg("cmd");
  if (cmd == "stop") {
    stopRequested.store(true);
    server.send(202, "text/plain", "Stop requested.");
    return;
  }
  const char* names[] = {"home", "open", "close", "manual", "schedule", "light"};
  for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); ++i) {
    if (cmd == names[i]) {
      queueRequest({static_cast<Action>(i), 0, 0});
      return;
    }
  }
  server.send(400, "text/plain", "Unknown command.");
}

void dashboardTask(void*) {
  server.on("/", HTTP_GET, [] { server.send(200, "text/html; charset=utf-8", PAGE); });
  server.on("/state", HTTP_GET, serveState);
  server.on("/move", HTTP_POST, serveMove);
  server.on("/settings", HTTP_POST, [] {
    Request request{Action::SaveTimes, 0, 0};
    if (!parseTime(server.arg("open"), request.openAt) ||
        !parseTime(server.arg("close"), request.closeAt) || request.openAt == request.closeAt) {
      server.send(400, "text/plain", "Enter two different HH:MM times.");
      return;
    }
    queueRequest(request);
  });
  server.begin();
  for (;;) {
    server.handleClient();
    vTaskDelay(1);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(OPEN_SWITCH, INPUT_PULLUP);
  pinMode(CLOSED_SWITCH, INPUT_PULLUP);
  motor.enableOutputs();
  motor.disableOutputs();
  motor.setMaxSpeed(STEP_SPEED);

  setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);
  tzset();
  busStarted = Wire.begin(SDA_PIN, SCL_PIN, 100000);
  if (busStarted) Wire.setTimeOut(10);
  rtcDetected = busStarted && rtc.begin(&Wire);
  if (!rtcDetected) Serial.println("DS3231 not detected. Use SETUTC over USB to enable Schedule.");

  preferencesReady = preferences.begin("m6", false);
  if (preferencesReady) {
    const uint32_t saved = preferences.getUInt("times", (uint32_t(openAt) << 16) | closeAt);
    const uint16_t savedOpen = saved >> 16;
    const uint16_t savedClose = saved & 0xFFFF;
    if (savedOpen < 1440 && savedClose < 1440 && savedOpen != savedClose) {
      openAt = savedOpen;
      closeAt = savedClose;
    }
  }
  commands = xQueueCreate(6, sizeof(Request));
  snapshots = xQueueCreate(1, sizeof(Snapshot));
  WiFi.mode(WIFI_AP);
  if (commands && snapshots && WiFi.softAP(WIFI_NAME, WIFI_PASSWORD) &&
      xTaskCreate(dashboardTask, "m6-web", 6144, nullptr, 1, nullptr) == pdPASS) {
    Serial.print("M6 dashboard: http://");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("Dashboard could not start.");
  }
}

void loop() {
  const uint32_t now = millis();
  sampleLimits();
  if (stopRequested.exchange(false)) {
    status.mode = Mode::Manual;
    xQueueReset(commands);
    if (moving()) endMotion(State::Stopped, "Stopped. Manual mode.");
    else if (status.state != State::Fault) status.message = "Manual mode.";
  }
  updateMotion(now);

  Request request{};
  if (commands && xQueueReceive(commands, &request, 0) == pdPASS) {
    handleRequest(request, now);
  }
  updateSerial();
  updateClock(now);
  updateLux(now);
  updateAutomaticMode(now);

  static uint32_t lastSnapshot = 0;
  if (snapshots && now - lastSnapshot >= 50) {
    lastSnapshot = now;
    const Snapshot view{status, openAt, closeAt};
    xQueueOverwrite(snapshots, &view);
  }
  vTaskDelay(1);
}
