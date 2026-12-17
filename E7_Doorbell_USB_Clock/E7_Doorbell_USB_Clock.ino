#include <Arduino.h>
#include <Preferences.h>
#include <RTClib.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_random.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <time.h>
#include <sys/time.h>

constexpr uint8_t BUTTON_PIN = 4;
constexpr uint8_t LED_PIN = 5;
constexpr uint8_t BUZZER_PIN = 6;
constexpr uint8_t SDA_PIN = 8;
constexpr uint8_t SCL_PIN = 9;
constexpr uint32_t DEBOUNCE_MS = 30;
constexpr uint32_t LOG_CAPACITY = 32;
constexpr char WIFI_NAME[] = "E7-Doorbell";
constexpr char WIFI_PASSWORD[] = "doorbell-e7";
constexpr char LOG_KEY[] = "rings-v1";

struct MelodyNote {
  uint16_t frequency;
  uint16_t durationMs;
};

constexpr MelodyNote MELODY[] = {
    {2637, 180}, // E7
    {0, 15},
    {2489, 180}, // D#7
    {0, 15},
    {2637, 180}, // E7
    {0, 15},
    {2489, 180}, // D#7
    {0, 15},
    {2637, 180}, // E7
    {0, 15},
    {1976, 180}, // B6
    {0, 15},
    {2349, 180}, // D7
    {0, 15},
    {2093, 180}, // C7
    {0, 15},
    {1760, 600}, // A6
    {0, 50}
};

constexpr size_t NOTE_COUNT = sizeof(MELODY) / sizeof(MELODY[0]);

struct RingEvent {
  uint32_t sequence;
  uint32_t utcSeconds;
  uint32_t bootId;
  uint32_t uptimeMs;
};

struct RingLog {
  uint32_t count;
  uint32_t nextSlot;
  uint32_t lastSequence;
  RingEvent events[LOG_CAPACITY];
};

Preferences preferences;
RTC_DS3231 rtc;
WebServer server(80);
RingLog ringLog{};
bool storageReady = false;
bool logSaved = true;
bool rtcDetected = false;
bool usbClockActive = false;
bool buzzerReady = false;
uint32_t bootId = 0;

int lastRawButton = HIGH;
int stableButton = HIGH;
uint32_t rawChangedAt = 0;

bool playing = false;
size_t currentNote = 0;
uint32_t noteStartedAt = 0;

char serialLine[40];
size_t serialLength = 0;
bool serialOverflow = false;

void playTone(uint16_t frequency) {
  if (buzzerReady) {
    ledcWriteTone(BUZZER_PIN, frequency);
  }
}

void startMelody(uint32_t now) {
  playing = true;
  currentNote = 0;
  noteStartedAt = now;
  digitalWrite(LED_PIN, HIGH);
  playTone(MELODY[0].frequency);
}

void updateMelody(uint32_t now) {
  if (!playing || now - noteStartedAt < MELODY[currentNote].durationMs) {
    return;
  }
  ++currentNote;
  if (currentNote == NOTE_COUNT) {
    playing = false;
    playTone(0);
    digitalWrite(LED_PIN, LOW);
    return;
  }
  noteStartedAt = now;
  playTone(MELODY[currentNote].frequency);
}

uint32_t readRtcUtcSeconds() {
  if (!rtcDetected || rtc.lostPower()) {
    return 0;
  }
  const DateTime date = rtc.now();
  return date.isValid() && date.year() >= 2026 ? date.unixtime() : 0;
}

// A manually set clock is useful while USB power is available.
uint32_t readUtcSeconds() {
  if (usbClockActive) {
    const time_t seconds = time(nullptr);
    return seconds > 0 ? static_cast<uint32_t>(seconds) : 0;
  }
  return readRtcUtcSeconds();
}

void formatBerlinTime(uint32_t utcSeconds, char* output, size_t capacity) {
  const time_t epoch = static_cast<time_t>(utcSeconds);
  struct tm localDate{};
  if (utcSeconds == 0 || !localtime_r(&epoch, &localDate) ||
      !strftime(output, capacity, "%Y-%m-%d %H:%M:%S %Z", &localDate)) {
    snprintf(output, capacity, "Time unsynced");
  }
}

void recordRing(uint32_t now) {
  const RingEvent event{++ringLog.lastSequence, readUtcSeconds(), bootId, now};
  ringLog.events[ringLog.nextSlot] = event;
  ringLog.nextSlot = (ringLog.nextSlot + 1) % LOG_CAPACITY;
  if (ringLog.count < LOG_CAPACITY) {
    ++ringLog.count;
  }
  logSaved = storageReady &&
             preferences.putBytes(LOG_KEY, &ringLog, sizeof(ringLog)) == sizeof(ringLog);

  char date[32];
  formatBerlinTime(event.utcSeconds, date, sizeof(date));
  Serial.printf("Ring #%lu | %s%s\n", static_cast<unsigned long>(event.sequence),
                date, logSaved ? "" : " | NVS write failed");
}

void updateButton(uint32_t now) {
  const int rawButton = digitalRead(BUTTON_PIN);
  if (rawButton != lastRawButton) {
    lastRawButton = rawButton;
    rawChangedAt = now;
  }
  if (rawButton == stableButton || now - rawChangedAt < DEBOUNCE_MS) {
    return;
  }
  stableButton = rawButton;
  if (stableButton == LOW) {
    startMelody(now);
    recordRing(now);
  }
}

void setClockFromSerial(const char* line) {
  int year, month, day, hour, minute, second;
  char extra;
  if (strlen(line) != 26 ||
      sscanf(line, "SETUTC %4d-%2d-%2d %2d:%2d:%2d%c",
             &year, &month, &day, &hour, &minute, &second, &extra) != 6 ||
      year < 2026 || year > 2099 || month < 1 || month > 12 ||
      day < 1 || day > 31 || hour < 0 || hour > 23 ||
      minute < 0 || minute > 59 || second < 0 || second > 59) {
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
  char date[32];
  formatBerlinTime(readUtcSeconds(), date, sizeof(date));
  Serial.printf("Clock set using %s. Berlin time: %s\n",
                usbClockActive ? "USB" : "DS3231", date);
}

void updateSerial() {
  for (size_t budget = 32; budget && Serial.available(); --budget) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\r') {
      continue;
    }
    if (ch == '\n') {
      serialLine[serialLength] = '\0';
      if (serialOverflow) {
        Serial.println("Command too long. Use SETUTC YYYY-MM-DD HH:MM:SS.");
      } else if (serialLength) {
        setClockFromSerial(serialLine);
      }
      serialLength = 0;
      serialOverflow = false;
      continue;
    }
    if (serialLength < sizeof(serialLine) - 1) {
      serialLine[serialLength++] = ch;
    } else {
      serialOverflow = true;
    }
  }
}

void showDashboard() {
  String page;
  page.reserve(4500);
  page += F("<!doctype html><html lang='en'><head><meta charset='utf-8'>"
            "<meta name='viewport' content='width=device-width, initial-scale=1'>"
            "<meta http-equiv='refresh' content='2'><title>E7 Doorbell</title>"
            "<style>body{font:1rem system-ui;max-width:40rem;margin:2rem auto;"
            "padding:0 1rem;color:#172734;background:#fafcfc}"
            "table{border-collapse:collapse;width:100%;text-align:left}"
            "th,td{padding:.6rem;border-bottom:1px solid #d5e4e7}"
            "thead{background:#e8f4f4}</style></head><body>"
            "<h1>E7 Doorbell</h1><p>Berlin clock: ");
  char date[32];
  formatBerlinTime(readUtcSeconds(), date, sizeof(date));
  page += date;
  page += F("</p>");
  if (!storageReady || !logSaved) {
    page += F("<p>Flash storage error. Some events may be lost at restart.</p>");
  }
  page += F("<h2>Recent rings</h2>");
  if (ringLog.count == 0) {
    page += F("<p>No rings recorded.</p>");
  } else {
    page += F("<table><thead><tr><th>Ring</th><th>Time</th></tr></thead><tbody>");
    for (uint32_t offset = 0; offset < ringLog.count; ++offset) {
      const uint32_t slot = (ringLog.nextSlot + LOG_CAPACITY - 1 - offset) % LOG_CAPACITY;
      const RingEvent& event = ringLog.events[slot];
      formatBerlinTime(event.utcSeconds, date, sizeof(date));
      page += F("<tr><td>");
      page += static_cast<unsigned long>(event.sequence);
      page += F("</td><td>");
      page += date;
      if (event.utcSeconds == 0) {
        char details[64];
        snprintf(details, sizeof(details), " (boot %08lX, %lu ms since boot)",
                 static_cast<unsigned long>(event.bootId),
                 static_cast<unsigned long>(event.uptimeMs));
        page += details;
      }
      page += F("</td></tr>");
    }
    page += F("</tbody></table>");
  }
  page += F("</body></html>");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", page);
}

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  lastRawButton = stableButton = digitalRead(BUTTON_PIN);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  buzzerReady = ledcAttach(BUZZER_PIN, 2000, 8);
  playTone(0);
  if (!buzzerReady) {
    Serial.println("Buzzer PWM setup failed.");
  }

  setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);
  tzset();
  rtcDetected = Wire.begin(SDA_PIN, SCL_PIN, 100000) && rtc.begin(&Wire);
  if (!rtcDetected) {
    Serial.println("DS3231 not detected at 0x68. Use SETUTC over USB for timestamps.");
  } else if (readUtcSeconds() == 0) {
    Serial.println("RTC needs a time. Use SETUTC YYYY-MM-DD HH:MM:SS.");
  }

  storageReady = preferences.begin("e7", false);
  if (storageReady && preferences.getBytesLength(LOG_KEY) == sizeof(ringLog)) {
    if (preferences.getBytes(LOG_KEY, &ringLog, sizeof(ringLog)) != sizeof(ringLog) ||
        ringLog.count > LOG_CAPACITY || ringLog.nextSlot >= LOG_CAPACITY) {
      ringLog = RingLog{};
    }
  }

  WiFi.mode(WIFI_AP);
  if (WiFi.softAP(WIFI_NAME, WIFI_PASSWORD)) {
    server.on("/", HTTP_GET, showDashboard);
    server.begin();
    Serial.print("Doorbell dashboard: http://");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("Wi-Fi access point could not start.");
  }
  bootId = esp_random();
  Serial.println("Ready. Press the doorbell button.");
}

void loop() {
  const uint32_t now = millis();
  updateButton(now);
  updateMelody(now);
  updateSerial();
  server.handleClient();
  delay(1);
}
