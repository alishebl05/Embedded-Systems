
#include <Arduino.h>
#include <Wire.h>
#include <Keypad.h>
#include <rgb_lcd.h>
#include <Preferences.h>
#include <esp_timer.h>
#include <esp_random.h>
#include <driver/gpio.h>
#include <mbedtls/sha256.h>

// ==================================================
// 1. HARDWARE CONFIGURATION
// ==================================================

#define RELAY_PIN 7
#define SDA_PIN 8
#define SCL_PIN 9
#define REED_PIN 10
#define BUZZER_PIN 11

// Change LOW to HIGH if your reed switch
// reports the opposite door position.
#define DOOR_CLOSED_STATE LOW

const unsigned long UNLOCK_TIME = 750;
const unsigned long LOCKOUT_TIME = 30000;
const unsigned long DEBOUNCE_TIME = 30;

const int MAX_ATTEMPTS = 3;
const int PIN_LENGTH = 4;

// ==================================================
// 2. KEYPAD CONFIGURATION
// ==================================================

const byte ROWS = 4;
const byte COLS = 4;

char keys[ROWS][COLS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};

byte rowPins[ROWS] = {12, 13, 14, 15};
byte colPins[COLS] = {16, 17, 18, 21};

Keypad keypad = Keypad(
  makeKeymap(keys),
  rowPins,
  colPins,
  ROWS,
  COLS
);

// ==================================================
// 3. LCD AND PERSISTENT STORAGE
// ==================================================

rgb_lcd lcd;
Preferences preferences;

bool lcdReady = false;
bool buzzerReady = false;
bool systemFault = false;

// Store a salted PIN hash instead of the actual PIN.
struct SavedData {
  uint32_t magic;
  uint8_t salt[16];
  uint8_t pinHash[32];
  uint8_t failedAttempts;
  uint8_t lockedOut;
};

const uint32_t STORAGE_MAGIC = 0x4D340001;

SavedData saved = {};
bool hasPIN = false;

// ==================================================
// 4. SYSTEM STATES
// ==================================================

enum SystemMode {
  ENROLL_PIN,
  ENROLL_CONFIRM,
  ENTER_PIN,
  VERIFY_OLD_PIN,
  ENTER_NEW_PIN,
  CONFIRM_NEW_PIN,
  LOCKED_OUT
};

SystemMode mode = ENROLL_PIN;

String enteredPIN = "";
String pendingPIN = "";

unsigned long lockoutStarted = 0;

// ==================================================
// 5. DOOR SENSOR VARIABLES
// ==================================================

int rawReedState;
int stableReedState;

unsigned long reedChangedAt = 0;

bool doorClosed = false;

// ==================================================
// 6. RELAY SAFETY TIMER
// ==================================================

esp_timer_handle_t relayTimer = nullptr;

portMUX_TYPE relayMux =
    portMUX_INITIALIZER_UNLOCKED;

volatile bool relayWaiting = false;

int64_t relayStarted = 0;

// ==================================================
// 7. BUZZER VARIABLES
// ==================================================

bool buzzerActive = false;

unsigned long buzzerStarted = 0;
unsigned long buzzerDuration = 0;

// ==================================================
// 8. LCD MESSAGE VARIABLES
// ==================================================

String lastLine1 = "";
String lastLine2 = "";

String messageLine1 = "";
String messageLine2 = "";

bool messageActive = false;

unsigned long messageStarted = 0;
unsigned long messageDuration = 0;

// ==================================================
// 9. LCD FUNCTIONS
// ==================================================

String padLine(String line) {
  if (line.length() > 16) {
    line = line.substring(0, 16);
  }

  while (line.length() < 16) {
    line += ' ';
  }

  return line;
}

void displayLCD(String line1, String line2) {
  if (!lcdReady) {
    return;
  }

  line1 = padLine(line1);
  line2 = padLine(line2);

  // Only update changed lines to prevent flickering.
  if (line1 != lastLine1) {
    lcd.setCursor(0, 0);
    lcd.print(line1);
    lastLine1 = line1;
  }

  if (line2 != lastLine2) {
    lcd.setCursor(0, 1);
    lcd.print(line2);
    lastLine2 = line2;
  }
}

String maskedPIN() {
  String result = "";

  for (unsigned int i = 0;
       i < enteredPIN.length(); i++) {
    result += '*';
  }

  return result;
}

void showMessage(
    String line1,
    String line2,
    unsigned long duration
) {
  messageLine1 = line1;
  messageLine2 = line2;

  messageStarted = millis();
  messageDuration = duration;
  messageActive = true;
}

String doorStatus() {
  return doorClosed ? "Door CLOSED" : "Door OPEN";
}

// ==================================================
// 10. BUZZER FUNCTIONS
// ==================================================

void playTone(
    int frequency,
    unsigned long duration
) {
  if (!buzzerReady) {
    return;
  }

  ledcWriteTone(BUZZER_PIN, frequency);

  buzzerStarted = millis();
  buzzerDuration = duration;
  buzzerActive = true;
}

void updateBuzzer() {
  if (buzzerActive &&
      millis() - buzzerStarted >= buzzerDuration) {

    ledcWriteTone(BUZZER_PIN, 0);
    buzzerActive = false;
  }
}

void keyBeep() {
  playTone(2200, 50);
}

void successBeep() {
  playTone(2800, 300);
}

void errorBeep() {
  playTone(500, 400);
}

void lockoutBeep() {
  playTone(800, 900);
}

// ==================================================
// 11. REED SWITCH FUNCTIONS
// ==================================================

void updateDoorSensor() {
  int reading = digitalRead(REED_PIN);

  if (reading != rawReedState) {
    rawReedState = reading;
    reedChangedAt = millis();
  }

  if (millis() - reedChangedAt >= DEBOUNCE_TIME) {

    if (stableReedState != rawReedState) {
      stableReedState = rawReedState;

      doorClosed =
          stableReedState == DOOR_CLOSED_STATE;

      Serial.println(doorStatus());
    }
  }
}

// ==================================================
// 12. RELAY FUNCTIONS
// ==================================================

// Executed independently of the main Arduino loop.
void relayTimeout(void *arg) {
  portENTER_CRITICAL(&relayMux);

  gpio_set_level((gpio_num_t) RELAY_PIN, 0);
  relayWaiting = false;

  portEXIT_CRITICAL(&relayMux);
}

bool relayBusy() {
  portENTER_CRITICAL(&relayMux);

  bool busy = relayWaiting;

  portEXIT_CRITICAL(&relayMux);

  return busy;
}

bool unlockDoor() {
  if (systemFault ||
      !hasPIN ||
      saved.lockedOut ||
      relayTimer == nullptr ||
      relayBusy()) {
    return false;
  }

  relayStarted = esp_timer_get_time();

  portENTER_CRITICAL(&relayMux);
  relayWaiting = true;
  portEXIT_CRITICAL(&relayMux);

  // Arm the safety timer BEFORE energizing the relay.
  esp_err_t result = esp_timer_start_once(
      relayTimer,
      UNLOCK_TIME * 1000ULL
  );

  if (result != ESP_OK) {
    gpio_set_level((gpio_num_t) RELAY_PIN, 0);

    portENTER_CRITICAL(&relayMux);
    relayWaiting = false;
    portEXIT_CRITICAL(&relayMux);

    systemFault = true;
    return false;
  }

  portENTER_CRITICAL(&relayMux);

  bool canEnergize =
      relayWaiting &&
      esp_timer_get_time() - relayStarted
          < UNLOCK_TIME * 1000LL;

  if (canEnergize) {
    gpio_set_level((gpio_num_t) RELAY_PIN, 1);
  }

  portEXIT_CRITICAL(&relayMux);

  if (!canEnergize) {
    return false;
  }

  Serial.println("Relay activated");

  successBeep();
  return true;
}

void updateRelay() {
  // Secondary cutoff in addition to the safety timer.
  if (relayBusy() &&
      esp_timer_get_time() - relayStarted
          >= UNLOCK_TIME * 1000LL) {

    gpio_set_level((gpio_num_t) RELAY_PIN, 0);
  }

  if (systemFault || saved.lockedOut) {
    gpio_set_level((gpio_num_t) RELAY_PIN, 0);
  }
}

// ==================================================
// 13. PIN SECURITY AND STORAGE
// ==================================================

bool calculateHash(
    const String &pin,
    const uint8_t *salt,
    uint8_t *output
) {
  if (pin.length() != PIN_LENGTH) {
    return false;
  }

  uint8_t input[16 + PIN_LENGTH];

  memcpy(input, salt, 16);
  memcpy(input + 16, pin.c_str(), PIN_LENGTH);

  return mbedtls_sha256(
      input,
      sizeof(input),
      output,
      0
  ) == 0;
}

bool saveData() {
  size_t written = preferences.putBytes(
      "state",
      &saved,
      sizeof(saved)
  );

  if (written != sizeof(saved)) {
    systemFault = true;

    gpio_set_level(
        (gpio_num_t) RELAY_PIN, 0
    );

    Serial.println("ERROR: Storage write failed");

    return false;
  }

  return true;
}

bool loadData() {
  if (!preferences.begin("M4Lock", false)) {
    return false;
  }

  // First boot: no PIN has been configured.
  if (!preferences.isKey("state")) {
    hasPIN = false;
    return true;
  }

  if (preferences.getBytesLength("state")
      != sizeof(saved)) {
    return false;
  }

  if (preferences.getBytes(
          "state",
          &saved,
          sizeof(saved)
      ) != sizeof(saved)) {
    return false;
  }

  if (saved.magic != STORAGE_MAGIC ||
      saved.failedAttempts > MAX_ATTEMPTS ||
      saved.lockedOut > 1 ||
      (saved.lockedOut !=
       (saved.failedAttempts >= MAX_ATTEMPTS))) {
    return false;
  }

  hasPIN = true;
  return true;
}

bool verifyPIN(const String &pin) {
  if (!hasPIN || pin.length() != PIN_LENGTH) {
    return false;
  }

  uint8_t calculated[32];

  if (!calculateHash(
          pin,
          saved.salt,
          calculated
      )) {
    systemFault = true;
    return false;
  }

  uint8_t difference = 0;

  for (int i = 0; i < 32; i++) {
    difference |=
        calculated[i] ^ saved.pinHash[i];
  }

  return difference == 0;
}

bool saveNewPIN(const String &pin) {
  SavedData newData = {};

  newData.magic = STORAGE_MAGIC;

  esp_fill_random(
      newData.salt,
      sizeof(newData.salt)
  );

  if (!calculateHash(
          pin,
          newData.salt,
          newData.pinHash
      )) {
    systemFault = true;
    return false;
  }

  newData.failedAttempts = 0;
  newData.lockedOut = 0;

  saved = newData;

  if (!saveData()) {
    return false;
  }

  hasPIN = true;
  return true;
}

// ==================================================
// 14. LOCKOUT FUNCTIONS
// ==================================================

void clearPINBuffers() {
  enteredPIN = "";
  pendingPIN = "";
}

void startLockout() {
  saved.lockedOut = 1;
  saved.failedAttempts = MAX_ATTEMPTS;

  lockoutStarted = millis();

  mode = LOCKED_OUT;

  clearPINBuffers();

  messageActive = false;

  gpio_set_level(
      (gpio_num_t) RELAY_PIN, 0
  );

  saveData();

  lockoutBeep();

  Serial.println("Security lockout started");
}

void registerFailedAttempt() {
  clearPINBuffers();

  errorBeep();

  saved.failedAttempts++;

  Serial.printf(
      "Failed attempt: %d/%d\n",
      saved.failedAttempts,
      MAX_ATTEMPTS
  );

  if (saved.failedAttempts >= MAX_ATTEMPTS) {
    startLockout();
    return;
  }

  if (!saveData()) {
    return;
  }

  mode = ENTER_PIN;

  showMessage(
      "Incorrect PIN",
      String(MAX_ATTEMPTS -
             saved.failedAttempts)
          + " attempts left",
      1500
  );
}

bool clearFailedAttempts() {
  if (saved.failedAttempts == 0) {
    return true;
  }

  saved.failedAttempts = 0;
  return saveData();
}

void updateLockout() {
  if (mode != LOCKED_OUT || systemFault) {
    return;
  }

  if (millis() - lockoutStarted >= LOCKOUT_TIME) {

    saved.failedAttempts = 0;
    saved.lockedOut = 0;

    if (!saveData()) {
      return;
    }

    mode = ENTER_PIN;

    clearPINBuffers();

    showMessage(
        "Lockout ended",
        "Try again",
        1000
    );

    Serial.println("Lockout ended");
  }
}

// ==================================================
// 15. PIN SUBMISSION
// ==================================================

void submitPIN() {
  if (enteredPIN.length() != PIN_LENGTH) {
    errorBeep();

    showMessage(
        "Enter 4 digits",
        maskedPIN(),
        1000
    );

    return;
  }

  switch (mode) {

    // ----------------------------------------------
    // FIRST-TIME PIN SETUP
    // ----------------------------------------------

    case ENROLL_PIN:

      pendingPIN = enteredPIN;
      enteredPIN = "";

      mode = ENROLL_CONFIRM;

      break;

    case ENROLL_CONFIRM:

      if (enteredPIN == pendingPIN) {

        if (saveNewPIN(enteredPIN)) {
          successBeep();

          mode = ENTER_PIN;

          showMessage(
              "PIN created",
              "Setup complete",
              1500
          );

          Serial.println("Initial PIN saved");
        }

      } else {
        errorBeep();

        mode = ENROLL_PIN;

        showMessage(
            "PIN mismatch",
            "Try again",
            1500
        );
      }

      clearPINBuffers();

      break;

    // ----------------------------------------------
    // NORMAL UNLOCK
    // ----------------------------------------------

    case ENTER_PIN:

      if (verifyPIN(enteredPIN)) {

        clearPINBuffers();

        if (!clearFailedAttempts()) {
          return;
        }

        if (!unlockDoor()) {
          errorBeep();

          showMessage(
              "Unlock failed",
              "Check system",
              1500
          );
        }

      } else if (!systemFault) {
        registerFailedAttempt();
      }

      break;

    // ----------------------------------------------
    // VERIFY EXISTING PIN BEFORE CHANGING IT
    // ----------------------------------------------

    case VERIFY_OLD_PIN:

      if (verifyPIN(enteredPIN)) {

        if (!clearFailedAttempts()) {
          return;
        }

        clearPINBuffers();

        mode = ENTER_NEW_PIN;

        successBeep();

      } else if (!systemFault) {
        registerFailedAttempt();
      }

      break;

    // ----------------------------------------------
    // ENTER NEW PIN
    // ----------------------------------------------

    case ENTER_NEW_PIN:

      pendingPIN = enteredPIN;
      enteredPIN = "";

      mode = CONFIRM_NEW_PIN;

      break;

    // ----------------------------------------------
    // CONFIRM AND SAVE NEW PIN
    // ----------------------------------------------

    case CONFIRM_NEW_PIN:

      if (enteredPIN == pendingPIN) {

        if (saveNewPIN(enteredPIN)) {

          successBeep();

          mode = ENTER_PIN;

          showMessage(
              "PIN changed",
              "Successfully",
              1500
          );

          Serial.println("PIN updated");
        }

      } else {

        errorBeep();

        mode = ENTER_NEW_PIN;

        showMessage(
            "PIN mismatch",
            "Try again",
            1500
        );
      }

      clearPINBuffers();

      break;

    case LOCKED_OUT:
      break;
  }
}

// ==================================================
// 16. KEYPAD INPUT HANDLER
// ==================================================

void handleKey(char key) {

  // Ignore all keypad commands during lockout,
  // relay activation or a system fault.
  if (systemFault ||
      mode == LOCKED_OUT ||
      relayBusy()) {
    return;
  }

  messageActive = false;

  keyBeep();

  // Numeric input
  if (key >= '0' && key <= '9') {

    if (enteredPIN.length() < PIN_LENGTH) {
      enteredPIN += key;
    }

    return;
  }

  // Submit PIN
  if (key == '#') {
    submitPIN();
    return;
  }

  // Clear input or cancel PIN change
  if (key == '*') {

    clearPINBuffers();

    if (mode == ENROLL_PIN ||
        mode == ENROLL_CONFIRM) {

      mode = ENROLL_PIN;

    } else if (mode != ENTER_PIN) {

      mode = ENTER_PIN;

      showMessage(
          "Cancelled",
          doorStatus(),
          1000
      );
    }

    return;
  }

  // Open PIN change menu
  if (key == 'A' && mode == ENTER_PIN) {

    clearPINBuffers();

    mode = VERIFY_OLD_PIN;

    return;
  }

  // B, C and D are unused.
}

void updateKeypad() {
  if (!keypad.getKeys()) {
    return;
  }

  int activeKeys = 0;
  char newKey = NO_KEY;

  for (int i = 0; i < LIST_MAX; i++) {

    if (keypad.key[i].kstate == PRESSED ||
        keypad.key[i].kstate == HOLD) {

      activeKeys++;

      if (keypad.key[i].stateChanged &&
          keypad.key[i].kstate == PRESSED) {

        newKey = keypad.key[i].kchar;
      }
    }
  }

  // Ignore simultaneous multi-key input.
  if (activeKeys == 1 && newKey != NO_KEY) {
    handleKey(newKey);
  }
}

// ==================================================
// 17. LCD SCREEN MANAGEMENT
// ==================================================

void updateDisplay() {

  // Highest priority: system fault.
  if (systemFault) {

    displayLCD(
        "SYSTEM FAULT",
        "Relay disabled"
    );

    return;
  }

  // Lockout countdown
  if (mode == LOCKED_OUT) {

    unsigned long elapsed =
        millis() - lockoutStarted;

    unsigned long remaining =
        elapsed >= LOCKOUT_TIME
        ? 0
        : (LOCKOUT_TIME - elapsed + 999) / 1000;

    displayLCD(
        "LOCKED OUT",
        "Wait " + String(remaining) + " sec"
    );

    return;
  }

  // Relay currently unlocking
  if (relayBusy()) {

    displayLCD(
        "UNLOCKED",
        "Access granted"
    );

    return;
  }

  // Temporary notifications
  if (messageActive) {

    if (millis() - messageStarted
        < messageDuration) {

      displayLCD(
          messageLine1,
          messageLine2
      );

      return;
    }

    messageActive = false;
  }

  String stars = maskedPIN();

  switch (mode) {

    case ENROLL_PIN:

      displayLCD(
          "Create PIN:",
          stars + "  #=OK"
      );

      break;

    case ENROLL_CONFIRM:

      displayLCD(
          "Confirm PIN:",
          stars + "  #=OK"
      );

      break;

    case ENTER_PIN:

      if (enteredPIN.length() == 0) {

        displayLCD(
            "Enter PIN:",
            doorStatus()
        );

      } else {

        displayLCD(
            "Enter PIN:",
            stars + "  #=OK"
        );
      }

      break;

    case VERIFY_OLD_PIN:

      displayLCD(
          "Enter OLD PIN:",
          stars + "  #=OK"
      );

      break;

    case ENTER_NEW_PIN:

      displayLCD(
          "Enter NEW PIN:",
          stars + "  #=OK"
      );

      break;

    case CONFIRM_NEW_PIN:

      displayLCD(
          "Confirm NEW PIN:",
          stars + "  #=OK"
      );

      break;

    case LOCKED_OUT:
      break;
  }
}

// ==================================================
// 18. SETUP
// ==================================================

void setup() {

  // Initialize the relay before anything else.
  gpio_set_level(
      (gpio_num_t) RELAY_PIN, 0
  );

  pinMode(RELAY_PIN, OUTPUT);

  digitalWrite(RELAY_PIN, LOW);

  Serial.begin(115200);

  Serial.println("========================");
  Serial.println("M4 Keypad Security Lock");
  Serial.println("========================");

  // Create independent relay cutoff timer.
  esp_timer_create_args_t timerArgs = {};

  timerArgs.callback = &relayTimeout;
  timerArgs.dispatch_method = ESP_TIMER_TASK;
  timerArgs.name = "M4Relay";

  if (esp_timer_create(
          &timerArgs,
          &relayTimer
      ) != ESP_OK) {

    systemFault = true;

    Serial.println("Relay timer creation failed");
  }

  // Initialize reed switch.
  pinMode(REED_PIN, INPUT_PULLUP);

  rawReedState = digitalRead(REED_PIN);
  stableReedState = rawReedState;

  reedChangedAt = millis();

  doorClosed =
      stableReedState == DOOR_CLOSED_STATE;

  // Initialize passive buzzer.
  buzzerReady = ledcAttach(
      BUZZER_PIN,
      2000,
      8
  );

  if (buzzerReady) {
    ledcWriteTone(BUZZER_PIN, 0);
  } else {
    Serial.println("Buzzer initialization failed");
  }

  // Initialize keypad.
  keypad.setDebounceTime(30);
  keypad.setHoldTime(500);

  // Initialize I2C and LCD.
  Wire.setPins(SDA_PIN, SCL_PIN);
  Wire.begin();
  Wire.setClock(100000);

  Wire.beginTransmission(0x3E);

  if (Wire.endTransmission() == 0) {

    lcd.begin(16, 2);

    lcdReady = true;

    displayLCD(
        "M4 Security Lock",
        "Starting..."
    );

    Serial.println("LCD detected");

  } else {

    systemFault = true;

    Serial.println("ERROR: LCD not detected");
  }

  // Load saved PIN and lockout state.
  if (!loadData()) {

    systemFault = true;

    Serial.println("Storage initialization failed");

  } else if (!hasPIN) {

    mode = ENROLL_PIN;

    Serial.println("Create your PIN using keypad");

  } else if (saved.lockedOut) {

    // No RTC needed: restart the complete
    // 30-second lockout after a reboot.
    mode = LOCKED_OUT;

    lockoutStarted = millis();

    Serial.println("Saved lockout restored");

  } else {

    mode = ENTER_PIN;

    Serial.println("Saved PIN loaded");
  }

  if (!systemFault) {
    playTone(2500, 150);
  }

  Serial.println(doorStatus());

  updateDisplay();
}

// ==================================================
// 19. MAIN LOOP
// ==================================================

void loop() {

  updateRelay();

  updateDoorSensor();

  updateBuzzer();

  updateLockout();

  updateKeypad();

  updateRelay();

  updateDisplay();

  delay(5);
}
