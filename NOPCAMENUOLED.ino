#include <Ps3Controller.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <EEPROM.h>
#include "var.h"


//PIN MOTOR motor
#define M1A 32
#define M1B 33
#define M2A 26
#define M2B 27
#define M3A 17
#define M3B 16
#define M4A 18
#define M4B 19
#define M5A 14
#define M5B 12
#define encA_M1 36
#define encB_M1 35

#define CH_M1A 0
#define CH_M1B 1
#define CH_M2A 2
#define CH_M2B 3
#define CH_M3A 4
#define CH_M3B 5
#define CH_M4A 6
#define CH_M4B 7
#define CH_M5A 8
#define CH_M5B 9
const int chmotor[]={CH_M1A,CH_M1B,CH_M2A,CH_M2B,CH_M3A,CH_M3B,CH_M4A,CH_M4B,CH_M5A,CH_M5B};
  

#define FREQ_MOTOR 6000
#define RESOLUTION_MOTOR 10

#define SERVO1_PIN 5
#define SERVO2_PIN 25
#define CH_SERVO1 10
#define CH_SERVO2 11

#define SERVO_FREQ 50
#define SERVO_RESOLUTION 12
#define DUTY_MIN_ANGLE 205   // 0° = 5% duty cycle (1ms / 20ms)
#define DUTY_MAX_ANGLE 410   // 180° = 10% duty cycle (2ms / 20ms)


//Encoder pins
#define encA_M1 36
#define encB_M1 35

// ✅ UBAH:   Tambah Mode 5
#define ADDR_POSITION_TARGETS_MODE1 300  // Mode 1: 3 target (3x4 bytes = 12 bytes)
#define ADDR_POSITION_TARGETS_MODE2 312  // Mode 2: 3 target (3x4 bytes = 12 bytes)
#define ADDR_POSITION_TARGETS_MODE3 324  // Mode 3: 3 target (3x4 bytes = 12 bytes)
#define ADDR_POSITION_TARGETS_MODE4 336  // Mode 4: 3 target (3x4 bytes = 12 bytes)
#define ADDR_POSITION_TARGETS_MODE5 348  // ✅ TAMBAH: Mode 5: 3 target (3x4 bytes = 12 bytes)
#define ADDR_POSITION_BUTTONS_MODE1 360  // ✅ UBAH: Mode 1: 3 button (3x1 bytes = 3 bytes)
#define ADDR_POSITION_BUTTONS_MODE2 363  // ✅ UBAH: Mode 2: 3 button (3x1 bytes = 3 bytes)
#define ADDR_POSITION_BUTTONS_MODE3 366  // ✅ UBAH:   Mode 3: 3 button (3x1 bytes = 3 bytes)
#define ADDR_POSITION_BUTTONS_MODE4 369  // ✅ UBAH:  Mode 4: 3 button (3x1 bytes = 3 bytes)
#define ADDR_POSITION_BUTTONS_MODE5 372  // ✅ TAMBAH: Mode 5: 3 button (3x1 bytes = 3 bytes)

// ============ THROTTLE SYSTEM VARIABLES ============
// EEPROM addresses untuk throttle settings
#define ADDR_THROTTLE_ENABLED 375    // 1 byte - throttle on/off
#define ADDR_THROTTLE_PWM_STEP 376   // 4 bytes - int
#define ADDR_THROTTLE_INTERVAL 380   // 4 bytes - int (microseconds)
#define ADDR_THROTTLE_THRESHOLD 384  // 4 bytes - int

#define ADDR_MOTOR_FREQUENCY 388  // 4 bytes - int untuk frekuensi motor
int motorFrequency[10] = { 6000, 6000, 6000, 6000, 6000, 6000, 6000, 6000, 6000, 6000 };  // Default 6000 Hz untuk semua
const int MIN_MOTOR_FREQ = 1000;
const int MAX_MOTOR_FREQ = 40000;
const int MOTOR_FREQ_STEP = 500;
// Motor frequency menu state
int selectedMotorPin = 0;  // 0-9 untuk M1A-M5B
// Motor pin names untuk display
const char* motorPinNames[10] = {
  "M1A", "M1B", "M2A", "M2B", "M3A", 
  "M3B", "M4A", "M4B", "M5A", "M5B"
};

// Throttle parameters
bool throttleEnabled = false;           // Throttle aktif/nonaktif
int throttlePwmStep = 50;               // PWM increment per tick
int throttleIntervalUs = 20000;         // Timer interval (20ms)
int throttleActivationThreshold = 100;  // Throttle aktif jika PWM > threshold

// Hardware timer untuk throttle
hw_timer_t *throttleTimer = NULL;
volatile SemaphoreHandle_t throttleTimerSemaphore;

// Throttle state variables - PWM based
volatile int currentPwmMotor[4] = { 0, 0, 0, 0 };  // Current PWM motor 1-4
volatile int targetPwmMotor[4] = { 0, 0, 0, 0 };   // Target PWM dari kinematik

// Menu throttle variables
int throttleMenuSelected = 0;  // 0=PWM Step, 1=Interval, 2=Threshold, 3=Enable/Disable

// ✅ UBAH:  Position control arrays untuk 5 mode
long positionTargets[5][3] = { { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 } };     // [mode][target]
uint8_t positionButtons[5][3] = { { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 } };  // [mode][target]

// ✅ UBAH: Position control states untuk 5 mode
bool positionButtonStates[5][3] = { { false, false, false }, { false, false, false }, { false, false, false }, { false, false, false }, { false, false, false } };
unsigned long positionLastTrigger[5][3] = { { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 } };

int currentPositionMode = 0;  // 0-4 untuk mode 1-5
bool modeChangeDebounce = false;
unsigned long lastModeChange = 0;

//  Encoder variables
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
volatile long currentPosition = 0;
volatile int lastEncoderStateA = 0;
long targetPosition = 0;
int encoderMotorSpeed = 1023;  // Kecepatan motor encoder (0-255)

unsigned long lastModeChangeTime = 0;

bool manualPositionMode = false;     // Mode untuk set target manual
bool positionControlActive = false;  // Apakah position control sedang aktif
bool isRestarting = false;
// PARAMETER MOTOR


// ---- OLED SETUP ----
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3C
#define WHITE 1
#define BLACK 0


// ---- EEPROM ADDRESSES ----
#define ADDR_SERVO_OPEN 16
#define ADDR_SERVO_CLOSE 32
#define ADDR_SERVO_OPEN2 48
#define ADDR_LAMBDA 64
#define ADDR_LENGTH_ALPHA 68
#define ADDR_BUTTON_MAPPING 72

// ---- TIMER SETUP ----
hw_timer_t *servoTimer = NULL;
volatile SemaphoreHandle_t servoTimerSemaphore;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

hw_timer_t *timer = NULL;
volatile SemaphoreHandle_t timerSemaphore;

volatile int TIMEOUT_SECONDS = 20; // SET TIMEOUT (dalam detik)
volatile int TIMEOUT_AFTER_MODE_CHANGE = 5;  
volatile int limitTimeOut = TIMEOUT_SECONDS * 10;
volatile int countTimeOutOled = 0;
volatile int oledTimeOut = false;
volatile int remainingSeconds = TIMEOUT_SECONDS; 



//pinmotor
const int pinMotor[] = { M1A, M1B, M2A, M2B, M3A, M3B, M4A, M4B, M5A, M5B };

// Struct untuk button mapping servo dengan 2 button per servo
struct ServoButtonMapping {
  uint8_t buttonType1;
  uint8_t buttonType2;
  bool state1;
  bool state2;
  bool lastButtonState1;
  bool lastButtonState2;
  unsigned long lastToggleTime1;
  unsigned long lastToggleTime2;
};
ServoButtonMapping servoButtonMap[2];

// Mode OLED - ✅ HAPUS motor timer modes
enum OledMode {
  OLED_INFO,
  OLED_INFO_PWM,
  OLED_MENU_SELECTOR,
  OLED_MENU_SETTING_SERVO,
  OLED_MENU_SETTING_LAMBDA_LENGTHALPHA,
  OLED_MENU_BUTTON_MAPPING,
  OLED_MENU_POSITION_CONTROL,  // Menu position control
  OLED_MENU_THROTTLE_SETTING,
  OLED_MENU_MOTOR_FREQUENCY
};

// ============ MENU SELECTOR VARIABLES ============
int selectedMenuIcon = 0;  // 0-7 untuk 8 menu items

// Menu mapping:  icon index -> OledMode
const OledMode menuMapping[8] = {
  OLED_MENU_SETTING_SERVO,           // 0 - Gear icon
  OLED_MENU_BUTTON_MAPPING,          // 1 - Hand pointer
  OLED_MENU_MOTOR_FREQUENCY,         // 2 - Tools
  OLED_INFO_PWM,                     // 3 - Home (PWM Info)
  OLED_MENU_POSITION_CONTROL,        // 4 - Options
  OLED_MENU_THROTTLE_SETTING,        // 5 - Contacts
  OLED_MENU_SETTING_LAMBDA_LENGTHALPHA,  // 6 - Crosshairs
  OLED_INFO                          // 7 - Info sign (back to info)
};

// Menu names
const char* menuNames[8] = {
  "SERVO SETTING",      // 0
  "BUTTON MAPPING",     // 1
  "MOTOR FREQUENCY",    // 2
  "PWM INFO",           // 3
  "LIFT LEVELING",   // 4
  "THROTTLE SETTING",   // 5
  "SETTING MOTOR",  // 6
  "BACK TO INFO"        // 7
};

// ✅ UBAH: Position menu states untuk navigasi yang lebih mudah
enum PositionMenuState {
  MENU_POSITION_MAIN,         // Menu utama position control
  MENU_POSITION_MODE_SELECT,  //   Pilih mode 1/2/3/4/5
  MENU_POSITION_TARGET_LIST,  // Pilih target 1/2/3 dari mode yang dipilih
  MENU_POSITION_SET_TARGET,   // Set nilai target
  MENU_POSITION_SET_BUTTON    // Set button trigger
};
PositionMenuState positionMenuState = MENU_POSITION_MAIN;

// Position control menu variables
int selectedPositionTarget = 0;  // 0-2 untuk target 1-3
int selectedPositionMode = 0;
bool waitingForPositionButton = false;
OledMode oledMode = OLED_INFO;

enum ServoMenuState {
  MENU_SERVO_LIST,
  MENU_SERVO_OCC
};
ServoMenuState servoMenuState = MENU_SERVO_LIST;

int lambdaMenuSelected = 0;
int selectedServoForMapping = 0;
int selectedButtonForMapping = 0;
bool waitingForButtonPress = false;

// Data servo dan parameter
int servoOpen[4] = { 90, 90 };
int servoOpen2[4] = { 45, 45 };
int servoClose[4] = { 0, 0};
int selectedSetting = 0;
int editServoIndex = 0;
int editOCCSelected = 0;

float lambda = 1.0f;
const float minLambda = 0.1f, maxLambda = 5.683f, stepLambda = 0.1f;

float LengthAlpha = 0.2f;
const float minLengthAlpha = 0.1f, maxLengthAlpha = 1.0f, stepLengthAlpha = 0.01f;

int m1, m2, m3, m4;
int lx, ly, rx, l2Value, r2Value;

#define d2r(x) x *(PI / 180)

bool isConnected = false;
bool lastCross = false, lastCircle = false, lastSquare = false, lastTriangle = false;
bool lastL1 = false, lastR1 = false, lastL2 = false, lastR2 = false;
bool lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
bool lastSelect = false, lastStart = false, lastPs = false, lastL3 = false;

Adafruit_SH1106G display = Adafruit_SH1106G(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

unsigned long lastButtonPress = 0;
const unsigned long BUTTON_DEBOUNCE = 150;
const unsigned long AUTO_REPEAT_DELAY = 100;
const unsigned long SERVO_DEBOUNCE = 150;

// ============ ENCODER FUNCTIONS ============

void ARDUINO_ISR_ATTR encoder_ISR() {
  portENTER_CRITICAL_ISR(&encoderMux);
  int currentStateA = digitalRead(encA_M1);
  int currentStateB = digitalRead(encB_M1);

  if (currentStateA != lastEncoderStateA) {
    if (currentStateA == HIGH) {
      if (currentStateB == LOW) {
        currentPosition++;
      } else {
        currentPosition--;
      }
    }
  }
  lastEncoderStateA = currentStateA;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

// void ARDUINO_ISR_ATTR onTimer() {
//   portENTER_CRITICAL_ISR(&timerMux);

//   if (oledMode == OLED_INFO && countTimeOutOled < limitTimeOut) {
//     if (++countTimeOutOled == limitTimeOut) {
//       oledTimeOut = true;
//     }
//   }

//   portEXIT_CRITICAL_ISR(&timerMux);
//   xSemaphoreGiveFromISR(timerSemaphore, NULL);
// }

void ARDUINO_ISR_ATTR onTimer() {
  portENTER_CRITICAL_ISR(&timerMux);

  // ✅ FIX: Hanya increment jika belum timeout dan di OLED_INFO
  if (oledMode == OLED_INFO && ! oledTimeOut) {
    if (countTimeOutOled < limitTimeOut) {
      countTimeOutOled++;
      
      // Update countdown setiap 10 ticks (1 detik)
      if (countTimeOutOled % 10 == 0) {
        remainingSeconds = (limitTimeOut - countTimeOutOled) / 10;
        if (remainingSeconds < 0) remainingSeconds = 0;
      }
    }
    
    // ✅ FIX: Check timeout DI LUAR kondisi < limitTimeOut
    if (countTimeOutOled >= limitTimeOut) {
      oledTimeOut = true;
      remainingSeconds = 0;
    }
  }

  portEXIT_CRITICAL_ISR(&timerMux);
  xSemaphoreGiveFromISR(timerSemaphore, NULL);
}

// ============ THROTTLE TIMER ISR ============
void ARDUINO_ISR_ATTR onThrottleTimer() {
  xSemaphoreGiveFromISR(throttleTimerSemaphore, NULL);
}

void setupThrottleTimer() {
  throttleTimerSemaphore = xSemaphoreCreateBinary();
  throttleTimer = timerBegin(1000000);  // 1MHz
  timerAttachInterrupt(throttleTimer, &onThrottleTimer);
  timerAlarm(throttleTimer, throttleIntervalUs, true, 0);
  Serial.println("Throttle Timer initialized");
}

// ============ MOTOR FREQUENCY FUNCTIONS ============
void updateMotorFrequency(int motorIndex, int newFreq) {
  if (motorIndex < 0 || motorIndex >= 10) return;
  
  motorFrequency[motorIndex] = constrain(newFreq, MIN_MOTOR_FREQ, MAX_MOTOR_FREQ);
  
  Serial.printf("🔧 Updating %s frequency to %d Hz\n", motorPinNames[motorIndex], motorFrequency[motorIndex]);
  
  // Update frekuensi untuk pin yang dipilih
  double actualFreq = ledcChangeFrequency(pinMotor[motorIndex], motorFrequency[motorIndex], RESOLUTION_MOTOR);
  
  Serial.printf("   %s actual frequency: %. 2f Hz\n", motorPinNames[motorIndex], actualFreq);
  ledcWrite(pinMotor[motorIndex], 0);  // Reset PWM
  
  Serial.println("✅ Motor frequency updated!");
}
void updateAllMotorFrequencies() {
  Serial.println("🔧 Updating all motor frequencies...");
  
  for (int i = 0; i < 10; i++) {
    double actualFreq = ledcChangeFrequency(pinMotor[i], motorFrequency[i], RESOLUTION_MOTOR);
    Serial.printf("   %s: %d Hz (actual: %.2f Hz)\n", motorPinNames[i], motorFrequency[i], actualFreq);
    ledcWrite(pinMotor[i], 0);
  }
  
  Serial.println("✅ All motor frequencies updated!");
}


void saveMotorFrequencies() {
  Serial.println("💾 Saving motor frequencies.. .");
  
  for (int i = 0; i < 10; i++) {
    int addr = ADDR_MOTOR_FREQUENCY + (i * sizeof(int));
    EEPROM.put(addr, motorFrequency[i]);
    Serial.printf("   %s: %d Hz\n", motorPinNames[i], motorFrequency[i]);
  }
  
  EEPROM.commit();
  Serial.println("✅ Motor frequencies saved!");
}


void loadMotorFrequencies() {
  Serial.println("📖 Loading motor frequencies...");
  
  for (int i = 0; i < 10; i++) {
    int addr = ADDR_MOTOR_FREQUENCY + (i * sizeof(int));
    EEPROM.get(addr, motorFrequency[i]);
    
    // Validasi
    if (motorFrequency[i] < MIN_MOTOR_FREQ || motorFrequency[i] > MAX_MOTOR_FREQ) {
      motorFrequency[i] = 6000;  // Default
      Serial.printf("   %s: Invalid, using default 6000 Hz\n", motorPinNames[i]);
    } else {
      Serial.printf("   %s: %d Hz\n", motorPinNames[i], motorFrequency[i]);
    }
  }
  
  Serial.println("✅ Motor frequencies loaded!");
}



void loadPositionData() {
  Serial.println("📖 Loading position data from EEPROM...");

  for (int mode = 0; mode < 5; mode++) {
    for (int i = 0; i < 3; i++) {
      int targetAddr = ADDR_POSITION_TARGETS_MODE1 + (mode * 12) + (i * sizeof(long));
      int buttonAddr = ADDR_POSITION_BUTTONS_MODE1 + (mode * 3) + i;

      EEPROM.get(targetAddr, positionTargets[mode][i]);
      EEPROM.get(buttonAddr, positionButtons[mode][i]);

      Serial.printf("Mode %d Target %d: %ld, Button:   %s\n",
                    mode + 1, i + 1, positionTargets[mode][i],
                    getButtonName(positionButtons[mode][i]).c_str());
    }
  }
}

void savePositionData() {
  Serial.println("💾 Saving position data to EEPROM...");

  for (int mode = 0; mode < 5; mode++) {
    for (int i = 0; i < 3; i++) {
      int targetAddr = ADDR_POSITION_TARGETS_MODE1 + (mode * 12) + (i * sizeof(long));
      int buttonAddr = ADDR_POSITION_BUTTONS_MODE1 + (mode * 3) + i;

      EEPROM.put(targetAddr, positionTargets[mode][i]);
      EEPROM.put(buttonAddr, positionButtons[mode][i]);
    }
  }

  EEPROM.commit();
  Serial.println("✅ Position data saved!");
}

void setupEncoder() {
  pinMode(encA_M1, INPUT_PULLUP);
  pinMode(encB_M1, INPUT_PULLUP);

  lastEncoderStateA = digitalRead(encA_M1);
  attachInterrupt(digitalPinToInterrupt(encA_M1), encoder_ISR, CHANGE);

  Serial.println("Encoder initialized");
}

void kontrolMotorWithEncoder(int pwm) {
  pwm = constrain(pwm, -1023, 1023);

  static int lastPwm = 0;
  if (pwm != lastPwm) {
    Serial.printf("🔧 Motor PWM:  %d (M5A=%d, M5B=%d)\n",
                  pwm,
                  (pwm > 0) ? pwm : 0,
                  (pwm < 0) ? abs(pwm) : 0);
    lastPwm = pwm;
  }

  if (pwm > 0) {
    ledcWrite(M5A, pwm);
    ledcWrite(M5B, 0);
  } else if (pwm < 0) {
    ledcWrite(M5A, 0);
    ledcWrite(M5B, abs(pwm));
  } else {
    ledcWrite(M5A, 0);
    ledcWrite(M5B, 0);
  }
}

void moveToPosition(long target) {
  targetPosition = target;
  positionControlActive = true;
  Serial.printf("Moving to position: %ld\n", target);
}

void resetEncoderPosition() {
  portENTER_CRITICAL(&encoderMux);
  currentPosition = 0;
  portEXIT_CRITICAL(&encoderMux);
  targetPosition = 0;
  positionControlActive = false;
  kontrolMotorWithEncoder(0);
  Serial.println("Encoder position reset to 0");
}

long getCurrentPosition() {
  long pos;
  portENTER_CRITICAL(&encoderMux);
  pos = currentPosition;
  portEXIT_CRITICAL(&encoderMux);
  return pos;
}

void updatePositionControl() {
  if (!positionControlActive) return;

  static unsigned long positionStartTime = 0;
  if (positionStartTime == 0) {
    positionStartTime = millis();
  }

  if (millis() - positionStartTime > 10000) {
    Serial.println("⚠️ Position control TIMEOUT - stopping motor");
    kontrolMotorWithEncoder(0);
    positionControlActive = false;
    positionStartTime = 0;
    return;
  }

  long currentPos = getCurrentPosition();
  long error = targetPosition - currentPos;

  static unsigned long lastLog = 0;
  if (millis() - lastLog >= 1000) {
    Serial.printf("🎯 Pos:%ld->%ld Err:%ld\n", currentPos, targetPosition, error);
    lastLog = millis();
  }

  if (abs(error) > 10) {
    const int FIXED_PWM = 1023;

    if (error > 0) {
      kontrolMotorWithEncoder(FIXED_PWM);
    } else {
      kontrolMotorWithEncoder(-FIXED_PWM);
    }
  } else {
    kontrolMotorWithEncoder(0);
    positionControlActive = false;
    positionStartTime = 0;
    Serial.printf(" Posisi:   %ld\n", currentPos);
  }
}

void handlePositionControlTriggers() {
  if (!Ps3.isConnected()) return;

  if (oledMode != OLED_INFO && oledMode != OLED_INFO_PWM) {
    return;
  }

  unsigned long now = millis();

  if (Ps3.data.button.start && !lastStart) {
    if (now - lastButtonPress >= 50) {
      resetEncoderPosition();
      lastButtonPress = now;

      if (oledMode == OLED_INFO) drawInfo();
      else if (oledMode == OLED_INFO_PWM) drawPwmMotor();
    }
  }
  lastStart = Ps3.data.button.start;

  for (int i = 0; i < 3; i++) {
    if (positionButtons[currentPositionMode][i] != 0) {
      bool currentState = getButtonState(positionButtons[currentPositionMode][i]);

      if (currentState && !positionButtonStates[currentPositionMode][i]) {
        if (now - positionLastTrigger[currentPositionMode][i] >= 50) {
          Serial.printf("🚀 Mode %d Target %d:   %ld\n",
                        currentPositionMode + 1, i + 1, positionTargets[currentPositionMode][i]);
          moveToPosition(positionTargets[currentPositionMode][i]);
          positionLastTrigger[currentPositionMode][i] = now;

          if (oledMode == OLED_INFO) drawInfo();
          else if (oledMode == OLED_INFO_PWM) drawPwmMotor();
        }
      }
      positionButtonStates[currentPositionMode][i] = currentState;
    }
  }
}

void drawPositionTargetMenu() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);

  if (positionMenuState == MENU_POSITION_MODE_SELECT) {
    display.setCursor(23, 1);
    display.println("SET LEVEL LIFT");

    display.drawLine(0, 9, 127, 10, 1);


    for (int i = 0; i < 5; i++) {
      int yPos = 12 + i * 10;

      if (selectedPositionMode == i) {
        display.fillRect(5, yPos, 118, 9, WHITE);
        display.setTextColor(BLACK, WHITE);
      } else {
        display.setTextColor(WHITE);
      }

      display.setCursor(7, yPos + 1);
      display.printf("MODE %d", i + 1);

      int setCount = 0;
      for (int j = 0; j < 3; j++) {
        if (positionButtons[i][j] != 0) setCount++;
      }
      display.printf(" (%d/3)", setCount);
      display.setTextColor(WHITE);
    }

  } else if (positionMenuState == MENU_POSITION_TARGET_LIST) {
    display.setCursor(0, 0);
    display.printf("MODE %d Targets:", selectedPositionMode + 1);

    for (int i = 0; i < 3; i++) {
      int yPos = 18 + i * 14;

      if (selectedPositionTarget == i) {
        display.fillRect(2, yPos, 124, 12, WHITE);
        display.setTextColor(BLACK, WHITE);
      } else {
        display.setTextColor(WHITE);
      }

      display.setCursor(4, yPos + 2);
      display.print("TARGET");
      display.print(i + 1);
      display.print(":");

      long target = positionTargets[selectedPositionMode][i];
      uint8_t btn = positionButtons[selectedPositionMode][i];

      display.printf("%ld ", target);
      display.print(getButtonName(btn));
      display.setTextColor(WHITE);
    }

  } else if (positionMenuState == MENU_POSITION_SET_TARGET) {
    display.setCursor(0, 0);
    display.printf("SET MODE %d TARGET %d:", selectedPositionMode + 1, selectedPositionTarget + 1);

    display.setCursor(0, 15);
    display.println("Gerakkan Motor Manual");
    display.setCursor(0, 25);
    display.println("Kemudian tekan CROSS");

    long currentPos = getCurrentPosition();
    display.setTextSize(2);
    display.setCursor(10, 40);
    display.printf("%ld", currentPos);

    display.setTextSize(1);

  } else if (positionMenuState == MENU_POSITION_SET_BUTTON) {
    if (waitingForPositionButton) {
      display.clearDisplay();
      display.drawBitmap(10, 16, _PRESSBUTTON, 111, 32, 1);
    } else {
      display.setCursor(0, 0);
      display.clearDisplay();
      display.printf("M%d T%d - Button:", selectedPositionMode + 1, selectedPositionTarget + 1);

      display.setTextSize(2);
      display.setCursor(35, 29);
      uint8_t btn = positionButtons[selectedPositionMode][selectedPositionTarget];
      display.print(getButtonName(btn));
    }
  }

  display.display();
}

// ✅ HAPUS pengecekan motor timer dari fungsi ini
bool isButtonAlreadyAssigned(uint8_t buttonType, bool isForPosition = false) {
  // ✅ UBAH dari:  for (int i = 0; i < 4; i++)
  // Check servo mappings (2 servo only)
  for (int i = 0; i < 2; i++) {
    if (servoButtonMap[i].buttonType1 == buttonType || servoButtonMap[i].buttonType2 == buttonType) {
      return true;
    }
  }

  if (isForPosition) {
    return false;
  }

  for (int mode = 0; mode < 5; mode++) {
    for (int i = 0; i < 3; i++) {
      if (positionButtons[mode][i] == buttonType) {
        return true;
      }
    }
  }

  return false;
}

void handlePositionTargetMenuNavigation() {
  static unsigned long lastInput = 0;
  static unsigned long lastDisplayUpdate = 0;
  unsigned long now = millis();

  if (positionMenuState == MENU_POSITION_MODE_SELECT) {
    static bool lastUpNav = false;
    static bool lastDownNav = false;
    bool upPressed = Ps3.data.button.up && !lastUpNav;
    bool downPressed = Ps3.data.button.down && !lastDownNav;
    lastUpNav = Ps3.data.button.up;
    lastDownNav = Ps3.data.button.down;

    bool crossPressed = Ps3.data.button.cross && !lastCross;
    bool circlePressed = Ps3.data.button.circle && !lastCircle;

    lastCross = Ps3.data.button.cross;
    lastCircle = Ps3.data.button.circle;

    if (upPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      selectedPositionMode = (selectedPositionMode - 1 + 5) % 5;
      drawPositionTargetMenu();
      lastInput = now;
    } else if (downPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      selectedPositionMode = (selectedPositionMode + 1) % 5;
      drawPositionTargetMenu();
      lastInput = now;
    } else if (crossPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      positionMenuState = MENU_POSITION_TARGET_LIST;
      selectedPositionTarget = 0;
      drawPositionTargetMenu();
      lastInput = now;
    } else if (circlePressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      oledMode = OLED_MENU_SELECTOR;
      stopMotor();
      drawMenuSelector();
      lastInput = now;
    }

  } else if (positionMenuState == MENU_POSITION_TARGET_LIST) {
    static bool lastUpNav = false;
    static bool lastDownNav = false;
    bool upPressed = Ps3.data.button.up && !lastUpNav;
    bool downPressed = Ps3.data.button.down && !lastDownNav;
    lastUpNav = Ps3.data.button.up;
    lastDownNav = Ps3.data.button.down;

    bool crossPressed = Ps3.data.button.cross && !lastCross;
    bool circlePressed = Ps3.data.button.circle && !lastCircle;

    lastCross = Ps3.data.button.cross;
    lastCircle = Ps3.data.button.circle;

    if (upPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      selectedPositionTarget = (selectedPositionTarget - 1 + 3) % 3;
      drawPositionTargetMenu();
      lastInput = now;
    } else if (downPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      selectedPositionTarget = (selectedPositionTarget + 1) % 3;
      drawPositionTargetMenu();
      lastInput = now;
    } else if (crossPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      positionMenuState = MENU_POSITION_SET_TARGET;
      manualPositionMode = true;
      drawPositionTargetMenu();
      lastInput = now;
      lastDisplayUpdate = now;
    } else if (circlePressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      positionMenuState = MENU_POSITION_MODE_SELECT;
      drawPositionTargetMenu();
      lastInput = now;
    }

  } else if (positionMenuState == MENU_POSITION_SET_TARGET) {
    bool crossPressed = Ps3.data.button.cross && !lastCross;
    bool circlePressed = Ps3.data.button.circle && !lastCircle;

    lastCross = Ps3.data.button.cross;
    lastCircle = Ps3.data.button.circle;

    if (crossPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      long currentPos = getCurrentPosition();
      positionTargets[selectedPositionMode][selectedPositionTarget] = currentPos;

      display.clearDisplay();
      display.drawBitmap(48, 8, _saved, 32, 49, 1);
      display.display();
      delay(800);

      Serial.printf("✅ Saved Mode %d Target %d:   %ld\n",
                    selectedPositionMode + 1, selectedPositionTarget + 1, currentPos);

      manualPositionMode = false;
      positionMenuState = MENU_POSITION_SET_BUTTON;
      waitingForPositionButton = false;
      drawPositionTargetMenu();
      lastInput = now;
    } else if (circlePressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      manualPositionMode = false;
      positionMenuState = MENU_POSITION_TARGET_LIST;
      drawPositionTargetMenu();
      lastInput = now;
    }

    if (now - lastDisplayUpdate >= 200) {
      drawPositionTargetMenu();
      lastDisplayUpdate = now;
    }

  } else if (positionMenuState == MENU_POSITION_SET_BUTTON) {
    if (waitingForPositionButton) {
      uint8_t detectedButton = 0;

      if (Ps3.data.button.l1 && !lastL1) detectedButton = 5;
      else if (Ps3.data.button.r1 && !lastR1) detectedButton = 6;
      else if (Ps3.data.button.cross && !lastCross) detectedButton = 1;
      else if (Ps3.data.button.circle && !lastCircle) detectedButton = 2;
      else if (Ps3.data.button.square && !lastSquare) detectedButton = 3;
      else if (Ps3.data.button.triangle && !lastTriangle) detectedButton = 4;
      else if (Ps3.data.button.r3 && !lastL3) detectedButton = 13;

      lastL1 = Ps3.data.button.l1;
      lastR1 = Ps3.data.button.r1;
      lastCross = Ps3.data.button.cross;
      lastCircle = Ps3.data.button.circle;
      lastSquare = Ps3.data.button.square;
      lastTriangle = Ps3.data.button.triangle;
      lastL3 = Ps3.data.button.r3;

      if (detectedButton > 0) {
        bool alreadyUsed = isButtonAlreadyAssigned(detectedButton, true);

        if (alreadyUsed) {
          display.clearDisplay();
          display.drawBitmap(20, 6, _assigned, 89, 52, 1);
          display.display();
          delay(800);
          Serial.printf("⚠️ Button %s already assigned to servo!\n", getButtonName(detectedButton).c_str());
        } else {
          positionButtons[selectedPositionMode][selectedPositionTarget] = detectedButton;

          display.clearDisplay();
          display.drawBitmap(46, -2, _SUCCESS, 36, 48, 1);
          display.setTextSize(1);
          display.setCursor(50, 46);
          display.print(getButtonName(detectedButton));
          display.display();
          delay(500);

          Serial.printf("✅ Assigned button %s to Mode %d Target %d (reuse allowed)\n",
                        getButtonName(detectedButton).c_str(),
                        selectedPositionMode + 1, selectedPositionTarget + 1);
        }

        waitingForPositionButton = false;
        drawPositionTargetMenu();
        delay(300);
      }

    } else {
      bool crossPressed = Ps3.data.button.cross && !lastCross;
      bool trianglePressed = Ps3.data.button.triangle && !lastTriangle;
      bool circlePressed = Ps3.data.button.circle && !lastCircle;

      lastCross = Ps3.data.button.cross;
      lastTriangle = Ps3.data.button.triangle;
      lastCircle = Ps3.data.button.circle;

      if (crossPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
        waitingForPositionButton = true;
        drawPositionTargetMenu();
        lastInput = now;
        delay(300);
      } else if (trianglePressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
        positionButtons[selectedPositionMode][selectedPositionTarget] = 0;

        display.clearDisplay();
        display.drawBitmap(23, 9, _cleared, 83, 47, 1);
        display.display();
        delay(800);

        drawPositionTargetMenu();
        lastInput = now;
      } else if (circlePressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
        savePositionData();

        display.clearDisplay();
        display.drawBitmap(48, 8, _saved, 32, 49, 1);
        display.display();
        delay(500);

        positionMenuState = MENU_POSITION_TARGET_LIST;
        drawPositionTargetMenu();
        lastInput = now;
      }
    }
  }
}

// ============ TIMER ISR ============
void ARDUINO_ISR_ATTR onServoTimer() {
  xSemaphoreGiveFromISR(servoTimerSemaphore, NULL);
}

void servoSetup() {
  ledcAttachChannel(SERVO1_PIN, SERVO_FREQ, SERVO_RESOLUTION, CH_SERVO1);
  ledcAttachChannel(SERVO2_PIN, SERVO_FREQ, SERVO_RESOLUTION, CH_SERVO2);
  Serial.println("ESP32 LEDC Servo initialized (2 servos)");
}
void setServoAngle(uint8_t servoIndex, int angle) {
  // Batasi sudut 0-180
  angle = constrain(angle, 0, 180);
  
  // Konversi sudut ke duty cycle (205-410 untuk resolusi 12-bit @ 50Hz)
  int duty = map(angle, 0, 180, DUTY_MIN_ANGLE, DUTY_MAX_ANGLE);
  
  // Tulis ke channel yang sesuai
  if (servoIndex == 0) {
    ledcWrite(SERVO1_PIN, duty);
  } else if (servoIndex == 1) {
    ledcWrite(SERVO2_PIN, duty);
  }
}


String getButtonName(uint8_t buttonType) {
  switch (buttonType) {
    case 1: return "CROSS";
    case 2: return "CIRCLE";
    case 3: return "SQUARE";
    case 4: return "TRIANGLE";
    case 5: return "L1";
    case 6: return "R1";
    case 7: return "L2";
    case 8: return "R2";
    case 9: return "UP";
    case 10: return "DOWN";
    case 11: return "LEFT";
    case 12: return "RIGHT";
    case 13: return "L3";
    default: return "NONE";
  }
}

bool getButtonState(uint8_t buttonType) {
  switch (buttonType) {
    case 1: return Ps3.data.button.cross;
    case 2: return Ps3.data.button.circle;
    case 3: return Ps3.data.button.square;
    case 4: return Ps3.data.button.triangle;
    case 5: return Ps3.data.button.l1;
    case 6: return Ps3.data.button.r1;
    case 7: return (Ps3.data.analog.button.l2 > 200);
    case 8: return (Ps3.data.analog.button.r2 > 200);
    case 9: return Ps3.data.button.up;
    case 10: return Ps3.data.button.down;
    case 11: return Ps3.data.button.left;
    case 12: return Ps3.data.button.right;
    case 13: return Ps3.data.button.r3;
    default: return false;
  }
}

void handleServoToggle() {
  if (! Ps3.isConnected() || (oledMode != OLED_INFO && oledMode != OLED_INFO_PWM) && oledMode != OLED_MENU_SETTING_SERVO && oledMode == OLED_MENU_SELECTOR) {
    return;
  }

  unsigned long now = millis();

  // ========== SERVO 1 - LOGIKA KHUSUS ==========
  if (servoButtonMap[0].buttonType1 != 0) {
    bool currentButtonState = false;
    
    if (servoButtonMap[0].buttonType1 == 7) {
      currentButtonState = (Ps3.data.analog. button.l2 > 250);
    } else if (servoButtonMap[0].buttonType1 == 8) {
      currentButtonState = (Ps3.data.analog.button.r2 > 250);
    } else {
      currentButtonState = getButtonState(servoButtonMap[0].buttonType1);
    }

    if (currentButtonState && !servoButtonMap[0].lastButtonState1) {
      if (now - servoButtonMap[0]. lastToggleTime1 >= SERVO_DEBOUNCE) {
        if (servoButtonMap[1].state1 || servoButtonMap[1].state2) {
          servoButtonMap[0].state1 = !servoButtonMap[0]. state1;
          setServoAngle(0, servoButtonMap[0].state1 ? servoOpen[0] : servoOpen2[0]);
          servoButtonMap[0].state2 = false;
        } else {
          servoButtonMap[0].state2 = ! servoButtonMap[0].state2;
          setServoAngle(0, servoButtonMap[0].state2 ? servoOpen2[0] : servoClose[0]);
          servoButtonMap[0].state1 = false;
        }
        servoButtonMap[0].lastToggleTime1 = now;
      }
    }
    servoButtonMap[0].lastButtonState1 = currentButtonState;
  }

  if (servoButtonMap[0]. buttonType2 != 0) {
    bool currentButtonState2 = false;
    
    if (servoButtonMap[0].buttonType2 == 7) {
      currentButtonState2 = (Ps3.data.analog.button.l2 > 250);
    } else if (servoButtonMap[0].buttonType2 == 8) {
      currentButtonState2 = (Ps3.data.analog.button.r2 > 250);
    } else {
      currentButtonState2 = getButtonState(servoButtonMap[0].buttonType2);
    }

    if (currentButtonState2 && !servoButtonMap[0].lastButtonState2) {
      if (now - servoButtonMap[0].lastToggleTime2 >= SERVO_DEBOUNCE) {
        servoButtonMap[0].state2 = !servoButtonMap[0].state2;
        setServoAngle(0, servoButtonMap[0].state2 ? servoOpen2[0] : servoClose[0]);
        servoButtonMap[0].lastToggleTime2 = now;
        servoButtonMap[0].state1 = false;
      }
    }
    servoButtonMap[0].lastButtonState2 = currentButtonState2;
  }

  // ========== SERVO 2 - LOGIKA DENGAN AUTO TRIGGER SERVO 1 ==========
  if (servoButtonMap[1].buttonType1 != 0) {
    bool currentButtonState1 = false;

    if (servoButtonMap[1].buttonType1 == 7) {
      currentButtonState1 = (Ps3.data.analog.button.l2 > 250);
    } else if (servoButtonMap[1].buttonType1 == 8) {
      currentButtonState1 = (Ps3.data.analog.button.r2 > 250);
    } else {
      currentButtonState1 = getButtonState(servoButtonMap[1].buttonType1);
    }

    if (currentButtonState1 && !servoButtonMap[1].lastButtonState1) {
      if (now - servoButtonMap[1].lastToggleTime1 >= SERVO_DEBOUNCE) {
        bool wasOpen = servoButtonMap[1].state1;
        servoButtonMap[1].state1 = !servoButtonMap[1].state1;

        if (servoButtonMap[1].state1) {
          setServoAngle(1, servoOpen[1]);
          if (! wasOpen) {
            setServoAngle(0, servoOpen2[0]);
            servoButtonMap[0].state2 = false;
            servoButtonMap[0].state1 = false;
          }
        } else {
          setServoAngle(1, servoClose[1]);
          if (wasOpen) {
            setServoAngle(0, servoClose[0]);
            servoButtonMap[0].state1 = false;
            servoButtonMap[0].state2 = false;
          }
        }
        servoButtonMap[1].lastToggleTime1 = now;
        servoButtonMap[1].state2 = false;
      }
    }
    servoButtonMap[1].lastButtonState1 = currentButtonState1;
  }

  if (servoButtonMap[1].buttonType2 != 0) {
    bool currentButtonState2 = false;

    if (servoButtonMap[1].buttonType2 == 7) {
      currentButtonState2 = (Ps3.data.analog.button.l2 > 250);
    } else if (servoButtonMap[1].buttonType2 == 8) {
      currentButtonState2 = (Ps3.data.analog.button.r2 > 250);
    } else {
      currentButtonState2 = getButtonState(servoButtonMap[1].buttonType2);
    }

    if (currentButtonState2 && ! servoButtonMap[1].lastButtonState2) {
      if (now - servoButtonMap[1].lastToggleTime2 >= SERVO_DEBOUNCE) {
        bool wasOpen = servoButtonMap[1].state2;
        servoButtonMap[1].state2 = !servoButtonMap[1].state2;

        if (servoButtonMap[1]. state2) {
          setServoAngle(1, servoOpen2[1]);
          if (!wasOpen) {
            setServoAngle(0, servoOpen2[0]);
            servoButtonMap[0].state2 = false;
            servoButtonMap[0].state1 = false;
          }
        } else {
          setServoAngle(1, servoClose[1]);
          if (wasOpen) {
            setServoAngle(0, servoClose[0]);
            servoButtonMap[0].state1 = false;
            servoButtonMap[0].state2 = false;
          }
        }
        servoButtonMap[1]. lastToggleTime2 = now;
        servoButtonMap[1].state1 = false;
      }
    }
    servoButtonMap[1].lastButtonState2 = currentButtonState2;
  }
  
}

void onConnect() {
  Serial.println("Ps3 Controller Connected!");
  isConnected = true;
  if (oledMode == OLED_INFO) {
    drawInfo();
  }
}

void onDisconnect() {
  Serial.println("Ps3 Controller Disconnected!");
  isConnected = false;
  stopMotor();
  kontrolMotorWithEncoder(0);
  positionControlActive = false;
}

void processGamepad() {
  if (!Ps3.isConnected()) return;


  if (Ps3.data.button.ps && !lastPs) {
    isRestarting = true;  // ✅ Set flag untuk stop semua update display
    
    // ✅ Stop semua timer agar tidak ada interrupt
    timerStop(timer);
    if (servoTimer) timerStop(servoTimer);
    if (throttleTimer) timerStop(throttleTimer);
    
    // ✅ Pastikan display ON dan tampilkan bitmap
    display.oled_command(SH110X_DISPLAYON);
    display.clearDisplay();
    display.drawBitmap(44, 10, _restart_, 41, 44, 1);
    display.display();
    delay(700);
    ESP.restart();
  }
  lastPs = Ps3.data.button.ps;

  lx = Ps3.data.analog.stick.lx;
  ly = Ps3.data.analog.stick.ly;
  rx = Ps3.data.analog.stick.rx;
  l2Value = Ps3.data.analog.button.l2;
  r2Value = Ps3.data.analog.button.r2;

  ly = (ly * 250) / 128;
  lx = (lx * 250) / 128;
  rx = (rx * 250) / 128;

  ly = constrain(ly, -250, 250);
  lx = constrain(lx, -250, 250);
  rx = constrain(rx, -250, 250);

  if (abs(lx) < 25) lx = 0;
  if (abs(ly) < 25) ly = 0;
  if (abs(rx) < 25) rx = 0;

  const int THRESHOLD = 150;
  if (abs(ly) > THRESHOLD && abs(lx) < THRESHOLD) {
    lx = 0;
  } else if (abs(lx) > THRESHOLD && abs(ly) < THRESHOLD) {
    ly = 0;
  } else if (abs(ly) < 20 && abs(lx) < 20) {
    ly = 0;
    lx = 0;
  }

  // ✅ KONTROL MOTOR 5 dengan Priority System yang disederhanakan
  if (oledMode == OLED_INFO || oledMode == OLED_INFO_PWM || oledMode == OLED_MENU_POSITION_CONTROL || oledMode == OLED_MENU_SELECTOR) {

    int l2Mapped = map(l2Value, 0, 255, 0, 1023);
    int r2Mapped = map(r2Value, 0, 255, 0, 1023);

    if (l2Mapped < 100) l2Mapped = 0;
    if (r2Mapped < 100) r2Mapped = 0;

    // Priority: Position Control > Manual Control > Stop
    if (positionControlActive) {
      // Position control aktif - motor dikontrol oleh updatePositionControl()
    } else if (l2Mapped > 100 || r2Mapped > 100) {
      // Manual control
      if (l2Mapped > 100) {
        kontrolMotorWithEncoder(l2Mapped);
      } else if (r2Mapped > 100) {
        kontrolMotorWithEncoder(-r2Mapped);
      }
    } else {
      // Stop motor jika tidak ada input
      kontrolMotorWithEncoder(0);
    }

  } else {
    // Di menu setting - stop semua motor
    kontrolMotorWithEncoder(0);
  }

  // Kinematik untuk motor 1-4
  if (oledMode == OLED_INFO || oledMode == OLED_INFO_PWM) {

    kinematik(-lx, -ly, rx);
  } else {
    stopMotor();
  }

  // Serial.printf("ly:%d lx:%d rx:%d\n",ly,lx,rx);
}

void kinematik(int x, int y, int th) {
  m1 = lambda * (cos(d2r(45)) * x + sin(d2r(45)) * y + -LengthAlpha * th);
  m2 = lambda * (cos(d2r(-45)) * x + sin(d2r(-45)) * y + -LengthAlpha * th);
  m3 = lambda * (cos(d2r(-135)) * x + sin(d2r(-135)) * y + -LengthAlpha * th);
  m4 = lambda * (cos(d2r(135)) * x + sin(d2r(135)) * y + -LengthAlpha * th);

  m1 = constrain(m1, -1023, 1023);
  m2 = constrain(m2, -1023, 1023);
  m3 = constrain(m3, -1023, 1023);
  m4 = constrain(m4, -1023, 1023);

  int pwm[4] = { m1, m2, m3, m4 };
  // ✅ UBAH:  Gunakan throttle jika enabled
  if (throttleEnabled) {
    // Set sebagai target PWM untuk throttle system
    portENTER_CRITICAL(&timerMux);
    targetPwmMotor[0] = m1;
    targetPwmMotor[1] = m2;
    targetPwmMotor[2] = m3;
    targetPwmMotor[3] = m4;
    portEXIT_CRITICAL(&timerMux);
  } else {
    // Langsung apply tanpa throttle
    setPwm(pwm);
  }
}
// Helper function untuk draw bitmap dengan inverse color (untuk cursor effect)
void drawBitmapInverse(int16_t x, int16_t y, const uint8_t *bitmap, int16_t w, int16_t h) {
  int16_t byteWidth = (w + 7) / 8;
  uint8_t byte = 0;

  for (int16_t j = 0; j < h; j++) {
    for (int16_t i = 0; i < w; i++) {
      if (i & 7) {
        byte <<= 1;
      } else {
        byte = pgm_read_byte(&bitmap[j * byteWidth + i / 8]);
      }
      
      // ✅ INVERSE: Jika bit = 1 (normalnya putih), gambar hitam
      //             Jika bit = 0 (normalnya hitam), biarkan putih (sudah di-fill)
      if (byte & 0x80) {
        display.drawPixel(x + i, y + j, BLACK);
      }
      // Tidak perlu draw WHITE karena background sudah putih dari fillRect
    }
  }
}

void drawMenuSelector() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setTextWrap(false);
  
  // Title - nama menu yang dipilih
  int textWidth = strlen(menuNames[selectedMenuIcon]) * 6;
  int textX = (128 - textWidth) / 2;  // Center text
  display.setCursor(textX, 0);
  display.print(menuNames[selectedMenuIcon]);
  
  display.drawLine(0, 9, 127, 9, 1);
  
  // Icon positions [x, y]
  const int iconPositions[8][2] = {
    {7, 16},   // 0 - Top left
    {38, 16},  // 1 - Top center-left
    {66, 16},  // 2 - Top center-right
    {98, 16},  // 3 - Top right
    {8, 42},   // 4 - Bottom left
    {38, 42},  // 5 - Bottom center-left
    {67, 42},  // 6 - Bottom center-right
    {98, 42}   // 7 - Bottom right
  };
  
  // Icon data array untuk mudah akses
  const unsigned char* iconBitmaps[8] = {
    image_menu_settings_gear_bits,      // 0
    image_hand_pointer_bits,            // 1
    image_menu_tools_bits,              // 2
    image_menu_information_sign_bits,   // 3
    image_menu_options_bits,            // 4
    image_phone_contacts_bits,          // 5
    image_crosshairs_bits,              // 6
    image_menu_home_bits    // 7
  };
  
  // Icon sizes [width, height]
  const int iconSizes[8][2] = {
    {16, 16},  // 0 - gear
    {12, 16},  // 1 - hand pointer
    {14, 16},  // 2 - tools
    {15, 16},  // 3 - home
    {14, 16},  // 4 - options
    {13, 16},  // 5 - contacts
    {15, 16},  // 6 - crosshairs
    {15, 16}   // 7 - info sign
  };
  
  // ✅ Draw cursor box dengan filled background untuk selected icon
  int cursorX = iconPositions[selectedMenuIcon][0] - 5;
  int cursorY = iconPositions[selectedMenuIcon][1] - 3;
  int cursorW = 25;
  int cursorH = 23;
  
  // Fill cursor area dengan warna putih
  display.fillRect(cursorX, cursorY, cursorW, cursorH, WHITE);
  
  // Draw semua icons
  for (int i = 0; i < 8; i++) {
    int x = iconPositions[i][0];
    int y = iconPositions[i][1];
    int w = iconSizes[i][0];
    int h = iconSizes[i][1];
    
    if (i == selectedMenuIcon) {
      // ✅ Selected icon - draw dengan warna INVERSE (hitam di background putih)
      drawBitmapInverse(x, y, iconBitmaps[i], w, h);
    } else {
      // Normal icon - draw dengan warna putih
      display.drawBitmap(x, y, iconBitmaps[i], w, h, WHITE);
    }
  }
  
  display.display();
}
// ============ DRAW FUNCTIONS ============

void drawMotorFrequencyMenu() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);

  display.setCursor(20, 0);
  display.println("MOTOR FREQUENCY");
  display.drawLine(0, 10, 127, 10, 1);

  // Display 5 motors at a time dengan scrolling
  int startIndex = (selectedMotorPin / 5) * 5;  // 0-4 atau 5-9
  
  for (int i = 0; i < 5 && (startIndex + i) < 10; i++) {
    int motorIndex = startIndex + i;
    int yPos = 13 + i * 10;

    if (selectedMotorPin == motorIndex) {
      display.fillRect(2, yPos, 124, 9, WHITE);
      display.setTextColor(BLACK, WHITE);
    } else {
      display.setTextColor(WHITE);
    }

    display.setCursor(4, yPos + 1);
    display.print(motorPinNames[motorIndex]);
    display.print(":  ");
    display.print(motorFrequency[motorIndex]);
    display.print(" Hz");
    
    display.setTextColor(WHITE);
  }

  display.display();
}

void drawInfo() {
  static bool displayOffExecuted = false;  // ✅ TAMBAH:  Track apakah OFF sudah dipanggil
  
  if (oledTimeOut) {
    if (!displayOffExecuted) {
      Serial.println("🔴 OLED TURNING OFF NOW");
      display.oled_command(SH110X_DISPLAYOFF);
      display.clearDisplay();  // ✅ TAMBAH: Clear buffer
      display.display();       // ✅ TAMBAH: Apply clear
      displayOffExecuted = true;
    }
    return;
  }
  
  // ✅ Reset flag saat display kembali ON
  displayOffExecuted = false;
  
  display.oled_command(SH110X_DISPLAYON);
  display.clearDisplay();

  // Countdown display
  display.setTextSize(1);
  display.setTextColor(WHITE);
  
  if (remainingSeconds <= 10 && remainingSeconds > 0) {
    if (remainingSeconds % 2 == 0) {
      display.setTextColor(BLACK, WHITE);
    }
  }

  display.setCursor(116, 0);
  if (remainingSeconds >= 10) {
    display.print(remainingSeconds);
  } else {
    display.print(remainingSeconds);
  }
  display.setTextColor(WHITE);

  if (isConnected) {
    display.drawBitmap(54, 4, image_GameMode_bits, 11, 8, 1);
  } else {
    display.drawBitmap(54, -1, image_cross_contour_bits, 11, 16, 1);
  }
  display.drawRect(0, 17, 72, 46, 1);

  display.drawBitmap(27, 2, CELCIUS, 17, 11, 1);
  display.setCursor(2, 4);
  
  display.setTextColor(1);
  display.print(temperatureRead(),1);
  display.drawRect(0, 0, 47, 16, 1);
  display.drawBitmap(73, 3, image_Layer_34_bits, 55, 61, 1);
  display.drawBitmap(3, 19, image_Layer_7_bits, 65, 41, 1);
  display.drawRect(48, 0, 24, 16, 1);

  display.display();
}

void resetDisplayTimeout(int customTimeout = -1) {
  portENTER_CRITICAL(&timerMux);
  
  countTimeOutOled = 0;
  oledTimeOut = false;  // ✅ PENTING: Reset flag timeout
  
  int timeoutToUse = (customTimeout > 0) ? customTimeout : TIMEOUT_SECONDS;
  remainingSeconds = timeoutToUse;
  limitTimeOut = timeoutToUse * 10;
  
  portEXIT_CRITICAL(&timerMux);
  
  Serial.printf("🔆 Display timeout reset - %d seconds (limit: %d ticks)\n", 
                timeoutToUse, limitTimeOut);
}
void drawPwmMotor() {
  display.oled_command(SH110X_DISPLAYON);
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);

  display.setCursor(7, 6);
  display.print("MOTOR 1:");
  display.setCursor(7, 20);
  display.print("MOTOR 2:");
  display.setCursor(7, 34);
  display.print("MOTOR 3:");
  display.setCursor(7, 48);
  display.print("MOTOR 4:");

  display.setCursor(56, 6);
  display.print(m1);
  display.setCursor(56, 20);
  display.print(m2);
  display.setCursor(56, 34);
  display.print(m3);
  display.setCursor(56, 48);
  display.print(m4);

  long currentPos = getCurrentPosition();
  display.setCursor(83, 6);
  display.printf("P:%ld", currentPos);
  display.setCursor(83, 20);
  display.printf("M%d", currentPositionMode + 1);

  display.display();
}

void updateDisplayRealTime() {
  if (isRestarting) return;
  
  static unsigned long lastDisplayUpdate = 0;

  // ✅ FIX: Tetap update display saat timeout agar drawInfo() bisa mematikan OLED
  if (millis() - lastDisplayUpdate >= 10) {
    if (oledMode == OLED_INFO) {
      drawInfo();  // ✅ Akan dipanggil bahkan saat oledTimeOut = true
    } else if (oledMode == OLED_INFO_PWM) {
      drawPwmMotor();
    }
    lastDisplayUpdate = millis();
  }
}

void drawThrottleSettingMenu() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);

  display.setCursor(17, 0);
  display.println("THROTTLE SETTING");
  display.drawLine(0, 10, 127, 10, 1);

  // PWM Step
  if (throttleMenuSelected == 0) {
    display.fillRect(5, 16, 118, 10, WHITE);
    display.setTextColor(BLACK, WHITE);
  } else {
    display.setTextColor(WHITE);
  }
  display.setCursor(7, 17);
  display.print("PWM Step:");
  display.setCursor(75, 17);
  display.print(throttlePwmStep);
  display.setTextColor(WHITE);

  // Interval (ms)
  if (throttleMenuSelected == 1) {
    display.fillRect(5, 28, 118, 10, WHITE);
    display.setTextColor(BLACK, WHITE);
  } else {
    display.setTextColor(WHITE);
  }
  display.setCursor(7, 29);
  display.print("Interval:");
  display.setCursor(75, 29);
  display.print(throttleIntervalUs / 1000);
  display.print(" ms");
  display.setTextColor(WHITE);

  // Threshold
  if (throttleMenuSelected == 2) {
    display.fillRect(5, 40, 118, 10, WHITE);
    display.setTextColor(BLACK, WHITE);
  } else {
    display.setTextColor(WHITE);
  }
  display.setCursor(7, 41);
  display.print("Threshold:");
  display.setCursor(75, 41);
  display.print(throttleActivationThreshold);
  display.setTextColor(WHITE);

  // Enable/Disable
  if (throttleMenuSelected == 3) {
    display.fillRect(5, 52, 118, 10, WHITE);
    display.setTextColor(BLACK, WHITE);
  } else {
    display.setTextColor(WHITE);
  }
  display.setCursor(7, 53);
  display.print("Throttle:");
  display.setCursor(75, 53);
  display.print(throttleEnabled ? "ON" : "OFF");
  display.setTextColor(WHITE);

  display.display();
}

void drawInverseText(int16_t x, int16_t y, const char* text, uint8_t textSize = 1) {
  int16_t x1, y1;
  uint16_t w, h;
  
  // Hitung ukuran teks
  display.setTextSize(textSize);
  display.getTextBounds(text, x, y, &x1, &y1, &w, &h);
  
  // Gambar kotak putih (filled rectangle)
  display.fillRect(x1 - 2, y1 - 1, w + 4, h + 2, WHITE);
  
  // Gambar teks dengan warna hitam (inverse)
  display.setTextColor(0);  // 0 = BLACK
  display.setCursor(x, y);
  display.print(text);
  
  // Reset text color ke WHITE untuk teks lainnya
  display.setTextColor(WHITE);
}

void drawSettingServoMenu() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);

  if (servoMenuState == MENU_SERVO_LIST) {
    display.setCursor(0, 0);
    display.println("Setting Servo:");
    
    for (int i = 0; i < 2; i++) {
      char buf[16];
      sprintf(buf, "Servo %d", i + 1);
      
      if (selectedSetting == i) {
        drawInverseText(2, 18 + i * 12, buf);
      } else {
        display.setCursor(2, 18 + i * 12);
        display.print(buf);
      }
    }
    
  } else if (servoMenuState == MENU_SERVO_OCC) {
    char buf[24];
    sprintf(buf, "Servo %d Setting:", editServoIndex + 1);
    display.setCursor(0, 0);
    display.println(buf);

    display.setTextSize(1);
    
    // Open
    char openText[16];
    sprintf(openText, "Open: %d", servoOpen[editServoIndex]);
    if (editOCCSelected == 0) {
      drawInverseText(5, 16, openText);
    } else {
      display.setCursor(5, 16);
      display.print(openText);
    }

    // Open2
    char open2Text[16];
    sprintf(open2Text, "Open2: %d", servoOpen2[editServoIndex]);
    if (editOCCSelected == 1) {
      drawInverseText(5, 30, open2Text);
    } else {
      display.setCursor(5, 30);
      display.print(open2Text);
    }

    // Close
    char closeText[16];
    sprintf(closeText, "Close: %d", servoClose[editServoIndex]);
    if (editOCCSelected == 2) {
      drawInverseText(5, 44, closeText);
    } else {
      display.setCursor(5, 44);
      display.print(closeText);
    }
  }

  display.display();
}

void drawSettingLambdaLengthAlphaMenu() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(14, 0);
  display.println("SETTING PARAMETER");

  display.drawLine(0, 10, 127, 10, 1);


  // Lambda
  if (lambdaMenuSelected == 0) {
    display.fillRect(10, 20, 108, 20, WHITE);
    display.setTextColor(BLACK, WHITE);
  } else {
    display.setTextColor(WHITE);
  }
  display.setCursor(12, 21);
  display.print("Lambda:");
  display.setTextSize(2);
  display.setCursor(70, 20);
  display.print(lambda, 2);
  display.setTextColor(WHITE);

  // LengthAlpha
  display.setTextSize(1);
  if (lambdaMenuSelected == 1) {
    display.fillRect(10, 44, 108, 20, WHITE);
    display.setTextColor(BLACK, WHITE);
  } else {
    display.setTextColor(WHITE);
  }
  display.setCursor(12, 45);
  display.print("Rotasi:");
  display.setTextSize(2);
  display.setCursor(70, 44);
  display.print(LengthAlpha, 2);
  display.setTextColor(WHITE);

  display.display();
}
// void drawButtonMappingMenu() {
//   display.clearDisplay();
//   display.setTextSize(1);
//   display.setTextColor(WHITE);
//   display.setCursor(0, 0);
//   display.println("Button Mapping:");

//   if (waitingForButtonPress) {
//     display.drawBitmap(10, 16, _PRESSBUTTON, 111, 32, 1);
//   } else {
//     int servoIdx = selectedServoForMapping;

//     display.setCursor(2, 18);
//     display.printf("> Servo %d:", servoIdx + 1);

//     display.setCursor(10, 30);
//     if (selectedButtonForMapping == 0) display.print("> ");
//     else display.print("  ");
//     display.print("Btn1:  ");
//     String btn1Name = getButtonName(servoButtonMap[servoIdx].buttonType1);
//     display.print(btn1Name);
//     if (servoButtonMap[servoIdx]. buttonType1 != 0) {
//       display.print(servoButtonMap[servoIdx]. state1 ? " [O]" : " [C]");
//     }

//     display.setCursor(10, 42);
//     if (selectedButtonForMapping == 1) display.print("> ");
//     else display.print("  ");
//     display.print("Btn2: ");
//     String btn2Name = getButtonName(servoButtonMap[servoIdx].buttonType2);
//     display.print(btn2Name);
//     if (servoButtonMap[servoIdx]. buttonType2 != 0) {
//       display.print(servoButtonMap[servoIdx]. state2 ? " [O2]" : " [C]");
//     }
//   }

//   display.display();
// }

void drawButtonMappingMenu() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(WHITE);
  display.setCursor(5, 0);
  display.println("BUTTON SERVO MAPPING");
  display.drawLine(0, 10, 127, 10, 1);
  if (waitingForButtonPress) {
    display.drawBitmap(10, 16, _PRESSBUTTON, 111, 32, 1);
  } else {
    int servoIdx = selectedServoForMapping;

    display.setCursor(2, 18);
    display.printf("* SERVO %d:", servoIdx + 1);

    // Button 1
    if (selectedButtonForMapping == 0) {
      display.fillRect(10, 30, 110, 10, WHITE);
      display.setTextColor(BLACK, WHITE);
    } else {
      display.setTextColor(WHITE);
    }
    display.setCursor(12, 31);
    display.print("BUTTON1: ");
    String btn1Name = getButtonName(servoButtonMap[servoIdx].buttonType1);
    display.print(btn1Name);
    if (servoButtonMap[servoIdx].buttonType1 != 0) {
      display.print(servoButtonMap[servoIdx].state1 ? " [O]" : " [C]");
    }
    display.setTextColor(WHITE);

    // Button 2
    if (selectedButtonForMapping == 1) {
      display.fillRect(10, 42, 110, 10, WHITE);
      display.setTextColor(BLACK, WHITE);
    } else {
      display.setTextColor(WHITE);
    }
    display.setCursor(12, 43);
    display.print("BUTTON2: ");
    String btn2Name = getButtonName(servoButtonMap[servoIdx].buttonType2);
    display.print(btn2Name);
    if (servoButtonMap[servoIdx].buttonType2 != 0) {
      display.print(servoButtonMap[servoIdx].state2 ? " [O2]" : " [C]");
    }
    display.setTextColor(WHITE);
  }

  display.display();
}

void handleMenuSelectorNavigation() {
  static unsigned long lastInput = 0;
  unsigned long now = millis();
  
  bool upPressed = Ps3.data.button.up && !lastUp;
  bool downPressed = Ps3.data.button.down && !lastDown;
  bool leftPressed = Ps3.data.button.left && !lastLeft;
  bool rightPressed = Ps3.data.button.right && !lastRight;
  bool crossPressed = Ps3.data.button.cross && !lastCross;
  bool circlePressed = Ps3.data.button.circle && ! lastCircle;
  
  lastUp = Ps3.data.button.up;
  lastDown = Ps3.data. button.down;
  lastLeft = Ps3.data.button.left;
  lastRight = Ps3.data.button. right;
  lastCross = Ps3.data.button. cross;
  lastCircle = Ps3.data.button. circle;
  
  if (now - lastInput < BUTTON_DEBOUNCE) return;
  
  // ✅ Navigation UP - pindah ke baris atas (atau wrap ke bawah)
  if (upPressed) {
    if (selectedMenuIcon >= 4) {  
      // Dari baris bawah ke atas
      selectedMenuIcon -= 4;
    } else {
      // ✅ TAMBAH: Dari baris atas wrap ke bawah
      selectedMenuIcon += 4;
    }
    Serial.printf("▲ Selected menu: %s\n", menuNames[selectedMenuIcon]);
    drawMenuSelector();
    lastInput = now;
    return;
  }
  
  // ✅ Navigation DOWN - pindah ke baris bawah (atau wrap ke atas)
  if (downPressed) {
    if (selectedMenuIcon < 4) {  
      // Dari baris atas ke bawah
      selectedMenuIcon += 4;
    } else {
      // ✅ TAMBAH: Dari baris bawah wrap ke atas
      selectedMenuIcon -= 4;
    }
    Serial.printf("▼ Selected menu: %s\n", menuNames[selectedMenuIcon]);
    drawMenuSelector();
    lastInput = now;
    return;
  }
  
  // ✅ Navigation LEFT - pindah ke kiri (atau wrap/pindah baris)
  if (leftPressed) {
    if (selectedMenuIcon % 4 == 0) {  
      // ✅ Di kolom paling kiri
      if (selectedMenuIcon == 0) {
        // Icon 0 -> Icon 7 (wrap ke kanan bawah)
        selectedMenuIcon = 7;
      } else {
        // Icon 4 -> Icon 3 (pindah ke baris atas kanan)
        selectedMenuIcon = 3;
      }
    } else {
      // Geser ke kiri normal
      selectedMenuIcon--;
    }
    Serial.printf("◄ Selected menu: %s\n", menuNames[selectedMenuIcon]);
    drawMenuSelector();
    lastInput = now;
    return;
  }
  
  // ✅ Navigation RIGHT - pindah ke kanan (atau pindah ke baris bawah)
  if (rightPressed) {
    if (selectedMenuIcon % 4 == 3) {  
      // ✅ Di kolom paling kanan
      if (selectedMenuIcon == 3) {
        // Icon 3 -> Icon 4 (pindah ke baris bawah kiri)
        selectedMenuIcon = 4;
      } else {
        // Icon 7 -> Icon 0 (wrap ke baris atas kiri)
        selectedMenuIcon = 0;
      }
    } else {
      // Geser ke kanan normal
      selectedMenuIcon++;
    }
    Serial.printf("► Selected menu: %s\n", menuNames[selectedMenuIcon]);
    drawMenuSelector();
    lastInput = now;
    return;
  }
  
  // CROSS - masuk ke menu yang dipilih
  if (crossPressed) {
    OledMode targetMode = menuMapping[selectedMenuIcon];
    
    Serial.printf("✅ Entering menu:  %s\n", menuNames[selectedMenuIcon]);
    
    oledMode = targetMode;
    
    switch (targetMode) {
      case OLED_MENU_SETTING_SERVO: 
        servoMenuState = MENU_SERVO_LIST;
        selectedSetting = 0;
        drawSettingServoMenu();
        break;
        
      case OLED_MENU_BUTTON_MAPPING: 
        selectedServoForMapping = 0;
        selectedButtonForMapping = 0;
        waitingForButtonPress = false;
        drawButtonMappingMenu();
        break;
        
      case OLED_MENU_MOTOR_FREQUENCY:
        selectedMotorPin = 0;
        drawMotorFrequencyMenu();
        break;
        
      case OLED_INFO_PWM:
        drawPwmMotor();
        break;
        
      case OLED_MENU_POSITION_CONTROL: 
        positionMenuState = MENU_POSITION_MODE_SELECT;
        selectedPositionMode = 0;
        drawPositionTargetMenu();
        break;
        
      case OLED_MENU_THROTTLE_SETTING: 
        throttleMenuSelected = 0;
        drawThrottleSettingMenu();
        break;
        
      case OLED_MENU_SETTING_LAMBDA_LENGTHALPHA: 
        lambdaMenuSelected = 0;
        drawSettingLambdaLengthAlphaMenu();
        break;
        
      case OLED_INFO:
        resetDisplayTimeout(TIMEOUT_SECONDS);
        drawInfo();
        break;
        
      default: 
        drawInfo();
        break;
    }
    
    lastInput = now;
    return;
  }
  
  // CIRCLE - kembali ke INFO
  if (circlePressed) {
    Serial.println("❌ Cancel - back to INFO");
    oledMode = OLED_INFO;
    resetDisplayTimeout(TIMEOUT_SECONDS);
    drawInfo();
    lastInput = now;
    return;
  }
}

void handleMotorFrequencyMenuNavigation() {
  static unsigned long lastInput = 0;
  static unsigned long lastRepeat = 0;
  unsigned long now = millis();

  bool upPressed = Ps3.data.button.up && !lastUp;
  bool downPressed = Ps3.data.button.down && !lastDown;
  bool crossPressed = Ps3.data. button.cross && !lastCross;
  bool circlePressed = Ps3.data.button. circle && !lastCircle;

  lastUp = Ps3.data.button.up;
  lastDown = Ps3.data.button.down;
  lastCross = Ps3.data.button.cross;
  lastCircle = Ps3.data.button.circle;

  // ========== NAVIGATION UP/DOWN ==========
  if (upPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
    selectedMotorPin = (selectedMotorPin - 1 + 10) % 10;
    Serial.printf("▲ Selected: %s (%d Hz)\n", motorPinNames[selectedMotorPin], motorFrequency[selectedMotorPin]);
    drawMotorFrequencyMenu();
    lastInput = now;
    return;
  }
  
  if (downPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
    selectedMotorPin = (selectedMotorPin + 1) % 10;
    Serial.printf("▼ Selected: %s (%d Hz)\n", motorPinNames[selectedMotorPin], motorFrequency[selectedMotorPin]);
    drawMotorFrequencyMenu();
    lastInput = now;
    return;
  }

  // ========== SAVE ALL dengan CROSS ==========
  if (crossPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
    Serial.println("💾 Saving all motor frequencies.. .");
    
    saveMotorFrequencies();
    updateAllMotorFrequencies();
    
    display.clearDisplay();
    display.drawBitmap(48, 8, _saved, 32, 49, 1);
    display.display();
    delay(500);

    oledMode = OLED_MENU_SELECTOR;
    selectedMotorPin = 0;  // Reset selection
    drawMenuSelector();
    lastInput = now;
    return;
  }

  // ========== CANCEL dengan CIRCLE ==========
  if (circlePressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
    Serial.println("❌ Cancel - reloading frequencies");
    loadMotorFrequencies();
    updateAllMotorFrequencies();
    
    oledMode = OLED_MENU_SELECTOR;
    selectedMotorPin = 0;  // Reset selection
    drawMenuSelector();
    lastInput = now;
    return;
  }

  // ========== EDIT FREQUENCY dengan LEFT/RIGHT (Auto-repeat) ==========
  if (now - lastRepeat >= AUTO_REPEAT_DELAY) {
    bool changed = false;

    if (Ps3.data.button.left) {
      motorFrequency[selectedMotorPin] -= MOTOR_FREQ_STEP;
      if (motorFrequency[selectedMotorPin] < MIN_MOTOR_FREQ) {
        motorFrequency[selectedMotorPin] = MIN_MOTOR_FREQ;
      }
      
      Serial.printf("◄ %s:  %d Hz\n", motorPinNames[selectedMotorPin], motorFrequency[selectedMotorPin]);
      
      // ✅ Langsung apply perubahan ke hardware
      updateMotorFrequency(selectedMotorPin, motorFrequency[selectedMotorPin]);
      changed = true;
      
    } else if (Ps3.data.button.right) {
      motorFrequency[selectedMotorPin] += MOTOR_FREQ_STEP;
      if (motorFrequency[selectedMotorPin] > MAX_MOTOR_FREQ) {
        motorFrequency[selectedMotorPin] = MAX_MOTOR_FREQ;
      }
      
      Serial.printf("► %s: %d Hz\n", motorPinNames[selectedMotorPin], motorFrequency[selectedMotorPin]);
      
      // ✅ Langsung apply perubahan ke hardware
      updateMotorFrequency(selectedMotorPin, motorFrequency[selectedMotorPin]);
      changed = true;
    }

    if (changed) {
      drawMotorFrequencyMenu();
      lastRepeat = now;
    }
  }
}

void handleThrottleSettingMenuNavigation() {
  static unsigned long lastInput = 0;
  static unsigned long lastRepeat = 0;
  unsigned long now = millis();

  bool upPressed = Ps3.data.button.up && !lastUp;
  bool downPressed = Ps3.data.button.down && !lastDown;
  bool leftPressed = Ps3.data.button.left && !lastLeft;
  bool rightPressed = Ps3.data.button.right && !lastRight;
  bool crossPressed = Ps3.data.button.cross && !lastCross;
  bool circlePressed = Ps3.data.button.circle && !lastCircle;

  lastUp = Ps3.data.button.up;
  lastDown = Ps3.data.button.down;
  lastLeft = Ps3.data.button.left;
  lastRight = Ps3.data.button.right;
  lastCross = Ps3.data.button.cross;
  lastCircle = Ps3.data.button.circle;

  // Navigasi UP/DOWN
  if (upPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
    throttleMenuSelected = (throttleMenuSelected - 1 + 4) % 4;
    Serial.printf("▲ Selected: %d\n", throttleMenuSelected);
    drawThrottleSettingMenu();
    lastInput = now;
    return;
  }

  if (downPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
    throttleMenuSelected = (throttleMenuSelected + 1) % 4;
    Serial.printf("▼ Selected: %d\n", throttleMenuSelected);
    drawThrottleSettingMenu();
    lastInput = now;
    return;
  }

  // Save dengan CROSS
  // Save dengan CROSS
  if (crossPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
    Serial.println("💾 Saving throttle settings...");

    // ✅ UBAH:  Save sebagai uint8_t untuk konsistensi
    uint8_t enabledByte = throttleEnabled ? 1 : 0;
    EEPROM.put(ADDR_THROTTLE_ENABLED, enabledByte);

    EEPROM.put(ADDR_THROTTLE_PWM_STEP, throttlePwmStep);
    EEPROM.put(ADDR_THROTTLE_INTERVAL, throttleIntervalUs);
    EEPROM.put(ADDR_THROTTLE_THRESHOLD, throttleActivationThreshold);
    EEPROM.commit();

    Serial.printf("✅ Saved:   Enabled=%d, Step=%d, Interval=%d, Threshold=%d\n",
                  enabledByte, throttlePwmStep, throttleIntervalUs, throttleActivationThreshold);

    if (throttleTimer) {
      timerAlarm(throttleTimer, throttleIntervalUs, true, 0);
    }

    display.clearDisplay();
    display.drawBitmap(48, 8, _saved, 32, 49, 1);
    display.display();
    delay(500);

    oledMode = OLED_MENU_SELECTOR;
    drawMenuSelector();
    lastInput = now;
    return;
  }

  // Exit dengan CIRCLE
  if (circlePressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
    Serial.println("❌ Cancel throttle settings");
    oledMode = OLED_MENU_SELECTOR;
    drawMenuSelector();
    lastInput = now;
    return;
  }

  // ✅ THROTTLE ON/OFF TOGGLE - DENGAN DEBUG LENGKAP
  if (throttleMenuSelected == 3) {
    if (leftPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      // ✅ TAMBAH:  Print state SEBELUM toggle
      Serial.printf("🔵 BEFORE toggle: throttleEnabled = %d (address: 0x%p)\n",
                    throttleEnabled, &throttleEnabled);

      // Toggle dengan explicit assignment
      if (throttleEnabled == true) {
        throttleEnabled = false;
      } else {
        throttleEnabled = true;
      }

      // ✅ TAMBAH:  Print state SETELAH toggle
      Serial.printf("🟢 AFTER toggle: throttleEnabled = %d\n", throttleEnabled);
      Serial.printf("◄ Toggle Result: %s\n", throttleEnabled ? "ON" : "OFF");

      drawThrottleSettingMenu();
      lastInput = now;
      return;
    }

    if (rightPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      Serial.printf("🔵 BEFORE toggle: throttleEnabled = %d (address: 0x%p)\n",
                    throttleEnabled, &throttleEnabled);

      if (throttleEnabled == true) {
        throttleEnabled = false;
      } else {
        throttleEnabled = true;
      }

      Serial.printf("🟢 AFTER toggle: throttleEnabled = %d\n", throttleEnabled);
      Serial.printf("► Toggle Result: %s\n", throttleEnabled ? "ON" : "OFF");

      drawThrottleSettingMenu();
      lastInput = now;
      return;
    }
  } else {
    // NUMERIC PARAMETERS
    if (now - lastRepeat >= AUTO_REPEAT_DELAY) {
      bool changed = false;

      if (Ps3.data.button.left) {
        if (throttleMenuSelected == 0) {
          throttlePwmStep -= 5;
          if (throttlePwmStep < 1) throttlePwmStep = 1;
          Serial.printf("◄ PWM Step:  %d\n", throttlePwmStep);
        } else if (throttleMenuSelected == 1) {
          throttleIntervalUs -= 5000;
          if (throttleIntervalUs < 5000) throttleIntervalUs = 5000;
          Serial.printf("◄ Interval: %dms\n", throttleIntervalUs / 1000);
        } else if (throttleMenuSelected == 2) {
          throttleActivationThreshold -= 10;
          if (throttleActivationThreshold < 0) throttleActivationThreshold = 0;
          Serial.printf("◄ Threshold: %d\n", throttleActivationThreshold);
        }
        changed = true;
      } else if (Ps3.data.button.right) {
        if (throttleMenuSelected == 0) {
          throttlePwmStep += 5;
          if (throttlePwmStep > 500) throttlePwmStep = 500;
          Serial.printf("► PWM Step: %d\n", throttlePwmStep);
        } else if (throttleMenuSelected == 1) {
          throttleIntervalUs += 5000;
          if (throttleIntervalUs > 1000000) throttleIntervalUs = 1000000;
          Serial.printf("► Interval: %dms\n", throttleIntervalUs / 1000);
        } else if (throttleMenuSelected == 2) {
          throttleActivationThreshold += 10;
          if (throttleActivationThreshold > 500) throttleActivationThreshold = 500;
          Serial.printf("► Threshold: %d\n", throttleActivationThreshold);
        }
        changed = true;
      }

      if (changed) {
        drawThrottleSettingMenu();
        lastRepeat = now;
      }
    }
  }
}

void handlePwmInfoNavigation() {
  static unsigned long lastInput = 0;
  unsigned long now = millis();
  
  bool circlePressed = Ps3.data.button.circle && ! lastCircle;
  bool selectPressed = Ps3.data. button.select && !lastSelect;
  
  lastCircle = Ps3.data.button.circle;
  lastSelect = Ps3.data.button.select;
  
  if (now - lastInput < BUTTON_DEBOUNCE) return;
  
  // CIRCLE atau SELECT - kembali ke menu selector
  if (circlePressed || selectPressed) {
    Serial.println("🔙 Back to menu selector from PWM Info");
    oledMode = OLED_MENU_SELECTOR;
    drawMenuSelector();
    lastInput = now;
    return;
  }
}

void handleSettingServoMenuNavigation() {
  static unsigned long lastInput = 0;
  static unsigned long lastRepeat = 0;
  unsigned long now = millis();

  if (servoMenuState == MENU_SERVO_LIST) {
    bool upPressed = Ps3.data.button.up && !lastUp;
    bool downPressed = Ps3.data.button.down && !lastDown;
    bool crossPressed = Ps3.data.button.cross && !lastCross;
    bool circlePressed = Ps3.data.button.circle && !lastCircle;

    lastUp = Ps3.data.button.up;
    lastDown = Ps3.data.button.down;
    lastCross = Ps3.data.button.cross;
    lastCircle = Ps3.data.button.circle;

    if (upPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      selectedSetting = (selectedSetting - 1 + 2) % 2;
      drawSettingServoMenu();
      lastInput = now;
    } else if (downPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      selectedSetting = (selectedSetting + 1) % 2;
      drawSettingServoMenu();
      lastInput = now;
    } else if (crossPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      editServoIndex = selectedSetting;
      editOCCSelected = 0;
      servoMenuState = MENU_SERVO_OCC;
      drawSettingServoMenu();
      lastInput = now;
    } else if (circlePressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      oledMode = OLED_MENU_SELECTOR;
      drawMenuSelector();
      lastInput = now;
    }
  } else if (servoMenuState == MENU_SERVO_OCC) {
    bool upPressed = Ps3.data.button.up && !lastUp;
    bool downPressed = Ps3.data.button.down && !lastDown;
    bool crossPressed = Ps3.data.button.cross && !lastCross;
    bool circlePressed = Ps3.data.button.circle && !lastCircle;

    lastUp = Ps3.data.button.up;
    lastDown = Ps3.data.button.down;
    lastCross = Ps3.data.button.cross;
    lastCircle = Ps3.data.button.circle;

    if (upPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      editOCCSelected = (editOCCSelected - 1 + 3) % 3;
      drawSettingServoMenu();
      lastInput = now;
    } else if (downPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      editOCCSelected = (editOCCSelected + 1) % 3;
      drawSettingServoMenu();
      lastInput = now;
    } else if (crossPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      EEPROM.put(ADDR_SERVO_OPEN + editServoIndex * sizeof(int), servoOpen[editServoIndex]);
      EEPROM.put(ADDR_SERVO_OPEN2 + editServoIndex * sizeof(int), servoOpen2[editServoIndex]);
      EEPROM.put(ADDR_SERVO_CLOSE + editServoIndex * sizeof(int), servoClose[editServoIndex]);
      EEPROM.commit();

      display.clearDisplay();
      display.drawBitmap(48, 8, _saved, 32, 49, 1);
      display.display();
      delay(500);

      servoMenuState = MENU_SERVO_LIST;
      drawSettingServoMenu();
      lastInput = now;
    } else if (circlePressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
      servoMenuState = MENU_SERVO_LIST;
      drawSettingServoMenu();
      lastInput = now;
    }

    if (Ps3.data.button.left && (now - lastRepeat >= AUTO_REPEAT_DELAY)) {
      if (editOCCSelected == 0) {
        servoOpen[editServoIndex]--;
        if (servoOpen[editServoIndex] < 0) servoOpen[editServoIndex] = 0;
        setServoAngle(editServoIndex, servoOpen[editServoIndex]);
      } else if (editOCCSelected == 1) {
        servoOpen2[editServoIndex]--;
        if (servoOpen2[editServoIndex] < 0) servoOpen2[editServoIndex] = 0;
        setServoAngle(editServoIndex, servoOpen2[editServoIndex]);
      } else {
        servoClose[editServoIndex]--;
        if (servoClose[editServoIndex] < 0) servoClose[editServoIndex] = 0;
        setServoAngle(editServoIndex, servoClose[editServoIndex]);
      }
      drawSettingServoMenu();
      lastRepeat = now;
    } else if (Ps3.data.button.right && (now - lastRepeat >= AUTO_REPEAT_DELAY)) {
      if (editOCCSelected == 0) {
        servoOpen[editServoIndex]++;
        if (servoOpen[editServoIndex] > 180) servoOpen[editServoIndex] = 180;
        setServoAngle(editServoIndex, servoOpen[editServoIndex]);
      } else if (editOCCSelected == 1) {
        servoOpen2[editServoIndex]++;
        if (servoOpen2[editServoIndex] > 180) servoOpen2[editServoIndex] = 180;
        setServoAngle(editServoIndex, servoOpen2[editServoIndex]);
      } else {
        servoClose[editServoIndex]++;
        if (servoClose[editServoIndex] > 180) servoClose[editServoIndex] = 180;
        setServoAngle(editServoIndex, servoClose[editServoIndex]);
      }
      drawSettingServoMenu();
      lastRepeat = now;
    }
  }
}

void handleSettingLambdaLengthAlphaMenuNavigation() {
  static unsigned long lastInput = 0;
  static unsigned long lastRepeat = 0;
  unsigned long now = millis();

  bool upPressed = Ps3.data.button.up && !lastUp;
  bool downPressed = Ps3.data.button.down && !lastDown;
  bool crossPressed = Ps3.data.button.cross && !lastCross;
  bool circlePressed = Ps3.data.button.circle && !lastCircle;

  lastUp = Ps3.data.button.up;
  lastDown = Ps3.data.button.down;
  lastCross = Ps3.data.button.cross;
  lastCircle = Ps3.data.button.circle;

  if ((upPressed || downPressed) && (now - lastInput >= BUTTON_DEBOUNCE)) {
    lambdaMenuSelected = 1 - lambdaMenuSelected;
    drawSettingLambdaLengthAlphaMenu();
    lastInput = now;
  } else if (crossPressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
    EEPROM.put(ADDR_LAMBDA, lambda);
    EEPROM.put(ADDR_LENGTH_ALPHA, LengthAlpha);
    EEPROM.commit();

    display.clearDisplay();
    display.drawBitmap(48, 8, _saved, 32, 49, 1);
    display.display();
    delay(500);

    oledMode = OLED_INFO;
    drawInfo();
    lastInput = now;
  } else if (circlePressed && (now - lastInput >= BUTTON_DEBOUNCE)) {
    oledMode = OLED_MENU_SELECTOR;
    drawMenuSelector();
    lastInput = now;
  }

  if (Ps3.data.button.left && (now - lastRepeat >= AUTO_REPEAT_DELAY)) {
    if (lambdaMenuSelected == 0) {
      lambda -= stepLambda;
      if (lambda < minLambda) lambda = minLambda;
      lambda = ((int)(lambda * 100 + 0.5f)) / 100.0f;
    } else {
      LengthAlpha -= stepLengthAlpha;
      if (LengthAlpha < minLengthAlpha) LengthAlpha = minLengthAlpha;
      LengthAlpha = ((int)(LengthAlpha * 100 + 0.5f)) / 100.0f;
    }
    drawSettingLambdaLengthAlphaMenu();
    lastRepeat = now;
  } else if (Ps3.data.button.right && (now - lastRepeat >= AUTO_REPEAT_DELAY)) {
    if (lambdaMenuSelected == 0) {
      lambda += stepLambda;
      if (lambda > maxLambda) lambda = maxLambda;
      lambda = ((int)(lambda * 100 + 0.5f)) / 100.0f;
    } else {
      LengthAlpha += stepLengthAlpha;
      if (LengthAlpha > maxLengthAlpha) LengthAlpha = maxLengthAlpha;
      LengthAlpha = ((int)(LengthAlpha * 100 + 0.5f)) / 100.0f;
    }
    drawSettingLambdaLengthAlphaMenu();
    lastRepeat = now;
  }
}

void handleButtonMappingMenuNavigation() {
  static unsigned long lastInput = 0;
  unsigned long now = millis();

  if (waitingForButtonPress) {
    uint8_t detectedButton = 0;

    if (Ps3.data.button.l1 && !lastL1) detectedButton = 5;
    else if (Ps3.data.button.r1 && !lastR1) detectedButton = 6;
    else if (Ps3.data.button.l2 && !lastL2) detectedButton = 7;
    else if (Ps3.data.button.r2 && !lastR2) detectedButton = 8;
    else if (Ps3.data.button.cross && !lastCross) detectedButton = 1;
    else if (Ps3.data.button.circle && !lastCircle) detectedButton = 2;
    else if (Ps3.data.button.square && !lastSquare) detectedButton = 3;
    else if (Ps3.data.button.triangle && !lastTriangle) detectedButton = 4;
    else if (Ps3.data.button.up && !lastUp) detectedButton = 9;
    else if (Ps3.data.button.down && !lastDown) detectedButton = 10;
    else if (Ps3.data.button.left && !lastLeft) detectedButton = 11;
    else if (Ps3.data.button.right && !lastRight) detectedButton = 12;
    else if (Ps3.data.button.r3 && !lastL3) detectedButton = 13;

    lastL1 = Ps3.data.button.l1;
    lastR1 = Ps3.data.button.r1;
    lastL2 = Ps3.data.button.l2;
    lastR2 = Ps3.data.button.r2;
    lastCross = Ps3.data.button.cross;
    lastCircle = Ps3.data.button.circle;
    lastSquare = Ps3.data.button.square;
    lastTriangle = Ps3.data.button.triangle;
    lastUp = Ps3.data.button.up;
    lastDown = Ps3.data.button.down;
    lastLeft = Ps3.data.button.left;
    lastRight = Ps3.data.button.right;
    lastL3 = Ps3.data.button.r3;

    if (detectedButton > 0) {
      bool alreadyAssigned = isButtonAlreadyAssigned(detectedButton);

      if (alreadyAssigned) {
        display.clearDisplay();
        display.drawBitmap(20, 6, _assigned, 89, 52, 1);
        display.display();
        delay(800);
        Serial.printf("⚠️ Button %s already assigned elsewhere!\n", getButtonName(detectedButton).c_str());
      } else {
        if (selectedButtonForMapping == 0) {
          servoButtonMap[selectedServoForMapping].buttonType1 = detectedButton;
          servoButtonMap[selectedServoForMapping].state1 = false;
          servoButtonMap[selectedServoForMapping].lastButtonState1 = false;
          servoButtonMap[selectedServoForMapping].lastToggleTime1 = 0;
        } else {
          servoButtonMap[selectedServoForMapping].buttonType2 = detectedButton;
          servoButtonMap[selectedServoForMapping].state2 = false;
          servoButtonMap[selectedServoForMapping].lastButtonState2 = false;
          servoButtonMap[selectedServoForMapping].lastToggleTime2 = 0;
        }

        display.clearDisplay();
        display.drawBitmap(46, -2, _SUCCESS, 36, 48, 1);
        display.setTextSize(1);
        display.setCursor(50, 46);
        display.print(getButtonName(detectedButton));
        display.display();
        delay(500);
      }

      waitingForButtonPress = false;
      drawButtonMappingMenu();
      delay(300);
    }
  } else {
    static bool lastLeftNav = false;
    static bool lastRightNav = false;
    bool leftPressed = Ps3.data.button.left && !lastLeftNav;
    bool rightPressed = Ps3.data.button.right && !lastRightNav;
    lastLeftNav = Ps3.data.button.left;
    lastRightNav = Ps3.data.button.right;

    bool upPressed = Ps3.data.button.up && !lastUp;
    bool downPressed = Ps3.data.button.down && !lastDown;
    bool crossPressed = Ps3.data.button.cross && !lastCross;
    bool trianglePressed = Ps3.data.button.triangle && !lastTriangle;
    bool circlePressed = Ps3.data.button.circle && !lastCircle;

    lastUp = Ps3.data.button.up;
    lastDown = Ps3.data.button.down;
    lastCross = Ps3.data.button.cross;
    lastTriangle = Ps3.data.button.triangle;
    lastCircle = Ps3.data.button.circle;

    if (now - lastInput < BUTTON_DEBOUNCE) return;

    if (rightPressed) {
      selectedServoForMapping = (selectedServoForMapping - 1 + 2) % 2;
      drawButtonMappingMenu();
      lastInput = now;
    } else if (leftPressed) {
      selectedServoForMapping = (selectedServoForMapping + 1) % 2;
      drawButtonMappingMenu();
      lastInput = now;
    } else if (upPressed) {
      selectedButtonForMapping = (selectedButtonForMapping - 1 + 2) % 2;
      drawButtonMappingMenu();
      lastInput = now;
    } else if (downPressed) {
      selectedButtonForMapping = (selectedButtonForMapping + 1) % 2;
      drawButtonMappingMenu();
      lastInput = now;
    } else if (crossPressed) {
      waitingForButtonPress = true;
      drawButtonMappingMenu();
      lastInput = now;
      delay(300);
    } else if (trianglePressed) {
      if (selectedButtonForMapping == 0) {
        servoButtonMap[selectedServoForMapping].buttonType1 = 0;
        servoButtonMap[selectedServoForMapping].state1 = false;
        servoButtonMap[selectedServoForMapping].lastButtonState1 = false;
        servoButtonMap[selectedServoForMapping].lastToggleTime1 = 0;
      } else {
        servoButtonMap[selectedServoForMapping].buttonType2 = 0;
        servoButtonMap[selectedServoForMapping].state2 = false;
        servoButtonMap[selectedServoForMapping].lastButtonState2 = false;
        servoButtonMap[selectedServoForMapping].lastToggleTime2 = 0;
      }

      display.clearDisplay();
      display.drawBitmap(23, 9, _cleared, 83, 47, 1);
      display.display();
      delay(800);

      drawButtonMappingMenu();
      lastInput = now;
    } else if (circlePressed) {
      for (int i = 0; i < 2; i++) {
        EEPROM.put(ADDR_BUTTON_MAPPING + i * sizeof(ServoButtonMapping), servoButtonMap[i]);
      }
      EEPROM.commit();

      display.clearDisplay();
      display.drawBitmap(48, 8, _saved, 32, 49, 1);
      display.display();
      delay(500);

      oledMode = OLED_MENU_SELECTOR;
      drawMenuSelector();
      lastInput = now;
    }
  }
}
void handlePositionModeSelection() {
  if (! Ps3. isConnected()) return;

  if (oledMode != OLED_INFO && oledMode != OLED_INFO_PWM) {
    return;
  }

  unsigned long now = millis();
  bool modeChanged = false;  // ✅ TAMBAH variable untuk track perubahan

  // Mode 1 - UP
  if (Ps3.data.button.up && !lastUp) {
    if (now - lastModeChange >= 300) {
      currentPositionMode = 0;
      modeChanged = true;  // ✅ TAMBAH
      lastModeChange = now;
    }
  }
  lastUp = Ps3.data. button.up;

  // Mode 2 - LEFT
  if (Ps3.data.button.left && !lastLeft) {
    if (now - lastModeChange >= 300) {
      currentPositionMode = 1;
      modeChanged = true;  // ✅ TAMBAH
      lastModeChange = now;
    }
  }
  lastLeft = Ps3.data.button.left;

  // Mode 3 - RIGHT
  if (Ps3.data.button. right && !lastRight) {
    if (now - lastModeChange >= 300) {
      currentPositionMode = 2;
      modeChanged = true;  // ✅ TAMBAH
      lastModeChange = now;
    }
  }
  lastRight = Ps3.data.button.right;

  // Mode 4 - DOWN
  if (Ps3.data.button.down && !lastDown) {
    if (now - lastModeChange >= 300) {
      currentPositionMode = 3;
      modeChanged = true;  // ✅ TAMBAH
      lastModeChange = now;
    }
  }
  lastDown = Ps3.data.button.down;

  // Mode 5 - L3
  if (Ps3.data.button.r3 && !lastL3) {
    if (now - lastModeChange >= 300) {
      currentPositionMode = 4;
      modeChanged = true;  // ✅ TAMBAH
      lastModeChange = now;
    }
  }
  lastL3 = Ps3.data.button.r3;

  // ✅ TAMBAH: Wake up display jika mode berubah
  if (modeChanged) {
    if (oledTimeOut) {
      resetDisplayTimeout(TIMEOUT_AFTER_MODE_CHANGE);
      Serial.println("🔆 Display wake up from mode change");
    }
    showModeNotification(currentPositionMode + 1);
  }
}

void showModeNotification(int mode) {
  Serial.printf("🔄 Switched to Position Mode %d\n", mode);

  // ✅ Force display ON
  display.oled_command(SH110X_DISPLAYON);
  
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(WHITE);
  display.setCursor(29, 10);
  display.printf("MODE %d", mode);
  display.setTextSize(1);
  display.setCursor(41, 39);
  display.print("SELECTED");
  display.display();
  delay(500);

  // Refresh display sesuai mode
  if (oledMode == OLED_INFO) drawInfo();
  else if (oledMode == OLED_INFO_PWM) drawPwmMotor();
}
// ============ SETUP ============

void setup() {
  Serial.begin(115200);


  Serial.println("\n\n=== EEPROS PS3 ROBOT ===");
  Serial.println("Starting system.. .");

  EEPROM.begin(512);
  Serial.println("EEPROM initialized");

    limitTimeOut = TIMEOUT_SECONDS * 10;
    remainingSeconds = TIMEOUT_SECONDS;
    countTimeOutOled = 0;
    oledTimeOut = false;
    

  if (!display.begin(SCREEN_ADDRESS, true)) {
    Serial.println(F("SH1106 allocation failed"));
  } else {
    Serial.println("Display initialized");
  }
  display.invertDisplay(true);
  display.setRotation(2);
  display.clearDisplay();
  display.drawBitmap(12, 3, _AVATAR, 89, 59, 1);
  display.display();

  setupEncoder();

  servoTimerSemaphore = xSemaphoreCreateBinary();
  // Create semaphore to inform us when the timer has fired
  timerSemaphore = xSemaphoreCreateBinary();

  // Set timer frequency to 1Mhz
  timer = timerBegin(1000000);

  // Attach onTimer function to our timer.
  timerAttachInterrupt(timer, &onTimer);

  // Set alarm to call onTimer function every second (value in microseconds).
  // Repeat the alarm (third parameter) with unlimited count = 0 (fourth parameter).
  timerAlarm(timer, 100000, true, 0);

  servoTimer = timerBegin(1000000);
  timerAttachInterrupt(servoTimer, &onServoTimer);
  timerAlarm(servoTimer, 5000, true, 0);

  Serial.println("Hardware Timer initialized (5ms)");
  loadMotorFrequencies();
  setupMotor();
  Serial.println("Motors initialized");

  servoSetup();
  Serial.println("PCA9685 initialized");

  // Load position control data untuk 5 mode
  Serial.println("\n=== Loading 5-Mode Position Control ===");
  for (int mode = 0; mode < 5; mode++) {
    for (int i = 0; i < 3; i++) {
      int targetAddr = ADDR_POSITION_TARGETS_MODE1 + (mode * 12) + (i * sizeof(long));
      int buttonAddr = ADDR_POSITION_BUTTONS_MODE1 + (mode * 3) + i;

      EEPROM.get(targetAddr, positionTargets[mode][i]);
      EEPROM.get(buttonAddr, positionButtons[mode][i]);

      if (positionButtons[mode][i] > 13) positionButtons[mode][i] = 0;

      positionButtonStates[mode][i] = false;
      positionLastTrigger[mode][i] = 0;

      Serial.printf("Mode %d Target %d:  %ld, Button:  %s\n",
                    mode + 1, i + 1, positionTargets[mode][i],
                    getButtonName(positionButtons[mode][i]).c_str());
    }
  }
  Serial.println("5-Mode Position Control loaded successfully!");

  loadPositionData();

  for (int i = 0; i < 2; i++) {
    EEPROM.get(ADDR_SERVO_OPEN + i * sizeof(int), servoOpen[i]);
    EEPROM.get(ADDR_SERVO_OPEN2 + i * sizeof(int), servoOpen2[i]);
    EEPROM.get(ADDR_SERVO_CLOSE + i * sizeof(int), servoClose[i]);

    if (servoOpen[i] < 0 || servoOpen[i] > 180) servoOpen[i] = 90;
    if (servoOpen2[i] < 0 || servoOpen2[i] > 180) servoOpen2[i] = 45;
    if (servoClose[i] < 0 || servoClose[i] > 180) servoClose[i] = 0;
    
    Serial.printf("Servo %d: Open=%d, Open2=%d, Close=%d\n", 
                  i+1, servoOpen[i], servoOpen2[i], servoClose[i]);
  }

  EEPROM.get(ADDR_LAMBDA, lambda);
  if (isnan(lambda) || lambda < minLambda || lambda > maxLambda) lambda = 1.0f;

  EEPROM.get(ADDR_LENGTH_ALPHA, LengthAlpha);
  if (isnan(LengthAlpha) || LengthAlpha < minLengthAlpha || LengthAlpha > maxLengthAlpha) LengthAlpha = 0.2f;

  Serial.printf("Loaded - Lambda: %.2f, LengthAlpha:  %.2f\n", lambda, LengthAlpha);

  Serial.println("\n=== Button Mapping (2 servos) ===");
  for (int i = 0; i < 2; i++) {
    EEPROM.get(ADDR_BUTTON_MAPPING + i * sizeof(ServoButtonMapping), servoButtonMap[i]);

    if (servoButtonMap[i].buttonType1 > 13) servoButtonMap[i].buttonType1 = 0;
    if (servoButtonMap[i].buttonType2 > 13) servoButtonMap[i].buttonType2 = 0;

    servoButtonMap[i].state1 = false;
    servoButtonMap[i].state2 = false;
    servoButtonMap[i].lastButtonState1 = false;
    servoButtonMap[i].lastButtonState2 = false;
    servoButtonMap[i].lastToggleTime1 = 0;
    servoButtonMap[i].lastToggleTime2 = 0;

    Serial.printf("Servo %d => Btn1: %s, Btn2: %s\n",
                  i + 1,
                  getButtonName(servoButtonMap[i].buttonType1).c_str(),
                  getButtonName(servoButtonMap[i].buttonType2).c_str());
  }

  Serial.println("======================\n");

  // ============ LOAD THROTTLE SETTINGS ============
  Serial.println("\n=== Loading Throttle Settings ===");

  // ✅ UBAH:   Load sebagai uint8_t dulu untuk cek nilai
  uint8_t throttleEnabledByte;
  EEPROM.get(ADDR_THROTTLE_ENABLED, throttleEnabledByte);
  EEPROM.get(ADDR_THROTTLE_PWM_STEP, throttlePwmStep);
  EEPROM.get(ADDR_THROTTLE_INTERVAL, throttleIntervalUs);
  EEPROM.get(ADDR_THROTTLE_THRESHOLD, throttleActivationThreshold);

  // ✅ VALIDASI:  Jika bukan 0 atau 1, set default
  if (throttleEnabledByte != 0 && throttleEnabledByte != 1) {
    Serial.printf("⚠️ Invalid throttle enabled value: %d (resetting to default)\n", throttleEnabledByte);
    throttleEnabled = false;  // Default OFF

    // Save default value ke EEPROM
    uint8_t defaultEnabled = 0;
    EEPROM.put(ADDR_THROTTLE_ENABLED, defaultEnabled);
    EEPROM.commit();
  } else {
    throttleEnabled = (throttleEnabledByte == 1);
  }

  // Validasi parameter lainnya
  if (throttlePwmStep < 1 || throttlePwmStep > 500) throttlePwmStep = 50;
  if (throttleIntervalUs < 5000 || throttleIntervalUs > 1000000) throttleIntervalUs = 20000;
  if (throttleActivationThreshold < 0 || throttleActivationThreshold > 500) throttleActivationThreshold = 100;

  Serial.printf("Throttle:  %s (raw byte: %d)\n", throttleEnabled ? "ENABLED" : "DISABLED", throttleEnabledByte);
  Serial.printf("PWM Step: %d\n", throttlePwmStep);
  Serial.printf("Interval: %d us (%d ms)\n", throttleIntervalUs, throttleIntervalUs / 1000);
  Serial.printf("Threshold: %d\n", throttleActivationThreshold);

  // Initialize throttle timer
  setupThrottleTimer();
  for (int i = 0; i < 2; i++) {
    setServoAngle(i, servoClose[i]);
    servoButtonMap[i].state1 = false;
    servoButtonMap[i].state2 = false;
  }

  Serial.println("Starting PS3 Controller Setup...");
  Ps3.begin(PS3_ADDRESS);
  Ps3.attach(processGamepad);
  Ps3.attachOnConnect(onConnect);
  Ps3.attachOnDisconnect(onDisconnect);

  Serial.printf("Allowed PS3 Controller: %s\n", PS3_ADDRESS);
  Serial.println("Waiting for PS3 controller connection...");
  delay(1500);
  drawInfo();
  Serial.println("Setup complete!");
}

// ============ LOOP ============

void loop() {
  if (xSemaphoreTake(servoTimerSemaphore, 0) == pdTRUE) {
    if ((oledMode == OLED_INFO || oledMode == OLED_INFO_PWM || oledMode == OLED_MENU_SETTING_SERVO || oledMode == OLED_MENU_SELECTOR) && Ps3.isConnected()) {
      handleServoToggle();
    }
  }

  updatePositionControl();
  if (throttleEnabled && xSemaphoreTake(throttleTimerSemaphore, 0) == pdTRUE) {
    updatePwmThrottle();
  }
  updateDisplayRealTime();

  handlePositionControlTriggers();
  handlePositionModeSelection();

  // static unsigned long lastDisplayUpdate = 0;
  // if (!isRestarting && !oledTimeOut && (oledMode == OLED_INFO || oledMode == OLED_INFO_PWM) && (millis() - lastDisplayUpdate >= 100)) {
  //   if (oledMode == OLED_INFO) drawInfo();
  //   else drawPwmMotor();
  //   lastDisplayUpdate = millis();
  // }

  static bool lastSelectForMenu = false;
  static unsigned long lastMiscPress = 0;

  if (Ps3.isConnected()) {
    bool selectPressed = Ps3.data. button.select;

    if (selectPressed && !lastSelectForMenu && (millis() - lastMiscPress > 300)) {
      
      // ✅ HANYA dari OLED_INFO yang bisa masuk menu selector
      if (oledMode == OLED_INFO) {
        if (oledTimeOut) {
          resetDisplayTimeout(TIMEOUT_SECONDS);
          Serial.println("🔆 Display wake up from menu access");
        }
        
        oledMode = OLED_MENU_SELECTOR;
        display. oled_command(SH110X_DISPLAYON);
        selectedMenuIcon = 0;  // Reset selection
        oledTimeOut = false;
        drawMenuSelector();
        Serial.println("📋 Enter MENU SELECTOR");
        
      } else if (oledMode == OLED_MENU_SELECTOR) {
        // ✅ Dari menu selector, kembali ke INFO
        countTimeOutOled = 0;
        oledMode = OLED_INFO;
        resetDisplayTimeout(TIMEOUT_SECONDS);
        drawInfo();
        Serial.println("🏠 Back to INFO from menu selector");
      }
      
      lastMiscPress = millis();
    }
    lastSelectForMenu = selectPressed;

    // ✅ TAMBAH:  Handle menu selector navigation
    if (oledMode == OLED_MENU_SELECTOR) {
      handleMenuSelectorNavigation();
    } else if (oledMode == OLED_INFO_PWM) {  // ✅ TAMBAH: Handler untuk PWM Info
      handlePwmInfoNavigation();
    } else if (oledMode == OLED_MENU_SETTING_SERVO) {
      handleSettingServoMenuNavigation();
    } else if (oledMode == OLED_MENU_SETTING_LAMBDA_LENGTHALPHA) {
      handleSettingLambdaLengthAlphaMenuNavigation();
    } else if (oledMode == OLED_MENU_BUTTON_MAPPING) {
      handleButtonMappingMenuNavigation();
    } else if (oledMode == OLED_MENU_POSITION_CONTROL) {
      handlePositionTargetMenuNavigation();
    } else if (oledMode == OLED_MENU_THROTTLE_SETTING) {
      handleThrottleSettingMenuNavigation();
    } else if (oledMode == OLED_MENU_MOTOR_FREQUENCY) {
      handleMotorFrequencyMenuNavigation();
    }
  }
}


// ============ MOTOR FUNCTIONS ============

void setupMotor() {
  for (int i = 0; i < 10; i++) {
    ledcAttachChannel(pinMotor[i], motorFrequency[i], RESOLUTION_MOTOR, chmotor[i]);
    ledcWrite(pinMotor[i], 0);
  }
}

void stopMotor() {
  // Reset throttle state
  portENTER_CRITICAL(&timerMux);
  for (int i = 0; i < 4; i++) {
    currentPwmMotor[i] = 0;
    targetPwmMotor[i] = 0;
  }
  portEXIT_CRITICAL(&timerMux);

  // Stop semua motor
  for (int i = 0; i < 10; i++) {
    ledcWrite(pinMotor[i], 0);
  }
}

void updatePwmThrottle() {
  if (!throttleEnabled) return;  // Skip jika throttle disabled

  int localTarget[4];
  int localCurrent[4];

  // Baca target dan current dengan thread safety
  portENTER_CRITICAL(&timerMux);
  for (int i = 0; i < 4; i++) {
    localTarget[i] = targetPwmMotor[i];
    localCurrent[i] = currentPwmMotor[i];
  }
  portEXIT_CRITICAL(&timerMux);

  // Update setiap motor
  for (int i = 0; i < 4; i++) {
    int target = localTarget[i];
    int current = localCurrent[i];
    int newCurrent = current;

    // Jika target PWM <= threshold, langsung set (bypass throttle)
    if (abs(target) <= throttleActivationThreshold) {
      newCurrent = target;
    }
    // Jika > threshold, gunakan smooth ramping
    else {
      int diff = target - current;

      if (abs(diff) <= throttlePwmStep) {
        newCurrent = target;
      } else {
        if (diff > 0) {
          newCurrent = current + throttlePwmStep;
        } else {
          newCurrent = current - throttlePwmStep;
        }
      }

      newCurrent = constrain(newCurrent, -1023, 1023);
    }

    localCurrent[i] = newCurrent;
  }

  // Tulis kembali current PWM
  portENTER_CRITICAL(&timerMux);
  for (int i = 0; i < 4; i++) {
    currentPwmMotor[i] = localCurrent[i];
  }
  portEXIT_CRITICAL(&timerMux);

  // Apply ke motor
  setPwmDirect(localCurrent);
}


void setPwmDirect(int pwm[4]) {
  int chA[] = { M1A, M2A, M3A, M4A };
  int chB[] = { M1B, M2B, M3B, M4B };

  for (int i = 0; i < 4; i++) {
    if (pwm[i] > 0) {
      ledcWrite(chA[i], abs(pwm[i]));
      ledcWrite(chB[i], 0);
    } else if (pwm[i] < 0) {
      ledcWrite(chA[i], 0);
      ledcWrite(chB[i], abs(pwm[i]));
    } else {
      ledcWrite(chA[i], 0);
      ledcWrite(chB[i], 0);
    }
  }
}
void setPwm(int pwm[4]) {
  int chA[] = { M1A, M2A, M3A, M4A };
  int chB[] = { M1B, M2B, M3B, M4B };

  for (int i = 0; i < 4; i++) {
    if (pwm[i] > 0) {
      ledcWrite(chA[i], pwm[i]);
      ledcWrite(chB[i], 0);
    } else if (pwm[i] < 0) {
      ledcWrite(chA[i], 0);
      ledcWrite(chB[i], abs(pwm[i]));
    } else {
      ledcWrite(chA[i], 0);
      ledcWrite(chB[i], 0);
    }
  }
}