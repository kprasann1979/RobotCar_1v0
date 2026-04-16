// Forward declaration for Draw Bot screen
// ST77XX color definitions (add if missing from Adafruit headers)
#ifndef ST77XX_BLACK
#define ST77XX_BLACK   0x0000
#endif
#ifndef ST77XX_WHITE
#define ST77XX_WHITE   0xFFFF
#endif
#ifndef ST77XX_BLUE
#define ST77XX_BLUE    0x001F
#endif
#ifndef ST77XX_GREEN
#define ST77XX_GREEN   0x07E0
#endif
#ifndef ST77XX_CYAN
#define ST77XX_CYAN    0x07FF
#endif


// LED pin assignments
#define FRONT_LEFT_LED_PIN 22
#define FRONT_RIGHT_LED_PIN 23
#define BACK_LEFT_LED_PIN 24
#define BACK_RIGHT_LED_PIN 25

// LED state variables
bool ledsOn = false;
bool stopBlinking = false;
bool blinkRight = false;
bool blinkLeft = false;
unsigned long lastBlinkTime = 0;
bool blinkState = false;

// Forward declaration for Draw Bot screen
// ...existing code...

// Obstacle Avoidance display values (to be updated from sensors/logic)
char obsLeftDist[8] = "---";
char obsFrontDist[8] = "---";
char obsRightDist[8] = "---";
char obsAction[16] = "---";
char obsSpeed[8] = "---";

// Implementation moved below tft and color definitions
// Remote Control display values (to be updated from Bluetooth later)
char remoteCmdRx[32] = "";
char remoteAction[32] = "";
char remoteSpeed[16] = "";

#define REMOTE_SUBMENU_OPTIONS 4
const char* remoteSubmenuOptions[REMOTE_SUBMENU_OPTIONS] = {
  "Bluetooth JDY-32-SPP",
  "RF Connect",
  "Infra-red Connect",
  "Back"
};
int remoteSubmenuSelected = 0;
bool inRemoteSubmenu = false;

// Global flag to force full redraw of submenu
bool forceRemoteSubmenuRedraw = false;

#ifndef ST77XX_DARKGREEN
#define ST77XX_DARKGREEN 0x0200 // Custom dark green (RGB565)
#endif
#include <Servo.h>
#define PAN_SERVO_PIN 9
Servo panServo;
bool panning = false;
int panAngle = 0;
int panStep = 2;
#include <Arduino.h>
#include <SPI.h>

#include <Adafruit_GFX.h>
#include <Adafruit_ST77xx.h>
#include <Adafruit_ST7789.h>

// ST7789 TFT pins (Mega2560 example, adjust to your wiring)
#define TFT_CS   53
#define TFT_DC   49
#define TFT_RST  48

Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

// Bluetooth command to action mapping
const char* getRemoteAction(char cmd) {
  switch (cmd) {
    case 'F': return "Forward";
    case 'B': return "Backward";
    case 'R': return "Right Turn";
    case 'L': return "Left Turn";
    case 'G': return "Fwd Left";
    case 'H': return "Fwd Right";
    case 'I': return "Back Left";
    case 'J': return "Back Right";
    case 'S': return "Stop All";
    case 'Y': return "Sound Horn";
    case 'X': return "Lights ON";
    case 'x': return "Lights OFF";
    default: return "Unknown";
  }
}


// Display dimensions (to be tested)
int displayWidth = 240;
int displayHeight = 320;


// Place drawDrawBotScreen immediately before drawOptionScreen

void drawDrawBotScreen() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextColor(ST77XX_GREEN);
  tft.setTextSize(3);
  tft.setCursor(10, 10);
  tft.println("Draw Bot");
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLUE);
  tft.setTextSize(2);
  tft.setCursor(280, 10);
  tft.print("[X]");

  int y0 = 70;
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(20, y0);
  tft.print("(Your Draw Bot UI here)");
}


#define ENCODER_CLK 2   // s1: Rotary encoder CLK (A)
#define ENCODER_DT  3   // s2: Rotary encoder DT (B)
#define ENCODER_SW  4   // key: Rotary encoder button (SW)


#define MENU_OPTIONS 6
const char* menuOptions[MENU_OPTIONS] = {
  "Radar Demo",
  "Line Follower",
  "Obstacle Avoid",
  "Remote Control",
  "Draw Bot",
  "Settings"
};

// Settings menu state
int settingsSelected = 0; // 0: U/S Distance, 1: Demo Time, 2: Lights, 3: Sounds, 4: [X]
bool settingsEditing = false; // true if editing value
int usDistanceVals[] = {5, 6, 7, 8, 9, 10, 12, 15, 20};
int usDistanceIdx = 0;
int demoTimeVals[] = {10, 20, 30};
int demoTimeIdx = 0;

const char* lightsVals[] = {"Off", "On"};
int lightsIdx = 0;
const char* soundsVals[] = {"Off", "On"};
int soundsIdx = 0;
const char* soundsValue = "Off";
bool soundsChanged = false;

int usDistanceValue = 5;
int demoTimeValue = 10;
const char* lightsValue = "Off";
bool lightsChanged = false;

// Ultrasonic sensor pins (example: HC-SR04)
#define ULTRASONIC_TRIG 5
#define ULTRASONIC_ECHO 6

void setupUltrasonic() {
  pinMode(ULTRASONIC_TRIG, OUTPUT);
  pinMode(ULTRASONIC_ECHO, INPUT);
  digitalWrite(ULTRASONIC_TRIG, LOW); // Ensure trigger is LOW at start
}

long readUltrasonicCM() {
  long sum = 0;
  int valid = 0;
  for (int i = 0; i < 5; i++) {
    digitalWrite(ULTRASONIC_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(ULTRASONIC_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(ULTRASONIC_TRIG, LOW);
    long duration = pulseIn(ULTRASONIC_ECHO, HIGH, 30000); // timeout 30ms
    long distance = duration * 0.034 / 2;
    if (distance > 0 && distance < 400) {
      sum += distance;
      valid++;
    }
    delay(10);
  }
  long avg = valid > 0 ? sum / valid : 0;
  Serial.print("Ultrasonic avg: ");
  Serial.print(avg);
  Serial.println(" cm");
  return avg;
}

volatile int lastClkState = LOW;
int selectedOption = 0;
bool inMenu = true;
bool redrawMenu = true;
bool buttonPressed = false;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 200;
String currentScreen = "menu";
int lastButtonState = HIGH;

void drawMenuHeader() {
  tft.fillRect(0, 0, displayWidth, 60, ST77XX_BLACK);
  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(3);
  tft.setCursor(10, 10);
  tft.println("Robot Car");
}

void drawMenuOption(int idx, bool selected) {
  int y = 70 + idx * 24; // Reduce line spacing from 30 to 24
  tft.fillRect(0, y, displayWidth, 22, ST77XX_BLACK); // Adjust height accordingly
  tft.setTextSize(2);
  tft.setTextColor(selected ? ST77XX_GREEN : ST77XX_WHITE);
  tft.setCursor(10, y);
  tft.print(idx + 1);
  tft.print(". ");
  tft.println(menuOptions[idx]);
}

void drawMenu() {
  drawMenuHeader();
  for (int i = 0; i < MENU_OPTIONS; i++) {
    drawMenuOption(i, i == selectedOption);
  }
}


uint16_t BROWN = 0xA145; // RGB565 for brown
bool usDistanceChanged = false;
bool demoTimeChanged = false;

void drawRemoteControlScreen() {
  // Only update value areas, not the whole screen
  int y0 = 70;
  tft.setTextSize(2);
  // Command Rx value area
  tft.fillRect(180, y0, 120, 28, ST77XX_BLACK);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(180, y0);
  tft.print(remoteCmdRx);
  // Action value area
  tft.fillRect(180, y0 + 40, 120, 28, ST77XX_BLACK);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(180, y0 + 40);
  tft.print(remoteAction);
  // Speed value area
  tft.fillRect(180, y0 + 80, 120, 28, ST77XX_BLACK);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(180, y0 + 80);
  tft.print(remoteSpeed);
}

void drawSettingsRow(int row) {
  int y0 = 70;
  tft.setTextSize(2);
  if (row == 0) {
    tft.fillRect(0, y0, 240, 28, ST77XX_BLACK);
    tft.setTextColor(settingsSelected == 0 && !settingsEditing ? ST77XX_YELLOW : ST77XX_WHITE);
    tft.setCursor(20, y0);
    tft.print("U/S Distance:");
    tft.fillRect(195, y0, 80, 28, ST77XX_BLACK);
    uint16_t valueColor = (settingsSelected == 0 && settingsEditing) ? ST77XX_YELLOW : (usDistanceChanged ? BROWN : ST77XX_CYAN);
    tft.setTextColor(valueColor);
    tft.setCursor(200, y0);
    tft.print(usDistanceVals[usDistanceIdx]);
    tft.print(" cm");
  } else if (row == 1) {
    tft.fillRect(0, y0 + 40, 240, 28, ST77XX_BLACK);
    tft.setTextColor(settingsSelected == 1 && !settingsEditing ? ST77XX_YELLOW : ST77XX_WHITE);
    tft.setCursor(20, y0 + 40);
    tft.print("Demo Time:");
    tft.fillRect(195, y0 + 40, 80, 28, ST77XX_BLACK);
    uint16_t valueColor = (settingsSelected == 1 && settingsEditing) ? ST77XX_YELLOW : (demoTimeChanged ? BROWN : ST77XX_CYAN);
    tft.setTextColor(valueColor);
    tft.setCursor(200, y0 + 40);
    tft.print(demoTimeVals[demoTimeIdx]);
    tft.print(" s");
  } else if (row == 2) {
    tft.fillRect(0, y0 + 80, 240, 28, ST77XX_BLACK);
    tft.setTextColor(settingsSelected == 2 && !settingsEditing ? ST77XX_YELLOW : ST77XX_WHITE);
    tft.setCursor(20, y0 + 80);
    tft.print("Lights:");
    tft.fillRect(195, y0 + 80, 80, 28, ST77XX_BLACK);
    uint16_t valueColor = (settingsSelected == 2 && settingsEditing) ? ST77XX_YELLOW : (lightsChanged ? BROWN : ST77XX_CYAN);
    tft.setTextColor(valueColor);
    tft.setCursor(200, y0 + 80);
    tft.print(lightsVals[lightsIdx]);
  } else if (row == 3) {
    tft.fillRect(0, y0 + 120, 240, 28, ST77XX_BLACK);
    tft.setTextColor(settingsSelected == 3 && !settingsEditing ? ST77XX_YELLOW : ST77XX_WHITE);
    tft.setCursor(20, y0 + 120);
    tft.print("Sounds:");
    tft.fillRect(195, y0 + 120, 80, 28, ST77XX_BLACK);
    uint16_t valueColor = (settingsSelected == 3 && settingsEditing) ? ST77XX_YELLOW : (soundsChanged ? BROWN : ST77XX_CYAN);
    tft.setTextColor(valueColor);
    tft.setCursor(200, y0 + 120);
    tft.print(soundsVals[soundsIdx]);
  }
}

// Obstacle Avoidance screen implementation (must be after all includes, tft, and variable definitions)
void drawObstacleAvoidScreen() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextColor(ST77XX_GREEN);
  tft.setTextSize(3);
  tft.setCursor(10, 10);
  tft.println("Obstacle Avoid");
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLUE);
  tft.setTextSize(2);
  tft.setCursor(280, 10);
  tft.print("[X]");

  int y0 = 70;
  int rowHeight = 32; // Reduce from 40 to 32 to fit all rows
  tft.setTextSize(2);
  // L-Distance
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(20, y0);
  tft.print("Speed:");
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(180, y0);
  tft.print(obsLeftDist);
  // F-Distance
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(20, y0 + rowHeight);
  tft.print("L-Distance:");
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(180, y0 + rowHeight);
  tft.print(obsFrontDist);
  // R-Distance
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(20, y0 + rowHeight * 2);
  tft.print("F-Distance:");
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(180, y0 + rowHeight * 2);
  tft.print(obsRightDist);
  // Action
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(20, y0 + rowHeight * 3);
  tft.print("R-Distance:");
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(180, y0 + rowHeight * 3);
  tft.print(obsRightDist);
  // Action
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(20, y0 + rowHeight * 4);
  tft.print("Action:");
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(180, y0 + rowHeight * 4);
  tft.print(obsAction);
}



void drawOptionScreen(const char* title) {
  if (strcmp(title, "Draw Bot") == 0) {
    drawDrawBotScreen();
    return;
  }
  if (strcmp(title, "Remote Control") == 0) {
    static int lastRemoteSubmenuSelected = -1;
    static bool firstDraw = true;
    int y0 = 70;
    if (firstDraw || lastRemoteSubmenuSelected == -1 || forceRemoteSubmenuRedraw) {
      tft.fillScreen(ST77XX_BLACK);
      tft.setTextColor(ST77XX_GREEN);
      tft.setTextSize(3);
      tft.setCursor(10, 10);
      tft.println("Remote Control");
      tft.setTextColor(ST77XX_WHITE, ST77XX_BLUE);
      tft.setTextSize(2);
      tft.setCursor(280, 10);
      tft.print("[X]");
      tft.setTextSize(2);
      for (int i = 0; i < REMOTE_SUBMENU_OPTIONS; i++) {
        tft.setTextColor(i == remoteSubmenuSelected ? ST77XX_YELLOW : ST77XX_WHITE);
        tft.setCursor(20, y0 + i * 32);
        tft.print(i + 1);
        tft.print(". ");
        tft.println(remoteSubmenuOptions[i]);
      }
      firstDraw = false;
      forceRemoteSubmenuRedraw = false;
    } else if (lastRemoteSubmenuSelected != remoteSubmenuSelected) {
      // Only update highlight for changed rows
      tft.setTextSize(2);
      // Un-highlight previous
      tft.setTextColor(ST77XX_WHITE);
      tft.setCursor(20, y0 + lastRemoteSubmenuSelected * 32);
      tft.print(lastRemoteSubmenuSelected + 1);
      tft.print(". ");
      tft.println(remoteSubmenuOptions[lastRemoteSubmenuSelected]);
      // Highlight current
      tft.setTextColor(ST77XX_YELLOW);
      tft.setCursor(20, y0 + remoteSubmenuSelected * 32);
      tft.print(remoteSubmenuSelected + 1);
      tft.print(". ");
      tft.println(remoteSubmenuOptions[remoteSubmenuSelected]);
    }
    lastRemoteSubmenuSelected = remoteSubmenuSelected;
    return;
  }

  // Submenu screens for Remote Control
  if (currentScreen == "remote_submenu") {
    // If 'Back' is selected, do not draw submenu, just return to main menu
    if (remoteSubmenuSelected == REMOTE_SUBMENU_OPTIONS - 1) {
      currentScreen = "menu";
      tft.fillScreen(ST77XX_BLACK);
      redrawMenu = true;
      return;
    }
    tft.fillScreen(ST77XX_BLACK);
    tft.setTextColor(ST77XX_GREEN);
    tft.setTextSize(3);
    tft.setCursor(10, 10);
    if (remoteSubmenuSelected == 0) {
      tft.println("Bluetooth Mode");
    } else {
      tft.println(remoteSubmenuOptions[remoteSubmenuSelected]);
    }
    tft.setTextColor(ST77XX_WHITE, ST77XX_BLUE);
    tft.setTextSize(2);
    tft.setCursor(280, 10);
    tft.print("[X]");
    int y0 = 70;
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(20, y0);
    tft.print("Command Rx:");
    tft.setCursor(20, y0 + 40);
    tft.print("Action:");
    tft.setCursor(20, y0 + 80);
    tft.print("Speed:");
    // Draw values for Bluetooth, RF, or Infrared
    if (remoteSubmenuSelected == 0) {
      drawRemoteControlScreen();
    } else {
      // Placeholders for RF and Infrared
      tft.fillRect(180, y0, 120, 28, ST77XX_BLACK);
      tft.setTextColor(ST77XX_CYAN);
      tft.setCursor(180, y0);
      tft.print("---");
      tft.fillRect(180, y0 + 40, 120, 28, ST77XX_BLACK);
      tft.setTextColor(ST77XX_CYAN);
      tft.setCursor(180, y0 + 40);
      tft.print("---");
      tft.fillRect(180, y0 + 80, 120, 28, ST77XX_BLACK);
      tft.setTextColor(ST77XX_CYAN);
      tft.setCursor(180, y0 + 80);
      tft.print("---");
    }
    return;
  }
  if (strcmp(title, "Obstacle Avoid") == 0) {
    drawObstacleAvoidScreen();
    return;
  }
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextColor(ST77XX_GREEN);
  tft.setTextSize(3);
  tft.setCursor(10, 10);
  tft.println(title);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLUE);
  tft.setTextSize(2);
  const char* closeLabel = "[X]";
  tft.setCursor(280, 10);
  tft.print(closeLabel);

  if (strcmp(title, "Settings") == 0) {
    drawSettingsRow(0);
    drawSettingsRow(1);
    drawSettingsRow(2);
    drawSettingsRow(3);
    tft.setTextColor(settingsSelected == 4 ? ST77XX_YELLOW : ST77XX_WHITE, ST77XX_BLUE);
    tft.setCursor(280, 10);
    tft.print(closeLabel);
    return;
  }

  // If Radar Demo, show radar graphics
  if (strcmp(title, "Radar Demo") == 0) {
    // ...existing code for radar...
    int centerX = 160;
    int centerY = 220;
    int maxRadius = min(centerX, centerY) - 5;
    int ringDists[] = {10, 20, 30, 40, 60, 90, 120};
    int nRings = sizeof(ringDists)/sizeof(ringDists[0]);
    int maxDist = ringDists[nRings-1];
    for (int i = 0; i < nRings; i++) {
      int r = (float)ringDists[i] / maxDist * maxRadius;
      for (int a = 0; a <= 180; a++) {
        float rad = a * 3.14159 / 180.0;
        int x = centerX + cos(rad) * r;
        int y = centerY - sin(rad) * r;
        tft.drawPixel(x, y, ST77XX_GREEN);
      }
      tft.setTextColor(ST77XX_GREEN);
      tft.setTextSize(1);
      int labelX, labelY;
      if (i % 3 == 0) {
        labelX = centerX + r + 8;
        labelY = centerY + 8;
      } else if (i % 3 == 1) {
        labelX = centerX - r - 28;
        labelY = centerY + 8;
      } else {
        labelX = centerX - 10;
        labelY = centerY + r + 8;
      }
      tft.setCursor(labelX, labelY);
      tft.print(ringDists[i]);
      tft.print("cm");
    }
    for (int a = 0; a <= 180; a += 30) {
      float rad = a * 3.14159 / 180.0;
      int x2 = centerX + cos(rad) * maxRadius;
      int y2 = centerY - sin(rad) * maxRadius;
      tft.drawLine(centerX, centerY, x2, y2, ST77XX_DARKGREEN);
    }
  }
}

void setup() {
  panServo.detach();
  setupUltrasonic();
  Serial.begin(115200);
  Serial1.begin(9600); // Bluetooth module on Serial1 (TX1=18, RX1=19)
  delay(1000);

  // Initialize TFT
  tft.init(displayWidth, displayHeight); // 320, 240
  tft.setRotation(3);  // Adjust if needed  
  tft.setTextWrap(false);
  // Fill screen black
  tft.fillScreen(ST77XX_BLACK);

  // Set up LED pins
  pinMode(FRONT_LEFT_LED_PIN, OUTPUT);
  pinMode(FRONT_RIGHT_LED_PIN, OUTPUT);
  pinMode(BACK_LEFT_LED_PIN, OUTPUT);
  pinMode(BACK_RIGHT_LED_PIN, OUTPUT);
  digitalWrite(FRONT_LEFT_LED_PIN, LOW);
  digitalWrite(FRONT_RIGHT_LED_PIN, LOW);
  digitalWrite(BACK_LEFT_LED_PIN, LOW);
  digitalWrite(BACK_RIGHT_LED_PIN, LOW);

  pinMode(ENCODER_CLK, INPUT);
  pinMode(ENCODER_DT, INPUT);
  pinMode(ENCODER_SW, INPUT_PULLUP);
  lastClkState = digitalRead(ENCODER_CLK);
  lastButtonState = digitalRead(ENCODER_SW);
  drawMenu();
  Serial.println("Displayed: Robot Car menu");
}

// Radar dot storage (global scope for sweep clearing)
float dotAngles[400];
int dotRadii[400];
int dotColors[400];
int dotCount = 0;

void loop() {
        // --- Bluetooth Serial1 handling for Remote Control ---
        // static char lastRemoteCmd = '\0';
        if (currentScreen == "remote_submenu" && remoteSubmenuSelected == 0) {
          if (Serial1.available()) {
            char cmd = Serial1.read();
            Serial.print("Received cmd: ");
            Serial.print(cmd);
            Serial.print(" (0x");
            Serial.print((int)cmd, HEX);
            Serial.println(")");
            // Only respond to light commands if Lights setting is "On"
            if (cmd >= 32 && cmd <= 126) {
              if (cmd >= '0' && cmd <= '9') {
                int speedVal = (((cmd - '0') * 255) + 4) / 9;
                snprintf(remoteSpeed, sizeof(remoteSpeed), "%d", speedVal);
                snprintf(remoteCmdRx, sizeof(remoteCmdRx), "%c", cmd);
                strncpy(remoteAction, "Speed Set", sizeof(remoteAction));
                remoteAction[sizeof(remoteAction)-1] = '\0';
                // Car is moving: Only front LEDs ON, back LEDs OFF
                if (strcmp(lightsValue, "On") == 0) {
                  digitalWrite(FRONT_LEFT_LED_PIN, HIGH);
                  digitalWrite(FRONT_RIGHT_LED_PIN, HIGH);
                  digitalWrite(BACK_LEFT_LED_PIN, LOW);
                  digitalWrite(BACK_RIGHT_LED_PIN, LOW);
                  stopBlinking = false;
                  blinkRight = false;
                  blinkLeft = false;
                }
                drawRemoteControlScreen();
              } else {
                const char* action = getRemoteAction(cmd);
                snprintf(remoteCmdRx, sizeof(remoteCmdRx), "%c", cmd);
                strncpy(remoteAction, action, sizeof(remoteAction));
                remoteAction[sizeof(remoteAction)-1] = '\0';
                // Handle light commands and car actions
                if (strcmp(lightsValue, "On") == 0) {
                  if (cmd == 'X') { // Lights ON
                    digitalWrite(FRONT_LEFT_LED_PIN, HIGH);
                    digitalWrite(FRONT_RIGHT_LED_PIN, HIGH);
                    digitalWrite(BACK_LEFT_LED_PIN, HIGH);
                    digitalWrite(BACK_RIGHT_LED_PIN, HIGH);
                    ledsOn = true;
                  } else if (cmd == 'x') { // Lights OFF
                    digitalWrite(FRONT_LEFT_LED_PIN, LOW);
                    digitalWrite(FRONT_RIGHT_LED_PIN, LOW);
                    digitalWrite(BACK_LEFT_LED_PIN, LOW);
                    digitalWrite(BACK_RIGHT_LED_PIN, LOW);
                    ledsOn = false;
                  } else if (cmd == 'S') { // Stop: blink back LEDs
                    stopBlinking = true;
                    blinkRight = false;
                    blinkLeft = false;
                  } else if (cmd == 'R') { // Right turn: blink right LEDs
                    stopBlinking = false;
                    blinkRight = true;
                    blinkLeft = false;
                  } else if (cmd == 'L') { // Left turn: blink left LEDs
                    stopBlinking = false;
                    blinkRight = false;
                    blinkLeft = true;
                  } else if (cmd == 'F' || cmd == 'G' || cmd == 'H') { // Forward or forward turns
                    // Only front LEDs ON
                    digitalWrite(FRONT_LEFT_LED_PIN, HIGH);
                    digitalWrite(FRONT_RIGHT_LED_PIN, HIGH);
                    digitalWrite(BACK_LEFT_LED_PIN, LOW);
                    digitalWrite(BACK_RIGHT_LED_PIN, LOW);
                    stopBlinking = false;
                    blinkRight = false;
                    blinkLeft = false;
                  } else if (cmd == 'B' || cmd == 'I' || cmd == 'J') { // Backward or back turns
                    // Only front LEDs ON (back LEDs OFF)
                    digitalWrite(FRONT_LEFT_LED_PIN, HIGH);
                    digitalWrite(FRONT_RIGHT_LED_PIN, HIGH);
                    digitalWrite(BACK_LEFT_LED_PIN, LOW);
                    digitalWrite(BACK_RIGHT_LED_PIN, LOW);
                    stopBlinking = false;
                    blinkRight = false;
                    blinkLeft = false;
                  }
                }
                drawRemoteControlScreen();
              }
            } else {
              Serial.println("Ignored non-printable character from Serial1");
            }
          }
        }
      // Start panning when entering Radar Demo, stop when leaving
      bool inRadarDemo = (currentScreen == "option" && selectedOption == 0);
      // static bool wasInRadarDemo = false;
      if (inRadarDemo && !panning) {
        panServo.attach(PAN_SERVO_PIN);
        panAngle = 0;
        panStep = 1;
        panning = true;
      } else if (!inRadarDemo && panning) {
        // Home the pan servo every time we exit radar demo, regardless of how
        panServo.attach(PAN_SERVO_PIN);
        panServo.write(90); // Home position
        delay(600); // Give more time for servo to reach
        panServo.detach();
        // Clear the distance value area (top-right)
        tft.fillRect(240, 25, 60, 20, ST77XX_BLACK);
        panning = false;
      }
      // wasInRadarDemo = inRadarDemo;

      // Sweep servo if panning (smooth, small steps)
      static unsigned long lastPanUpdate = 0;
      if (panning && millis() - lastPanUpdate > 10) { // Reduce from 25 to 10 ms
        lastPanUpdate = millis();
        panServo.write(panAngle);
        panAngle += 5 * panStep; // 5-degree step
        if (panAngle >= 180) { panAngle = 180; panStep = -panStep; }
        if (panAngle <= 0)   { panAngle = 0;   panStep = -panStep; }
      }
    static unsigned long lastRadarUpdate = 0;
  int clkState = digitalRead(ENCODER_CLK);
  int dtState = digitalRead(ENCODER_DT);
  int buttonState = digitalRead(ENCODER_SW);

  static int prevSelectedOption = 0;

  // Only scan and display radar if option screen is active and Radar Demo is selected (option 0)
  static bool lastRadarScreen = false;
  bool radarScreen = (currentScreen == "option" && selectedOption == 0);
  if (radarScreen) {
    int centerX = 160;
    int centerY = 220;
    int maxRadius = min(centerX, centerY) - 5;
    int ringDists[] = {10, 20, 30, 40, 60, 90, 120};
    int nRings = sizeof(ringDists)/sizeof(ringDists[0]);
    int maxDist = ringDists[nRings-1];
    // Redraw radar area if just entered or on sweep reversal
    static bool sweepDirection = true; // true: left-to-right (180->360), false: right-to-left (360->180)
    // static int lastAngle = -1; // Remove unused variable
    static int lastSweepDirection = true;
    if (!lastRadarScreen || sweepDirection != lastSweepDirection) {
      // Redraw background, title, and close label
      tft.fillScreen(ST77XX_BLACK);
      tft.setTextColor(ST77XX_GREEN);
      tft.setTextSize(3);
      tft.setCursor(10, 10);
      tft.println("Radar Demo");
      tft.setTextColor(ST77XX_WHITE, ST77XX_BLUE);
      tft.setTextSize(2);
      tft.setCursor(280, 10);
      tft.print("[X]");
      // Redraw semi-circular rings (0° to 180°) everywhere
      for (int i = 0; i < nRings; i++) {
        int r = (float)ringDists[i] / maxDist * maxRadius;
        for (int a = 0; a <= 180; a++) {
          float rad = a * 3.14159 / 180.0;
          int x = centerX + cos(rad) * r;
          int y = centerY - sin(rad) * r;
          tft.drawPixel(x, y, ST77XX_GREEN);
        }
        tft.setTextColor(ST77XX_GREEN);
        tft.setTextSize(1);
        int labelX, labelY;
        if (i % 3 == 0) {
          labelX = centerX + r + 8;
          labelY = centerY + 8;
        } else if (i % 3 == 1) {
          labelX = centerX - r - 28;
          labelY = centerY + 8;
        } else {
          labelX = centerX - 10;
          labelY = centerY + r + 8;
        }
        tft.setCursor(labelX, labelY);
        tft.print(ringDists[i]);
        tft.print("cm");
      }
      for (int a = 0; a <= 180; a += 30) {
        float rad = a * 3.14159 / 180.0;
        int x2 = centerX + cos(rad) * maxRadius;
        int y2 = centerY - sin(rad) * maxRadius;
        tft.drawLine(centerX, centerY, x2, y2, ST77XX_DARKGREEN);
      }
    }
    // Always refresh the grid after a full sweep
    if (sweepDirection != lastSweepDirection) {
      // Clear all radar dots at the start of every sweep
      dotCount = 0;
      // Redraw the entire radar screen to clear all dots and sweep artifacts
      tft.fillScreen(ST77XX_BLACK);
      tft.setTextColor(ST77XX_GREEN);
      tft.setTextSize(3);
      tft.setCursor(10, 10);
      tft.println("Radar Demo");
      tft.setTextColor(ST77XX_WHITE, ST77XX_BLUE);
      tft.setTextSize(2);
      tft.setCursor(280, 10);
      tft.print("[X]");
      for (int i = 0; i < nRings; i++) {
        int r = (float)ringDists[i] / maxDist * maxRadius;
        for (int a = 0; a <= 180; a++) {
          float rad = a * 3.14159 / 180.0;
          int x = centerX + cos(rad) * r;
          int y = centerY - sin(rad) * r;
          tft.drawPixel(x, y, ST77XX_GREEN);
        }
        tft.setTextColor(ST77XX_GREEN);
        tft.setTextSize(1);
        int labelX, labelY;
        if (i % 3 == 0) {
          labelX = centerX + r + 8;
          labelY = centerY + 8;
        } else if (i % 3 == 1) {
          labelX = centerX - r - 28;
          labelY = centerY + 8;
        } else {
          labelX = centerX - 10;
          labelY = centerY + r + 8;
        }
        tft.setCursor(labelX, labelY);
        tft.print(ringDists[i]);
        tft.print("cm");
      }
      for (int a = 0; a <= 180; a += 30) {
        float rad = a * 3.14159 / 180.0;
        int x2 = centerX + cos(rad) * maxRadius;
        int y2 = centerY - sin(rad) * maxRadius;
        tft.drawLine(centerX, centerY, x2, y2, ST77XX_DARKGREEN);
      }
    }
    // Calculate sweep angle (semi-circle: 0° to 180° matches servo pan)
    float angle = panAngle; // panAngle: 0 (left) to 180 (right)
    float rad = angle * 3.14159 / 180.0;
    int sweepX = centerX + cos(rad) * maxRadius;
    int sweepY = centerY - sin(rad) * maxRadius;
    // Erase previous sweep line by drawing over it with black, using previous panAngle
    static int lastPanAngle = -1;
    if (lastPanAngle != -1 && lastPanAngle != panAngle) {
      float lastRad = lastPanAngle * 3.14159 / 180.0;
      int lx = centerX + cos(lastRad) * maxRadius;
      int ly = centerY - sin(lastRad) * maxRadius;
      // Erase all 4 lines for thickness
      for (int offset = 0; offset < 4; offset++) {
        tft.drawLine(centerX+offset, centerY, lx+offset, ly, ST77XX_BLACK);
      }
      // Redraw grid/rings/labels/angle lines to restore any overwritten parts
      for (int i = 0; i < nRings; i++) {
        int r = (float)ringDists[i] / maxDist * maxRadius;
        for (int a = 0; a <= 180; a++) {
          float rad = a * 3.14159 / 180.0;
          int x = centerX + cos(rad) * r;
          int y = centerY - sin(rad) * r;
          tft.drawPixel(x, y, ST77XX_GREEN);
        }
        tft.setTextColor(ST77XX_GREEN);
        tft.setTextSize(1);
        int labelX, labelY;
        if (i % 3 == 0) {
          labelX = centerX + r + 8;
          labelY = centerY + 8;
        } else if (i % 3 == 1) {
          labelX = centerX - r - 28;
          labelY = centerY + 8;
        } else {
          labelX = centerX - 10;
          labelY = centerY + r + 8;
        }
        tft.setCursor(labelX, labelY);
        tft.print(ringDists[i]);
        tft.print("cm");
      }
      for (int a = 0; a <= 180; a += 30) {
        float gridRad = a * 3.14159 / 180.0;
        int x2 = centerX + cos(gridRad) * maxRadius;
        int y2 = centerY - sin(gridRad) * maxRadius;
        tft.drawLine(centerX, centerY, x2, y2, ST77XX_DARKGREEN);
      }
    }
    // Draw new sweep line (thicker)
    for (int offset = 0; offset < 4; offset++) {
      tft.drawLine(centerX+offset, centerY, sweepX+offset, sweepY, ST77XX_YELLOW);
    }
    lastPanAngle = panAngle;
    lastRadarScreen = true;
    // On direction change, clear dots (handled above with global dotCount)
    // Detect sweep direction change (at ends)
    if (panAngle <= 1) sweepDirection = true;
    if (panAngle >= 179) sweepDirection = false;
    lastSweepDirection = sweepDirection;
    // Update ultrasonic reading and plot dot at measured distance
    static long lastDistance = 0;
    if (millis() - lastRadarUpdate > 300) {
      lastRadarUpdate = millis();
      // Take at least 10 sensor readings and average, sample button during this
      // long sum = 0; // Remove unused variable
      // int valid = 0; // Remove unused variable
      long sumAll = 0;
      int validAll = 0;
      for (int i = 0; i < 5; i++) {
        long d = readUltrasonicCM();
        if (d > 0 && d < 400) {
          sumAll += d;
          validAll++;
        }
        // Sample encoder button during sensor averaging
        int buttonStateNow = digitalRead(ENCODER_SW);
        if (buttonStateNow == LOW && lastButtonState == HIGH && (millis() - lastDebounceTime) > debounceDelay) {
          lastDebounceTime = millis();
          if (currentScreen == "menu") {
            currentScreen = "option";
            drawOptionScreen(menuOptions[selectedOption]);
          } else if (currentScreen == "option") {
            currentScreen = "menu";
            tft.fillScreen(ST77XX_BLACK);
            // Clear distance value area multiple times to ensure no remnants
            for (int i = 0; i < 3; i++) {
              tft.fillRect(240, 25, 60, 20, ST77XX_BLACK);
            }
            // Clear all radar dots by resetting dotCount
            dotCount = 0;
            redrawMenu = true;
          }
        }
        lastButtonState = buttonStateNow;
        delay(10);
      }
      long distance = (validAll > 0) ? (sumAll / validAll) : 0;
      lastDistance = distance;
      // Plot only if within maxDist
      if (distance > 0 && distance <= maxDist) {
        int r = (float)distance / maxDist * maxRadius;
        int dotX = centerX + cos(rad) * r;
        int dotY = centerY - sin(rad) * r;
        uint16_t dotColor;
        if (distance < 30) dotColor = ST77XX_RED;
        else if (distance < 60) dotColor = 0xFFE0; // Amber (yellow)
        else dotColor = ST77XX_GREEN;
        tft.fillCircle(dotX, dotY, 5, dotColor);
        if (dotCount < 400) {
          dotAngles[dotCount] = angle;
          dotRadii[dotCount] = r;
          dotColors[dotCount] = dotColor;
          dotCount++;
        }
      }
    }
    // Always display measured distance at (240, 30), even if > maxDist
    // Clear previous value area before updating (handles digit count changes)
    tft.fillRect(240, 25, 80, 24, ST77XX_BLACK); // Increased width and height
    tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    tft.setTextSize(2);
    tft.setCursor(240, 30);
    tft.print(lastDistance);
    tft.print(" cm");
  } else {
    lastRadarScreen = false;
  }

  if (currentScreen == "menu") {
    // Rotary encoder rotation only in menu
    if (clkState != lastClkState) {
      if (clkState == HIGH) {
        prevSelectedOption = selectedOption;
        if (dtState == LOW) {
          selectedOption++;
          if (selectedOption >= MENU_OPTIONS) selectedOption = 0;
        } else {
          selectedOption--;
          if (selectedOption < 0) selectedOption = MENU_OPTIONS - 1;
        }
        // Only update changed lines
        drawMenuOption(prevSelectedOption, false);
        drawMenuOption(selectedOption, true);
      }
      lastClkState = clkState;
    }
  }

  // Rotary encoder for Remote Control submenu
  if (currentScreen == "option" && selectedOption == 3) {
    if (clkState != lastClkState) {
      if (clkState == HIGH) {
        // int prevSel = remoteSubmenuSelected;
        if (dtState == LOW) {
          remoteSubmenuSelected++;
          if (remoteSubmenuSelected >= REMOTE_SUBMENU_OPTIONS) remoteSubmenuSelected = 0;
        } else {
          remoteSubmenuSelected--;
          if (remoteSubmenuSelected < 0) remoteSubmenuSelected = REMOTE_SUBMENU_OPTIONS - 1;
        }
        drawOptionScreen("Remote Control");
      }
      lastClkState = clkState;
    }
  }
  // Ignore rotary encoder turns in Bluetooth, RF, IR screens
  if (currentScreen == "remote_submenu") {
    lastClkState = clkState;
  }


  // Encoder button press (with debounce)
  if (buttonState == LOW && lastButtonState == HIGH && (millis() - lastDebounceTime) > debounceDelay) {
    lastDebounceTime = millis();
    if (currentScreen == "menu") {
      // Enter option screen
      currentScreen = "option";
      drawOptionScreen(menuOptions[selectedOption]);
    } else if (currentScreen == "option") {
      // If in Remote Control, enter submenu
      if (selectedOption == 3) {
        currentScreen = "remote_submenu";
        forceRemoteSubmenuRedraw = true;
        drawOptionScreen(remoteSubmenuOptions[remoteSubmenuSelected]);
      } else if (selectedOption == 5) {
        // If in Settings menu, handle sub-option logic
        if (!settingsEditing) {
          if (settingsSelected < 4) {
            settingsEditing = true;
            drawSettingsRow(settingsSelected);
          } else {
            currentScreen = "menu";
            tft.fillScreen(ST77XX_BLACK);
            redrawMenu = true;
          }
        } else {
          if (settingsSelected == 0) {
            usDistanceValue = usDistanceVals[usDistanceIdx];
            Serial.print("U/S Distance set to: ");
            Serial.print(usDistanceValue);
            Serial.println(" cm");
            usDistanceChanged = true;
            drawSettingsRow(0);
          } else if (settingsSelected == 1) {
            demoTimeValue = demoTimeVals[demoTimeIdx];
            Serial.print("Demo Time set to: ");
            Serial.print(demoTimeValue);
            Serial.println(" s");
            demoTimeChanged = true;
            drawSettingsRow(1);
          } else if (settingsSelected == 2) {
                      } else if (settingsSelected == 3) {
                        soundsValue = soundsVals[soundsIdx];
                        Serial.print("Sounds set to: ");
                        Serial.println(soundsValue);
                        soundsChanged = true;
                        drawSettingsRow(3);
            lightsValue = lightsVals[lightsIdx];
            Serial.print("Lights set to: ");
            Serial.println(lightsValue);
            lightsChanged = true;
            drawSettingsRow(2);
          }
          settingsEditing = false;
          settingsSelected++;
          if (settingsSelected > 4) settingsSelected = 4;
          if (settingsSelected < 4)
            drawSettingsRow(settingsSelected);
          tft.setTextColor(settingsSelected == 4 ? ST77XX_YELLOW : ST77XX_WHITE, ST77XX_BLUE);
          tft.setCursor(280, 10);
          tft.print("[X]");
        }
      } else {
        if (selectedOption == 0) {
          panServo.attach(PAN_SERVO_PIN);
          panServo.write(90);
          delay(300);
          panServo.detach();
        }
        currentScreen = "menu";
        tft.fillScreen(ST77XX_BLACK);
        redrawMenu = true;
      }
    } else if (currentScreen == "remote_submenu") {
      // If 'Back' is selected, exit to main menu
      if (remoteSubmenuSelected == REMOTE_SUBMENU_OPTIONS - 1) {
        currentScreen = "menu";
        tft.fillScreen(ST77XX_BLACK);
        redrawMenu = true;
      } else {
        // Button in submenu returns to Remote Control menu
        currentScreen = "option";
        drawOptionScreen("Remote Control");
      }
    }
  }
  lastButtonState = buttonState;

  // Settings menu rotary encoder logic
  if (currentScreen == "option" && selectedOption == 5) {
    // Only handle encoder in settings
    if (clkState != lastClkState) {
      if (clkState == HIGH) {
        if (!settingsEditing) {
          // Move between sub-options
          int prevSel = settingsSelected;
          if (dtState == LOW) {
            settingsSelected++;
            if (settingsSelected > 4) settingsSelected = 0;
          } else {
            settingsSelected--;
            if (settingsSelected < 0) settingsSelected = 4;
          }
          // Redraw only changed rows and [X]
          if (prevSel < 4) drawSettingsRow(prevSel);
          if (settingsSelected < 4) drawSettingsRow(settingsSelected);
          tft.setTextColor(settingsSelected == 4 ? ST77XX_YELLOW : ST77XX_WHITE, ST77XX_BLUE);
          tft.setCursor(280, 10);
          tft.print("[X]");
        } else {
          // Edit value for selected sub-option
          if (settingsSelected == 0) {
            if (dtState == LOW) {
              usDistanceIdx++;
              if (usDistanceIdx >= (int)(sizeof(usDistanceVals)/sizeof(usDistanceVals[0]))) usDistanceIdx = 0;
            } else {
              usDistanceIdx--;
              if (usDistanceIdx < 0) usDistanceIdx = (sizeof(usDistanceVals)/sizeof(usDistanceVals[0]))-1;
            }
            drawSettingsRow(0);
          } else if (settingsSelected == 1) {
            if (dtState == LOW) {
              demoTimeIdx++;
              if (demoTimeIdx >= (int)(sizeof(demoTimeVals)/sizeof(demoTimeVals[0]))) demoTimeIdx = 0;
            } else {
              demoTimeIdx--;
              if (demoTimeIdx < 0) demoTimeIdx = (sizeof(demoTimeVals)/sizeof(demoTimeVals[0]))-1;
            }
            drawSettingsRow(1);
          } else if (settingsSelected == 2) {
            if (dtState == LOW) {
              lightsIdx++;
              if (lightsIdx >= 2) lightsIdx = 0;
            } else {
              lightsIdx--;
              if (lightsIdx < 0) lightsIdx = 1;
            }
            drawSettingsRow(2);
          } else if (settingsSelected == 3) {
            if (dtState == LOW) {
              soundsIdx++;
              if (soundsIdx >= 2) soundsIdx = 0;
            } else {
              soundsIdx--;
              if (soundsIdx < 0) soundsIdx = 1;
            }
            drawSettingsRow(3);
          }
        }
      }
      lastClkState = clkState;
    }
  }

  // Redraw menu if needed
  if (currentScreen == "menu" && redrawMenu) {
    for (int i = 0; i < 3; i++) {
      tft.fillRect(240, 25, 80, 24, ST77XX_BLACK); // Increased width and height
    }
    drawMenu();
    redrawMenu = false;
  }

  // --- LED Blinking Logic ---
  if (strcmp(lightsValue, "On") == 0) {
    unsigned long now = millis();
    if (stopBlinking) {
      if (now - lastBlinkTime > 300) { // 300ms blink
        lastBlinkTime = now;
        blinkState = !blinkState;
        digitalWrite(BACK_LEFT_LED_PIN, blinkState ? HIGH : LOW);
        digitalWrite(BACK_RIGHT_LED_PIN, blinkState ? HIGH : LOW);
        // Front LEDs OFF during stop
        digitalWrite(FRONT_LEFT_LED_PIN, LOW);
        digitalWrite(FRONT_RIGHT_LED_PIN, LOW);
      }
    } else if (blinkRight) {
      if (now - lastBlinkTime > 300) {
        lastBlinkTime = now;
        blinkState = !blinkState;
        digitalWrite(FRONT_RIGHT_LED_PIN, blinkState ? HIGH : LOW);
        digitalWrite(BACK_RIGHT_LED_PIN, blinkState ? HIGH : LOW);
        // Other LEDs OFF
        digitalWrite(FRONT_LEFT_LED_PIN, LOW);
        digitalWrite(BACK_LEFT_LED_PIN, LOW);
      }
    } else if (blinkLeft) {
      if (now - lastBlinkTime > 300) {
        lastBlinkTime = now;
        blinkState = !blinkState;
        digitalWrite(FRONT_LEFT_LED_PIN, blinkState ? HIGH : LOW);
        digitalWrite(BACK_LEFT_LED_PIN, blinkState ? HIGH : LOW);
        // Other LEDs OFF
        digitalWrite(FRONT_RIGHT_LED_PIN, LOW);
        digitalWrite(BACK_RIGHT_LED_PIN, LOW);
      }
    }
  }

  delay(10);
}