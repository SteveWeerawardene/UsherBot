/*
- UsherBot_v3 - ESP-MAIN CONTROLLER (battery monitoring removed)
- Board: ESP32 DevKit V1 (30-Pin) | Power: 5V Buck -> VIN
- Role: BTS7960 Drive, HC-020K Encoders, PCF8574T Line Array + IR Power Control (GPIO 16),
-       E18-D80NK Obstacles, Dual E-Stop, HX711 Tray Load Cell,
-       & Channel-1 ESP-NOW link to ESP-AUX (Matched to AUX 0xA7 Protocol)
 *
- No ESP-CAM any more. ESP-AUX hosts the Wi-Fi hotspot + website and relays the website's
- commands here over ESP-NOW (channel 1). ESP-MAIN only talks to ESP-AUX.
 *
- Libraries: HX711 (bogde), Preferences (built in)
 *
- Load cell calibration (Serial Monitor, 115200, newline):
-     tare          -> zero the scale now (tray empty)
-     cal 500       -> put a known 500 g on the tray, then type this; factor is saved to flash
-     raw           -> print raw HX711 counts
 */

#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <Preferences.h>
#include <HX711.h>

// Set to true once your Normally-Closed E-Stop switch is wired between GPIO 4 and GND
#define ENABLE_SOFTWARE_ESTOP false

// --- WIRELESS PEER (REPLACE with your ESP-AUX MAC, printed in AUX's Serial Monitor at boot) ---
const uint8_t WIFI_CHANNEL = 1;     // must equal WIFI_CHANNEL in the AUX sketch (the AUX hotspot channel)
uint8_t espAuxMacAddress[] = {0x20, 0x9B, 0xA9, 0x99, 0x58, 0x78};

// --- MASTER PINOUT (ESP-MAIN) ---
const int LEFT_LPWM  = 25;
const int LEFT_RPWM  = 26;
const int RIGHT_LPWM = 32;
const int RIGHT_RPWM = 33;
const int MOTORS_EN  = 27;  // Shared Enable via E-Stop NC Pole 1

const int ENCODER_LEFT_PIN  = 34;
const int ENCODER_RIGHT_PIN = 35;

const int I2C_SDA_PIN      = 21;
const int I2C_SCL_PIN      = 22;
const uint8_t PCF8574_ADDR = 0x20;
const int LINE_IR_EN_PIN   = 16;  // MD0167 IR Pin (HIGH = Emitters ON in Auto, LOW = OFF in Web)

const int OBSTACLE_LEFT_PIN  = 14;
const int OBSTACLE_RIGHT_PIN = 13;
const int ESTOP_SENSE_PIN    = 4;

// HX711 load cell amplifier (GPIO 18 / 19 were free; both avoid strapping pins)
const int HX711_DT_PIN  = 19;   // data  (input)
const int HX711_SCK_PIN = 18;   // clock (output)

// --- ENCODER & ODOMETRY ---
volatile unsigned long leftTicks  = 0;
volatile unsigned long rightTicks = 0;
unsigned long prevLeftTicks  = 0;
unsigned long prevRightTicks = 0;

const float TICKS_PER_REV = 20.0;
const float WHEEL_CIRCUMFERENCE_CM = 7.0 * PI;

float leftRPM = 0.0;
float rightRPM = 0.0;
float robotSpeedCmPerSec = 0.0;
float totalDistanceMeters = 0.0;

IRAM_ATTR void leftEncoderISR()  { leftTicks++; }
IRAM_ATTR void rightEncoderISR() { rightTicks++; }

// --- WEBSITE DRIVE SPEEDS (PWM 0-255) ---
const int WEB_DRIVE_PWM = 150;   // forward / backward
const int WEB_TURN_PWM  = 120;   // spin left / right

// --- LOAD DETECTION THRESHOLD (GRAMS) ---
const float TRAY_LOAD_THRESHOLD_G = 50.0f;

// --- ESP-NOW PACKET STRUCTURES (Matched identically to ESP-AUX) ---
#define PACKET_MAGIC 0xA7
enum DriveDir   : uint8_t { DIR_STOP = 0, DIR_FORWARD = 1, DIR_BACKWARD = 2, DIR_LEFT = 3, DIR_RIGHT = 4 };
enum RobotState : uint8_t { ST_IDLE = 0, ST_FOLLOWING = 1, ST_MANUAL = 2, ST_OBSTACLE = 3, ST_MARKER = 4, ST_LINE_LOST = 5, ST_LINK_LOST = 6 };

typedef struct __attribute__((packed)) {       // AUX -> MAIN (3 bytes)
  uint8_t magic;
  bool    autoMode;
  uint8_t driveDir;
} AuxToMainPacket;

typedef struct __attribute__((packed)) {       // MAIN -> AUX (10 bytes)
  uint8_t magic;
  bool    autoMode;
  uint8_t state;
  bool    hasLoad;
  bool    obstacle;
  uint8_t irBits;
  float   loadReading;
} MainToAuxPacket;

MainToAuxPacket telemetryPacket;

// --- LOAD CELL (HX711) ---
HX711 scale;
Preferences prefs;
float loadScaleFactor = 1.0f;        // raw counts per gram (set by "cal")
bool  loadCalibrated  = false;
long  loadOffset      = 0;           // raw counts at zero (set by tare)
long  lastRawLoad     = 0;
float rawLoadAvg      = 0;           // smoothed raw, used by "cal"
float weightFiltered  = 0;
bool  weightFilterInit = false;
volatile bool tareRequested = false; // set by serial / boot
bool  taring = false;
long  tareSum = 0;
int   tareCount = 0;
const int TARE_SAMPLES = 10;         // ~1 s at 10 SPS, done without blocking the loop
String serialLine = "";

// --- CROSS-CORE STATE VARIABLES ---
volatile int targetLeftSpeed   = 0;
volatile int targetRightSpeed  = 0;
volatile unsigned long lastRecvTime = 0;       // last packet from AUX
volatile float latestTrayWeightG = 0.0;
volatile uint8_t currentDriveMode = 0;         // 0 = Manual, 1 = Auto Line Follow
volatile bool hardEStopActive = false;
volatile bool softEStopActive = false;
volatile bool eStopTriggered  = false;
volatile bool immediateTelemRequested = false;

int currentLeftSpeed  = 0;
int currentRightSpeed = 0;
uint8_t lineSensorByte = 0x00;
bool obstacleLeftBlocked  = false;
bool obstacleRightBlocked = false;

// --- RAMPING ---
const int RAMP_STEP          = 5;
const int OBSTACLE_RAMP_STEP = 15;
const unsigned long RAMP_INTERVAL_MS = 10;
unsigned long lastRampTime = 0;

unsigned long lastTelemetryTime = 0;
const unsigned long TELEMETRY_INTERVAL_MS = 200;
unsigned long lastSerialPrintTime = 0;

// --- MOTOR HELPERS ---
void setLeftMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    analogWrite(LEFT_LPWM, 0);
    analogWrite(LEFT_RPWM, speed);
  } else if (speed < 0) {
    analogWrite(LEFT_RPWM, 0);
    analogWrite(LEFT_LPWM, -speed);
  } else {
    analogWrite(LEFT_RPWM, 0);
    analogWrite(LEFT_LPWM, 0);
  }
}

void setRightMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    analogWrite(RIGHT_LPWM, 0);
    analogWrite(RIGHT_RPWM, speed);
  } else if (speed < 0) {
    analogWrite(RIGHT_RPWM, 0);
    analogWrite(RIGHT_LPWM, -speed);
  } else {
    analogWrite(RIGHT_RPWM, 0);
    analogWrite(RIGHT_LPWM, 0);
  }
}

void stopRobot() {
  targetLeftSpeed = targetRightSpeed = 0;
  currentLeftSpeed = currentRightSpeed = 0;
  setLeftMotor(0);
  setRightMotor(0);
}

// Website D-pad -> wheel targets
void applyWebDrive(uint8_t dir) {
  switch (dir) {
    case DIR_FORWARD:  targetLeftSpeed =  WEB_DRIVE_PWM; targetRightSpeed =  WEB_DRIVE_PWM; break;
    case DIR_BACKWARD: targetLeftSpeed = -WEB_DRIVE_PWM; targetRightSpeed = -WEB_DRIVE_PWM; break;
    case DIR_LEFT:     targetLeftSpeed = -WEB_TURN_PWM;  targetRightSpeed =  WEB_TURN_PWM;  break;
    case DIR_RIGHT:    targetLeftSpeed =  WEB_TURN_PWM;  targetRightSpeed = -WEB_TURN_PWM;  break;
    default:           targetLeftSpeed = 0;              targetRightSpeed = 0;              break;
  }
}

// --- I2C LINE FOLLOWER HELPERS ---
void initLineExpander() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);
  Wire.beginTransmission(PCF8574_ADDR);
  Wire.write(0xFF); // Set P10-P17 as quasi-bidirectional inputs
  Wire.endTransmission();
}

uint8_t readLineFollower() {
  Wire.requestFrom(PCF8574_ADDR, (uint8_t)1);
  if (Wire.available()) return Wire.read();
  return 0x00;
}

// --- ODOMETRY HELPERS ---
void updateOdometry(unsigned long elapsedMs) {
  noInterrupts();
  unsigned long currLeft  = leftTicks;
  unsigned long currRight = rightTicks;
  interrupts();

  unsigned long deltaLeft  = currLeft - prevLeftTicks;
  unsigned long deltaRight = currRight - prevRightTicks;
  prevLeftTicks  = currLeft;
  prevRightTicks = currRight;

  float elapsedSec = elapsedMs / 1000.0;
  if (elapsedSec <= 0.0) return;

  leftRPM  = ((deltaLeft / TICKS_PER_REV) / elapsedSec) * 60.0;
  rightRPM = ((deltaRight / TICKS_PER_REV) / elapsedSec) * 60.0;

  float deltaDistCm = (((deltaLeft + deltaRight) / 2.0) / TICKS_PER_REV) * WHEEL_CIRCUMFERENCE_CM;
  robotSpeedCmPerSec   = deltaDistCm / elapsedSec;
  totalDistanceMeters += (deltaDistCm / 100.0);
}

void resetOdometry() {
  noInterrupts();
  leftTicks = rightTicks = 0;
  interrupts();
  prevLeftTicks = prevRightTicks = 0;
  totalDistanceMeters = 0.0;
}

// --- LOAD CELL HELPERS ---
void loadLoadCellCalibration() {
  loadCalibrated = false;
  if (prefs.begin("loadcell", true)) {
    float f = prefs.getFloat("scale", 0.0f);
    prefs.end();
    if (f != 0.0f) { loadScaleFactor = f; loadCalibrated = true; }
  }
  if (!loadCalibrated) {
    loadScaleFactor = 1.0f;
    Serial.println("LOAD CELL NOT CALIBRATED: tray weight is in raw counts. Use 'cal <grams>' in the Serial Monitor.");
  }
}

void serviceLoadCell() {
  if (!scale.is_ready()) return;
  long raw = scale.read();
  lastRawLoad = raw;
  rawLoadAvg = (rawLoadAvg == 0) ? (float)raw : rawLoadAvg + 0.3f * ((float)raw - rawLoadAvg);

  if (tareRequested && !taring) {
    tareRequested = false;
    taring = true;
    tareSum = 0;
    tareCount = 0;
  }
  if (taring) {
    tareSum += raw;
    if (++tareCount >= TARE_SAMPLES) {
      loadOffset = tareSum / tareCount;
      taring = false;
      weightFilterInit = false;
      Serial.printf("Scale tared (offset %ld)\n", loadOffset);
    }
    return;
  }

  float grams = ((float)(raw - loadOffset)) / loadScaleFactor;
  if (!weightFilterInit) { weightFiltered = grams; weightFilterInit = true; }
  else weightFiltered += 0.4f * (grams - weightFiltered);
  latestTrayWeightG = (weightFiltered < 0.0f) ? 0.0f : weightFiltered;
}

void handleSerialCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c != '\n' && c != '\r') { serialLine += c; if (serialLine.length() > 40) serialLine = ""; continue; }
    serialLine.trim();
    if (serialLine == "tare") {
      tareRequested = true;
    } else if (serialLine == "raw") {
      Serial.printf("raw=%ld avg=%.0f offset=%ld scale=%.4f\n", lastRawLoad, rawLoadAvg, loadOffset, loadScaleFactor);
    } else if (serialLine.startsWith("cal ")) {
      float grams = serialLine.substring(4).toFloat();
      float counts = rawLoadAvg - (float)loadOffset;
      if (grams <= 0.0f || fabsf(counts) < 100.0f) {
        Serial.println("cal failed: put the known weight on the tray first (and tare with an empty tray).");
      } else {
        loadScaleFactor = counts / grams;
        loadCalibrated = true;
        if (prefs.begin("loadcell", false)) { prefs.putFloat("scale", loadScaleFactor); prefs.end(); }
        weightFilterInit = false;
        Serial.printf("Calibrated: %.4f counts/g (saved)\n", loadScaleFactor);
      }
    }
    serialLine = "";
  }
}

// --- AUTONOMOUS LINE-FOLLOWING PD CONTROLLER ---
void computeLineFollowTargets(uint8_t sensors) {
  // Assumes active HIGH (1) over line; invert (~sensors) if your surface/tape reads active LOW
  const int weights[8] = {-35, -25, -15, -5, 5, 15, 25, 35};
  int weightedSum = 0;
  int activeCount = 0;

  for (int i = 0; i < 8; i++) {
    if (bitRead(sensors, i)) {
      weightedSum += weights[i];
      activeCount++;
    }
  }

  if (activeCount == 0) {
    targetLeftSpeed  = 0;
    targetRightSpeed = 0;
    return;
  }

  float error = (float)weightedSum / activeCount;
  const int BASE_SPEED = 115; // Safe indoor stage cruise speed (~45% PWM)
  const float Kp = 2.8;

  int turnCorrection = (int)(error * Kp);
  targetLeftSpeed  = constrain(BASE_SPEED + turnCorrection, -220, 220);
  targetRightSpeed = constrain(BASE_SPEED - turnCorrection, -220, 220);
}

// --- ESP-NOW RECEIVE HANDLER (Wi-Fi task) --- accepts 3-byte AuxToMainPacket (0xA7)
void handleEspNowData(const uint8_t *srcMac, const uint8_t *incomingDataPtr, int len) {
  if (memcmp(srcMac, espAuxMacAddress, 6) != 0) return;
  if (len != sizeof(AuxToMainPacket)) return;

  AuxToMainPacket pkt;
  memcpy(&pkt, incomingDataPtr, sizeof(pkt));
  if (pkt.magic != PACKET_MAGIC) return;

  lastRecvTime = millis();

  uint8_t newMode = pkt.autoMode ? 1 : 0;
  if (newMode != currentDriveMode) {
    currentDriveMode = newMode;
    targetLeftSpeed = targetRightSpeed = 0;
    if (softEStopActive) {
      softEStopActive = false;
      eStopTriggered = hardEStopActive;
    }
    immediateTelemRequested = true;
  }

  if (eStopTriggered || hardEStopActive || softEStopActive) {
    targetLeftSpeed = targetRightSpeed = 0;
    return;
  }

  if (currentDriveMode == 0) {
    applyWebDrive(pkt.driveDir);
  }
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingDataPtr, int len) {
  handleEspNowData(info->src_addr, incomingDataPtr, len);
}
#else
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingDataPtr, int len) {
  handleEspNowData(mac, incomingDataPtr, len);
}
#endif

void addEspNowPeer(const uint8_t *macAddr) {
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, macAddr, 6);
  peerInfo.channel = WIFI_CHANNEL;
  peerInfo.ifidx = WIFI_IF_STA;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);
}

uint8_t computeRobotState() {
  if (eStopTriggered) return ST_IDLE;
  if (obstacleLeftBlocked || obstacleRightBlocked) return ST_OBSTACLE;
  if (currentDriveMode == 1) {
    return (lineSensorByte == 0x00) ? ST_LINE_LOST : ST_FOLLOWING;
  }
  if (targetLeftSpeed != 0 || targetRightSpeed != 0) return ST_MANUAL;
  return ST_IDLE;
}

void sendSystemTelemetry() {
  telemetryPacket.magic          = PACKET_MAGIC;
  telemetryPacket.autoMode       = (currentDriveMode == 1);
  telemetryPacket.state          = computeRobotState();
  telemetryPacket.hasLoad        = (latestTrayWeightG >= TRAY_LOAD_THRESHOLD_G);
  telemetryPacket.obstacle       = (obstacleLeftBlocked || obstacleRightBlocked);
  telemetryPacket.irBits         = lineSensorByte;
  telemetryPacket.loadReading    = latestTrayWeightG;

  esp_now_send(espAuxMacAddress, (uint8_t *)&telemetryPacket, sizeof(telemetryPacket));
}

void serviceTelemetry(unsigned long currentTime) {
  if (currentTime - lastTelemetryTime >= TELEMETRY_INTERVAL_MS) {
    unsigned long elapsed = currentTime - lastTelemetryTime;
    lastTelemetryTime = currentTime;
    updateOdometry(elapsed);
    sendSystemTelemetry();
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(LEFT_RPWM, OUTPUT);
  pinMode(LEFT_LPWM, OUTPUT);
  pinMode(RIGHT_RPWM, OUTPUT);
  pinMode(RIGHT_LPWM, OUTPUT);
  pinMode(MOTORS_EN, OUTPUT);
  digitalWrite(MOTORS_EN, HIGH);

  pinMode(ENCODER_LEFT_PIN, INPUT);
  pinMode(ENCODER_RIGHT_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_PIN), leftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT_PIN), rightEncoderISR, RISING);

  initLineExpander();
  pinMode(LINE_IR_EN_PIN, OUTPUT);
  digitalWrite(LINE_IR_EN_PIN, LOW); // Start in Web Manual mode (IR LEDs OFF)

  pinMode(OBSTACLE_LEFT_PIN, INPUT_PULLUP);
  pinMode(OBSTACLE_RIGHT_PIN, INPUT_PULLUP);
  pinMode(ESTOP_SENSE_PIN, INPUT_PULLUP);

  // Load cell: tray must be EMPTY at power-on (auto-tare). The tare itself runs without blocking.
  scale.begin(HX711_DT_PIN, HX711_SCK_PIN);
  loadLoadCellCalibration();
  if (!scale.wait_ready_timeout(1000)) Serial.println("WARNING: HX711 not responding (check DT=19, SCK=18, power)");
  tareRequested = true;

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW Init Failed");
    return;
  }
  esp_now_register_recv_cb(OnDataRecv);
  addEspNowPeer(espAuxMacAddress);

  Serial.print("ESP-MAIN v3 Ready | MAC: ");
  Serial.println(WiFi.macAddress());
}

void loop() {
  unsigned long currentTime = millis();

  handleSerialCommands();
  serviceLoadCell();

  // 1. Hardware & Touchscreen E-Stop Check
  #if ENABLE_SOFTWARE_ESTOP
    hardEStopActive = (digitalRead(ESTOP_SENSE_PIN) == HIGH);
  #else
    hardEStopActive = false;
  #endif

  bool anyEStop = hardEStopActive || softEStopActive;
  if (anyEStop) {
    if (!eStopTriggered || immediateTelemRequested) {
      eStopTriggered = true;
      immediateTelemRequested = false;
      digitalWrite(MOTORS_EN, LOW);
      digitalWrite(LINE_IR_EN_PIN, LOW);
      stopRobot();
      sendSystemTelemetry();
    }
    serviceTelemetry(currentTime);
    return;
  } else if (eStopTriggered) {
    eStopTriggered = false;
    digitalWrite(MOTORS_EN, HIGH);
    sendSystemTelemetry();
  }

  // 2. Power IR Line Array ONLY in Auto Mode (Saves ~140mA in Web Manual Mode)
  bool irEnabled = (currentDriveMode == 1) && !eStopTriggered;
  digitalWrite(LINE_IR_EN_PIN, irEnabled ? HIGH : LOW);

  if (irEnabled) {
    lineSensorByte = readLineFollower();
    computeLineFollowTargets(lineSensorByte);
  } else {
    lineSensorByte = 0x00;
  }

  // 3. Obstacle Detection (E18-D80NK)
  obstacleLeftBlocked  = (digitalRead(OBSTACLE_LEFT_PIN) == LOW);
  obstacleRightBlocked = (digitalRead(OBSTACLE_RIGHT_PIN) == LOW);

  if (obstacleLeftBlocked || obstacleRightBlocked) {
    if (currentLeftSpeed > 0 || currentRightSpeed > 0 ||
        targetLeftSpeed > 0  || targetRightSpeed > 0) {
      targetLeftSpeed  = 0;
      targetRightSpeed = 0;
    }
  }

  // 4. Wireless Failsafe in Manual Mode (500 ms without a packet from ESP-AUX -> stop).
  //    ESP-AUX sends a command heartbeat every 100 ms.
  if (currentDriveMode == 0 && (currentTime - lastRecvTime > 500)) {
    targetLeftSpeed  = 0;
    targetRightSpeed = 0;
  }

  // 5. Non-Blocking Motor Soft-Start / Obstacle Ramp
  if (currentTime - lastRampTime >= RAMP_INTERVAL_MS) {
    lastRampTime = currentTime;
    int activeRampStep = (obstacleLeftBlocked || obstacleRightBlocked) ? OBSTACLE_RAMP_STEP : RAMP_STEP;

    int tgtL = targetLeftSpeed;
    int tgtR = targetRightSpeed;

    if (currentLeftSpeed < tgtL) currentLeftSpeed = min(currentLeftSpeed + activeRampStep, tgtL);
    else if (currentLeftSpeed > tgtL) currentLeftSpeed = max(currentLeftSpeed - activeRampStep, tgtL);

    if (currentRightSpeed < tgtR) currentRightSpeed = min(currentRightSpeed + activeRampStep, tgtR);
    else if (currentRightSpeed > tgtR) currentRightSpeed = max(currentRightSpeed - activeRampStep, tgtR);

    setLeftMotor(currentLeftSpeed);
    setRightMotor(currentRightSpeed);
  }

  // 6. Telemetry Broadcast (200ms)
  serviceTelemetry(currentTime);

  // 7. Serial Debug (500ms)
  if (currentTime - lastSerialPrintTime >= 500) {
    lastSerialPrintTime = currentTime;
    Serial.printf("Mode:%s | Tray:%.0fg | Dist:%.2fm%s\n",
      currentDriveMode ? "AUTO" : "WEB", latestTrayWeightG, totalDistanceMeters,
      eStopTriggered ? " | [E-STOP]" : "");
  }
}