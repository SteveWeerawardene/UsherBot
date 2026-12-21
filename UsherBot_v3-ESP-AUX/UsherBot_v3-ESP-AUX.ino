/*
- USHER ROBOT - ESP32 #2 "AUX"  (v3 UI + original MAIN/website protocol, battery display removed)
- ---------------------------------------------------------------------
- - Wi-Fi hotspot + web dashboard (LittleFS) + VIP queue (flash)
- - 4-page TFT UI, touch calibration, SD logo + SD logging (from v3)
- - Talks to the MAIN board with the ORIGINAL protocol:
-     AUX  -> MAIN : AuxToMainPacket  every 100 ms (mode + manual drive direction)
-     MAIN -> AUX  : MainToAuxPacket  every 250 ms (state, load, obstacle)
- - Talks to the website with the ORIGINAL JSON (no battery field any more):
-     STATE     {type,index,auto,list[]}
-     TELEMETRY {type,hasLoad,obstacle,robot,state}
-     commands  MODE / ESTOP / DRIVE / UPDATE_LIST / SYNC_LIST
 *
- PAGES (bottom buttons, red STOP at far left on every page)
-   MAIN   robot status + BIG VIP NAME          [< PREV] [NEXT >] [INFO]
-   INFO   robot telemetry                      [MODE] [HOME] [NEXT]
-   WEB    links + VIP queue                    [PREV] [HOME] [NEXT]   (< > on the card = previous / next VIP)
-   LOG    SD log + session stats               [PREV] [HOME] [RECAL]
-   Tap the mode pill in the header to toggle AUTO / MANUAL.
 *
- Libraries: TFT_eSPI, Adafruit TouchScreen, PNGdec, AsyncTCP, ESPAsyncWebServer,
-            ArduinoJson v6, LittleFS/SD/Preferences (built in). Core 2.0.17.
- Fonts: only TFT_eSPI built-in fonts 2 and 4 (no GFX free fonts needed).
 *
- TEAM: 1) copy THIS board's MAC from the Serial Monitor into auxBoardMAC in the MAIN sketch
-       2) paste the MAIN board's MAC into mainBoardMAC below.
 */
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <SPI.h>
#include <SD.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <TFT_eSPI.h>
#include <TouchScreen.h>
#include <PNGdec.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>   // v6

// =====================================================================
//                              SETTINGS
// =====================================================================
const char *AP_SSID = "UsherBot";
const char *AP_PASS = "usherbot123";     // CHANGE THIS: anyone who joins can drive the robot
#define WIFI_CHANNEL 1                   // must match the MAIN board

uint8_t mainBoardMAC[] = {0x1C, 0x69, 0x20, 0xD7, 0x0A, 0x98};   // MAIN board MAC (FF.. = broadcast, works but no ack)

#define START_IN_AUTO          false     // false = robot waits until AUTO is pressed
#define MANUAL_CMD_TIMEOUT_MS  600       // manual drive with no repeat from the phone -> STOP
#define LINK_TIMEOUT_MS        1500      // no packet from MAIN for this long = ROBOT OFFLINE
#define CMD_INTERVAL_MS        100

#define MAX_RECIPIENTS 50

// --- TOUCH PINS (shared with the parallel LCD lines) ---
#define YP 32
#define XM 33
#define YM 14
#define XP 13
#define TOUCH_DEBUG 0
#define MINPRESSURE 50
#define MAXPRESSURE 2000

// --- SD CARD SPI PINS ---
const int SD_CS_PIN   = 5;
const int SD_SCK_PIN  = 15;
const int SD_MISO_PIN = 34;
const int SD_MOSI_PIN = 23;

const char *LOG_FILE = "/usher_log_nb.csv";   // new name: columns changed (no battery), so old logs are not mixed in

// ---- Shared ESP-NOW packets: MUST be identical in the MAIN sketch. DO NOT EDIT. ----
#define PACKET_MAGIC 0xA7
enum DriveDir   : uint8_t { DIR_STOP = 0, DIR_FORWARD = 1, DIR_BACKWARD = 2, DIR_LEFT = 3, DIR_RIGHT = 4 };
enum RobotState : uint8_t { ST_IDLE = 0, ST_FOLLOWING = 1, ST_MANUAL = 2, ST_OBSTACLE = 3, ST_MARKER = 4, ST_LINE_LOST = 5, ST_LINK_LOST = 6 };

typedef struct __attribute__((packed)) {       // AUX -> MAIN
  uint8_t magic;
  bool    autoMode;
  uint8_t driveDir;
} AuxToMainPacket;

typedef struct __attribute__((packed)) {       // MAIN -> AUX
  uint8_t magic;
  bool    autoMode;
  uint8_t state;
  bool    hasLoad;
  bool    obstacle;
  uint8_t irBits;
  float   loadReading;
} MainToAuxPacket;

// ---------------------------------------------------------------------
TFT_eSPI tft = TFT_eSPI();
TouchScreen ts = TouchScreen(XP, YP, XM, YM, 300);
PNG *png = nullptr;
Preferences prefs;
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// --- UI COLOR PALETTE (RGB565) ---
#define CLR_BG          0x0841
#define CLR_CARD        0x18E3
#define CLR_BORDER      0x39E7
#define CLR_NSBM_GREEN  0x05A6
#define CLR_NSBM_DARK   0x0343
#define CLR_WEB_CYAN    0x067F
#define CLR_WARN_AMBER  0xFD20
#define CLR_DANGER_RED  0xF800
#define CLR_TEXT_MAIN   0xFFFF
#define CLR_TEXT_MUTED  0x9CD3
#define CLR_OFFLINE     0x4208

// --- VIP queue (touched by the web task AND loop(): guarded) ---
SemaphoreHandle_t listLock = NULL;
struct Lock {
  Lock()  { xSemaphoreTakeRecursive(listLock, portMAX_DELAY); }
  ~Lock() { xSemaphoreGiveRecursive(listLock); }
};
String recipientList[MAX_RECIPIENTS];
int totalRecipients = 0;
int currentRecipientIndex = 0;

// What the operator asked for (sent to MAIN every 100 ms)
volatile bool desiredAuto = START_IN_AUTO;
volatile uint8_t desiredDir = DIR_STOP;
volatile unsigned long lastDriveCmdMs = 0;

// What MAIN reports back (written only in loop())
bool mainOnline = false;
bool webOnline = false;
unsigned long lastMainRxMs = 0;
uint8_t robotState = ST_IDLE;
bool trayHasLoad = false, obstacle = false;
uint8_t irBits = 0;
float loadReading = 0;

QueueHandle_t rxQueue;

// Flags set by the web task, handled in loop()
volatile bool broadcastStateFlag = false, broadcastTelemetryFlag = false;
volatile bool listDirty = false, webHello = false;
volatile bool uiDirty = true;
int webClients = 0;
unsigned long lastClientPollMs = 0, lastCmdSend = 0, lastTelemetryBroadcast = 0;

// --- SESSION STATISTICS (since boot) ---
struct SessionStats {
  float    maxLoad = 0;
  uint16_t eStops = 0;
  uint16_t obstacleEvents = 0;
  uint32_t pkts = 0;
  uint32_t logRows = 0;
};
SessionStats stats;
bool prevObstacle = false;

// --- UI STATE ---
enum ScreenPage { PAGE_MAIN = 0, PAGE_TELEM, PAGE_WEB, PAGE_LOG };
ScreenPage activePage = PAGE_MAIN;
bool forceFullRedraw = true;
unsigned long lastDrawMs = 0, lastSlowRefreshMs = 0, lastTouchTimeMs = 0;
String statusToast = "";
unsigned long toastExpireMs = 0;
bool toastActive = false;

// --- SD / LOG STATE ---
bool sdCardReady = false;
uint64_t sdCardBytes = 0;
unsigned long lastSdLogMs = 0;
String logTail[4];
int logTailCount = 0;
size_t logFileSize = 0;
unsigned long lastLogInfoMs = 0;
bool logInfoDirty = true;

// --- TOUCH CALIBRATION DATA ---
bool calValid = false;
bool calSwap = true;
int calX0 = 0, calX1 = 1;
int calY0 = 0, calY1 = 1;
bool recalRequested = false;

// ============================ SMALL HELPERS =========================
bool isMainAlive() { return lastMainRxMs != 0 && (millis() - lastMainRxMs) < LINK_TIMEOUT_MS; }

void gotoPage(ScreenPage p) {
  activePage = p;
  forceFullRedraw = true;
  uiDirty = true;
}

void showToast(const String &msg, unsigned long ms) {
  statusToast = msg;
  toastExpireMs = millis() + ms;
  toastActive = true;
  uiDirty = true;
}

const char *dirName(uint8_t d) {
  switch (d) {
    case DIR_FORWARD:  return "FORWARD";
    case DIR_BACKWARD: return "BACKWARD";
    case DIR_LEFT:     return "LEFT";
    case DIR_RIGHT:    return "RIGHT";
    default:           return "STOP";
  }
}

int parseDir(const String &d) {
  if (d == "FORWARD")  return DIR_FORWARD;
  if (d == "BACKWARD") return DIR_BACKWARD;
  if (d == "LEFT")     return DIR_LEFT;
  if (d == "RIGHT")    return DIR_RIGHT;
  return DIR_STOP;
}

const char *stateName(uint8_t s) {
  switch (s) {
    case ST_FOLLOWING: return "FOLLOWING";
    case ST_MANUAL:    return "MANUAL";
    case ST_OBSTACLE:  return "OBSTACLE";
    case ST_MARKER:    return "MARKER";
    case ST_LINE_LOST: return "LINE_LOST";
    case ST_LINK_LOST: return "LINK_LOST";
    default:           return "IDLE";
  }
}

const char *robotStatusText(uint16_t &color) {
  if (!mainOnline) { color = CLR_DANGER_RED; return "ROBOT OFFLINE"; }
  switch (robotState) {
    case ST_FOLLOWING: color = CLR_NSBM_GREEN;  return "FOLLOWING LINE";
    case ST_MANUAL:    color = CLR_WARN_AMBER;  return "MANUAL DRIVE";
    case ST_OBSTACLE:  color = CLR_DANGER_RED;  return "OBSTACLE AHEAD!";
    case ST_MARKER:    color = CLR_WEB_CYAN;    return "STOPPED AT MARKER";
    case ST_LINE_LOST: color = CLR_WARN_AMBER;  return "LINE LOST";
    case ST_LINK_LOST: color = CLR_DANGER_RED;  return "ROBOT LINK LOST";
    default:           color = CLR_TEXT_MUTED;  return "ROBOT READY";
  }
}

// ============================ VIP QUEUE =============================
void getVipSnapshot(String &name, int &idx, int &total) {
  Lock l;
  total = totalRecipients;
  idx = currentRecipientIndex;
  if (total > 0 && idx >= 0 && idx < total) name = recipientList[idx];
  else name = "";
}

void saveListToFlash() {
  Lock l;
  File file = LittleFS.open("/names.json", "w");
  if (!file) return;
  DynamicJsonDocument doc(6144);
  JsonArray arr = doc.createNestedArray("list");
  for (int i = 0; i < totalRecipients; i++) arr.add(recipientList[i]);
  serializeJson(doc, file);
  file.close();
}

void loadListFromFlash() {
  if (!LittleFS.exists("/names.json")) return;
  File file = LittleFS.open("/names.json", "r");
  if (!file) return;
  DynamicJsonDocument doc(6144);
  DeserializationError err = deserializeJson(doc, file);
  file.close();
  if (err) return;
  JsonArray arr = doc["list"];
  Lock l;
  totalRecipients = 0;
  for (JsonVariant v : arr)
    if (totalRecipients < MAX_RECIPIENTS) recipientList[totalRecipients++] = v.as<String>();
  currentRecipientIndex = 0;
}

void vipStep(int d) {
  {
    Lock l;
    if (totalRecipients == 0) return;
    int n = currentRecipientIndex + d;
    if (n < 0 || n >= totalRecipients) return;
    currentRecipientIndex = n;
  }
  broadcastStateFlag = true;      // the website highlights the new name
  uiDirty = true;
}

// ======================= JSON FOR THE WEBSITE =======================
String buildStateJson() {
  Lock l;
  DynamicJsonDocument doc(6144);
  doc["type"] = "STATE";
  doc["index"] = currentRecipientIndex;
  doc["auto"] = (bool)desiredAuto;
  JsonArray arr = doc.createNestedArray("list");
  for (int i = 0; i < totalRecipients; i++) arr.add(recipientList[i]);
  String out;
  serializeJson(doc, out);
  return out;
}

String buildTelemetryJson() {
  StaticJsonDocument<256> doc;
  doc["type"] = "TELEMETRY";
  doc["hasLoad"] = trayHasLoad;
  doc["obstacle"] = obstacle;
  doc["robot"] = mainOnline;
  doc["state"] = stateName(robotState);
  String out;
  serializeJson(doc, out);
  return out;
}

// ======================= WEBSOCKET (website) ========================
void processCommand(const String &msg) {
  DynamicJsonDocument doc(8192);
  if (deserializeJson(doc, msg)) return;
  String cmd = doc["cmd"] | "";

  if (cmd == "MODE") {
    bool a = doc["auto"] | false;
    if (doc["value"].is<const char *>()) a = (strcmp(doc["value"], "AUTO") == 0);
    desiredAuto = a;
    desiredDir = DIR_STOP;
    broadcastStateFlag = true;
    uiDirty = true;
  }
  else if (cmd == "ESTOP") {
    desiredAuto = false;
    desiredDir = DIR_STOP;
    broadcastStateFlag = true;
    uiDirty = true;
  }
  else if (cmd == "DRIVE") {
    if (!desiredAuto) {                              // ignored while AUTO is running
      desiredDir = parseDir(doc["dir"] | "STOP");
      lastDriveCmdMs = millis();
    }
  }
  else if (cmd == "UPDATE_LIST" || cmd == "SYNC_LIST") {
    if (!doc["list"].is<JsonArray>()) return;
    JsonArray arr = doc["list"];
    {
      Lock l;
      totalRecipients = 0;
      for (JsonVariant v : arr) {
        if (totalRecipients >= MAX_RECIPIENTS) break;
        String s = v.as<String>();
        s.trim();
        if (s.length() == 0) continue;
        if (s.length() > 60) s = s.substring(0, 60);
        recipientList[totalRecipients++] = s;
      }
      int idx = doc["index"] | 0;
      if (idx < 0 || idx >= totalRecipients) idx = 0;
      currentRecipientIndex = idx;
    }
    listDirty = true;
  }
}

// Reassembles WebSocket messages that arrive in several pieces (long name lists)
void handleWebSocketMessage(void *arg, uint8_t *data, size_t len) {
  static String wsBuf;
  AwsFrameInfo *info = (AwsFrameInfo *)arg;
  if (info->opcode != WS_TEXT) return;
  if (info->index == 0) wsBuf = "";
  if (wsBuf.length() + len > 6000) { wsBuf = ""; return; }
  wsBuf.concat((const char *)data, len);
  if (info->final && (info->index + len) == info->len) {
    String msg = wsBuf;
    wsBuf = "";
    processCommand(msg);
  }
}

void onWsEvent(AsyncWebSocket *srv, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    webHello = true;                                // loop() sends the queue + telemetry
  }
  else if (type == WS_EVT_DISCONNECT) {
    if (!desiredAuto) desiredDir = DIR_STOP;        // phone dropped while driving manually -> stop
  }
  else if (type == WS_EVT_DATA) {
    handleWebSocketMessage(arg, data, len);
  }
}

// Called every loop(): does everything the web callbacks queued up
void serviceWeb() {
  unsigned long now = millis();

  if (now - lastClientPollMs >= 500) {
    lastClientPollMs = now;
    ws.cleanupClients();
    int c = ws.count();
    if (c != webClients) { webClients = c; uiDirty = true; }
  }

  if (webClients == 0 && !desiredAuto && desiredDir != DIR_STOP) desiredDir = DIR_STOP;

  if (listDirty) {
    listDirty = false;
    saveListToFlash();
    broadcastStateFlag = true;
    uiDirty = true;
  }
  if (webHello) {
    webHello = false;
    broadcastStateFlag = true;
    broadcastTelemetryFlag = true;
    uiDirty = true;
  }
  if (broadcastStateFlag) {
    broadcastStateFlag = false;
    ws.textAll(buildStateJson());
  }
  if (broadcastTelemetryFlag || now - lastTelemetryBroadcast >= 2000) {
    broadcastTelemetryFlag = false;
    lastTelemetryBroadcast = now;
    if (webClients > 0) ws.textAll(buildTelemetryJson());
  }
}

// ============================ ESP-NOW ===============================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
#else
void onDataRecv(const uint8_t *mac, const uint8_t *data, int len)
#endif
{
  if (len != sizeof(MainToAuxPacket)) return;
  MainToAuxPacket pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (pkt.magic != PACKET_MAGIC) return;
  xQueueSend(rxQueue, &pkt, 0);
}

void sendCommandToMain() {
  AuxToMainPacket pkt;
  pkt.magic = PACKET_MAGIC;
  pkt.autoMode = desiredAuto;
  pkt.driveDir = desiredAuto ? (uint8_t)DIR_STOP : (uint8_t)desiredDir;
  esp_now_send(mainBoardMAC, (uint8_t *)&pkt, sizeof(pkt));
}

void handleMainPacket(const MainToAuxPacket &p) {
  bool changed = !mainOnline || p.state != robotState || p.hasLoad != trayHasLoad ||
                 p.obstacle != obstacle ||
                 p.irBits != irBits || (int)p.loadReading != (int)loadReading;
  lastMainRxMs = millis();
  robotState = p.state;
  trayHasLoad = p.hasLoad;
  obstacle = p.obstacle;
  irBits = p.irBits;
  loadReading = p.loadReading;

  stats.pkts++;
  if (p.loadReading > stats.maxLoad) stats.maxLoad = p.loadReading;
  if (p.obstacle && !prevObstacle) stats.obstacleEvents++;
  prevObstacle = p.obstacle;

  if (changed) { uiDirty = true; broadcastTelemetryFlag = true; }
}

// Mode toggle (touch)
void toggleMode() {
  desiredAuto = !desiredAuto;
  desiredDir = DIR_STOP;
  broadcastStateFlag = true;
  showToast(desiredAuto ? "MODE: AUTO" : "MODE: MANUAL", 1500);
}

// Emergency stop: manual mode, direction STOP, sent 3 times for reliability
void emergencyStop() {
  desiredAuto = false;
  desiredDir = DIR_STOP;
  for (int i = 0; i < 3; i++) { sendCommandToMain(); delay(5); }
  stats.eStops++;
  broadcastStateFlag = true;
  showToast(mainOnline ? "EMERGENCY STOP SENT" : "NOT CONNECTED - STOP SENT", 2500);
}

void startNetwork() {
  WiFi.mode(WIFI_AP_STA);
  if (!WiFi.softAP(AP_SSID, AP_PASS, WIFI_CHANNEL, 0, 4)) {
    Serial.println("softAP FAILED (password must be 8+ characters)");
  }
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  WiFi.setSleep(false);
  Serial.printf("Wi-Fi hotspot '%s' on channel %d -> http://%s\n",
                AP_SSID, WiFi.channel(), WiFi.softAPIP().toString().c_str());

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onDataRecv);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mainBoardMAC, 6);
    peer.channel = WIFI_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
  } else {
    Serial.println("ESP-NOW init FAILED");
  }

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!LittleFS.exists("/index.html")) {
      request->send(200, "text/plain", "index.html not found in LittleFS - upload the sketch data folder.");
      return;
    }
    request->send(LittleFS, "/index.html", "text/html");
  });
  server.serveStatic("/LeagueGothic-Regular.woff2", LittleFS, "/LeagueGothic-Regular.woff2").setCacheControl("max-age=86400");
  server.serveStatic("/Poppins-SemiBold.woff2", LittleFS, "/Poppins-SemiBold.woff2").setCacheControl("max-age=86400");
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.begin();
}

// ============================== TOUCH ===============================
TSPoint readTouchSafe() {
  digitalWrite(TFT_WR, HIGH);
  pinMode(TFT_CS, INPUT);
  pinMode(TFT_DC, INPUT);

  TSPoint p = ts.getPoint();

  pinMode(YP, INPUT);
  pinMode(XM, INPUT);
  pinMode(XP, OUTPUT);
  pinMode(YM, OUTPUT);

  pinMode(TFT_DC, OUTPUT);
  digitalWrite(TFT_DC, HIGH);
  pinMode(TFT_CS, OUTPUT);
  digitalWrite(TFT_CS, LOW);
  return p;
}

bool touchPressed(TSPoint &p) {
  p = readTouchSafe();
  return (p.z >= MINPRESSURE && p.z <= MAXPRESSURE);
}

void mapTouch(const TSPoint &p, int &sx, int &sy) {
  long a = calSwap ? p.y : p.x;
  long b = calSwap ? p.x : p.y;
  sx = constrain((int)map(a, calX0, calX1, 20, 300), 0, 319);
  sy = constrain((int)map(b, calY0, calY1, 20, 220), 0, 239);
}

// ===================== TOUCH CALIBRATION ROUTINE ====================
void saveCalibration() {
  if (!prefs.begin("touchcal", false)) return;
  prefs.putBool("valid", true);
  prefs.putBool("swap", calSwap);
  prefs.putInt("x0", calX0);
  prefs.putInt("x1", calX1);
  prefs.putInt("y0", calY0);
  prefs.putInt("y1", calY1);
  prefs.end();
}

void loadCalibration() {
  calValid = false;
  if (!prefs.begin("touchcal", true)) return;
  calValid = prefs.getBool("valid", false);
  calSwap  = prefs.getBool("swap", true);
  calX0 = prefs.getInt("x0", 0);
  calX1 = prefs.getInt("x1", 1);
  calY0 = prefs.getInt("y0", 0);
  calY1 = prefs.getInt("y1", 1);
  prefs.end();
  if (calX0 == calX1 || calY0 == calY1) calValid = false;
}

void waitForTouchSample(int &rx, int &ry) {
  TSPoint p;
  for (;;) {
    while (!touchPressed(p)) delay(10);
    delay(120);
    long sx = 0, sy = 0;
    int n = 0;
    for (int i = 0; i < 8; i++) {
      if (touchPressed(p)) { sx += p.x; sy += p.y; n++; }
      delay(15);
    }
    if (n >= 4) {
      rx = sx / n;
      ry = sy / n;
      break;
    }
  }
  int up = 0;
  while (up < 5) {
    if (touchPressed(p)) up = 0; else up++;
    delay(20);
  }
}

void drawCalTarget(int x, int y, int idx) {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.drawString("TOUCH CALIBRATION", 160, 105, 2);
  tft.drawString("Press and hold the target", 160, 128, 2);
  tft.drawString(String(idx + 1) + " / 4", 160, 151, 2);
  tft.drawCircle(x, y, 10, TFT_YELLOW);
  tft.drawFastHLine(x - 14, y, 29, TFT_YELLOW);
  tft.drawFastVLine(x, y - 14, 29, TFT_YELLOW);
}

void runCalibration() {
  const int tx[4] = {20, 300, 300, 20};
  const int ty[4] = {20, 20, 220, 220};

  for (;;) {
    int rx[4], ry[4];
    for (int i = 0; i < 4; i++) {
      drawCalTarget(tx[i], ty[i], i);
      waitForTouchSample(rx[i], ry[i]);
      Serial.printf("cal %d: raw x=%d y=%d\n", i, rx[i], ry[i]);
    }

    int dRx = abs((rx[1] + rx[2]) - (rx[0] + rx[3]));
    int dRy = abs((ry[1] + ry[2]) - (ry[0] + ry[3]));
    calSwap = (dRy > dRx);

    int a[4], b[4];
    for (int i = 0; i < 4; i++) {
      a[i] = calSwap ? ry[i] : rx[i];
      b[i] = calSwap ? rx[i] : ry[i];
    }
    calX0 = (a[0] + a[3]) / 2;
    calX1 = (a[1] + a[2]) / 2;
    calY0 = (b[0] + b[1]) / 2;
    calY1 = (b[2] + b[3]) / 2;

    if (abs(calX1 - calX0) > 150 && abs(calY1 - calY0) > 100) break;

    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("Calibration failed - try again", 160, 120, 2);
    delay(1500);
  }

  calValid = true;
  saveCalibration();
  Serial.printf("calibration saved: swap=%d x0=%d x1=%d y0=%d y1=%d\n",
                calSwap, calX0, calX1, calY0, calY1);

  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.drawString("Calibration saved", 160, 120, 4);
  delay(900);
}

// ======================= PNG LOGO FROM SD CARD ======================
#define LOGO_MAX_SRC_W 2600
#define LOGO_MAX_OUT_W 300
#define LOGO_BOX_W     280
#define LOGO_BOX_H     115

File pngFile;
static uint16_t srcRow[LOGO_MAX_SRC_W];
static uint32_t accR[LOGO_MAX_OUT_W], accG[LOGO_MAX_OUT_W], accB[LOGO_MAX_OUT_W];
uint16_t *logoBuf = nullptr;
int logoScale = 1, logoOutW = 0, logoOutH = 0, logoX = 0, logoY = 0;
String logoError = "";

void * pngOpen(const char *filename, int32_t *size) {
  pngFile = SD.open(filename, FILE_READ);
  if (!pngFile) return NULL;
  *size = pngFile.size();
  return &pngFile;
}

void pngClose(void *handle) {
  if (pngFile) pngFile.close();
}

int32_t pngRead(PNGFILE *page, uint8_t *buffer, int32_t length) {
  if (!pngFile) return 0;
  return pngFile.read(buffer, length);
}

int32_t pngSeek(PNGFILE *page, int32_t position) {
  if (!pngFile) return 0;
  return pngFile.seek(position);
}

static inline uint16_t blendOverWhite565(uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
  if (a == 0) return 0xFFFF;
  if (a < 255) {
    r = (uint8_t)((r * a + 255 * (255 - a)) / 255);
    g = (uint8_t)((g * a + 255 * (255 - a)) / 255);
    b = (uint8_t)((b * a + 255 * (255 - a)) / 255);
  }
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

int pngDraw(PNGDRAW *pDraw) {
  if (!logoBuf || pDraw->iWidth > LOGO_MAX_SRC_W) return 0;

  const uint8_t *src = pDraw->pPixels;
  const int w = pDraw->iWidth;
  const int bpp = pDraw->iBpp;
  const int pixelType = pDraw->iPixelType;
  const uint8_t *pal = pDraw->pPalette;
  const bool hasAlpha = (pDraw->iHasAlpha != 0);

  for (int x = 0; x < w; x++) {
    uint8_t r = 255, g = 255, b = 255, a = 255;

    if (pixelType == PNG_PIXEL_TRUECOLOR_ALPHA) {
      int step = (bpp == 64) ? 2 : 1;
      const uint8_t *px = &src[x * 4 * step];
      r = px[0];
      g = px[1 * step];
      b = px[2 * step];
      a = px[3 * step];
    } else if (pixelType == PNG_PIXEL_TRUECOLOR) {
      int step = (bpp == 48) ? 2 : 1;
      const uint8_t *px = &src[x * 3 * step];
      r = px[0];
      g = px[1 * step];
      b = px[2 * step];
    } else if (pixelType == PNG_PIXEL_INDEXED) {
      uint8_t idx = 0;
      if (bpp == 8) {
        idx = src[x];
      } else if (bpp == 4) {
        idx = (src[x >> 1] >> ((1 - (x & 1)) * 4)) & 0x0F;
      } else if (bpp == 2) {
        idx = (src[x >> 2] >> ((3 - (x & 3)) * 2)) & 0x03;
      } else if (bpp == 1) {
        idx = (src[x >> 3] >> (7 - (x & 7))) & 0x01;
      }
      r = pal[idx * 3 + 0];
      g = pal[idx * 3 + 1];
      b = pal[idx * 3 + 2];
      if (hasAlpha) {
        a = pal[768 + idx];
      }
    } else if (pixelType == PNG_PIXEL_GRAY_ALPHA) {
      int step = (bpp == 32) ? 2 : 1;
      const uint8_t *px = &src[x * 2 * step];
      r = g = b = px[0];
      a = px[1 * step];
    } else if (pixelType == PNG_PIXEL_GRAYSCALE) {
      uint8_t v = (bpp == 16) ? src[x * 2] : src[x];
      if (bpp == 1) v = ((src[x >> 3] >> (7 - (x & 7))) & 1) ? 255 : 0;
      else if (bpp == 2) v = ((src[x >> 2] >> ((3 - (x & 3)) * 2)) & 3) * 85;
      else if (bpp == 4) v = ((src[x >> 1] >> ((1 - (x & 1)) * 4)) & 15) * 17;
      r = g = b = v;
    }

    srcRow[x] = blendOverWhite565(r, g, b, a);
  }

  if (logoScale == 1) {
    if (pDraw->y < logoOutH) {
      memcpy(&logoBuf[pDraw->y * logoOutW], srcRow, logoOutW * sizeof(uint16_t));
    }
    return 1;
  }

  const int s = logoScale;
  for (int ox = 0; ox < logoOutW; ox++) {
    uint32_t r = 0, g = 0, b = 0;
    const uint16_t *px = &srcRow[ox * s];
    for (int k = 0; k < s; k++) {
      uint16_t c = px[k];
      r += (c >> 11) & 0x1F;
      g += (c >> 5) & 0x3F;
      b += c & 0x1F;
    }
    accR[ox] += r;
    accG[ox] += g;
    accB[ox] += b;
  }

  if ((pDraw->y % s) == s - 1) {
    int outY = pDraw->y / s;
    if (outY < logoOutH) {
      uint16_t *dst = &logoBuf[outY * logoOutW];
      const uint32_t div = (uint32_t)s * s;
      for (int ox = 0; ox < logoOutW; ox++) {
        uint16_t r = accR[ox] / div;
        uint16_t g = accG[ox] / div;
        uint16_t b = accB[ox] / div;
        dst[ox] = (r << 11) | (g << 5) | b;
      }
    }
    memset(accR, 0, sizeof(accR));
    memset(accG, 0, sizeof(accG));
    memset(accB, 0, sizeof(accB));
  }
  return 1;
}

const char *LOGO_FILES[] = {"/NSBM_TFT.png", "/NSBM_logo.png"};

bool drawSdLogoInner() {
  if (!sdCardReady) {
    logoError = "Logo: SD card not ready";
    Serial.println(logoError);
    return false;
  }

  bool foundAny = false;
  for (const char *path : LOGO_FILES) {
    if (!SD.exists(path)) continue;
    foundAny = true;

    int rc = png->open(path, pngOpen, pngClose, pngRead, pngSeek, pngDraw);
    if (rc != PNG_SUCCESS) {
      logoError = String("Logo error ") + rc + " (" + path + ")";
      Serial.println(logoError);
      continue;
    }

    int w = png->getWidth();
    int h = png->getHeight();
    int scale = max((w + LOGO_BOX_W - 1) / LOGO_BOX_W, (h + LOGO_BOX_H - 1) / LOGO_BOX_H);
    if (scale < 1) scale = 1;
    logoScale = scale;
    logoOutW = min(w / scale, LOGO_MAX_OUT_W);
    logoOutH = h / scale;
    logoX = (320 - logoOutW) / 2;
    logoY = 16 + (LOGO_BOX_H - logoOutH) / 2;
    memset(accR, 0, sizeof(accR));
    memset(accG, 0, sizeof(accG));
    memset(accB, 0, sizeof(accB));
    Serial.printf("logo %s: %dx%d, bpp=%d, type=%d, alpha=%d, scale 1/%d -> %dx%d\n",
                  path, w, h, png->getBpp(), png->getPixelType(), png->hasAlpha(),
                  scale, logoOutW, logoOutH);

    logoBuf = (uint16_t *)malloc(logoOutW * logoOutH * sizeof(uint16_t));
    if (!logoBuf) {
      png->close();
      logoError = "Logo: buffer alloc failed";
      Serial.println(logoError);
      return false;
    }

    rc = png->decode(NULL, 0);
    png->close();

    if (rc == PNG_SUCCESS) {
      tft.startWrite();
      tft.pushImage(logoX, logoY, logoOutW, logoOutH, logoBuf);
      tft.endWrite();

      free(logoBuf);
      logoBuf = nullptr;
      logoError = "";
      return true;
    }

    free(logoBuf);
    logoBuf = nullptr;
    logoError = String("Logo decode error ") + rc;
    Serial.println(logoError);
  }

  if (!foundAny) {
    logoError = "Logo file not found on SD";
    Serial.println(logoError);
  }
  return false;
}

bool drawSdLogo() {
  png = new PNG();
  if (!png) {
    logoError = "Logo: out of memory";
    Serial.println(logoError);
    return false;
  }
  bool ok = drawSdLogoInner();
  delete png;
  png = nullptr;
  return ok;
}

void showBootSplash() {
  tft.fillScreen(TFT_WHITE);
  tft.fillRect(0, 0, 320, 10, CLR_NSBM_GREEN);
  tft.fillRect(0, 230, 320, 10, CLR_NSBM_GREEN);

  if (!drawSdLogo()) {
    tft.fillRoundRect(40, 26, 240, 86, 10, CLR_NSBM_GREEN);
    tft.setTextColor(TFT_WHITE, CLR_NSBM_GREEN);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("NSBM", 160, 56, 4);
    tft.drawString("GREEN UNIVERSITY", 160, 88, 2);
  }

  tft.drawFastHLine(30, 138, 260, CLR_NSBM_GREEN);

  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(CLR_NSBM_DARK, TFT_WHITE);
  tft.drawString("Autonomous Usher Robot", 160, 158, 4);

  tft.drawFastHLine(45, 184, 42, CLR_NSBM_GREEN);
  tft.setTextColor(CLR_NSBM_GREEN, TFT_WHITE);
  tft.drawString("by Path Finders", 160, 184, 2);
  tft.drawFastHLine(233, 184, 42, CLR_NSBM_GREEN);

  if (logoError.length() > 0) {
    tft.setTextColor(CLR_DANGER_RED, TFT_WHITE);
    tft.drawString(logoError, 160, 205, 1);
  }
  tft.setTextColor(CLR_TEXT_MUTED, TFT_WHITE);
  tft.drawString("Touch the screen now to recalibrate touch", 160, 218, 1);

  unsigned long t0 = millis();
  while (millis() - t0 < 6000) {
    TSPoint p;
    if (touchPressed(p)) recalRequested = true;
    delay(30);
  }
}

// ============================== UI ==================================
void drawHeaderBar() {
  tft.fillRect(0, 0, 320, 36, CLR_CARD);
  tft.drawFastHLine(0, 36, 320, CLR_BORDER);

  // Drive mode pill (tap = toggle AUTO / MANUAL)
  uint16_t pillColor;
  const char *modeLabel;
  if (!mainOnline) {
    pillColor = CLR_OFFLINE;
    modeLabel = "DISCONNECTED";
  } else if (desiredAuto) {
    pillColor = CLR_NSBM_GREEN;
    modeLabel = "AUTO LINE FOLLOW";
  } else {
    pillColor = CLR_WEB_CYAN;
    modeLabel = "MANUAL";
  }
  tft.fillRoundRect(6, 5, 198, 26, 13, pillColor);
  tft.setTextColor(mainOnline ? TFT_BLACK : CLR_TEXT_MAIN, pillColor);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(modeLabel, 105, 18, 2);

  // Link dots: M = robot (ESP-NOW), W = website (phone on the hotspot)
  tft.setTextColor(CLR_TEXT_MUTED, CLR_CARD);
  tft.setTextDatum(MC_DATUM);
  tft.drawString("M", 216, 18, 2);
  tft.fillCircle(229, 18, 5, mainOnline ? CLR_NSBM_GREEN : CLR_DANGER_RED);
  tft.drawString("W", 244, 18, 2);
  tft.fillCircle(257, 18, 5, webOnline ? CLR_NSBM_GREEN : CLR_DANGER_RED);
}

void drawTouchButton(int x, int y, int w, int h, uint16_t bgColor, uint16_t textColor, const char *label) {
  tft.fillRoundRect(x, y, w, h, 8, bgColor);
  tft.drawRoundRect(x, y, w, h, 8, CLR_BORDER);
  tft.setTextColor(textColor, bgColor);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(label, x + (w / 2), y + (h / 2), 2);
}

// Red STOP at x = 10, then three page buttons at 87 / 164 / 241, y = 190
void drawNavButtons(const char *l0, uint16_t bg0, uint16_t fg0,
                    const char *l1, uint16_t bg1, uint16_t fg1,
                    const char *l2, uint16_t bg2, uint16_t fg2) {
  drawTouchButton(10,  190, 70, 42, CLR_DANGER_RED, TFT_WHITE, "STOP");
  drawTouchButton(87,  190, 70, 42, bg0, fg0, l0);
  drawTouchButton(164, 190, 70, 42, bg1, fg1, l1);
  drawTouchButton(241, 190, 70, 42, bg2, fg2, l2);
}

void drawCard(int x, int y, int w, int h) {
  tft.fillRoundRect(x, y, w, h, 8, CLR_CARD);
  tft.drawRoundRect(x, y, w, h, 8, CLR_BORDER);
}

void clearIfForced() {
  if (forceFullRedraw) {
    tft.fillScreen(CLR_BG);
    forceFullRedraw = false;
  }
}

// Big centered name. Tries: font 4 x2, font 4, font 4 on two lines, font 2 on two lines, truncated font 2.
void drawBigName(const String &fullName, int cx, int cy, uint16_t fg, uint16_t bg) {
  const int maxW = 292;
  String name = fullName.substring(0, 48);
  tft.setTextColor(fg, bg);
  tft.setTextDatum(MC_DATUM);

  tft.setTextSize(2);
  if (tft.textWidth(name, 4) <= maxW) {
    tft.drawString(name, cx, cy, 4);
    tft.setTextSize(1);
    return;
  }
  tft.setTextSize(1);
  if (tft.textWidth(name, 4) <= maxW) {
    tft.drawString(name, cx, cy, 4);
    return;
  }

  // Two lines: split at the space nearest the middle
  int len = name.length(), mid = len / 2, splitAt = -1;
  for (int i = 1; i < len - 1; i++)
    if (name[i] == ' ' && (splitAt < 0 || abs(i - mid) < abs(splitAt - mid))) splitAt = i;

  if (splitAt > 0) {
    String a = name.substring(0, splitAt);
    String b = name.substring(splitAt + 1);
    if (max(tft.textWidth(a, 4), tft.textWidth(b, 4)) <= maxW) {
      tft.drawString(a, cx, cy - 16, 4);
      tft.drawString(b, cx, cy + 16, 4);
      return;
    }
    if (max(tft.textWidth(a, 2), tft.textWidth(b, 2)) <= maxW) {
      tft.drawString(a, cx, cy - 10, 2);
      tft.drawString(b, cx, cy + 10, 2);
      return;
    }
  }

  String t = name;
  while (t.length() > 1 && tft.textWidth(t + "...", 2) > maxW) t.remove(t.length() - 1);
  if (t.length() < name.length()) t += "...";
  tft.drawString(t, cx, cy, 2);
}

// ---------- PAGE 1: MAIN (robot status + big VIP name) ----------
void drawMainDashboard() {
  clearIfForced();
  drawHeaderBar();
  drawCard(10, 42, 300, 142);

  // Status line (robot state, or a toast message)
  tft.setTextDatum(MC_DATUM);
  if (toastActive && statusToast.length() > 0) {
    tft.setTextColor(CLR_WARN_AMBER, CLR_CARD);
    tft.drawString(statusToast, 160, 56, 2);
  } else {
    uint16_t sc;
    const char *st = robotStatusText(sc);
    tft.setTextColor(sc, CLR_CARD);
    tft.drawString(st, 160, 56, 2);
  }

  String name;
  int idx, total;
  getVipSnapshot(name, idx, total);

  if (total == 0) {
    tft.setTextColor(CLR_TEXT_MUTED, CLR_CARD);
    tft.drawString("NO NAMES IN QUEUE", 160, 106, 4);
    tft.drawString("Add names on the web page", 160, 142, 2);
    tft.drawString("and press SYNC", 160, 160, 2);
  } else {
    tft.setTextColor(CLR_WEB_CYAN, CLR_CARD);
    tft.drawString("NOW WELCOMING", 160, 80, 2);
    drawBigName(name, 160, 118, CLR_TEXT_MAIN, CLR_CARD);
    tft.setTextColor(CLR_TEXT_MUTED, CLR_CARD);
    tft.setTextDatum(MC_DATUM);
    tft.drawString(String(idx + 1) + " / " + String(total), 160, 170, 2);
  }

  drawNavButtons("< PREV", CLR_CARD, CLR_TEXT_MAIN,
                 "NEXT >", CLR_NSBM_DARK, TFT_WHITE,
                 "INFO", CLR_CARD, CLR_WEB_CYAN);
}

// ---------- PAGE 2: ROBOT INFO ----------
void drawTelemetryScreen() {
  clearIfForced();
  drawHeaderBar();
  drawCard(10, 42, 300, 142);

  if (!mainOnline) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(CLR_DANGER_RED, CLR_CARD);
    tft.drawString("NOT CONNECTED", 160, 100, 4);
    tft.setTextColor(toastActive ? CLR_WARN_AMBER : CLR_TEXT_MUTED, CLR_CARD);
    tft.drawString(toastActive ? statusToast : String("Waiting for the robot..."), 160, 132, 2);
    drawNavButtons("MODE", CLR_NSBM_DARK, TFT_WHITE,
                   "HOME", CLR_CARD, TFT_WHITE,
                   "NEXT", CLR_CARD, CLR_WEB_CYAN);
    return;
  }

  tft.setTextDatum(ML_DATUM);

  uint16_t sc;
  const char *st = robotStatusText(sc);
  tft.setTextColor(CLR_TEXT_MUTED, CLR_CARD);
  tft.drawString("State", 18, 54, 2);
  tft.setTextColor(sc, CLR_CARD);
  tft.drawString(st, 90, 54, 2);

  tft.setTextColor(CLR_TEXT_MUTED, CLR_CARD);
  tft.drawString("Mode", 18, 74, 2);
  tft.setTextColor(CLR_TEXT_MAIN, CLR_CARD);
  tft.drawString(desiredAuto ? "AUTO" : "MANUAL", 90, 74, 2);
  tft.setTextColor(CLR_TEXT_MUTED, CLR_CARD);
  tft.drawString("PKT", 168, 74, 2);
  tft.setTextColor(CLR_TEXT_MAIN, CLR_CARD);
  tft.drawString(String(stats.pkts), 218, 74, 2);

  tft.setTextColor(CLR_TEXT_MUTED, CLR_CARD);
  tft.drawString("Tray", 18, 94, 2);
  tft.setTextColor(trayHasLoad ? CLR_NSBM_GREEN : CLR_TEXT_MAIN, CLR_CARD);
  tft.drawString(trayHasLoad ? "LOADED" : "EMPTY", 90, 94, 2);
  tft.setTextColor(CLR_TEXT_MUTED, CLR_CARD);
  tft.drawString("Load", 168, 94, 2);
  tft.setTextColor(CLR_TEXT_MAIN, CLR_CARD);
  tft.drawString(String((int)round(loadReading)), 218, 94, 2);

  tft.setTextColor(CLR_TEXT_MUTED, CLR_CARD);
  tft.drawString("Path", 18, 114, 2);
  tft.setTextColor(obstacle ? CLR_DANGER_RED : CLR_NSBM_GREEN, CLR_CARD);
  tft.drawString(obstacle ? "OBSTACLE" : "CLEAR", 90, 114, 2);

  // IR bits from MAIN (bit 0..7)
  for (int i = 0; i < 8; i++) {
    bool active = bitRead(irBits, i);
    int boxX = 16 + i * 36;
    uint16_t bg = active ? CLR_NSBM_GREEN : 0x2945;
    tft.fillRoundRect(boxX, 134, 28, 20, 4, bg);
    tft.setTextColor(active ? TFT_BLACK : CLR_TEXT_MUTED, bg);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("IR" + String(i + 1), boxX + 14, 144, 1);
  }

  tft.setTextDatum(ML_DATUM);
  if (toastActive && statusToast.length() > 0) {
    tft.setTextColor(CLR_WARN_AMBER, CLR_CARD);
    tft.drawString(statusToast, 18, 170, 2);
  }

  drawNavButtons("MODE", CLR_NSBM_DARK, TFT_WHITE,
                 "HOME", CLR_CARD, TFT_WHITE,
                 "NEXT", CLR_CARD, CLR_WEB_CYAN);
}

// ---------- PAGE 3: LINKS + WEBSITE / VIP QUEUE ----------
void drawFittedName(const String &s, int cx, int cy, int maxW, uint16_t fg, uint16_t bg) {
  tft.setTextColor(fg, bg);
  tft.setTextDatum(MC_DATUM);
  if (tft.textWidth(s, 4) <= maxW) {
    tft.drawString(s, cx, cy, 4);
    return;
  }
  String t = s;
  if (tft.textWidth(t, 2) > maxW) {
    while (t.length() > 1 && tft.textWidth(t + "...", 2) > maxW) t.remove(t.length() - 1);
    t += "...";
  }
  tft.drawString(t, cx, cy, 2);
}

void drawLinkRow(int x, int y, const char *name, bool online, unsigned long lastRx, const String &detail = String()) {
  tft.fillCircle(x + 5, y, 5, online ? CLR_NSBM_GREEN : CLR_DANGER_RED);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(CLR_TEXT_MAIN, CLR_CARD);
  tft.drawString(name, x + 18, y, 2);

  const char *st = online ? "CONNECTED" : (lastRx == 0 ? "NEVER SEEN" : "OFFLINE");
  tft.setTextColor(online ? CLR_NSBM_GREEN : CLR_DANGER_RED, CLR_CARD);
  tft.drawString(st, x + 100, y, 2);

  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(CLR_TEXT_MUTED, CLR_CARD);
  if (online && detail.length() > 0) {
    tft.drawString(detail, 302, y, 2);
  } else if (lastRx != 0) {
    tft.drawString(String((millis() - lastRx) / 1000.0, 1) + "s ago", 302, y, 2);
  }
}

void drawVipArrow(int x, int y, const char *label, bool enabled) {
  uint16_t bg = enabled ? CLR_NSBM_DARK : CLR_BG;
  tft.fillRoundRect(x, y, 26, 24, 6, bg);
  tft.drawRoundRect(x, y, 26, 24, 6, CLR_BORDER);
  tft.setTextColor(enabled ? TFT_WHITE : CLR_TEXT_MUTED, bg);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(label, x + 13, y + 12, 2);
}

void drawWebScreen() {
  clearIfForced();
  drawHeaderBar();

  String clientsTxt = String(webClients) + (webClients == 1 ? " phone" : " phones");
  drawCard(10, 42, 300, 46);
  drawLinkRow(18, 55, "ROBOT", mainOnline, lastMainRxMs);
  drawLinkRow(18, 75, "WEBSITE", webOnline, millis(), clientsTxt);

  drawCard(10, 92, 300, 92);

  String vip;
  int idx, total;
  getVipSnapshot(vip, idx, total);

  drawVipArrow(14, 96, "<", total > 0 && idx > 0);
  drawVipArrow(280, 96, ">", total > 0 && idx < total - 1);
  if (total > 0) drawFittedName(vip, 160, 108, 220, webOnline ? CLR_WEB_CYAN : CLR_TEXT_MAIN, CLR_CARD);
  else drawFittedName("(queue empty)", 160, 108, 220, CLR_TEXT_MUTED, CLR_CARD);

  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(CLR_TEXT_MAIN, CLR_CARD);
  String q = (total > 0) ? "Queue: " + String(idx + 1) + " / " + String(total) : String("Queue: empty");
  tft.drawString(q + "   Drive: " + String(dirName(desiredDir)), 18, 130, 2);
  tft.drawString("Wi-Fi: " + String(AP_SSID) + "   " + WiFi.softAPIP().toString(), 18, 148, 2);
  tft.drawString("Phones: " + String(webClients) +
                 "   Mode: " + String(desiredAuto ? "AUTO" : "MANUAL") +
                 "   Load: " + String((mainOnline && trayHasLoad) ? "YES" : "NO"), 18, 166, 2);

  drawNavButtons("PREV", CLR_CARD, CLR_WEB_CYAN,
                 "HOME", CLR_NSBM_DARK, TFT_WHITE,
                 "NEXT", CLR_CARD, CLR_WEB_CYAN);
}

// ---------- PAGE 4: STORED TELEMETRY (SD LOG) ----------
// CSV row: Time_ms,Mode,State,HasLoad,LoadReading,Obstacle,IR
String fmtLogRow(const String &line) {
  unsigned long ms = 0;
  char mode[8] = "", st[16] = "";
  int ld = 0, obs = 0, ir = 0;
  float lr = 0;
  int n = sscanf(line.c_str(), "%lu,%7[^,],%15[^,],%d,%f,%d,%d",
                 &ms, mode, st, &ld, &lr, &obs, &ir);
  if (n < 6) return line.substring(0, 48);
  char buf[72];
  unsigned long sec = ms / 1000;
  snprintf(buf, sizeof(buf), "%lu:%02lu %s %s L%.0f%s",
           sec / 60, sec % 60, mode, st, lr, obs ? " OBS" : "");
  return String(buf);
}

void refreshLogInfo() {
  lastLogInfoMs = millis();
  logInfoDirty = false;
  logTailCount = 0;
  logFileSize = 0;
  if (!sdCardReady) return;

  File f = SD.open(LOG_FILE, FILE_READ);
  if (!f) return;
  logFileSize = f.size();
  size_t start = (logFileSize > 640) ? (logFileSize - 640) : 0;
  f.seek(start);
  String chunk = f.readString();
  f.close();

  int end = chunk.length();
  while (logTailCount < 4 && end > 0) {
    while (end > 0 && (chunk[end - 1] == '\n' || chunk[end - 1] == '\r')) end--;
    if (end <= 0) break;
    int nl = chunk.lastIndexOf('\n', end - 1);
    if (nl < 0 && start > 0) break;
    String line = chunk.substring(nl + 1, end);
    line.trim();
    if (line.length() > 0 && !line.startsWith("Time_ms")) logTail[logTailCount++] = fmtLogRow(line);
    if (nl < 0) break;
    end = nl;
  }
}

void drawLogScreen() {
  clearIfForced();
  drawHeaderBar();

  if (logInfoDirty || (millis() - lastLogInfoMs > 4000)) refreshLogInfo();

  drawCard(10, 42, 300, 86);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(sdCardReady ? CLR_TEXT_MAIN : CLR_DANGER_RED, CLR_CARD);
  String sdLine = sdCardReady
      ? "SD: OK " + String((double)sdCardBytes / (1024.0 * 1024.0 * 1024.0), 1) + " GB   Log: " +
        String(logFileSize / 1024.0, 1) + " KB"
      : String("SD: NOT READY");
  tft.drawString(sdLine, 18, 54, 2);

  tft.setTextColor(CLR_TEXT_MAIN, CLR_CARD);
  tft.drawString("Rows logged this boot: " + String(stats.logRows), 18, 74, 2);
  tft.drawString("Max load: " + String((int)round(stats.maxLoad)) + "   Packets: " + String(stats.pkts), 18, 94, 2);
  tft.drawString("E-stops: " + String(stats.eStops) + "   Obstacles: " + String(stats.obstacleEvents), 18, 114, 2);

  drawCard(10, 132, 300, 52);
  tft.setTextColor(CLR_TEXT_MUTED, CLR_CARD);
  tft.drawString("LAST LOG ENTRIES (newest first)", 18, 138, 1);
  if (logTailCount == 0) {
    tft.drawString(sdCardReady ? "No entries yet" : "No SD card", 18, 156, 1);
  } else {
    tft.setTextColor(CLR_TEXT_MAIN, CLR_CARD);
    for (int i = 0; i < logTailCount; i++) tft.drawString(logTail[i], 18, 149 + i * 9, 1);
  }

  drawNavButtons("PREV", CLR_CARD, CLR_WEB_CYAN,
                 "HOME", CLR_NSBM_DARK, TFT_WHITE,
                 "RECAL", CLR_CARD, CLR_WARN_AMBER);
}

void drawActivePage() {
  switch (activePage) {
    case PAGE_MAIN:  drawMainDashboard();   break;
    case PAGE_TELEM: drawTelemetryScreen(); break;
    case PAGE_WEB:   drawWebScreen();       break;
    case PAGE_LOG:   drawLogScreen();       break;
  }
}

// ========================= TOUCH ACTIONS ============================
void handleTouchInput() {
  if (millis() - lastTouchTimeMs < 300) return;

  TSPoint p;
  if (!touchPressed(p)) return;
  lastTouchTimeMs = millis();

  int tx, ty;
  mapTouch(p, tx, ty);
#if TOUCH_DEBUG
  Serial.printf("touch raw x=%d y=%d z=%d -> screen x=%d y=%d\n", p.x, p.y, p.z, tx, ty);
#endif

  // Mode pill in header toggles AUTO / MANUAL
  if (ty <= 38 && tx >= 6 && tx <= 204) {
    toggleMode();
    return;
  }

  // VIP previous / next arrows on the WEB page
  if (activePage == PAGE_WEB && ty >= 94 && ty <= 124) {
    if (tx >= 10 && tx <= 60)   { vipStep(-1); return; }
    if (tx >= 260 && tx <= 310) { vipStep(+1); return; }
  }

  if (ty < 185) return;

  int btn = (tx < 84) ? 0 : (tx < 161 ? 1 : (tx < 238 ? 2 : 3));
  if (btn == 0) {                    // red STOP button, same spot on every page
    emergencyStop();
    return;
  }
  btn -= 1;                          // 0..2 = the three page buttons
  switch (activePage) {
    case PAGE_MAIN:
      if (btn == 0) vipStep(-1);
      else if (btn == 1) vipStep(+1);
      else gotoPage(PAGE_TELEM);
      break;
    case PAGE_TELEM:
      if (btn == 0) toggleMode();
      else if (btn == 1) gotoPage(PAGE_MAIN);
      else gotoPage(PAGE_WEB);
      break;
    case PAGE_WEB:
      if (btn == 0) gotoPage(PAGE_TELEM);
      else if (btn == 1) gotoPage(PAGE_MAIN);
      else gotoPage(PAGE_LOG);
      break;
    case PAGE_LOG:
      if (btn == 0) gotoPage(PAGE_WEB);
      else if (btn == 1) gotoPage(PAGE_MAIN);
      else {
        runCalibration();            // blocks; the website reconnects by itself afterwards
        lastTouchTimeMs = millis();
        gotoPage(PAGE_LOG);
      }
      break;
  }
}

// =========================== SD LOGGING =============================
void logTelemetryToSd() {
  if (!sdCardReady || !mainOnline || (millis() - lastSdLogMs < 5000)) return;
  lastSdLogMs = millis();

  File logFile = SD.open(LOG_FILE, FILE_APPEND);
  if (logFile) {
    logFile.printf("%lu,%s,%s,%d,%.1f,%d,%d\n",
      millis(),
      desiredAuto ? "AUTO" : "MAN",
      stateName(robotState),
      trayHasLoad ? 1 : 0,
      loadReading,
      obstacle ? 1 : 0,
      irBits);
    logFile.close();
    stats.logRows++;
    logInfoDirty = true;
  }
}

// ============================ SETUP / LOOP ==========================
void setup() {
  Serial.begin(115200);
  listLock = xSemaphoreCreateRecursiveMutex();
  rxQueue = xQueueCreate(8, sizeof(MainToAuxPacket));
  analogReadResolution(10);          // kept: the resistive touch panel reads use this resolution

  tft.init();
  tft.setRotation(1);                // 320 x 240 landscape
  tft.setSwapBytes(true);            // pushImage() takes native RGB565 values

  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (SD.begin(SD_CS_PIN, SPI, 4000000)) {
    sdCardReady = true;

    File root = SD.open("/");
    while (File e = root.openNextFile()) {
      Serial.printf("SD file: %s (%u bytes)\n", e.name(), (unsigned)e.size());
      e.close();
    }
    root.close();

    sdCardBytes = SD.cardSize();
    if (!SD.exists(LOG_FILE)) {
      File f = SD.open(LOG_FILE, FILE_WRITE);
      if (f) {
        f.println("Time_ms,Mode,State,HasLoad,LoadReading,Obstacle,IR");
        f.close();
      }
    }
  } else {
    Serial.println("SD init failed");
  }

  if (!LittleFS.begin(true)) Serial.println("LittleFS mount failed");
  else if (!LittleFS.exists("/index.html")) Serial.println("WARNING: /index.html missing in LittleFS (upload the data folder)");
  loadListFromFlash();

  showBootSplash();                  // touching the screen here requests recalibration

  loadCalibration();
  if (!calValid || recalRequested) {
    runCalibration();
  } else {
    Serial.printf("calibration loaded: swap=%d x0=%d x1=%d y0=%d y1=%d\n",
                  calSwap, calX0, calX1, calY0, calY1);
  }

  startNetwork();                    // after the splash, so the logo buffer is already freed

  Serial.print("AUX BOARD MAC (put this in the MAIN sketch as auxBoardMAC): ");
  Serial.println(WiFi.macAddress());

  forceFullRedraw = true;
  uiDirty = true;
}

void loop() {
  handleTouchInput();

  // Telemetry from MAIN
  MainToAuxPacket pkt;
  while (xQueueReceive(rxQueue, &pkt, 0) == pdTRUE) handleMainPacket(pkt);

  // Connection state changes redraw the header dots
  bool mA = isMainAlive();
  bool wA = (webClients > 0);
  if (mA != mainOnline || wA != webOnline) {
    if (mA != mainOnline) broadcastTelemetryFlag = true;
    mainOnline = mA;
    webOnline = wA;
    forceFullRedraw = true;
    uiDirty = true;
  }

  // Safety: manual drive needs a steady repeat from the phone
  if (!desiredAuto && desiredDir != DIR_STOP && millis() - lastDriveCmdMs > MANUAL_CMD_TIMEOUT_MS) {
    desiredDir = DIR_STOP;
  }

  // Command heartbeat to MAIN
  if (millis() - lastCmdSend >= CMD_INTERVAL_MS) {
    lastCmdSend = millis();
    sendCommandToMain();
  }

  serviceWeb();

  if (toastActive && millis() > toastExpireMs) {
    toastActive = false;
    uiDirty = true;
  }

  // WEB and LOG pages show ages / file info, so refresh them once a second
  if ((activePage == PAGE_WEB || activePage == PAGE_LOG) && millis() - lastSlowRefreshMs >= 1000) {
    uiDirty = true;
  }

  if (forceFullRedraw) uiDirty = true;

  if (uiDirty && (millis() - lastDrawMs >= 120)) {
    uiDirty = false;
    lastDrawMs = millis();
    lastSlowRefreshMs = millis();
    drawActivePage();
  }

  logTelemetryToSd();
  delay(2);                          // let the Wi-Fi / web tasks breathe
}