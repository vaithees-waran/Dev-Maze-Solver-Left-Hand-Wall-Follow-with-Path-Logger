/*************************************************************************
 *  LinkX Maze Solver — Left-Hand Wall-Follow with Path Logger
 *  Board   : Gbro STEM AI Robotics ESP32-S3 (LinkX Dev Board)
 *
 *  DESIGN NOTE: This build treats the 3 IR sensors as short-range WALL
 *  PROXIMITY detectors (front-left, front-center, front-right), and
 *  solves the maze with the classic "left-hand on the wall" rule:
 *  always try to turn left first, then straight, then right, then
 *  U-turn as a last resort. Movement is grid-based: each maze "cell"
 *  is a timed forward pulse, and each turn is a timed 90°/180° pivot
 *  (no encoders on this board, so timing is calibrated instead).
 *
 *  FEATURES
 *   - AP dashboard @ 192.168.4.1, WebSocket-driven
 *   - Auto-Solve mode (autonomous) + Manual override D-pad
 *   - Every move (Forward/Left/Right/Back) is logged to LittleFS and
 *     streamed live to the dashboard as a path-replay chip list
 *   - Safety cap on total moves to prevent infinite-loop runaway
 *   - RGB status + buzzer alerts, OTA updates
 *
 *  LIBRARIES REQUIRED: ESPAsyncWebServer, AsyncTCP, ArduinoJson, LittleFS, ArduinoOTA
 *  SETUP: Upload /data to LittleFS BEFORE flashing this sketch.
 *
 *  WIRING (IR wall-proximity sensors, digital OUT):
 *   Left   -> GPIO35      Center -> GPIO36      Right -> GPIO37
 *   Assumes LOW = wall detected. Flip WALL_ACTIVE_LOW if your modules
 *   are wired the opposite way.
 *
 *  CALIBRATION: Tune FORWARD_CELL_MS / TURN_90_MS / TURN_180_MS below
 *  to match your chassis speed and maze cell size before relying on
 *  Auto-Solve mode.
 *************************************************************************/

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <ArduinoOTA.h>

// ================= WIFI CONFIG =================
const char* AP_SSID     = "LinkX-MazeSolver";
const char* AP_PASSWORD = "12345678";
const char* STA_SSID     = "";
const char* STA_PASSWORD = "";

// ================= MOTOR PINS =================
#define IN1 11
#define IN2 10
#define PWMA 12
#define IN3 46
#define IN4 13
#define PWMB 3

// ================= RGB + BUZZER =================
#define RED_PIN   45
#define GREEN_PIN 48
#define BLUE_PIN  47
#define BUZZER    14

// ================= IR WALL SENSORS =================
#define LEFT_IR   35
#define CENTER_IR 36
#define RIGHT_IR  37
#define WALL_ACTIVE_LOW true   // true: LOW = wall detected. Flip if wired opposite.

const int pwmFreq = 5000;
const int pwmResolution = 8;

// ================= MOVEMENT CALIBRATION (tune for your chassis) =================
const unsigned long FORWARD_CELL_MS = 400;   // time to advance one maze cell
const unsigned long TURN_90_MS      = 300;   // time to pivot ~90 degrees
const unsigned long TURN_180_MS     = 600;   // time to pivot ~180 degrees
const int MAX_MOVES = 300;                   // safety cap to prevent infinite loops

// ================= STATE =================
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

String mode = "manual";      // "auto" or "manual"
String currentMotion = "stop";
bool leftWall=false, centerWall=false, rightWall=false;
int moveCount = 0;

unsigned long lastSensorPoll = 0;
const unsigned long SENSOR_INTERVAL_MS = 50;
unsigned long lastBroadcast = 0;
const unsigned long BROADCAST_INTERVAL_MS = 200;
unsigned long lastManualCmd = 0;
const unsigned long DEADMAN_MS = 800;
unsigned long lastStepTime = 0;
const unsigned long STEP_COOLDOWN_MS = 150;   // pause between auto-solve decisions

// ================= RGB / BUZZER =================
void setRGB(int r,int g,int b){ ledcWrite(RED_PIN,r); ledcWrite(GREEN_PIN,g); ledcWrite(BLUE_PIN,b); }
void rgbIdle(){ setRGB(0,60,0); }
void rgbSolving(){ setRGB(0,0,80); }
void rgbDeadEnd(){ setRGB(120,0,0); }
void rgbBoot(){ setRGB(80,0,80); }
void beep(int times,int onMs,int offMs){
  for(int i=0;i<times;i++){ digitalWrite(BUZZER,HIGH); delay(onMs); digitalWrite(BUZZER,LOW); if(i<times-1) delay(offMs); }
}

// ================= MOTOR FUNCTIONS =================
void motorForward(){ digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorBackward(){ digitalWrite(IN1,LOW);digitalWrite(IN2,HIGH);digitalWrite(IN3,LOW);digitalWrite(IN4,HIGH); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorPivotLeft(){ digitalWrite(IN1,LOW);digitalWrite(IN2,HIGH);digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorPivotRight(){ digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);digitalWrite(IN3,LOW);digitalWrite(IN4,HIGH); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorStop(){ digitalWrite(IN1,LOW);digitalWrite(IN2,LOW);digitalWrite(IN3,LOW);digitalWrite(IN4,LOW); ledcWrite(PWMA,0);ledcWrite(PWMB,0); }

void applyMotion(const String &cmd){
  currentMotion = cmd;
  if(cmd=="forward") motorForward();
  else if(cmd=="backward") motorBackward();
  else if(cmd=="left") motorPivotLeft();
  else if(cmd=="right") motorPivotRight();
  else motorStop();
}

// ================= IR READ =================
bool readWall(int pin){
  int v = digitalRead(pin);
  return WALL_ACTIVE_LOW ? (v == LOW) : (v == HIGH);
}

// ================= LOGGING =================
void logEvent(const String &text){
  File f = LittleFS.open("/log.csv","a");
  if(!f) return;
  if(f.size() > 200000){
    f.close();
    LittleFS.remove("/log_old.csv");
    LittleFS.rename("/log.csv","/log_old.csv");
    f = LittleFS.open("/log.csv","a");
  }
  f.printf("%lu,%s\n", millis(), text.c_str());
  f.close();
}
void broadcastEvent(const String &text){
  logEvent(text);
  StaticJsonDocument<128> doc;
  doc["event"] = text;
  String out; serializeJson(doc, out);
  ws.textAll(out);
}
void logMove(const String &move){
  File f = LittleFS.open("/path.csv","a");
  if(f){ f.printf("%lu,%s\n", millis(), move.c_str()); f.close(); }
  StaticJsonDocument<64> doc;
  doc["move"] = move;
  String out; serializeJson(doc, out);
  ws.textAll(out);
}

// ================= MAZE-SOLVE STEP (blocking timed pivot/forward, left-hand rule) =================
void doForwardCell(){
  applyMotion("forward");
  delay(FORWARD_CELL_MS);
  applyMotion("stop");
  logMove("F");
}
void doTurnLeftThenForward(){
  applyMotion("left");
  delay(TURN_90_MS);
  applyMotion("stop");
  logMove("L");
  doForwardCell();
}
void doTurnRightThenForward(){
  applyMotion("right");
  delay(TURN_90_MS);
  applyMotion("stop");
  logMove("R");
  doForwardCell();
}
void doTurnAroundThenForward(){
  applyMotion("right");
  delay(TURN_180_MS);
  applyMotion("stop");
  logMove("B");
  doForwardCell();
}

void mazeSolveStep(){
  leftWall   = readWall(LEFT_IR);
  centerWall = readWall(CENTER_IR);
  rightWall  = readWall(RIGHT_IR);

  moveCount++;
  if(moveCount > MAX_MOVES){
    mode = "manual";
    applyMotion("stop");
    broadcastEvent("Safety limit reached (" + String(MAX_MOVES) + " moves) — Auto-Solve stopped");
    rgbIdle();
    return;
  }

  // Left-hand-on-the-wall rule
  if(!leftWall){
    rgbSolving();
    doTurnLeftThenForward();
  } else if(!centerWall){
    rgbSolving();
    doForwardCell();
  } else if(!rightWall){
    rgbSolving();
    doTurnRightThenForward();
  } else {
    // walls on all three sides - dead end, turn around
    rgbDeadEnd();
    beep(2,80,80);
    doTurnAroundThenForward();
  }
}

// ================= WEBSOCKET =================
void handleWsMessage(AsyncWebSocketClient *client, void *arg, uint8_t *data, size_t len){
  AwsFrameInfo *info = (AwsFrameInfo*)arg;
  if(!(info->final && info->index==0 && info->len==len && info->opcode==WS_TEXT)) return;

  StaticJsonDocument<192> doc;
  if(deserializeJson(doc, data, len)) return;
  const char* cmd = doc["cmd"] | "";

  if(!strcmp(cmd,"setMode")){
    const char* m = doc["value"] | "manual";
    mode = String(m);
    applyMotion("stop");
    broadcastEvent(mode=="auto" ? "Auto-Solve started" : "Manual mode");
  } else if(mode=="manual" &&
     (!strcmp(cmd,"forward")||!strcmp(cmd,"backward")||!strcmp(cmd,"left")||!strcmp(cmd,"right")||!strcmp(cmd,"stop"))){
    applyMotion(String(cmd));
    lastManualCmd = millis();
  } else if(!strcmp(cmd,"resetPath")){
    LittleFS.remove("/path.csv");
    moveCount = 0;
    StaticJsonDocument<32> d; d["resetPath"] = true;
    String out; serializeJson(d, out);
    ws.textAll(out);
    broadcastEvent("Path log reset - ready for a new run");
  }
}
void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len){
  if(type==WS_EVT_DATA) handleWsMessage(client, arg, data, len);
}

// ================= SETUP =================
void setup(){
  Serial.begin(115200);
  delay(200);

  pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT); pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  pinMode(BUZZER,OUTPUT);
  pinMode(LEFT_IR, INPUT);
  pinMode(CENTER_IR, INPUT);
  pinMode(RIGHT_IR, INPUT);

  ledcAttach(PWMA,pwmFreq,pwmResolution);
  ledcAttach(PWMB,pwmFreq,pwmResolution);
  ledcAttach(RED_PIN,pwmFreq,pwmResolution);
  ledcAttach(GREEN_PIN,pwmFreq,pwmResolution);
  ledcAttach(BLUE_PIN,pwmFreq,pwmResolution);

  rgbBoot();
  motorStop();

  if(!LittleFS.begin(true)) Serial.println("[ERR] LittleFS mount failed");
  else {
    if(!LittleFS.exists("/log.csv")){ File f=LittleFS.open("/log.csv","w"); if(f){f.println("millis,event"); f.close();} }
    if(!LittleFS.exists("/path.csv")){ File f=LittleFS.open("/path.csv","w"); if(f){f.println("millis,move"); f.close();} }
  }

  WiFi.mode(strlen(STA_SSID) ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.print("[AP] IP: "); Serial.println(WiFi.softAPIP());
  if(strlen(STA_SSID)){
    WiFi.begin(STA_SSID, STA_PASSWORD);
    unsigned long start = millis();
    while(WiFi.status()!=WL_CONNECTED && millis()-start<8000) delay(300);
  }

  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.serveStatic("/log.csv", LittleFS, "/log.csv");
  server.serveStatic("/path.csv", LittleFS, "/path.csv");
  server.onNotFound([](AsyncWebServerRequest *r){ r->send(404,"text/plain","Not found"); });
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.begin();

  ArduinoOTA.setHostname("linkx-mazesolver");
  ArduinoOTA.onStart([](){ rgbBoot(); });
  ArduinoOTA.begin();

  beep(2,60,80);
  rgbIdle();
  logEvent("Boot complete");
  Serial.println("Connect to WiFi \"LinkX-MazeSolver\" and open http://192.168.4.1");
}

// ================= LOOP =================
void loop(){
  ArduinoOTA.handle();
  ws.cleanupClients();
  unsigned long now = millis();

  // --- Live sensor poll (for dashboard display, always active) ---
  if(now - lastSensorPoll >= SENSOR_INTERVAL_MS){
    lastSensorPoll = now;
    if(mode != "auto"){   // in auto mode, mazeSolveStep() reads sensors itself around its blocking moves
      leftWall   = readWall(LEFT_IR);
      centerWall = readWall(CENTER_IR);
      rightWall  = readWall(RIGHT_IR);
    }
  }

  // --- Auto-solve stepping (blocking per-step, throttled by cooldown) ---
  if(mode == "auto" && (now - lastStepTime > STEP_COOLDOWN_MS)){
    lastStepTime = millis();
    mazeSolveStep();
    if(mode == "auto") rgbSolving(); else rgbIdle();
  }

  // --- Manual mode dead-man safety ---
  if(mode=="manual" && currentMotion!="stop" && (now-lastManualCmd>DEADMAN_MS)){
    applyMotion("stop");
  }

  if(mode=="manual" && currentMotion=="stop") rgbIdle();

  // --- Broadcast live sensor/mode state ---
  if(now - lastBroadcast >= BROADCAST_INTERVAL_MS){
    lastBroadcast = now;
    StaticJsonDocument<192> doc;
    doc["left"] = leftWall ? 1 : 0;
    doc["center"] = centerWall ? 1 : 0;
    doc["right"] = rightWall ? 1 : 0;
    doc["mode"] = mode;
    String out; serializeJson(doc, out);
    ws.textAll(out);
  }
}
