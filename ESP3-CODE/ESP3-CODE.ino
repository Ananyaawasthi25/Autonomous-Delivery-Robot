/*
 * ============================================================
 *  SMART RESTAURANT SERVING ROBOT — ESP32
 * ============================================================
 *  Line-following robot with WiFi web UI, ultrasonic obstacle
 *  avoidance, LCD display, and multi-table delivery.
 *
 *  Developed By: Anjali, Bharti, Abhay, Ananya,
 *                Shrijesh, Arpit, Akshara
 * ============================================================
 */

#include <LiquidCrystal_I2C.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>

// ======================== CONFIG ========================

const char *ssid = "Tecno";
const char *password = "tecno2024";
WebServer server(80);

LiquidCrystal_I2C lcd(0x27, 16, 2);

// ======================== PIN MAP ========================

// Motor Driver
#define ENA 14
#define IN1 27
#define IN2 26
#define ENB 25
#define IN3 33
#define IN4 32

// IR Line Sensors
#define IR_LEFT 34
#define IR_CENTER 35
#define IR_RIGHT 23

// Ultrasonic
#define TRIG 5
#define ECHO 18

// Indicators
#define LED 2
#define BUZZER 4

// ======================== SENSOR POLARITY ========================
//
// Each sensor is auto-detected INDEPENDENTLY at boot.
// Place the robot ON the black line before powering on.
// If auto-detect fails for a sensor, you can flip its polarity
// via the web UI (/flippolarity) and the override propagates to all.
//
//   LOW  = sensor outputs LOW  on black line
//   HIGH = sensor outputs HIGH on black line

int LINE_VALUE_L = LOW; // Auto-detected for LEFT sensor
int LINE_VALUE_C = LOW; // Auto-detected for CENTER sensor
int LINE_VALUE_R = LOW; // Auto-detected for RIGHT sensor

bool onLine(int pin) {
  if (pin == IR_LEFT)   return digitalRead(pin) == LINE_VALUE_L;
  if (pin == IR_CENTER) return digitalRead(pin) == LINE_VALUE_C;
  if (pin == IR_RIGHT)  return digitalRead(pin) == LINE_VALUE_R;
  return false;
}

// ======================== SPEED TUNING ========================
// Motor speeds: base=40, turn=20, max cap=50

#define BASE_SPEED 40
#define TURN_SPEED_FAST 50
#define TURN_SPEED_SLOW 20
#define SHARP_TURN_FAST 50
#define SHARP_TURN_SLOW 10
#define NODE_CLEAR_SPEED 40

// ======================== STATE MACHINE ========================

enum State {
  IDLE,
  DELIVER,
  APPROACH_TABLE, // Ultrasonic approach: stop at 5 cm
  SERVING,        // Stopped at table, 7-sec greeting wait
  RETURN_CLEAR_NODE,
  RETURNING,
  ATTACK_MODE // Continuous forward, stops on obstacle
};

State state = IDLE;

int targetTable = 0;
int nodeCount = 0;
bool nodeFlag = false;
bool emergencyStop = false;

unsigned long stateStartMs = 0;
const unsigned long SERVE_WAIT_MS = 7000; // 7 sec customer pickup wait

// Distance at which the robot stops in front of the table
#define TABLE_DIST_CM 5

long lastDistance = 999;
String lastStatus = "Waiting for order";

// ======================== TIMING ========================

unsigned long lastUltrasonicMs = 0;
unsigned long lastDebugPrintMs = 0;
unsigned long lastLcdUpdateMs = 0;
unsigned long lastObstacleBeepMs = 0;
unsigned long nodeClearStartMs = 0;
unsigned long greetingCycleMs = 0; // LCD greeting rotation timer

// Obstacle confirmation: require 3 consecutive short reads
int obstacleConfirmCount = 0;
#define OBSTACLE_CONFIRM_NEEDED 3
#define OBSTACLE_DIST_CM 15

// ======================== BUZZER ========================

unsigned long beepEndTime = 0;

void updateBuzzer() {
  if (beepEndTime > 0 && millis() >= beepEndTime) {
    digitalWrite(BUZZER, LOW);
    beepEndTime = 0;
  }
}

void startBeep(int duration) {
  digitalWrite(BUZZER, HIGH);
  beepEndTime = millis() + duration;
}

void beep(int n) {
  for (int i = 0; i < n; i++) {
    digitalWrite(BUZZER, HIGH);
    delay(100);
    digitalWrite(BUZZER, LOW);
    delay(100);
  }
}

void beepPatternReady() {
  beep(2);
  delay(100);
  beep(1);
}
void beepPatternDone() { beep(4); }

// ======================== LCD ========================

void lcdLine(const String &l1, const String &l2) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(l1);
  lcd.setCursor(0, 1);
  lcd.print(l2);
}

void lcdUpdate(const String &l1, const String &l2) {
  if (millis() - lastLcdUpdateMs < 500)
    return;
  lastLcdUpdateMs = millis();
  lcd.setCursor(0, 0);
  lcd.print(l1);
  lcd.setCursor(0, 1);
  lcd.print(l2);
}

// ======================== PWM ========================

#define CH_A 0
#define CH_B 1

void setupPWM() {
  ledcSetup(CH_A, 1000, 8);
  ledcAttachPin(ENA, CH_A);

  ledcSetup(CH_B, 1000, 8);
  ledcAttachPin(ENB, CH_B);
}

void setSpeed(int left, int right) {
  ledcWrite(CH_A, constrain(left, 0, 255));
  ledcWrite(CH_B, constrain(right, 0, 255));
}

// ======================== MOTOR CONTROL ========================

void forward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void backward() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void stopBot() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  setSpeed(0, 0);
}

// ======================== ULTRASONIC ========================
//
// pulseIn timeout = 15000 µs  →  max useful range ~255 cm.
// If no echo arrives (timeout), we KEEP the previous lastDistance
// instead of jumping to a fake value — this prevents lag spikes.

long readDistanceCM() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  long d = pulseIn(ECHO, HIGH, 15000); // 15 ms timeout (~255 cm max)
  if (d == 0)
    return -1; // Signal: no valid echo this cycle
  return (long)(d * 0.034 / 2);
}

void updateDistance() {
  if (millis() - lastUltrasonicMs < 100)
    return;
  lastUltrasonicMs = millis();
  long fresh = readDistanceCM();
  if (fresh > 0)
    lastDistance = fresh; // Only update when we got a real echo
  // If fresh == -1 (timeout), lastDistance stays at its last valid value
}

// Returns true if obstacle is CONFIRMED (multiple consecutive reads)
bool isObstacleConfirmed() {
  if (lastDistance > 0 && lastDistance < OBSTACLE_DIST_CM) {
    obstacleConfirmCount++;
  } else {
    obstacleConfirmCount = 0;
  }
  return obstacleConfirmCount >= OBSTACLE_CONFIRM_NEEDED;
}

// ======================== LINE FOLLOWING ========================

void followLine() {
  bool L = onLine(IR_LEFT);
  bool C = onLine(IR_CENTER);
  bool R = onLine(IR_RIGHT);

  // --- NODE DETECTION: all 3 sensors on line ---
  if (L && C && R) {
    if (!nodeFlag) {
      nodeCount++;
      nodeFlag = true;
      startBeep(100);
      Serial.print(">>> NODE #");
      Serial.println(nodeCount);
    }
    // Drive straight through the node
    forward();
    setSpeed(BASE_SPEED, BASE_SPEED);
    return;
  }

  // Reset node flag once we leave the intersection
  if (nodeFlag) {
    nodeFlag = false;
  }

  // --- NORMAL LINE FOLLOWING ---
  if (C && !L && !R) {
    // Perfectly centered
    forward();
    setSpeed(BASE_SPEED, BASE_SPEED);
  } else if (C && L && !R) {
    // Drifting left
    forward();
    setSpeed(TURN_SPEED_FAST, TURN_SPEED_SLOW);
  } else if (C && !L && R) {
    // Drifting right
    forward();
    setSpeed(TURN_SPEED_SLOW, TURN_SPEED_FAST);
  } else if (L && !C && !R) {
    // Far left — sharp right correction
    forward();
    setSpeed(SHARP_TURN_FAST, SHARP_TURN_SLOW);
  } else if (!L && !C && R) {
    // Far right — sharp left correction
    forward();
    setSpeed(SHARP_TURN_SLOW, SHARP_TURN_FAST);
  } else {
    // Lost the line completely — stop
    stopBot();
    Serial.println("!!! LINE LOST");
  }
}

// ======================== DEBUG PRINT ========================

void printDebug() {
  if (millis() - lastDebugPrintMs < 500)
    return;
  lastDebugPrintMs = millis();

  int rawL = digitalRead(IR_LEFT);
  int rawC = digitalRead(IR_CENTER);
  int rawR = digitalRead(IR_RIGHT);

  Serial.print("[");
  Serial.print(stateName());
  Serial.print("] RAW: L=");
  Serial.print(rawL);
  Serial.print(" C=");
  Serial.print(rawC);
  Serial.print(" R=");
  Serial.print(rawR);
  Serial.print(" | onLine: L=");
  Serial.print(onLine(IR_LEFT));
  Serial.print(" C=");
  Serial.print(onLine(IR_CENTER));
  Serial.print(" R=");
  Serial.print(onLine(IR_RIGHT));
  Serial.print(" | Nodes=");
  Serial.print(nodeCount);
  Serial.print(" | Dist=");
  Serial.print(lastDistance);
  Serial.print("cm | LINE_VALUE=");
  Serial.println(LINE_VALUE == LOW ? "LOW" : "HIGH");
}

// ======================== STATE NAME ========================

String stateName() {
  switch (state) {
  case IDLE:
    return "IDLE";
  case DELIVER:
    return "DELIVERING";
  case APPROACH_TABLE:
    return "APPROACH";
  case SERVING:
    return "SERVING";
  case RETURN_CLEAR_NODE:
    return "RETURN_PREP";
  case RETURNING:
    return "RETURNING";
  case ATTACK_MODE:
    return "ATTACK";
  }
  return "UNKNOWN";
}

// ======================== JSON STATUS ========================

void handleStatus() {
  String json = "{";
  json += "\"state\":\"" + stateName() + "\",";
  json += "\"table\":" + String(targetTable) + ",";
  json += "\"nodes\":" + String(nodeCount) + ",";
  json += "\"distance\":" + String(lastDistance) + ",";
  json += "\"emergency\":" + String(emergencyStop ? "true" : "false") + ",";
  json += "\"ir_raw_L\":" + String(digitalRead(IR_LEFT)) + ",";
  json += "\"ir_raw_C\":" + String(digitalRead(IR_CENTER)) + ",";
  json += "\"ir_raw_R\":" + String(digitalRead(IR_RIGHT)) + ",";
  json += "\"ir_onLine_L\":" + String(onLine(IR_LEFT) ? "true" : "false") + ",";
  json +=
      "\"ir_onLine_C\":" + String(onLine(IR_CENTER) ? "true" : "false") + ",";
  json +=
      "\"ir_onLine_R\":" + String(onLine(IR_RIGHT) ? "true" : "false") + ",";
  json += "\"pol_L\":\"" + String(LINE_VALUE_L == LOW ? "LOW" : "HIGH") + "\",";
  json += "\"pol_C\":\"" + String(LINE_VALUE_C == LOW ? "LOW" : "HIGH") + "\",";
  json += "\"pol_R\":\"" + String(LINE_VALUE_R == LOW ? "LOW" : "HIGH") + "\",";
  json += "\"obstacle_count\":" + String(obstacleConfirmCount) + ",";
  json += "\"message\":\"" + lastStatus + "\"";
  json += "}";
  server.send(200, "application/json", json);
}

// ======================== SENSOR ENDPOINT ========================

void handleSensors() {
  int rawL = digitalRead(IR_LEFT);
  int rawC = digitalRead(IR_CENTER);
  int rawR = digitalRead(IR_RIGHT);

  String html = "<html><head><meta http-equiv='refresh' content='1'>";
  html +=
      "<meta name='viewport' content='width=device-width, initial-scale=1'>";
  html += "<style>body{background:#111;color:#fff;font-family:monospace;font-"
          "size:18px;padding:20px}";
  html += ".on{color:#0f0;font-weight:bold} "
          ".off{color:#f44;font-weight:bold}</style></head><body>";
  html += "<h2>SENSOR DEBUG (auto-refresh 1s)</h2>";
  html += "<p>LINE_VALUE = <b>" + String(LINE_VALUE == LOW ? "LOW" : "HIGH") +
          "</b></p>";
  html += "<hr>";
  html += "<p>LEFT  (GPIO34): Raw=" + String(rawL) + "  →  <span class='" +
          String(onLine(IR_LEFT) ? "on'>ON LINE" : "off'>OFF line") +
          "</span></p>";
  html += "<p>CENTER(GPIO35): Raw=" + String(rawC) + "  →  <span class='" +
          String(onLine(IR_CENTER) ? "on'>ON LINE" : "off'>OFF line") +
          "</span></p>";
  html += "<p>RIGHT (GPIO23): Raw=" + String(rawR) + "  →  <span class='" +
          String(onLine(IR_RIGHT) ? "on'>ON LINE" : "off'>OFF line") +
          "</span></p>";
  html += "<hr>";
  html += "<p>Ultrasonic: " + String(lastDistance) + " cm</p>";
  html += "<p>State: " + stateName() + "</p>";
  html += "<p>Nodes: " + String(nodeCount) + "</p>";
  html += "<p>Obstacle confirms: " + String(obstacleConfirmCount) + "/" +
          String(OBSTACLE_CONFIRM_NEEDED) + "</p>";
  html += "<hr>";
  // Motor test removed
  html += "<p><a href='/flippolarity' style='color:#ff0'>→ Flip Sensor "
          "Polarity</a></p>";
  html += "</body></html>";

  server.send(200, "text/html", html);
}

// ======================== WEB UI ========================

void handleRoot() {
  String html = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Smart Robot Control</title>
<style>
  :root{
    --bg1:#090c16;--bg2:#10192f;--card:#0f172acc;--line:#24324f;
    --accent:#56ccf2;--accent2:#2f80ed;--danger:#ff4d4d;
    --text:#f5f7fb;--muted:#aab4c5;--success:#2ee59d;
  }
  *{box-sizing:border-box}
  body{
    margin:0;font-family:Inter,Segoe UI,Arial,sans-serif;
    color:var(--text);min-height:100vh;
    background:
      radial-gradient(circle at top left,#1a2a4a 0%,transparent 35%),
      radial-gradient(circle at top right,#13264f 0%,transparent 28%),
      linear-gradient(135deg,var(--bg1),var(--bg2));
  }
  .wrap{max-width:1100px;margin:0 auto;padding:20px}
  .hero{
    padding:24px 20px;border:1px solid var(--line);border-radius:24px;
    background:linear-gradient(180deg,rgba(255,255,255,.06),rgba(255,255,255,.03));
    box-shadow:0 20px 60px rgba(0,0,0,.35);backdrop-filter:blur(12px);
  }
  h1{margin:0;font-size:30px;letter-spacing:.3px}
  .sub{margin-top:8px;color:var(--muted);font-size:14px}
  .statusbar{
    margin-top:16px;display:grid;
    grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:10px;
  }
  .chip{
    padding:14px 12px;border-radius:16px;
    background:rgba(255,255,255,.06);border:1px solid var(--line);text-align:left;
  }
  .chip small{display:block;color:var(--muted);margin-bottom:6px}
  .chip strong{font-size:16px}
  .controls{margin-top:18px;display:flex;gap:12px;flex-wrap:wrap}
  .btn{
    border:none;border-radius:16px;padding:14px 18px;color:white;
    font-weight:700;cursor:pointer;
    transition:.2s transform,.2s box-shadow;
    box-shadow:0 10px 24px rgba(0,0,0,.25);
  }
  .btn:active{transform:scale(.97)}
  .primary{background:linear-gradient(135deg,var(--accent),var(--accent2))}
  .ghost{background:rgba(255,255,255,.08);border:1px solid var(--line)}
  .danger{background:linear-gradient(135deg,#ff6b6b,#c62828)}
  .success{background:linear-gradient(135deg,#2ee59d,#1abc9c)}
  .warn{background:linear-gradient(135deg,#f39c12,#e67e22)}
  .grid{
    margin-top:18px;display:grid;
    grid-template-columns:repeat(2,minmax(0,1fr));gap:14px;
  }
  @media(min-width:700px){.grid{grid-template-columns:repeat(5,minmax(0,1fr))}}
  .tablebtn{
    min-height:74px;border:none;border-radius:18px;
    background:linear-gradient(135deg,rgba(86,204,242,.22),rgba(47,128,237,.22));
    color:var(--text);font-size:18px;font-weight:800;cursor:pointer;
    border:1px solid rgba(255,255,255,.08);
    transition:.2s transform,.2s background,.2s box-shadow;
  }
  .tablebtn:hover{
    transform:translateY(-2px);
    background:linear-gradient(135deg,rgba(86,204,242,.35),rgba(47,128,237,.35));
    box-shadow:0 14px 30px rgba(0,0,0,.25);
  }
  .tablebtn:active{transform:scale(.95)}
  .sensor-bar{
    margin-top:18px;padding:14px;border-radius:16px;
    background:rgba(255,255,255,.04);border:1px solid var(--line);
  }
  .sensor-bar h3{margin:0 0 10px;font-size:14px;color:var(--muted)}
  .sensor-dots{display:flex;gap:16px;justify-content:center}
  .dot{
    width:50px;height:50px;border-radius:50%;
    display:flex;align-items:center;justify-content:center;
    font-size:12px;font-weight:700;border:2px solid var(--line);
    transition:.3s background,.3s border-color;
  }
  .dot.on{background:var(--success);border-color:var(--success);color:#000}
  .dot.off{background:rgba(255,255,255,.06);color:var(--muted)}
  .footer{margin-top:18px;color:var(--muted);font-size:13px;text-align:center}
  .pulse{
    display:inline-block;width:10px;height:10px;border-radius:50%;
    background:#2ee59d;box-shadow:0 0 0 0 rgba(46,229,157,.7);
    animation:pulse 1.7s infinite;margin-right:8px;
  }
  @keyframes pulse{
    0%{box-shadow:0 0 0 0 rgba(46,229,157,.7)}
    70%{box-shadow:0 0 0 14px rgba(46,229,157,0)}
    100%{box-shadow:0 0 0 0 rgba(46,229,157,0)}
  }
</style>
</head>
<body>
<div class="wrap">
  <div class="hero">
    <h1>Smart Restaurant Robot Panel</h1>
    <div class="sub"><span class="pulse"></span>Live control for table delivery</div>

    <div class="statusbar">
      <div class="chip"><small>State</small><strong id="state">Loading...</strong></div>
      <div class="chip"><small>Target Table</small><strong id="table">-</strong></div>
      <div class="chip"><small>Nodes</small><strong id="nodes">0</strong></div>
      <div class="chip"><small>Distance</small><strong id="distance">-</strong></div>
      <div class="chip"><small>Polarity</small><strong id="polarity">-</strong></div>
      <div class="chip"><small>Message</small><strong id="msg">-</strong></div>
    </div>

    <div class="sensor-bar">
      <h3>IR Sensors (live) — Green = ON the line</h3>
      <div class="sensor-dots">
        <div class="dot off" id="sL">L</div>
        <div class="dot off" id="sC">C</div>
        <div class="dot off" id="sR">R</div>
      </div>
    </div>

    <div class="controls">
      <button class="btn primary" onclick="sendCmd('/stop')">Stop</button>
      <button class="btn ghost" onclick="sendCmd('/reset')">Reset</button>
      <button class="btn danger" onclick="sendCmd('/emergency')">Emergency</button>
      <button class="btn warn" onclick="sendCmd('/flippolarity')">Flip Polarity</button>
      <button class="btn danger" onclick="sendCmd('/attack')" style="background:linear-gradient(135deg,#ff416c,#ff4b2b);font-size:16px;padding:16px 24px">⚡ Attack</button>
    </div>

    <div class="grid">
      <button class="tablebtn" onclick="sendCmd('/t1')">Table 1</button>
      <button class="tablebtn" onclick="sendCmd('/t2')">Table 2</button>
      <button class="tablebtn" onclick="sendCmd('/t3')">Table 3</button>
      <button class="tablebtn" onclick="sendCmd('/t4')">Table 4</button>
      <button class="tablebtn" onclick="sendCmd('/t5')">Table 5</button>
      <button class="tablebtn" onclick="sendCmd('/t6')">Table 6</button>
      <button class="tablebtn" onclick="sendCmd('/t7')">Table 7</button>
      <button class="tablebtn" onclick="sendCmd('/t8')">Table 8</button>
      <button class="tablebtn" onclick="sendCmd('/t9')">Table 9</button>
      <button class="tablebtn" onclick="sendCmd('/t10')">Table 10</button>
    </div>

    <div class="footer">
      <a href="/sensors" style="color:#56ccf2">Open Sensor Debug Page</a><br><br>
      Developed By Anjali, Bharti, Abhay, Ananya, Shrijesh, Arpit, Akshara
    </div>
  </div>
</div>

<script>
async function sendCmd(path){
  try{
    const r = await fetch(path);
    const t = await r.text();
    document.getElementById('msg').innerText = t || 'OK';
  }catch(e){
    document.getElementById('msg').innerText = 'Connection error';
  }
}

async function refreshStatus(){
  try{
    const r = await fetch('/status');
    const s = await r.json();
    document.getElementById('state').innerText = s.state;
    document.getElementById('table').innerText = s.table ? s.table : '-';
    document.getElementById('nodes').innerText = s.nodes;
    document.getElementById('distance').innerText = s.distance + ' cm';
    document.getElementById('polarity').innerText = s.line_value;
    document.getElementById('msg').innerText = s.message;

    setDot('sL', s.ir_onLine_L);
    setDot('sC', s.ir_onLine_C);
    setDot('sR', s.ir_onLine_R);
  }catch(e){}
}

function setDot(id, isOn){
  var el = document.getElementById(id);
  el.className = isOn ? 'dot on' : 'dot off';
}

setInterval(refreshStatus, 600);
refreshStatus();
</script>
</body>
</html>
)rawliteral";

  server.send(200, "text/html", html);
}

// ======================== DELIVERY HELPERS ========================

void startDelivery(int t) {
  if (state != IDLE) {
    Serial.println("!! Robot busy, ignoring delivery request");
    return;
  }
  emergencyStop = false;
  targetTable = t;
  nodeCount = 0;
  nodeFlag = false;
  obstacleConfirmCount = 0;
  state = DELIVER;
  lastStatus = "Delivering to Table " + String(t);
  lcdLine("Delivering...", "Table " + String(t));
  beepPatternReady();
  Serial.print("=== DELIVERY -> Table ");
  Serial.println(t);
}

void handleStop() {
  emergencyStop = false;
  state = IDLE;
  targetTable = 0;
  nodeCount = 0;
  nodeFlag = false;
  stopBot();
  lastStatus = "Stopped";
  lcdLine("Robot Stopped", "Waiting...");
  Serial.println("=== STOPPED");
}

void handleEmergency() {
  emergencyStop = true;
  state = IDLE;
  targetTable = 0;
  nodeCount = 0;
  nodeFlag = false;
  stopBot();
  digitalWrite(LED, HIGH);
  lastStatus = "EMERGENCY STOP";
  lcdLine("EMERGENCY STOP", "Robot halted");
  beep(2);
  Serial.println("!!! EMERGENCY STOP");
}

void handleReset() {
  emergencyStop = false;
  state = IDLE;
  targetTable = 0;
  nodeCount = 0;
  nodeFlag = false;
  stopBot();
  digitalWrite(LED, LOW);
  lastStatus = "Reset";
  lcdLine("System Reset", "Ready");
  beep(1);
  Serial.println("=== RESET");
}

// (Motor Test removed)

// Attack mode: drive forward continuously, stop ONLY on obstacle
void handleAttack() {
  emergencyStop = false;
  state = ATTACK_MODE;
  obstacleConfirmCount = 0;
  lastStatus = "ATTACK MODE!";
  lcdLine("ATTACK MODE!", "Full speed ahead");
  beep(3);
  Serial.println("=== ATTACK MODE ENGAGED");
  server.send(200, "text/plain",
              "Attack mode: driving forward until obstacle!");
}

// Flip polarity for ALL sensors together (toggle LOW<->HIGH)
void handleFlipPolarity() {
  int newVal = (LINE_VALUE_C == LOW) ? HIGH : LOW;
  LINE_VALUE_L = newVal;
  LINE_VALUE_C = newVal;
  LINE_VALUE_R = newVal;
  String pol = (newVal == LOW) ? "LOW" : "HIGH";
  lastStatus = "Polarity -> " + pol;
  lcdLine("Polarity: " + pol, "Check sensors");
  Serial.print("=== POLARITY FLIPPED to ");
  Serial.println(pol);
  server.send(200, "text/plain", "Polarity flipped to " + pol);
}

// ======================== AUTO-DETECT POLARITY ========================
//
// Reads each sensor individually 20 times.
// Majority reading while on the line = that sensor's LINE_VALUE.
// Place robot ON the black line before powering on!

int detectSensorPolarity(int pin, const char* name) {
  int lowCount = 0, highCount = 0;
  for (int i = 0; i < 20; i++) {
    if (digitalRead(pin) == LOW) lowCount++;
    else highCount++;
    delay(25);
  }
  int result = (lowCount >= highCount) ? LOW : HIGH;
  Serial.print("  ");
  Serial.print(name);
  Serial.print(" -> LOW=");
  Serial.print(lowCount);
  Serial.print(" HIGH=");
  Serial.print(highCount);
  Serial.print(" => LINE_VALUE=");
  Serial.println(result == LOW ? "LOW" : "HIGH");
  return result;
}

void autoDetectPolarity() {
  Serial.println("\n======== AUTO-DETECT SENSOR POLARITY (per sensor) ========");
  Serial.println("  (Robot should be ON the black line now)");

  LINE_VALUE_L = detectSensorPolarity(IR_LEFT,   "LEFT  ");
  LINE_VALUE_C = detectSensorPolarity(IR_CENTER, "CENTER");
  LINE_VALUE_R = detectSensorPolarity(IR_RIGHT,  "RIGHT ");

  Serial.println("\n  Verification (should all say YES):");
  Serial.print("  LEFT   onLine = "); Serial.println(onLine(IR_LEFT)   ? "YES" : "NO -- pot needs adjustment");
  Serial.print("  CENTER onLine = "); Serial.println(onLine(IR_CENTER) ? "YES" : "NO -- pot needs adjustment");
  Serial.print("  RIGHT  onLine = "); Serial.println(onLine(IR_RIGHT)  ? "YES" : "NO -- pot needs adjustment");

  if (!onLine(IR_CENTER))
    Serial.println("\n  !! CRITICAL: Center sensor not detecting line! Check wiring.");
  if (!onLine(IR_LEFT))
    Serial.println("  !! WARNING: Left sensor not detecting line. Turn its pot slowly CW.");
  if (!onLine(IR_RIGHT))
    Serial.println("  !! WARNING: Right sensor not detecting line. Turn its pot slowly CW.");

  Serial.println("===========================================================\n");
}

// ======================== SETUP ========================

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n\n===== SMART SERVING ROBOT v2.0 =====\n");

  // Motor pins
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // IR sensor pins
  pinMode(IR_LEFT, INPUT);
  pinMode(IR_CENTER, INPUT);
  pinMode(IR_RIGHT, INPUT);

  // Ultrasonic
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  // Indicators
  pinMode(LED, OUTPUT);
  pinMode(BUZZER, OUTPUT);
  digitalWrite(LED, LOW);
  digitalWrite(BUZZER, LOW);

  // Motor PWM
  setupPWM();
  stopBot();

  // LCD
  lcd.begin();
  lcd.backlight();
  lcdLine("Robot Booting", "Please wait...");

  // Auto-detect sensor polarity
  delay(300);
  autoDetectPolarity();

  // Show polarity on LCD
  String pol = (LINE_VALUE == LOW) ? "LOW" : "HIGH";
  lcdLine("Polarity: " + pol, "Connecting WiFi");

  // WiFi
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(ssid, password);

  Serial.print("Connecting WiFi");
  int timeout = 0;
  while (WiFi.status() != WL_CONNECTED && timeout < 30) {
    delay(400);
    Serial.print(".");
    timeout++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("\nIP: ");
    Serial.println(WiFi.localIP());
    lcdLine("WiFi OK!", WiFi.localIP().toString());
  } else {
    Serial.println("\nWiFi FAILED - offline mode");
    lcdLine("WiFi FAILED", "Offline mode");
  }

  // Routes
  server.on("/", handleRoot);
  server.on("/status", handleStatus);
  server.on("/sensors", handleSensors);

  server.on("/stop", []() {
    handleStop();
    server.send(200, "text/plain", "Stopped");
  });
  server.on("/emergency", []() {
    handleEmergency();
    server.send(200, "text/plain", "Emergency stop");
  });
  server.on("/reset", []() {
    handleReset();
    server.send(200, "text/plain", "Reset OK");
  });

  server.on("/attack", handleAttack);
  server.on("/flippolarity", handleFlipPolarity);

  server.on("/t1", []() {
    startDelivery(1);
    server.send(200, "text/plain", "Table 1");
  });
  server.on("/t2", []() {
    startDelivery(2);
    server.send(200, "text/plain", "Table 2");
  });
  server.on("/t3", []() {
    startDelivery(3);
    server.send(200, "text/plain", "Table 3");
  });
  server.on("/t4", []() {
    startDelivery(4);
    server.send(200, "text/plain", "Table 4");
  });
  server.on("/t5", []() {
    startDelivery(5);
    server.send(200, "text/plain", "Table 5");
  });
  server.on("/t6", []() {
    startDelivery(6);
    server.send(200, "text/plain", "Table 6");
  });
  server.on("/t7", []() {
    startDelivery(7);
    server.send(200, "text/plain", "Table 7");
  });
  server.on("/t8", []() {
    startDelivery(8);
    server.send(200, "text/plain", "Table 8");
  });
  server.on("/t9", []() {
    startDelivery(9);
    server.send(200, "text/plain", "Table 9");
  });
  server.on("/t10", []() {
    startDelivery(10);
    server.send(200, "text/plain", "Table 10");
  });

  server.begin();

  lastStatus = "Waiting for order";
  lcdLine("Ready!", "Select a table");
  beep(2);

  Serial.println("===== ROBOT READY =====\n");
}

// ======================== MAIN LOOP ========================

void loop() {
  server.handleClient();
  updateBuzzer();

  // Emergency stop
  if (emergencyStop) {
    stopBot();
    digitalWrite(LED, HIGH);
    return;
  }

  // Ultrasonic (rate limited)
  updateDistance();

  // Debug (rate limited)
  printDebug();

  // (Motor Test removed)

  // ---- ATTACK MODE: forward until obstacle ----
  if (state == ATTACK_MODE) {
    if (lastDistance > 0 && lastDistance <= 50) { // Stop at <= 50 cm
      stopBot();
      state = IDLE;
      lastStatus = "Attack stopped! Obstacle at " + String(lastDistance) + "cm";
      lcdLine("OBSTACLE HIT!", "Dist:" + String(lastDistance) + "cm");
      beep(5);
      digitalWrite(LED, HIGH);
      Serial.print("=== ATTACK STOPPED - obstacle at ");
      Serial.print(lastDistance);
      Serial.println("cm");
    } else {
      forward();
      setSpeed(60, 60); // Attack speed = 60
      digitalWrite(LED, LOW);
      lcdUpdate("ATTACK MODE!    ",
                "Dist:" + String(lastDistance) + "cm      ");
    }
    return;
  }

  // ---- Obstacle detection (only when moving) ----
  if (state == DELIVER || state == RETURNING || state == RETURN_CLEAR_NODE) {
    if (isObstacleConfirmed()) {
      stopBot();
      digitalWrite(LED, HIGH);
      lastStatus = "Obstacle! " + String(lastDistance) + "cm";
      lcdUpdate("OBSTACLE!       ",
                "Dist:" + String(lastDistance) + "cm      ");

      if (millis() - lastObstacleBeepMs > 1000) {
        startBeep(100);
        lastObstacleBeepMs = millis();
      }
      return; // Don't run state machine
    } else {
      digitalWrite(LED, LOW);
    }
  }

  // ==================== STATE MACHINE ====================
  switch (state) {

  case IDLE:
    stopBot();
    lastStatus = "Waiting for order";
    lcdUpdate("Waiting Order   ", "Ready           ");
    break;

  case DELIVER:
    lastStatus = "Delivering to T" + String(targetTable);
    lcdUpdate("Delivering...   ", "T" + String(targetTable) +
                                      " Node:" + String(nodeCount) + "     ");

    followLine();

    // Once the target node count is reached, switch to ultrasonic approach
    if (nodeCount >= targetTable) {
      stopBot();
      state = APPROACH_TABLE;
      obstacleConfirmCount = 0;
      lastStatus = "Approaching Table " + String(targetTable);
      lcdLine("Approaching...", "Table " + String(targetTable));
      Serial.print("=== NODE REACHED — approaching Table ");
      Serial.println(targetTable);
    }
    break;

  // ---- APPROACH_TABLE: inch forward until <= TABLE_DIST_CM ----
  case APPROACH_TABLE:
    updateDistance(); // extra fresh reading in this critical phase
    if (lastDistance > 0 && lastDistance <= TABLE_DIST_CM) {
      // Table detected at 5 cm — stop and start serving wait
      stopBot();
      state = SERVING;
      stateStartMs = millis();
      greetingCycleMs = millis();
      lastStatus = "Serving Table " + String(targetTable);
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Here is your");
      lcd.setCursor(0, 1);
      lcd.print("tasty meal! :)");
      beep(3);
      Serial.print("=== TABLE DETECTED at ");
      Serial.print(lastDistance);
      Serial.println("cm — waiting 7s");
    } else {
      // Slowly inch forward on the line toward the table
      forward();
      setSpeed(25, 25); // slow approach speed, well under 50 cap
      lcdUpdate("Approaching...  ",
                "Dist:" + String(lastDistance) + "cm      ");
    }
    break;

  // ---- SERVING: stopped at table, rotating greeting messages ----
  case SERVING: {
    stopBot();
    unsigned long elapsed = millis() - stateStartMs;
    lastStatus =
        "Waiting " + String((SERVE_WAIT_MS - elapsed) / 1000 + 1) + "s...";

    // Rotate LCD greeting every 2.3 seconds
    unsigned long greetIdx = (millis() - greetingCycleMs) / 2300;
    switch (greetIdx % 3) {
    case 0:
      lcdUpdate("Here is your    ", "tasty meal! :)  ");
      break;
    case 1:
      lcdUpdate("Enjoy your meal!", "Bon Appetit!    ");
      break;
    case 2:
      lcdUpdate("Thank you for   ", "visiting us!    ");
      break;
    }

    if (elapsed >= SERVE_WAIT_MS) {
      // 7 seconds done — return to base
      state = RETURN_CLEAR_NODE;
      nodeCount = 0;
      nodeFlag = true; // We're sitting on or near a node, suppress first
      stateStartMs = millis();
      obstacleConfirmCount = 0;
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Returning...");
      lcd.setCursor(0, 1);
      lcd.print("Back to base");
      beep(2);
      Serial.println("=== 7s DONE — returning to base");
    }
    break;
  }

  case RETURN_CLEAR_NODE: {
    bool L = onLine(IR_LEFT);
    bool C = onLine(IR_CENTER);
    bool R = onLine(IR_RIGHT);

    forward();
    setSpeed(NODE_CLEAR_SPEED, NODE_CLEAR_SPEED);

    // Once not all 3 sensors on line, we've left the node
    if (!(L && C && R)) {
      nodeFlag = false;
      state = RETURNING;
      nodeCount = 0;
      lastStatus = "Returning to base";
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Returning...");
      lcd.setCursor(0, 1);
      lcd.print("Back to base");
      Serial.println("=== RETURNING: node cleared");
    }

    // Safety: timeout after 3s
    if (millis() - stateStartMs > 3000) {
      nodeFlag = false;
      state = RETURNING;
      nodeCount = 0;
      Serial.println("=== RETURN_CLEAR: timeout, forcing return");
    }
    break;
  }

  case RETURNING:
    lastStatus = "Returning";
    lcdUpdate("Returning...    ", "Nodes:" + String(nodeCount) + "         ");

    followLine();

    if (nodeCount >= 1) {
      stopBot();
      state = IDLE;
      targetTable = 0;
      lastStatus = "Task done!";
      lcd.clear();
      lcd.setCursor(0, 0);
      lcd.print("Task Complete!");
      lcd.setCursor(0, 1);
      lcd.print("Back at base");
      beepPatternDone();
      Serial.println("=== TASK COMPLETE");
    }
    break;

  default:
    break;
  }
}
