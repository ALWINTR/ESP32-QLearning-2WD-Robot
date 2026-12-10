#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

// =============================================================================
// Hardware Pin Definitions (ESP32 DevKit V1)
// =============================================================================
// Motor Driver (L298N / TB6612)
#define PIN_ENA     25  // PWM Left
#define PIN_IN1     18  // Left Motor Forward
#define PIN_IN2     19  // Left Motor Reverse
#define PIN_IN3     16  // Right Motor Forward
#define PIN_IN4     17  // Right Motor Reverse
#define PIN_ENB     26  // PWM Right

// Ultrasonic Sensor (HC-SR04)
#define PIN_TRIG    5   // Trigger Pin
#define PIN_ECHO    34  // Echo Pin (via 1k/2k resistor divider)

// LEDC Hardware PWM Channels
#define PWM_FREQ    1000
#define PWM_RES     8
#define CH_PWM_L    0
#define CH_PWM_R    1

// =============================================================================
// Q-Learning AI State & Hyperparameters
// =============================================================================
#define NUM_STATES   8  // 3 spatial bits: [Near Hazard, Moderate Obstacle, Free Path]
#define NUM_ACTIONS  4  // 0: Forward, 1: Turn Left, 2: Turn Right, 3: Reverse

// Q-Table stored in RAM and mirrored in NVS Flash
static float Q_table[NUM_STATES][NUM_ACTIONS];

// Hyperparameters
static const float ALPHA   = 0.20f;  // Learning rate
static const float GAMMA   = 0.80f;  // Discount factor
static float       EPSILON = 0.25f;  // Exploration probability (decays over time)

// Navigation Speeds
static const int SPEED_FORWARD = 180;
static const int SPEED_TURN    = 200;

enum Action {
  ACT_FORWARD = 0,
  ACT_LEFT    = 1,
  ACT_RIGHT   = 2,
  ACT_REVERSE = 3
};

static const char* ACTION_NAMES[] = {"FORWARD", "TURN_LEFT", "TURN_RIGHT", "REVERSE"};

static bool trainingEnabled = true;
static long totalEpisodes   = 0;
static float lastDistanceCm = 100.0f;
static int lastState        = 0;
static Action lastAction    = ACT_FORWARD;
static float lastReward     = 0.0f;

Preferences prefs;
WebServer webServer(80);

// =============================================================================
// Motor Driver Layer
// =============================================================================
void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  // Left Motor Direction
  if (leftSpeed >= 0) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
  } else {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
  }

  // Right Motor Direction
  if (rightSpeed >= 0) {
    digitalWrite(PIN_IN3, HIGH);
    digitalWrite(PIN_IN4, LOW);
  } else {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, HIGH);
  }

  ledcWrite(CH_PWM_L, constrain(abs(leftSpeed), 0, 255));
  ledcWrite(CH_PWM_R, constrain(abs(rightSpeed), 0, 255));
}

void stopMotors() {
  setMotorSpeeds(0, 0);
}

void executeAction(Action act) {
  switch (act) {
    case ACT_FORWARD: setMotorSpeeds(SPEED_FORWARD, SPEED_FORWARD); break;
    case ACT_LEFT:    setMotorSpeeds(-SPEED_TURN, SPEED_TURN);      break;
    case ACT_RIGHT:   setMotorSpeeds(SPEED_TURN, -SPEED_TURN);      break;
    case ACT_REVERSE: setMotorSpeeds(-SPEED_FORWARD, -SPEED_FORWARD); break;
  }
}

// =============================================================================
// Ultrasonic Distance Measurement
// =============================================================================
float readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  // 20ms timeout -> ~3.4m maximum range
  long duration = pulseIn(PIN_ECHO, HIGH, 20000);
  if (duration == 0) return 350.0f; // Clear open space
  return (float)duration * 0.0343f / 2.0f;
}

// =============================================================================
// Environment State Extraction
// =============================================================================
int computeState(float distanceCm) {
  // Discretize continuous distance into 8 actionable environmental states
  int critical = (distanceCm < 14.0f) ? 1 : 0;
  int caution  = (distanceCm >= 14.0f && distanceCm < 28.0f) ? 1 : 0;
  int clear    = (distanceCm >= 28.0f) ? 1 : 0;

  // Additional pseudo-history sector or proximity bit
  int trapped  = (distanceCm < 8.0f) ? 1 : 0;

  int state = (trapped << 2) | (critical << 1) | caution;
  if (clear && !critical && !caution) state = 0; // State 0 = Wide Open Road
  return constrain(state, 0, NUM_STATES - 1);
}

// =============================================================================
// Q-Learning Policy & Memory Management
// =============================================================================
Action selectAction(int state) {
  // Exploration: Choose random action with probability EPSILON
  if (trainingEnabled && ((float)random(0, 1000) / 1000.0f < EPSILON)) {
    return (Action)random(0, NUM_ACTIONS);
  }

  // Exploitation: Choose action with highest Q-value in current state
  int bestAct = 0;
  float maxQ = Q_table[state][0];
  for (int a = 1; a < NUM_ACTIONS; a++) {
    if (Q_table[state][a] > maxQ) {
      maxQ = Q_table[state][a];
      bestAct = a;
    }
  }
  return (Action)bestAct;
}

void saveBrainToFlash() {
  prefs.begin("ai-brain", false);
  prefs.putBytes("qtable", Q_table, sizeof(Q_table));
  prefs.putFloat("epsilon", EPSILON);
  prefs.putLong("episodes", totalEpisodes);
  prefs.end();
  Serial.println("[AI] Brain state successfully saved to ESP32 Flash (NVS).");
}

void loadBrainFromFlash() {
  prefs.begin("ai-brain", true);
  if (prefs.isKey("qtable")) {
    prefs.getBytes("qtable", Q_table, sizeof(Q_table));
    EPSILON = prefs.getFloat("epsilon", 0.10f);
    totalEpisodes = prefs.getLong("episodes", 0);
    Serial.printf("[AI] Loaded trained brain from Flash! Episodes: %ld | Epsilon: %.3f\n",
                  totalEpisodes, EPSILON);
  } else {
    memset(Q_table, 0, sizeof(Q_table));
    Serial.println("[AI] No existing brain found in Flash. Initializing fresh Q-Table.");
  }
  prefs.end();
}

void resetBrain() {
  prefs.begin("ai-brain", false);
  prefs.clear();
  prefs.end();
  memset(Q_table, 0, sizeof(Q_table));
  EPSILON = 0.25f;
  totalEpisodes = 0;
  Serial.println("[AI] Brain erased. Starting fresh training session.");
}

void printBrainTable() {
  Serial.println("\n=================== LEARNED Q-TABLE (BRAIN) ===================");
  Serial.println(" State |  Forward  | Turn Left | Turn Right |  Reverse  | Status");
  Serial.println("-------+-----------+-----------+------------+-----------+--------------");
  for (int s = 0; s < NUM_STATES; s++) {
    const char* desc = (s == 0) ? "Open Path" : (s >= 4 ? "Trapped Wall" : "Proximity Hazard");
    Serial.printf("   %d   |  %7.2f  |  %7.2f  |   %7.2f  |  %7.2f  | %s\n",
                  s, Q_table[s][0], Q_table[s][1], Q_table[s][2], Q_table[s][3], desc);
  }
  Serial.println("===============================================================\n");
}

// =============================================================================
// Web Dashboard & Telemetry API
// =============================================================================
void handleWebRoot() {
  String html = "<!DOCTYPE html><html><head><meta charset='utf-8'><title>ESP32 AI Robot</title>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
  html += "<style>body{font-family:sans-serif;background:#0f172a;color:#f8fafc;padding:20px;text-align:center;}";
  html += ".card{background:#1e293b;border-radius:12px;padding:20px;max-width:400px;margin:auto;box-shadow:0 4px 6px rgba(0,0,0,0.3);}";
  html += "h1{color:#38bdf8;font-size:22px;} .val{font-size:28px;font-weight:bold;color:#4ade80;margin:10px 0;}";
  html += ".btn{background:#0284c7;color:#fff;border:none;padding:10px 20px;border-radius:6px;cursor:pointer;font-size:16px;margin:5px;}";
  html += "</style><script>setInterval(()=>{fetch('/api').then(r=>r.json()).then(d=>{";
  html += "document.getElementById('dist').innerText=d.dist.toFixed(1)+' cm';";
  html += "document.getElementById('act').innerText=d.act;";
  html += "document.getElementById('rew').innerText=d.reward.toFixed(1);";
  html += "document.getElementById('eps').innerText=d.episodes;";
  html += "});},400);</script></head><body>";
  html += "<div class='card'><h1>🤖 ESP32 AI 2WD Robot</h1>";
  html += "<p>Distance Ahead:</p><div class='val' id='dist'>-- cm</div>";
  html += "<p>Active Action: <strong id='act'>--</strong></p>";
  html += "<p>Episode: <strong id='eps'>0</strong> | Last Reward: <strong id='rew'>0.0</strong></p>";
  html += "<hr style='border-color:#334155'>";
  html += "<button class='btn' onclick=\"fetch('/cmd?c=save')\">💾 Save Brain</button>";
  html += "<button class='btn' style='background:#ef4444' onclick=\"fetch('/cmd?c=reset')\">⚠️ Reset Brain</button>";
  html += "</div></body></html>";
  webServer.send(200, "text/html", html);
}

void handleWebApi() {
  String json = "{";
  json += "\"dist\":" + String(lastDistanceCm, 1) + ",";
  json += "\"state\":" + String(lastState) + ",";
  json += "\"act\":\"" + String(ACTION_NAMES[lastAction]) + "\",";
  json += "\"reward\":" + String(lastReward, 1) + ",";
  json += "\"episodes\":" + String(totalEpisodes) + ",";
  json += "\"epsilon\":" + String(EPSILON, 3);
  json += "}";
  webServer.send(200, "application/json", json);
}

void handleWebCmd() {
  if (webServer.hasArg("c")) {
    String cmd = webServer.arg("c");
    if (cmd == "save") saveBrainToFlash();
    else if (cmd == "reset") resetBrain();
  }
  webServer.send(200, "text/plain", "OK");
}

// =============================================================================
// USB Serial CLI Handling
// =============================================================================
void handleSerialCommands() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim(); cmd.toLowerCase();

  if (cmd == "brain" || cmd == "q" || cmd == "table") {
    printBrainTable();
  } else if (cmd == "save") {
    saveBrainToFlash();
  } else if (cmd == "reset") {
    resetBrain();
  } else if (cmd == "train") {
    trainingEnabled = !trainingEnabled;
    Serial.printf("[AI] Training Mode: %s\n", trainingEnabled ? "ENABLED" : "DISABLED (Pure Exploitation)");
  } else if (cmd == "test_motors") {
    Serial.println("[TEST] Running 1s forward...");
    setMotorSpeeds(SPEED_FORWARD, SPEED_FORWARD); delay(1000);
    Serial.println("[TEST] Running 1s turn left...");
    setMotorSpeeds(-SPEED_TURN, SPEED_TURN); delay(1000);
    Serial.println("[TEST] Running 1s turn right...");
    setMotorSpeeds(SPEED_TURN, -SPEED_TURN); delay(1000);
    stopMotors();
    Serial.println("[TEST] Complete.");
  } else if (cmd == "status") {
    Serial.printf("[STATUS] Dist: %.1f cm | State: %d | Act: %s | Reward: %.1f | Episodes: %ld | Epsilon: %.3f\n",
                  lastDistanceCm, lastState, ACTION_NAMES[lastAction], lastReward, totalEpisodes, EPSILON);
  } else {
    Serial.println("\n--- Available CLI Commands ---");
    Serial.println("  brain       - Print current learned Q-table matrix");
    Serial.println("  save        - Commit current brain to NVS Flash");
    Serial.println("  reset       - Erase brain and start fresh training");
    Serial.println("  train       - Toggle training exploration ON/OFF");
    Serial.println("  test_motors - Test Left/Right motor wiring");
    Serial.println("  status      - Show live sensor & training statistics\n");
  }
}

// =============================================================================
// Setup & AI Reinforcement Learning Event Loop
// =============================================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println("\n=======================================================");
  Serial.println("🤖 ESP32 Autonomous 2-Wheeled AI Robot");
  Serial.println("   Architecture: Real-Time On-Device Q-Learning Engine");
  Serial.println("=======================================================\n");

  // Motor direction pins
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);

  // Hardware PWM (LEDC)
  ledcSetup(CH_PWM_L, PWM_FREQ, PWM_RES);
  ledcSetup(CH_PWM_R, PWM_FREQ, PWM_RES);
  ledcAttachPin(PIN_ENA, CH_PWM_L);
  ledcAttachPin(PIN_ENB, CH_PWM_R);
  stopMotors();

  // Ultrasonic sensor
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);

  // Load existing brain or initialize
  loadBrainFromFlash();

  // Start Wi-Fi Access Point and Web Server
  WiFi.softAP("ESP32-AI-ROBOT", "12345678");
  Serial.print("[WIFI] Access Point active. Connect to 'ESP32-AI-ROBOT' and open: http://");
  Serial.println(WiFi.softAPIP());

  webServer.on("/", handleWebRoot);
  webServer.on("/api", handleWebApi);
  webServer.on("/cmd", handleWebCmd);
  webServer.begin();

  Serial.println("[SYSTEM] Ready! Type 'help' in Serial Monitor for commands.\n");
}

void loop() {
  webServer.handleClient();
  handleSerialCommands();

  static unsigned long lastStepTime = 0;
  static unsigned long lastSaveTime = 0;

  // AI Step Cycle executes every 120ms
  if (millis() - lastStepTime >= 120) {
    lastStepTime = millis();
    totalEpisodes++;

    // 1. Observe current environment state
    lastDistanceCm = readDistanceCm();
    lastState = computeState(lastDistanceCm);

    // 2. Select action via Epsilon-Greedy policy
    lastAction = selectAction(lastState);

    // 3. Actuate robot
    executeAction(lastAction);

    // Short actuation slice before evaluating consequence
    delay(40);

    // 4. Observe outcome
    float postDistanceCm = readDistanceCm();
    int nextState = computeState(postDistanceCm);

    // 5. Reward Function
    if (postDistanceCm < 12.0f) {
      lastReward = -50.0f; // Crash / Severe hazard penalty
    } else if (postDistanceCm < 22.0f) {
      lastReward = -10.0f; // Proximity caution penalty
    } else {
      if (lastAction == ACT_FORWARD) lastReward = +2.5f; // Strong reward for forward progress
      else lastReward = +0.2f;                           // Minor reward for exploration turn
    }

    // 6. Bellman Q-Value Update
    if (trainingEnabled) {
      float maxNextQ = Q_table[nextState][0];
      for (int a = 1; a < NUM_ACTIONS; a++) {
        if (Q_table[nextState][a] > maxNextQ) maxNextQ = Q_table[nextState][a];
      }

      Q_table[lastState][lastAction] += ALPHA * (lastReward + (GAMMA * maxNextQ) - Q_table[lastState][lastAction]);

      // Decay exploration rate
      if (EPSILON > 0.05f) EPSILON *= 0.9995f;
    }

    // Periodic auto-save every 30 seconds
    if (millis() - lastSaveTime > 30000) {
      lastSaveTime = millis();
      saveBrainToFlash();
    }
  }
}
