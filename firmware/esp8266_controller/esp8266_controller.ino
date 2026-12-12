#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266HTTPClient.h>
#include <WiFiClient.h>
#include <SoftwareSerial.h>

// ============================================================================
// 1. WI-FI & SERVER CONFIGURATION
// ============================================================================
const char* WIFI_SSID = "Traffic";
const char* WIFI_PASSWORD = "123456789";

// Set static IP if desired (0,0,0,0 uses DHCP; your current IP is 10.152.163.214)
IPAddress LOCAL_IP(0, 0, 0, 0);
IPAddress GATEWAY(0, 0, 0, 0);
IPAddress SUBNET(255, 255, 255, 0);

// Optional: Flask backend URL to push North/South IR counts (leave empty to disable)
const char* FLASK_COUNT_URL = ""; // e.g. "http://10.152.163.10:8000/api/vehicle/count"
const unsigned long COUNT_PUSH_INTERVAL_MS = 2000;

// ============================================================================
// 2. PINS & SERIAL LINK TO ARDUINO UNO
// ============================================================================
#define PIN_IR_NORTH D1  // GPIO5 (Active LOW when triggered)
#define PIN_IR_SOUTH D2  // GPIO4 (Active LOW when triggered)

#define PIN_UNO_RX D6  // GPIO12 -> Connect to Arduino Uno A5 (TX) via voltage divider (5V -> 3.3V)
#define PIN_UNO_TX D7  // GPIO13 -> Connect to Arduino Uno A4 (RX)

SoftwareSerial unoSerial(PIN_UNO_RX, PIN_UNO_TX);
ESP8266WebServer server(80);

// ============================================================================
// 3. IR DEBOUNCING & STATE
// ============================================================================
const unsigned long IR_DEBOUNCE_MS = 50;
const unsigned long IR_LOCKOUT_MS  = 600;

struct IRTracker {
  uint8_t pin;
  int lastReading;
  int stableState;
  unsigned long lastDebounceMs;
  unsigned long lastTriggerMs;
  unsigned long count;
};

IRTracker irNorth = {PIN_IR_NORTH, HIGH, HIGH, 0, 0, 0};
IRTracker irSouth = {PIN_IR_SOUTH, HIGH, HIGH, 0, 0, 0};

String lastCommandSent = "NONE";
String lastArduinoLine = "{}";
unsigned long lastCountPushMs = 0;
bool countsDirty = false;

// ============================================================================
// 4. HELPERS
// ============================================================================
void sendToArduino(const String &cmd) {
  String clean = cmd;
  clean.trim();
  if (clean.length() == 0) return;

  unoSerial.println(clean);
  Serial.print("[ESP8266 -> UNO] ");
  Serial.println(clean);
  lastCommandSent = clean;
}

void updateIR(IRTracker &ir, const char* name) {
  unsigned long now = millis();
  int reading = digitalRead(ir.pin);

  if (reading != ir.lastReading) {
    ir.lastDebounceMs = now;
    ir.lastReading = reading;
  }

  if ((now - ir.lastDebounceMs) > IR_DEBOUNCE_MS) {
    if (reading != ir.stableState) {
      ir.stableState = reading;
      if (ir.stableState == LOW && (now - ir.lastTriggerMs) > IR_LOCKOUT_MS) {
        ir.lastTriggerMs = now;
        ir.count++;
        countsDirty = true;
        Serial.printf("[IR %s] Vehicle detected! Total: %lu\n", name, ir.count);
      }
    }
  }
}

void pushCountsToFlask() {
  if (!countsDirty || strlen(FLASK_COUNT_URL) == 0 || WiFi.status() != WL_CONNECTED) {
    return;
  }
  unsigned long now = millis();
  if (now - lastCountPushMs < COUNT_PUSH_INTERVAL_MS) {
    return;
  }
  lastCountPushMs = now;

  WiFiClient client;
  HTTPClient http;
  if (http.begin(client, FLASK_COUNT_URL)) {
    http.addHeader("Content-Type", "application/json");
    unsigned long totalIr = irNorth.count + irSouth.count;
    String body = "{\"count\":" + String(totalIr) +
                  ",\"north_ir_count\":" + String(irNorth.count) +
                  ",\"south_ir_count\":" + String(irSouth.count) + "}";
    int code = http.POST(body);
    if (code > 0) {
      countsDirty = false;
    }
    http.end();
  }
}

void readArduinoResponses() {
  while (unoSerial.available() > 0) {
    String line = unoSerial.readStringUntil('\n');
    line.trim();
    if (line.length() > 0) {
      if (line.startsWith("{")) {
        lastArduinoLine = line;
      }
      Serial.print("[UNO -> ESP8266] ");
      Serial.println(line);
    }
  }
}

// ============================================================================
// 5. WEB SERVER ROUTES
// ============================================================================
void handleRoot() {
  String html = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>ESP8266 Traffic Controller</title>
  <style>
    body { font-family: Arial, sans-serif; max-width: 520px; margin: 30px auto; padding: 0 16px; }
    .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin: 16px 0; }
    button { padding: 14px; font-size: 16px; cursor: pointer; }
    .card { background: #f4f4f4; padding: 12px; border-radius: 6px; margin-top: 12px; }
    pre { white-space: pre-wrap; word-break: break-all; font-size: 12px; }
  </style>
</head>
<body>
  <h2>Traffic Signal Control</h2>
  <div class="grid">
    <button onclick="sendCmd('NORTH')">NORTH Green</button>
    <button onclick="sendCmd('SOUTH')">SOUTH Green</button>
    <button onclick="sendCmd('EAST')">EAST Green</button>
    <button onclick="sendCmd('WEST')">WEST Green</button>
    <button onclick="sendCmd('SET_MODE AUTO')">AUTO Mode</button>
    <button onclick="sendCmd('CLEAR_EMERGENCY')">Clear Emergency</button>
  </div>
  <div class="card">
    <div><strong>North IR Count:</strong> <span id="n_cnt">0</span></div>
    <div><strong>South IR Count:</strong> <span id="s_cnt">0</span></div>
    <div><strong>Last Serial Cmd:</strong> <span id="last_cmd">NONE</span></div>
    <pre id="uno_status">{}</pre>
  </div>
  <script>
    async function sendCmd(c) {
      await fetch('/cmd?c=' + encodeURIComponent(c));
      refreshStatus();
    }
    async function refreshStatus() {
      const res = await fetch('/status');
      const data = await res.json();
      document.getElementById('n_cnt').textContent = data.ir.north;
      document.getElementById('s_cnt').textContent = data.ir.south;
      document.getElementById('last_cmd').textContent = data.last_command;
      document.getElementById('uno_status').textContent = JSON.stringify(data.arduino, null, 2);
    }
    setInterval(refreshStatus, 1000);
    refreshStatus();
  </script>
</body>
</html>
)rawliteral";
  server.send(200, "text/html", html);
}

void handleCmd() {
  if (!server.hasArg("c")) {
    server.send(400, "application/json", "{\"error\":\"Missing query parameter 'c'\"}");
    return;
  }
  String cmd = server.arg("c");
  sendToArduino(cmd);
  server.send(200, "application/json", "{\"status\":\"ok\",\"command\":\"" + cmd + "\"}");
}

void handleStatus() {
  unsigned long total = irNorth.count + irSouth.count;
  String json = "{";
  json += "\"ip\":\"" + WiFi.localIP().toString() + "\",";
  json += "\"ir\":{\"north\":" + String(irNorth.count) +
          ",\"south\":" + String(irSouth.count) +
          ",\"total\":" + String(total) + "},";
  json += "\"last_command\":\"" + lastCommandSent + "\",";
  json += "\"arduino\":" + lastArduinoLine;
  json += "}";
  server.send(200, "application/json", json);
}

void handleResetIr() {
  irNorth.count = 0;
  irSouth.count = 0;
  countsDirty = true;
  server.send(200, "application/json", "{\"status\":\"ok\",\"ir_reset\":true}");
}

// ============================================================================
// 6. SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  unoSerial.begin(9600);

  pinMode(PIN_IR_NORTH, INPUT_PULLUP);
  pinMode(PIN_IR_SOUTH, INPUT_PULLUP);

  if (LOCAL_IP[0] != 0) {
    WiFi.config(LOCAL_IP, GATEWAY, SUBNET);
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWi-Fi connected!");
  Serial.print("ESP8266 IP: ");
  Serial.println(WiFi.localIP());

  server.on("/", handleRoot);
  server.on("/cmd", HTTP_ANY, handleCmd);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/reset_ir", HTTP_POST, handleResetIr);
  server.begin();
  Serial.println("HTTP server started on port 80");
}

void loop() {
  server.handleClient();
  updateIR(irNorth, "NORTH");
  updateIR(irSouth, "SOUTH");
  readArduinoResponses();
  pushCountsToFlask();
}