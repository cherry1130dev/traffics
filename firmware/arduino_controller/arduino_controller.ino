#include <Arduino.h>
#include <SoftwareSerial.h>

// ============================================================================
// 1. PIN DEFINITIONS (Update if your hardware uses different pins)
// ============================================================================
#define PIN_R1_RED     2   // North (R1)
#define PIN_R1_YELLOW  3
#define PIN_R1_GREEN   4

#define PIN_R2_RED     5   // East  (R2)
#define PIN_R2_YELLOW  6
#define PIN_R2_GREEN   7

#define PIN_R3_RED     8   // South (R3)
#define PIN_R3_YELLOW  9
#define PIN_R3_GREEN   10

#define PIN_R4_RED     11  // West  (R4)
#define PIN_R4_YELLOW  12
#define PIN_R4_GREEN   13

#define PIN_SW_RX      A4  // SoftwareSerial RX (connect to ESP8266 TX D7)
#define PIN_SW_TX      A5  // SoftwareSerial TX (connect to ESP8266 RX D6 via voltage divider)

// ============================================================================
// 2. CONFIGURATION
// ============================================================================
#define SERIAL_BAUD_RATE 115200
#define USE_SOFTWARE_SERIAL 1
#define SOFTWARE_SERIAL_BAUD 9600

#define DEFAULT_MIN_GREEN   10
#define DEFAULT_MAX_GREEN   40
#define DEFAULT_YELLOW_TIME 3
#define DEFAULT_ALL_RED     1
#define DEFAULT_K_FACTOR    3

#define DEFAULT_EMERGENCY_TIMEOUT_S 20
#define DEFAULT_MANUAL_HOLD_S       20
#define WATCHDOG_TIMEOUT_MS         10000
#define STATUS_BROADCAST_INTERVAL_MS 500

#if USE_SOFTWARE_SERIAL
SoftwareSerial espSerial(PIN_SW_RX, PIN_SW_TX);
#define SERIAL_OUT(x) do { Serial.print(x); espSerial.print(x); } while(0)
#define SERIAL_OUTLN(x) do { Serial.println(x); espSerial.println(x); } while(0)
#else
#define SERIAL_OUT(x) Serial.print(x)
#define SERIAL_OUTLN(x) Serial.println(x)
#endif

// ============================================================================
// 3. ENUMS & STATE VARIABLES
// ============================================================================
enum TrafficMode {
  MODE_AUTO = 0,
  MODE_MANUAL = 1,
  MODE_EMERGENCY = 2
};

enum JunctionState {
  STATE_PHASE_A_GREEN,
  STATE_PHASE_A_YELLOW,
  STATE_ALL_RED_TO_B,
  STATE_PHASE_B_GREEN,
  STATE_PHASE_B_YELLOW,
  STATE_ALL_RED_TO_A,
  STATE_EMERGENCY_HOLD,
  STATE_EMERGENCY_YELLOW,
  STATE_EMERGENCY_ALL_RED,
  STATE_MANUAL_HOLD
};

enum RoadIndex {
  ROAD_R1 = 0, // North
  ROAD_R2 = 1, // East
  ROAD_R3 = 2, // South
  ROAD_R4 = 3  // West
};

enum LightColor {
  LIGHT_RED,
  LIGHT_YELLOW,
  LIGHT_GREEN
};

uint16_t g_min_green_s = DEFAULT_MIN_GREEN;
uint16_t g_max_green_s = DEFAULT_MAX_GREEN;
uint16_t g_yellow_time_s = DEFAULT_YELLOW_TIME;
uint16_t g_all_red_time_s = DEFAULT_ALL_RED;
uint16_t g_k_factor = DEFAULT_K_FACTOR;

TrafficMode g_mode = MODE_AUTO;
JunctionState g_state = STATE_PHASE_A_GREEN;

unsigned long g_state_start_ms = 0;
unsigned long g_current_state_duration_ms = 10000;

unsigned long g_last_pc_heartbeat_ms = 0;
unsigned long g_last_status_broadcast_ms = 0;
bool g_failsafe_active = false;

volatile unsigned long g_total_count_ns = 0;
volatile unsigned long g_total_count_ew = 0;
volatile unsigned long g_cycle_count_ns = 0;
volatile unsigned long g_cycle_count_ew = 0;
volatile unsigned long g_last_cycle_count_ns = 0;
volatile unsigned long g_last_cycle_count_ew = 0;

RoadIndex g_emergency_road = ROAD_R1;
unsigned long g_emergency_start_ms = 0;
RoadIndex g_manual_target_road = ROAD_R1;
bool g_manual_phase_mode = false;
char g_manual_phase = 'A';
unsigned long g_manual_duration_ms = 20000;

LightColor g_road_lights[4] = {LIGHT_GREEN, LIGHT_RED, LIGHT_GREEN, LIGHT_RED};

// ============================================================================
// 4. FUNCTION DECLARATIONS
// ============================================================================
void setLights(LightColor r1, LightColor r2, LightColor r3, LightColor r4);
void transitionTo(JunctionState new_state, unsigned long duration_ms);
void computeNextGreenTimes(unsigned long &green_ns_ms, unsigned long &green_ew_ms);
void triggerEmergency(RoadIndex road);
void clearEmergency();
void setManualPhase(char phase, uint16_t seconds);
void setManualRoad(RoadIndex road, uint16_t seconds);
void activateSingleDirectionGreen(RoadIndex road, uint16_t seconds = DEFAULT_MANUAL_HOLD_S);
void parseSerialCommand(const String &cmd);
void sendStatusJSON();

// ============================================================================
// 5. SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  while (!Serial && millis() < 1000);

  pinMode(PIN_R1_RED, OUTPUT);
  pinMode(PIN_R1_YELLOW, OUTPUT);
  pinMode(PIN_R1_GREEN, OUTPUT);

  pinMode(PIN_R2_RED, OUTPUT);
  pinMode(PIN_R2_YELLOW, OUTPUT);
  pinMode(PIN_R2_GREEN, OUTPUT);

  pinMode(PIN_R3_RED, OUTPUT);
  pinMode(PIN_R3_YELLOW, OUTPUT);
  pinMode(PIN_R3_GREEN, OUTPUT);

  pinMode(PIN_R4_RED, OUTPUT);
  pinMode(PIN_R4_YELLOW, OUTPUT);
  pinMode(PIN_R4_GREEN, OUTPUT);

#if USE_SOFTWARE_SERIAL
  espSerial.begin(SOFTWARE_SERIAL_BAUD);
  espSerial.println(F("{\"type\":\"BOOT\",\"source\":\"espSerial\"}"));
#endif

  g_last_pc_heartbeat_ms = millis();
  g_state_start_ms = millis();

  transitionTo(STATE_PHASE_A_GREEN, (unsigned long)g_min_green_s * 1000UL);
  Serial.println(F("{\"type\":\"BOOT\",\"msg\":\"Arduino Traffic Controller Ready\",\"baud\":115200}"));
}

void loop() {
  unsigned long now = millis();

  while (Serial.available() > 0) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() > 0) {
      parseSerialCommand(line);
      g_last_pc_heartbeat_ms = now;
      g_failsafe_active = false;
    }
  }

#if USE_SOFTWARE_SERIAL
  while (espSerial.available() > 0) {
    String line = espSerial.readStringUntil('\n');
    line.trim();
    if (line.length() > 0) {
      parseSerialCommand(line);
      g_last_pc_heartbeat_ms = now;
      g_failsafe_active = false;
    }
  }
#endif

  if ((now - g_last_pc_heartbeat_ms) > WATCHDOG_TIMEOUT_MS) {
    if (!g_failsafe_active) {
      g_failsafe_active = true;
      if (g_mode == MODE_EMERGENCY) {
        g_mode = MODE_AUTO;
      }
    }
  }

  unsigned long elapsed_in_state = now - g_state_start_ms;

  switch (g_state) {
    case STATE_PHASE_A_GREEN:
      setLights(LIGHT_GREEN, LIGHT_RED, LIGHT_GREEN, LIGHT_RED);
      if (elapsed_in_state >= g_current_state_duration_ms) {
        g_last_cycle_count_ns = g_cycle_count_ns;
        g_cycle_count_ns = 0;
        transitionTo(STATE_PHASE_A_YELLOW, (unsigned long)g_yellow_time_s * 1000UL);
      }
      break;

    case STATE_PHASE_A_YELLOW:
      setLights(LIGHT_YELLOW, LIGHT_RED, LIGHT_YELLOW, LIGHT_RED);
      if (elapsed_in_state >= g_current_state_duration_ms) {
        transitionTo(STATE_ALL_RED_TO_B, (unsigned long)g_all_red_time_s * 1000UL);
      }
      break;

    case STATE_ALL_RED_TO_B:
      setLights(LIGHT_RED, LIGHT_RED, LIGHT_RED, LIGHT_RED);
      if (elapsed_in_state >= g_current_state_duration_ms) {
        if (g_mode == MODE_EMERGENCY) {
          transitionTo(STATE_EMERGENCY_HOLD, (unsigned long)DEFAULT_EMERGENCY_TIMEOUT_S * 1000UL);
        } else if (g_mode == MODE_MANUAL) {
          transitionTo(STATE_MANUAL_HOLD, g_manual_duration_ms);
        } else {
          unsigned long green_ns_ms, green_ew_ms;
          computeNextGreenTimes(green_ns_ms, green_ew_ms);
          transitionTo(STATE_PHASE_B_GREEN, green_ew_ms);
        }
      }
      break;

    case STATE_PHASE_B_GREEN:
      setLights(LIGHT_RED, LIGHT_GREEN, LIGHT_RED, LIGHT_GREEN);
      if (elapsed_in_state >= g_current_state_duration_ms) {
        g_last_cycle_count_ew = g_cycle_count_ew;
        g_cycle_count_ew = 0;
        transitionTo(STATE_PHASE_B_YELLOW, (unsigned long)g_yellow_time_s * 1000UL);
      }
      break;

    case STATE_PHASE_B_YELLOW:
      setLights(LIGHT_RED, LIGHT_YELLOW, LIGHT_RED, LIGHT_YELLOW);
      if (elapsed_in_state >= g_current_state_duration_ms) {
        transitionTo(STATE_ALL_RED_TO_A, (unsigned long)g_all_red_time_s * 1000UL);
      }
      break;

    case STATE_ALL_RED_TO_A:
      setLights(LIGHT_RED, LIGHT_RED, LIGHT_RED, LIGHT_RED);
      if (elapsed_in_state >= g_current_state_duration_ms) {
        if (g_mode == MODE_EMERGENCY) {
          transitionTo(STATE_EMERGENCY_HOLD, (unsigned long)DEFAULT_EMERGENCY_TIMEOUT_S * 1000UL);
        } else if (g_mode == MODE_MANUAL) {
          transitionTo(STATE_MANUAL_HOLD, g_manual_duration_ms);
        } else {
          unsigned long green_ns_ms, green_ew_ms;
          computeNextGreenTimes(green_ns_ms, green_ew_ms);
          transitionTo(STATE_PHASE_A_GREEN, green_ns_ms);
        }
      }
      break;

    case STATE_EMERGENCY_HOLD:
      {
        LightColor r1 = (g_emergency_road == ROAD_R1) ? LIGHT_GREEN : LIGHT_RED;
        LightColor r2 = (g_emergency_road == ROAD_R2) ? LIGHT_GREEN : LIGHT_RED;
        LightColor r3 = (g_emergency_road == ROAD_R3) ? LIGHT_GREEN : LIGHT_RED;
        LightColor r4 = (g_emergency_road == ROAD_R4) ? LIGHT_GREEN : LIGHT_RED;
        setLights(r1, r2, r3, r4);
      }
      if (elapsed_in_state >= g_current_state_duration_ms) {
        clearEmergency();
      }
      break;

    case STATE_EMERGENCY_YELLOW:
      {
        LightColor r1 = (g_emergency_road == ROAD_R1) ? LIGHT_YELLOW : LIGHT_RED;
        LightColor r2 = (g_emergency_road == ROAD_R2) ? LIGHT_YELLOW : LIGHT_RED;
        LightColor r3 = (g_emergency_road == ROAD_R3) ? LIGHT_YELLOW : LIGHT_RED;
        LightColor r4 = (g_emergency_road == ROAD_R4) ? LIGHT_YELLOW : LIGHT_RED;
        setLights(r1, r2, r3, r4);
      }
      if (elapsed_in_state >= g_current_state_duration_ms) {
        transitionTo(STATE_EMERGENCY_ALL_RED, (unsigned long)g_all_red_time_s * 1000UL);
      }
      break;

    case STATE_EMERGENCY_ALL_RED:
      setLights(LIGHT_RED, LIGHT_RED, LIGHT_RED, LIGHT_RED);
      if (elapsed_in_state >= g_current_state_duration_ms) {
        g_mode = MODE_AUTO;
        transitionTo(STATE_PHASE_A_GREEN, (unsigned long)g_min_green_s * 1000UL);
      }
      break;

    case STATE_MANUAL_HOLD:
      if (g_manual_phase_mode) {
        if (g_manual_phase == 'A') {
          setLights(LIGHT_GREEN, LIGHT_RED, LIGHT_GREEN, LIGHT_RED);
        } else {
          setLights(LIGHT_RED, LIGHT_GREEN, LIGHT_RED, LIGHT_GREEN);
        }
      } else {
        LightColor r1 = (g_manual_target_road == ROAD_R1) ? LIGHT_GREEN : LIGHT_RED;
        LightColor r2 = (g_manual_target_road == ROAD_R2) ? LIGHT_GREEN : LIGHT_RED;
        LightColor r3 = (g_manual_target_road == ROAD_R3) ? LIGHT_GREEN : LIGHT_RED;
        LightColor r4 = (g_manual_target_road == ROAD_R4) ? LIGHT_GREEN : LIGHT_RED;
        setLights(r1, r2, r3, r4);
      }
      if (elapsed_in_state >= g_current_state_duration_ms) {
        g_mode = MODE_AUTO;
        transitionTo(STATE_ALL_RED_TO_A, (unsigned long)g_all_red_time_s * 1000UL);
      }
      break;
  }

  if (now - g_last_status_broadcast_ms >= STATUS_BROADCAST_INTERVAL_MS) {
    g_last_status_broadcast_ms = now;
    sendStatusJSON();
  }
}

// ============================================================================
// 6. CONTROL & COMMAND FUNCTIONS
// ============================================================================
void setLights(LightColor r1, LightColor r2, LightColor r3, LightColor r4) {
  g_road_lights[0] = r1;
  g_road_lights[1] = r2;
  g_road_lights[2] = r3;
  g_road_lights[3] = r4;

  digitalWrite(PIN_R1_RED,    (r1 == LIGHT_RED)    ? HIGH : LOW);
  digitalWrite(PIN_R1_YELLOW, (r1 == LIGHT_YELLOW) ? HIGH : LOW);
  digitalWrite(PIN_R1_GREEN,  (r1 == LIGHT_GREEN)  ? HIGH : LOW);

  digitalWrite(PIN_R2_RED,    (r2 == LIGHT_RED)    ? HIGH : LOW);
  digitalWrite(PIN_R2_YELLOW, (r2 == LIGHT_YELLOW) ? HIGH : LOW);
  digitalWrite(PIN_R2_GREEN,  (r2 == LIGHT_GREEN)  ? HIGH : LOW);

  digitalWrite(PIN_R3_RED,    (r3 == LIGHT_RED)    ? HIGH : LOW);
  digitalWrite(PIN_R3_YELLOW, (r3 == LIGHT_YELLOW) ? HIGH : LOW);
  digitalWrite(PIN_R3_GREEN,  (r3 == LIGHT_GREEN)  ? HIGH : LOW);

  digitalWrite(PIN_R4_RED,    (r4 == LIGHT_RED)    ? HIGH : LOW);
  digitalWrite(PIN_R4_YELLOW, (r4 == LIGHT_YELLOW) ? HIGH : LOW);
  digitalWrite(PIN_R4_GREEN,  (r4 == LIGHT_GREEN)  ? HIGH : LOW);
}

void transitionTo(JunctionState new_state, unsigned long duration_ms) {
  g_state = new_state;
  g_state_start_ms = millis();
  g_current_state_duration_ms = duration_ms;
}

void computeNextGreenTimes(unsigned long &green_ns_ms, unsigned long &green_ew_ms) {
  unsigned long calc_ns = (unsigned long)g_min_green_s + ((unsigned long)g_k_factor * g_last_cycle_count_ns);
  if (calc_ns > (unsigned long)g_max_green_s) calc_ns = g_max_green_s;
  if (calc_ns < (unsigned long)g_min_green_s) calc_ns = g_min_green_s;

  unsigned long calc_ew = (unsigned long)g_min_green_s + ((unsigned long)g_k_factor * g_last_cycle_count_ew);
  if (calc_ew > (unsigned long)g_max_green_s) calc_ew = g_max_green_s;
  if (calc_ew < (unsigned long)g_min_green_s) calc_ew = g_min_green_s;

  green_ns_ms = calc_ns * 1000UL;
  green_ew_ms = calc_ew * 1000UL;
}

void triggerEmergency(RoadIndex road) {
  g_emergency_road = road;
  g_emergency_start_ms = millis();
  g_mode = MODE_EMERGENCY;

  if (road == ROAD_R1 || road == ROAD_R3) {
    if (g_state == STATE_PHASE_A_GREEN) {
      transitionTo(STATE_EMERGENCY_HOLD, (unsigned long)DEFAULT_EMERGENCY_TIMEOUT_S * 1000UL);
      return;
    }
  } else if (road == ROAD_R2 || road == ROAD_R4) {
    if (g_state == STATE_PHASE_B_GREEN) {
      transitionTo(STATE_EMERGENCY_HOLD, (unsigned long)DEFAULT_EMERGENCY_TIMEOUT_S * 1000UL);
      return;
    }
  }

  if (g_state == STATE_PHASE_A_GREEN) {
    transitionTo(STATE_PHASE_A_YELLOW, (unsigned long)g_yellow_time_s * 1000UL);
  } else if (g_state == STATE_PHASE_B_GREEN) {
    transitionTo(STATE_PHASE_B_YELLOW, (unsigned long)g_yellow_time_s * 1000UL);
  }
}

void clearEmergency() {
  if (g_mode == MODE_EMERGENCY) {
    transitionTo(STATE_EMERGENCY_YELLOW, (unsigned long)g_yellow_time_s * 1000UL);
  }
}

void setManualPhase(char phase, uint16_t seconds) {
  g_mode = MODE_MANUAL;
  g_manual_phase_mode = true;
  g_manual_phase = phase;
  g_manual_duration_ms = (unsigned long)seconds * 1000UL;

  if (phase == 'A') {
    if (g_state == STATE_PHASE_B_GREEN) {
      transitionTo(STATE_PHASE_B_YELLOW, (unsigned long)g_yellow_time_s * 1000UL);
    } else {
      transitionTo(STATE_MANUAL_HOLD, g_manual_duration_ms);
    }
  } else {
    if (g_state == STATE_PHASE_A_GREEN) {
      transitionTo(STATE_PHASE_A_YELLOW, (unsigned long)g_yellow_time_s * 1000UL);
    } else {
      transitionTo(STATE_MANUAL_HOLD, g_manual_duration_ms);
    }
  }
}

void setManualRoad(RoadIndex road, uint16_t seconds) {
  g_mode = MODE_MANUAL;
  g_manual_phase_mode = false;
  g_manual_target_road = road;
  g_manual_duration_ms = (unsigned long)seconds * 1000UL;

  if ((road == ROAD_R1 || road == ROAD_R3) && (g_state == STATE_PHASE_B_GREEN)) {
    transitionTo(STATE_PHASE_B_YELLOW, (unsigned long)g_yellow_time_s * 1000UL);
  } else if ((road == ROAD_R2 || road == ROAD_R4) && (g_state == STATE_PHASE_A_GREEN)) {
    transitionTo(STATE_PHASE_A_YELLOW, (unsigned long)g_yellow_time_s * 1000UL);
  } else if (g_state != STATE_PHASE_A_YELLOW && g_state != STATE_PHASE_B_YELLOW) {
    transitionTo(STATE_MANUAL_HOLD, g_manual_duration_ms);
  }
}

void activateSingleDirectionGreen(RoadIndex road, uint16_t seconds) {
  g_last_pc_heartbeat_ms = millis();
  g_failsafe_active = false;
  setManualRoad(road, seconds);
}

void parseSerialCommand(const String &cmd) {
  String upper = cmd;
  upper.trim();
  upper.toUpperCase();

  if (upper == "NORTH" || upper.indexOf("\"NORTH\"") >= 0) {
    activateSingleDirectionGreen(ROAD_R1, DEFAULT_MANUAL_HOLD_S);
    SERIAL_OUTLN(F("{\"type\":\"ACK\",\"dir\":\"NORTH\",\"green\":\"R1\"}"));
    return;
  }
  if (upper == "EAST" || upper.indexOf("\"EAST\"") >= 0) {
    activateSingleDirectionGreen(ROAD_R2, DEFAULT_MANUAL_HOLD_S);
    SERIAL_OUTLN(F("{\"type\":\"ACK\",\"dir\":\"EAST\",\"green\":\"R2\"}"));
    return;
  }
  if (upper == "SOUTH" || upper.indexOf("\"SOUTH\"") >= 0) {
    activateSingleDirectionGreen(ROAD_R3, DEFAULT_MANUAL_HOLD_S);
    SERIAL_OUTLN(F("{\"type\":\"ACK\",\"dir\":\"SOUTH\",\"green\":\"R3\"}"));
    return;
  }
  if (upper == "WEST" || upper.indexOf("\"WEST\"") >= 0) {
    activateSingleDirectionGreen(ROAD_R4, DEFAULT_MANUAL_HOLD_S);
    SERIAL_OUTLN(F("{\"type\":\"ACK\",\"dir\":\"WEST\",\"green\":\"R4\"}"));
    return;
  }

  if (cmd.indexOf("HEARTBEAT") >= 0) {
    g_last_pc_heartbeat_ms = millis();
    g_failsafe_active = false;
    return;
  }

  if (cmd.indexOf("RESET_COUNTS") >= 0) {
    g_total_count_ns = 0;
    g_total_count_ew = 0;
    g_cycle_count_ns = 0;
    g_cycle_count_ew = 0;
    g_last_cycle_count_ns = 0;
    g_last_cycle_count_ew = 0;
    SERIAL_OUTLN(F("{\"type\":\"ACK\",\"msg\":\"COUNTS_RESET\"}"));
    return;
  }

  if (cmd.indexOf("CLEAR_EMERGENCY") >= 0) {
    clearEmergency();
    SERIAL_OUTLN(F("{\"type\":\"ACK\",\"msg\":\"EMERGENCY_CLEARED\"}"));
    return;
  }

  if (cmd.startsWith("EMERGENCY") || cmd.indexOf("\"cmd\":\"EMERGENCY\"") >= 0) {
    RoadIndex road = ROAD_R1;
    if (cmd.indexOf("R2") >= 0 || upper.indexOf("EAST") >= 0) road = ROAD_R2;
    else if (cmd.indexOf("R3") >= 0 || upper.indexOf("SOUTH") >= 0) road = ROAD_R3;
    else if (cmd.indexOf("R4") >= 0 || upper.indexOf("WEST") >= 0) road = ROAD_R4;
    else road = ROAD_R1;
    triggerEmergency(road);
    SERIAL_OUTLN(F("{\"type\":\"ACK\",\"msg\":\"EMERGENCY_TRIGGERED\"}"));
    return;
  }

  if (cmd.startsWith("SET_MODE") || cmd.indexOf("\"cmd\":\"SET_MODE\"") >= 0) {
    if (cmd.indexOf("AUTO") >= 0) {
      g_mode = MODE_AUTO;
      transitionTo(STATE_ALL_RED_TO_A, (unsigned long)g_all_red_time_s * 1000UL);
      SERIAL_OUTLN(F("{\"type\":\"ACK\",\"mode\":\"AUTO\"}"));
    } else if (cmd.indexOf("MANUAL") >= 0) {
      g_mode = MODE_MANUAL;
      transitionTo(STATE_MANUAL_HOLD, g_manual_duration_ms);
      SERIAL_OUTLN(F("{\"type\":\"ACK\",\"mode\":\"MANUAL\"}"));
    } else if (cmd.indexOf("EMERGENCY") >= 0) {
      triggerEmergency(ROAD_R1);
    }
    return;
  }

  if (cmd.startsWith("SET_GREEN") || cmd.indexOf("\"cmd\":\"SET_GREEN\"") >= 0) {
    int sec = DEFAULT_MANUAL_HOLD_S;
    int lastSpace = cmd.lastIndexOf(' ');
    if (lastSpace > 0) {
      sec = cmd.substring(lastSpace + 1).toInt();
      if (sec < 3) sec = 3;
    }
    if (cmd.indexOf("PHASE_A") >= 0) {
      setManualPhase('A', sec);
    } else if (cmd.indexOf("PHASE_B") >= 0) {
      setManualPhase('B', sec);
    } else if (cmd.indexOf("R2") >= 0 || upper.indexOf("EAST") >= 0) {
      setManualRoad(ROAD_R2, sec);
    } else if (cmd.indexOf("R3") >= 0 || upper.indexOf("SOUTH") >= 0) {
      setManualRoad(ROAD_R3, sec);
    } else if (cmd.indexOf("R4") >= 0 || upper.indexOf("WEST") >= 0) {
      setManualRoad(ROAD_R4, sec);
    } else {
      setManualRoad(ROAD_R1, sec);
    }
    SERIAL_OUTLN(F("{\"type\":\"ACK\",\"msg\":\"MANUAL_GREEN_SET\"}"));
    return;
  }

  if (cmd.startsWith("SET_PARAMS") || cmd.indexOf("\"cmd\":\"SET_PARAMS\"") >= 0) {
    char buf[64];
    cmd.toCharArray(buf, sizeof(buf));
    int p_min, p_max, p_yel, p_k = g_k_factor;
    int parsed = sscanf(buf, "SET_PARAMS %d %d %d %d", &p_min, &p_max, &p_yel, &p_k);
    if (parsed >= 3) {
      if (p_min >= 5 && p_min <= 60) g_min_green_s = p_min;
      if (p_max >= g_min_green_s && p_max <= 120) g_max_green_s = p_max;
      if (p_yel >= 1 && p_yel <= 10) g_yellow_time_s = p_yel;
      if (parsed >= 4 && p_k >= 1 && p_k <= 20) g_k_factor = p_k;
      SERIAL_OUTLN(F("{\"type\":\"ACK\",\"msg\":\"PARAMS_UPDATED\"}"));
    }
    return;
  }

  if (cmd.startsWith("SET_TIMING") || cmd.indexOf("\"cmd\":\"SET_TIMING\"") >= 0) {
    char buf[64];
    cmd.toCharArray(buf, sizeof(buf));
    int green, yellow, red;
    int parsed = sscanf(buf, "SET_TIMING %d %d %d", &green, &yellow, &red);
    if (parsed == 3) {
      if (green >= 1 && green <= 120) {
        g_min_green_s = green;
        g_max_green_s = green;
      }
      if (yellow >= 1 && yellow <= 10) g_yellow_time_s = yellow;
      if (red >= 1 && red <= 10) g_all_red_time_s = red;
      SERIAL_OUTLN(F("{\"type\":\"ACK\",\"msg\":\"TIMING_UPDATED\"}"));
    }
    return;
  }
}

const char* lightToStr(LightColor c) {
  switch (c) {
    case LIGHT_GREEN:  return "G";
    case LIGHT_YELLOW: return "Y";
    case LIGHT_RED:    return "R";
    default:           return "R";
  }
}

void sendStatusJSON() {
  unsigned long now = millis();
  unsigned long elapsed = now - g_state_start_ms;
  long remaining_ms = (long)g_current_state_duration_ms - (long)elapsed;
  if (remaining_ms < 0) remaining_ms = 0;

  const char* phase_str = "A";
  const char* state_str = "GREEN";

  switch (g_state) {
    case STATE_PHASE_A_GREEN:
      phase_str = "A"; state_str = "GREEN"; break;
    case STATE_PHASE_A_YELLOW:
      phase_str = "A"; state_str = "YELLOW"; break;
    case STATE_ALL_RED_TO_B:
      phase_str = "ALL_RED"; state_str = "ALL_RED"; break;
    case STATE_PHASE_B_GREEN:
      phase_str = "B"; state_str = "GREEN"; break;
    case STATE_PHASE_B_YELLOW:
      phase_str = "B"; state_str = "YELLOW"; break;
    case STATE_ALL_RED_TO_A:
      phase_str = "ALL_RED"; state_str = "ALL_RED"; break;
    case STATE_EMERGENCY_HOLD:
      phase_str = "EMERGENCY"; state_str = "HOLD"; break;
    case STATE_EMERGENCY_YELLOW:
      phase_str = "EMERGENCY"; state_str = "YELLOW"; break;
    case STATE_EMERGENCY_ALL_RED:
      phase_str = "ALL_RED"; state_str = "ALL_RED"; break;
    case STATE_MANUAL_HOLD:
      phase_str = "MANUAL"; state_str = "HOLD"; break;
  }

  const char* mode_str = "AUTO";
  if (g_mode == MODE_MANUAL) mode_str = "MANUAL";
  else if (g_mode == MODE_EMERGENCY) mode_str = "EMERGENCY";

  SERIAL_OUT(F("{\"type\":\"STATUS\",\"phase\":\""));
  SERIAL_OUT(phase_str);
  SERIAL_OUT(F("\",\"state\":\""));
  SERIAL_OUT(state_str);
  SERIAL_OUT(F("\",\"remaining_ms\":"));
  SERIAL_OUT(remaining_ms);
  SERIAL_OUT(F(",\"ir1_count\":"));
  SERIAL_OUT(g_total_count_ns);
  SERIAL_OUT(F(",\"ir2_count\":"));
  SERIAL_OUT(g_total_count_ew);
  SERIAL_OUT(F(",\"cycle_ns\":"));
  SERIAL_OUT(g_cycle_count_ns);
  SERIAL_OUT(F(",\"cycle_ew\":"));
  SERIAL_OUT(g_cycle_count_ew);
  SERIAL_OUT(F(",\"mode\":\""));
  SERIAL_OUT(mode_str);
  SERIAL_OUT(F("\",\"failsafe\":"));
  SERIAL_OUT(g_failsafe_active ? "true" : "false");
  SERIAL_OUT(F(",\"lights\":{\"R1\":\""));
  SERIAL_OUT(lightToStr(g_road_lights[0]));
  SERIAL_OUT(F("\",\"R2\":\""));
  SERIAL_OUT(lightToStr(g_road_lights[1]));
  SERIAL_OUT(F("\",\"R3\":\""));
  SERIAL_OUT(lightToStr(g_road_lights[2]));
  SERIAL_OUT(F("\",\"R4\":\""));
  SERIAL_OUT(lightToStr(g_road_lights[3]));
  SERIAL_OUTLN(F("\"}}"));
}
