/*
  Mini Drone - IMU Orientation Diagnostics
  Corrected version: Arduino map() naming conflict resolved.

  Board: AI Thinker ESP32-CAM
  Arduino ESP32 Core: 2.0.17
  Sensor: MPU6500 / MPU6050
  SDA: GPIO13
  SCL: GPIO14

  WiFi: MiniDrone-IMU
  Password: drone1234
  Dashboard: http://192.168.4.1

  Motors and camera disabled during diagnostics.
  Remove propellers and isolate motor power before testing.

  C++ syntax and JavaScript checks passed.
  Actual ESP32 compilation and hardware testing pending.
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <math.h>
#include <string.h>

// ==================================================
// HARDWARE CONFIGURATION
// ==================================================

static constexpr int SDA_PIN = 13;
static constexpr int SCL_PIN = 14;

static constexpr int WHITE_LED = 4;
static constexpr int RED_LED = 33;

// M1: Front Left
// M2: Front Right
// M3: Rear Left
// M4: Rear Right

static constexpr int MOTOR_PINS[] = {12, 15, 2, 3};

static constexpr char SSID[] = "MiniDrone-IMU";
static constexpr char PASSWORD[] = "drone1234";

static constexpr float RAD = 0.0174532925199433f;
static constexpr float DEG = 57.2957795130823f;

static constexpr uint32_t MAP_MAGIC = 0x4D445631;
static constexpr int CAPTURE_N = 200;

// ==================================================
// VECTOR AND QUATERNION STRUCTURES
// ==================================================

struct V {
  float x, y, z;

  V operator+(V b) const {
    return {x+b.x, y+b.y, z+b.z};
  }

  V operator-(V b) const {
    return {x-b.x, y-b.y, z-b.z};
  }

  V operator*(float s) const {
    return {x*s, y*s, z*s};
  }

  V operator/(float s) const {
    return (*this)*(1.0f/s);
  }
};

struct Q {
  float w, x, y, z;
};

struct Mapping {
  uint32_t magic;
  V x, y, z;
};

enum Phase : uint8_t {
  WAIT_LEVEL,
  CAP_LEVEL,
  WAIT_FRONT,
  CAP_FRONT,
  WAIT_LEFT,
  CAP_LEFT,
  WAIT_FINAL,
  CAP_FINAL,
  READY,
  ERROR_SENSOR
};

enum Cmd : uint8_t {
  LEVEL,
  FRONT,
  LEFT,
  FINISH,
  REMAP,
  SCAN
};

struct Snapshot {
  bool connected, mapped;

  uint8_t addr;
  uint8_t who;
  uint8_t phase;
  uint8_t progress;

  V rawA;
  V rawG;

  V bodyA;
  V bodyG;

  Q q;

  float roll;
  float pitch;
  float yaw;
  float hz;

  uint32_t sampleMs;
  uint32_t errors;

  char status[112];
  char scan[192];
};

// ==================================================
// CALIBRATION STATISTICS
// ==================================================

struct Stats {

  int n;

  V ma, mg;
  V sa, sg;

  void clear() {
    n = 0;
    ma = mg = sa = sg = {0,0,0};
  }

  void push(V a, V g) {

    ++n;

    V da = a - ma;
    V dg = g - mg;

    ma = ma + da/float(n);
    mg = mg + dg/float(n);

    V ea = a - ma;
    V eg = g - mg;

    sa = sa + V{
      da.x*ea.x,
      da.y*ea.y,
      da.z*ea.z
    };

    sg = sg + V{
      dg.x*eg.x,
      dg.y*eg.y,
      dg.z*eg.z
    };
  }

  bool still() const {

    if (n < CAPTURE_N) {
      return false;
    }

    float av = (sa.x + sa.y + sa.z)/(n-1);
    float gv = (sg.x + sg.y + sg.z)/(n-1);

    float am = sqrtf(
      ma.x*ma.x +
      ma.y*ma.y +
      ma.z*ma.z
    );

    float gm = sqrtf(
      mg.x*mg.x +
      mg.y*mg.y +
      mg.z*mg.z
    );

    return am > 0.80f &&
           am < 1.20f &&
           gm < 50.0f &&
           av < 0.001225f &&
           gv < 1.44f;
  }
};

// ==================================================
// FUNCTION DECLARATIONS
// ==================================================

static float dot(V a, V b);
static V cross(V a, V b);
static float norm(V a);
static V unit(V a);

static V body(V a, const Mapping &m);
static bool validMap(const Mapping &m);

static bool readIMU(V &a, V &g);

static void waiting(Phase p, const char *msg);
static void startCapture(Phase p, const char *msg);

static void estimate(V a, V g, float dt);

static void command(Cmd c);
static void sendCommand(Cmd c);

// ==================================================
// VECTOR MATHEMATICS
// ==================================================

static float dot(V a, V b) {
  return a.x*b.x + a.y*b.y + a.z*b.z;
}

static V cross(V a, V b) {
  return {
    a.y*b.z - a.z*b.y,
    a.z*b.x - a.x*b.z,
    a.x*b.y - a.y*b.x
  };
}

static float norm(V a) {
  return sqrtf(dot(a,a));
}

static V unit(V a) {

  float n = norm(a);

  return n > 1e-6f ?
    a/n : V{0,0,0};
}

static float clip(float f, float lo, float hi) {
  return f < lo ? lo : f > hi ? hi : f;
}

static V body(V a, const Mapping &m) {

  return {
    dot(m.x,a),
    dot(m.y,a),
    dot(m.z,a)
  };
}

static bool validMap(const Mapping &m) {

  return m.magic == MAP_MAGIC &&

    fabsf(norm(m.x)-1) < .02f &&
    fabsf(norm(m.y)-1) < .02f &&
    fabsf(norm(m.z)-1) < .02f &&

    fabsf(dot(m.x,m.y)) < .02f &&
    fabsf(dot(m.x,m.z)) < .02f &&
    fabsf(dot(m.y,m.z)) < .02f &&

    dot(cross(m.x,m.y),m.z) > .98f;
}

// ==================================================
// GLOBAL VARIABLES
// ==================================================

static QueueHandle_t snapshots;
static QueueHandle_t commands;

static WebServer server(80);

static Snapshot s = {};

// FIXED: Renamed to avoid Arduino's built-in map() function.
static Mapping imuAxisMap = {};

static Stats stats;

static V levelZ = {0,0,1};
static V bias = {0,0,0};

static bool reuseMap = false;

static Preferences prefs;
static bool prefsOK = false;

static uint32_t lastUs = 0;

static int failures = 0;

static uint8_t scanAddress = 0;
static uint8_t scanCount = 0;

static char scanText[192] = {};

// ==================================================
// I2C COMMUNICATION
// ==================================================

static void setStatus(const char *msg) {

  snprintf(
    s.status,
    sizeof s.status,
    "%s",
    msg
  );
}

static bool writeReg(
  uint8_t a,
  uint8_t r,
  uint8_t v
) {

  Wire.beginTransmission(a);

  Wire.write(r);
  Wire.write(v);

  return Wire.endTransmission() == 0;
}

static bool readRegs(
  uint8_t a,
  uint8_t r,
  uint8_t *out,
  uint8_t n
) {

  Wire.beginTransmission(a);
  Wire.write(r);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(a,n) != n) {

    while (Wire.available()) {
      Wire.read();
    }

    return false;
  }

  for (uint8_t i=0; i<n; i++) {
    out[i] = Wire.read();
  }

  return true;
}

static int16_t wordAt(const uint8_t *p) {

  return int16_t(
    (uint16_t(p[0]) << 8) | p[1]
  );
}

// ==================================================
// IMU READING
// ==================================================

static bool readIMU(V &a, V &g) {

  uint8_t b[14];

  if (!readRegs(s.addr,0x3B,b,14)) {
    return false;
  }

  // Accelerometer: +/-4g
  a = {
    wordAt(b)/8192.0f,
    wordAt(b+2)/8192.0f,
    wordAt(b+4)/8192.0f
  };

  // Gyroscope: +/-500 degrees/second
  g = {
    wordAt(b+8)/65.5f,
    wordAt(b+10)/65.5f,
    wordAt(b+12)/65.5f
  };

  return true;
}

// ==================================================
// MPU INITIALIZATION
// ==================================================

static bool initIMU() {

  for (
    uint8_t addr=0x68;
    addr<=0x69;
    ++addr
  ) {

    uint8_t id = 0;

    if (!readRegs(addr,0x75,&id,1)) {
      continue;
    }

    s.addr = addr;
    s.who = id;

    // MPU6050 = 0x68
    // MPU6500 = 0x70

    if (id != 0x68 && id != 0x70) {
      continue;
    }

    // Reset sensor
    if (!writeReg(addr,0x6B,0x80)) {
      continue;
    }

    vTaskDelay(pdMS_TO_TICKS(100));

    // Wake sensor
    if (
      !writeReg(addr,0x6B,0x01) ||
      !writeReg(addr,0x6C,0x00)
    ) {
      continue;
    }

    vTaskDelay(pdMS_TO_TICKS(30));

    // DLPF approximately 41-44 Hz
    // Sample rate 200 Hz
    // Gyroscope +/-500 dps
    // Accelerometer +/-4g

    if (
      !writeReg(addr,0x1A,3) ||
      !writeReg(addr,0x19,4) ||
      !writeReg(addr,0x1B,8) ||
      !writeReg(addr,0x1C,8)
    ) {
      continue;
    }

    if (
      id == 0x70 &&
      !writeReg(addr,0x1D,3)
    ) {
      continue;
    }

    return true;
  }

  return false;
}

// ==================================================
// ATTITUDE RESET
// ==================================================

static void resetAttitude() {

  s.q = {1,0,0,0};

  s.roll = 0;
  s.pitch = 0;
  s.yaw = 0;

  lastUs = 0;
}

// ==================================================
// CALIBRATION STATE MANAGEMENT
// ==================================================

static void waiting(
  Phase p,
  const char *msg
) {

  s.phase = p;
  s.progress = 0;

  stats.clear();
  setStatus(msg);
}

static void startCapture(
  Phase p,
  const char *msg
) {

  waiting(p,msg);
}

// ==================================================
// SAVE AXIS MAPPING
// ==================================================

static void saveMap() {

  if (
    prefsOK &&
    prefs.putBytes(
      "axes",
      &imuAxisMap,
      sizeof imuAxisMap
    ) == sizeof imuAxisMap
  ) {

    setStatus(
      "Ready - axis mapping saved. Relative yaw may drift."
    );

  } else {

    setStatus(
      "Ready - axes valid for this session; save unavailable."
    );
  }
}

// ==================================================
// PHYSICAL AXIS CALIBRATION
// ==================================================

static void completeCapture() {

  Phase p = Phase(s.phase);

  Phase retry =
    p == CAP_LEVEL ? WAIT_LEVEL :
    p == CAP_FRONT ? WAIT_FRONT :
    p == CAP_LEFT  ? WAIT_LEFT :
                     WAIT_FINAL;

  if (
    !stats.still() ||
    (
      p != CAP_LEVEL &&
      norm(stats.mg-bias) > 3.0f
    )
  ) {

    waiting(
      retry,
      "Motion detected - hold still and retry."
    );

    return;
  }

  V up = unit(stats.ma);

  // STEP 1: Level calibration

  if (p == CAP_LEVEL) {

    if (
      reuseMap &&
      dot(up,imuAxisMap.z) < .985f
    ) {

      waiting(
        WAIT_LEVEL,
        "Not level relative to saved axes. Level drone or remap."
      );

      return;
    }

    levelZ = up;
    bias = stats.mg;

    if (reuseMap) {

      resetAttitude();

      s.mapped = true;
      s.phase = READY;
      s.progress = 100;

      setStatus(
        "Ready - saved mapping loaded; gyro calibrated."
      );

    } else {

      waiting(
        WAIT_FRONT,
        "Raise FRONT (M1 + M2) 25-45 degrees, hold, capture."
      );
    }

    return;
  }

  // STEP 2 and STEP 3: Front and left axis mapping

  if (
    p == CAP_FRONT ||
    p == CAP_LEFT
  ) {

    float vertical = dot(up,levelZ);

    if (
      vertical > .94f ||
      vertical < .50f
    ) {

      waiting(
        retry,
        "Tilt must be about 20-60 degrees. Hold and retry."
      );

      return;
    }

    V horizontal = unit(
      up-levelZ*vertical
    );

    if (p == CAP_FRONT) {

      imuAxisMap = {
        MAP_MAGIC,
        horizontal,
        unit(cross(levelZ,horizontal)),
        levelZ
      };

      // Re-orthogonalize axes
      imuAxisMap.x = unit(
        cross(
          imuAxisMap.y,
          imuAxisMap.z
        )
      );

      waiting(
        WAIT_LEFT,
        "Raise LEFT (M1 + M3) 25-45 degrees, hold, capture."
      );

    } else {

      if (
        dot(horizontal,imuAxisMap.y) < .90f ||
        fabsf(dot(horizontal,imuAxisMap.x)) > .40f
      ) {

        waiting(
          WAIT_LEFT,
          "Wrong side or diagonal tilt. Raise M1 + M3 only."
        );

        return;
      }

      waiting(
        WAIT_FINAL,
        "Place drone flat again, hold still, then finish."
      );
    }

    return;
  }

  // STEP 4: Final level calibration

  if (p == CAP_FINAL) {

    if (
      dot(up,levelZ) < .985f ||
      !validMap(imuAxisMap)
    ) {

      waiting(
        WAIT_FINAL,
        "Return to the original level surface and retry."
      );

      return;
    }

    bias = stats.mg;

    resetAttitude();

    s.mapped = true;
    reuseMap = true;

    s.phase = READY;
    s.progress = 100;

    saveMap();
  }
}

// ==================================================
// QUATERNION SENSOR FUSION
// ==================================================

static void estimate(
  V a,
  V g,
  float dt
) {

  // Body coordinate system:
  // +X = Front
  // +Y = Left
  // +Z = Up

  Q q = s.q;

  V predictedUp = {

    2*(q.x*q.z-q.w*q.y),

    2*(q.y*q.z+q.w*q.x),

    1-2*(q.x*q.x+q.y*q.y)

  };

  float am = norm(a);

  V w = g*RAD;

  // Accelerometer correction only when
  // acceleration magnitude is near gravity.

  if (
    am > .85f &&
    am < 1.15f
  ) {

    V e = cross(
      a/am,
      predictedUp
    );

    w = w + e*2.0f;
  }

  float h = 0.5f*dt;

  Q n = {

    q.w-h*(
      q.x*w.x+
      q.y*w.y+
      q.z*w.z
    ),

    q.x+h*(
      q.w*w.x+
      q.y*w.z-
      q.z*w.y
    ),

    q.y+h*(
      q.w*w.y+
      q.z*w.x-
      q.x*w.z
    ),

    q.z+h*(
      q.w*w.z+
      q.x*w.y-
      q.y*w.x
    )

  };

  float mag = sqrtf(
    n.w*n.w +
    n.x*n.x +
    n.y*n.y +
    n.z*n.z
  );

  if (
    !isfinite(mag) ||
    mag < 1e-6f
  ) {

    resetAttitude();
    return;
  }

  q = s.q = {
    n.w/mag,
    n.x/mag,
    n.y/mag,
    n.z/mag
  };

  // Positive roll = left side up

  s.roll = atan2f(

    2*(q.w*q.x+q.y*q.z),

    1-2*(q.x*q.x+q.y*q.y)

  )*DEG;

  // Positive pitch = front side up

  s.pitch = -asinf(

    clip(
      2*(q.w*q.y-q.z*q.x),
      -1,
      1
    )

  )*DEG;

  // Positive yaw = nose turns left

  s.yaw = atan2f(

    2*(q.w*q.z+q.x*q.y),

    1-2*(q.y*q.y+q.z*q.z)

  )*DEG;
}

// ==================================================
// I2C BUS SCANNER
// ==================================================

static void beginScan() {

  scanAddress = 1;
  scanCount = 0;

  snprintf(
    scanText,
    sizeof scanText,
    "SDA GPIO13 | SCL GPIO14 | 100 kHz\n"
  );

  snprintf(
    s.scan,
    sizeof s.scan,
    "Scanning I2C bus..."
  );
}

static void scanOne() {

  if (!scanAddress) {
    return;
  }

  Wire.beginTransmission(scanAddress);

  if (Wire.endTransmission() == 0) {

    ++scanCount;

    size_t len = strlen(scanText);

    if (len < sizeof(scanText)-26) {

      snprintf(
        scanText+len,
        sizeof(scanText)-len,
        "Found 0x%02X\n",
        scanAddress
      );
    }
  }

  if (++scanAddress >= 127) {

    scanAddress = 0;

    size_t len = strlen(scanText);

    snprintf(
      scanText+len,
      sizeof(scanText)-len,
      "Total: %u | WHO_AM_I: 0x%02X",
      scanCount,
      s.who
    );

    snprintf(
      s.scan,
      sizeof s.scan,
      "%s",
      scanText
    );
  }
}

// ==================================================
// COMMAND PROCESSING
// ==================================================

static void command(Cmd c) {

  if (c == SCAN) {

    beginScan();
    return;
  }

  if (!s.connected) {
    return;
  }

  switch(c) {

    case REMAP:

      imuAxisMap = {};

      reuseMap = false;
      s.mapped = false;

      if (prefsOK) {
        prefs.remove("axes");
      }

      resetAttitude();

      waiting(
        WAIT_LEVEL,
        "Place drone flat, then calibrate level."
      );

      break;

    case LEVEL:

      if (
        s.phase == WAIT_LEVEL ||
        s.phase == READY ||
        s.phase == CAP_LEVEL
      ) {

        s.mapped = false;

        resetAttitude();

        startCapture(
          CAP_LEVEL,
          "Capturing level and gyro bias. Do not move."
        );
      }

      break;

    case FRONT:

      if (s.phase == WAIT_FRONT) {

        startCapture(
          CAP_FRONT,
          "Capturing front tilt. Hold still."
        );
      }

      break;

    case LEFT:

      if (s.phase == WAIT_LEFT) {

        startCapture(
          CAP_LEFT,
          "Capturing left tilt. Hold still."
        );
      }

      break;

    case FINISH:

      if (s.phase == WAIT_FINAL) {

        startCapture(
          CAP_FINAL,
          "Checking level and recalibrating gyro."
        );
      }

      break;

    default:
      break;
  }
}

// ==================================================
// DEDICATED IMU FREERTOS TASK
// ==================================================

static void sensorTask(void *) {

  Wire.begin(SDA_PIN,SCL_PIN);

  Wire.setClock(100000);
  Wire.setTimeOut(25);

  prefsOK = prefs.begin("droneimu",false);

  // Restore saved physical axis mapping.

  if (
    prefsOK &&
    prefs.getBytesLength("axes") ==
    sizeof imuAxisMap
  ) {

    prefs.getBytes(
      "axes",
      &imuAxisMap,
      sizeof imuAxisMap
    );

    reuseMap = validMap(imuAxisMap);
  }

  s.q = {1,0,0,0};

  s.connected = initIMU();

  if (s.connected) {

    waiting(
      WAIT_LEVEL,
      reuseMap ?
      "Saved axes found. Place level and calibrate." :
      "Place drone flat and calibrate level."
    );

  } else {

    waiting(
      ERROR_SENSOR,
      "IMU not found or unsupported identity. Check wiring."
    );
  }

  beginScan();

  xQueueOverwrite(snapshots,&s);

  TickType_t tick = xTaskGetTickCount();

  uint32_t rateStart = millis();
  uint32_t rateCount = 0;
  uint32_t retryAt = millis();

  for (;;) {

    Cmd c;

    while (
      xQueueReceive(commands,&c,0) == pdTRUE
    ) {
      command(c);
    }

    // Recover automatically from IMU disconnection.

    if (
      !s.connected &&
      millis()-retryAt >= 1000
    ) {

      retryAt = millis();

      s.connected = initIMU();

      if (s.connected) {

        failures = 0;
        s.mapped = false;

        resetAttitude();

        waiting(
          WAIT_LEVEL,
          "IMU recovered. Place level and calibrate."
        );
      }

      tick = xTaskGetTickCount();
    }

    if (s.connected) {

      V a,g;

      if (readIMU(a,g)) {

        failures = 0;

        s.rawA = a;
        s.rawG = g;

        s.sampleMs = millis();

        ++rateCount;

        uint32_t now = micros();

        float dt = lastUs ?
          (now-lastUs)*1e-6f :
          0.005f;

        lastUs = now;

        // Calibration sampling

        if (
          s.phase == CAP_LEVEL ||
          s.phase == CAP_FRONT ||
          s.phase == CAP_LEFT ||
          s.phase == CAP_FINAL
        ) {

          stats.push(a,g);

          s.progress = uint8_t(
            100*stats.n/CAPTURE_N
          );

          if (stats.n >= CAPTURE_N) {
            completeCapture();
          }
        }

        // Transform sensor coordinates
        // into physical drone coordinates.

        if (
          s.phase == READY &&
          s.mapped
        ) {

          s.bodyA = body(
            a,
            imuAxisMap
          );

          s.bodyG = body(
            g-bias,
            imuAxisMap
          );

          if (
            dt > 0 &&
            dt <= .050f
          ) {

            estimate(
              s.bodyA,
              s.bodyG,
              dt
            );
          }
        }

      } else {

        ++s.errors;

        if (++failures >= 5) {

          s.connected = false;
          s.mapped = false;

          waiting(
            ERROR_SENSOR,
            "IMU communication lost. Motor outputs disabled."
          );

          retryAt = millis();
        }
      }
    }

    // Calculate actual sampling frequency.

    if (millis()-rateStart >= 1000) {

      s.hz = 1000.0f*rateCount/
             (millis()-rateStart);

      rateStart = millis();
      rateCount = 0;
    }

    // Non-blocking I2C scan outside capture.

    if (
      s.phase == WAIT_LEVEL ||
      s.phase == WAIT_FRONT ||
      s.phase == WAIT_LEFT ||
      s.phase == WAIT_FINAL ||
      s.phase == READY ||
      s.phase == ERROR_SENSOR
    ) {

      scanOne();
    }

    // Red LED is active LOW.

    digitalWrite(
      RED_LED,
      s.connected && s.phase == READY ?
      LOW : HIGH
    );

    xQueueOverwrite(snapshots,&s);

    // Prevent catch-up bursts after I2C timeouts.

    if (
      xTaskGetTickCount()-tick >
      pdMS_TO_TICKS(5)
    ) {

      tick = xTaskGetTickCount();
    }

    // Target 200 Hz.

    vTaskDelayUntil(
      &tick,
      pdMS_TO_TICKS(5)
    );
  }
}

// ==================================================
// EMBEDDED WEB DASHBOARD
// ==================================================

static const char PAGE[] PROGMEM = R"HTML(

<!doctype html>
<html lang="en">

<head>

<meta charset="utf-8">

<meta name="viewport"
content="width=device-width,initial-scale=1">

<title>Mini Drone | IMU Diagnostics</title>

<style>

:root {
  color-scheme:dark;
  font:15px system-ui,sans-serif;
  background:#101318;
  color:#e5e7eb;
}

body {
  max-width:920px;
  margin:0 auto;
  padding:18px;
}

h1 {
  font-size:24px;
  margin:0 0 4px;
}

h2 {
  font-size:15px;
  margin:0 0 12px;
}

small,.muted {
  color:#a6afbc;
}

section {
  background:#191e25;
  border:1px solid #343b45;
  border-radius:8px;
  padding:16px;
  margin:14px 0;
}

button {
  background:#273340;
  color:#e9eef4;
  border:1px solid #526173;
  padding:10px 13px;
  border-radius:5px;
  cursor:pointer;
  min-height:44px;
}

button:disabled {
  opacity:.35;
  cursor:default;
}

.actions {
  display:flex;
  flex-wrap:wrap;
  gap:8px;
}

.grid {
  display:grid;
  grid-template-columns:repeat(3,minmax(0,1fr));
  gap:12px;
}

.value {
  font:600 23px ui-monospace,monospace;
  display:block;
  line-height:1.5;
}

.good {
  color:#6ee7a0;
}

.bad {
  color:#ffad9f;
}

canvas {
  display:block;
  width:100%;
  height:300px;
  background:#10151c;
  border-radius:5px;
}

progress {
  width:100%;
  height:12px;
  accent-color:#79b9fb;
}

pre {
  white-space:pre-wrap;
  font-size:13px;
}

#instruction {
  line-height:1.6;
}

#status {
  overflow-wrap:anywhere;
}

footer {
  color:#a6afbc;
  font-size:12px;
}

</style>
</head>

<body>

<h1>Mini Drone</h1>

<small>
IMU diagnostics | 3D attitude monitor
</small>

<section>

<div id="link" class="bad">
Connecting...
</div>

<p id="identity">IMU --</p>

<div id="status">
Waiting for telemetry
</div>

<p id="instruction"></p>

<progress id="progress"
value="0" max="100"></progress>

<div id="pct" class="muted">0%</div>

<div class="actions" style="margin-top:12px">

<button id="level">Calibrate level</button>

<button id="front">Capture front</button>

<button id="left">Capture left</button>

<button id="finish">Finish level</button>

<button id="remap">Remap axes</button>

</div>

</section>

<section>

<h2>3D Attitude Monitor</h2>

<canvas id="model"></canvas>

<p class="muted" id="modelstatus">
Waiting for calibrated axes
</p>

<div class="grid">

<div>
ROLL
<span class="value" id="roll">--</span>
<small>Left up +</small>
</div>

<div>
PITCH
<span class="value" id="pitch">--</span>
<small>Nose up +</small>
</div>

<div>
YAW
<span class="value" id="yaw">--</span>
<small>Nose left +</small>
</div>

</div>

</section>

<section>

<h2>Raw Accelerometer (g)</h2>

<div class="grid">

<div>
AX
<span id="ax" class="value">--</span>
</div>

<div>
AY
<span id="ay" class="value">--</span>
</div>

<div>
AZ
<span id="az" class="value">--</span>
</div>

</div>

</section>

<section>

<h2>Raw Gyroscope (deg/s)</h2>

<div class="grid">

<div>
GX
<span id="gx" class="value">--</span>
</div>

<div>
GY
<span id="gy" class="value">--</span>
</div>

<div>
GZ
<span id="gz" class="value">--</span>
</div>

</div>

</section>

<section>

<h2>Body-coordinate Readings</h2>

<div class="grid">

<div>
Front (X)
<span id="bx" class="value">--</span>
</div>

<div>
Left (Y)
<span id="by" class="value">--</span>
</div>

<div>
Up (Z)
<span id="bz" class="value">--</span>
</div>

<div>
GX corrected
<span id="bgx" class="value">--</span>
</div>

<div>
GY corrected
<span id="bgy" class="value">--</span>
</div>

<div>
GZ corrected
<span id="bgz" class="value">--</span>
</div>

</div>

</section>

<section>

<h2>I2C Diagnostics</h2>

<button id="scan">Scan I2C Bus</button>

<pre id="scantext">Waiting...</pre>

<div id="rate" class="muted"></div>

</section>

<footer>

Diagnostic mode only.
Motor commands and camera streaming disabled.
Yaw is relative and may drift.
Remove propellers and isolate motor power.

</footer>

<script>

const $ = id => document.getElementById(id);

const endpoints = {

  level:'/calibrate',
  front:'/capture/front',
  left:'/capture/left',
  finish:'/capture/finish',
  remap:'/remap',
  scan:'/scan'

};

for(
  const [id,url]
  of Object.entries(endpoints)
) {

  $(id).onclick = async () => {

    try {

      const r = await fetch(
        url,
        {method:'POST'}
      );

      if(!r.ok) {
        throw Error(await r.text());
      }

    } catch(e) {

      $('status').textContent =
        'Command failed: '+e.message;
    }
  };
}

const stepText = [

  '1. Put the drone on a flat surface. Click Calibrate level.',

  'Keep the drone completely still.',

  '2. Lift FRONT (M1 and M2) together, 25-45 degrees. Hold and click Capture front.',

  'Hold the front tilt without moving.',

  '3. Return to level, then lift LEFT (M1 and M3) together, 25-45 degrees. Hold and click Capture left.',

  'Hold the left tilt without moving.',

  '4. Return to the original flat surface. Click Finish level.',

  'Keep the drone still on the flat surface.',

  'Ready. Tilt the physical drone and compare motor positions with the model.',

  'Check the MPU power, SDA and SCL.'

];

let newest = null;
let online = false;

function fmt(v,n=2) {

  return Number.isFinite(v) ?
    v.toFixed(n) : '--';

}

function showVector(ids,arr) {

  ids.forEach(

    (id,i) =>
      $(id).textContent = fmt(arr?.[i])

  );
}

async function poll() {

  try {

    const r = await fetch(

      '/data',

      {
        cache:'no-store',

        signal:
          typeof AbortSignal !== 'undefined' &&
          AbortSignal.timeout ?
          AbortSignal.timeout(2000) :
          undefined
      }

    );

    if(!r.ok) {

      throw Error('HTTP '+r.status);

    }

    const d = await r.json();

    newest = d;
    online = true;

    $('link').className =
      d.connected ? 'good' : 'bad';

    $('link').textContent =
      d.connected ?
      'IMU: Connected' :
      'IMU: Disconnected';

    $('identity').textContent =

      'Sensor: '+d.sensor+
      ' | I2C '+d.address+
      ' | WHO_AM_I '+d.who;

    $('status').textContent = d.status;

    $('instruction').textContent =
      stepText[d.phase] || '';

    $('progress').value = d.progress;

    $('pct').textContent =
      d.progress+'%';

    const ready =
      d.connected &&
      d.ready &&
      d.age_ms < 250;

    $('modelstatus').textContent =

      ready ?
      'Body axes verified | Front M1/M2 | Left M1/M3' :
      'Waiting for fresh calibrated attitude';

    ['roll','pitch','yaw'].forEach(

      k => $(k).textContent =

        ready ?
        fmt(d[k],1)+' deg' :
        '--'

    );

    showVector(
      ['ax','ay','az'],
      d.connected ? d.raw_a : null
    );

    showVector(
      ['gx','gy','gz'],
      d.connected ? d.raw_g : null
    );

    showVector(
      ['bx','by','bz'],
      ready ? d.body_a : null
    );

    showVector(
      ['bgx','bgy','bgz'],
      ready ? d.body_g : null
    );

    $('level').disabled =
      !d.connected ||
      ![0,8].includes(d.phase);

    $('front').disabled =
      d.phase !== 2 ||
      !d.connected;

    $('left').disabled =
      d.phase !== 4 ||
      !d.connected;

    $('finish').disabled =
      d.phase !== 6 ||
      !d.connected;

    $('remap').disabled =
      !d.connected;

    $('scantext').textContent =
      d.scan;

    $('rate').textContent =

      fmt(d.hz,0)+' samples/s | '+
      d.errors+' I2C read errors | '+
      'Sample age '+d.age_ms+' ms';

  } catch(e) {

    online = false;

    $('link').className = 'bad';

    $('link').textContent =
      'ESP32 connection lost';

    $('modelstatus').textContent =
      'Telemetry unavailable';

    for(
      const id of [

        'roll','pitch','yaw',

        'ax','ay','az',

        'gx','gy','gz',

        'bx','by','bz',

        'bgx','bgy','bgz'

      ]
    ) {

      $(id).textContent = '--';

    }

    for(
      const id of [

        'level',

        'front',

        'left',

        'finish',

        'remap'

      ]
    ) {

      $(id).disabled = true;

    }

  } finally {

    setTimeout(poll,100);

  }
}

// ==================================================
// QUATERNION ROTATION
// ==================================================

function rotate(v,q) {

  const [w,x,y,z] = q;
  const [a,b,c] = v;

  const tx = 2*(y*c-z*b);
  const ty = 2*(z*a-x*c);
  const tz = 2*(x*b-y*a);

  return [

    a+w*tx+y*tz-z*ty,

    b+w*ty+z*tx-x*tz,

    c+w*tz+x*ty-y*tx

  ];
}

// ==================================================
// 3D DRONE RENDERER
// ==================================================

const cv = $('model');

const ctx = cv.getContext('2d');

function draw() {

  const W = cv.clientWidth;

  const H = cv.clientHeight;

  const dp = Math.min(
    devicePixelRatio || 1,
    2
  );

  if(

    cv.width !== Math.round(W*dp) ||

    cv.height !== Math.round(H*dp)

  ) {

    cv.width = Math.round(W*dp);

    cv.height = Math.round(H*dp);

  }

  ctx.setTransform(
    dp,0,0,dp,0,0
  );

  ctx.clearRect(0,0,W,H);

  const r =

    online &&

    newest?.ready &&

    newest?.connected &&

    newest.age_ms < 250;

  const q = r ?
    newest.q : [1,0,0,0];

  const scale = Math.min(
    W*.23,
    H*.30
  );

  function project(v,rot=true) {

    let [x,y,z] = rot ?
      rotate(v,q) : v;

    return [

      W/2+scale*(.20*x-.98*y),

      H*.53+scale*(-.63*x-.13*y-.76*z)

    ];
  }

  function stroke(a,b,color,width) {

    a = project(a);
    b = project(b);

    ctx.beginPath();

    ctx.moveTo(...a);
    ctx.lineTo(...b);

    ctx.lineWidth = width;
    ctx.strokeStyle = color;

    ctx.stroke();
  }

  ctx.globalAlpha = r ? 1 : .42;

  // Physical motor positions.

  const motors = [

    {
      v:[1,1,0],
      n:'M1',
      c:'#6ee7a0'
    },

    {
      v:[1,-1,0],
      n:'M2',
      c:'#6ee7a0'
    },

    {
      v:[-1,1,0],
      n:'M3',
      c:'#94a3b8'
    },

    {
      v:[-1,-1,0],
      n:'M4',
      c:'#94a3b8'
    }

  ];

  const body = [

    [-.34,-.31,0],

    [.34,-.31,0],

    [.34,.31,0],

    [-.34,.31,0]

  ];

  // Drone arms

  motors.forEach(

    m => stroke(
      [0,0,0],
      m.v,
      '#516171',
      9
    )

  );

  // Central body

  ctx.beginPath();

  body.map(v => project(v))
  .forEach(

    (p,i) => i ?
    ctx.lineTo(...p) :
    ctx.moveTo(...p)

  );

  ctx.closePath();

  ctx.fillStyle = '#344759';

  ctx.fill();

  ctx.strokeStyle = '#9aabbc';

  ctx.lineWidth = 1.5;

  ctx.stroke();

  // Front direction arrow

  stroke(
    [-.13,0,.035],
    [.75,0,.035],
    '#69db9a',
    3
  );

  stroke(
    [.75,0,.035],
    [.48,.16,.035],
    '#69db9a',
    3
  );

  stroke(
    [.75,0,.035],
    [.48,-.16,.035],
    '#69db9a',
    3
  );

  // Motor circles and labels

  motors.forEach(m => {

    ctx.beginPath();

    for(let i=0;i<=40;i++) {

      const t = i*Math.PI/20;

      let p = project([

        m.v[0]+.32*Math.cos(t),

        m.v[1]+.32*Math.sin(t),

        .035

      ]);

      i ?
        ctx.lineTo(...p) :
        ctx.moveTo(...p);

    }

    ctx.fillStyle = '#142029';

    ctx.fill();

    ctx.strokeStyle = m.c;

    ctx.lineWidth = 2;

    ctx.stroke();

    const p = project(m.v);

    ctx.fillStyle = m.c;

    ctx.font = 'bold 13px system-ui';

    ctx.textAlign = 'center';

    ctx.textBaseline = 'middle';

    ctx.fillText(m.n,...p);

  });

  let p = project([1.65,0,0]);

  ctx.fillStyle = '#6ee7a0';

  ctx.font = 'bold 12px system-ui';

  ctx.textAlign = 'center';

  ctx.fillText('FRONT',...p);

  ctx.globalAlpha = 1;

  requestAnimationFrame(draw);

}

poll();

draw();

</script>

</body>

</html>

)HTML";

// ==================================================
// JSON TELEMETRY
// ==================================================

static void sendData() {

  Snapshot d = {};

  if (
    xQueuePeek(
      snapshots,
      &d,
      0
    ) != pdTRUE
  ) {

    server.send(
      503,
      "text/plain",
      "IMU starting"
    );

    return;
  }

  const char *sensor =

    d.who == 0x70 ? "MPU6500" :

    d.who == 0x68 ? "MPU6050" :

    "Unknown";

  char scanEsc[400];

  size_t j = 0;

  for (
    size_t i=0;
    d.scan[i] && j+3<sizeof scanEsc;
    i++
  ) {

    char c = d.scan[i];

    if (c == '\n') {

      scanEsc[j++] = '\\';
      scanEsc[j++] = 'n';

    } else if (
      c == '"' ||
      c == '\\'
    ) {

      scanEsc[j++] = '\\';
      scanEsc[j++] = c;

    } else {

      scanEsc[j++] = c;
    }
  }

  scanEsc[j] = 0;

  char buf[1600];

  snprintf(

    buf,
    sizeof buf,

    "{"
    "\"connected\":%s,"
    "\"ready\":%s,"
    "\"phase\":%u,"
    "\"progress\":%u,"
    "\"sensor\":\"%s\","
    "\"address\":\"0x%02X\","
    "\"who\":\"0x%02X\","
    "\"status\":\"%s\","
    "\"scan\":\"%s\","
    "\"hz\":%.1f,"
    "\"errors\":%lu,"
    "\"age_ms\":%lu,"
    "\"raw_a\":[%.4f,%.4f,%.4f],"
    "\"raw_g\":[%.3f,%.3f,%.3f],"
    "\"body_a\":[%.4f,%.4f,%.4f],"
    "\"body_g\":[%.3f,%.3f,%.3f],"
    "\"roll\":%.3f,"
    "\"pitch\":%.3f,"
    "\"yaw\":%.3f,"
    "\"q\":[%.6f,%.6f,%.6f,%.6f]"
    "}",

    d.connected ? "true" : "false",

    d.mapped && d.phase == READY ?
    "true" : "false",

    d.phase,
    d.progress,

    sensor,
    d.addr,
    d.who,

    d.status,
    scanEsc,

    d.hz,

    (unsigned long)d.errors,

    (unsigned long)(
      millis()-d.sampleMs
    ),

    d.rawA.x,
    d.rawA.y,
    d.rawA.z,

    d.rawG.x,
    d.rawG.y,
    d.rawG.z,

    d.bodyA.x,
    d.bodyA.y,
    d.bodyA.z,

    d.bodyG.x,
    d.bodyG.y,
    d.bodyG.z,

    d.roll,
    d.pitch,
    d.yaw,

    d.q.w,
    d.q.x,
    d.q.y,
    d.q.z
  );

  server.sendHeader(
    "Cache-Control",
    "no-store"
  );

  server.send(
    200,
    "application/json",
    buf
  );
}

// ==================================================
// WEB COMMAND QUEUE
// ==================================================

static void sendCommand(Cmd c) {

  if (
    xQueueSend(
      commands,
      &c,
      0
    ) == pdTRUE
  ) {

    server.send(
      202,
      "text/plain",
      "Queued"
    );

  } else {

    server.send(
      503,
      "text/plain",
      "Busy; retry"
    );
  }
}

// ==================================================
// MAIN SETUP
// ==================================================

void setup() {

  // Keep all motor outputs LOW.
  // Motor power must still be isolated during testing,
  // because software cannot control the reset/boot state.

  for (int p : MOTOR_PINS) {

    pinMode(p,OUTPUT);
    digitalWrite(p,LOW);
  }

  // Permanently disable white flash LED.

  pinMode(WHITE_LED,OUTPUT);
  digitalWrite(WHITE_LED,LOW);

  // Red status LED, active LOW.

  pinMode(RED_LED,OUTPUT);
  digitalWrite(RED_LED,HIGH);

  // Create FreeRTOS queues.

  snapshots = xQueueCreate(
    1,
    sizeof(Snapshot)
  );

  commands = xQueueCreate(
    4,
    sizeof(Cmd)
  );

  if (!snapshots || !commands) {
    return;
  }

  // Dedicated IMU task.

  if (

    xTaskCreatePinnedToCore(

      sensorTask,
      "imu",
      6144,
      nullptr,
      2,
      nullptr,
      1

    ) != pdPASS

  ) {
    return;
  }

  // Wi-Fi Access Point

  WiFi.mode(WIFI_AP);

  WiFi.setSleep(false);

  if (!WiFi.softAP(SSID,PASSWORD)) {
    return;
  }

  // Main dashboard

  server.on(
    "/",
    HTTP_GET,
    []() {

      server.send_P(
        200,
        "text/html",
        PAGE
      );
    }
  );

  // Telemetry endpoint

  server.on(
    "/data",
    HTTP_GET,
    sendData
  );

  // I2C scan results

  server.on(
    "/scan",
    HTTP_GET,
    []() {

      Snapshot d = {};

      if (
        xQueuePeek(
          snapshots,
          &d,
          0
        ) == pdTRUE
      ) {

        server.send(
          200,
          "text/plain",
          d.scan
        );

      } else {

        server.send(
          503,
          "text/plain",
          "Starting"
        );
      }
    }
  );

  server.on(
    "/scan",
    HTTP_POST,
    []() {
      sendCommand(SCAN);
    }
  );

  server.on(
    "/calibrate",
    HTTP_POST,
    []() {
      sendCommand(LEVEL);
    }
  );

  server.on(
    "/capture/front",
    HTTP_POST,
    []() {
      sendCommand(FRONT);
    }
  );

  server.on(
    "/capture/left",
    HTTP_POST,
    []() {
      sendCommand(LEFT);
    }
  );

  server.on(
    "/capture/finish",
    HTTP_POST,
    []() {
      sendCommand(FINISH);
    }
  );

  server.on(
    "/remap",
    HTTP_POST,
    []() {
      sendCommand(REMAP);
    }
  );

  server.begin();
}

// ==================================================
// MAIN LOOP
// ==================================================

void loop() {

  server.handleClient();

  delay(2);
}