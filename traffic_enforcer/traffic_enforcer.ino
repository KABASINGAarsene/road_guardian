/*
 * AI Traffic Enforcer  (v16)
 * Arduino Nano 33 BLE Sense + OV7675 + Edge Impulse (Traffic_Sign_Detection)
 *
 * Camera -> classifier -> colour check -> decision (window average) -> rule engine (IMU) -> BLE dashboard
 * Signs used: STOP, TURN LEFT, ROAD HUMP AHEAD (Steep Descent is ignored).
 * Output is TEXT MESSAGES on the dashboard only (no LEDs, no sound).
 *
 * v13: vibration-based STOP detection, Steep Descent ignored.
 * v14: dashboard-first start (camera idles until the dashboard connects), faster BLE.
 * v15: Steep Descent probability redistributed, lower floors, steadier camera capture.
 * v16: STOP ignores table taps (hard limits + leaky timer), Turn Left window 5 s,
 *      colour check (no red/blue = Background), watchdog, gentler BLE connection interval.
 *
 * Edge Impulse camera/inference code: Copyright (c) 2022 EdgeImpulse Inc.
 * Licensed under the Apache License, Version 2.0
 * (http://www.apache.org/licenses/LICENSE-2.0). Rule engine + BLE added on top.
 *
 * Libraries: Arduino_OV767X, ArduinoBLE, Arduino_LSM9DS1 (Rev1) or
 *            Arduino_BMI270_BMM150 (Rev2), plus your exported
 *            Traffic_Sign_Detection_inferencing library.
 */

/* Includes ---------------------------------------------------------------- */
#include <Traffic_Sign_Detection_inferencing.h>
#include <Arduino_OV767X.h>
#include <ArduinoBLE.h>

// ---- IMU selection: Rev1 = LSM9DS1. Rev2 = BMI270 (set USE_BMI270 to 1).
#define USE_BMI270 1
#if USE_BMI270
  #include <Arduino_BMI270_BMM150.h>
#else
  #include <Arduino_LSM9DS1.h>
#endif

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

/* ===================== USER CONFIG (tune here) ============================ */
// Labels: must match the Edge Impulse class names exactly
#define LBL_BACKGROUND "Background"
#define LBL_HUMP       "Road Hump Ahead"
#define LBL_STOP       "STOP"
#define LBL_DESCENT    "SteepDescent"
#define LBL_LEFT       "Turn Left"

// Steep Descent is not used in the demo: the model still outputs it, so we ignore it
// and spread its probability over the remaining classes.
static const bool IGNORE_DESCENT = true;

// Board LEDs are hidden by the case -> off. Messages go to the dashboard.
static const bool USE_LEDS = false;

// Dashboard-first start: the camera stays idle until the dashboard connects, then the
// board gives the dashboard CONNECT_SETTLE_MS to finish its set-up before taking pictures.
// Set WAIT_FOR_DASHBOARD to false for Serial-Monitor-only testing.
static const bool     WAIT_FOR_DASHBOARD = true;
static const uint32_t CONNECT_SETTLE_MS  = 6000;

// Watchdog: restarts the board by itself if the sketch ever freezes.
// NOTE: once started it cannot be stopped. If an upload fails, double-tap the Reset
// button and upload again (or set USE_WATCHDOG to false for the next upload).
static const bool     USE_WATCHDOG   = true;
static const uint32_t WDT_TIMEOUT_S  = 20;

// Colour check (no retraining): a sign must show enough of its colour in the picture.
//   Turn Left = blue.  STOP and Road Hump = red.  Not enough colour -> counts as Background.
// The TOP line prints red=..% blue=..% so you can tune these limits.
static const bool     USE_COLOR_CHECK    = false;
static const float    MIN_RED_STOP_PCT   = 4.0f;   // % of picture that must be red for STOP
static const float    MIN_RED_HUMP_PCT   = 1.5f;   // % of picture that must be red for Road Hump
static const float    MIN_BLUE_LEFT_PCT  = 4.0f;   // % of picture that must be blue for Turn Left

// Camera frame rate. MUST stay at 1 (see notes in the capture code).
static const int      CAM_FPS        = 1;

// ---------------------------------------------------------------------------
// DECISION MODE
//   1 = WINDOW AVERAGE: plain average of the last WIN pictures; the sign with the
//       highest average wins if it clears a LOW floor, leads the runner-up by a
//       small margin, and was the top class in at least MIN_VOTES pictures.
//   0 = WEIGHTED AVERAGE (old): newest picture counts most, higher thresholds.
// ---------------------------------------------------------------------------
static const int      DECISION_MODE  = 1;

// --- Mode 1 (window average)
#define WIN 3                                    // pictures in the window (keep MIN_FRAMES <= WIN)
static const float    FLOOR_WARN     = 0.30f;   // min window average: road hump
static const float    FLOOR_ACTION   = 0.35f;   // min window average: STOP / TURN LEFT
static const float    WIN_MARGIN     = 0.10f;   // winner must lead the runner-up by this much
static const int      MIN_VOTES      = 2;       // pictures (of the window) where it was the top class

// --- Mode 0 (weighted average)
static const float    ALPHA          = 0.6f;
static const float    SCORE_WARN     = 0.60f;
static const float    SCORE_ACTION   = 0.70f;
static const float    SCORE_MARGIN   = 0.25f;

// --- Both modes
static const int      MIN_FRAMES     = 3;       // pictures counted before the FIRST message (2 = faster, less safe)
static const uint32_t COOLDOWN_MS    = 3000;    // pause before a DIFFERENT sign can fire

// --- Messages while a sign stays in view
static const uint32_t WARN_REPEAT_MS = 9000;    // the warning sign repeats its message this often
static const bool     ACTION_RECHECK = true;    // STOP / TURN LEFT are checked again while the sign stays in view
static const float    REARM_SCORE    = 0.30f;   // a fired sign counts as "gone" when its score falls below this
static const bool     REPORT_COMPLIANCE = false; // false = obeying a sign sends no message

// --- Scene-change detection (camera lag / sign swap)
static const bool     LUMA_RESET     = true;
static const int      LUMA_JUMP      = 4;
static const int      SETTLE_FRAMES  = 1;

// --- STOP rule
//  Phase 1: after the sign is confirmed the car has STOP_APPROACH_MS to come to rest
//           (moving or braking at that moment is normal and NOT a violation).
//           "At rest" = quiet for STOP_SETTLE_MS using the SENSITIVE limits below.
//  Phase 2: the hold. A violation needs a real push: vibration above the HARD limits,
//           built up by a leaky timer (fills while shaking hard, drains while quiet), so a
//           short table tap fades away but a sustained push passes STOP_PUSH_MS.
static const uint32_t STOP_APPROACH_MS = 6000;  // time allowed to come to rest after the sign
static const uint32_t STOP_SETTLE_MS   = 500;   // quiet this long = "the car has stopped"
static const uint32_t STOP_HOLD_MS     = 5000;  // hold time after stopping
static const float    STOP_RMS_G       = 0.012f; // phase 1: accel vibration (g) above this = still moving
static const float    STOP_RMS_DPS     = 1.5f;  // phase 1: gyro vibration (deg/s) above this = still moving
static const float    STOP_HARD_G      = 0.05f; // phase 2: accel vibration above this can count as a push
static const float    STOP_HARD_DPS    = 4.0f;  // phase 2: gyro vibration above this can count as a push
static const uint32_t STOP_PUSH_MS     = 500;   // phase 2: a push must last about this long
static const float    MOTION_BASE_TAU  = 1.0f;  // seconds: how slowly the baseline follows
static const float    MOTION_E_TAU     = 0.05f; // seconds: smoothing of the vibration energy

// --- TURN LEFT rule
//  The total turn is tracked for up to TURN_WINDOW_MS after the sign is confirmed.
//  Stopping adds no turn. Turned RIGHT by TURN_PASS_DEG -> violation.
//  Turned LEFT -> obeyed. Nothing -> not reported.
static const uint32_t TURN_WINDOW_MS = 5000;
static const float    TURN_PASS_DEG  = 45.0f;
static const float    TURN_DEADBAND  = 1.5f;    // dps ignored (drift)
static const uint32_t GYRO_TX_MS     = 50;      // BLE gyro update period
static const float    YAW_SIGN       = 1.0f;    // set -1.0f if a real LEFT turn integrates negative

// --- BLE
#define BLE_NAME "TrafficEnforcer"
/* ========================================================================== */

/* Watchdog helpers ---------------------------------------------------------- */
static inline void feedWdt() {
    if (USE_WATCHDOG) NRF_WDT->RR[0] = 0x6E524635;   // reload value
}
static void startWatchdog() {
    if (!USE_WATCHDOG) return;
    NRF_WDT->CONFIG = 0x01;                          // keep running while the CPU sleeps
    NRF_WDT->CRV    = WDT_TIMEOUT_S * 32768UL;
    NRF_WDT->RREN   = 0x01;
    NRF_WDT->TASKS_START = 1;
}

/* Constant variables ------------------------------------------------------- */
#define EI_CAMERA_RAW_FRAME_BUFFER_COLS     160
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS     120

#define DWORD_ALIGN_PTR(a)   ((a & 0x3) ?(((uintptr_t)a + 0x4) & ~(uintptr_t)0x3) : a)

/*
 ** NOTE: If you run into TFLite arena allocation issues, try defining
 ** "-DEI_CLASSIFIER_ALLOCATION_STATIC" in boards.local.txt (see Edge Impulse docs).
 */

/* Edge Impulse ------------------------------------------------------------- */
class OV7675 : public OV767X {
    public:
        int begin(int resolution, int format, int fps);
        void readFrame(void* buffer);

    private:
        int vsyncPin;
        int hrefPin;
        int pclkPin;
        int xclkPin;

        volatile uint32_t* vsyncPort;
        uint32_t vsyncMask;
        volatile uint32_t* hrefPort;
        uint32_t hrefMask;
        volatile uint32_t* pclkPort;
        uint32_t pclkMask;

        uint16_t width;
        uint16_t height;
        uint8_t bytes_per_pixel;
        uint16_t bytes_per_row;
        uint8_t buf_rows;
        uint16_t buf_size;
        uint8_t resize_height;
        uint8_t *raw_buf;
        void *buf_mem;
        uint8_t *intrp_buf;
        uint8_t *buf_limit;

        void readBuf();
        int allocate_scratch_buffs();
        int deallocate_scratch_buffs();
};

typedef struct {
    size_t width;
    size_t height;
} ei_device_resize_resolutions_t;

/* Private variables ------------------------------------------------------- */
static OV7675 Cam;
static bool is_initialised = false;
static int  camFps = CAM_FPS;
static bool g_scratch_ok = true;                  // false if the camera working buffer is missing

static uint8_t *ei_camera_capture_out = NULL;
uint32_t resize_col_sz;
uint32_t resize_row_sz;
bool do_resize = false;
bool do_crop = false;

static bool debug_nn = false;

// Snapshot buffer (96x96 RGB565 = 18.4 KB), allocated ONCE in setup()
static void    *snapshot_mem = NULL;
static uint8_t *snapshot_buf = NULL;

/* Function definitions ------------------------------------------------------- */
bool ei_camera_init(void);
void ei_camera_deinit(void);
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf) ;
int calculate_resize_dimensions(uint32_t out_width, uint32_t out_height, uint32_t *resize_col_sz, uint32_t *resize_row_sz, bool *do_resize);
void resizeImage(int srcWidth, int srcHeight, uint8_t *srcImage, int dstWidth, int dstHeight, uint8_t *dstImage, int iBpp);
void cropImage(int srcWidth, int srcHeight, uint8_t *srcImage, int startX, int startY, int dstWidth, int dstHeight, uint8_t *dstImage, int iBpp);
int ei_camera_cutout_get_data(size_t offset, size_t length, float *out_ptr);

/* ===================== BLE ================================================= */
// Notifications carry at most 20 bytes on a default MTU, so payloads are short codes.
BLEService enforcerService("9a8f0000-5e4a-4b3f-9c2d-1a7b3c5d6e7f");
BLEStringCharacteristic predChar   ("9a8f0001-5e4a-4b3f-9c2d-1a7b3c5d6e7f", BLERead | BLENotify, 20);
BLEStringCharacteristic verdictChar("9a8f0002-5e4a-4b3f-9c2d-1a7b3c5d6e7f", BLERead | BLENotify, 20);
BLECharacteristic       gyroChar   ("9a8f0003-5e4a-4b3f-9c2d-1a7b3c5d6e7f", BLERead | BLENotify, 4);

static bool bleActive = false;

static void onBleDisconnected(BLEDevice central) {
    BLE.advertise();   // stay discoverable after a drop
}

static void setupBLE() {
    if (!BLE.begin()) {
        ei_printf("ERR: BLE init failed\r\n");
        return;
    }
    BLE.setLocalName(BLE_NAME);
    BLE.setDeviceName(BLE_NAME);
    BLE.setAdvertisedService(enforcerService);
    enforcerService.addCharacteristic(predChar);
    enforcerService.addCharacteristic(verdictChar);
    enforcerService.addCharacteristic(gyroChar);
    BLE.addService(enforcerService);
    predChar.writeValue("BOOT");
    verdictChar.writeValue("INFO|READY");
    BLE.setEventHandler(BLEDisconnected, onBleDisconnected);
    BLE.setAdvertisingInterval(32);                 // advertise every 20 ms (default is 100 ms)
    BLE.setConnectionInterval(0x0018, 0x0030);      // 30 ms to 60 ms between link events
    BLE.advertise();
}

static void updateBleState() {
    BLEDevice central = BLE.central();
    bleActive = (central && central.connected());
    if (USE_LEDS) digitalWrite(LED_BUILTIN, bleActive ? HIGH : LOW);
}

static void bleSend(BLEStringCharacteristic &c, const String &s) {
    if (bleActive && c.subscribed()) {
        c.writeValue(s.length() > 20 ? s.substring(0, 20) : s);
    }
}

/* ===================== IMU + orientation-independent math ================== */
static float up[3]    = {0, 0, 1};   // unit "up" vector in board axes
static float aRef[3]  = {0, 0, 1};   // accel vector at rest (g)
static float gBias[3] = {0, 0, 0};   // gyro bias (deg/s)

static bool readIMU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
    if (IMU.accelerationAvailable() && IMU.gyroscopeAvailable()) {
        IMU.readAcceleration(ax, ay, az);
        IMU.readGyroscope(gx, gy, gz);
        return true;
    }
    return false;
}

// Averages the IMU while the car is still: finds "up" (gravity) and gyro bias.
// Works for an upright / leaning board, whichever axis gravity falls on.
static bool calibrateRest(uint32_t ms) {
    float a[3] = {0, 0, 0}, g[3] = {0, 0, 0};
    int n = 0;
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        BLE.poll();
        feedWdt();
        float ax, ay, az, gx, gy, gz;
        if (readIMU(ax, ay, az, gx, gy, gz)) {
            a[0] += ax; a[1] += ay; a[2] += az;
            g[0] += gx; g[1] += gy; g[2] += gz;
            n++;
        }
    }
    if (n < 5) return false;
    for (int i = 0; i < 3; i++) { a[i] /= n; g[i] /= n; }
    float m = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    if (m < 0.5f) return false;
    for (int i = 0; i < 3; i++) { aRef[i] = a[i]; up[i] = a[i] / m; gBias[i] = g[i]; }
    return true;
}

// Rotation rate about the vertical axis; positive = counter-clockwise from above (left turn)
static float yawRate(float gx, float gy, float gz) {
    return YAW_SIGN * ((gx - gBias[0]) * up[0] + (gy - gBias[1]) * up[1] + (gz - gBias[2]) * up[2]);
}

// Motion meter: how much the accel/gyro readings shake around a slowly moving baseline.
// Independent of how the board is mounted or tilted. update() returns true when the
// SENSITIVE limits are exceeded; rmsA / rmsW can be compared with other limits by the caller.
struct MotionMeter {
    float baseA[3], baseW[3];
    float eA, eW, rmsA, rmsW;
    bool  init;
    void reset() { init = false; eA = 0; eW = 0; rmsA = 0; rmsW = 0; }
    bool update(float ax, float ay, float az, float gx, float gy, float gz, float dt) {
        if (!init) {
            baseA[0] = ax; baseA[1] = ay; baseA[2] = az;
            baseW[0] = gx; baseW[1] = gy; baseW[2] = gz;
            init = true;
            return false;
        }
        float ab = dt / MOTION_BASE_TAU; if (ab > 1.0f) ab = 1.0f;
        float ae = dt / MOTION_E_TAU;    if (ae > 1.0f) ae = 1.0f;
        float a[3] = {ax, ay, az}, w[3] = {gx, gy, gz};
        float da2 = 0, dw2 = 0;
        for (int i = 0; i < 3; i++) {
            float d = a[i] - baseA[i]; da2 += d * d; baseA[i] += ab * d;
            float e = w[i] - baseW[i]; dw2 += e * e; baseW[i] += ab * e;
        }
        eA += ae * (da2 - eA);
        eW += ae * (dw2 - eW);
        rmsA = sqrtf(eA);
        rmsW = sqrtf(eW);
        return (rmsA > STOP_RMS_G) || (rmsW > STOP_RMS_DPS);
    }
};

/* ===================== Events / rule engine ================================ */
enum EvType { EV_PASS, EV_VIOL, EV_WARN, EV_INFO };

// Optional board LED flash (disabled by USE_LEDS = false). LEDs are active-low.
static void flashLed(int pin, uint32_t ms) {
    if (!USE_LEDS) return;
    digitalWrite(pin, LOW);
    uint32_t t0 = millis();
    while (millis() - t0 < ms) { BLE.poll(); feedWdt(); }
    digitalWrite(pin, HIGH);
}

// Serial gets the full text, BLE gets a short code: TYPE|CLASS|DETAIL (<=20 bytes)
static void emitEvent(int t, const char *cls, const char *detail, const char *humanText) {
    const char *ts = (t == EV_PASS) ? "PASS" : (t == EV_VIOL) ? "VIOL" : (t == EV_WARN) ? "WARN" : "INFO";
    ei_printf("[%s] %s\r\n", ts, humanText);
    String code = String(ts) + "|" + cls;
    if (detail && detail[0]) code += String("|") + detail;
    bleSend(verdictChar, code);
    if (t == EV_VIOL)      flashLed(LEDR, 600);
    else if (t == EV_PASS) flashLed(LEDG, 600);
}

// Called when a driver obeyed a sign. Normally nothing is reported to the fleet manager;
// a quiet "INFO|<sign>|OK" tells the dashboard to go back to standby.
static void reportObeyed(const char *cls, const char *text) {
    if (REPORT_COMPLIANCE) emitEvent(EV_PASS, cls, "OK", text);
    else                   emitEvent(EV_INFO, cls, "OK", text);
}

static void runStopWindow() {
    emitEvent(EV_INFO, "STOP", "WATCH", "STOP sign confirmed - verifying the vehicle stops for 5 s...");

    MotionMeter mm;
    mm.reset();

    // Phase 1: wait until the car is quiet for STOP_SETTLE_MS (sensitive limits)
    uint32_t t0 = millis(), prev = t0, quietStart = 0;
    bool stopped = false;
    while (millis() - t0 < STOP_APPROACH_MS) {
        BLE.poll();
        feedWdt();
        float ax, ay, az, gx, gy, gz;
        if (!readIMU(ax, ay, az, gx, gy, gz)) continue;
        uint32_t now = millis();
        float dt = (now - prev) / 1000.0f;
        prev = now;
        bool moving = mm.update(ax, ay, az, gx, gy, gz, dt);
        if (!moving) {
            if (quietStart == 0) quietStart = now;
            if (now - quietStart >= STOP_SETTLE_MS) { stopped = true; break; }
        } else {
            quietStart = 0;
        }
    }
    if (!stopped) {
        ei_printf("STOP result: never came to rest\r\n");
        emitEvent(EV_VIOL, "STOP", "NOSTOP", "Driver VIOLATED the STOP sign (did not stop).");
        return;
    }

    // Phase 2: hold. A real push is strong AND lasts; a table tap fades quickly.
    uint32_t holdStart = millis(), pushMs = 0, peakPushMs = 0;
    prev = holdStart;
    float maxA = 0, maxW = 0;
    while (millis() - holdStart < STOP_HOLD_MS) {
        BLE.poll();
        feedWdt();
        float ax, ay, az, gx, gy, gz;
        if (!readIMU(ax, ay, az, gx, gy, gz)) continue;
        uint32_t now = millis();
        float dt = (now - prev) / 1000.0f;
        uint32_t dms = now - prev;
        prev = now;
        mm.update(ax, ay, az, gx, gy, gz, dt);
        if (mm.rmsA > maxA) maxA = mm.rmsA;
        if (mm.rmsW > maxW) maxW = mm.rmsW;
        bool hard = (mm.rmsA > STOP_HARD_G) || (mm.rmsW > STOP_HARD_DPS);
        if (hard) pushMs += dms;                                // fills while shaking hard
        else      pushMs = (pushMs > dms) ? (pushMs - dms) : 0; // drains while quiet
        if (pushMs > peakPushMs) peakPushMs = pushMs;
        if (pushMs > STOP_PUSH_MS) break;
    }
    unsigned long heldTenths = (millis() - holdStart + STOP_SETTLE_MS) / 100UL;
    ei_printf("STOP result: held %lu.%lu s, push timer peak %lu ms (limit %lu ms)\r\n",
              heldTenths / 10UL, heldTenths % 10UL, (unsigned long)peakPushMs, (unsigned long)STOP_PUSH_MS);
    ei_printf("STOP motion: max accel %.4f g (push limit %.3f), max gyro %.2f dps (push limit %.1f)\r\n",
              maxA, STOP_HARD_G, maxW, STOP_HARD_DPS);

    if (pushMs > STOP_PUSH_MS) {
        char det[20];
        snprintf(det, sizeof(det), "SHORT:%lu.%lu", heldTenths / 10UL, heldTenths % 10UL);
        emitEvent(EV_VIOL, "STOP", det, "Driver VIOLATED the STOP sign (moved before 5 s).");
    } else {
        reportObeyed("STOP", "Driver obeyed the STOP sign (stopped >= 5 s).");
    }
}

static void runTurnWindow() {
    emitEvent(EV_INFO, "TURN LEFT", "WATCH", "TURN LEFT sign confirmed - tracking the vehicle's turn...");
    // No recalibration here: the car may be moving. The start-up reference is used.
    float yaw = 0;
    int verdict = 0;                       // +1 turned left, -1 turned right, 0 nothing
    uint32_t t0 = millis(), last = t0, lastTx = 0;
    while (millis() - t0 < TURN_WINDOW_MS) {
        BLE.poll();
        feedWdt();
        float ax, ay, az, gx, gy, gz;
        if (!readIMU(ax, ay, az, gx, gy, gz)) continue;
        uint32_t now = millis();
        float dt = (now - last) / 1000.0f;
        last = now;
        float r = yawRate(gx, gy, gz);
        if (fabsf(r) > TURN_DEADBAND) yaw += r * dt;     // stopping adds nothing
        if (bleActive && gyroChar.subscribed() && (now - lastTx) >= GYRO_TX_MS) {
            int16_t pkt[2];
            pkt[0] = (int16_t)constrain(r * 10.0f, -32000, 32000);     // rate, 0.1 dps units
            pkt[1] = (int16_t)constrain(yaw * 10.0f, -32000, 32000);   // yaw, 0.1 deg units
            gyroChar.writeValue((uint8_t *)pkt, 4);
            lastTx = now;
        }
        if (yaw >  TURN_PASS_DEG) { verdict = 1;  break; }
        if (yaw < -TURN_PASS_DEG) { verdict = -1; break; }
    }
    ei_printf("TURN result: yaw = %.1f deg\r\n", yaw);
    if (verdict < 0) {
        emitEvent(EV_VIOL, "TURN LEFT", "RIGHT", "Driver VIOLATED TURN LEFT (turned right).");
    } else if (verdict > 0) {
        reportObeyed("TURN LEFT", "Driver obeyed TURN LEFT.");
    } else {
        reportObeyed("TURN LEFT", "No turn detected in the window - not reported.");
    }
}

static void handleSign(const String &cls) {
    if (cls == LBL_HUMP) {
        emitEvent(EV_WARN, "HUMP", "", "Be vigilant: road hump ahead. Reduce speed.");
    } else if (cls == LBL_STOP) {
        runStopWindow();
    } else if (cls == LBL_LEFT) {
        runTurnWindow();
    }
}

/* ===================== Classification + decision =========================== */
static float probs[EI_CLASSIFIER_LABEL_COUNT];   // latest raw per-picture probabilities
static float score[EI_CLASSIFIER_LABEL_COUNT];   // decision scores (window average or weighted average)
static float hist[WIN][EI_CLASSIFIER_LABEL_COUNT]; // last WIN pictures (mode 1)
static int      histCount = 0, histPos = 0;
static int      framesSeen = 0;
static int      settleLeft = 0;
static int      lastLuma = -1;
static int      lastFiredIdx = -1;               // class index of the sign that last fired (-1 = none)
static int      descentIdx = -1;                 // class index of "SteepDescent" (ignored)
static int      bgIdx = -1, stopIdx = -1, humpIdx = -1, leftIdx = -1;
static float    redPct = 0, bluePct = 0;         // colour content of the last picture (%)
static uint32_t lastFiredAt = 0;                 // when it last fired / repeated
static uint32_t cooldownUntil = 0;
static bool     verbose = false;
static uint32_t tCapMs = 0, tInfMs = 0;

// Measures how much red and blue the last picture contains (every 2nd pixel, 2nd row)
static void measureColors() {
    int red = 0, blue = 0, n = 0;
    const int W = EI_CLASSIFIER_INPUT_WIDTH, H = EI_CLASSIFIER_INPUT_HEIGHT;
    for (int y = 0; y < H; y += 2) {
        for (int x = 0; x < W; x += 2) {
            size_t i = ((size_t)y * W + x) * 2;
            uint16_t p = (snapshot_buf[i] << 8) | snapshot_buf[i + 1];
            int r = ((p >> 11) & 0x1f) << 3;
            int g = ((p >> 5) & 0x3f) << 2;
            int b = (p & 0x1f) << 3;
            if (r > 110 && r > (g * 16) / 10 && r > (b * 16) / 10) red++;
            if (b > 90  && b > (r * 15) / 10 && b > (g * 11) / 10) blue++;
            n++;
        }
    }
    redPct  = (n > 0) ? (100.0f * red  / n) : 0;
    bluePct = (n > 0) ? (100.0f * blue / n) : 0;
}

// A sign without enough of its colour cannot be a sign: move its probability to Background
static void applyColorGate() {
    measureColors();
    if (!USE_COLOR_CHECK) return;
    float moved = 0;
    if (stopIdx >= 0 && redPct  < MIN_RED_STOP_PCT)  { moved += probs[stopIdx]; probs[stopIdx] = 0; }
    if (humpIdx >= 0 && redPct  < MIN_RED_HUMP_PCT)  { moved += probs[humpIdx]; probs[humpIdx] = 0; }
    if (leftIdx >= 0 && bluePct < MIN_BLUE_LEFT_PCT) { moved += probs[leftIdx]; probs[leftIdx] = 0; }
    if (bgIdx >= 0) probs[bgIdx] += moved;
}

static bool classifyOnce() {
    if (!ei_camera_init()) return false;

    uint32_t t0 = millis();
    if (!ei_camera_capture(EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT, snapshot_buf)) return false;
    tCapMs = millis() - t0;
    BLE.poll();                                   // serve the dashboard right after the capture

    ei::signal_t signal;
    signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
    signal.get_data = &ei_camera_cutout_get_data;

    ei_impulse_result_t result = { 0 };
    uint32_t t1 = millis();
    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, debug_nn);
    tInfMs = millis() - t1;
    BLE.poll();                                   // and right after the inference
    if (err != EI_IMPULSE_OK) {
        ei_printf("Failed to run impulse (%d)\r\n", err);
        return false;
    }
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) probs[i] = result.classification[i].value;

    // Steep Descent is not used: drop it and spread its share over the real classes
    if (IGNORE_DESCENT && descentIdx >= 0) {
        probs[descentIdx] = 0.0f;
        float sum = 0;
        for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) sum += probs[i];
        if (sum > 0.15f) {                        // too little left = junk picture, do not inflate
            for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) probs[i] /= sum;
        }
    }

    applyColorGate();                             // no red / blue in the picture = no sign
    return true;
}

// Mean brightness (green channel, 0..63) from a sparse sample of the cropped input
static int frameLuma() {
    uint32_t sum = 0, n = 0;
    size_t px = (size_t)EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
    for (size_t i = 0; i < px; i += 37) {
        uint16_t p = (snapshot_buf[2 * i] << 8) | snapshot_buf[2 * i + 1];
        sum += (p >> 5) & 0x3f;
        n++;
    }
    return (int)(sum / n);
}

// Empties the decision window: the next decision needs fresh pictures.
static void resetDecision() {
    framesSeen = 0;
    settleLeft = 0;
    histCount = 0;
    histPos = 0;
}

static void handleSerialCommands() {
    while (Serial.available() > 0) {
        char c = Serial.read();
        if      (c == 's') handleSign(LBL_STOP);
        else if (c == 't') handleSign(LBL_LEFT);
        else if (c == 'h') handleSign(LBL_HUMP);
        else if (c == 'v') { verbose = !verbose; ei_printf("verbose = %d\r\n", verbose ? 1 : 0); }
        else if (c == 'c') { ei_printf(calibrateRest(1500) ? "recalibrated\r\n" : "calibration failed\r\n"); }
        else if (c == 'i') {
            float ax, ay, az, gx, gy, gz;
            if (readIMU(ax, ay, az, gx, gy, gz)) {
                ei_printf("acc %.2f %.2f %.2f g | gyro %.1f %.1f %.1f dps | yawRate %.1f\r\n",
                          ax, ay, az, gx, gy, gz, yawRate(gx, gy, gz));
            }
        }
        else if (c == 'm') {
            // Live motion meter for 10 s: stay still, then tap / push, and read the numbers.
            ei_printf("Motion meter for 10 s - stay still, then tap or push...\r\n");
            MotionMeter mm;
            mm.reset();
            uint32_t t0 = millis(), prev = t0, lastPrint = t0;
            float maxA = 0, maxW = 0;
            while (millis() - t0 < 10000) {
                BLE.poll();
                feedWdt();
                float ax, ay, az, gx, gy, gz;
                if (!readIMU(ax, ay, az, gx, gy, gz)) continue;
                uint32_t now = millis();
                float dt = (now - prev) / 1000.0f;
                prev = now;
                bool mv = mm.update(ax, ay, az, gx, gy, gz, dt);
                if (mm.rmsA > maxA) maxA = mm.rmsA;
                if (mm.rmsW > maxW) maxW = mm.rmsW;
                if (now - lastPrint >= 250) {
                    lastPrint = now;
                    ei_printf("accel vib %.4f g | gyro vib %.2f dps | %s\r\n", mm.rmsA, mm.rmsW, mv ? "MOVING" : "still");
                }
            }
            ei_printf("max accel vib %.4f g, max gyro vib %.2f dps\r\n", maxA, maxW);
        }
        else if (c == 'p') {
            // Dump the last captured picture as hex so it can be viewed on a computer
            ei_printf("FRAME_START %d %d\r\n", EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT);
            size_t n = (size_t)EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT * 2;
            for (size_t i = 0; i < n; i++) {
                char b[4];
                snprintf(b, sizeof(b), "%02x", snapshot_buf[i]);
                Serial.print(b);
                if ((i % 64) == 63) { Serial.print("\r\n"); feedWdt(); }
            }
            ei_printf("\r\nFRAME_END\r\n");
        }
        resetDecision();
    }
}

/**
* @brief      Arduino setup function
*  Order: snapshot buffer -> IMU -> BLE -> camera (retries) -> warm-up picture -> watchdog
*/
void setup()
{
    Serial.begin(115200);
    // Wait for USB at most 2 s so the board still boots on a power bank
    uint32_t tw = millis();
    while (!Serial && (millis() - tw) < 2000);

    pinMode(LED_BUILTIN, OUTPUT);
    pinMode(LEDR, OUTPUT); pinMode(LEDG, OUTPUT); pinMode(LEDB, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);
    digitalWrite(LEDR, HIGH); digitalWrite(LEDG, HIGH); digitalWrite(LEDB, HIGH);   // all off

    ei_printf("AI Traffic Enforcer v16 (decision mode %d)\r\n", DECISION_MODE);
    ei_printf("Image resolution: %dx%d, classes: %d\r\n",
              EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT, (int)EI_CLASSIFIER_LABEL_COUNT);
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        ei_printf("\tclass %d: %s\r\n", (int)i, ei_classifier_inferencing_categories[i]);
        String nm = String(ei_classifier_inferencing_categories[i]);
        if      (nm == LBL_DESCENT)    descentIdx = (int)i;
        else if (nm == LBL_BACKGROUND) bgIdx      = (int)i;
        else if (nm == LBL_STOP)       stopIdx    = (int)i;
        else if (nm == LBL_HUMP)       humpIdx    = (int)i;
        else if (nm == LBL_LEFT)       leftIdx    = (int)i;
    }

    // 1) Snapshot buffer (already cropped to the model's input size)
    calculate_resize_dimensions(EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT,
                                &resize_col_sz, &resize_row_sz, &do_resize);
    if ((int)resize_col_sz < (int)EI_CLASSIFIER_INPUT_WIDTH || resize_row_sz != EI_CLASSIFIER_INPUT_HEIGHT) {
        ei_printf("ERR: unexpected camera geometry %dx%d for input %dx%d\r\n",
                  (int)resize_col_sz, (int)resize_row_sz, EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT);
        while (1) { delay(500); }
    }
    snapshot_mem = ei_malloc(EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT * 2 + 4);
    if (snapshot_mem == NULL) {
        ei_printf("ERR: failed to allocate snapshot buffer\r\n");
        while (1) { delay(500); }
    }
    snapshot_buf = (uint8_t *)DWORD_ALIGN_PTR((uintptr_t)snapshot_mem);
    ei_printf("Step 1 OK: snapshot buffer\r\n");

    // 2) Motion sensor
    ei_printf("Step 2: starting IMU...\r\n");
    if (!IMU.begin()) {
        ei_printf("ERR: IMU init failed\r\n");
        while (1) { delay(500); }
    }
    ei_printf("Step 2 OK: IMU\r\n");

    // 3) Bluetooth
    ei_printf("Step 3: starting BLE...\r\n");
    setupBLE();
    ei_printf("Step 3 OK: BLE\r\n");

    // 4) Camera (retries at 1 fps)
    {
        const int tryFps[6] = { 1, 1, 1, 1, 1, 1 };
        bool camOk = false;
        for (int a = 0; a < 6 && !camOk; a++) {
            camFps = tryFps[a];
            delay(300);
            camOk = ei_camera_init();
            if (!camOk) {
                Cam.end();
                ei_printf("camera retry %d (fps %d)\r\n", a + 1, camFps);
            }
        }
        if (!camOk) {
            ei_printf("ERR: camera init failed\r\n");
            while (1) { delay(500); }
        }
        ei_printf("Step 4 OK: camera at %d fps\r\n", camFps);
    }

    // Warm-up picture: also reserves the camera's (small) working buffer once.
    if (!ei_camera_capture(EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT, snapshot_buf)) {
        ei_printf("ERR: warm-up capture failed (out of memory)\r\n");
        while (1) { delay(500); }
    }
    ei_printf("Step 4 OK: warm-up capture\r\n");

    ei_printf("Calibrating IMU - keep the car still for 2 s...\r\n");
    if (!calibrateRest(2000)) ei_printf("WARN: IMU calibration failed\r\n");

    ei_printf("READY. Cmds: s=STOP t=TURN LEFT h=HUMP v=verbose c=recalibrate i=IMU m=motion meter p=dump picture\r\n");
    if (WAIT_FOR_DASHBOARD) ei_printf("Waiting for the dashboard to connect before taking pictures.\r\n");

    startWatchdog();                                  // last step: from here a freeze restarts the board
    if (USE_WATCHDOG) ei_printf("Watchdog on (%lu s).\r\n", (unsigned long)WDT_TIMEOUT_S);
}

/**
* @brief      Main loop: wait for dashboard -> capture -> classify -> decision -> rules
*/
void loop()
{
    feedWdt();
    updateBleState();
    BLE.poll();
    handleSerialCommands();

    // --- dashboard-first start: stay fast and idle until the dashboard is connected and set up
    static bool wasActive = false;
    static uint32_t connectedAt = 0;
    if (bleActive && !wasActive) { connectedAt = millis(); resetDecision(); }
    wasActive = bleActive;

    if (WAIT_FOR_DASHBOARD) {
        if (!bleActive) {
            static uint32_t lastMsg = 0;
            if (millis() - lastMsg > 5000) {
                lastMsg = millis();
                ei_printf("Waiting for the dashboard to connect...\r\n");
            }
            BLE.poll();
            delay(5);
            return;
        }
        if (millis() - connectedAt < CONNECT_SETTLE_MS) {
            BLE.poll();
            delay(2);
            return;
        }
    }

    if (!classifyOnce()) {
        delay(50);
        return;
    }

    // --- scene-change detection: restart the window when the picture changes a lot
    int luma = frameLuma();
    if (LUMA_RESET && lastLuma >= 0 && abs(luma - lastLuma) > LUMA_JUMP) {
        resetDecision();
        settleLeft = SETTLE_FRAMES;
    }
    lastLuma = luma;
    if (settleLeft > 0) {
        settleLeft--;
        ei_printf("(settling, luma=%d)\r\n", luma);
        return;
    }

    // --- update the decision scores
    if (DECISION_MODE == 1) {
        // plain average of the last WIN pictures
        for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) hist[histPos][i] = probs[i];
        histPos = (histPos + 1) % WIN;
        if (histCount < WIN) histCount++;
        framesSeen = histCount;
        for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
            float s = 0;
            for (int k = 0; k < histCount; k++) s += hist[k][i];
            score[i] = s / histCount;
        }
    } else {
        // weighted running average (newest picture counts most)
        for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
            score[i] = (framesSeen == 0) ? probs[i] : (1.0f - ALPHA) * score[i] + ALPHA * probs[i];
        }
        framesSeen++;
    }

    int top = 0;
    for (int i = 1; i < EI_CLASSIFIER_LABEL_COUNT; i++) if (score[i] > score[top]) top = i;
    int second = (top == 0) ? 1 : 0;
    for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) if (i != top && score[i] > score[second]) second = i;

    // votes: in how many window pictures was 'top' the highest class? (mode 1 only)
    int votes = 0;
    if (DECISION_MODE == 1) {
        for (int k = 0; k < histCount; k++) {
            int b = 0;
            for (int i = 1; i < EI_CLASSIFIER_LABEL_COUNT; i++) if (hist[k][i] > hist[k][b]) b = i;
            if (b == top) votes++;
        }
    }

    String tl = String(ei_classifier_inferencing_categories[top]);
    ei_printf("TOP %s %.2f (2nd %s %.2f) n=%d votes=%d cap=%lums inf=%lums luma=%d red=%.1f%% blue=%.1f%%\r\n",
              tl.c_str(), score[top], ei_classifier_inferencing_categories[second], score[second],
              framesSeen, votes, (unsigned long)tCapMs, (unsigned long)tInfMs, luma, redPct, bluePct);
    if (verbose) {
        for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
            ei_printf("   %-16s raw %.2f  avg %.2f\r\n", ei_classifier_inferencing_categories[i], probs[i], score[i]);
        }
    }
    bleSend(predChar, tl + ":" + String(score[top], 2));

    // --- re-arm: the sign that fired has clearly left the view
    if (lastFiredIdx >= 0 && score[lastFiredIdx] < REARM_SCORE) lastFiredIdx = -1;

    if (tl == LBL_BACKGROUND || tl == LBL_DESCENT) return;

    bool isWarn = (tl == LBL_HUMP);
    bool action = (tl == LBL_STOP || tl == LBL_LEFT);

    bool confirmed;
    if (DECISION_MODE == 1) {
        float floorv = action ? FLOOR_ACTION : FLOOR_WARN;
        confirmed = (framesSeen >= MIN_FRAMES) &&
                    (score[top] >= floorv) &&
                    ((score[top] - score[second]) >= WIN_MARGIN) &&
                    (votes >= MIN_VOTES);
    } else {
        float thr = action ? SCORE_ACTION : SCORE_WARN;
        confirmed = (framesSeen >= MIN_FRAMES) &&
                    (score[top] >= thr) &&
                    ((score[top] - score[second]) >= SCORE_MARGIN);
    }
    if (!confirmed) return;

    if (top == lastFiredIdx) {
        // Same sign is still in view.
        if (isWarn && (millis() - lastFiredAt) >= WARN_REPEAT_MS) {
            handleSign(tl);                     // repeat the warning
            lastFiredAt = millis();
        } else if (action && ACTION_RECHECK) {
            handleSign(tl);                     // check STOP / TURN LEFT again
            lastFiredAt = millis();
            resetDecision();
        }
        return;
    }

    // A new sign: short pause after the previous one, then report it right away.
    if (millis() <= cooldownUntil) return;
    handleSign(tl);
    lastFiredIdx = top;
    lastFiredAt = millis();
    cooldownUntil = millis() + COOLDOWN_MS;
    resetDecision();
}

/**
 * @brief      Determine whether to resize and to which dimension
 */
int calculate_resize_dimensions(uint32_t out_width, uint32_t out_height, uint32_t *resize_col_sz, uint32_t *resize_row_sz, bool *do_resize)
{
    size_t list_size = 2;
    const ei_device_resize_resolutions_t list[list_size] = { {42,32}, {128,96} };

    // (default) conditions
    *resize_col_sz = EI_CAMERA_RAW_FRAME_BUFFER_COLS;
    *resize_row_sz = EI_CAMERA_RAW_FRAME_BUFFER_ROWS;
    *do_resize = false;

    for (size_t ix = 0; ix < list_size; ix++) {
        if ((out_width <= list[ix].width) && (out_height <= list[ix].height)) {
            *resize_col_sz = list[ix].width;
            *resize_row_sz = list[ix].height;
            *do_resize = true;
            break;
        }
    }

    return 0;
}

/**
 * @brief   Setup image sensor & start streaming
 */
bool ei_camera_init(void) {
    if (is_initialised) return true;

    if (!Cam.begin(QQVGA, RGB565, camFps)) { // VGA downsampled to QQVGA (OV7675)
        ei_printf("ERR: Failed to initialize camera\r\n");
        return false;
    }
    is_initialised = true;

    return true;
}

/**
 * @brief      Stop streaming of sensor data
 */
void ei_camera_deinit(void) {
    if (is_initialised) {
        Cam.end();
        is_initialised = false;
    }
}

/**
 * @brief      Capture a frame. readFrame() already resizes AND crops it to the
 *             model's input size (96x96), so no separate crop step is needed.
 */
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf)
{
    if (!is_initialised) {
        ei_printf("ERR: Camera is not initialized\r\n");
        return false;
    }

    if (!out_buf) {
        ei_printf("ERR: invalid parameters\r\n");
        return false;
    }

    // choose resize dimensions
    int res = calculate_resize_dimensions(img_width, img_height, &resize_col_sz, &resize_row_sz, &do_resize);
    if (res) {
        ei_printf("ERR: Failed to calculate resize dimensions (%d)\r\n", res);
        return false;
    }

    Cam.readFrame(out_buf); // captures image, resizes and crops
    if (!g_scratch_ok) return false;   // camera working buffer was missing: frame is not valid

    ei_camera_capture_out = out_buf;

    return true;
}

/**
 * @brief      Convert RGB565 raw camera buffer to RGB888 packed floats
 */
int ei_camera_cutout_get_data(size_t offset, size_t length, float *out_ptr) {
    size_t pixel_ix = offset * 2;
    size_t bytes_left = length;
    size_t out_ptr_ix = 0;

    // read byte for byte
    while (bytes_left != 0) {
        // grab the value and convert to r/g/b
        uint16_t pixel = (ei_camera_capture_out[pixel_ix] << 8) | ei_camera_capture_out[pixel_ix+1];
        uint8_t r, g, b;
        r = ((pixel >> 11) & 0x1f) << 3;
        g = ((pixel >> 5) & 0x3f) << 2;
        b = (pixel & 0x1f) << 3;

        // then convert to out_ptr format
        float pixel_f = (r << 16) + (g << 8) + b;
        out_ptr[out_ptr_ix] = pixel_f;

        // and go to the next pixel
        out_ptr_ix++;
        pixel_ix+=2;
        bytes_left--;
    }

    // and done!
    return 0;
}

// This include file works in the Arduino environment
// to define the Cortex-M intrinsics
#ifdef __ARM_FEATURE_SIMD32
#include <device.h>
#endif
// This needs to be < 16 or it won't fit. Cortex-M4 only has SIMD for signed multiplies
#define FRAC_BITS 14
#define FRAC_VAL (1<<FRAC_BITS)
#define FRAC_MASK (FRAC_VAL - 1)
//
// Resize
//
// Assumes that the destination buffer is dword-aligned
// Can be used to resize the image smaller or larger
// This algorithm uses bilinear interpolation - averages a 2x2 region to generate each new pixel
// supports 8 and 16-bit pixels
void resizeImage(int srcWidth, int srcHeight, uint8_t *srcImage, int dstWidth, int dstHeight, uint8_t *dstImage, int iBpp)
{
    uint32_t src_x_accum, src_y_accum; // accumulators and fractions for scaling the image
    uint32_t x_frac, nx_frac, y_frac, ny_frac;
    int x, y, ty, tx;

    if (iBpp != 8 && iBpp != 16)
        return;
    src_y_accum = FRAC_VAL/2; // start at 1/2 pixel in to account for integer downsampling which might miss pixels
    const uint32_t src_x_frac = (srcWidth * FRAC_VAL) / dstWidth;
    const uint32_t src_y_frac = (srcHeight * FRAC_VAL) / dstHeight;
    const uint32_t r_mask = 0xf800f800;
    const uint32_t g_mask = 0x07e007e0;
    const uint32_t b_mask = 0x001f001f;
    uint8_t *s, *d;
    uint16_t *s16, *d16;
    uint32_t x_frac2, y_frac2; // for 16-bit SIMD
    for (y=0; y < dstHeight; y++) {
        ty = src_y_accum >> FRAC_BITS; // src y
        y_frac = src_y_accum & FRAC_MASK;
        src_y_accum += src_y_frac;
        ny_frac = FRAC_VAL - y_frac; // y fraction and 1.0 - y fraction
        y_frac2 = ny_frac | (y_frac << 16); // for M4/M4 SIMD
        s = &srcImage[ty * srcWidth];
        s16 = (uint16_t *)&srcImage[ty * srcWidth * 2];
        d = &dstImage[y * dstWidth];
        d16 = (uint16_t *)&dstImage[y * dstWidth * 2];
        src_x_accum = FRAC_VAL/2; // start at 1/2 pixel in to account for integer downsampling which might miss pixels
        if (iBpp == 8) {
        for (x=0; x < dstWidth; x++) {
            uint32_t tx, p00,p01,p10,p11;
            tx = src_x_accum >> FRAC_BITS;
            x_frac = src_x_accum & FRAC_MASK;
            nx_frac = FRAC_VAL - x_frac; // x fraction and 1.0 - x fraction
            x_frac2 = nx_frac | (x_frac << 16);
            src_x_accum += src_x_frac;
            p00 = s[tx]; p10 = s[tx+1];
            p01 = s[tx+srcWidth]; p11 = s[tx+srcWidth+1];
    #ifdef __ARM_FEATURE_SIMD32
            p00 = __SMLAD(p00 | (p10<<16), x_frac2, FRAC_VAL/2) >> FRAC_BITS; // top line
            p01 = __SMLAD(p01 | (p11<<16), x_frac2, FRAC_VAL/2) >> FRAC_BITS; // bottom line
            p00 = __SMLAD(p00 | (p01<<16), y_frac2, FRAC_VAL/2) >> FRAC_BITS; // combine
    #else // generic C code
            p00 = ((p00 * nx_frac) + (p10 * x_frac) + FRAC_VAL/2) >> FRAC_BITS; // top line
            p01 = ((p01 * nx_frac) + (p11 * x_frac) + FRAC_VAL/2) >> FRAC_BITS; // bottom line
            p00 = ((p00 * ny_frac) + (p01 * y_frac) + FRAC_VAL/2) >> FRAC_BITS; // combine top + bottom
    #endif // Cortex-M4/M7
            *d++ = (uint8_t)p00; // store new pixel
        } // for x
        } // 8-bpp
        else
        { // RGB565
        for (x=0; x < dstWidth; x++) {
            uint32_t tx, p00,p01,p10,p11;
            uint32_t r00, r01, r10, r11, g00, g01, g10, g11, b00, b01, b10, b11;
            tx = src_x_accum >> FRAC_BITS;
            x_frac = src_x_accum & FRAC_MASK;
            nx_frac = FRAC_VAL - x_frac; // x fraction and 1.0 - x fraction
            x_frac2 = nx_frac | (x_frac << 16);
            src_x_accum += src_x_frac;
            p00 = __builtin_bswap16(s16[tx]); p10 = __builtin_bswap16(s16[tx+1]);
            p01 = __builtin_bswap16(s16[tx+srcWidth]); p11 = __builtin_bswap16(s16[tx+srcWidth+1]);
    #ifdef __ARM_FEATURE_SIMD32
            {
            p00 |= (p10 << 16);
            p01 |= (p11 << 16);
            r00 = (p00 & r_mask) >> 1; g00 = p00 & g_mask; b00 = p00 & b_mask;
            r01 = (p01 & r_mask) >> 1; g01 = p01 & g_mask; b01 = p01 & b_mask;
            r00 = __SMLAD(r00, x_frac2, FRAC_VAL/2) >> FRAC_BITS; // top line
            r01 = __SMLAD(r01, x_frac2, FRAC_VAL/2) >> FRAC_BITS; // bottom line
            r00 = __SMLAD(r00 | (r01<<16), y_frac2, FRAC_VAL/2) >> FRAC_BITS; // combine
            g00 = __SMLAD(g00, x_frac2, FRAC_VAL/2) >> FRAC_BITS; // top line
            g01 = __SMLAD(g01, x_frac2, FRAC_VAL/2) >> FRAC_BITS; // bottom line
            g00 = __SMLAD(g00 | (g01<<16), y_frac2, FRAC_VAL/2) >> FRAC_BITS; // combine
            b00 = __SMLAD(b00, x_frac2, FRAC_VAL/2) >> FRAC_BITS; // top line
            b01 = __SMLAD(b01, x_frac2, FRAC_VAL/2) >> FRAC_BITS; // bottom line
            b00 = __SMLAD(b00 | (b01<<16), y_frac2, FRAC_VAL/2) >> FRAC_BITS; // combine
            }
    #else // generic C code
            {
            r00 = (p00 & r_mask) >> 1; g00 = p00 & g_mask; b00 = p00 & b_mask;
            r10 = (p10 & r_mask) >> 1; g10 = p10 & g_mask; b10 = p10 & b_mask;
            r01 = (p01 & r_mask) >> 1; g01 = p01 & g_mask; b01 = p01 & b_mask;
            r11 = (p11 & r_mask) >> 1; g11 = p11 & g_mask; b11 = p11 & b_mask;
            r00 = ((r00 * nx_frac) + (r10 * x_frac) + FRAC_VAL/2) >> FRAC_BITS; // top line
            r01 = ((r01 * nx_frac) + (r11 * x_frac) + FRAC_VAL/2) >> FRAC_BITS; // bottom line
            r00 = ((r00 * ny_frac) + (r01 * y_frac) + FRAC_VAL/2) >> FRAC_BITS; // combine top + bottom
            g00 = ((g00 * nx_frac) + (g10 * x_frac) + FRAC_VAL/2) >> FRAC_BITS; // top line
            g01 = ((g01 * nx_frac) + (g11 * x_frac) + FRAC_VAL/2) >> FRAC_BITS; // bottom line
            g00 = ((g00 * ny_frac) + (g01 * y_frac) + FRAC_VAL/2) >> FRAC_BITS; // combine top + bottom
            b00 = ((b00 * nx_frac) + (b10 * x_frac) + FRAC_VAL/2) >> FRAC_BITS; // top line
            b01 = ((b01 * nx_frac) + (b11 * x_frac) + FRAC_VAL/2) >> FRAC_BITS; // bottom line
            b00 = ((b00 * ny_frac) + (b01 * y_frac) + FRAC_VAL/2) >> FRAC_BITS; // combine top + bottom
            }
    #endif // Cortex-M4/M7
            r00 = (r00 << 1) & r_mask;
            g00 = g00 & g_mask;
            b00 = b00 & b_mask;
            p00 = (r00 | g00 | b00); // re-combine color components
            *d16++ = (uint16_t)__builtin_bswap16(p00); // store new pixel
        } // for x
        } // 16-bpp
    } // for y
} /* resizeImage() */
//
// Crop (no longer used by the capture path - kept for reference)
//
void cropImage(int srcWidth, int srcHeight, uint8_t *srcImage, int startX, int startY, int dstWidth, int dstHeight, uint8_t *dstImage, int iBpp)
{
    uint32_t *s32, *d32;
    int x, y;

    if (startX < 0 || startX >= srcWidth || startY < 0 || startY >= srcHeight || (startX + dstWidth) > srcWidth || (startY + dstHeight) > srcHeight)
       return; // invalid parameters
    if (iBpp != 8 && iBpp != 16)
       return;

    if (iBpp == 8) {
      uint8_t *s, *d;
      for (y=0; y<dstHeight; y++) {
        s = &srcImage[srcWidth * (y + startY) + startX];
        d = &dstImage[(dstWidth * y)];
        x = 0;
        if ((intptr_t)s & 3 || (intptr_t)d & 3) { // either src or dst pointer is not aligned
          for (; x<dstWidth; x++) {
            *d++ = *s++; // have to do it byte-by-byte
          }
        } else {
          // move 4 bytes at a time if aligned or alignment not enforced
          s32 = (uint32_t *)s;
          d32 = (uint32_t *)d;
          for (; x<dstWidth-3; x+= 4) {
            *d32++ = *s32++;
          }
          // any remaining stragglers?
          s = (uint8_t *)s32;
          d = (uint8_t *)d32;
          for (; x<dstWidth; x++) {
            *d++ = *s++;
          }
        }
      } // for y
    } // 8-bpp
    else
    {
      uint16_t *s, *d;
      for (y=0; y<dstHeight; y++) {
        s = (uint16_t *)&srcImage[2 * srcWidth * (y + startY) + startX * 2];
        d = (uint16_t *)&dstImage[(dstWidth * y * 2)];
        x = 0;
        if ((intptr_t)s & 2 || (intptr_t)d & 2) { // either src or dst pointer is not aligned
          for (; x<dstWidth; x++) {
            *d++ = *s++; // have to do it 16-bits at a time
          }
        } else {
          // move 4 bytes at a time if aligned or alignment no enforced
          s32 = (uint32_t *)s;
          d32 = (uint32_t *)d;
          for (; x<dstWidth-1; x+= 2) { // we can move 2 pixels at a time
            *d32++ = *s32++;
          }
          // any remaining stragglers?
          s = (uint16_t *)s32;
          d = (uint16_t *)d32;
          for (; x<dstWidth; x++) {
            *d++ = *s++;
          }
        }
      } // for y
    } // 16-bpp case
} /* cropImage() */

#if !defined(EI_CLASSIFIER_SENSOR) || EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_CAMERA
#error "Invalid model for current sensor"
#endif

// OV767X camera library override
#include <Arduino.h>
#include <Wire.h>

#define digitalPinToBitMask(P) (1 << (digitalPinToPinName(P) % 32))
#define portInputRegister(P) ((P == 0) ? &NRF_P0->IN : &NRF_P1->IN)

// Only the first 2 camera lines of every 5-line block are stored: the resize
// below only ever reads lines 0 and 1 of each block (same pixels as before).
#define STORE_ROWS 2

//
// OV7675::begin()
//
int OV7675::begin(int resolution, int format, int fps)
{
    pinMode(OV7670_VSYNC, INPUT);
    pinMode(OV7670_HREF, INPUT);
    pinMode(OV7670_PLK, INPUT);
    pinMode(OV7670_XCLK, OUTPUT);

    vsyncPort = portInputRegister(digitalPinToPort(OV7670_VSYNC));
    vsyncMask = digitalPinToBitMask(OV7670_VSYNC);
    hrefPort = portInputRegister(digitalPinToPort(OV7670_HREF));
    hrefMask = digitalPinToBitMask(OV7670_HREF);
    pclkPort = portInputRegister(digitalPinToPort(OV7670_PLK));
    pclkMask = digitalPinToBitMask(OV7670_PLK);

    // init driver to use full image sensor size
    bool ret = OV767X::begin(VGA, format, fps);
    width = OV767X::width(); // full sensor width
    height = OV767X::height(); // full sensor height
    bytes_per_pixel = OV767X::bytesPerPixel();
    bytes_per_row = width * bytes_per_pixel; // each pixel is 2 bytes
    resize_height = 1;                       // one output line per 5-line block

    // keep an already-allocated working buffer across re-initialisations
    if (buf_mem == NULL) raw_buf = NULL;
    intrp_buf = NULL;

    return ret;
} /* OV7675::begin() */

// Working buffer = STORE_ROWS camera lines + 1 resized line. Allocated ONCE and kept.
int OV7675::allocate_scratch_buffs()
{
    buf_rows = height / resize_row_sz * resize_height;                 // 5 lines per block
    buf_size = bytes_per_row * STORE_ROWS + resize_col_sz * 2;         // about 2.8 KB

    if (buf_mem == NULL) {
        buf_mem = ei_malloc(buf_size + 8);
        if (buf_mem == NULL) {
            ei_printf("failed to create buf_mem\r\n");
            return -1;
        }
    }
    raw_buf = (uint8_t *)DWORD_ALIGN_PTR((uintptr_t)buf_mem);

    return 0;
}

int OV7675::deallocate_scratch_buffs()
{
    return 0;   // keep the buffer allocated
}

//
// OV7675::readFrame()
//
// Captures one frame, resizes it to resize_col_sz x resize_row_sz and writes only the
// centre EI_CLASSIFIER_INPUT_WIDTH columns of every line into 'buffer' (centre crop).
//
void OV7675::readFrame(void* buffer)
{
    if (allocate_scratch_buffs() != 0) {   // never read into a missing buffer
        g_scratch_ok = false;
        return;
    }
    g_scratch_ok = true;

    uint8_t* out = (uint8_t*)buffer;
    const int outCols = EI_CLASSIFIER_INPUT_WIDTH;
    const int cropX = ((int)resize_col_sz - outCols) / 2;
    uint16_t* rowtmp = (uint16_t*)(raw_buf + (uint32_t)bytes_per_row * STORE_ROWS);

    // Wait for the frame-start pulse with interrupts ON (Bluetooth keeps running),
    // then lock in with interrupts OFF only for the actual frame read-out.
    for (;;) {
        while ((*vsyncPort & vsyncMask) == 0);    // wait for HIGH (interrupts enabled)
        noInterrupts();
        if ((*vsyncPort & vsyncMask) != 0) break; // still HIGH: safe to align to the frame start
        interrupts();                             // missed it, try the next frame
    }
    while ((*vsyncPort & vsyncMask) != 0);        // wait for LOW = frame start (interrupts off)

    int out_row = 0;
    for (int raw_height = 0; raw_height < height; raw_height += buf_rows) {
        // read one 5-line block (stores the first 2 lines)
        readBuf();

        // resize it to ONE output line (resize_col_sz pixels wide)
        resizeImage(width, buf_rows,
                    raw_buf,
                    resize_col_sz, resize_height,
                    (uint8_t*)rowtmp,
                    16);

        // copy the centre columns into the output image
        if (out_row < (int)resize_row_sz) {
            memcpy(out + (size_t)out_row * outCols * 2, rowtmp + cropX, (size_t)outCols * 2);
        }
        out_row++;
    }

    interrupts();

    deallocate_scratch_buffs();
} /* OV7675::readFrame() */

//
// OV7675::readBuf()
//
// Clocks through buf_rows camera lines, but only STORES the first STORE_ROWS of them.
//
void OV7675::readBuf()
{
    int offset = 0;

    uint32_t ulPin = 33; // P1.xx set of GPIO is in 'pin' 32 and above
    NRF_GPIO_Type * port;

    port = nrf_gpio_pin_port_decode(&ulPin);

    for (int i = 0; i < buf_rows; i++) {
        const bool store = (i < STORE_ROWS);

        // rising edge indicates start of line
        while ((*hrefPort & hrefMask) == 0); // wait for HIGH

        for (int col = 0; col < bytes_per_row; col++) {
            // rising edges clock each data byte
            while ((*pclkPort & pclkMask) != 0); // wait for LOW

            if (store) {
                uint32_t in = port->IN; // read all bits in parallel

                in >>= 2; // place bits 0 and 1 at the "bottom" of the register
                in &= 0x3f03; // isolate the 8 bits we care about
                in |= (in >> 6); // combine the upper 6 and lower 2 bits

                raw_buf[offset++] = in;
            }

            while ((*pclkPort & pclkMask) == 0); // wait for HIGH
        }

        while ((*hrefPort & hrefMask) != 0); // wait for LOW
    }
} /* OV7675::readBuf() */

