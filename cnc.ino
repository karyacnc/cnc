// =============================================================================
// CNC Controller untuk ESP8266 / ESP32
// Kontrol gerakan stepper motor dengan input shaping dan G-code parser
// =============================================================================

// =============================================================================
// SECTION 1: INCLUDES & PLATFORM DEFINITIONS
// =============================================================================

// Platform-specific includes
#if defined(ESP8266)
#include <ArduinoOTA.h>
#include <ESP8266WebServer.h>
#include <ESP8266WiFi.h>
#include <ESP8266HTTPClient.h>
#include <LittleFS.h>
#include <WebSocketsServer.h>
#elif defined(ESP32)
#include <ArduinoJson.h>
#include <ArduinoOTA.h>
#include <LittleFS.h>
#include <WebServer.h>
#include <WebSockets.h>
#include <WebSocketsServer.h>
#include <WiFi.h>
#include <HTTPClient.h>
#endif

// Common includes
#include "structures.h"
#include <ArduinoJson.h>

// ESP32 specific includes
#if defined(ESP32)
#include "driver/gpio.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_struct.h"
#endif

// -----------------------------------------------------------------------------
// Platform-specific Macros
// -----------------------------------------------------------------------------

// ISR attribute untuk ESP8266/ESP32
#if defined(ESP8266)
#define ISR_ATTR ICACHE_RAM_ATTR
#elif defined(ESP32)
#define ISR_ATTR IRAM_ATTR
#endif

// Definisi Direct Port Access (Fast GPIO)
// ESP8266 memiliki register hardware untuk mengontrol GPIO secara langsung.
// Menggunakan register ini jauh lebih cepat daripada fungsi digitalWrite().
// GPOS = GPIO Set Register (Menulis 1 ke bit tertentu membuat pin HIGH)
// GPOC = GPIO Clear Register (Menulis 1 ke bit tertentu membuat pin LOW)
// ESP32 menggunakan register berbeda.
#if defined(ESP8266)
#define GPOSet(mask) GPOS = (mask)
#define GPOClear(mask) GPOC = (mask)
#elif defined(ESP32)
#define GPOSet(mask) GPIO.out_w1ts = (mask)
#define GPOClear(mask) GPIO.out_w1tc = (mask)
#endif

// =============================================================================
// COMMON MACROS (harus tersedia sebelum digunakan)
// =============================================================================
#define sqr(x) ((x) * (x))

// =============================================================================
// SECTION 2: FORWARD DECLARATIONS
// =============================================================================

// -----------------------------------------------------------------------------
// UI Functions (external)
// -----------------------------------------------------------------------------
void ui_loop();
void initUI();
// float totalTime = 0.0;
// -----------------------------------------------------------------------------
// Motion Control Functions
// -----------------------------------------------------------------------------
void initShaper(AxisShaper *s, AxisConfig *cfg, int axis);
void addmove(float cf, float cx2, float cy2, float cz2, int toolPower, int g0, int rel, bool jog);
void prepareramp(int32_t bpos);
int stepgen();
void segmentloop();
void backforward();
void planner(int32_t h);
inline int32_t startmove();
void motionloop();
void resetShapers();
void updateRealPos();
float getBufferedDistance();
void flushJogBuffer();

// -----------------------------------------------------------------------------
// Job Management Functions
// -----------------------------------------------------------------------------
void processJob();
void startJob(String filename);
void stopJob();
void toggleJobPause();

// -----------------------------------------------------------------------------
// Manual Control Functions
// -----------------------------------------------------------------------------
void jogMulti(float distX, float distY, float distZ);
void startHoming(int axis);
void processHoming();
void homeAxisFromUI(int axis);
void resetAll();

// -----------------------------------------------------------------------------
// Homing Helper Functions
// -----------------------------------------------------------------------------
bool isEndstopTriggered();
void setupEndstopPin();

// -----------------------------------------------------------------------------
// Tool Control Functions
// -----------------------------------------------------------------------------
void setToolPower(int power);
void testLaser();

// -----------------------------------------------------------------------------
// Configuration Functions
// -----------------------------------------------------------------------------
void loadAxisConfig(JsonObject &axis, int axisIdx);
void writeConfigJson();
bool setGlobalSpeed(int speed);
int getGlobalSpeed();
bool loadAllConfig();

// -----------------------------------------------------------------------------
// Network & Server Functions
// -----------------------------------------------------------------------------
bool connectToWiFi();
void setupRoutes();
void setupAxisPins();
void broadcastPositionHistory();
void recordPosition();
void webSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length);
void sendJsonResponse(int code, const char *status, const char *message = nullptr, bool restart = false);

// -----------------------------------------------------------------------------
// Math Helper Functions
// -----------------------------------------------------------------------------
int32_t isqrt(int32_t x);
uint32_t fast_isqrt_esp8266(uint32_t V);


// -----------------------------------------------------------------------------
// Report Functions
// -----------------------------------------------------------------------------
String urlEncode(const String& str);
void reportJobComplete(const char* jobName, bool success);

// -----------------------------------------------------------------------------
// G-Code Parser Functions (external)
// -----------------------------------------------------------------------------
extern void parseNextGCodeSegments();
extern void previewJob(String filename);
extern bool openGxFile(String filepath);

// =============================================================================
// SECTION 3: GLOBAL VARIABLES (grouped by purpose)
// =============================================================================

// -----------------------------------------------------------------------------
// 3.1 Motion Control Variables
// -----------------------------------------------------------------------------

volatile uint32_t head = 0, tail = 0;    // Indeks head dan tail buffer
tmove moves[NUMBUFFER];                 // Array gerakan
volatile tmove * volatile m = 0;        // Pointer ke gerakan aktif
AxisShaper shapers[3];                  // Shaper untuk X, Y, Z

// Global Shaper Buffer - Struct of Arrays (SOA) layout
// Layout: [tick_index][axis] untuk cache locality yang lebih baik
// Hanya X dan Y yang pakai shaper buffer, Z langsung step tanpa buffer
// Hemat memory: 2 axis x SHAPER_BUFFER_SIZE x 2 bytes (bukan 3 axis)
uint16_t shaperBuffer[SHAPER_BUFFER_SIZE][2];

volatile uint32_t absTime = 0;          // Waktu absolut dalam tick
uint32_t lastRecordTime = 0;

// Step Event Buffer
volatile uint32_t sebhead = 0;          // Indeks head step event buffer
volatile uint32_t sebtail = 0;          // Indeks tail step event buffer
volatile uint32_t lebhead = 0;          // Indeks head laser event buffer
volatile uint32_t lebtail = 0;          // Indeks tail laser event buffer
volatile uint32_t stepEventBuffer[STEP_EVENT_BUFFER_SIZE];  // Buffer event step
volatile uint8_t laserEventBuffer[STEP_EVENT_BUFFER_SIZE * 2]; // Buffer laser pwm
bool shaper_enabled = false;


// Masker Bit untuk Fast GPIO (Direct Port Access)
uint32_t maskDir[3];
uint32_t maskToolPwm;
uint32_t maskToolOn;

// -----------------------------------------------------------------------------
// 3.2 Position & Planning Variables
// -----------------------------------------------------------------------------
volatile float cx1, cy1, cz1;           // Posisi G-code saat ini
float mmdis[NUMAXIS];                   // Jarak dalam mm setiap axis
float curru[5];                         // Vektor unit saat ini
float prevu[5];                         // Vektor unit sebelumnya
tmove *pcurr, *pprev;                   // Pointer gerakan saat ini dan sebelumnya

// Bresenham Variables
int32_t mcx[NUMAXIS];                   // Counter step setiap axis
int32_t bsdx[NUMAXIS];                  // Bresenham delta step
int8_t sx[NUMAXIS];                     // Arah step setiap axis
uint32_t fastaxis;                      // Axis dengan step terbanyak

// Ramp Variables
volatile int32_t s2, s4, s6;            // Panjang segmen ramp
volatile int32_t acup, acdn;            // Akselerasi naik dan turun
volatile int32_t V;                     // Kecepatan saat ini (scaled)
volatile int32_t a2;                    // Akselerasi squared
volatile int32_t Sdest;                 // Langkah tujuan segmen
volatile int32_t sg;                    // Status gerakan (0-4)

volatile int32_t va, vi, vc, ve;        // Kecepatan: actual, initial, cruise, end
volatile int32_t lV;                    // Kecepatan terakhir
volatile int32_t realV;                 // Kecepatan real

volatile uint32_t stepdiv2;             // Divisor step
volatile int32_t totalstep;             // Total step gerakan
volatile int32_t mctr;                  // Counter move
volatile bool isG0 = false;             // Flag G0
volatile bool isHoming = false;         // Flag homing

// -----------------------------------------------------------------------------
// 3.3 Backlash Compensation Variables
// -----------------------------------------------------------------------------
int8_t lastMoveDir[3] = {0, 0, 0};      // Tracking arah terakhir setiap axis untuk backlash

// -----------------------------------------------------------------------------
// 3.4 Homing Variables
// -----------------------------------------------------------------------------
enum HomingState {
  HOMING_IDLE = 0,
  HOMING_SEARCH = 1,    // Mencari endstop
  HOMING_PULLBACK = 2   // Pullback setelah endstop terdeteksi
};
HomingState homingState = HOMING_IDLE;
int homingQueue[4] = {-1, -1, -1, -1};  // Queue axis untuk di-home
int homingQueueIdx = 0;                 // Index queue saat ini
int homingCurrentAxis = -1;             // Axis yang sedang di-home
uint32_t homingTimeout = 0;             // Timeout untuk homing

// -----------------------------------------------------------------------------
// 3.5 Job Management Variables
// -----------------------------------------------------------------------------
extern File currentJobFile;
int progressPercent = 0;
extern size_t jobFileSize;
extern size_t jobBytesRead;
extern bool isParsingComplete;
extern bool isGxMode;
volatile bool jobRunning = false;
volatile bool jobPaused = false;
volatile bool shaperEmpty = false;
volatile bool stopping = false;

String currentJobFilename = "";
float G0Feed = 2000;                    // Feedrate default G0 (mm/min)
float G1Feed = 2000;                    // Feedrate default G1 (mm/min)

float JobX = 0;
float JobY = 0;
float JobZ = 0;

// Job Timing
uint32_t jobStartTime = 0;              // Waktu job dimulai (millis)
uint32_t lastJobDuration = 0;           // Durasi job terakhir yang selesai (ms)

// -----------------------------------------------------------------------------
// 3.6 Tool Control Variables
// -----------------------------------------------------------------------------
volatile int pwmValue = 0;              // Nilai PWM saat ini (0-255)
volatile int pwmAccumulator = 0;        // Accumulator untuk dither software PWM
volatile int currentSegmentPeakV = 50;  // Kecepatan referensi segment aktif (mm/min)
int currentToolPower = 0;               // Current tool power (S value dari G-code, 0-255)

volatile bool isTestLaser = false;
volatile uint32_t testingLaser = 0;

// -----------------------------------------------------------------------------
// Zero Cross Detection Variables
// -----------------------------------------------------------------------------
volatile bool zeroCrossDetected = false;   // Flag zero-cross terdeteksi
volatile uint32_t zeroCrossTime = 0;       // Waktu terakhir zero-cross dalam absTime ticks
volatile uint32_t toolOnAt = 0;            // Waktu (absTime) saat tool harus dinyalakan
volatile uint8_t zeroCrossTargetPower = 0; // Target power untuk zero-cross mode (0-255)

// Auto-calculated half-cycle ticks menggunakan exponential moving average
volatile uint32_t zcHalfCycleTicks = 625;  // Default 10ms @ 50Hz, auto-update
volatile uint32_t zcLastAbsTime = 0;       // Waktu ZC sebelumnya dalam absTime

// -----------------------------------------------------------------------------
// 3.6b Power-Fail Detection & State Save Variables
// -----------------------------------------------------------------------------
#define POWER_FAIL_THRESHOLD_MS 100        // Threshold 100ms tanpa ZC = mati PLN
#define POWER_FAIL_FILE "/powerfail.json"   // File untuk simpan state
volatile bool powerFailDetected = false;    // Flag power fail terdeteksi
volatile bool stateSaved = false;           // Flag state sudah disimpan
volatile bool forceStop = false;            // Flag emergency stop - ISR stop semua
int32_t lastZeroCrossTimeMs = 0;           // Waktu terakhir ZC dalam ms

// Resume state structure - hanya untuk simpan posisi mesin saat mati PLN
struct ResumeState {
  int32_t realStepX, realStepY, realStepZ;  // Step count untuk setiap axis
  float jobX, jobY, jobZ;                   // Posisi awal job (mm)
  bool valid;                               // Flag state valid
};
ResumeState resumeState = {0, 0, 0, 0.0f, 0.0f, 0.0f, false};
bool needResume = false;                    // Flag menandakan perlu resume posisi

// -----------------------------------------------------------------------------
// 3.7 Jog Control Variables
// -----------------------------------------------------------------------------
uint32_t lastJogTime = 0;               // Waktu terakhir jog (millis)
volatile uint32_t bufferFillStartTime = 0;
#define JOG_FLUSH_TIMEOUT 2000          // Hapus buffer jog setelah 2 detik tidak ada aktivitas

// -----------------------------------------------------------------------------
// 3.8 Network Variables
// -----------------------------------------------------------------------------
#if defined(ESP8266)
ESP8266WebServer server(80);
WebSocketsServer webSocket(81);
#elif defined(ESP32)
WebServer server(80);
WebSocketsServer webSocket = WebSocketsServer(81);
#endif

String wifiSSID = "usaha karya";
String wifiPassword = "45712319";
bool wifiConnected = false;
bool isAccessPoint = false;
const char *apSSID = nullptr;
const char *apPassword = "";

String staticIPPrefix = "192.168.1";
int staticIPLastOctet = 45;
bool useStaticIP = true;
IPAddress gateway(192, 168, 1, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress dns(192, 168, 1, 1);

char cncName[32] = "CNC Machine 1";
char cncIP[16] = "";

uint32_t lastPositionBroadcast = 0;

// Karyacnc Configuration
String karyacncIP = "";
String karyacncToken = "";
String karyacncReportId = "";

#if defined(ESP8266)
WiFiClient karyacncClient;
#elif defined(ESP32)
WiFiClient karyacncClient;
#endif

// -----------------------------------------------------------------------------
// 3.9 Configuration Variables
// -----------------------------------------------------------------------------
AxisConfig cfg[3] = {
    {200.0, 1000.0, 100.0, 55.0, 0.1, 0.0, 1, D6, D5, 0}, // X axis
    {60.0, 200.0, 190.0, 40.0, 0.1, 0.0, 1, D4, D7, 0},   // Y axis
    {50.0, 500.0, 80.0, 50.0, 0.1, 0.0, 0, D3, D0, 0}    // Z axis
};

MotionConfig motionCfg = {0.5, 10.0, false, true};
ToolConfig toolCfg = {D8, 255, 22, 100, 1, 0, false, false}; // pinPwm, pinToolOn, pinZeroCross, scale, mode, pwmMode, useZeroCross, invertToolOn
HomingConfig homingCfg = {D0, 100.0, 2.0};
SystemConfig systemCfg = {
    false, 2, 255, 1}; // broadcastPositionWhenJobRunning, motorStepPulseWidth, testLaserPower, testLaserTime

volatile int globalSpeed = 16;
int fixed_max_multiplier = 16;

StaticJsonDocument<2048> doc;

// -----------------------------------------------------------------------------
// 3.10 Pin Configuration
// -----------------------------------------------------------------------------
#ifdef ESP8266
int pinStep[3] = {D2, D6, D5};
int pinDir[3] = {D1, D7, D4};
#elif defined(ESP32)
int pinStep[3] = {IO15, IO2, IO0};
int pinDir[3] = {IO4, IO16, IO17};
#endif

// -----------------------------------------------------------------------------
// 3.11 Position History Variables
// -----------------------------------------------------------------------------
#define POSITION_HISTORY_SIZE 15
PositionRecord positionHistory[POSITION_HISTORY_SIZE];
int positionHistoryIndex = 0;

// -----------------------------------------------------------------------------
// 3.12 File Upload Variables
// -----------------------------------------------------------------------------
File fileU;

// -----------------------------------------------------------------------------
// 3.13 System Variables
// -----------------------------------------------------------------------------
const char *cpuType = CPU_TYPE;
bool canUseSerial = true;

#if defined(ESP32)
portMUX_TYPE cncMux = portMUX_INITIALIZER_UNLOCKED;
#endif

// -----------------------------------------------------------------------------
// 3.14 Math Helper Variables
// -----------------------------------------------------------------------------
static uint32_t last_root = 64;
static uint32_t last_sq = 64*64;
int mpower = 0;
uint32_t movedelay = 0;

// -----------------------------------------------------------------------------
// 3.15 LCD & Remote Variables (external - defined in ui.cpp)
// -----------------------------------------------------------------------------
extern int lcd_rst;
extern int lcd_sda;
extern int lcd_sda2;
extern int lcd_contrast;
extern int lcd_scl;
extern int lcd_addr;
extern int lcd_kind;

// -----------------------------------------------------------------------------
// 3.16 ISR Helper Variables
// -----------------------------------------------------------------------------
volatile uint8_t tPwm = 0;
volatile uint32_t lastEventTime = 0;
volatile uint32_t avgCycle = 0;

// =============================================================================
// SECTION 4: LOW-LEVEL MOTION (ISR)
// =============================================================================

// -----------------------------------------------------------------------------
// Push Step ke Shaper Buffer
// -----------------------------------------------------------------------------
// Alih-alih menggerakkan motor langsung, kita "mendorong" step ke masa depan
// dalam bentuk beberapa impulse.
// Contoh: ZV shaper memecah 1 step menjadi:
// - 56% segera
// - 44% delay sekian milidetik (sesuai frekuensi resonansi mesin)
#define addContrib(x) s->accumulator += x;
#define addContribSign(x)if (x < 0) s->signedAccum[0] -= x;\
    else s->signedAccum[1] += x;

// -----------------------------------------------------------------------------
// pushStep — Kurangi branch, cache pointer
// -----------------------------------------------------------------------------
ICACHE_RAM_ATTR void pushStep(int axis, int direction, uint8_t pwm) {
    AxisShaper * const s = &shapers[axis];

    if (LIKELY(axis < 2)) {
        // Push laser event — 1 per axis call, ini BENAR
        uint32_t lh = nextleb(lebhead);
        laserEventBuffer[lh] = pwm;
        SYNC_START_ISR();
        lebhead = lh;
        SYNC_END_ISR();
    }

    if (!shaper_enabled || (axis == 2)) {
        // Direct step — tanpa shaper
        int c = direction * SHAPER_SCALE;
        addContrib(c);
        if (LIKELY(axis < 2)) addContribSign(c);
        return;
    }

    // === Shaped path (X/Y only) ===
    const int8_t numImp = s->numImpulses;
    const Impulse * const imp = s->impulses;
    const uint32_t baseTime = absTime;

    // Impulse 0 — selalu delay=0, langsung
    int c0 = imp[0].weight * direction;
    addContrib(c0);
    if (axis < 2) addContribSign(c0);

    // Impulse 1..N — ke shaper buffer
    // Unroll untuk common cases (ZV=2, ZVD=3, EI=4)
    #define bufferContrib(c)if (c > 0) shaperBuffer[idx][axis] += (uint16_t)c;\
                else shaperBuffer[idx][axis] += (uint16_t)((-c) << 8);
    switch (numImp) {
        case 4: {
            int c = imp[3].weight;
            if (LIKELY(c != 0)) {
                c *= direction;
                uint32_t idx = (baseTime + imp[3].delay) & (SHAPER_BUFFER_SIZE - 1);
                bufferContrib(c);
            }
        }
        // fall through
        case 3: {
            int c = imp[2].weight;
            if (LIKELY(c != 0)) {
                c *= direction;
                uint32_t idx = (baseTime + imp[2].delay) & (SHAPER_BUFFER_SIZE - 1);
                bufferContrib(c);
            }
        }
        // fall through
        case 2: {
            int c = imp[1].weight;
            if (LIKELY(c != 0)) {
                c *= direction;
                uint32_t idx = (baseTime + imp[1].delay) & (SHAPER_BUFFER_SIZE - 1);
                bufferContrib(c);
            }
        }
        // fall through
        default:
            break;
    }
}


// -----------------------------------------------------------------------------
// Helper inline untuk menggerakkan axis di ISR
// -----------------------------------------------------------------------------
ICACHE_RAM_ATTR static inline uint32_t processAxisMoveInline(
    int axisIdx, uint32_t labsTime)
{
    AxisShaper * const ss = &shapers[axisIdx];

    // 1. Drain shaper buffer → accumulator + signedAccum
    if (LIKELY(shaper_enabled & (axisIdx < 2))) {
        uint32_t idx = labsTime & (SHAPER_BUFFER_SIZE - 1);
        uint16_t val = shaperBuffer[idx][axisIdx];

        if (UNLIKELY(val != 0)) {
            shaperBuffer[idx][axisIdx] = 0;

            uint32_t posW = val & 0xFF;
            uint32_t negW = val >> 8;

            ss->accumulator += (int32_t)(posW - negW);
            ss->signedAccum[1] += posW;
            ss->signedAccum[0] += negW;

        }
    }
    // Pop laser events — signedAccum tracks total impulses resolved
    // Unrolled: biasanya hanya 0-1 pop per tick
    // Tapi bisa >1 jika multiple impulses resolve di tick yang sama
    volatile int16_t *sa0 = &ss->signedAccum[0];
    volatile int16_t *sa1 = &ss->signedAccum[1];

    if (UNLIKELY(*sa0 >= SHAPER_SCALE)) {
        *sa0 -= SHAPER_SCALE;
        SYNC_START_ISR();
        lebtail = nextleb(lebtail);
        SYNC_END_ISR();
    }
    if (UNLIKELY(*sa1 >= SHAPER_SCALE)) {
        *sa1 -= SHAPER_SCALE;
        SYNC_START_ISR();
        lebtail = nextleb(lebtail);
        SYNC_END_ISR();
    }

    // 2. Accumulator → motor step (error diffusion dithering)
    int32_t acc = ss->accumulator;
    
    // // Branchless threshold check
    // // Mayoritas tick: |acc| < SHAPER_SCALE → no step → return 0
    // if (LIKELY((uint32_t)(acc + SHAPER_SCALE - 1) < 
    //                      (uint32_t)(2 * SHAPER_SCALE - 1))) {
    //     return 0;  // Fast path: no step needed
    // }

    // Slow path: step needed
    int8_t dir=0;
    if (UNLIKELY(acc >= SHAPER_SCALE)) {
        ss->accumulator = acc - SHAPER_SCALE;
        ss->realStep++;
        dir = 1;
    } else if (UNLIKELY(acc <= -SHAPER_SCALE)){
        ss->accumulator = acc + SHAPER_SCALE;
        ss->realStep--;
        dir = -1;
    }
    if (LIKELY(dir == 0)) return 0;
    // Set direction — hanya jika berubah
    if (UNLIKELY(dir != ss->lastDir)) {
        ss->lastDir = dir;
        if (UNLIKELY(pinDir[axisIdx] >= 16)) {
            digitalWrite(pinDir[axisIdx], dir > 0 ? HIGH : LOW);
        } else {
            if (dir > 0)
                GPOSet(maskDir[axisIdx]);
            else
                GPOClear(maskDir[axisIdx]);
        }
    }

    GPOSet(ss->stepMask);
    return ss->stepMask;
}
extern volatile bool isPreviewMode;

// -----------------------------------------------------------------------------
// Zero Cross Detection ISR
// -----------------------------------------------------------------------------
ISR_ATTR void zeroCrossISR() {
  if (!toolCfg.useZeroCross) return;
  
  zeroCrossDetected = true;
  lastZeroCrossTimeMs = millis(); // Catat waktu ZC untuk deteksi mati PLN
  
  // Update exponential moving average dari half-cycle ticks
  if (zcLastAbsTime > 0) {
    uint32_t delta = absTime - zcLastAbsTime;
    // Exponential moving average: avg = (avg + new) / 2
    zcHalfCycleTicks = (zcHalfCycleTicks + delta) >> 1;
  }
  zcLastAbsTime = absTime;
  
  // Jika mode zero-cross PWM aktif
  if (toolCfg.pwmMode == 2) {
    // Matikan tool saat zero-cross terdeteksi
    GPOClear(maskToolPwm);
    
    // Hitung kapan tool harus dinyalakan kembali
    // Power 255 = nyala segera (delay 0)
    // Power 0 = tidak pernah nyala dalam setengah siklus ini
    if (zeroCrossTargetPower > 0) {
      // Delay proportional dengan (255 - power)
      // Semakin kecil power, semakin lama delay
      uint32_t delayTicks = ((255 - zeroCrossTargetPower) * zcHalfCycleTicks) >> 8; // div 255 -> >> 8 approx
      if (delayTicks == 0) delayTicks = 1; // minimal delay 1 tick
      
      // Catat waktu nyala berikutnya dalam absTime ticks
      toolOnAt = absTime + delayTicks;
    } else {
      // Power = 0, tidak perlu nyala
      toolOnAt = 0;
    }
  }
}

// -----------------------------------------------------------------------------
// ISR Timer untuk input shaper
// -----------------------------------------------------------------------------
uint32_t lastEventOff=0;
ISR_ATTR void shaperISR() {
  uint32_t startCycles = 0;
#if defined(ESP32)
  startCycles = xthal_get_ccount();
#endif

  uint32_t labsTime=++absTime;

  // ----- Emergency Stop (Force Stop) -----
  // Jika forceStop flag di-set, bersihkan semua buffer dan hentikan aktivitas
  if (UNLIKELY(forceStop)) {
    // Bersihkan semua buffer
    sebhead = sebtail;  // Kosongkan step event buffer
    lebhead = lebtail;  // Kosongkan laser event buffer
    head = tail;        // Kosongkan motion buffer
    
    // Reset shaper accumulators
    for (int i = 0; i < 3; i++) {
      shapers[i].accumulator = 0;
      shapers[i].signedAccum[0] = 0;
      shapers[i].signedAccum[1] = 0;
    }
    
    // Matikan tool
    pwmValue = 0;
    GPOClear(maskToolPwm);
    if (toolCfg.pinToolOn < 255) {
      GPOClear(maskToolOn);
    }
    
    // Reset flags
    jobRunning = false;
    jobPaused = false;
    stopping = false;
    
    return;  // Keluar dari ISR
  }

  // ----- Step Event Consumption -----
  if (LIKELY(!sebempty)) {
      // Cache buffer read
      uint32_t lsebtail = sebtail;
      uint32_t event = stepEventBuffer[lsebtail];
      uint32_t eventTime = GET_EVENT_TIME(event);

      if (UNLIKELY((labsTime - lastEventTime) >= eventTime)) {
          lastEventTime = labsTime;
          lastEventOff = labsTime + eventTime + shapers[0].maxDelayTicks + shapers[1].maxDelayTicks; // if no next event, off at next tick
          
          sebtail = nextseb(lsebtail);

          uint8_t pwm = GET_EVENT_PWM(event);

          // Decode step bits — branchless extraction
          // Setiap axis: cek step bit, extract direction, call pushStep
          uint32_t ev = event;  // Local cache

          if (ev & (1 << STEP_EVENT_X_STEP_BIT)) {
              pushStep(0, (ev & (1 << STEP_EVENT_X_DIR_BIT)) ? 1 : -1, pwm);
          }
          if (ev & (1 << STEP_EVENT_Y_STEP_BIT)) {
              pushStep(1, (ev & (1 << STEP_EVENT_Y_DIR_BIT)) ? 1 : -1, pwm);
          }
          if (ev & (1 << STEP_EVENT_Z_STEP_BIT)) {
              pushStep(2, (ev & (1 << STEP_EVENT_Z_DIR_BIT)) ? 1 : -1, pwm);
          }
      }
  }
  uint32_t stepMask = processAxisMoveInline(0, labsTime);
  stepMask |= processAxisMoveInline(1, labsTime);
  stepMask |= processAxisMoveInline(2, labsTime);

  if (LIKELY(jobRunning || isPreviewMode)) {
    pwmValue = laserEventBuffer[lebtail];
  }

  // Update TOOLON pin state - High when PWM has value
  if (toolCfg.pinToolOn < 255) {
    bool shouldBeOn = (pwmValue > 0);
    if (toolCfg.invertToolOn) shouldBeOn = !shouldBeOn;
    if (shouldBeOn) {
      GPOSet(maskToolOn);
    } else {
      GPOClear(maskToolOn);
    }
  }
  if (UNLIKELY(toolCfg.mode == 1 && isTestLaser)) {
    // Gunakan selisih untuk handle overflow uint32_t dengan aman
    if ((int32_t)(labsTime - testingLaser) >= 0) {
      isTestLaser = false;
      pwmValue = 0;
    } else {
      pwmValue = systemCfg.testLaserPower;
    }
  }
  
  int apwmValue = pwmValue < 253 ? (pwmValue * toolCfg.scale) >> 10 : 255;
  
  // Check jika semua shaper buffer kosong (signedAccum semua 0)
  shaperEmpty = ((shapers[0].signedAccum[0] | shapers[0].signedAccum[1] |
                  shapers[1].signedAccum[0] | shapers[1].signedAccum[1] |
                  shapers[2].accumulator) == 0);
  bool preventFreeze = false;//(labsTime - lastEventOff) > 0;
  if ((jobRunning && (jobPaused || stopping || preventFreeze)) && shaperEmpty)
    apwmValue = 0;

  // PWM Output based on selected mode
  if (LIKELY(toolCfg.pwmMode == 1)) {
    // PWM Duty Cycle Mode - lower frequency, better for some laser PSUs
    static volatile uint8_t pwmCounter = 0;
    pwmCounter++;
    if (apwmValue == 0) {
      GPOClear(maskToolPwm);
    } else if (apwmValue >= 255) {
      GPOSet(maskToolPwm);
    } else {
      if (pwmCounter < apwmValue) {
        GPOSet(maskToolPwm);
      } else {
        GPOClear(maskToolPwm);
      }
    }
  } else if (toolCfg.pwmMode == 2) {
    // Zero Cross PWM Mode - untuk kontrol AC dengan zero-cross detection
    // Update target power untuk zeroCrossISR
    zeroCrossTargetPower = apwmValue;
    
    if (apwmValue == 0) {
      GPOClear(maskToolPwm);
    } else if (apwmValue >= 255) {
      GPOSet(maskToolPwm);
    } else {
      // Cek apakah sudah waktunya nyalakan tool
      // zeroCrossISR akan mematikan tool dan set toolOnAt saat ZC terdeteksi
      // Di sini kita nyalakan tool saat labsTime >= toolOnAt
      if (toolOnAt > 0 && (int32_t)(labsTime - toolOnAt) >= 0) {
        GPOSet(maskToolPwm);
        toolOnAt = 0; // Reset setelah nyala
      }
    }
  } else {
    // Dither Bresenham (Pulse Density Modulation) - default, high frequency
    pwmAccumulator += apwmValue;
    if (pwmAccumulator >= 255) {
      pwmAccumulator -= 255;
      GPOSet(maskToolPwm);
    } else {
      GPOClear(maskToolPwm);
    }
  }

   if (UNLIKELY(stepMask != 0)) {
    // delay before setting step pin low
    // delayMicroseconds(systemCfg.motorStepPulseWidth);
    int n=systemCfg.motorStepPulseWidth;
    while (n--){
        __asm__ volatile(
            "nop; nop; nop; nop; nop; nop; nop; nop;"
            "nop; nop; nop; nop; nop; nop; nop; nop;"
            "nop; nop; nop; nop; nop; nop; nop; nop;"
            "nop; nop; nop; nop; nop; nop; nop; nop;"
            "nop; nop; nop; nop; nop; nop; nop; nop;"
            "nop; nop; nop; nop; nop; nop; nop; nop;"
            "nop; nop; nop; nop; nop; nop; nop; nop;"
            "nop; nop; nop; nop; nop; nop; nop; nop;"
            "nop; nop; nop; nop; nop; nop; nop; nop;"
            "nop; nop; nop; nop; nop; nop; nop; nop;"
        );
    }
    GPOClear(stepMask);
  }

#if defined(ESP32)
  avgCycle = (avgCycle * 31 + (xthal_get_ccount() - startCycles)) >> 5;
#endif
}

// =============================================================================
// SECTION 5: MOTION PLANNER
// =============================================================================

// -----------------------------------------------------------------------------
// Helper inline untuk generate step event berdasarkan axis
// -----------------------------------------------------------------------------
// Precomputed — set sekali di setup atau compile time
static const uint32_t AXIS_STEP_BIT[3] = {
    (1 << STEP_EVENT_X_STEP_BIT),
    (1 << STEP_EVENT_Y_STEP_BIT),
    (1 << STEP_EVENT_Z_STEP_BIT)
};
static const uint32_t AXIS_DIR_BIT[3] = {
    (1 << STEP_EVENT_X_DIR_BIT),
    (1 << STEP_EVENT_Y_DIR_BIT),
    (1 << STEP_EVENT_Z_DIR_BIT)
};

inline void processAxisStep(int ix, uint32_t &event, int32_t totalstep) {
    if ((mcx[ix] -= bsdx[ix]) < 0) {
        mcx[ix] += totalstep;
        event |= AXIS_STEP_BIT[ix];
        if (sx[ix] > 0) event |= AXIS_DIR_BIT[ix];
    }
}
// =============================================================================
// SECTION 11: MATHEMATICS HELPERS
// =============================================================================
// Note: Macro 'sqr' sudah didefinisikan di SECTION 1

// -----------------------------------------------------------------------------
// Hitung akar kuadrat integer
// -----------------------------------------------------------------------------
int32_t isqrt(int32_t x) {
  if (x < 64*64)
    return 64;
  int32_t q = 1, r = 0;
  while ((q <<= 2) <= x) {
  }
  while (q >>= 2) {
    int32_t t;
    t = x - r - q;
    r >>= 1;
    if (t >= 0) {
      x = t;
      r += q;
    }
  }
  return r;
}

// -----------------------------------------------------------------------------
// Fast Integer Square Root (optimized for ESP8266)
// -----------------------------------------------------------------------------
uint32_t fast_isqrt_esp8266(uint32_t V) {
    if (V < 64*64) {
      last_root = 64;
      last_sq = 64*64;
      return last_root;
    }
    while (true) {
        uint32_t next_sq = last_sq + (last_root << 1) + 1;
        if (next_sq <= V) {
            last_sq = next_sq;
            last_root++;
        } else {
            break;
        }
    }

    while (last_sq > V) {
        last_sq = last_sq - (last_root << 1) + 1;
        last_root--;
    }

    return last_root;
}

// -----------------------------------------------------------------------------
// Generator step
// -----------------------------------------------------------------------------
static uint32_t lastError = 0;
inline int stepgen() {
  if (sg != 2 || lV != V) {
    lV = V;
    realV = fast_isqrt_esp8266((V += a2));
  }
  uint32_t fm = (globalSpeed > fixed_max_multiplier) ? fixed_max_multiplier : globalSpeed;
  if (fm == 0) fm = 1;

  uint32_t tm = (uint32_t)(((uint64_t)(stepdiv2 << 18)) / (realV * fm));
  tm=(tm+lastError);
  lastError = tm&255;
  uint32_t event = 0;
  // Unrolled loop untuk 3 axis - lebih cepat tanpa overhead loop
  processAxisStep(0, event, totalstep);
  processAxisStep(1, event, totalstep);
  processAxisStep(2, event, totalstep);

  event |= SET_EVENT_TIME((tm>>8) + movedelay);
  movedelay = 0;

  // Generate laser event hanya jika ada perubahan PWM
  int laserPwm = 0;
  if (toolCfg.mode == 0) {
    // Router mode: kirim PWM power (0-255)
    laserPwm = mpower;
  } else if (!isG0 && mpower > 0) {
    // Laser mode: kompensasi power berdasarkan kecepatan
    if (realV >= currentSegmentPeakV) {
      laserPwm = mpower;
    } else {
      laserPwm = (mpower * realV) / currentSegmentPeakV;
    }
    if (laserPwm < 1)
      laserPwm = 0;
  }
  event |= SET_EVENT_PWM(laserPwm);
  
  // Check buffer full before writing (with interrupts disabled for thread safety)
  SYNC_START();
  if (sebfull) {
    SYNC_END();
    // Buffer full, drop event (Core 1: no logging to avoid stalls)
    return --Sdest > 0;
  }
  stepEventBuffer[sebhead] = event;
  sebhead = nextseb(sebhead);
  SYNC_END();

  return --Sdest > 0;
}

// -----------------------------------------------------------------------------
// Siapkan ramp percepatan/decelerasi
// -----------------------------------------------------------------------------
bool ok = 0;
int lastVe = 0;
inline void prepareramp(int32_t bpos) {
  tmove *m, *next2, *next;
  m = &moves[bpos];
  int32_t nve;
  vi = m->fs;
  // if (lastVe != vi) {
  //   vi = lastVe;
  //   // log("vi=%d \n", vi);
  // }

  // Simpan state eksekusi saat ini
  int32_t old_sg = sg;
  int32_t old_Sdest = Sdest;
  int32_t old_s2 = s2, old_s4 = s4, old_s6 = s6;
  int32_t old_V = V;
  ve = 0;
  if (bpos != (head)) {
    int npos = nextbuff(bpos);
    next = &moves[npos];
    ve = next->fs;
  }

  int32_t vcc = vi + (ve - vi + m->delta) / 2;
  vc = fmin(m->fn, vcc);

  float accel3f;
  int32_t accel3 = (int32_t)(m->dis * m->ac);
  if (accel3 <= 0) accel3 = 1;
  if (totalstep <= 0) totalstep = 1;

  // Optimasi: Gunakan fixed-point reciprocal untuk menghindari 64-bit division yang lambat
  int32_t inv_accel3 = (int32_t)((1LL << 30) / accel3);
  acup = acdn = (int32_t)(((int64_t)accel3 << 12) / totalstep);

  // Hitung panjang segmen dengan fixed-point math
  int32_t delta_v_up = vc - vi;
  int32_t delta_v_dn = vc - ve;
  s2 = (int32_t)((int64_t(totalstep) * delta_v_up * inv_accel3) >> 30);
  s6 = (int32_t)((int64_t(totalstep) * delta_v_dn * inv_accel3) >> 30);
  s4 = totalstep - (s2 + s6);

  sg = 0;
  Sdest = 0;
  V = vi << 12;
  lV = 0;
  ok = 0;
  m->status |= 4;
  lastError = 0;

  // Set kecepatan referensi segment untuk kompensasi laser
  currentSegmentPeakV = isqrt(m->fn);        
  // float d=s4*m->dis/totalstep;
  // log("TAIL=%d HEAD=%d Fn:%d vi=%d, vc=%d, ve=%d, cruise=%fmm\n", bpos, head, m->fn, vi, vc, ve, d);

  // // calculate time to compare with cncplanner.js
  // float rvi = sqrtf(vi);
  // float rvc = sqrtf(vc);
  // float rve = sqrtf(ve);
  // float raccel = m->ac / 2;
  // float timeSec = 0;
  
  // if (s2 > 0 && rvc > rvi) timeSec += (rvc - rvi) / raccel;
  // if (s4 > 0 && rvc > 0) timeSec += (s4 * m->dis / totalstep) / rvc;
  // if (s6 > 0 && rvc > rve) timeSec += (rvc - rve) / raccel;
  // totalTime+=timeSec;
}
// -----------------------------------------------------------------------------
// Loop segmen gerakan - HOT PATH, harus secepat mungkin
// -----------------------------------------------------------------------------
void IRAM_ATTR segmentloop() {
  volatile tmove *localM = m;
  if (UNLIKELY(nextseb(sebhead) == sebtail || localM == NULL)) {
    return;
  }
  
  if (!ok) {
    sg++;
    // Cascade dengan early-exit pattern - menghindari multiple comparisons
    switch (sg) {
      case 1:
        if (LIKELY(s2 > 0)) {
          a2 = acup;
          Sdest = s2;
          break;
        }
        sg = 2;
        // fall through
      case 2:
        if (LIKELY(s4 > 0)) {
          V = vc << 12;
          Sdest = s4;
          a2 = 0;
          break;
        }
        sg = 3;
        // fall through
      case 3:
        if (LIKELY(s6 > 0)) {
          a2 = -acdn;
          Sdest = s6;
          break;
        }
        sg = 4;
        // fall through
      case 4:
        SYNC_START();
        m = 0;
        SYNC_END();
        mctr = 0;
        return;
    }
  }
  
  ok = stepgen();
  if (UNLIKELY(--mctr == 0)) {
    lastVe = V >> 12;
  }
}

// -----------------------------------------------------------------------------
// Modify Running Segment
// -----------------------------------------------------------------------------
int32_t modifyRunningSegment(tmove *segA, int32_t allowedVe) {
  SYNC_START();
  if ((segA->status & MOVE_STABLE) != 0) {
    int32_t result = ve;
    SYNC_END();
    return result;
  }
  
  segA->status |= MOVE_STABLE;
  
  // Clamp ke vc
  if (allowedVe > vc) allowedVe = vc;
  if (allowedVe < 0) allowedVe = 0;
  
  // Helper hitung s6 (sama seperti prepareramp)
  auto calcS6 = [&](int32_t fromV, int32_t toV) -> int32_t {
    int32_t deltaV = fromV - toV;
    if (deltaV <= 0) return 0;
    int64_t localAccel3 = (int64_t)(segA->dis * segA->ac);
    // if (localAccel3 <= 0) localAccel3 = 1;
    int32_t localTotalStep = labs(segA->dx[(segA->status >> 4) & 3]);
    // if (localTotalStep <= 0) localTotalStep = 1;
    int32_t inv_accel3 = (int32_t)((1LL << 30) / localAccel3);
    return (int32_t)((int64_t(localTotalStep) * deltaV * inv_accel3) >> 30);
  };
  // log("old Ve=%d sg=%d ave=%d ", ve, sg, allowedVe);
  if (sg == 1 || sg == 2) {
    // Hitung s6 baru dan extend cruise
    int32_t new_s6 = calcS6(vc, allowedVe);
    int32_t released = s6 - new_s6;
    
    s4 += released;
    s6 = new_s6;
    ve = allowedVe;
    
    if (sg == 2) {
      Sdest += released;  // Extend remaining cruise
    }
    
  } else if (sg == 3) {
    // Fase 3: Recalculate a2 supaya berakhir di allowedVe
    int32_t currV = V >> 12;
    int32_t remaining = Sdest;
    
    if (remaining > 0) {
      // Hitung perubahan V per step (12-bit fixed point)
      // Bisa positif (akselerasi) atau negatif (deselerasi)
      a2 = ((int32_t)(allowedVe - currV) << 12) / remaining;
      ve = allowedVe;
    }
  }
  // log("new Ve=%d a2=%d \n", ve, a2);
  int32_t finalVe = ve;
  SYNC_END();
  return finalVe;
}

// -----------------------------------------------------------------------------
// Planner backward dan forward pass dengan optimasi stable flag
// -----------------------------------------------------------------------------
void backforward() {
  int h, p;
  tmove *next, *curr;

  // --- Backward Pass ---
  h = head;
  curr = 0;
  int32_t fes = motionCfg.minPlannerSpeed;
  while (1) {
    next = curr;

    if (h == tail) break;
    curr = &moves[h];
    
    // OPTIMASI: Jika segmen sudah stabil dan fes tidak akan mengubah fs, break
    if ((curr->status & MOVE_STABLE)) break;  //&& curr->fs <= (fes + curr->delta)) {
    
    int32_t new_fs = fmin(fes + curr->delta, curr->maxs);
    if (new_fs == curr->fs) {
      // fs tidak berubah, tandai sebagai stabil
      // curr->status |= MOVE_STABLE;
    } else {
      // fs berubah, invalidate stabil
      // curr->status &= ~MOVE_STABLE;
      curr->fs = new_fs;
    }
  
    fes = curr->fs;
    h = prevbuff(h);
  }

  // --- Forward Pass ---
  h = tail;
  fes = 0;
  while (h != head) {
    p = h;
    h = nextbuff(h);
    curr = &moves[p];
    next = &moves[h];
    
    // OPTIMASI: Skip jika kedua segmen sudah stabil
    if ((curr->status & MOVE_STABLE) && (next->status & MOVE_STABLE)) {
    // if (!(next->status & MOVE_STABLE)) {
      continue;
    }

    // if (curr->status & 4) fes = modifyRunningSegment(curr,next->fs); else 
    fes = curr->fs + curr->delta;
    int32_t new_fs = fmin(next->fs, fes);
    if (new_fs != next->fs) {
      next->fs = new_fs;
      // next->status &= ~MOVE_STABLE;
    }
  }
}

// -----------------------------------------------------------------------------
// Planner
// -----------------------------------------------------------------------------

void planner(int32_t h) {
  pprev = pcurr;
  pcurr = &moves[h];
  prevu[0] = curru[0];
  prevu[1] = curru[1];
  prevu[2] = curru[2];

  int32_t ac = 10000;
  int32_t fn = pcurr->fn;

  // 1. Hitung vektor unit (arah) untuk segmen ini
  pcurr->maxv = 63;
  float rcDis = 1.0f/pcurr->dis;
  for (int i = 0; i < 3; i++) {
    curru[i] = 0;
    if (pcurr->dx[i] != 0) {
      curru[i] = (mmdis[i] * rcDis);
      // Batasi akselerasi berdasarkan komponen axis terlemah
      float rCur = 1.0f/curru[i];
      ac = fmin(ac, abs(cfg[i].acc * rCur));

      // Limit kecepatan maksimal berdasarkan setting axis
      int32_t fx = abs(cfg[i].vel * rCur);
      // Hitung ulang maxv dalam unit scaled (untuk planner internal)
      if (fn > 0) {
        pcurr->maxv = fmin(pcurr->maxv, fx * 16 / fn);
      } else {
        pcurr->maxv = 16;
      }
      if (fx < fn) {
        fn = fx;
        pcurr->maxv = 16;
      }
    }
  }

  pcurr->ac = ac << 1;
  pcurr->delta = abs(pcurr->ac * pcurr->dis);
  pcurr->fn = sqr(fn);

  // ---------------------------------------------------------------------------
  // Cornering Logic (Junction Deviation)
  // ---------------------------------------------------------------------------
  pcurr->maxs = 0;
  if (bufflength > 1) {
    pcurr->maxs = pcurr->fn;
    // Dot product vektor unit saat ini & sebelumnya = cos(sudut)
    float junc_cos = -prevu[0] * curru[0] - prevu[1] * curru[1] - prevu[2] * curru[2];

    if (junc_cos < 0.995) { // Jika ada belokan (cos < 1)

      if (junc_cos > -0.995) { // Jika bukan balik arah total (180 derajat)
        // Hitung kecepatan cornering maksimal berdasarkan gaya sentripetal
        float sin_theta_d2 = (0.5 * (1 - junc_cos));
        float R = (motionCfg.junctionDev * sin_theta_d2) /
                  (1.0 - sqrtf(sin_theta_d2));

        // Kecepatan max di corner ~ akar(Akselerasi * Radius)
        pcurr->maxs = fmin(pcurr->maxs, R * pcurr->ac);

        // Path smoothing heuristic untuk segmen sangat pendek yang lurus
        // if (pcurr->dis < 0.5f && junc_cos > 0.9f) {
        //   pcurr->maxs *= 2.0f;
        // }
      }

      bool isReverse = (prevu[0] * curru[0] < 0) || (prevu[1] * curru[1] < 0);
      // pcurr->waitG = motionCfg.cancelOutReducer && isReverse; // DISABLED: Cancel out reducer causes choppy motion
    }
  }
  
  // OPTIMASI: Invalidate segmen baru dan sebelumnya (mereka mungkin terpengaruh)
  pcurr->status &= ~MOVE_STABLE;
  if (pprev) pprev->status &= ~MOVE_STABLE;
  
  backforward();
}

// -----------------------------------------------------------------------------
// Hitung total jarak yang masih ada di buffer (dari tail ke head)
// -----------------------------------------------------------------------------
float getBufferedDistance() {
  float totalDist = 0;
  uint32_t idx = tail;
  while (idx != head) {
    totalDist += moves[idx].dis;
    idx = nextbuff(idx);
  }
  return totalDist;
}

// -----------------------------------------------------------------------------
// Flush buffer jog, sisakan 1 segmen jika sedang berjalan
// -----------------------------------------------------------------------------
float MAX_JOG_BUFFER_DISTANCE = 50.0;  // Maksimal 200mm jog di buffer

void flushJogBuffer() {
  if (buffempty) return;
  
  noInterrupts();
  
  if (m != 0) {
    uint32_t nextIdx = nextbuff(tail);
    if (nextIdx != head) {
      head = nextIdx;
    }
  } else {
    head = tail;
  }
  
  interrupts();
  
  log("Jog buffer flushed\n");
  
  if (!buffempty) {
    backforward();
  }
}

// -----------------------------------------------------------------------------
// Tambah gerakan ke buffer
// -----------------------------------------------------------------------------

void addmove(float cf, float cx2, float cy2, float cz2, int toolPower, int g0, int rel,bool limitJog) {
  int32_t x2[3] = {0};
  if (rel) {
    cx2 += cx1;
    cy2 += cy1;
    cz2 += cz1;
  }

  // Hitung jarak baru setiap axis dalam mm
  mmdis[0] = (cx2 - cx1);
  mmdis[1] = (cy2 - cy1);
  mmdis[2] = (cz2 - cz1);
  float total_dis = sqrtf(sqr(mmdis[0]) + sqr(mmdis[1]) + sqr(mmdis[2]));
  // log("G%d (%.1f, %.1f, %.1f)-(%.1f, %.1f, %.1f)=%.1fmm \n",cx1, cy1, cz1, cx2, cy2, cz2, total_dis, (1-g0));
  // log("G%d F%.1f S%d %.1fmm \n", (1-g0), cf, toolPower, total_dis);
  
  // Cek batas jarak jog di buffer (hanya saat tidak ada job running)
  if (!jobRunning && limitJog) {
    float bufferedDist = getBufferedDistance();
    if (bufferedDist>1 && bufferedDist + total_dis > MAX_JOG_BUFFER_DISTANCE) {
      // log("Jog ditolak: buffer jarak %.1fmm + %.1fmm > %.1fmm\n", 
          // bufferedDist, total_dis, MAX_JOG_BUFFER_DISTANCE);
      return;
    }
    lastJogTime = millis();
  }
  tmove *curr= &moves[nextbuff(head)];
  int32_t dd = 0;
  int faxis = 0;

  
  x2[0] = (((int32_t)(cx2 * cfg[0].stepsPerMm) - (int32_t)(cx1 * cfg[0].stepsPerMm)));
  x2[1] = (((int32_t)(cy2 * cfg[1].stepsPerMm) - (int32_t)(cy1 * cfg[1].stepsPerMm)));
  x2[2] = (((int32_t)(cz2 * cfg[2].stepsPerMm) - (int32_t)(cz1 * cfg[2].stepsPerMm)));
  // Cek perubahan arah dan terapkan kompensasi backlash
  for (int i = 0; i < 3; i++) {
    int8_t currentDir = (mmdis[i] > 0) ? 1 : (mmdis[i] < 0) ? -1 : 0;
    if (lastMoveDir[i] != 0 && currentDir != 0 && lastMoveDir[i] != currentDir) {
      // Arah berubah, tambahkan kompensasi backlash
      // on -100step/mm , 0.1mm backlash, change dir from + to -
      // backlash = 10step (abs steppermm * backlash in mm)
      // negative direction x2= -10
      // positive direction x2= +10

      x2[i] += x2[i]>0?cfg[i].backlash:-cfg[i].backlash;
    }
    if (currentDir != 0) lastMoveDir[i] = currentDir;
    int32_t delta = x2[i];
    curr->dx[i] = delta;
    delta = abs(delta);
    if (delta > dd) {
      dd = delta;
      faxis = i;
    }
  }

  if (dd > 0) {
    curr->dis = total_dis;
    curr->status = g0 ? 8 : 0;
    curr->toolPower = toolPower;
    curr->fn = cf;
    curr->fs = 0;
    curr->status |= faxis << 4;
    // curr->waitG = false; // DISABLED: Cancel out reducer feature disabled

    // Plan the move in the next slot BEFORE incrementing head
    // This ensures Core 1 only sees fully initialized and planned moves
    int32_t nextH = nextbuff(head);
    planner(nextH);

    SYNC_START();
    head = nextH;
    SYNC_END();
    
    cx1 = cx2;
    cy1 = cy2;
    cz1 = cz2;
  }
}

// -----------------------------------------------------------------------------
// Mulai gerakan dari buffer
// -----------------------------------------------------------------------------
inline int32_t startmove() {
  int t = nextbuff(tail);
  m = &moves[t];
  if (m->dx[0] == 0 && m->dx[1] == 0 && m->dx[2] == 0) {
    tail = t;
    return 0;
  }

  fastaxis = (m->status >> 4) & 3;
  totalstep = labs(m->dx[fastaxis]);

  prepareramp(t);

  // DEBUG: Log segment parameters (disable in production)
  static uint32_t segCount = 0;
  stepdiv2 = uint32_t(CLOCKCONSTANT * m->dis) / totalstep;
  m->status &= ~3;
  m->status |= 2;
  isG0 = m->status & 8;

  mcx[0] = mcx[1] = mcx[2] = 0;
  
  SYNC_START();
  tail = t;
  SYNC_END();

  // Unrolled loop untuk 3 axis - menghilangkan overhead loop
  if (m->dx[0] > 0) { bsdx[0] = m->dx[0]; sx[0] = 1; }
  else { bsdx[0] = -m->dx[0]; sx[0] = -1; }
  if (m->dx[1] > 0) { bsdx[1] = m->dx[1]; sx[1] = 1; }
  else { bsdx[1] = -m->dx[1]; sx[1] = -1; }
  if (m->dx[2] > 0) { bsdx[2] = m->dx[2]; sx[2] = 1; }
  else { bsdx[2] = -m->dx[2]; sx[2] = -1; }

  mctr = totalstep;
  fixed_max_multiplier = m->maxv;
  mpower = (isG0 && toolCfg.mode == 1) ? 0 : m->toolPower;

  // Hitung laser delay secara dinamis berdasarkan arah gerakan
  int32_t dx = abs(m->dx[0]);
  int32_t dy = abs(m->dx[1]);
  int32_t totalDist = (dx + dy);
  movedelay = 0;
  // DISABLED: Cancel out reducer causes choppy motion
  // if (shaper_enabled && m->waitG && totalDist > 0) {
  //   uint32_t n = fmax(shapers[0].maxDelayTicks, shapers[1].maxDelayTicks);
  //   movedelay = n;
  // }
  return 1;
}

// -----------------------------------------------------------------------------
// Loop gerakan utama
// -----------------------------------------------------------------------------
void motionloop() {
  // Proses homing state machine jika sedang homing
  if (isHoming)
    processHoming();

  SYNC_START();
  volatile tmove *localM = m;
  bool isFullOrEmpty = (sebfull || lebfull);
  bool canRun = !(buffempty || jobPaused || stopping);
  SYNC_END();

  if (localM) {
    if (!isFullOrEmpty) {
      SYNC_START();
      for (int i = 0; i < 15; i++) {
        segmentloop();
        if (mctr <= 0) {
          if (m) m->status = 0;
          m = pcurr = 0;
          SYNC_END();
          return;
        }
        if (sebfull)
          break;
      }
      SYNC_END();
    }
  } else {
    if (canRun) {
      // Logic Delay: Jangan langsung start jika baru ada 1 move (memberi waktu planner)
      // Hanya berlaku jika bukan sedang menjalankan file job
      if (bufflength == 1 && !jobRunning) {
        if (bufferFillStartTime == 0) bufferFillStartTime = millis();
        if (millis() - bufferFillStartTime < 25) return; 
      }
      
      bufferFillStartTime = 0; // Reset timer
      SYNC_START();
      startmove();
      SYNC_END();
    }
  }
}

// =============================================================================
// SECTION 6: JOB MANAGEMENT
// =============================================================================

// -----------------------------------------------------------------------------
// Reset Shapers
// -----------------------------------------------------------------------------
void resetShapers() {
  for (int i = 0; i < 3; i++) {
    shapers[i].signedAccum[0] = 0;
    shapers[i].signedAccum[1] = 0;
    shapers[i].accumulator = 0;
  }
  // SOA layout: shaperBuffer[tick][axis] - clear semua buffer
  memset(shaperBuffer, 0, sizeof(shaperBuffer));
  sebhead = 0;
  sebtail = 0;
  lebhead = lebtail = 0;
  laserEventBuffer[lebtail] = 0;
}
//-----------------------------------------------------------------------------
// Stop machine
//-----------------------------------------------------------------------------
void stopmachine() {
  jobPaused = false;
  stopping = false;
  // Matikan PWM saat job selesai
  laserEventBuffer[lebtail] = 0;
  pwmValue = 0;
  pwmAccumulator = 0;
  head = tail;
  updateRealPos();
}

// -----------------------------------------------------------------------------
// Update Real Position
// -----------------------------------------------------------------------------
void updateRealPos() {
  cx1 = shapers[0].realStep * shapers[0].invStepsPerMm;
  cy1 = shapers[1].realStep * shapers[1].invStepsPerMm;
  cz1 = shapers[2].realStep * shapers[2].invStepsPerMm;
}
void autoDeleteJobFile(const char* jobName);
// -----------------------------------------------------------------------------
// Proses job utama
// -----------------------------------------------------------------------------
void processJob() {
  if ((stopping || buffempty) && sebempty && shaperEmpty) {
    if (isPreviewMode) {
      isPreviewMode = false;
    }
    if (isParsingComplete || stopping) {
      stopmachine();
      if (jobRunning) {
        isParsingComplete = false;
        jobRunning = false;
        extern void resetLCD();
        void resetLCD();
        log("Job selesai X%f Y%f, durasi: %d s\n", cx1, cy1, lastJobDuration);
        // log("Durasi calc: %d s\n", (int)totalTime);
        // Report ke karyacnc bahwa job sudah selesai
        reportJobComplete(currentJobFilename.c_str(), true);
        autoDeleteJobFile(currentJobFilename.c_str());
      }
    }
  }
  if (!stopping ) {
    parseNextGCodeSegments();
  }
}

// -----------------------------------------------------------------------------
// Start Job
// -----------------------------------------------------------------------------
void startJob(String filename) {
  if (jobRunning) {
    return;
  }
  if (currentJobFile) {
    currentJobFile.close();
  }

  String filepath = "/" + filename;
  // totalTime = 0.0;
  JobX = cx1;
  JobY = cy1;
  JobZ = cz1;
  extern float previewMinX;
  extern float previewMaxX;
  extern float previewMinY;
  extern float previewMaxY;
  extern bool previewFirstMove;
  isPreviewMode = false;
  previewFirstMove = true;
  previewMinX = previewMaxX = cx1;
  previewMinY = previewMaxY = cy1;

  log("JobX: %f, JobY: %f, JobZ: %f\n", JobX, JobY, JobZ);

  // Try to open as GX format first
  if (openGxFile(filepath)) {
    log("Opening GX format file: %s\n", filename.c_str());
  } else {
    // Open as standard text G-code
    isGxMode = false;
    currentJobFile = LittleFS.open(filepath, "r");
    if (!currentJobFile) {
      return;
    }
  }

  jobFileSize = currentJobFile.size();
  jobBytesRead = 0;
  isParsingComplete = false;
  log("Mulai job X%f Y%f\n", JobX, JobY);

  currentJobFilename = filename;
  jobRunning = true;
  jobPaused = false;
  jobStartTime = millis();

  // DEBUG: Log header for segment parameters
  // log("=== CNC FIRMWARE DEBUG MODE (First 50 segments) ===\n");
  // log("SEG: dis(mm) vi(vc_sq) vc(vc_sq) ve cruise(mm) s2 s4 s6 fn fs\n");
  extern uint32_t ldisplayTime;
  ldisplayTime = lastEventTime = lastRecordTime = absTime = 0;

  G0Feed = 2000;
  G1Feed = 2000;

  currentToolPower = 0;
  mpower = 0;
  pwmValue = 0;
  pwmAccumulator = 0;

  resetShapers();

  // Reset position history
  positionHistoryIndex = 0;
}

// -----------------------------------------------------------------------------
// Stop Job
// -----------------------------------------------------------------------------
void stopJob() {
  // if (!jobRunning)
  //   return;
  // log("Stopping job\n");
  stopping = true;
}

// -----------------------------------------------------------------------------
// Toggle Job Pause
// -----------------------------------------------------------------------------
void toggleJobPause() {
  jobPaused = !jobPaused;
  log("Job %s\n", jobPaused ? "Paused" : "Resumed");
}

// =============================================================================
// SECTION 7: MANUAL CONTROL
// =============================================================================

// -----------------------------------------------------------------------------
// Gerakkan multiple axis secara manual (multi-axis jog) - diagonal
// -----------------------------------------------------------------------------
void jogMulti(float distX, float distY, float distZ) {
  log("Jog multi-axis: X=%f, Y=%f, Z=%f\n", distX, distY, distZ);

  float feed = 100;

  addmove(feed, distX, distY, distZ, currentToolPower, 1, 1,false);
}

// -----------------------------------------------------------------------------
// Reset semua posisi dan status
// -----------------------------------------------------------------------------
void resetAll() {
  if (jobRunning)
    return;

  cx1 = 0;
  cy1 = 0;
  cz1 = 0;
  shapers[0].realStep=0;
  shapers[1].realStep=0;
  shapers[2].realStep=0;

  absTime = lastEventTime = lastRecordTime = 0;
  m = 0;

  resetShapers();

  // Reset laser event buffer
  sebhead = 0;
  sebtail = 0;
}

// -----------------------------------------------------------------------------
// Mulai proses homing (non-blocking)
// -----------------------------------------------------------------------------
void startHoming(int axis) {
  if (isHoming) {
    log("Sudah sedang homing, abaikan\n");
    return;
  }

  isHoming = true;
  homingQueueIdx = 0;
  homingState = HOMING_IDLE;

  if (axis == 3) {
    // Home semua axis
    for (int i = 0; i < 3; i++) {
      if (cfg[i].hasEndstop) {
        homingQueue[homingQueueIdx++] = i;
      }
    }
  } else if (axis >= 0 && axis < 3) {
    // Home single axis
    if (cfg[axis].hasEndstop) {
      homingQueue[homingQueueIdx++] = axis;
    }
  }

  if (homingQueueIdx > 0) {
    log("Memulai homing, %d axis di-queue\n", homingQueueIdx);
  } else {
    log("Tidak ada axis dengan endstop untuk di-home\n");
    isHoming = false;
  }
}

// -----------------------------------------------------------------------------
// Proses homing state machine (non-blocking, dipanggil dari motionloop)
// -----------------------------------------------------------------------------
void processHoming() {
  switch (homingState) {
  case HOMING_IDLE:
    if (homingQueueIdx > 0) {
      homingCurrentAxis = homingQueue[0];
      homingQueueIdx--;
      homingState = HOMING_SEARCH;

      float startPos = 0;
      switch (homingCurrentAxis) {
      case 0:
        startPos = cx1;
        break;
      case 1:
        startPos = cy1;
        break;
      case 2:
        startPos = cz1;
        break;
      }

      float searchDir = (homingCurrentAxis == 2) ? 1.0 : -1.0;
      float searchDist = 500.0;
      float targetPos = startPos + searchDir * searchDist;

      // Kirim gerakan ke endstop
      float targetX = (homingCurrentAxis == 0) ? targetPos : cx1;
      float targetY = (homingCurrentAxis == 1) ? targetPos : cy1;
      float targetZ = (homingCurrentAxis == 2) ? targetPos : cz1;

      addmove(homingCfg.homingSpeed, targetX, targetY, targetZ, 0, 1, 0,false);

      homingTimeout = millis() + 30000;
      log("Homing axis %d, mencari endstop...\n", homingCurrentAxis);
    } else {
      // Semua axis selesai
      isHoming = false;
      log("Homing selesai\n");
    }
    break;

  case HOMING_SEARCH:
    if (isEndstopTriggered()) {
      log("Endstop axis %d terdeteksi, pullback...\n", homingCurrentAxis);
      homingState = HOMING_PULLBACK;

      // Set posisi axis yang di-home ke 0
      switch (homingCurrentAxis) {
      case 0:
        cx1 = 0;
        shapers[0].realStep = 0;
        break;
      case 1:
        cy1 = 0;
        shapers[1].realStep = 0;
        break;
      case 2:
        cz1 = 0;
        shapers[2].realStep = 0;
        break;
      }

      // Pullback dengan gerakan relatif
      float searchDir = (homingCurrentAxis == 2) ? 1.0 : -1.0;
      float pullbackDist = -searchDir * homingCfg.homingPullback;

      float targetX = (homingCurrentAxis == 0) ? pullbackDist : 0;
      float targetY = (homingCurrentAxis == 1) ? pullbackDist : 0;
      float targetZ = (homingCurrentAxis == 2) ? pullbackDist : 0;

      // Gunakan relatif mode (1) untuk pullback
      addmove(homingCfg.homingSpeed, targetX, targetY, targetZ, 0, 1, 1,false);

    } else if (millis() > homingTimeout) {
      log("Timeout homing axis %d\n", homingCurrentAxis);
      isHoming = false;
    }
    break;

  case HOMING_PULLBACK:
    // Tunggu gerakan pullback selesai (tidak ada move aktif)
    if (!m && !jobRunning) {
      log("Axis %d homed, posisi di-set ke 0\n", homingCurrentAxis);
      homingState = HOMING_IDLE;
      delay(100);
    }
    break;
  }
}

// -----------------------------------------------------------------------------
// Home specific axis (called from web UI)
// -----------------------------------------------------------------------------
void homeAxisFromUI(int axis) { 
  startHoming(axis); 
}

// -----------------------------------------------------------------------------
// Cek apakah endstop aktif (NC = LOW saat tidak ditekan, HIGH saat ditekan)
// -----------------------------------------------------------------------------
bool isEndstopTriggered() { 
  return digitalRead(homingCfg.pinEndstop) == HIGH; 
}

// -----------------------------------------------------------------------------
// Setup pin endstop
// -----------------------------------------------------------------------------
void setupEndstopPin() {
  pinMode(homingCfg.pinEndstop, INPUT_PULLUP);
}

// =============================================================================
// SECTION 8: TOOL CONTROL
// =============================================================================

// -----------------------------------------------------------------------------
// Set tool power (S value dari G-code)
// -----------------------------------------------------------------------------
void setToolPower(int power) {
  if (power < 0)
    power = 0;
  if (power > 255)
    power = 255;
  currentToolPower = power;
  if (!jobRunning && toolCfg.mode == 0) {
    SYNC_START();
    pwmValue = power;
    SYNC_END();
  }
}

// -----------------------------------------------------------------------------
// non blocking Test laser
// -----------------------------------------------------------------------------
void testLaser() {
  if (jobRunning) return;
  if (isTestLaser) return;
  // SYNC_START();
  // pwmValue = systemCfg.testLaserPower;
  // SYNC_END();
  testingLaser = absTime + (systemCfg.testLaserTime * 1000) / TICK_MICROS;
  isTestLaser = true;
}

// -----------------------------------------------------------------------------
// Save Power-Fail State ke LittleFS
// Dipanggil saat deteksi mati PLN dan job sedang running
// -----------------------------------------------------------------------------
void savePowerFailState() {
  if (stateSaved) return; // Hanya save sekali
  
  // Set forceStop flag - ISR akan berhenti dan bersihkan buffer
  forceStop = true;
  extern File currentJobFile;
  // Stop job jika sedang running
  if (jobRunning && !isParsingComplete) {
    stopping = true;
    jobPaused = false;
    // Tutup file job
    currentJobFile.close();
  }
  
  // Simpan binary: 3x int32_t (realStep X,Y,Z) + 3x float (jobX,Y,Z)
  // Total 24 byte - jauh lebih cepat dari JSON
  int32_t realSteps[3] = {
    shapers[0].realStep,
    shapers[1].realStep,
    shapers[2].realStep
  };
  float jobPos[3] = {JobX, JobY, JobZ};
  
  File f = LittleFS.open(POWER_FAIL_FILE, "w");
  if (f) {
    f.write((uint8_t*)realSteps, sizeof(realSteps));
    f.write((uint8_t*)jobPos, sizeof(jobPos));
    f.close();
    stateSaved = true;
    log("State saved! Steps: %ld, %ld, %ld | Job: %.2f, %.2f, %.2f\n", 
        realSteps[0], realSteps[1], realSteps[2], JobX, JobY, JobZ);
  }
}

// -----------------------------------------------------------------------------
// Load Power-Fail State dari LittleFS
// Dipanggil saat boot untuk cek apakah ada state tersimpan
// -----------------------------------------------------------------------------
bool loadPowerFailState() {
  if (!LittleFS.exists(POWER_FAIL_FILE)) {
    log("Power fail state not found\n");
    return false;
  }
  
  File f = LittleFS.open(POWER_FAIL_FILE, "r");
  if (!f || f.size() < 24) { // 12 byte realSteps + 12 byte jobPos
    if (f) f.close();
    return false;
  }
  
  int32_t realSteps[3];
  float jobPos[3];
  
  // Read binary data
  if (f.read((uint8_t*)realSteps, sizeof(realSteps)) != sizeof(realSteps) ||
      f.read((uint8_t*)jobPos, sizeof(jobPos)) != sizeof(jobPos)) {
    f.close();
    return false;
  }
  f.close();
  
  // Load ke resumeState
  resumeState.realStepX = realSteps[0];
  resumeState.realStepY = realSteps[1];
  resumeState.realStepZ = realSteps[2];
  
  resumeState.jobX = jobPos[0];
  resumeState.jobY = jobPos[1];
  resumeState.jobZ = jobPos[2];
  
  resumeState.valid = true;
  
  // Set flag needResume dan hapus file
  needResume = true;
  LittleFS.remove(POWER_FAIL_FILE);
  
  log("State loaded! Steps: %ld, %ld, %ld | Job: %.2f, %.2f, %.2f\n", 
      realSteps[0], realSteps[1], realSteps[2], jobPos[0], jobPos[1], jobPos[2]);
  return true;
}

// -----------------------------------------------------------------------------
// Clear Power-Fail State
// Dipanggil setelah berhasil resume atau user memilih ignore
// -----------------------------------------------------------------------------
void clearPowerFailState() {
  if (LittleFS.exists(POWER_FAIL_FILE)) {
    LittleFS.remove(POWER_FAIL_FILE);
    log("Power-fail state cleared\n");
  }
  resumeState.valid = false;
}

// =============================================================================
// SECTION 9: CONFIGURATION
// =============================================================================

// -----------------------------------------------------------------------------
// Helper Functions for JSON Optimization
// -----------------------------------------------------------------------------
// Round float ke 3 desimal untuk menghemat ruang JSON
inline float round3(float value) { 
  return roundf(value * 1000.0f) / 1000.0f; 
}

// -----------------------------------------------------------------------------
// Load Axis Config from JSON
// -----------------------------------------------------------------------------
void loadAxisConfig(JsonObject &axis, int axisIdx) {
  cfg[axisIdx].vel = axis["vel"];
  cfg[axisIdx].acc = axis["acc"];
  cfg[axisIdx].stepsPerMm = axis["stepsPerMm"];
  cfg[axisIdx].freq = axis["freq"];
  cfg[axisIdx].damp = axis["damp"];
  cfg[axisIdx].backlash = axis["backlash"];
  cfg[axisIdx].backlash *= abs(cfg[axisIdx].stepsPerMm);
  cfg[axisIdx].shaperType = axis["shaperType"];
  cfg[axisIdx].pinStep = axis["pinStep"];
  cfg[axisIdx].pinDir = axis["pinDir"];
  cfg[axisIdx].hasEndstop = axis["hasEndstop"] | 0;
}

// -----------------------------------------------------------------------------
// Write Default Config JSON
// -----------------------------------------------------------------------------
void writeConfigJson() {
  File f = LittleFS.open("/config.json", "w");
  if (!f) {
    log("Gagal membuka file config.json untuk write\n");
    return;
  }
  f.print(
    R"EOF({"wifi":{"ssid":"usaha karya","password":"45712319","lastOctet":44,"useStatic":true},"motion":{"junctionDev":0.1,"minPlannerSpeed":0,"enableInputShaping":false,"cancelOutReducer":false},"X":{"vel":200,"acc":2000,"stepsPerMm":-80,"freq":55,"damp":0.1,"shaperType":0,"pinStep":12,"pinDir":14,"hasEndstop":0,"backlash":0},"Y":{"vel":60,"acc":200,"stepsPerMm":255,"freq":25,"damp":0.1,"shaperType":2,"pinStep":2,"pinDir":13,"hasEndstop":0,"backlash":0},"Z":{"vel":50,"acc":500,"stepsPerMm":80,"freq":50,"damp":0.1,"shaperType":0,"pinStep":0,"pinDir":16,"hasEndstop":0,"backlash":0},"tool":{"pinPwm":15,"pinToolOn":255,"pinZeroCross":22,"scale":50,"mode":1,"pwmMode":1,"useZeroCross":false,"invertToolOn":false},"homing":{"pinEndstop":16,"homingSpeed":100,"homingPullback":2},"system":{"broadcastPositionWhenJobRunning":true,"motorStepPulseWidth":1,"testLaserPower":255,"testLaserTime":15},"cncInfo":{"name":"CNC Machine 1"},"lcd":{"sda":0,"sda2":5,"rst":0,"scl":4,"addr":60,"kind":4,"contrast":6},"karyacnc":{"ip":"192.168.1.159","token":"","reportId":""},"cpuType":")EOF"
  );
  f.print("\"");
  f.print(cpuType);
  f.print("\"}");
  f.close();
  log("Membuat file config.json untuk %s\n", cpuType);
}

// -----------------------------------------------------------------------------
// Set Global Speed
// -----------------------------------------------------------------------------
bool setGlobalSpeed(int speed) {
  if (speed < 25 || speed > 300) {
    return false;
  }
  globalSpeed = speed * 16 / 100;
  return true;
}

// -----------------------------------------------------------------------------
// Get Global Speed
// -----------------------------------------------------------------------------
int getGlobalSpeed() { 
  return globalSpeed * 100 / 16; 
}

// -----------------------------------------------------------------------------
// Load All Config
// -----------------------------------------------------------------------------
bool loadAllConfig() {
  if (jobRunning) {
    log("Cannot load config while job is running\n");
    return false;
  }

  File configFile = LittleFS.open("/config.json", "r");
  if (!configFile) {
    log("Gagal membuka file konfigurasi /config.json\n");
    writeConfigJson();
    configFile = LittleFS.open("/config.json", "r");
  }

  size_t fileSize = configFile.size();
  log("Membuka config.json, ukuran: %d bytes\n", fileSize);
  if (fileSize == 0) {
    configFile.close();
    log("File config.json kosong, menulis default config\n");
    writeConfigJson();
    configFile = LittleFS.open("/config.json", "r");
  }
  if (!configFile) {
    log("Gagal membuka config.json setelah write\n");
    return false;
  }

  doc.clear();
  DeserializationError error = deserializeJson(doc, configFile);
  configFile.close();

  if (error) {
    log("Gagal parsing konfigurasi: %s\n", error.c_str());
    return false;
  }

  log("Konfigurasi berhasil dimuat\n");
  
  // Load konfigurasi WiFi
  if (doc.containsKey("wifi")) {
    JsonObject wifi = doc["wifi"];
    wifiSSID = wifi["ssid"] | "";
    wifiPassword = wifi["password"] | "";
    staticIPLastOctet = wifi["lastOctet"] | 0;
    useStaticIP = wifi["useStatic"] | false;

    if (useStaticIP && wifiConnected) {
      IPAddress currentGW = WiFi.gatewayIP();
      staticIPPrefix = String(currentGW[0]) + "." + String(currentGW[1]) + "." +
                       String(currentGW[2]);
    } else {
      staticIPPrefix = "192.168.1";
    }

    log("WiFi config loaded: %s, %s, %s, %d, %s\n", wifiSSID.c_str(),
        wifiPassword.c_str(), staticIPPrefix.c_str(), staticIPLastOctet,
        useStaticIP ? "true" : "false");
  }

  // Load konfigurasi Motion
  if (doc.containsKey("motion")) {
    JsonObject motion = doc["motion"];
    motionCfg.junctionDev = motion["junctionDev"] | 0.5;
    motionCfg.minPlannerSpeed = motion["minPlannerSpeed"] | 0.0;
    motionCfg.enableInputShaping = motion["enableInputShaping"] | false;
    motionCfg.cancelOutReducer = motion["cancelOutReducer"] | true;

    shaper_enabled = motionCfg.enableInputShaping;
  }

  // Load konfigurasi Axis
  for (int i = 0; i < 3; i++) {
    const char *axisNames[] = {"X", "Y", "Z"};
    if (doc.containsKey(axisNames[i])) {
      JsonObject axisObj = doc[axisNames[i]];
      loadAxisConfig(axisObj, i);
    }
  }

  // Load konfigurasi Tool
  if (doc.containsKey("tool")) {
    JsonObject tool = doc["tool"];
    toolCfg.pinPwm = tool["pinPwm"];
    toolCfg.pinToolOn = tool["pinToolOn"] | 255;  // 255 = NC (Not Connected)
    toolCfg.pinZeroCross = tool["pinZeroCross"] | 22;  // Default GPIO22
    toolCfg.scale = tool["scale"];
    toolCfg.scale *= 10;
    toolCfg.mode = tool["mode"];
    toolCfg.pwmMode = tool["pwmMode"] | 0;
    toolCfg.useZeroCross = tool["useZeroCross"] | false;
    toolCfg.invertToolOn = tool["invertToolOn"] | false;
  }

  // Load konfigurasi Homing
  if (doc.containsKey("homing")) {
    JsonObject homing = doc["homing"];
    homingCfg.pinEndstop = homing["pinEndstop"] | D0;
    homingCfg.homingSpeed = homing["homingSpeed"] | 100.0;
    homingCfg.homingPullback = homing["homingPullback"] | 2.0;
  }

  // Load konfigurasi LCD
  if (doc.containsKey("lcd")) {
    JsonObject lcd = doc["lcd"];
    lcd_sda = lcd["sda"];
    lcd_sda2 = lcd["sda2"];
    lcd_rst = lcd["rst"];
    lcd_contrast = lcd["contrast"];
    lcd_scl = lcd["scl"];
    lcd_addr = lcd["addr"];
    lcd_kind = lcd["kind"];
    // check if TX used then canuseserial must be false
    canUseSerial = true;
    if (lcd_scl == TX || lcd_sda == TX || lcd_sda2 == TX) {
      canUseSerial = false;
    }
  }

  // Load konfigurasi System
  if (doc.containsKey("system")) {
    JsonObject system = doc["system"];
    systemCfg.broadcastPositionWhenJobRunning =
        system["broadcastPositionWhenJobRunning"] | false;
    systemCfg.motorStepPulseWidth = system["motorStepPulseWidth"] | 2;
    systemCfg.testLaserPower = system["testLaserPower"] | 255;
    systemCfg.testLaserTime = system["testLaserTime"] | 1;
  }

  // Load konfigurasi Karyacnc
  if (doc.containsKey("karyacnc")) {
    JsonObject karyacnc = doc["karyacnc"];
    karyacncIP = karyacnc["ip"] | "";
    karyacncToken = karyacnc["token"] | "";
    karyacncReportId = karyacnc["reportId"] | "";
  }

  // Load konfigurasi CNC Info
  if (doc.containsKey("cncInfo")) {
    JsonObject cncInfo = doc["cncInfo"];
    strncpy(cncName, cncInfo["name"] | "CNC Machine 1", 31);
    cncName[31] = '\0';
  } else {
    strncpy(cncName, "CNC Machine 1", 31);
    cncName[31] = '\0';
  }

  if (canUseSerial) {
    Serial.begin(115200);
  } else
    Serial.end();

  // Update pin global sesuai konfigurasi
  pinStep[0] = cfg[0].pinStep;
  pinDir[0] = cfg[0].pinDir;
  pinStep[1] = cfg[1].pinStep;
  pinDir[1] = cfg[1].pinDir;
  pinStep[2] = cfg[2].pinStep;
  pinDir[2] = cfg[2].pinDir;

  // Inisialisasi ulang shaper dan update pin
  initShaper(&shapers[0], &cfg[0], 0);
  initShaper(&shapers[1], &cfg[1], 1);
  initShaper(&shapers[2], &cfg[2], 2);

  // Update mode pin untuk pin baru dan hitung masker
  setupAxisPins();
  pinMode(toolCfg.pinPwm, OUTPUT);

  // Setup TOOLON pin jika diaktifkan
  if (toolCfg.pinToolOn < 255) {
    pinMode(toolCfg.pinToolOn, OUTPUT);
    digitalWrite(toolCfg.pinToolOn, toolCfg.invertToolOn ? HIGH : LOW); // Default off
  }

  // Setup Zero Cross pin jika diaktifkan
  if (toolCfg.useZeroCross && toolCfg.pinZeroCross >= 0) {
    pinMode(toolCfg.pinZeroCross, INPUT_PULLUP);
    #if defined(ESP8266)
      attachInterrupt(digitalPinToInterrupt(toolCfg.pinZeroCross), zeroCrossISR, RISING);
    #elif defined(ESP32)
      attachInterrupt(digitalPinToInterrupt(toolCfg.pinZeroCross), zeroCrossISR, RISING);
    #endif
    log("Zero Cross detection enabled on GPIO%d\n", toolCfg.pinZeroCross);
  }

  log("Init LCD\n");
  initUI();
  return true;
}

// -----------------------------------------------------------------------------
// Inisialisasi input shaper
// -----------------------------------------------------------------------------
void initShaper(AxisShaper *s, AxisConfig *cfg, int axis) {
  s->stepsPerMm = cfg->stepsPerMm;
  s->invStepsPerMm = 1.0f / cfg->stepsPerMm;
  s->numImpulses = 0;
  s->realStep = 0;
  s->stepPin = cfg->pinStep;
  s->stepMask = (1 << s->stepPin);

  // Clear all impulses
  for (int i = 0; i < 4; i++) {
    s->impulses[i].weight = 0;
    s->impulses[i].delay = 0;
  }

  float wn = 2 * PI * cfg->freq;
  float dampSq = cfg->damp * cfg->damp;
  float wd = wn * sqrtf(1 - dampSq);
  float sqrtTerm = sqrtf(1 - dampSq);
  float K = exp((-cfg->damp * PI) / sqrtTerm);
  int16_t td_ticks = (int16_t)((PI / wd * 1000000) / TICK_MICROS);

  if (cfg->shaperType == 0) {
    // None - Tanpa input shaper
    s->numImpulses = 1;
    s->impulses[0].weight = SHAPER_SCALE;
    s->impulses[0].delay = 0;
  } else if (cfg->shaperType == 1) {
    // ZVD - Zero Vibration and Derivative
    float denom = (1 + K) * (1 + K) * (1 + K);
    float floatImpulses[4] = {1.0 / denom, (3 * K) / denom, (3 * K * K) / denom,
                              (K * K * K) / denom};

    s->impulses[0].weight = (int16_t)(floatImpulses[0] * SHAPER_SCALE);
    s->impulses[0].delay = 0;
    s->impulses[1].weight = (int16_t)(floatImpulses[1] * SHAPER_SCALE);
    s->impulses[1].delay = td_ticks;
    s->impulses[2].weight = (int16_t)(floatImpulses[2] * SHAPER_SCALE);
    s->impulses[2].delay = 2 * td_ticks;
    s->impulses[3].weight = (int16_t)(floatImpulses[3] * SHAPER_SCALE);
    s->impulses[3].delay = 3 * td_ticks;
    s->numImpulses = 4;
  } else if (cfg->shaperType == 2) {
    // MZV - Modified Zero Vibration
    float a = 1.0 / (4 * K * K + 1);
    float b = (2 * K) * a;
    float c = (2 * K * K) * a;

    s->impulses[0].weight = (int16_t)(a * SHAPER_SCALE);
    s->impulses[0].delay = 0;
    s->impulses[1].weight = (int16_t)(b * SHAPER_SCALE);
    s->impulses[1].delay = td_ticks;
    s->impulses[2].weight = (int16_t)(c * SHAPER_SCALE);
    s->impulses[2].delay = 2 * td_ticks;
    s->impulses[3].weight = (int16_t)(c * SHAPER_SCALE);
    s->impulses[3].delay = 3 * td_ticks;
    s->numImpulses = 4;
  } else if (cfg->shaperType == 3) {
    // EI - Extra-Insensitive
    float A = 1.0 - exp(-cfg->damp * PI / sqrtTerm);
    float denom = 1 +
                  2 * K * exp(-cfg->damp * PI * (2 * PI - 1) / (2 * sqrtTerm)) +
                  K * K;
    float floatImpulses[4] = {
        A / denom,
        (A * K * exp(-cfg->damp * PI * (2 * PI - 1) / (2 * sqrtTerm))) / denom,
        (A * K * exp(-cfg->damp * PI * (2 * PI - 1) / (2 * sqrtTerm))) / denom,
        (A * K * K) / denom};

    s->impulses[0].weight = (int16_t)(floatImpulses[0] * SHAPER_SCALE);
    s->impulses[0].delay = 0;
    s->impulses[1].weight = (int16_t)(floatImpulses[1] * SHAPER_SCALE);
    s->impulses[1].delay = td_ticks;
    s->impulses[2].weight = (int16_t)(floatImpulses[2] * SHAPER_SCALE);
    s->impulses[2].delay = 2 * td_ticks;
    s->impulses[3].weight = (int16_t)(floatImpulses[3] * SHAPER_SCALE);
    s->impulses[3].delay = 3 * td_ticks;
    s->numImpulses = 4;
  }

  // Normalize weights to sum to SHAPER_SCALE
  int sum = 0;
  int nsum = 0;
  for (int i = 0; i < s->numImpulses; i++) {
    sum += s->impulses[i].weight;
  }
  if (sum == 0) sum = 1;
  for (int i = 0; i < s->numImpulses; i++) {
    s->impulses[i].weight = (s->impulses[i].weight * SHAPER_SCALE) / sum;
    nsum += s->impulses[i].weight;
  }
  s->impulses[0].weight += SHAPER_SCALE - nsum;

  // Check total delay against buffer size
  uint32_t totalDelay = s->impulses[s->numImpulses-1].delay;
  uint32_t n = SHAPER_BUFFER_SIZE - 3;
  log("Inisialisasi shaper axis %d, tipe %d\n", axis, cfg->shaperType);
  log("Freq %f damp %f\n", cfg->freq, cfg->damp);
  if (totalDelay > n) {
    log("Resizing shaper delay from %d to %d\n", totalDelay, n);
    for (int i = 0; i < s->numImpulses; i++) {
      s->impulses[i].delay =
          (int16_t)((float)s->impulses[i].delay * n / totalDelay);
    }
  } else n=totalDelay;

  s->maxDelayTicks = n;

  for (int i = 0; i < s->numImpulses; i++) {
    log("Impulse %d weight %d, delay %d\n", i, s->impulses[i].weight,
        s->impulses[i].delay);
  }
}

// -----------------------------------------------------------------------------
// Setup Axis Pins
// -----------------------------------------------------------------------------
void setupAxisPins() {
  for (int i = 0; i < 3; i++) {
    pinMode(cfg[i].pinStep, OUTPUT);
    pinMode(cfg[i].pinDir, OUTPUT);
  }

  maskDir[0] = (1 << pinDir[0]);
  maskDir[1] = (1 << pinDir[1]);
  maskDir[2] = (1 << pinDir[2]);
  maskToolPwm = (1 << toolCfg.pinPwm);
  
  // Setup mask untuk TOOLON pin jika diaktifkan
  if (toolCfg.pinToolOn < 255) {
    maskToolOn = (1 << toolCfg.pinToolOn);
  } else {
    maskToolOn = 0;
  }
}

// =============================================================================
// SECTION 10: NETWORK COMMUNICATION
// =============================================================================

// -----------------------------------------------------------------------------
// URL Encode Helper
// -----------------------------------------------------------------------------
String urlEncode(const String& str) {
  String encoded = "";
  char c;
  for (size_t i = 0; i < str.length(); i++) {
    c = str.charAt(i);
    if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
      encoded += c;
    } else if (c == ' ') {
      encoded += '+';
    } else {
      char buf[4];
      sprintf(buf, "%%%02X", (unsigned char)c);
      encoded += buf;
    }
  }
  return encoded;
}
// -----------------------------------------------------------------------------
// Auto Delete/Rename Job File
// Jika nama file diawali dengan "_", kurangi satu "_" saat job selesai.
// Jika setelah dikurangi tidak ada "_" lagi, hapus file.
// -----------------------------------------------------------------------------
void autoDeleteJobFile(const char* jobName) {
  String filename = String(jobName);
  
  // Cek apakah nama file diawali dengan "_"
  if (!filename.startsWith("_")) {
    return;
  }
  
  String oldPath = "/" + filename;
  
  // Hitung berapa banyak "_" di awal
  int underscoreCount = 0;
  for (int i = 0; i < filename.length(); i++) {
    if (filename.charAt(i) == '_') {
      underscoreCount++;
    } else {
      break;
    }
  }
  
  // Kurangi satu "_" dari awal
  String newFilename = filename.substring(1);
  String newPath = "/" + newFilename;
  
  // Cek apakah masih ada "_" di awal nama baru
  if (newFilename.startsWith("_")) {
    // Masih ada "_", rename file
    if (LittleFS.rename(oldPath, newPath)) {
      log("Auto-rename: %s -> %s\n", filename.c_str(), newFilename.c_str());
    } else {
      log("Auto-rename gagal: %s\n", filename.c_str());
    }
  } else {
    // Tidak ada "_" lagi, hapus file
    if (LittleFS.remove(oldPath)) {
      log("Auto-delete: %s (dihapus setelah selesai)\n", filename.c_str());
    } else {
      log("Auto-delete gagal: %s\n", filename.c_str());
    }
  }
}

// -----------------------------------------------------------------------------
// Report Job Completion
// -----------------------------------------------------------------------------
void reportJobComplete(const char* jobName, bool success) {
  if (karyacncIP.length() == 0) {
    return;
  }
  
  HTTPClient http;
  String url = "http://" + karyacncIP + ":8888/t";
  
  String message = String(cncName) + " - finish job " + String(jobName);
  
  String encodedBot = urlEncode(karyacncToken);
  String encodedId = urlEncode(karyacncReportId);
  String encodedMsg = urlEncode(message);
  
  url += "?bot=" + encodedBot + "&id=" + encodedId + "&t=" + encodedMsg;
  
  http.begin(karyacncClient, url);
  int httpCode = http.GET();
  http.end();
}

// -----------------------------------------------------------------------------
// Connect to WiFi
// -----------------------------------------------------------------------------
extern void d_text(int x, int y, String s);
extern void d_show();
extern void d_clear();

bool connectToWiFi() {
  if (wifiSSID.length() == 0) {
    return false;
  }

  log("Menghubungkan ke WiFi: %s %s\n", wifiSSID.c_str(), wifiPassword.c_str());

  if (useStaticIP && staticIPPrefix.length() > 0 && staticIPLastOctet > 0) {
    IPAddress staticIP;

    int a, b, c;
    if (sscanf(staticIPPrefix.c_str(), "%d.%d.%d", &a, &b, &c) == 3) {
      staticIP = IPAddress(a, b, c, staticIPLastOctet);
      WiFi.config(staticIP, gateway, subnet, dns);
      log("Menggunakan IP statis: %d.%d.%d.%d\n", a, b, c, staticIPLastOctet);
    }
  }

  WiFi.begin(wifiSSID.c_str(), wifiPassword.c_str());
#ifdef ESP8266
  WiFi.setSleepMode(WIFI_LIGHT_SLEEP);
#elif defined(ESP32)
  // Disable WiFi power saving on ESP32 for better network performance
  WiFi.setSleep(false);
#endif
  int attempts = 0;
  d_clear();
  d_text(0, 0, "Connecting to WiFi...");
  d_text(0, 1, wifiSSID);
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    d_text(attempts, 2, ".");
    d_show();
    delay(500);
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    log("\nWiFi Terhubung!\n");
    log("IP: %s\n", WiFi.localIP().toString().c_str());
    wifiConnected = true;
    isAccessPoint = false;
    return true;
  } else {
    log("\nKoneksi WiFi gagal\n");
    wifiConnected = false;
    return false;
  }
}

// -----------------------------------------------------------------------------
// Send JSON Response Helper
// -----------------------------------------------------------------------------
void sendJsonResponse(int code, const char *status, const char *message, bool restart) {
  doc.clear();
  doc["status"] = status;
  if (message)
    doc["message"] = message;
  if (restart)
    doc["restart"] = true;
  String output;
  serializeJson(doc, output);
  server.send(code, "application/json", output);
}

// -----------------------------------------------------------------------------
// Setup Web Server Routes
// -----------------------------------------------------------------------------
void setupRoutes() {
  // G-Code X encoder/decoder JS library
  server.onNotFound([]() {
    String path = server.uri();
    if (path == "/")
      path = "/index.html";
    String gzPath = path + ".gz";
    if (LittleFS.exists(path + ".html.gz")) {
      gzPath = path + ".html.gz";
      path = path + ".html";
    } else if (LittleFS.exists(path + ".html")) {
      gzPath = path + ".html.gz";
      path = path + ".html";
    }
    if (LittleFS.exists(gzPath) && LittleFS.exists(path)) {
      LittleFS.remove(path);
    }
    if (LittleFS.exists(gzPath) || LittleFS.exists(path)) {
      bool isGzip = LittleFS.exists(gzPath);
      File file = LittleFS.open(isGzip ? gzPath : path, "r");

      String contentType = "text/plain";
      if (path.endsWith(".html"))
        contentType = "text/html";
      else if (path.endsWith(".js"))
        contentType = "application/javascript";
      else if (path.endsWith(".css"))
        contentType = "text/css";

      server.streamFile(file, contentType);
      file.close();
    } else {
      server.send(404, "text/plain", "Not Found");
    }
  });

  // GET konfigurasi
  server.on("/api/config", HTTP_GET, []() {
    File configFile = LittleFS.open("/config.json", "r");
    if (configFile) {
      server.streamFile(configFile, "application/json");
      configFile.close();
    } else {
      server.send(404, "text/plain", "404: Not Found");
    }
  });

  // POST konfigurasi
  server.on("/api/config", HTTP_POST, []() {
    log("Simpan konfigurasi mulai\n");
    if (server.hasArg("plain")) {
      File configFile = LittleFS.open("/config.json", "w");
      if (configFile) {
        configFile.print(server.arg("plain"));
        configFile.close();
        log("Konfigurasi disimpan ke file\n");
        loadAllConfig();
        server.send(200, "text/plain", "OK");
      } else {
        server.send(500, "text/plain", "Failed to save config");
      }
    } else {
      server.send(400, "text/plain", "No JSON data");
    }
    log("Simpan konfigurasi selesai\n");
  });

  // GET daftar file
  server.on("/api/files", HTTP_GET, []() {
    String output = "";

#if defined(ESP8266)
    Dir dir = LittleFS.openDir("/");
    while (dir.next()) {
      if (!dir.isDirectory()) {
        String filename = dir.fileName();
        if (filename.endsWith(".gcode") || filename.endsWith(".nc") ||
            filename.endsWith(".txt") || filename.endsWith(".gx")) {
          output += filename + "," + String(dir.fileSize()) + "\n";
        }
      }
    }
#elif defined(ESP32)
    File root = LittleFS.open("/");
    File file = root.openNextFile();
    while(file){
      if (!file.isDirectory()) {
        String filename = file.name();
        if (filename.endsWith(".gcode") || filename.endsWith(".nc") || filename.endsWith(".txt") || filename.endsWith(".gx")) {
          output += filename + "," + String(file.size()) + "\n";
        }
      }
      file = root.openNextFile();
    }
#endif

    server.send(200, "text/plain", output);
  });

  // Halaman upload
  server.on("/upload", HTTP_GET,
            []() { server.send(200, "text/html", uploadHtml); });

  // Upload file
  server.on(
      "/upload", HTTP_POST, 
      []() { 
        bool noReport = server.hasArg("noReport") && server.arg("noReport") == "1";
        
        if (!noReport) {
          IPAddress clientIP = server.client().remoteIP();
          char newIP[16];
          snprintf(newIP, sizeof(newIP), "%d.%d.%d.%d", clientIP[0], clientIP[1], clientIP[2], clientIP[3]);
          
          if (strcmp(newIP, karyacncIP.c_str()) != 0 && strcmp(newIP, "0.0.0.0") != 0) {
            karyacncIP = String(newIP);
            log("[AUTO] Karyacnc IP set to: %s\n", newIP);
          }
        } else {
          log("[AUTO] Skipping karyacnc IP update (noReport flag set)\n");
        }
        
        server.send(200, "text/plain", "File berhasil diupload");
      },
      []() {
        HTTPUpload &upload = server.upload();

        if (upload.status == UPLOAD_FILE_START) {
          log("Upload dimulai: %s\n", upload.filename.c_str());
          fileU = LittleFS.open("/" + upload.filename, "w");
        } else if (upload.status == UPLOAD_FILE_WRITE) {
          if (fileU) {
            fileU.write(upload.buf, upload.currentSize);
          }
        } else if (upload.status == UPLOAD_FILE_END) {
          fileU.close();
          log("Upload selesai: %s\n", upload.filename.c_str());
        }
      });

  // Delete file
  server.on("/api/delete", HTTP_POST, []() {
    if (server.hasArg("file")) {
      String filename = server.arg("file");
      String filepath = "/" + filename;
      LittleFS.remove(filepath);
      server.send(200, "text/plain", "OK");
    }
  });

  // Mulai job
  server.on("/api/job/start", HTTP_POST, []() {
    if (server.hasArg("file") && !jobRunning) {
      startJob(server.arg("file"));
      server.send(200, "text/plain", "Job dimulai");
    } else {
      server.send(400, "text/plain", "Parameter file tidak ada");
    }
  });
  
  server.on("/startjob", HTTP_GET, []() {
    startJob(server.arg("jobname"));
    server.send(200, "text/html", "Start Ok");
  });
  
  server.on("/getfree", HTTP_GET, []() {
    #if defined(ESP32)
      size_t tBytes = LittleFS.totalBytes();
      size_t uBytes = LittleFS.usedBytes();
    #else
      FSInfo fs_info;
      LittleFS.info(fs_info);
      size_t tBytes = fs_info.totalBytes;
      size_t uBytes = fs_info.usedBytes;
    #endif
    server.send(200, "text/plain", "[" + String(tBytes) + "," + String(uBytes) + "]");
  });
  
  // Preview job
  server.on("/api/job/preview", HTTP_POST, []() {
    if (server.hasArg("file")) {
      server.send(200, "text/plain", "Preview dimulai");
      previewJob(server.arg("file"));
    } else {
      server.send(400, "text/plain", "Parameter file tidak ada");
    }
  });

  server.on("/api/file", HTTP_GET, []() {
    if (!server.hasArg("name")) {
      server.send(400, "text/plain", "Missing filename");
      return;
    }

    String filename = "/" + server.arg("name");

    if (!LittleFS.exists(filename)) {
      server.send(404, "text/plain", "File not found");
      return;
    }

    File file = LittleFS.open(filename, "r");
    server.streamFile(file, "text/plain");
    file.close();
  });
}

// -----------------------------------------------------------------------------
// Broadcast Position History via WebSocket (BINARY FORMAT)
// -----------------------------------------------------------------------------
void broadcastPositionHistory() {
  uint8_t buffer[512];
  uint16_t idx = 0;

  SYNC_START();
  uint32_t count = positionHistoryIndex;
  positionHistoryIndex = 0; // Reset early to allow Core 1 to continue filling

  buffer[idx++] = 0x01;
  buffer[idx++] = systemCfg.broadcastPositionWhenJobRunning ? (uint8_t)count : 0;
  
  if (systemCfg.broadcastPositionWhenJobRunning) {
    for (int i = 0; i < count; i++) {
      int32_t x = positionHistory[i].X;
      int32_t y = positionHistory[i].Y;
      int32_t z = positionHistory[i].Z;
      int32_t l = positionHistory[i].l;

      buffer[idx++] = x & 0xFF;
      buffer[idx++] = (x >> 8) & 0xFF;
      buffer[idx++] = (x >> 16) & 0xFF;
      buffer[idx++] = (x >> 24) & 0xFF;

      buffer[idx++] = y & 0xFF;
      buffer[idx++] = (y >> 8) & 0xFF;
      buffer[idx++] = (y >> 16) & 0xFF;
      buffer[idx++] = (y >> 24) & 0xFF;

      buffer[idx++] = z & 0xFF;
      buffer[idx++] = (z >> 8) & 0xFF;
      buffer[idx++] = (z >> 16) & 0xFF;
      buffer[idx++] = (z >> 24) & 0xFF;

      buffer[idx++] = l & 0xFF;
      buffer[idx++] = (l >> 8) & 0xFF;
      buffer[idx++] = (l >> 16) & 0xFF;
      buffer[idx++] = (l >> 24) & 0xFF;
    }
  }
  buffer[idx++] = jobRunning ? 1 : 0;
  buffer[idx++] = jobPaused ? 1 : 0;

  if (jobFileSize > 0) {
    progressPercent = (int)((jobBytesRead * 100) / jobFileSize);
    if (progressPercent > 100)
      progressPercent = 100;
  } else {
    progressPercent = 0;
  }

  buffer[idx++] = (uint8_t)progressPercent;

  uint8_t nameLen = (uint8_t)strlen(currentJobFilename.c_str());
  buffer[idx++] = nameLen;
  if (nameLen > 0) {
    memcpy(buffer + idx, currentJobFilename.c_str(), nameLen);
    idx += nameLen;
  }
  SYNC_END();

  if (idx > 0) {
    webSocket.broadcastBIN(buffer, idx);
  }
}

// -----------------------------------------------------------------------------
// Record Current Position to History
// -----------------------------------------------------------------------------
void recordPosition() {
  // if (!systemCfg.broadcastPositionWhenJobRunning) return;

  SYNC_START();
  if (positionHistoryIndex < POSITION_HISTORY_SIZE) {
    if (systemCfg.broadcastPositionWhenJobRunning) {
      positionHistory[positionHistoryIndex].X =
          (int32_t)(shapers[0].realStep * 100.0 * shapers[0].invStepsPerMm);
      positionHistory[positionHistoryIndex].Y =
          (int32_t)(shapers[1].realStep * 100.0 * shapers[1].invStepsPerMm);
      positionHistory[positionHistoryIndex].Z =
          (int32_t)(shapers[2].realStep * 100.0 * shapers[2].invStepsPerMm);
      positionHistory[positionHistoryIndex].l = pwmValue;
    }
    positionHistoryIndex++;
  }
  SYNC_END();
}

// -----------------------------------------------------------------------------
// WebSocket Event Handler
// -----------------------------------------------------------------------------
void webSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  switch (type) {
  case WStype_DISCONNECTED:
    break;
  case WStype_CONNECTED:
    break;
  case WStype_TEXT:
    break;
  case WStype_BIN:
    if (length >= 1) {
      uint8_t cmd = payload[0];
      switch (cmd) {
        case 0x10: {
          if (length >= 13) {
            float distX, distY, distZ;
            memcpy(&distX, payload + 1, 4);
            memcpy(&distY, payload + 5, 4);
            memcpy(&distZ, payload + 9, 4);
            if (!jobRunning) {
              jogMulti(distX, distY, distZ);
            }
          }
          break;
        }
        case 0x11:
          jobPaused = true;
          break;
        case 0x12:
          jobPaused = false;
          break;
        case 0x13:
          stopJob();
          break;
        case 0x14: {
          if (length >= 3) {
            int16_t speed;
            memcpy(&speed, payload + 1, 2);
            setGlobalSpeed(speed);
          }
          break;
        }
        case 0x15: {
          if (!jobRunning) {
            if (toolCfg.mode == 0) {
              if (length >= 2) {
                uint8_t power = payload[1];
                setToolPower(power);
              } else {
                setToolPower(pwmValue > 0 ? 0 : 255);
              }
            } else {
              testLaser();
            }
          }
          break;
        }
        case 0x16:
          resetAll();
          break;
        case 0x17: {
          if (length >= 2 && !isHoming) {
            uint8_t axis = payload[1];
            if (axis <= 3) {
              startHoming(axis);
            }
          }
          break;
        }
        case 0x20: {
          uint8_t response[3];
          response[0] = 0xA0;
          int16_t speed = getGlobalSpeed();
          memcpy(response + 1, &speed, 2);
          webSocket.sendBIN(num, response, 3);
          break;
        }
        case 0x21: {
          if (jobFileSize > 0) {
            progressPercent = (int)((jobBytesRead * 100) / jobFileSize);
            if (progressPercent > 100)
              progressPercent = 100;
          } else {
            progressPercent = 0;
          }
          
          uint8_t nameLen = (uint8_t)strlen(currentJobFilename.c_str());
          uint8_t response[7 + nameLen];
          uint16_t idx = 0;
          response[idx++] = 0xA1;
          response[idx++] = jobRunning ? 1 : 0;
          response[idx++] = jobPaused ? 1 : 0;
          memcpy(response + idx, currentJobFilename.c_str(), nameLen);
          idx += nameLen;
          response[idx++] = nameLen;
          memcpy(response + idx, &jobBytesRead, 4);
          idx += 4;
          memcpy(response + idx, &jobFileSize, 4);
          idx += 4;
          response[idx++] = progressPercent;
          webSocket.sendBIN(num, response, idx);
          break;
        }
      }
    }
    break;
  }
}

// =============================================================================
// SECTION 12: SETUP & LOOP
// =============================================================================

#if defined(ESP32)
// -----------------------------------------------------------------------------
// Task untuk Core 0 - Menangani Network, Parser, dan UI
// -----------------------------------------------------------------------------
void systemTask(void *pvParameters) {
  log("System Task dimulai pada Core 0\n");
  for (;;) {
    processJob();
    
    // Handle Network
    server.handleClient();
    webSocket.loop();
    ArduinoOTA.handle();

    // UI can be slow, handle periodically
    static uint32_t lastUiTime = 0;
    if (millis() - lastUiTime > 50) {
       ui_loop();
       lastUiTime = millis();
    }

    // Performance monitoring: log average ISR cycles every second
    static uint32_t lastPerfLog = 0;
    // if (millis() - lastPerfLog > 1000) {
    //   if (avgCycle > 0) {
    //     log("[PERF] ISR avg cycles: %u (%u%% load)\n", 
    //         avgCycle, (avgCycle * 100) / (240 * TICK_MICROS)); // 240MHz assumption
    //   }
    //   lastPerfLog = millis();
    // }

    // Check if position history buffer is full and broadcast from Core 0
    if (positionHistoryIndex >= POSITION_HISTORY_SIZE) {
      broadcastPositionHistory();
    }
    
    vTaskDelay(1); // Berikan kesempatan IDLE task Core 0
  }
}
#endif

// -----------------------------------------------------------------------------
// Setup awal
// -----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  canUseSerial = true;

  currentToolPower = 0;

  log("Memulai filesystem...\n");
#if defined(ESP8266)
  if (!LittleFS.begin()) {
    log("Gagal memulai LittleFS, mencoba format...\n");
    LittleFS.format();
    LittleFS.begin();
  }
#elif defined(ESP32)
  if (!LittleFS.begin(true)) {
    log("Gagal memulai LittleFS, mencoba format...\n");
    LittleFS.format();
    LittleFS.begin(true);
  }
#endif

  log("Load config\n");
  loadAllConfig();


  setupEndstopPin();
  log("Endstop pin: %d\n", homingCfg.pinEndstop);

  log("Configured SSID: %s\n", wifiSSID.c_str());
  log("Use Static IP: %s\n", useStaticIP ? "Yes" : "No");

  if (connectToWiFi()) {
    log("Mode: WiFi Station\n");
    log("Station IP: %s\n", WiFi.localIP().toString().c_str());

    IPAddress ip = WiFi.localIP();
    sprintf(cncIP, "%d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
  } else {
    log("WiFi connection failed, starting AP mode\n");
    WiFi.mode(WIFI_AP);
#if defined(ESP8266)
    WiFi.softAP(cncName, apPassword);
#elif defined(ESP32)
    WiFi.softAP(cncName, apPassword);
#endif
    isAccessPoint = true;
    log("AP Dimulai: %s\n", cncName);
    log("AP IP: %s\n", WiFi.softAPIP().toString().c_str());

    IPAddress ip = WiFi.softAPIP();
    sprintf(cncIP, "%d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
  }

  log("CNC IP: %s, Name: %s\n", cncIP, cncName);

  setupRoutes();

  webSocket.begin();
  webSocket.disableHeartbeat();
  webSocket.onEvent(webSocketEvent);

  // Setup OTA
  ArduinoOTA.onStart([]() {
    String type;
    if (ArduinoOTA.getCommand() == U_FLASH) {
      type = "sketch";
    } else {
      type = "filesystem";
    }
    log("Start updating %s\n", type.c_str());
  });
  ArduinoOTA.onEnd([]() { log("\nEnd"); });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
  });
  ArduinoOTA.onError([](ota_error_t error) {
    log("Error[%u]: ", error);
    if (error == OTA_AUTH_ERROR) {
      log("Auth Failed\n");
    } else if (error == OTA_BEGIN_ERROR) {
      log("Begin Failed\n");
    } else if (error == OTA_CONNECT_ERROR) {
      log("Connect Failed\n");
    } else if (error == OTA_RECEIVE_ERROR) {
      log("Receive Failed\n");
    } else if (error == OTA_END_ERROR) {
      log("End Failed\n");
    }
  });
  ArduinoOTA.begin();

  resetAll();
  initUI();
  server.begin();
  log("HTTP Server Dimulai on port 80\n");

#if defined(ESP32)
  // Buat task untuk Core 0 sebelum timer dimulai
  xTaskCreatePinnedToCore(
    systemTask,
    "SystemTask",
    8192,
    NULL,
    1,
    NULL,
    0 // Core 0
  );
#endif

#if defined(ESP8266)
  timer1_attachInterrupt(shaperISR);
  timer1_enable(TIM_DIV16, TIM_EDGE, TIM_LOOP);
  timer1_write(TICK_MICROS * 5);
#elif defined(ESP32)
  hw_timer_t *timer = NULL;
  timer = timerBegin(1000000 / TICK_MICROS);
  timerAttachInterrupt(timer, &shaperISR);
  timerAlarm(timer, 1, true, 0);
#endif
  log("Timer started\n");
  // Cek apakah ada saved state dari power-fail
  if (loadPowerFailState()) {
    log("!!! POWER-FAIL STATE DETECTED - Auto Resume !!!\n");
    log("Saved steps: X=%ld Y=%ld Z=%ld\n", 
        resumeState.realStepX, resumeState.realStepY, resumeState.realStepZ);
  }

  // Apply resume state jika perlu
  if (needResume) {
    log("Auto-resuming position...\n");
    // Set posisi mesin ke step count tersimpan (tanpa gerakan fisik)
    shapers[0].realStep = resumeState.realStepX;
    shapers[1].realStep = resumeState.realStepY;
    shapers[2].realStep = resumeState.realStepZ;
    updateRealPos();

    // Update job start position juga
    JobX = resumeState.jobX;
    JobY = resumeState.jobY;
    JobZ = resumeState.jobZ;
    
    log("Position restored: X=%.3f Y=%.3f Z=%.3f\n", cx1, cy1, cz1);
    
    // Reset flag
    needResume = false;
    resumeState.valid = false;
  }
  // testing power fail, 1 menit dari mesin start, gerakkan mesin
  // lastZeroCrossTimeMs = millis()+30000;
  // toolCfg.useZeroCross = true;

}

// -----------------------------------------------------------------------------
// Loop utama
// -----------------------------------------------------------------------------
void coreloop(){
  static uint32_t lastWiFiYield = 0;
  static uint32_t lastWiFiHandle = 0;
  
#if defined(ESP8266)
  if (!jobRunning) ArduinoOTA.handle();
  uint32_t now = millis();
  if (now - lastWiFiHandle >= 5) { 
    lastWiFiHandle = now;
    uint32_t sebFree = (sebhead >= sebtail) ? 
                       (STEP_EVENT_BUFFER_SIZE - (sebhead - sebtail)) : 
                       (sebtail - sebhead);
    if ((sebFree < (STEP_EVENT_BUFFER_SIZE >> 2)) || !jobRunning || jobPaused || stopping) {
      server.handleClient();
      webSocket.loop();
    }
  }
  if (now - lastWiFiYield >= 1) { 
    lastWiFiYield = now;
    yield();
  }

#endif

  // Record position periodically
  if (absTime - lastRecordTime > (50000 / TICK_MICROS)) {
    lastRecordTime = absTime;
    recordPosition();
#if defined(ESP8266)
    ui_loop();
    if (positionHistoryIndex >= POSITION_HISTORY_SIZE) {
      broadcastPositionHistory();
    }

#endif
  }
  motionloop();
}

void loop() {
  // Deteksi mati PLN - cek jika zero-cross tidak terdeteksi dalam waktu tertentu
  if (toolCfg.useZeroCross && !powerFailDetected && !stateSaved) {
    int32_t elapsedSinceZC = millis() - lastZeroCrossTimeMs;

    if (elapsedSinceZC > POWER_FAIL_THRESHOLD_MS && lastZeroCrossTimeMs > 0) {
      powerFailDetected = true;
      log("POWER FAIL DETECTED! Elapsed since ZC: %d ms\n", elapsedSinceZC);
      
      // Simpan state sebelum mati
      savePowerFailState();
    }
  }

#if defined(ESP8266)
  processJob();
#endif
  coreloop();
#if defined(ESP32)
  vTaskDelay(1); // Berikan kesempatan IDLE task Core 1
#endif
}
