// UI PART - Menu LCD Sederhana untuk CNC Controller

#include <Arduino.h>
#if defined(ESP8266)
#include <ESP8266WiFi.h>
#elif defined(ESP32)
#include <WiFi.h>
#endif
#include "karyalcd.h"
#include "structures.h"
#include <LittleFS.h>
#include <stdint.h>

// ============================================
// LCD Configuration
// ============================================
#ifdef ESP8266
int lcd_rst = D3;
int lcd_sda = D3;
int lcd_sda2 = D1;
int lcd_contrast = 6;
int lcd_scl = D2;
int lcd_addr = 0x3c;
int lcd_kind = KIND_ST7565;
int lIR_KEY = D3;
#else
int lcd_rst = IO26;
int lcd_sda = IO26;
int lcd_sda2 = IO25;
int lcd_contrast = 6;
int lcd_scl = IO27;
int lcd_addr = 0x3c;
int lcd_kind = KIND_ST7565;
int lIR_KEY = 3;
#endif
bool IR_ok;
float LCD_Y = 13.2;
float LCD_X = 6.4;
int YOFS = 0;
int XOFS = 0;
int LINES = 5;
bool oledready = false;
KaryaLCD xdisplay(KIND_ST7565); // Default type, akan diupdate di initUI()

// ============================================
// IR Key Definitions
// ============================================

#define IRK_1 0x45
#define IRK_2 0x46
#define IRK_3 0x47
#define IRK_4 0x44
#define IRK_5 0x40
#define IRK_6 0x43
#define IRK_7 0x7
#define IRK_8 0x15
#define IRK_9 0x9
#define IRK_0 0x19
#define IRK_X 0x16
#define IRK_H 0xD
#define IRK_UP 0x18
#define IRK_LF 0x8
#define IRK_RG 0x5A
#define IRK_DN 0x52
#define IRK_OK 0x1C

#define RM4(n) (n + 1024)
#define IRK4_I_II RM4(10)
#define IRK4_INPUT RM4(48)
#define IRK4_SHAPING RM4(11)

#define IRK4_QMENU RM4(69)
#define IRK4_REVEAL RM4(42)

#define IRK4_OK RM4(68)
#define IRK4_PAUSE RM4(186)
#define IRK4_PLAY RM4(176)
#define IRK4_SLOWDOWN RM4(143)
#define IRK4_FASTER RM4(142)
#define IRK4_JOBINDEX RM4(112)
#define IRK4_EXIT RM4(91)
#define IRK4_SETTINGS RM4(67)
#define IRK4_ZUP RM4(0)
#define IRK4_ZDN RM4(1)
#define IRK4_SPINDLEUP RM4(2)
#define IRK4_SPINDLEDN RM4(3)
#define IRK4_BACK2 RM4(40)
#define IRK4_BACK RM4(7)
#define IRK4_UP RM4(64)
#define IRK4_LF RM4(7)
#define IRK4_RG RM4(6)
#define IRK4_DN RM4(65)
#define IRK4_X RM4(83)
#define IRK4_H RM4(26)
#define IRK4_1 RM4(17)
#define IRK4_2 RM4(18)
#define IRK4_3 RM4(19)
#define IRK4_4 RM4(20)
#define IRK4_5 RM4(21)
#define IRK4_6 RM4(22)
#define IRK4_7 RM4(23)
#define IRK4_8 RM4(24)
#define IRK4_9 RM4(25)
#define IRK4_0 RM4(16)
#define IRK4_STOP RM4(177)
#define IRK4_POWER RM4(8)
#define IRK4_DOT1 1138
#define IRK4_DOT2 1137
#define IRK4_DOT3 1123
#define IRK4_DOT4 1121

// ============================================
// Extern Variables dari cnc.ino
// ============================================
extern bool IR_ok;
extern int lIR_KEY;
extern float cx1, cy1, cz1;
extern volatile int pwmValue;
extern int globalSpeed;
extern bool jobRunning;
extern bool jobPaused;
extern String currentJobFilename;
extern int progressPercent;
extern volatile uint32_t absTime;
extern uint32_t jobStartTime;
extern uint32_t lastJobDuration;
float lastJobSize[2];

extern int positionHistoryIndex;
extern struct PositionRecord positionHistory[];
extern void addmove(float cf, float cx2, float cy2, float cz2, int toolPower,
                    int g0 = 1, int rel = 0, bool jog = false);

// #define TICK_MICROS 10

// ============================================
// IR Functions
// ============================================
// extern bool IRBegin(int pin);
// extern void IREnd(int pin);
// extern bool IRAvailable();

// IRRead is defined in karyalcd.h as Nec_data_t IRRead()

// ============================================
// Menu System Variables
// ============================================
int menu_index = 99; // Default: info display
int menu_page_le = 0;
String *menu_t;
int *menu_pos;
int *menu_page;
int menu_col = 1;
int jogMul = 100;
bool useJobSize=false;


typedef void (*Tdrawmenu)(void);
typedef void (*Tclickmenu)(int);
Tdrawmenu menu_f;
Tclickmenu menu_click;
Tdrawmenu menu_exit = 0;

// ============================================
// Menu Data Structures
// ============================================

// Menu 99: Info Display (tidak punya text array)
int menu_99_pos = 0;
int menu_99_page = 0;

// Menu 0: Main Menu
int menu_0_pos = 0;
int menu_0_page = 0;
String menu_0_t[] = {"Main Menu", "Set Zero", "My Jobs", "Go to zero",
                     "Go to job start"};

// Menu 2: Job List
#define NUMJOBS 30
int menu_2_pos = 0;
int menu_2_page = 0;
String menu_2_t[(NUMJOBS + 1) * 2]; // [name, size, name, size, ...]

// Menu 80: Confirmation
int menu_80_pos = 0;
int menu_80_page = 0;
String menu_80_t[] = {"", "YES", "NO"};

String selectedJobName;

// ============================================
// IR Functions
// ============================================
void IR_setup() { IR_ok = IRBegin(lIR_KEY); }

void IR_end() {
  IREnd(lIR_KEY);
  IR_ok = false;
}

bool canrepeat(int n) {
  return (n == IRK4_OK || n == IRK4_UP || n == IRK4_DN || n == IRK4_LF ||
          n == IRK4_RG);
}

int lok, lad, rep;

int getRemoteKey() {
  // put your main code here, to run repeatedly:
  if (IRAvailable()) {
    auto data = IRRead();
    int ok = data.command & 255;
    int ad = data.address & 255;
    if (ok != 0 || ad != 255) {
    }
    if (ok == 0 && ad == 255) {
      if (!canrepeat((lad * 256) + lok))
        return 0;
      rep++;
    } else {
      rep = 1;
      lok = ok;
      lad = ad;
    }
    return (lad * 256) + lok;
  }
  return 0;
}

// ============================================
// LCD Helper Functions
// ============================================
void d_clear() { xdisplay.clear(); }

void d_show() {
  IR_end();
  xdisplay.display();
  IR_setup();
}

void d_setcolor(uint8_t c) { xdisplay.setColor((OLEDDISPLAY_COLOR)c); }

void d_text(int x, int y, String s) {
  xdisplay.drawString((x)*LCD_X + XOFS, (y)*LCD_Y + YOFS, s);
}

int d_w() {
  // Hardcoded width for different LCD types
  switch (lcd_kind) {
  case 0:
    return 162; // NK1661
  case 1:
    return 96; // NK1202
  case 2:
    return 128; // NK6100
  case 3:
    return 128; // OLED1306
  case 4:
    return 128; // ST7565
  case 5:
    return 160; // ST7735
  case 6:
    return 160; // LCD2004
  default:
    return 128;
  }
}

void d_rect(int a, int b, int c, int d) { xdisplay.drawRect(a, b, c, d); }

void d_frect(int a, int b, int c, int d) { xdisplay.fillRect(a, b, c, d); }

// ============================================
// Uptime Helper
// ============================================
String uptime(long w) {
  long days = 0;
  long hours = 0;
  long mins = 0;
  long secs = 0;
  secs = w / 1000;
  mins = secs / 60;
  hours = mins / 60;
  days = hours / 24;
  secs = secs - (mins * 60);
  mins = mins - (hours * 60);
  hours = hours - (days * 24);

  String ups = "";
  if (days > 0) {
    ups += String(days) + " day ";
  }
  ups += String(hours) + ":";
  ups += String(mins) + ":";
  ups += String(secs);
  return ups;
}

// Format waktu singkat untuk LCD (MM:SS atau H:MM:SS)
String formatTimeShort(long ms) {
  long secs = ms / 1000;
  long mins = secs / 60;
  long hours = mins / 60;
  secs = secs % 60;
  mins = mins % 60;
  
  String result = "";
  if (hours > 0) {
    result += String(hours) + ":";
    if (mins < 10) result += "0";
  }
  result += String(mins) + ":";
  if (secs < 10) result += "0";
  result += String(secs);
  return result;
}

// ============================================
// Get Global Speed Helper
// ============================================
extern int getGlobalSpeed(); // Didefinisikan di cnc.ino

// ============================================
// Menu Functions
// ============================================

void default_exit(void) {}

void load_menu(int index, String *menu, int le, int col, int *pos, int *page,
               void (*f)(void), void (*fc)(int)) {
  menu_index = index;
  menu_pos = pos;
  menu_page_le = (le - col) / col - 1;
  menu_page = page;
  menu_t = menu;
  menu_f = f;
  menu_click = fc;
  menu_col = col;

  if (menu_exit)
    menu_exit();
  menu_exit = default_exit;

  if (oledready && f)
    f();
}
/*
   ONCLICK
*/

Tclickmenu confirm_click;
#define LEN(x) (sizeof(x) / sizeof(x[0]))
#define LOADINFO()                                                             \
  load_menu(99, NULL, 0, 1, &menu_99_pos, &menu_99_page, draw_info,            \
            menu_99_click)
#define LOADMENU(xx)                                                           \
  load_menu(xx, menu_##xx##_t, LEN(menu_##xx##_t), 1, &menu_##xx##_pos,        \
            &menu_##xx##_page, draw_menu, menu_##xx##_click)

#define LOADCONFIRM(T, clickok)                                                \
  menu_80_t[0] = T;                                                            \
  confirm_click = clickok;                                                     \
  LOADMENU(80);


// ============================================
// Draw Functions
// ============================================
float lastx = 0;
float lasty = 0;
float lastz = 0;
float lastV = 0;
uint32_t lcalcV = 0;
void draw_info(void) {
  d_clear();
  d_setcolor(WHITE);

  // Line 0: IP + Speed
  // String ip = WiFi.localIP().toString();
  extern char cncIP[];
  d_text(0, 0, cncIP);
  extern bool shaper_enabled;
  if (shaper_enabled)
    d_text(10, 0, "iS");

  d_text(13, 2, "Fr" + String(getGlobalSpeed()));

  // Line 1: Position X/Y/Z
  // float x = positionHistory[positionHistoryIndex].X * 0.01;
  // float y = positionHistory[positionHistoryIndex].Y * 0.01;
  // float z = positionHistory[positionHistoryIndex].Z * 0.01;
  extern AxisShaper shapers[3];
  float x = shapers[0].realStep * shapers[0].invStepsPerMm;
  float y = shapers[1].realStep * shapers[1].invStepsPerMm;
  float z = shapers[2].realStep * shapers[2].invStepsPerMm;
  // float x=cx1;
  // float y=cy1;
  // float z=cz1;

  if (absTime - lcalcV > 0) {
    lastx -= x;
    lasty -= y;
    lastz -= z;
    lastV = sqrt(lastx * lastx + lasty * lasty + lastz * lastz) /
            ((float)(absTime - lcalcV) * TICK_MICROS * 10.0 / 10000000);
    lastx = x;
    lasty = y;
    lastz = z;
    lcalcV = absTime;
  }

  char buf[32];
  sprintf(buf, "X%2.1f", x);
  d_text(1, 1, buf);

  sprintf(buf, "Y%2.1f", y);
  d_text(8, 1, buf);

  sprintf(buf, "Z%2.1f", z);
  d_text(15, 1, buf);

  sprintf(buf, "V%2.1f", lastV);
  d_text(13, 0, buf);

  // Line 2: Tool Power
  int power = (pwmValue * 100) / 256;
  d_text(0, 2, "S " + String(power) + "%");

  // Line 3: Job Status
  if (jobRunning) {
    String status = jobPaused ? "Paused" : currentJobFilename;
    status += " " + String(progressPercent) + "%";
    d_text(0, 3, status);
  } else {
    if (useJobSize) 
      d_text(0, 3, "Jog by jobsize"); 
    else
      d_text(0, 3, "Jog: " + String(jogMul));
  }
  
  // Line 4: Job Time (left) and Uptime (right)
  if (jobRunning)lastJobDuration=(millis() - jobStartTime);
  String jobTimeStr = "J" + formatTimeShort(lastJobDuration);
  d_text(0, 4, jobTimeStr);
  
  // Uptime di kanan (asumsi LCD lebar ~21 karakter)
  String upStr = "U" + formatTimeShort(millis());
  int upX = 20 - upStr.length();
  if (upX < 10) upX = 10; // Minimal posisi 10 agar tidak bertabrakan
  d_text(upX, 4, upStr);

  d_show();
}

void draw_menu(void) {
  d_clear();
  d_setcolor(WHITE);

  d_text(0, 0, *menu_t);
  d_rect(0, LCD_Y - 2, d_w(), 1);
  d_frect(0, LCD_Y * (1 + *menu_pos - *menu_page) - 1, d_w() + 2, LCD_Y);

  for (int i = 0; i < LINES - 1; i++) {
    int j = i + *menu_page;
    if (j > menu_page_le)
      break;

    d_setcolor(j == *menu_pos ? 0 : 1); // 0=BLACK, 1=WHITE untuk ST7565
    d_text(1, i + 1, *(menu_t + j * menu_col + menu_col));
  }

  d_show();
}

// ============================================
// Job Functions
// ============================================

int getJobs(void) {
  menu_2_t[0] = "File";
  menu_2_t[1] = "Kb";

  int i = 0;

#if defined(ESP8266)
  Dir dir = LittleFS.openDir("/");
  while (dir.next() && i < NUMJOBS) {
    String filename = dir.fileName();
    if (filename.endsWith(".gcode")) {
      // Hapus ".gcode" dari nama
      filename.remove(filename.length() - 6);

      menu_2_t[i * 2 + 2] = filename;
      menu_2_t[i * 2 + 3] = String(dir.fileSize() / 1024);
      i++;
    }
  }
#elif defined(ESP32)
  File root = LittleFS.open("/");
  File file = root.openNextFile();
  while (file && i < NUMJOBS) {
    String filename = file.name();
    if (filename.endsWith(".gcode")) {
      // Hapus ".gcode" dari nama
      filename.remove(filename.length() - 6);

      menu_2_t[i * 2 + 2] = filename;
      menu_2_t[i * 2 + 3] = String(file.size() / 1024);
      i++;
    }
    file = root.openNextFile();
  }
#endif

  return i * 2 + 2;
}

void executeJob(int confirmed);
void menu_99_click(int a);
void menu_80_click(int a);
void menu_2_click(int a);
void menu_0_click(int a);
void LOADMENU2FAIL(int a) {
  if (a) {
    extern void stopJob();
    stopJob();
  }
  LOADMENU(0);
}
void LOADMENU2(void) {
  if (!jobRunning) {
    load_menu(2, menu_2_t, getJobs(), 2, &menu_2_pos, &menu_2_page, draw_menu,
              menu_2_click);
  } else {
    LOADCONFIRM(("Stop running job ?"), LOADMENU2FAIL); // CONFIRMATION MENU
  }
}
void initUI();
void resetLCD(){
  log0("reset lcd!\n");
  initUI();
  LOADINFO();
}

void menu_0_click(int a) {
  if (a == IRK_LF || a == IRK4_LF || a == IRK4_BACK2) {
    LOADINFO();
    return;
  }

  if (a == IRK_OK || a == IRK4_OK) {
    switch (*menu_pos) {
    case 0: // Set Zero
      extern void resetAll();
      resetAll();
      LOADINFO();
      break;

    case 1: // My Jobs
      LOADMENU2();
      break;

    case 2: // Go to zero
      if (!jobRunning) {
        addmove(100, 0, 0, 15, 0, 1, 1, false);
        addmove(100, 0, 0, cz1, 0, 1, 0, false);
        addmove(100, 0, 0, -15, 0, 1, 1, false);
        LOADINFO();
      }
      break;
    case 3: // Go to job start
      if (!jobRunning) {
        extern float JobX, JobY, JobZ;
        log0("Go to job start X: %f, Y: %f, Z: %f\n", JobX, JobY, JobZ);
        addmove(100, 0, 0, 15, 0, 1, 1, false);         // Lift Z relative
        addmove(100, JobX, JobY, cz1, 0, 1, 0, false);  // Move XY Absolute, Z stays
        addmove(100, JobX, JobY, JobZ, 0, 1, 0, false); // Move Z Absolute
        LOADINFO();
      }
      break;
    }
  }
}

void menu_99_click(int a) {
  if (a == IRK_OK || a == IRK4_OK) {
    LOADMENU(0);
  }
}

void menu_80_click(int a) {
  if (a == IRK_OK || a == IRK_LF || a == IRK4_OK || a == IRK4_LF ||
      a == IRK4_BACK2) {
    int res = (a == IRK_OK || a == IRK4_OK) && (*menu_pos == 0);
    confirm_click(res);
  }
}

void menu_2_click(int a) {
  if (a == IRK_LF || a == IRK4_LF || a == IRK4_BACK2) {
    LOADMENU(0);
    return;
  }

  if (a == IRK_OK || a == IRK4_OK) {
    selectedJobName = menu_2_t[(*menu_pos) * 2 + 2] + ".gcode";
    LOADCONFIRM(("Run " + selectedJobName + "?"), executeJob);
  }
  if (a == IRK4_REVEAL) {
    selectedJobName = menu_2_t[(*menu_pos) * 2 + 2] + ".gcode";
    extern void previewJob(String filename);
    previewJob(selectedJobName);
    // LOADINFO();
  }

  float x, y, z;
  x = 0;
  y = 0;
  z = 0;
  switch (a) {
  case IRK_1:
  case IRK4_1:
    z = 1;
    break;
  case IRK_7:
  case IRK4_7:
    z = -1;
    break;
  case IRK_3:
  case IRK4_3:
    z = 0.5;
    break;
  case IRK_9:
  case IRK4_9:
    z = -0.5;
    break;
  case IRK_2:
  case IRK4_2:
    y = -1;
    break;
  case IRK_4:
  case IRK4_4:
    x = -1;
    break;
  case IRK_6:
  case IRK4_6:
    x = 1;
    break;
  case IRK_8:
  case IRK4_8:
    y = 1;
    break;
  default:
    return;
  }

  if (x != 0 || y != 0 || z != 0) {
    addmove(100, x, y, z, 0, 1, 1,true);
  }
}

void executeJob(int confirmed) {
  if (confirmed) {
    // Panggil startJob dari cnc.ino
    extern void startJob(String filename);
    startJob(selectedJobName);
    LOADINFO();
  } else {
    LOADMENU2();
  }
}

// ============================================
// IR UI Loop
// ============================================
extern void setToolPower(int power);
extern void testLaser();
int ir_oled_loop(int icommand) {
  // Update LCD tiap 300ms jika tidak ada tombol ditekan
  uint32_t cm = micros();
  if (icommand == 0 && (absTime - ldisplayTime > 100000 / TICK_MICROS)) {
    ldisplayTime = absTime;
    if (menu_index == 99 && menu_f) {
      menu_f();
    }
    return 0;
  }

  // Handle special keys untuk info screen
  switch (icommand) {
  case IRK4_PAUSE:
    if (jobRunning) {
      extern void toggleJobPause();
      toggleJobPause();
    }
    return 0;
  case IRK_OK:
  case IRK4_OK:
    if (menu_index == 99) {
      menu_99_click(icommand);
      return 0;
    }
    break;
  case IRK4_POWER:
    if (!jobRunning) {
      resetLCD();
    }
    break;
  case IRK4_SHAPING:
    if (!jobRunning) {
      extern bool shaper_enabled;
      shaper_enabled = !shaper_enabled;
    }
    break;
  case IRK4_STOP:
    if (jobRunning) {
      extern void stopJob();
      stopJob();
    }
    break;
  case IRK4_FASTER:
    if (menu_index == 99 && globalSpeed < 48)
      globalSpeed += 2;
    break;
  case IRK4_SLOWDOWN:
    if (menu_index == 99 && globalSpeed > 2)
      globalSpeed -= 1;
    break;
  case IRK4_EXIT:
    LOADINFO();
    break;
  case IRK4_SPINDLEUP:
  case IRK4_SPINDLEDN:
    if (!jobRunning) {
      if (toolCfg.mode == 1) {
        testLaser();
      } else {
        setToolPower(pwmValue + (icommand == IRK4_SPINDLEDN ? -25 : 25));
      }
    }
    break;
  case IRK4_DOT1:
    jogMul = 25;
    break;
  case IRK4_DOT2:
    jogMul = 100;
    break;
  case IRK4_DOT3:
    jogMul = 250;
    break;
  case IRK4_DOT4:
    jogMul = 500;
    break;
  }
  if (menu_index == 99) {
    return 0;
  }
  // Pass ke menu handler
  int y = 0;
  if (icommand == IRK_UP || icommand == IRK4_UP)
    y = -1;
  if (icommand == IRK_DN || icommand == IRK4_DN)
    y = +1;
  else {
    menu_click(icommand);
  }

  if (menu_page_le < 0)
    return 1;

  if (y != 0) {
    *menu_pos += y;
    int le = menu_page_le;

    if (*menu_pos < 0) {
      *menu_pos = le;
      *menu_page = max(0, le - (LINES - 2));
    }
    if (*menu_pos > le) {
      *menu_pos = 0;
      *menu_page = 0;
    }
    if (*menu_pos > (*menu_page) + (LINES - 2))
      (*menu_page)++;
    if (*menu_pos < *menu_page)
      (*menu_page)--;

    if (menu_f)
      menu_f();
  }

  return 1;
}

// ============================================
// Main UI Loop Function
// ============================================
uint32_t ldisplayTime = 0;
void ui_loop() {
  int xcmd = getRemoteKey();
  if (xcmd) {
    int ok = ir_oled_loop(xcmd);
    if (ok)
      return;
    if (menu_index == 99) {
      float x, y, z;
      x = 0;
      y = 0;
      z = 0;
      switch (xcmd) {
      case IRK_UP:
      case IRK4_UP: // UP key
        y = -1;
        break;
      case IRK_LF:
      case IRK4_LF: // LEFT key
        x = -1;
        break;
      case IRK_RG:
      case IRK4_RG: // RIGHT key
        x = 1;
        break;
      case IRK_DN:
      case IRK4_DN: // DOWN key
        y = 1;
        break;
      case IRK_1:
      case IRK4_1:
        z = 1;
        break;
      case IRK_7:
      case IRK4_7:
        z = -1;
        break;
      case IRK_3:
      case IRK4_3:
        z = 0.5;
        break;
      case IRK_9:
      case IRK4_9:
        z = -0.5;
        break;
      case IRK4_ZUP:
        z = 0.1;
        break;
      case IRK4_ZDN:
        z = -0.1;
        break;
      case IRK_5:
      case IRK4_5:
        jogMul = jogMul == 100 ? 500 : 100;
        break;
      case IRK_2:
      case IRK4_2:
        y = -10;
        break;
      case IRK_4:
      case IRK4_4:
        x = -10;
        break;
      case IRK_6:
      case IRK4_6:
        x = 10;
        break;
      case IRK_8:
      case IRK4_8:
        y = 10;
        break;
      case IRK4_REVEAL:
        if (lastJobSize[0]>0 && lastJobSize[1]>0){
          useJobSize=!useJobSize;
          jogMul=100;
        }
      default:
        return;
      }
      if (useJobSize) {
        if (abs(x)>1)x = x>0?lastJobSize[0]:-lastJobSize[0];
        if (abs(y)>1)y = y>0?lastJobSize[1]:-lastJobSize[1];
      }
      addmove(100, x * jogMul * 0.01, y * jogMul * 0.01, z, 0, 1, 1, true);
    }
  } else
    ir_oled_loop(0);
}

// ============================================
// LCD Initialization
// ============================================

void initUI() {
  // Reconstruct xdisplay with correct type
  // xdisplay.~KaryaLCD();
  // new (&xdisplay) KaryaLCD(lcd_kind);
  IR_end();
  lIR_KEY = lcd_sda;
  xdisplay.setparam(lcd_kind, lcd_addr, lcd_sda, lcd_sda2, lcd_scl, 255,
                    lcd_rst);
  xdisplay.setFont(BASICFONT);
  xdisplay.init();
  xdisplay.clear();

  oledready = true;

  LOADINFO();
  IR_setup();
}

// ============================================
// END UI PART
// ============================================
