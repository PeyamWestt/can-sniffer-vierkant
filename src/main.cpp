// KCP CAN Display - Waveshare ESP32-S3-Touch-LCD-5 (800x480 or 1024x600, detected at start-up)
//
// Pages:  INTRO (logo)  ->  MAIN (gear / trans)  |  INFO (all CAN data)
//                           ERRORS (OBD fault codes + bus health)  |  UPDATE (web OTA)
//
// No LVGL: everything is drawn into a PSRAM framebuffer and pushed with lcd->drawBitmap().
//
// CAN: MaxxECU "Default CAN output" protocol v1.3 (500 kbit/s, 11-bit, little endian).
//      The ECU must be set to the MaxxECU default protocol, version 1.3, in MTune.
#include <Arduino.h>
#include <vector>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <driver/twai.h>
#include <esp_display_panel.hpp>
#include "kcp_logo.h"
#include "fira_font.h"

using namespace esp_panel::drivers;
using namespace esp_panel::board;

// =====================================================================================
//  CONFIG - check these against your hardware / sketch
// =====================================================================================
#define FW_VERSION "1.1"

// Waveshare ESP32-S3-Touch-LCD-5 (NOT the 5B): the CAN transceiver is on GPIO15 (TX) / GPIO16 (RX).
// GPIO19/20 are only the USB port on this board. There is no USB/CAN switch (EXIO5 is the DI1 input).
#define CAN_TX_PIN 15
#define CAN_RX_PIN 16
#define CAN_SEL_EXPANDER_PIN -1       // -1 = no switch on this board. (5B: 5)
#define CAN_SEL_LEVEL 1               // level that selects CAN (only used when the pin above is >= 0)

#define AP_SSID "KCP-DISPLAY"
#define AP_PASS "KCPERFORMANCE"       // min 8 chars. The screen only draws capital letters.

#define RPM_MAX 7000                  // end of the shift-light bar on the main page

// =====================================================================================
//  Screen / colours
// =====================================================================================
// W / H is the LOGICAL layout size (1024x600). All drawing code uses these numbers.
// PW / PH is the real panel size, read from the panel at start-up. If it is not 1024x600 everything
// is scaled to fit (rectangles, text and logo), so the same layout works on the 800x480 model.
#define W 1024
#define H 600
#define NAV_H 72
#define NAV_Y (H - NAV_H)
static int PW = W, PH = H;

static inline int sx(int v) { return (PW == W) ? v : (int)(((int32_t)v * PW + W / 2) / W); }
static inline int sy(int v) { return (PH == H) ? v : (int)(((int32_t)v * PH + H / 2) / H); }

constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static constexpr uint16_t C_BG     = rgb565(8, 9, 12);
static constexpr uint16_t C_TILE   = rgb565(22, 25, 32);
static constexpr uint16_t C_LINE   = rgb565(52, 57, 68);
static constexpr uint16_t C_WHITE  = rgb565(245, 247, 250);
static constexpr uint16_t C_GREY   = rgb565(130, 137, 150);
static constexpr uint16_t C_ORANGE = rgb565(255, 106, 0);
static constexpr uint16_t C_BLUE   = rgb565(70, 165, 255);
static constexpr uint16_t C_GREEN  = rgb565(60, 220, 120);
static constexpr uint16_t C_RED    = rgb565(235, 55, 55);
static constexpr uint16_t C_YELLOW = rgb565(255, 205, 40);
static constexpr uint16_t C_DIM    = rgb565(32, 35, 42);
static constexpr uint16_t C_NAV    = rgb565(14, 16, 22);

static uint16_t *fb;                  // RGB565 framebuffer in PSRAM, PW x PH
static Board *board;

// =====================================================================================
//  Drawing helpers
// =====================================================================================
static void fillAll(uint16_t c) {
  uint32_t v = ((uint32_t)c << 16) | c;
  uint32_t *p = (uint32_t *)fb;
  const int n = (PW * PH) / 2;
  for (int i = 0; i < n; i++) p[i] = v;
}

// x, y, w, h are logical coordinates (1024x600).
static void fillRect(int x, int y, int w, int h, uint16_t c) {
  int x0 = sx(x), x1 = sx(x + w), y0 = sy(y), y1 = sy(y + h);
  if (x1 <= x0 && w > 0) x1 = x0 + 1;
  if (y1 <= y0 && h > 0) y1 = y0 + 1;
  if (x0 < 0) x0 = 0;
  if (y0 < 0) y0 = 0;
  if (x1 > PW) x1 = PW;
  if (y1 > PH) y1 = PH;
  for (int yy = y0; yy < y1; yy++) {
    uint16_t *row = &fb[yy * PW];
    for (int xx = x0; xx < x1; xx++) row[xx] = c;
  }
}

static void strokeRect(int x, int y, int w, int h, uint16_t c) {
  fillRect(x, y, w, 2, c);
  fillRect(x, y + h - 2, w, 2, c);
  fillRect(x, y, 2, h, c);
  fillRect(x + w - 2, y, 2, h, c);
}

// ---- anti-aliased text (Fira Sans SemiBold, see fira_font.h) ----
// y = top of the capital letters, cap height = 7*scale px (logical).
static uint16_t blend565(uint16_t bg, uint16_t fg, int a);      // defined below

static const FFont *fontFor(float scale) {
  const FFont *best = &FIRA_FONTS[0];
  float bd = 1e9f;
  for (int i = 0; i < FIRA_FONT_COUNT; i++) {
    float d = fabsf((float)FIRA_FONTS[i].scale - scale);
    if (d < bd) { bd = d; best = &FIRA_FONTS[i]; }
  }
  return best;
}

static inline char mapChar(char c) {                 // screen text is capitals only, except 'm' (Nm)
  if (c >= 'a' && c <= 'z' && c != 'm') c = c - 'a' + 'A';
  return c;
}

static const FGlyph *findGlyph(const FFont *f, char c) {
  const char *p = strchr(f->chars, c);
  return p ? &f->glyphs[p - f->chars] : nullptr;
}

// Bilinear sample of an 8-bit alpha bitmap in PROGMEM (u, v in source pixels).
static uint8_t sampleA(const uint8_t *bmp, int w, int h, float u, float v) {
  if (u < 0) u = 0;
  if (v < 0) v = 0;
  if (u > w - 1) u = (float)(w - 1);
  if (v > h - 1) v = (float)(h - 1);
  int x0 = (int)u, y0 = (int)v;
  int x1 = x0 + 1 < w ? x0 + 1 : x0;
  int y1 = y0 + 1 < h ? y0 + 1 : y0;
  float fx = u - x0, fy = v - y0;
  float a = pgm_read_byte(bmp + y0 * w + x0), b = pgm_read_byte(bmp + y0 * w + x1);
  float c = pgm_read_byte(bmp + y1 * w + x0), d = pgm_read_byte(bmp + y1 * w + x1);
  return (uint8_t)(a * (1 - fx) * (1 - fy) + b * fx * (1 - fy) + c * (1 - fx) * fy + d * fx * fy + 0.5f);
}

static inline float fontRatio(const FFont *f, float ts) {
  if (PW == W) return 1.0f;                           // identical to the original drawing
  float rf = ts / (float)f->scale;
  return (rf > 0.94f && rf < 1.06f) ? 1.0f : rf;
}

// Physical-pixel text. ts = font scale in physical pixels.
static float textWidthPhys(const char *s, float ts) {
  const FFont *f = fontFor(ts);
  const float rf = fontRatio(f, ts);
  const FGlyph *sp = findGlyph(f, ' ');
  float w = 0;
  for (; *s; s++) {
    const FGlyph *g = findGlyph(f, mapChar(*s));
    w += (g ? g->adv : (sp ? sp->adv : 0)) * rf;
  }
  return w;
}

static void drawTextPhys(int px, int py, const char *s, float ts, uint16_t c) {
  const FFont *f = fontFor(ts);
  const float rf = fontRatio(f, ts);
  const FGlyph *sp = findGlyph(f, ' ');
  float xf = (float)px;
  for (; *s; s++) {
    const FGlyph *g = findGlyph(f, mapChar(*s));
    if (!g) { xf += (sp ? sp->adv : 0) * rf; continue; }
    if (g->w) {
      const uint8_t *src = f->bmp + g->off;
      if (rf == 1.0f) {
        int gx = (int)xf + g->xo, gy = py + g->yo;
        for (int row = 0; row < g->h; row++, src += g->w) {
          int yy = gy + row;
          if (yy < 0 || yy >= PH) continue;
          uint16_t *dst = &fb[yy * PW];
          for (int col = 0; col < g->w; col++) {
            int xx = gx + col;
            if (xx < 0 || xx >= PW) continue;
            uint8_t a = pgm_read_byte(src + col);
            if (!a) continue;
            dst[xx] = (a == 255) ? c : blend565(dst[xx], c, a);
          }
        }
      } else {
        const int ow = (int)lroundf(g->w * rf), oh = (int)lroundf(g->h * rf);
        const int gx = (int)lroundf(xf + g->xo * rf), gy = py + (int)lroundf(g->yo * rf);
        for (int row = 0; row < oh; row++) {
          int yy = gy + row;
          if (yy < 0 || yy >= PH) continue;
          uint16_t *dst = &fb[yy * PW];
          const float v = (row + 0.5f) / rf - 0.5f;
          for (int col = 0; col < ow; col++) {
            int xx = gx + col;
            if (xx < 0 || xx >= PW) continue;
            uint8_t a = sampleA(src, g->w, g->h, (col + 0.5f) / rf - 0.5f, v);
            if (!a) continue;
            dst[xx] = (a >= 250) ? c : blend565(dst[xx], c, a);
          }
        }
      }
    }
    xf += g->adv * rf;
  }
}

static inline float textScale(int scale) { return scale * (float)PW / (float)W; }

// Logical width of a string (what the layout code expects).
static int textWidth(const char *s, int scale) {
  return (int)lroundf(textWidthPhys(s, textScale(scale)) * (float)W / (float)PW);
}

static void drawText(int x, int y, const char *s, int scale, uint16_t c) {
  drawTextPhys(sx(x), sy(y), s, textScale(scale), c);
}

static void drawTextCenter(int cx, int y, const char *s, int scale, uint16_t c) {
  const float ts = textScale(scale);
  drawTextPhys(sx(cx) - (int)(textWidthPhys(s, ts) / 2), sy(y), s, ts, c);
}

static void drawTextRight(int rx, int y, const char *s, int scale, uint16_t c) {
  const float ts = textScale(scale);
  drawTextPhys(sx(rx) - (int)textWidthPhys(s, ts), sy(y), s, ts, c);
}

static uint16_t blend565(uint16_t bg, uint16_t fg, int a) {   // a = 0..255
  int br = (bg >> 11) & 31, bgc = (bg >> 5) & 63, bb = bg & 31;
  int fr = (fg >> 11) & 31, fgc = (fg >> 5) & 63, fb_ = fg & 31;
  int r = br + (fr - br) * a / 255, g = bgc + (fgc - bgc) * a / 255, b = bb + (fb_ - bb) * a / 255;
  return (uint16_t)((r << 11) | (g << 5) | b);
}

static void drawLogo(int x0, int y0, int fade) {              // x0, y0 logical, fade 0..255
  uint16_t lut[256];
  for (int a = 0; a < 256; a++) lut[a] = blend565(C_BG, C_WHITE, a * fade / 255);
  if (PW == W && PH == H) {
    for (int y = 0; y < KCP_LOGO_H; y++) {
      int yy = y0 + y;
      if (yy < 0 || yy >= PH) continue;
      uint16_t *row = &fb[yy * PW + x0];
      const uint8_t *src = &KCP_LOGO[y * KCP_LOGO_W];
      for (int x = 0; x < KCP_LOGO_W; x++) {
        if (x0 + x < 0 || x0 + x >= PW) continue;
        row[x] = lut[pgm_read_byte(src + x)];
      }
    }
    return;
  }
  const float rf = (float)PW / (float)W;
  const int dw = (int)lroundf(KCP_LOGO_W * rf), dh = (int)lroundf(KCP_LOGO_H * rf);
  const int px = sx(x0), py = sy(y0);
  for (int y = 0; y < dh; y++) {
    int yy = py + y;
    if (yy < 0 || yy >= PH) continue;
    uint16_t *row = &fb[yy * PW];
    const float v = (y + 0.5f) / rf - 0.5f;
    for (int x = 0; x < dw; x++) {
      int xx = px + x;
      if (xx < 0 || xx >= PW) continue;
      row[xx] = lut[sampleA(KCP_LOGO, KCP_LOGO_W, KCP_LOGO_H, (x + 0.5f) / rf - 0.5f, v)];
    }
  }
}

// =====================================================================================
//  CAN signals - MaxxECU default CAN output protocol v1.3 (little endian, int16)
//
//  0x520  rpm(0) tps 0.1%(2) map kPa 0.1(4) lambda 0.001(6)
//  0x522  vehicle speed km/h 0.1 (6)
//  0x530  battery V 0.01(0) baro kPa 0.1(2) intake air C 0.1(4) coolant C 0.1(6)
//  0x531  fuel trim(0) ethanol % 0.1(2) ign comp(4) EGT 1(6)
//  0x533  EGT highest C (6)
//  0x536  gear(0) boost duty(2) oil pressure kPa 0.1(4) oil temp C 0.1(6)   (v1.3, firmware 1.135+)
//  0x537  fuel pressure kPa 0.1 (0)                                          (v1.3)
//  0x540  boost table(0) TUNE SELECTOR(1) fuel tank L(2) trans temp C 0.1(4) diff temp C 0.1(6)  (v1.3)
//
//  Boost = MAP - 101.3 kPa (standard atmosphere). Drive mode = the active tune selector (0..3).
// =====================================================================================
enum SigId { S_RPM, S_SPEED, S_GEAR, S_MODE, S_TRANS, S_BOOST, S_IAT, S_FUELP, S_EGT, S_BATT,
             S_ETH, S_LAMBDA, S_WATER, S_OILP, S_OILT, S_TPS, S_DIFF, S_COUNT };

struct Sig {
  const char *label, *unit;
  uint32_t id; uint8_t start, len; bool bigEndian, isSigned;
  float scale, offset; uint8_t decimals;
  float lo, hi;                       // value outside lo..hi turns red
  uint16_t accent;
  float value; unsigned long ts;
};

#define NOLIM_LO (-1e9f)
#define NOLIM_HI (1e9f)

static Sig sigs[S_COUNT] = {
  //  label      unit   id     st len BE     sgn    scale    off      dec lo        hi        accent
  {"RPM",      "RPM",  0x520, 0, 2, false, true,  1.0f,    0.0f,    0, NOLIM_LO, 7600,     C_WHITE,  0, 0},
  {"SPEED",    "KM/H", 0x522, 6, 2, false, true,  0.1f,    0.0f,    0, NOLIM_LO, NOLIM_HI, C_WHITE,  0, 0},
  {"GEAR",     "",     0x536, 0, 2, false, true,  1.0f,    0.0f,    0, NOLIM_LO, NOLIM_HI, C_WHITE,  0, 0},
  {"MODE",     "",     0x540, 1, 1, false, false, 1.0f,    0.0f,    0, NOLIM_LO, NOLIM_HI, C_ORANGE, 0, 0},
  {"TRANS",    "^C",   0x540, 4, 2, false, true,  0.1f,    0.0f,    0, NOLIM_LO, 110,      C_WHITE,  0, 0},
  {"BOOST",    "BAR",  0x520, 4, 2, false, true,  0.001f, -1.013f,  2, NOLIM_LO, 2.4f,     C_BLUE,   0, 0},
  {"IAT",      "^C",   0x530, 4, 2, false, true,  0.1f,    0.0f,    0, NOLIM_LO, 70,       C_WHITE,  0, 0},
  {"FUEL P",   "BAR",  0x537, 0, 2, false, true,  0.001f,  0.0f,    1, NOLIM_LO, NOLIM_HI, C_WHITE,  0, 0},
  {"EGT",      "^C",   0x533, 6, 2, false, true,  1.0f,    0.0f,    0, NOLIM_LO, 950,      C_ORANGE, 0, 0},
  {"BATT",     "V",    0x530, 0, 2, false, true,  0.01f,   0.0f,    1, 11.0f,    15.2f,    C_WHITE,  0, 0},
  {"ETHANOL",  "%",    0x531, 2, 2, false, true,  0.1f,    0.0f,    0, NOLIM_LO, NOLIM_HI, C_WHITE,  0, 0},
  {"LAMBDA",   "",     0x520, 6, 2, false, true,  0.001f,  0.0f,    2, NOLIM_LO, NOLIM_HI, C_GREEN,  0, 0},
  {"WATER",    "^C",   0x530, 6, 2, false, true,  0.1f,    0.0f,    0, NOLIM_LO, 105,      C_ORANGE, 0, 0},
  {"OIL P",    "BAR",  0x536, 4, 2, false, true,  0.001f,  0.0f,    1, 0.8f,     NOLIM_HI, C_WHITE,  0, 0},
  {"OIL T",    "^C",   0x536, 6, 2, false, true,  0.1f,    0.0f,    0, NOLIM_LO, 140,      C_WHITE,  0, 0},
  {"TPS",      "%",    0x520, 2, 2, false, true,  0.1f,    0.0f,    0, NOLIM_LO, NOLIM_HI, C_WHITE,  0, 0},
  {"DIFF",     "^C",   0x540, 6, 2, false, true,  0.1f,    0.0f,    0, NOLIM_LO, NOLIM_HI, C_WHITE,  0, 0},
};

static const char *MODE_NAMES[] = {"NORMAL", "SPORT", "MANUAL", "ECO"};

static uint32_t rxTotal = 0, rxWin = 0, rxPerSec = 0;
static unsigned long lastRxMs = 0, fpsT = 0;
static bool demo = false;

static void decodeFrame(const twai_message_t &m) {
  for (int i = 0; i < S_COUNT; i++) {
    Sig &s = sigs[i];
    if (s.id != m.identifier || s.start + s.len > m.data_length_code) continue;
    uint32_t raw = 0;
    for (int b = 0; b < s.len; b++) {
      uint8_t byte = m.data[s.start + (s.bigEndian ? b : s.len - 1 - b)];
      raw = (raw << 8) | byte;
    }
    float v;
    if (s.isSigned) {
      int bits = s.len * 8;
      int32_t sv = (int32_t)raw;
      if (bits < 32 && (raw & (1u << (bits - 1)))) sv = (int32_t)(raw - (1u << bits));
      v = sv;
    } else {
      v = raw;
    }
    s.value = v * s.scale + s.offset;
    s.ts = millis();
  }
}

static bool sigValid(int i) { return demo || (millis() - sigs[i].ts < 2500 && sigs[i].ts != 0); }

static bool sigWarn(int i) {
  if (!sigValid(i)) return false;
  const Sig &s = sigs[i];
  if (i == S_OILP && sigs[S_RPM].value < 600) return false;
  return s.value < s.lo || s.value > s.hi;
}

static void fmtSig(int i, char *out, size_t n) {
  if (!sigValid(i)) { snprintf(out, n, "--"); return; }
  snprintf(out, n, "%.*f", sigs[i].decimals, sigs[i].value);
}

// MaxxECU "gear": 0 = neutral, 1..n = gear, negative = reverse.
static void gearString(char *out, size_t n) {
  if (!sigValid(S_GEAR)) { snprintf(out, n, "--"); return; }
  int g = (int)sigs[S_GEAR].value;
  if (g < 0) snprintf(out, n, "R");
  else if (g == 0) snprintf(out, n, "N");
  else snprintf(out, n, "D%d", g);
}

static void setDemo(int i, float v) { sigs[i].value = v; sigs[i].ts = millis(); }

static void demoTick() {
  demo = (millis() - lastRxMs > 3000);
  if (!demo) return;
  float t = millis() / 1000.0f;
  int gear = 1 + ((int)(t / 4.0f) % 8);
  setDemo(S_RPM, 3200 + 2600 * sinf(t * 0.8f));
  setDemo(S_SPEED, 60 + 50 * sinf(t * 0.4f));
  setDemo(S_GEAR, gear);
  setDemo(S_MODE, ((int)(t / 12.0f)) % 4);
  setDemo(S_TRANS, 74 + 8 * sinf(t * 0.2f));
  setDemo(S_BOOST, 0.7f + 0.8f * sinf(t * 0.8f));
  setDemo(S_IAT, 34 + 3 * sinf(t * 0.1f));
  setDemo(S_FUELP, 4.0f);
  setDemo(S_EGT, 700 + 120 * sinf(t * 0.8f));
  setDemo(S_BATT, 14.1f);
  setDemo(S_ETH, 78);
  setDemo(S_LAMBDA, 0.86f + 0.05f * sinf(t));
  setDemo(S_WATER, 88 + 3 * sinf(t * 0.1f));
  setDemo(S_OILP, 4.6f + 0.4f * sinf(t));
  setDemo(S_OILT, 104);
  setDemo(S_TPS, 40 + 40 * sinf(t * 0.8f));
  setDemo(S_DIFF, 62 + 2 * sinf(t * 0.1f));
}

// =====================================================================================
//  CAN driver (TWAI)
// =====================================================================================
static const uint32_t BITRATES[] = {125000, 250000, 500000, 1000000};
static const char *BITRATE_NAMES[] = {"125K", "250K", "500K", "1000K"};
static int bitrateIdx = 2;                         // MaxxECU default protocol = 500 kbit/s
static bool canDriverOk = false;
static twai_status_info_t canStatus;
static unsigned long canStatusT = 0;

static void selectCanTransceiver() {
#if CAN_SEL_EXPANDER_PIN >= 0
  auto io = board->getIO_Expander();
  if (io && io->getBase()) io->getBase()->digitalWrite(CAN_SEL_EXPANDER_PIN, CAN_SEL_LEVEL);
#endif
}

static bool canStart() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
  g.rx_queue_len = 64;
  g.tx_queue_len = 8;
  twai_timing_config_t t;
  switch (bitrateIdx) {
    case 0: t = TWAI_TIMING_CONFIG_125KBITS(); break;
    case 1: t = TWAI_TIMING_CONFIG_250KBITS(); break;
    case 3: t = TWAI_TIMING_CONFIG_1MBITS(); break;
    default: t = TWAI_TIMING_CONFIG_500KBITS(); break;
  }
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  if (twai_start() != ESP_OK) { twai_driver_uninstall(); return false; }
  return true;
}

static void canStop() {
  twai_stop();
  twai_driver_uninstall();
  canDriverOk = false;
}

static void canSend(uint32_t id, const uint8_t *data, uint8_t len) {
  if (!canDriverOk) return;
  twai_message_t m = {};
  m.identifier = id;
  m.data_length_code = 8;
  memcpy(m.data, data, len);
  twai_transmit(&m, pdMS_TO_TICKS(20));
}

// =====================================================================================
//  OBD-II fault codes (mode 03 read, mode 04 clear) with minimal ISO-TP
// =====================================================================================
enum ObdState { OBD_IDLE, OBD_WAIT, OBD_MULTI, OBD_DONE, OBD_NORESP, OBD_CLEARED, OBD_NEG };
static ObdState obdState = OBD_IDLE;
static unsigned long obdT = 0;
static const uint32_t ECU_REQ[] = {0x7E0, 0x7E1};
static const char *ECU_NAME[] = {"ENGINE", "TRANS"};
static int ecuIdx = 0;
static uint8_t isoBuf[64];
static int isoLen = 0, isoPos = 0;
static char dtcList[16][6];
static int dtcCount = 0;
static bool clearIsClear = false;

struct DtcDesc { const char *code, *desc; };
static const DtcDesc DTC_DESC[] = {
  {"P0087", "FUEL RAIL PRESSURE TOO LOW"}, {"P0101", "MAF SENSOR RANGE/PERFORMANCE"},
  {"P0113", "IAT SENSOR CIRCUIT HIGH"},    {"P0171", "SYSTEM TOO LEAN BANK 1"},
  {"P0172", "SYSTEM TOO RICH BANK 1"},     {"P0217", "ENGINE OVERTEMPERATURE"},
  {"P0234", "TURBO OVERBOOST"},            {"P0299", "TURBO UNDERBOOST"},
  {"P0300", "RANDOM MISFIRE DETECTED"},    {"P0301", "CYLINDER 1 MISFIRE"},
  {"P0335", "CRANKSHAFT SENSOR A CIRCUIT"},{"P0340", "CAMSHAFT SENSOR A CIRCUIT"},
  {"P0420", "CATALYST EFFICIENCY BANK 1"}, {"P0700", "TRANSMISSION CONTROL SYSTEM"},
  {"U0100", "LOST COMM WITH ECM/PCM"},
};

static const char *dtcDescription(const char *code) {
  for (const DtcDesc &d : DTC_DESC) if (!strcmp(d.code, code)) return d.desc;
  return "";
}

static void obdRequest(uint8_t mode) {
  uint8_t d[8] = {0x02, mode, 0, 0, 0, 0, 0, 0};
  canSend(ECU_REQ[ecuIdx], d, 8);
}

static void obdRead() {
  dtcCount = 0;
  clearIsClear = false;
  obdState = OBD_WAIT;
  obdT = millis();
  obdRequest(0x03);
}

static void obdClear() {
  obdState = OBD_WAIT;
  obdT = millis();
  clearIsClear = true;
  obdRequest(0x04);
}

static void obdParseDtc(const uint8_t *b, int len) {       // b[0] == 0x43
  dtcCount = 0;
  int start = ((len - 1) % 2 == 1) ? 2 : 1;                // odd payload -> count byte present
  for (int i = start; i + 1 < len && dtcCount < 16; i += 2) {
    uint8_t a = b[i], c = b[i + 1];
    if (a == 0 && c == 0) continue;
    snprintf(dtcList[dtcCount], sizeof(dtcList[0]), "%c%d%X%X%X", "PCBU"[a >> 6], (a >> 4) & 3, a & 0xF, c >> 4, c & 0xF);
    dtcCount++;
  }
  obdState = OBD_DONE;
}

static void obdHandlePayload(const uint8_t *p, int len) {
  if (len < 1) return;
  if (p[0] == 0x43) obdParseDtc(p, len);
  else if (p[0] == 0x44) { dtcCount = 0; obdState = OBD_CLEARED; }
  else if (p[0] == 0x7F) obdState = OBD_NEG;
}

static void obdRx(const twai_message_t &m) {
  if (m.identifier != ECU_REQ[ecuIdx] + 8) return;
  if (obdState != OBD_WAIT && obdState != OBD_MULTI) return;
  uint8_t pci = m.data[0] >> 4;
  if (pci == 0) {                                          // single frame
    int len = m.data[0] & 0x0F;
    if (len > 7) len = 7;
    obdHandlePayload(&m.data[1], len);
  } else if (pci == 1) {                                   // first frame
    isoLen = ((m.data[0] & 0x0F) << 8) | m.data[1];
    if (isoLen > (int)sizeof(isoBuf)) isoLen = sizeof(isoBuf);
    int n = isoLen < 6 ? isoLen : 6;
    memcpy(isoBuf, &m.data[2], n);
    isoPos = n;
    uint8_t fc[8] = {0x30, 0x00, 0x00, 0, 0, 0, 0, 0};
    canSend(ECU_REQ[ecuIdx], fc, 8);
    obdState = OBD_MULTI;
    obdT = millis();
    if (isoPos >= isoLen) obdHandlePayload(isoBuf, isoLen);
  } else if (pci == 2 && obdState == OBD_MULTI) {          // consecutive frame
    int n = isoLen - isoPos;
    if (n > 7) n = 7;
    if (n > 0) memcpy(&isoBuf[isoPos], &m.data[1], n);
    isoPos += n;
    obdT = millis();
    if (isoPos >= isoLen) obdHandlePayload(isoBuf, isoLen);
  }
}

static void obdTick() {
  if ((obdState == OBD_WAIT || obdState == OBD_MULTI) && millis() - obdT > 1500) obdState = OBD_NORESP;
}

// =====================================================================================
//  CAN polling + bus health
// =====================================================================================
static void canPoll() {
  if (!canDriverOk) return;
  twai_message_t m;
  int n = 0;
  while (n++ < 64 && twai_receive(&m, 0) == ESP_OK) {
    rxTotal++; rxWin++;
    lastRxMs = millis();
    if (m.extd || m.rtr) continue;
    if (m.identifier >= 0x7E8 && m.identifier <= 0x7EF) obdRx(m);
    else decodeFrame(m);
  }
  if (millis() - fpsT >= 1000) { rxPerSec = rxWin; rxWin = 0; fpsT = millis(); }
  if (millis() - canStatusT >= 300) {
    canStatusT = millis();
    twai_get_status_info(&canStatus);
    if (canStatus.state == TWAI_STATE_BUS_OFF) twai_initiate_recovery();
    else if (canStatus.state == TWAI_STATE_STOPPED) twai_start();
  }
}

// =====================================================================================
//  Web OTA update
// =====================================================================================
enum OtaState { OTA_IDLE, OTA_RUN, OTA_DONE, OTA_ERR };
static OtaState otaState = OTA_IDLE;
static size_t otaWritten = 0, otaTotal = 0;
static bool apActive = false, serverReady = false;
static WebServer server(80);
static unsigned long otaUiT = 0;

static void renderFrame(bool bandOnly);     // forward

static const char UPDATE_HTML[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>KCP Display Update</title>
<style>body{background:#08090c;color:#f5f7fa;font-family:system-ui,sans-serif;max-width:520px;margin:40px auto;padding:0 16px}
h1{color:#ff6a00;font-size:22px}.box{background:#161921;border:1px solid #343944;border-radius:10px;padding:18px;margin-top:16px}
input[type=file]{width:100%;color:#f5f7fa}button{background:#ff6a00;color:#fff;border:0;border-radius:8px;padding:12px 20px;font-size:16px;margin-top:14px;width:100%}
progress{width:100%;height:18px;margin-top:14px}small{color:#8a92a3}</style></head><body>
<h1>KC PERFORMANCE - CAN DISPLAY</h1><small>Firmware version %VER%</small>
<div class="box"><b>Update firmware</b><p><small>Select the compiled <code>firmware.bin</code> and press upload. The display restarts by itself.</small></p>
<input type="file" id="f" accept=".bin"><button id="go">Upload</button><progress id="bar" value="0" max="100"></progress><p id="msg"></p></div>
<script>const f=document.getElementById('f'),bar=document.getElementById('bar'),msg=document.getElementById('msg');
document.getElementById('go').onclick=()=>{if(!f.files.length){msg.textContent='Choose firmware.bin first';return;}
const x=new XMLHttpRequest();x.open('POST','/update');
x.upload.onprogress=e=>{if(e.lengthComputable){bar.value=e.loaded/e.total*100;msg.textContent=Math.round(e.loaded/e.total*100)+'%';}};
x.onload=()=>{msg.textContent=x.status==200?'Done! The display is restarting...':'Failed: '+x.responseText;};
x.onerror=()=>{msg.textContent='Connection closed (normal while it reboots)';};
const d=new FormData();d.append('firmware',f.files[0]);x.send(d);};</script></body></html>)HTML";

static void setupServer() {
  if (serverReady) return;
  serverReady = true;
  server.on("/", HTTP_GET, []() {
    String html = FPSTR(UPDATE_HTML);
    html.replace("%VER%", FW_VERSION);
    server.send(200, "text/html", html);
  });
  server.on("/update", HTTP_POST,
    []() {                                                  // finished
      bool ok = !Update.hasError() && otaState != OTA_ERR;
      server.sendHeader("Connection", "close");
      server.send(ok ? 200 : 500, "text/plain", ok ? "OK" : Update.errorString());
      otaState = ok ? OTA_DONE : OTA_ERR;
      renderFrame(false);
      if (ok) { delay(1500); ESP.restart(); }
    },
    []() {                                                  // upload chunks
      HTTPUpload &up = server.upload();
      if (up.status == UPLOAD_FILE_START) {
        otaState = OTA_RUN; otaWritten = 0; otaTotal = server.clientContentLength();
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) otaState = OTA_ERR;
      } else if (up.status == UPLOAD_FILE_WRITE) {
        if (otaState == OTA_RUN && Update.write(up.buf, up.currentSize) != up.currentSize) otaState = OTA_ERR;
        otaWritten += up.currentSize;
        // Flash writes + Wi-Fi + a full-frame copy at the same time make the panel glitch,
        // so the progress bar is only refreshed twice a second and only the bar area is pushed.
        if (millis() - otaUiT > 500) { otaUiT = millis(); renderFrame(true); }
      } else if (up.status == UPLOAD_FILE_END) {
        if (!Update.end(true)) otaState = OTA_ERR;
      } else if (up.status == UPLOAD_FILE_ABORTED) {
        Update.abort(); otaState = OTA_ERR;
      }
    });
}

static void startAP() {
  if (apActive) return;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, 1 /* channel */, 0 /* visible */, 2 /* max clients */);
  // Lower radio power: the display is a metre from the phone, and the TX bursts at full power
  // are a known cause of stripes on RGB panels (supply dips + PSRAM contention).
  WiFi.setTxPower(WIFI_POWER_11dBm);
  setupServer();
  server.begin();
  apActive = true;
  otaState = OTA_IDLE;
}

static void stopAP() {
  if (!apActive || otaState == OTA_RUN) return;
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  apActive = false;
}

// =====================================================================================
//  UI
// =====================================================================================
enum Page { PG_INTRO, PG_MAIN, PG_INFO, PG_DTC, PG_UPDATE };
static Page page = PG_INTRO;
static unsigned long pageT = 0;
static const char *NAV_LABELS[] = {"MAIN", "INFO", "ERRORS", "UPDATE"};

static unsigned long fadeInT = 0;                     // MAIN fades in from black after the intro
static const unsigned long FADE_IN_MS = 500;
static bool fadeActive() { return fadeInT && millis() - fadeInT < FADE_IN_MS; }

static void setPage(Page p) {
  if (p == page) return;
  if (page == PG_UPDATE) stopAP();
  if (page == PG_INTRO) fadeInT = millis();
  page = p;
  pageT = millis();
  if (p == PG_UPDATE) startAP();
}

// ---- intro ----
// Timeline (ms):  0-300 black | 300-1700 logo eases in and settles | 1200-2300 title + version fade in
//                 hold | 3300-4000 everything fades out | then MAIN fades in from black (500 ms)
#define INTRO_MS 4000UL
static int ease255(unsigned long t, unsigned long t0, unsigned long t1) {      // smoothstep, 0..255
  if (t <= t0) return 0;
  if (t >= t1) return 255;
  float x = (float)(t - t0) / (float)(t1 - t0);
  x = x * x * (3.0f - 2.0f * x);
  return (int)(x * 255.0f + 0.5f);
}

static void drawIntro() {
  const unsigned long OUT0 = 3300, OUT1 = INTRO_MS;
  unsigned long e = millis() - pageT;
  int out = 255 - ease255(e, OUT0, OUT1);                    // 255 -> 0 during fade-out
  int logoIn = ease255(e, 300, 1700);
  int titleIn = ease255(e, 1200, 1900);
  int verIn = ease255(e, 1500, 2300);

  int rise = (255 - logoIn) * 16 / 255;                      // logo drifts up 16 px while fading in
  drawLogo((W - KCP_LOGO_W) / 2, 70 + rise, logoIn * out / 255);
  if (titleIn) drawTextCenter(W / 2, H - 70, "CAN DISPLAY", 3, blend565(C_BG, C_ORANGE, titleIn * out / 255));
  if (verIn)   drawTextCenter(W / 2, H - 38, "V" FW_VERSION, 2, blend565(C_BG, C_GREY, verIn * out / 255));
}

// ---- status chip (shared) ----
static void drawLinkStatus(int cx, int y) {
  char s[24];
  if (demo) { drawTextCenter(cx, y, canDriverOk ? "NO CAN - DEMO" : "NO DRIVER - DEMO", 2, C_ORANGE); return; }
  snprintf(s, sizeof(s), "CAN OK  %lu/S", (unsigned long)rxPerSec);
  drawTextCenter(cx, y, s, 2, C_GREEN);
}

// ---- main ----
static void drawMain() {
  // header
  drawText(32, 24, "ZF 8HP", 4, C_GREY);
  char mode[16] = "--";
  if (sigValid(S_MODE)) snprintf(mode, sizeof(mode), "%s", MODE_NAMES[((int)sigs[S_MODE].value) & 3]);
  drawTextRight(W - 32, 24, mode, 4, C_ORANGE);
  drawLinkStatus(W / 2, 32);

  // gear
  char g[8];
  gearString(g, sizeof(g));
  drawTextCenter(270, 118, g, 30, C_WHITE);

  fillRect(540, 100, 2, 350, C_LINE);

  // right column
  char v[24];
  const int X = 590;
  drawText(X, 108, "TRANS", 3, C_GREY);
  if (sigValid(S_TRANS)) snprintf(v, sizeof(v), "%d^C", (int)sigs[S_TRANS].value); else snprintf(v, sizeof(v), "--");
  drawText(X, 142, v, 8, sigWarn(S_TRANS) ? C_RED : C_WHITE);

  drawText(X, 233, "WATER", 3, C_GREY);
  if (sigValid(S_WATER)) snprintf(v, sizeof(v), "%d^C", (int)sigs[S_WATER].value); else snprintf(v, sizeof(v), "--");
  drawText(X, 267, v, 8, sigWarn(S_WATER) ? C_RED : C_WHITE);

  drawText(X, 358, "BOOST", 3, C_GREY);
  if (sigValid(S_BOOST)) snprintf(v, sizeof(v), "%.2f BAR", sigs[S_BOOST].value); else snprintf(v, sizeof(v), "--");
  drawText(X, 392, v, 8, sigWarn(S_BOOST) ? C_RED : C_BLUE);

  // shift-light style RPM bar
  const int SEG = 24;
  float rpm = sigValid(S_RPM) ? sigs[S_RPM].value : 0;
  for (int i = 0; i < SEG; i++) {
    bool lit = rpm >= (float)(i + 1) / SEG * RPM_MAX;
    uint16_t col = i < 14 ? C_GREEN : (i < 20 ? C_YELLOW : C_RED);
    fillRect(34 + i * 40, 478, 36, 32, lit ? col : C_DIM);
  }
}

// ---- info ----
static const int INFO_TILES[16] = {S_RPM, S_SPEED, S_GEAR, S_TPS, S_BOOST, S_LAMBDA, S_WATER, S_IAT,
                                   S_OILP, S_OILT, S_FUELP, S_EGT, S_BATT, S_ETH, S_TRANS, S_DIFF};

static void drawInfo() {
  const int TW = 240, TH = 118, GAP = 12, X0 = 14, Y0 = 12;
  for (int i = 0; i < 16; i++) {
    int x = X0 + (i % 4) * (TW + GAP), y = Y0 + (i / 4) * (TH + 8);
    int s = INFO_TILES[i];
    bool warn = sigWarn(s);
    fillRect(x, y, TW, TH, C_TILE);
    strokeRect(x, y, TW, TH, warn ? C_RED : C_LINE);
    drawText(x + 14, y + 12, sigs[s].label, 2, C_GREY);
    char v[24];
    if (s == S_GEAR) gearString(v, sizeof(v)); else fmtSig(s, v, sizeof(v));
    uint16_t col = !sigValid(s) ? C_GREY : (warn ? C_RED : sigs[s].accent);
    drawText(x + 14, y + 48, v, 6, col);
    if (sigValid(s) && sigs[s].unit[0]) {
      int vw = textWidth(v, 6);
      drawText(x + 14 + vw + 10, y + 48 + 28, sigs[s].unit, 2, C_GREY);
    }
  }
  drawTextRight(W - 14, 516, demo ? "DEMO DATA" : "LIVE", 1, demo ? C_ORANGE : C_GREEN);
}

// ---- errors ----
#define DB_X0 644
#define DB_W 170
#define DB_H 56
static const int DB_COL[2] = {644, 826};
static const int DB_ROW[2] = {380, 444};
static unsigned long clearArmedUntil = 0;

static void drawDtc() {
  // left: fault codes
  drawText(16, 20, "FAULT CODES", 4, C_ORANGE);
  char s[48];
  snprintf(s, sizeof(s), "ECU: %s (%03X)", ECU_NAME[ecuIdx], (unsigned)ECU_REQ[ecuIdx]);
  drawText(16, 62, s, 2, C_GREY);
  fillRect(16, 92, 604, 2, C_LINE);

  if (obdState == OBD_DONE && dtcCount > 0) {
    for (int i = 0; i < dtcCount && i < 8; i++) {
      int y = 102 + i * 52;
      fillRect(16, y, 604, 46, C_TILE);
      drawText(30, y + 9, dtcList[i], 4, (dtcList[i][0] == 'P') ? C_ORANGE : C_YELLOW);
      drawText(200, y + 16, dtcDescription(dtcList[i]), 2, C_GREY);
    }
    if (dtcCount > 8) { snprintf(s, sizeof(s), "+%d MORE", dtcCount - 8); drawText(16, 102 + 8 * 52, s, 2, C_GREY); }
  } else {
    const char *msg = "PRESS READ"; uint16_t col = C_GREY;
    switch (obdState) {
      case OBD_WAIT: case OBD_MULTI: msg = "READING..."; col = C_ORANGE; break;
      case OBD_DONE: msg = "NO FAULT CODES"; col = C_GREEN; break;
      case OBD_CLEARED: msg = "CODES CLEARED"; col = C_GREEN; break;
      case OBD_NORESP: msg = "NO RESPONSE FROM ECU"; col = C_RED; break;
      case OBD_NEG: msg = "ECU REFUSED REQUEST"; col = C_RED; break;
      default: break;
    }
    drawTextCenter(318, 250, msg, 4, col);
  }

  // right: bus health
  drawText(DB_X0, 24, "CAN BUS", 3, C_ORANGE);
  const char *state = "NO DRIVER"; uint16_t sc = C_RED;
  if (canDriverOk) {
    switch (canStatus.state) {
      case TWAI_STATE_RUNNING: state = "RUNNING"; sc = C_GREEN; break;
      case TWAI_STATE_BUS_OFF: state = "BUS OFF"; sc = C_RED; break;
      case TWAI_STATE_RECOVERING: state = "RECOVERING"; sc = C_ORANGE; break;
      default: state = "STOPPED"; sc = C_GREY; break;
    }
  }
  struct Row { const char *k; char v[16]; uint16_t c; } rows[7];
  auto setRow = [&](int i, const char *k, const char *v, uint16_t c) { rows[i].k = k; snprintf(rows[i].v, sizeof(rows[i].v), "%s", v); rows[i].c = c; };
  char t[16];
  setRow(0, "STATE", state, sc);
  setRow(1, "BITRATE", BITRATE_NAMES[bitrateIdx], C_WHITE);
  snprintf(t, sizeof(t), "%lu", (unsigned long)rxPerSec);                     setRow(2, "FRAMES/S", t, C_WHITE);
  snprintf(t, sizeof(t), "%lu", (unsigned long)canStatus.tx_error_counter);   setRow(3, "TX ERR", t, canStatus.tx_error_counter ? C_ORANGE : C_WHITE);
  snprintf(t, sizeof(t), "%lu", (unsigned long)canStatus.rx_error_counter);   setRow(4, "RX ERR", t, canStatus.rx_error_counter ? C_ORANGE : C_WHITE);
  snprintf(t, sizeof(t), "%lu", (unsigned long)canStatus.bus_error_count);    setRow(5, "BUS ERR", t, canStatus.bus_error_count ? C_ORANGE : C_WHITE);
  snprintf(t, sizeof(t), "%lu", (unsigned long)canStatus.rx_missed_count);    setRow(6, "MISSED", t, canStatus.rx_missed_count ? C_ORANGE : C_WHITE);
  for (int i = 0; i < 7; i++) {
    int y = 76 + i * 42;
    drawText(DB_X0, y, rows[i].k, 2, C_GREY);
    drawTextRight(W - 16, y, rows[i].v, 2, rows[i].c);
  }

  // buttons
  struct Btn { int c, r; char label[12]; bool hot; } btns[4];
  bool armed = clearArmedUntil > millis();
  btns[0] = {0, 0, "READ", false};
  btns[1] = {1, 0, "", armed};
  snprintf(btns[1].label, sizeof(btns[1].label), "%s", armed ? "SURE?" : "CLEAR");
  btns[2] = {0, 1, "", false};
  snprintf(btns[2].label, sizeof(btns[2].label), "ECU:%s", ecuIdx == 0 ? "ENG" : "TCU");
  btns[3] = {1, 1, "", false};
  snprintf(btns[3].label, sizeof(btns[3].label), "%s", BITRATE_NAMES[bitrateIdx]);
  for (auto &b : btns) {
    int x = DB_COL[b.c], y = DB_ROW[b.r];
    fillRect(x, y, DB_W, DB_H, b.hot ? C_RED : C_TILE);
    strokeRect(x, y, DB_W, DB_H, b.hot ? C_RED : C_LINE);
    drawTextCenter(x + DB_W / 2, y + (DB_H - 21) / 2, b.label, 3, C_WHITE);
  }
}

// ---- update ----
// Rows 376..480 (logical) hold everything that changes while the page is open (progress bar + status
// line). Only that band is pushed to the panel when a device connects or an upload is running.
#define UPD_BAND_Y0 376
#define UPD_BAND_Y1 480

static void drawUpdate() {
  drawText(32, 24, "FIRMWARE UPDATE", 4, C_ORANGE);
  drawText(32, 78, "UPDATE OVER THE WEB BROWSER - NO CABLE NEEDED", 2, C_GREY);

  int y = 130;
  const char *steps[3][2] = {{"1", "JOIN WIFI:"}, {"2", "OPEN IN BROWSER:"}, {"3", "UPLOAD FIRMWARE.BIN"}};
  const char *vals[3] = {AP_SSID "   PASSWORD: " AP_PASS, "HTTP://192.168.4.1", ""};
  for (int i = 0; i < 3; i++) {
    fillRect(32, y, 56, 56, C_ORANGE);
    drawTextCenter(60, y + 12, steps[i][0], 4, C_WHITE);
    drawText(110, y + 4, steps[i][1], 3, C_GREY);
    if (vals[i][0]) drawText(110, y + 32, vals[i], 2, C_WHITE);
    y += 82;
  }

  // progress
  int by = 392;
  fillRect(32, by, 960, 36, C_TILE);
  strokeRect(32, by, 960, 36, C_LINE);
  int pct = 0;
  if (otaState == OTA_DONE) pct = 100;
  else if (otaTotal) { pct = (int)((uint64_t)otaWritten * 100 / otaTotal); if (pct > 99) pct = 99; }
  if (pct > 0) fillRect(34, by + 2, (956 * pct) / 100, 32, otaState == OTA_ERR ? C_RED : C_GREEN);

  const char *msg = "WAITING FOR A DEVICE..."; uint16_t col = C_GREY;
  char buf[48];
  int clients = apActive ? WiFi.softAPgetStationNum() : 0;
  if (clients > 0) { snprintf(buf, sizeof(buf), "%d DEVICE CONNECTED - OPEN THE ADDRESS", clients); msg = buf; col = C_WHITE; }
  if (otaState == OTA_RUN)  { snprintf(buf, sizeof(buf), "UPLOADING %d%%", pct); msg = buf; col = C_ORANGE; }
  if (otaState == OTA_DONE) { msg = "UPDATE OK - REBOOTING"; col = C_GREEN; }
  if (otaState == OTA_ERR)  { msg = "UPDATE FAILED - TRY AGAIN"; col = C_RED; }
  drawText(32, by + 52, msg, 3, col);

  drawText(32, 488, "VERSION " FW_VERSION "   BUILD " __DATE__, 2, C_GREY);
}

// ---- nav ----
#define NAV_BTN_W 244
#define NAV_BTN_GAP 8
#define NAV_BTN_X0 16
#define NAV_BTN_Y (NAV_Y + 8)
#define NAV_BTN_H 56

static void drawNav() {
  fillRect(0, NAV_Y, W, NAV_H, C_NAV);
  fillRect(0, NAV_Y, W, 2, C_LINE);
  for (int i = 0; i < 4; i++) {
    int x = NAV_BTN_X0 + i * (NAV_BTN_W + NAV_BTN_GAP);
    bool active = (page == (Page)(PG_MAIN + i));
    fillRect(x, NAV_BTN_Y, NAV_BTN_W, NAV_BTN_H, active ? C_ORANGE : C_TILE);
    drawTextCenter(x + NAV_BTN_W / 2, NAV_BTN_Y + (NAV_BTN_H - 21) / 2, NAV_LABELS[i], 3, C_WHITE);
  }
}

// Darken the whole frame: level 0 = black, 32 = unchanged (used for the MAIN fade-in).
static void dimFrame(int level) {
  if (level >= 32) return;
  const int n = PW * PH;
  for (int i = 0; i < n; i++) {
    uint32_t p = fb[i];
    p = (p | (p << 16)) & 0x07E0F81F;
    p = ((p * (uint32_t)level) >> 5) & 0x07E0F81F;
    fb[i] = (uint16_t)(p | (p >> 16));
  }
}

// Cheap fingerprint of everything the current page shows. The frame is only redrawn and pushed to
// the panel when this changes (plus a slow safety refresh), so the PSRAM framebuffer and the RGB
// panel stop fighting over PSRAM bandwidth while nothing is moving.
static inline uint32_t hmix(uint32_t h, uint32_t v) { return (h ^ v) * 16777619u; }

static uint32_t frameSig() {
  uint32_t h = 2166136261u;
  h = hmix(h, (uint32_t)page);
  h = hmix(h, demo); h = hmix(h, canDriverOk); h = hmix(h, (uint32_t)rxPerSec);
  if (page == PG_MAIN || page == PG_INFO) {
    for (int i = 0; i < S_COUNT; i++) {
      bool v = sigValid(i);
      h = hmix(h, v);
      if (!v) continue;
      float m = 1.0f;
      for (int d = 0; d < sigs[i].decimals; d++) m *= 10.0f;
      h = hmix(h, (uint32_t)(int32_t)lroundf(sigs[i].value * m));      // what %.*f shows
      h = hmix(h, (uint32_t)(int32_t)sigs[i].value);                   // what (int) casts show
      h = hmix(h, sigWarn(i));
    }
    int lit = (int)(sigs[S_RPM].value * 24 / RPM_MAX);                 // shift-light segments
    h = hmix(h, (uint32_t)(lit < 0 ? 0 : (lit > 24 ? 24 : lit)));
  } else if (page == PG_DTC) {
    h = hmix(h, obdState); h = hmix(h, dtcCount); h = hmix(h, ecuIdx); h = hmix(h, bitrateIdx);
    h = hmix(h, clearArmedUntil > millis());
    h = hmix(h, canStatus.state); h = hmix(h, canStatus.tx_error_counter); h = hmix(h, canStatus.rx_error_counter);
    h = hmix(h, canStatus.bus_error_count); h = hmix(h, canStatus.rx_missed_count);
    for (int i = 0; i < dtcCount && i < 16; i++) for (const char *c = dtcList[i]; *c; c++) h = hmix(h, (uint8_t)*c);
  } else if (page == PG_UPDATE) {
    h = 2166136261u;                                                   // CAN stats are not drawn here
    h = hmix(h, (uint32_t)page);
    h = hmix(h, otaState); h = hmix(h, apActive);
    h = hmix(h, otaTotal ? (uint32_t)((uint64_t)otaWritten * 100 / otaTotal) : 0);
    h = hmix(h, apActive ? WiFi.softAPgetStationNum() : 0);
  }
  return h;
}

// bandOnly: draw the page but push only the changing band of the UPDATE page (full-width rows are
// contiguous in the framebuffer, so this is one small copy instead of a 1.2 MB one).
static void renderFrame(bool bandOnly) {
  fillAll(C_BG);
  switch (page) {
    case PG_INTRO:  drawIntro(); break;
    case PG_MAIN:   drawMain(); break;
    case PG_INFO:   drawInfo(); break;
    case PG_DTC:    drawDtc(); break;
    case PG_UPDATE: drawUpdate(); break;
  }
  if (page != PG_INTRO) drawNav();
  if (fadeActive()) {                                        // smooth hand-over from the intro
    float x = (float)(millis() - fadeInT) / (float)FADE_IN_MS;
    x = x * x * (3.0f - 2.0f * x);
    dimFrame((int)(x * 32.0f + 0.5f));
  }
  int y0 = 0, y1 = PH;
  if (bandOnly && page == PG_UPDATE) { y0 = sy(UPD_BAND_Y0); y1 = sy(UPD_BAND_Y1); }
  board->getLCD()->drawBitmap(0, y0, PW, y1 - y0, (const uint8_t *)(fb + (size_t)y0 * PW));
}

// =====================================================================================
//  Touch
// =====================================================================================
static bool wasTouching = false;
static inline bool hit(int x, int y, int rx, int ry, int rw, int rh) { return x >= rx && x < rx + rw && y >= ry && y < ry + rh; }

static void handleTouch() {
  auto touch = board->getTouch();
  if (!touch) return;
  touch->readRawData(-1, -1, 10);
  std::vector<TouchPoint> points;
  touch->getPoints(points);
  bool touching = !points.empty();
  bool edge = touching && !wasTouching;
  wasTouching = touching;
  if (!edge) return;

  // physical touch position -> logical 1024x600 layout
  int x = (int)((int32_t)points[0].x * W / PW), y = (int)((int32_t)points[0].y * H / PH);

  if (page == PG_INTRO) { setPage(PG_MAIN); return; }

  if (hit(x, y, 0, NAV_Y, W, NAV_H)) {
    for (int i = 0; i < 4; i++)
      if (hit(x, y, NAV_BTN_X0 + i * (NAV_BTN_W + NAV_BTN_GAP), NAV_BTN_Y, NAV_BTN_W, NAV_BTN_H)) setPage((Page)(PG_MAIN + i));
    return;
  }

  if (page == PG_DTC) {
    if (hit(x, y, DB_COL[0], DB_ROW[0], DB_W, DB_H)) obdRead();
    else if (hit(x, y, DB_COL[1], DB_ROW[0], DB_W, DB_H)) {
      if (clearArmedUntil > millis()) { clearArmedUntil = 0; obdClear(); }
      else clearArmedUntil = millis() + 3000;
    } else if (hit(x, y, DB_COL[0], DB_ROW[1], DB_W, DB_H)) {
      ecuIdx = (ecuIdx + 1) % 2; dtcCount = 0; obdState = OBD_IDLE;
    } else if (hit(x, y, DB_COL[1], DB_ROW[1], DB_W, DB_H)) {
      bitrateIdx = (bitrateIdx + 1) % 4;
      if (canDriverOk) canStop();
      canDriverOk = canStart();
      rxPerSec = rxWin = 0;
    }
  }
}

// =====================================================================================
//  Arduino entry points
// =====================================================================================
void setup() {
  Serial.begin(115200);

  board = new Board();
  board->init();
  assert(board->begin());

  // Real panel size (800x480 or 1024x600). The layout is scaled to it when it is not 1024x600.
  {
    auto lcd = board->getLCD();
    int w = lcd ? (int)lcd->getFrameWidth() : 0, h = lcd ? (int)lcd->getFrameHeight() : 0;
    if (w >= 320 && h >= 240) { PW = w; PH = h; }
    Serial.printf("Panel %dx%d (layout %dx%d)\n", PW, PH, W, H);
  }

  fb = (uint16_t *)heap_caps_malloc((size_t)PW * PH * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
  assert(fb);
  fillAll(C_BG);

  selectCanTransceiver();
  canDriverOk = canStart();
  Serial.printf("CAN driver: %s (TX GPIO%d, RX GPIO%d)\n", canDriverOk ? "OK" : "FAILED", CAN_TX_PIN, CAN_RX_PIN);

  pageT = millis();
}

void loop() {
  handleTouch();
  if (page == PG_INTRO && millis() - pageT >= INTRO_MS) setPage(PG_MAIN);
  canPoll();
  obdTick();
  demoTick();
  if (apActive) server.handleClient();

  static unsigned long lastFrame = 0, lastPush = 0, lastFull = 0;
  static uint32_t lastSig = 0;
  static Page lastPg = PG_INTRO;
  bool animating = (page == PG_INTRO) || fadeActive();
  if (animating || millis() - lastFrame >= 50) {
    lastFrame = millis();
    uint32_t sig = frameSig();
    const unsigned long refreshMs = (page == PG_UPDATE) ? 4000 : 1000;   // slow safety refresh
    if (animating || sig != lastSig || millis() - lastPush >= refreshMs) {
      // UPDATE page: only push the small status band, with a full frame every 4 s
      const bool band = (page == PG_UPDATE && lastPg == PG_UPDATE && !animating && millis() - lastFull < 4000);
      lastSig = sig;
      lastPush = millis();
      renderFrame(band);
      if (!band) lastFull = millis();
      lastPg = page;
    }
  }
  delay(1);
}