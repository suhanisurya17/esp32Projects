// DuckPet.h  VERSION 8 (duck + puppy, switch at the bottom)
// Your duck floating on a pond, for the Waveshare
// ESP32-S3-Touch-LCD-1.46 (412x412 round screen), LVGL v8.3.x.
//
// Files needed in the sketch folder:  DuckPet.h, DuckArt.h, SkyArt.h and DogArt.h
//
// Two pets: tap the button at the bottom to switch between the duck on the
// pond and the puppy walking on the grass. Your choice is remembered.
//
// How to use (inside Waveshare's LVGL_Arduino example):
//   1. Put DuckPet.h and DuckArt.h in the same folder as LVGL_Arduino.ino
//   2. At the top of LVGL_Arduino.ino add:   #include "DuckPet.h"
//   3. In setup(), replace the line that builds the demo UI (something like
//      Lvgl_Example1(); or lv_demo_widgets();) with:   duckpet::create();
//
// Study timer (pill at the top, progress ring around the edge):
//   - Play/pause button (or tap the time)  -> start / pause
//   - Reset button (circle arrow)          -> back to the full time
//   - Also works: double-tap the time, or press and hold it ~1 second
//   - When it finishes, the duck celebrates; tap the timer to reset
//   Change STUDY_MINUTES below for a different length.
//
// Puppy controls:
//   - Tap the puppy  -> it barks "Woof!" and hops
//   - Tap the grass  -> zoomies! (runs fast for a few seconds)
//   - Tap the sky    -> it turns around
//   - Tilt the board -> it walks downhill, faster the more you tilt
//
// Duck controls:
//   - Tap the duck   -> it hops, wiggles, says "Quack!" and splashes down
//   - Tap the water  -> ripples spread out
//   - Tap the sky    -> the duck swims toward that spot
//
// Motion (QMI8658 accelerometer + gyroscope, read automatically):
//   - Tilt the board  -> the water stays level like real water and sloshes,
//                        and the duck slides downhill
//   - Twist quickly   -> the gyro makes the slosh react instantly
//   - Shake it        -> big waves, and the duck gets startled
// If the water tilts the WRONG way, flip IMU_X_SIGN below (1 <-> -1).
// To see raw sensor numbers in Serial Monitor, add this line ABOVE the include:
//   #define DUCKPET_DEBUG_IMU
//
// Set duckpet::onQuack to a function to play a sound when the duck quacks.

#pragma once
#include <Arduino.h>
#include <lvgl.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <Wire.h>
#include "DuckArt.h"
#include "SkyArt.h"
#include "DogArt.h"
#include <Preferences.h>

namespace duckpet {

// ---------- layout ----------
static const int SCR = 412;
static const int WATER_TOP = 140;            // highest the water can reach when tilted
static const int WATER_H = SCR - WATER_TOP;
static const int WATER_LEVEL = 262;          // calm surface height (screen y)
static const int FRONT_W = DUCK_ART_W + 28;  // small water window drawn over the duck's bottom
static const int FRONT_H = 140;
static const float MAX_SLOPE = 0.45f;        // steepest water tilt on screen (~24 degrees)
static const int DUCK_W = DUCK_ART_W;
static const int DUCK_H = DUCK_ART_H;
static const int DUCK_WATERLINE = DUCK_H - 32;  // how deep the duck sits
static const int REFL_H = DUCK_H * 55 / 100;    // reflection is squashed
static const int HOP_LEN = 20;                  // frames per hop
static const int FRAME_MS = 40;                 // ~25 fps (raise if it stutters)

// ---------- motion sensor (QMI8658 on the shared I2C bus) ----------
static const int IMU_SDA = 11, IMU_SCL = 10;
static const int IMU_X_SIGN = 1;     // flip to -1 if the water tilts the wrong way
static const int IMU_GYRO_SIGN = 1;  // flip to -1 if quick twists make the water jump the wrong way first
static const bool IMU_SWAP_XY = true;   // true for your board (set false to swap back)
static const float GYRO_TRUST = 0.92f;  // 0..1, how much to trust the gyro vs the accelerometer

// ---------- study timer ----------
static const int STUDY_MINUTES = 60;          // timer length
static const uint32_t DOUBLE_TAP_MS = 500;    // two taps closer than this = reset
static const uint32_t HOLD_RESET_MS = 900;    // press and hold this long = reset
static const uint32_t COL_RING = 0xFFB13B;    // progress ring (duck orange)
static const uint32_t COL_RING_DONE = 0x6CCB7A;
static const uint32_t COL_TIMER_TEXT = 0x8A5A00;

// Biggest font your lv_conf.h has turned on, for the countdown digits.
#if LV_FONT_MONTSERRAT_32
#define DUCKPET_TIMER_FONT &lv_font_montserrat_32
#elif LV_FONT_MONTSERRAT_28
#define DUCKPET_TIMER_FONT &lv_font_montserrat_28
#elif LV_FONT_MONTSERRAT_24
#define DUCKPET_TIMER_FONT &lv_font_montserrat_24
#elif LV_FONT_MONTSERRAT_20
#define DUCKPET_TIMER_FONT &lv_font_montserrat_20
#elif LV_FONT_MONTSERRAT_16
#define DUCKPET_TIMER_FONT &lv_font_montserrat_16
#else
#define DUCKPET_TIMER_FONT LV_FONT_DEFAULT
#endif

// ---------- colours ----------
static const uint32_t COL_SKY_TOP = 0x86CDF2;
static const uint32_t COL_SKY_BOTTOM = 0xE6F7FF;
static const uint32_t COL_WATER_SHALLOW = 0x52B3EE;
static const uint32_t COL_WATER_DEEP = 0x0C3A70;
static const uint32_t COL_WATER_LIGHT = 0xB4E3FA;  // sunlit band under the surface
static const uint32_t COL_FOAM = 0xF0FAFF;

// ---------- optional hooks ----------
void (*onQuack)() = nullptr;

// ---------- pets ----------
enum PetMode { MODE_DUCK = 0, MODE_DOG = 1 };
static PetMode petMode = MODE_DUCK;
static lv_obj_t *duckLayer, *dogLayer, *switchBtn, *switchLabel;
static Preferences prefs;

// Puppy scene
static const int GROUND_Y = 300;           // top edge of the grass
static const int DOG_FEET = 101;           // where the paws are inside the dog art
static const int DOG_HOP_LEN = 16;
static const int N_HILLS = 3, N_TUFTS_BACK = 10, N_TUFTS_FIELD = 8, N_FLOWERS = 7, N_TUFTS_FRONT = 4;
static lv_img_dsc_t imgDog[5][2];          // walkA, stand, walkB, blink, bark  x  right/left
enum { DOG_A = 0, DOG_N = 1, DOG_B = 2, DOG_BLINKF = 3, DOG_BARKF = 4 };
static lv_img_dsc_t imgTail[2], imgTuft, imgFlowerPink, imgFlowerWhite;
static lv_obj_t *dogImg, *tailImg, *dogShadow;
struct Scroller { lv_obj_t *o; float baseX; int y; float par; int w; };
static Scroller hills[N_HILLS], tufts[N_TUFTS_BACK + N_TUFTS_FIELD], flowers[N_FLOWERS], frontTufts[N_TUFTS_FRONT];
static float worldX = 0, dogSpeed = 0, walkPhase = 0;
static int dogDir = 1, dogHop = -1, dogFrame = DOG_N;
static bool dogIdle = false, dogBlinking = false;
static uint32_t dogIdleUntil = 0, dogNextIdle = 0, zoomiesUntil = 0, dogBlinkAt = 0, dogBlinkEnd = 0;

// ---------- state ----------
static lv_obj_t *scr, *duckImg, *reflImg, *bubble, *backCv, *frontCv;
static lv_obj_t *sunRays, *sunFace, *cloud1, *cloud2;
static int frontX = 0, frontTop = WATER_LEVEL;
static uint8_t *backBuf = nullptr, *frontBuf = nullptr;
static lv_img_dsc_t imgOpen[2], imgClosed[2], imgRefl[2];  // [0]=facing right, [1]=left
static lv_img_dsc_t imgRays, imgSunOpen, imgSunClosed, imgCloudBig, imgCloudSmall;

static lv_color_t rowColor[WATER_H];
static lv_color_t foam, lightWater, glint;
static uint8_t lightMix[18];
static int8_t sinTab[256];
static uint8_t rowPh1[WATER_H], rowPh2[WATER_H];  // random per-row phase for glints

static int16_t surf1[SCR];
static int16_t crest[SCR];
static int16_t gx1[SCR], gx2[SCR];

static float t = 0;
static float duckX = SCR / 2, duckVX = 0, targetX = SCR / 2;
static float manualTilt = 0;                 // from setTilt(), for testing without the sensor
static float slope = 0, slopeVel = 0;        // water surface tilt (dy/dx) and its speed
static float roll = 0;                       // board tilt angle (radians), fused accel + gyro
static float waveBoost = 0;                  // extra wave height from sloshing / shaking
static uint8_t imuAddr = 0;                  // 0 = no sensor found
static float cloud1X = 40, cloud2X = 250;
static const int SUN_X = 312, SUN_Y = 152;  // sun centre
static int sunAngle = 0;
static bool sunEyesClosed = false;
static uint32_t sunBlinkAt = 0, sunBlinkEnd = 0;
static int hopFrame = -1;
static int faceIdx = 0;
static bool eyesClosed = false;
static uint32_t nextBlink = 0, blinkEnd = 0, bubbleEnd = 0, nextWander = 0;

// ---------- small helpers ----------
static lv_obj_t *blob(lv_obj_t *parent, int x, int y, int w, int h, uint32_t col, int radius) {
  lv_obj_t *o = lv_obj_create(parent);
  lv_obj_remove_style_all(o);
  lv_obj_set_pos(o, x, y);
  lv_obj_set_size(o, w, h);
  lv_obj_set_style_bg_color(o, lv_color_hex(col), 0);
  lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(o, radius, 0);
  lv_obj_clear_flag(o, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
  return o;
}

// Build an LVGL image from plain RGBA art (sun, clouds).
static bool buildArt(lv_img_dsc_t *d, const uint8_t *rgba, int w, int h, bool mirror = false) {
  const int px = LV_IMG_PX_SIZE_ALPHA_BYTE;
  uint8_t *buf = (uint8_t *)heap_caps_malloc(w * h * px, MALLOC_CAP_SPIRAM);
  if (!buf) return false;
  for (int y = 0; y < h; y++) {
    for (int x = 0; x < w; x++) {
      const uint8_t *s = rgba + (y * w + (mirror ? w - 1 - x : x)) * 4;
      uint8_t *o = buf + (y * w + x) * px;
      lv_color_t c = lv_color_make(s[0], s[1], s[2]);
      memcpy(o, &c, sizeof(lv_color_t));
      o[px - 1] = s[3];
    }
  }
  memset(d, 0, sizeof(*d));
  d->header.cf = LV_IMG_CF_TRUE_COLOR_ALPHA;
  d->header.w = w;
  d->header.h = h;
  d->data_size = w * h * px;
  d->data = buf;
  return true;
}

static lv_obj_t *artImg(const lv_img_dsc_t *d, lv_obj_t *parent = nullptr) {
  lv_obj_t *o = lv_img_create(parent ? parent : scr);
  lv_img_set_src(o, d);
  lv_obj_clear_flag(o, LV_OBJ_FLAG_CLICKABLE);
  return o;
}

// Build an LVGL image from the RGBA art. Converting at runtime means the
// colours come out right whatever colour settings Waveshare's lv_conf uses.
static bool buildImg(lv_img_dsc_t *d, const uint8_t *rgba, bool mirror, bool reflection) {
  const int px = LV_IMG_PX_SIZE_ALPHA_BYTE;
  int outH = reflection ? REFL_H : DUCK_H;
  uint8_t *buf = (uint8_t *)heap_caps_malloc(DUCK_W * outH * px, MALLOC_CAP_SPIRAM);
  if (!buf) return false;

  uint8_t *p = buf;
  for (int y = 0; y < outH; y++) {
    int sy = reflection ? (DUCK_H - 1 - y * DUCK_H / outH) : y;
    int wobble = reflection ? (int)lroundf(2.0f * sinf(y * 0.7f)) : 0;  // wavy reflection
    uint8_t fade = reflection ? (uint8_t)(75 - 75 * y / outH) : 255;     // fades with depth
    for (int x = 0; x < DUCK_W; x++, p += px) {
      int sx = mirror ? (DUCK_W - 1 - x) : x;
      sx = constrain(sx + wobble, 0, DUCK_W - 1);
      const uint8_t *s = rgba + (sy * DUCK_W + sx) * 4;
      lv_color_t c = lv_color_make(s[0], s[1], s[2]);
      memcpy(p, &c, sizeof(lv_color_t));
      p[px - 1] = (uint8_t)(s[3] * fade / 255);
    }
  }
  memset(d, 0, sizeof(*d));
  d->header.cf = LV_IMG_CF_TRUE_COLOR_ALPHA;
  d->header.w = DUCK_W;
  d->header.h = outH;
  d->data_size = DUCK_W * outH * px;
  d->data = buf;
  return true;
}

// ---------- water ----------
// Wave part only (no tilt), used for the surface and for crest highlights.
static inline float waves(float x) {
  return (1.0f + waveBoost) * (6.0f * sinf(0.035f * x + 2.0f * t)
                             + 3.0f * sinf(0.090f * x - 3.1f * t))
       + 1.2f * sinf(0.150f * x + 3.7f * t);
}
static inline float tiltAt(float x) { return slope * (x - SCR / 2); }
static inline float surfaceY(float x) {
  return constrain(WATER_LEVEL + waves(x) + tiltAt(x), (float)WATER_TOP + 2, (float)SCR);
}

static void computeSurfaces() {
  const float K = 256.0f / (2.0f * (float)M_PI);  // radians -> table steps
  for (int x = 0; x < SCR; x++) {
    float w = waves(x);
    surf1[x] = (int16_t)constrain(WATER_LEVEL + w + tiltAt(x), (float)WATER_TOP + 2, (float)SCR);
    crest[x] = (int16_t)constrain((int)(-w * 7.0f), -40, 60);  // higher crest = brighter
    gx1[x] = (int16_t)((0.160f * x + 1.4f * t) * K);
    gx2[x] = (int16_t)((0.035f * x - 0.5f * t) * K);
  }
}

// Draw one water layer into an RGB+alpha canvas buffer.
// x0/w and top/h choose which part of the screen the buffer covers.
static void drawLayer(uint8_t *buf, int x0, int w, int top, int h, const int16_t *surf, lv_color_t foamCol) {
  const int px = LV_IMG_PX_SIZE_ALPHA_BYTE;
  uint8_t *p = buf;
  for (int yy = 0; yy < h; yy++) {
    int y = top + yy;
    if (y < WATER_TOP || y >= SCR) {  // outside the water area: see-through row
      for (int i = 0; i < w; i++, p += px) p[px - 1] = 0;
      continue;
    }
    lv_color_t base = rowColor[y - WATER_TOP];
    int gy1 = rowPh1[y - WATER_TOP], gy2 = rowPh2[y - WATER_TOP];
    for (int x = x0; x < x0 + w; x++, p += px) {
      int d = y - surf[x];
      if (d < 0) { p[px - 1] = 0; continue; }  // above water: see-through
      lv_color_t c;
      if (d < 2) {
        c = foamCol;
      } else {
        c = base;
        if (d < 18) {  // sunlit band just under the surface, brighter on crests
          int m = constrain(lightMix[d] + crest[x], 0, 255);
          c = lv_color_mix(lightWater, c, (uint8_t)m);
        }
        if (d > 4 && d < 90) {  // short shimmering streaks of reflected sky
          int a = sinTab[(gx1[x] + gy1) & 255];
          int b = sinTab[(gx2[x] + gy2) & 255];
          if (a * b > 12000 + d * 45) c = lv_color_mix(glint, c, 110);
        }
      }
      memcpy(p, &c, sizeof(lv_color_t));
      p[px - 1] = 255;
    }
  }
}

static void quack(const char *text = nullptr);

// ---------- motion sensor ----------
static bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool imuRead(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)imuAddr, (int)n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
static bool imuInit() {
  Wire.begin(IMU_SDA, IMU_SCL);  // harmless if Waveshare's code already started the bus
  const uint8_t addrs[2] = {0x6B, 0x6A};
  for (uint8_t a : addrs) {
    imuAddr = a;
    uint8_t id = 0;
    if (imuRead(0x00, &id, 1) && id == 0x05) {  // WHO_AM_I
      imuWrite(0x02, 0x40);  // CTRL1: auto-increment register address
      imuWrite(0x03, 0x15);  // CTRL2: accelerometer +-4 g, ~250 Hz
      imuWrite(0x04, 0x55);  // CTRL3: gyroscope +-512 dps, ~250 Hz
      imuWrite(0x08, 0x03);  // CTRL7: turn on accelerometer + gyroscope
      delay(30);
      Serial.printf("DuckPet: QMI8658 found at 0x%02X\n", a);
      return true;
    }
  }
  imuAddr = 0;
  Serial.println("DuckPet: motion sensor not found, tilt disabled");
  return false;
}

// Reads the sensor and updates roll (board tilt) and shake effects.
static void imuUpdate(float dt) {
  if (!imuAddr) return;
  uint8_t b[12];
  if (!imuRead(0x35, b, 12)) return;  // AX_L .. GZ_H
  auto rd = [&](int i) { return (int16_t)((b[i + 1] << 8) | b[i]); };
  float ax = rd(0) / 8192.0f, ay = rd(2) / 8192.0f, az = rd(4) / 8192.0f;  // in g
  float gx = rd(6) / 64.0f, gy = rd(8) / 64.0f, gz = rd(10) / 64.0f;     // in deg/s

  if (IMU_SWAP_XY) { float tmp = ax; ax = ay; ay = tmp; tmp = gx; gx = gy; gy = tmp; }
  ax *= IMU_X_SIGN;

  float g = sqrtf(ax * ax + ay * ay + az * az);
  if (g < 0.2f) return;  // bad reading or free fall

  // Accelerometer: which way is down? Works upright or lying flat.
  float accRoll = atan2f(ax, sqrtf(ay * ay + az * az));

  // Gyroscope: how fast is it turning? Upright, left/right tilt is a spin
  // around Z; lying flat, it's a spin around Y. Blend by how the board sits.
  float upright = fabsf(ay) / g, flat = fabsf(az) / g;
  float rate = IMU_GYRO_SIGN * IMU_X_SIGN * (gz * upright + gy * flat) * (float)DEG_TO_RAD;

  // Complementary filter: gyro for quick moves, accelerometer to stay accurate.
  roll = GYRO_TRUST * (roll + rate * dt) + (1.0f - GYRO_TRUST) * accRoll;

  // Shaking: total acceleration far from 1 g.
  float shake = fabsf(g - 1.0f);
  if (shake > 0.35f) waveBoost = min(waveBoost + shake * 0.6f, 2.5f);
  if (shake > 1.0f && hopFrame < 0) quack();  // startled!
  if (shake > 0.5f) duckVX += random(-30, 31) / 10.0f;

#ifdef DUCKPET_DEBUG_IMU
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint > 300) {
    lastPrint = millis();
    Serial.printf("acc %.2f %.2f %.2f g | gyro %.0f %.0f %.0f dps | roll %.1f deg\n",
                  ax, ay, az, gx, gy, gz, roll * 57.3f);
  }
#endif
}

// ---------- reactions ----------
static void quack(const char *text) {
  if (!text) text = (petMode == MODE_DOG) ? "Woof!" : "Quack!";
  if (petMode == MODE_DOG) { if (dogHop < 0) dogHop = 0; }
  else if (hopFrame < 0) hopFrame = 0;
  lv_label_set_text(bubble, text);
  lv_obj_clear_flag(bubble, LV_OBJ_FLAG_HIDDEN);
  bubbleEnd = lv_tick_get() + 1200;
  if (onQuack) onQuack();
}

static void rippleAnim(void *var, int32_t v) {
  lv_obj_t *r = (lv_obj_t *)var;
  intptr_t packed = (intptr_t)lv_obj_get_user_data(r);
  int cx = (packed >> 16) & 0xFFFF, cy = packed & 0xFFFF;
  int w = 16 + v * 13 / 10;
  int h = w / 4;
  lv_obj_set_size(r, w, h);
  lv_obj_set_pos(r, cx - w / 2, cy - h / 2);
  lv_obj_set_style_border_opa(r, 220 - v * 220 / 100, 0);
}
static void delOnDone(lv_anim_t *a) { lv_obj_del_async((lv_obj_t *)a->var); }

static void ripple(int cx, int cy, int delay) {
  lv_obj_t *r = lv_obj_create(scr);
  lv_obj_remove_style_all(r);
  lv_obj_set_style_radius(r, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_border_width(r, 2, 0);
  lv_obj_set_style_border_color(r, lv_color_hex(0xFFFFFF), 0);
  lv_obj_set_style_border_opa(r, 0, 0);
  lv_obj_clear_flag(r, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_user_data(r, (void *)(intptr_t)((cx << 16) | (cy & 0xFFFF)));
  lv_anim_t a;
  lv_anim_init(&a);
  lv_anim_set_var(&a, r);
  lv_anim_set_values(&a, 0, 100);
  lv_anim_set_time(&a, 1200);
  lv_anim_set_delay(&a, delay);
  lv_anim_set_exec_cb(&a, rippleAnim);
  lv_anim_set_path_cb(&a, lv_anim_path_ease_out);
  lv_anim_set_ready_cb(&a, delOnDone);
  lv_anim_start(&a);
}

// Splash droplets: little arcs flying out and falling back.
struct Drop { int cx, cy, vx, h; };
static void dropAnim(void *var, int32_t v) {
  lv_obj_t *o = (lv_obj_t *)var;
  Drop *d = (Drop *)lv_obj_get_user_data(o);
  float f = v / 100.0f;
  lv_obj_set_pos(o, d->cx + (int)(d->vx * f), d->cy - (int)(d->h * 4 * f * (1 - f)));
}
static void dropDone(lv_anim_t *a) {
  lv_obj_t *o = (lv_obj_t *)a->var;
  free(lv_obj_get_user_data(o));
  lv_obj_del_async(o);
}
static void splash(int cx, int cy) {
  for (int i = 0; i < 6; i++) {
    Drop *d = (Drop *)malloc(sizeof(Drop));
    if (!d) return;
    *d = {cx, cy, (int)random(-45, 46), (int)random(18, 40)};
    int s = random(5, 9);
    lv_obj_t *o = blob(scr, cx, cy, s, s, 0xE8F7FF, LV_RADIUS_CIRCLE);
    lv_obj_set_user_data(o, d);
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, o);
    lv_anim_set_values(&a, 0, 100);
    lv_anim_set_time(&a, 450 + random(0, 200));
    lv_anim_set_exec_cb(&a, dropAnim);
    lv_anim_set_ready_cb(&a, dropDone);
    lv_anim_start(&a);
  }
}

// ---------- study timer ----------
enum TimerState { T_READY, T_RUNNING, T_PAUSED, T_DONE };
static TimerState tState = T_READY;
static uint32_t tElapsed = 0, tStartedAt = 0, lastTimerTap = 0;
static int lastShownSec = -1, celebrateHops = 0;
static uint32_t nextCelebrate = 0;
static lv_obj_t *timerPill, *timerLabel, *timerHint, *ring;
static lv_obj_t *btnPlay, *btnReset, *playIcon;
static bool holdingPill = false;
static uint32_t holdStart = 0, flashEnd = 0, resetMsgEnd = 0;

// Quick flash of the pill so you can see every tap was registered.
static void pillFlash() {
  lv_obj_set_style_bg_opa(timerPill, LV_OPA_COVER, 0);
  lv_obj_set_style_bg_color(timerPill, lv_color_hex(0xFFE9A8), 0);
  flashEnd = lv_tick_get() + 140;
}

static uint32_t timerTotalMs() { return (uint32_t)STUDY_MINUTES * 60000UL; }
static uint32_t timerElapsedMs() {
  return tElapsed + (tState == T_RUNNING ? lv_tick_get() - tStartedAt : 0);
}

static void updatePlayIcon() {
  lv_label_set_text(playIcon, tState == T_RUNNING ? LV_SYMBOL_PAUSE : LV_SYMBOL_PLAY);
}

static void timerReset() {
  tState = T_READY;
  tElapsed = 0;
  lastShownSec = -1;  // forces the display to refresh
  celebrateHops = 0;
  lv_label_set_text(timerHint, "reset!");
  resetMsgEnd = lv_tick_get() + 1000;  // then it goes back to "tap to start"
  Serial.println("DuckPet: timer reset");
  lv_obj_set_style_arc_color(ring, lv_color_hex(COL_RING), LV_PART_INDICATOR);
  updatePlayIcon();
}

// Start, pause, or resume.
static void timerToggle() {
  uint32_t now = lv_tick_get();
  switch (tState) {
    case T_READY:
    case T_PAUSED:
      tStartedAt = now;
      tState = T_RUNNING;
      lv_label_set_text(timerHint, "studying...");
      break;
    case T_RUNNING:
      tElapsed += now - tStartedAt;
      tState = T_PAUSED;
      lv_label_set_text(timerHint, "paused");
      break;
    case T_DONE:
      timerReset();
      break;
  }
  updatePlayIcon();
}

static void timerTap() {
  uint32_t now = lv_tick_get();
  pillFlash();
  Serial.printf("DuckPet: timer tap (%lu ms since last)\n", (unsigned long)(now - lastTimerTap));
  bool doubleTap = now - lastTimerTap < DOUBLE_TAP_MS;
  lastTimerTap = doubleTap ? 0 : now;  // a third quick tap starts fresh
  if (doubleTap) { timerReset(); return; }
  timerToggle();
}

static void timerUpdate(uint32_t now) {
  // Press-and-hold reset
  if (holdingPill && now - holdStart > HOLD_RESET_MS) {
    holdingPill = false;
    lastTimerTap = 0;
    timerReset();
    pillFlash();
  }
  // Undo the tap flash / "reset!" message after a moment
  if (flashEnd && now > flashEnd) {
    flashEnd = 0;
    lv_obj_set_style_bg_color(timerPill, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(timerPill, LV_OPA_80, 0);
  }
  if (resetMsgEnd && now > resetMsgEnd) {
    resetMsgEnd = 0;
    if (tState == T_READY) lv_label_set_text(timerHint, "tap to start");
  }

  uint32_t total = timerTotalMs();
  uint32_t el = timerElapsedMs();
  if (tState == T_RUNNING && el >= total) {  // finished!
    tState = T_DONE;
    tElapsed = total;
    el = total;
    lv_label_set_text(timerHint, "break time!");
    updatePlayIcon();
    lv_obj_set_style_arc_color(ring, lv_color_hex(COL_RING_DONE), LV_PART_INDICATOR);
    celebrateHops = 3;
    nextCelebrate = now;
  }
  uint32_t remain = total - min(el, total);
  int sec = (int)((remain + 999) / 1000);  // round up so it never shows 00:00 early
  if (sec != lastShownSec) {
    lastShownSec = sec;
    lv_label_set_text_fmt(timerLabel, "%02d:%02d", sec / 60, sec % 60);
    lv_arc_set_value(ring, tState == T_DONE ? 1000 : (int)((uint64_t)remain * 1000 / total));
  }
  bool hopping = (petMode == MODE_DOG) ? dogHop >= 0 : hopFrame >= 0;
  if (celebrateHops > 0 && now >= nextCelebrate && !hopping) {
    quack("Break time!");
    celebrateHops--;
    nextCelebrate = now + 900;
  }
}

static void switchPet();
static void dogTurn(int dir);

static bool hit(lv_obj_t *o, const lv_point_t &p, int pad) {
  lv_area_t a;
  lv_obj_get_coords(o, &a);
  return p.x >= a.x1 - pad && p.x <= a.x2 + pad && p.y >= a.y1 - pad && p.y <= a.y2 + pad;
}

static void onPress(lv_event_t *e) {
  lv_point_t p;
  lv_indev_get_point(lv_indev_get_act(), &p);
  // Timer buttons get first dibs, then the rest of the timer pill.
  if (hit(btnReset, p, 8)) {
    timerReset();
    pillFlash();
    return;
  }
  if (hit(btnPlay, p, 8)) {
    timerToggle();
    pillFlash();
    lastTimerTap = 0;
    return;
  }
  if (hit(timerPill, p, 12)) {
    holdingPill = true;
    holdStart = lv_tick_get();
    timerTap();
    return;
  }
  if (hit(switchBtn, p, 8)) {
    switchPet();
    return;
  }
  if (petMode == MODE_DOG) {
    if (hit(dogImg, p, -8)) quack("Woof!");
    else if (p.y > GROUND_Y) zoomiesUntil = lv_tick_get() + 3500;  // zoomies!
    else dogTurn(-dogDir);
    return;
  }
  bool onDuck = hit(duckImg, p, -10);

  if (onDuck) {
    quack();
  } else if (p.y > surfaceY(p.x)) {
    ripple(p.x, p.y, 0);
    ripple(p.x, p.y, 280);
  } else {
    targetX = constrain((int)p.x, 85, SCR - 85);
    nextWander = lv_tick_get() + 6000;
  }
}

static void onRelease(lv_event_t *e) { holdingPill = false; }

static void showDuckFrame() {
  lv_img_set_src(duckImg, eyesClosed ? &imgClosed[faceIdx] : &imgOpen[faceIdx]);
  lv_img_set_src(reflImg, &imgRefl[faceIdx]);
}

// The front window redraws the same water just around the duck, on top of
// it, so the bottom of the duck looks submerged. It matches the back layer
// pixel for pixel, so you can't see its edges.
static void drawFront() {
  frontX = constrain((int)duckX - FRONT_W / 2, 0, SCR - FRONT_W);
  int minS = SCR;
  for (int x = frontX; x < frontX + FRONT_W; x++) minS = min(minS, (int)surf1[x]);
  frontTop = max(minS - 2, WATER_TOP);
  drawLayer(frontBuf, frontX, FRONT_W, frontTop, FRONT_H, surf1, foam);
  lv_obj_set_pos(frontCv, frontX, frontTop);
  lv_obj_invalidate(frontCv);
}

// ---------- every frame: duck scene ----------
static void duckUpdate(uint32_t now) {
  if (now > nextWander) {
    targetX = random(90, SCR - 90);
    nextWander = now + random(4000, 9000);
  }

  // Water physics: the surface wants to stay level with real gravity, so on
  // screen it tips opposite to the board. A spring + damping gives the slosh.
  float target = constrain(tanf(roll) + manualTilt * MAX_SLOPE, -MAX_SLOPE, MAX_SLOPE);
  slopeVel += (target - slope) * 0.08f;  // spring: pulls toward level
  slopeVel *= 0.90f;                     // damping: lower = sloshier
  slope = constrain(slope + slopeVel, -MAX_SLOPE, MAX_SLOPE);
  waveBoost = min(waveBoost + fabsf(slopeVel) * 2.0f, 2.5f);  // sloshing stirs up waves
  waveBoost *= 0.97f;                                          // and they calm down

  // Swim toward the target, slide downhill when tilted.
  float pull = 0.0025f * constrain(1.0f - fabsf(slope) * 2.0f, 0.0f, 1.0f);
  duckVX += (targetX - duckX) * pull + slope * 1.4f;
  duckVX *= 0.92f;
  // Keep the duck inside the round screen: the lower it sits, the narrower
  // the visible circle, so the limits shrink when the water is tilted.
  float dyc = surfaceY(duckX) - SCR / 2;
  float half = sqrtf(max(0.0f, (SCR / 2.0f) * (SCR / 2.0f) - dyc * dyc)) - DUCK_W * 0.5f;
  half = max(half, 20.0f);
  float nx = duckX + duckVX;
  if (nx < SCR / 2 - half || nx > SCR / 2 + half) duckVX *= -0.3f;  // gentle bump off the edge
  duckX = constrain(nx, SCR / 2 - half, SCR / 2 + half);
  int newFace = faceIdx;
  if (duckVX > 0.3f) newFace = 0;
  else if (duckVX < -0.3f) newFace = 1;
  if (newFace != faceIdx) { faceIdx = newFace; showDuckFrame(); }

  // Hop + wiggle when quacking.
  float hop = 0, wiggle = 0;
  if (hopFrame >= 0) {
    float f = (float)hopFrame / HOP_LEN;
    hop = -sinf((float)M_PI * f) * 48.0f;
    wiggle = sinf(f * 4.0f * (float)M_PI) * 120.0f;  // +-12 degrees
    if (++hopFrame > HOP_LEN) {
      hopFrame = -1;
      int sy = (int)surfaceY(duckX);
      ripple((int)duckX, sy + 6, 0);
      ripple((int)duckX, sy + 6, 200);
      splash((int)duckX, sy);
    }
  }

  // Bob and tip with the slope of the wave under the duck.
  float sy = surfaceY(duckX);
  float slope = (surfaceY(duckX + 12) - surfaceY(duckX - 12)) / 24.0f;
  int angle = (int)(atanf(slope) * 1800.0f / (float)M_PI * 0.8f + wiggle);
  if (angle < 0) angle += 3600;
  lv_img_set_angle(duckImg, angle);
  lv_obj_set_pos(duckImg, (int)duckX - DUCK_W / 2, (int)(sy - DUCK_WATERLINE + hop));

  // Reflection sits on the water, drops away and fades during a hop.
  lv_obj_set_pos(reflImg, (int)duckX - DUCK_W / 2 + (int)(2 * sinf(t * 2.3f)), (int)(sy + 4 - hop * 0.5f));
  lv_obj_set_style_img_opa(reflImg, (lv_opa_t)constrain(255 + (int)(hop * 5), 40, 255), 0);

  // Speech bubble follows the head.
  if (!lv_obj_has_flag(bubble, LV_OBJ_FLAG_HIDDEN)) {
    int bx = (faceIdx == 0) ? (int)duckX + 8 : (int)duckX - 92;
    lv_obj_set_pos(bubble, bx, (int)(sy - DUCK_WATERLINE + hop) - 30);
    if (now > bubbleEnd) lv_obj_add_flag(bubble, LV_OBJ_FLAG_HIDDEN);
  }

  // Blink.
  if (!eyesClosed && now > nextBlink) {
    eyesClosed = true;
    showDuckFrame();
    blinkEnd = now + 160;
  } else if (eyesClosed && now > blinkEnd) {
    eyesClosed = false;
    showDuckFrame();
    nextBlink = now + random(2500, 6500);
  }

  computeSurfaces();
  drawLayer(backBuf, 0, SCR, WATER_TOP, WATER_H, surf1, foam);
  drawFront();
  lv_obj_invalidate(backCv);
}

// ---------- every frame: sky (shared by both pets) ----------
static void skyUpdate(uint32_t now) {
  // Sun: rays turn slowly, the face bobs gently and blinks now and then.
  sunAngle = (sunAngle + 3) % 3600;  // 0.3 degrees per frame
  lv_img_set_angle(sunRays, sunAngle);
  int bob = (int)lroundf(3.0f * sinf(t * 0.8f));
  lv_obj_set_pos(sunRays, SUN_X - SUN_ART_SIZE / 2, SUN_Y - SUN_ART_SIZE / 2 + bob);
  lv_obj_set_pos(sunFace, SUN_X - SUN_ART_SIZE / 2, SUN_Y - SUN_ART_SIZE / 2 + bob);
  if (!sunEyesClosed && now > sunBlinkAt) {
    sunEyesClosed = true;
    lv_img_set_src(sunFace, &imgSunClosed);
    sunBlinkEnd = now + 220;
  } else if (sunEyesClosed && now > sunBlinkEnd) {
    sunEyesClosed = false;
    lv_img_set_src(sunFace, &imgSunOpen);
    sunBlinkAt = now + random(4000, 9000);
  }

  // Clouds float across at different speeds (parallax) and bob up and down.
  cloud1X += 0.30f;
  cloud2X += 0.14f;
  if (cloud1X > SCR + 10) cloud1X = -CLOUD_BIG_W - 10;
  if (cloud2X > SCR + 10) cloud2X = -CLOUD_SMALL_W - 10;
  lv_obj_set_pos(cloud1, (int)cloud1X, 118 + (int)lroundf(5.0f * sinf(t * 0.7f)));
  lv_obj_set_pos(cloud2, (int)cloud2X, 72 + (int)lroundf(3.0f * sinf(t * 0.5f + 1.3f)));
}

// ---------- puppy scene ----------
static float wrapf(float v, float w) { v = fmodf(v, w); return v < 0 ? v + w : v; }

static void placeScroller(Scroller &s, float wrapW) {
  float x = wrapf(s.baseX - worldX * s.par, wrapW) - (wrapW - SCR) / 2;
  lv_obj_set_pos(s.o, (int)x - s.w / 2, s.y);
}

static void showDogFrame(int f) {
  dogFrame = f;
  lv_img_set_src(dogImg, &imgDog[f][dogDir > 0 ? 0 : 1]);
}

static void dogTurn(int dir) {
  if (dir == dogDir) return;
  dogDir = dir;
  lv_img_set_src(tailImg, &imgTail[dogDir > 0 ? 0 : 1]);
  if (dogDir > 0) {  // tail sits on the dog's back end
    lv_img_set_pivot(tailImg, TAIL_W - 6, TAIL_H - 6);
  } else {
    lv_img_set_pivot(tailImg, 6, TAIL_H - 6);
  }
  showDogFrame(dogFrame);
}

static void dogUpdate(uint32_t now) {
  // Tilt: walk downhill, faster the steeper it is.
  float tiltS = tanf(roll) + manualTilt * 0.5f;
  bool tilted = fabsf(tiltS) > 0.12f;
  if (tilted) dogTurn(tiltS > 0 ? 1 : -1);

  // Every so often, stop for a little sniff / tail wag.
  bool zoomies = now < zoomiesUntil;
  if (!dogIdle && now > dogNextIdle && !tilted && !zoomies) {
    dogIdle = true;
    dogIdleUntil = now + random(2500, 4500);
  }
  if (dogIdle && (now > dogIdleUntil || tilted || zoomies)) {
    dogIdle = false;
    dogNextIdle = now + random(9000, 16000);
  }

  float target = dogIdle ? 0.0f : zoomies ? 4.2f : 1.4f + fabsf(tiltS) * 3.0f;
  if (dogHop >= 0) target = 0;
  dogSpeed += (target - dogSpeed) * 0.10f;
  worldX += dogSpeed * dogDir;

  // Walk cycle: legs A, together, legs B, together
  float hop = 0;
  if (dogHop >= 0) {
    hop = -sinf((float)M_PI * dogHop / DOG_HOP_LEN) * 30.0f;
    if (dogFrame != DOG_BARKF) showDogFrame(DOG_BARKF);
    if (++dogHop > DOG_HOP_LEN) { dogHop = -1; showDogFrame(DOG_N); }
  } else if (dogSpeed > 0.25f) {
    walkPhase += dogSpeed * 0.085f;
    static const int cycle[4] = {DOG_A, DOG_N, DOG_B, DOG_N};
    int f = cycle[((int)walkPhase) & 3];
    if (f != dogFrame) showDogFrame(f);
    if (f == DOG_N) hop = -2;  // body rises as the legs pass under it
  } else {
    // Standing: blink now and then
    if (!dogBlinking && now > dogBlinkAt) { dogBlinking = true; dogBlinkEnd = now + 170; showDogFrame(DOG_BLINKF); }
    else if (dogBlinking && now > dogBlinkEnd) { dogBlinking = false; dogBlinkAt = now + random(2500, 6000); showDogFrame(DOG_N); }
    else if (!dogBlinking && dogFrame != DOG_N) showDogFrame(DOG_N);
  }

  int dx = SCR / 2 - DOG_W / 2;
  int dy = GROUND_Y + 14 - DOG_FEET + (int)hop;
  lv_obj_set_pos(dogImg, dx, dy);
  // Tail: happy fast wag when standing or barking, slower while walking
  bool happy = dogIdle || dogHop >= 0 || dogSpeed < 0.3f;
  int wag = (int)(sinf(t * (happy ? 16.0f : 8.0f)) * (happy ? 220.0f : 130.0f));
  lv_img_set_angle(tailImg, wag < 0 ? wag + 3600 : wag);
  if (dogDir > 0) lv_obj_set_pos(tailImg, dx + 32 - (TAIL_W - 6), dy + 52 - (TAIL_H - 6));
  else lv_obj_set_pos(tailImg, dx + (DOG_W - 32) - 6, dy + 52 - (TAIL_H - 6));
  // Shadow shrinks when hopping
  int sw = 84 + (int)(hop * 0.8f);
  lv_obj_set_size(dogShadow, sw, 12);
  lv_obj_set_pos(dogShadow, SCR / 2 - sw / 2 + dogDir * 4, GROUND_Y + 8);

  // Scroll the world (things closer to you move faster)
  for (auto &h : hills) placeScroller(h, 820);
  for (auto &g : tufts) placeScroller(g, 500);
  for (auto &f : flowers) placeScroller(f, 500);
  for (auto &g : frontTufts) placeScroller(g, 500);

  // Speech bubble near the puppy's head
  if (!lv_obj_has_flag(bubble, LV_OBJ_FLAG_HIDDEN)) {
    int bx = (dogDir > 0) ? SCR / 2 + 30 : SCR / 2 - 100;
    lv_obj_set_pos(bubble, bx, dy - 22);
    if (now > bubbleEnd) lv_obj_add_flag(bubble, LV_OBJ_FLAG_HIDDEN);
  }
}

static void buildDogScene() {
  dogLayer = lv_obj_create(scr);
  lv_obj_remove_style_all(dogLayer);
  lv_obj_set_size(dogLayer, SCR, SCR);
  lv_obj_clear_flag(dogLayer, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

  // Rolling hills far away (slow), then the meadow
  for (int i = 0; i < N_HILLS; i++) {
    int r = 150 + 30 * (i % 2);
    hills[i] = {blob(dogLayer, 0, 0, 2 * r, 2 * r, i % 2 ? 0xA8DE8A : 0xBCE7A0, LV_RADIUS_CIRCLE),
                (float)(i * 280 + 60), GROUND_Y - 50 - 10 * (i % 2), 0.35f, 2 * r};
  }
  lv_obj_t *ground = blob(dogLayer, 0, GROUND_Y, SCR, SCR - GROUND_Y, 0x9BDB76, 0);
  lv_obj_set_style_bg_grad_color(ground, lv_color_hex(0x5DAA4A), 0);
  lv_obj_set_style_bg_grad_dir(ground, LV_GRAD_DIR_VER, 0);

  // Grass tufts along the edge and in the field, flowers dotted around
  int n = 0;
  for (int i = 0; i < N_TUFTS_BACK; i++, n++)
    tufts[n] = {artImg(&imgTuft, dogLayer), (float)(i * 50 + random(0, 20)), GROUND_Y - TUFT_H + 6, 1.0f, TUFT_W};
  for (int i = 0; i < N_TUFTS_FIELD; i++, n++) {
    int y = random(GROUND_Y + 30, SCR - 40);
    tufts[n] = {artImg(&imgTuft, dogLayer), (float)random(0, 500), y, 1.0f + (y - GROUND_Y) / 160.0f, TUFT_W};
  }
  for (int i = 0; i < N_FLOWERS; i++) {
    int y = random(GROUND_Y + 22, SCR - 50);
    flowers[i] = {artImg(i % 2 ? &imgFlowerWhite : &imgFlowerPink, dogLayer), (float)(i * 72 + random(0, 30)), y,
                  1.0f + (y - GROUND_Y) / 160.0f, FLOWER_W};
  }

  // Puppy: shadow, tail (behind the body), body
  dogShadow = blob(dogLayer, 0, 0, 84, 12, 0x3F7F34, LV_RADIUS_CIRCLE);
  lv_obj_set_style_bg_opa(dogShadow, LV_OPA_30, 0);
  tailImg = artImg(&imgTail[0], dogLayer);
  lv_img_set_pivot(tailImg, TAIL_W - 6, TAIL_H - 6);
  dogImg = artImg(&imgDog[DOG_N][0], dogLayer);

  // A few tufts in front of the paws for depth
  for (int i = 0; i < N_TUFTS_FRONT; i++)
    frontTufts[i] = {artImg(&imgTuft, dogLayer), (float)(i * 125 + 40), GROUND_Y + 2, 1.15f, TUFT_W};

  dogNextIdle = lv_tick_get() + 8000;
  dogBlinkAt = lv_tick_get() + 2000;
}

// ---------- switching pets ----------
static void applyMode() {
  bool dog = petMode == MODE_DOG;
  if (dog) { lv_obj_add_flag(duckLayer, LV_OBJ_FLAG_HIDDEN); lv_obj_clear_flag(dogLayer, LV_OBJ_FLAG_HIDDEN); }
  else { lv_obj_add_flag(dogLayer, LV_OBJ_FLAG_HIDDEN); lv_obj_clear_flag(duckLayer, LV_OBJ_FLAG_HIDDEN); }
  lv_label_set_text(switchLabel, dog ? LV_SYMBOL_LOOP "  Duck" : LV_SYMBOL_LOOP "  Puppy");
  lv_obj_add_flag(bubble, LV_OBJ_FLAG_HIDDEN);
}

static void switchPet() {
  petMode = (petMode == MODE_DUCK) ? MODE_DOG : MODE_DUCK;
  prefs.putUChar("pet", (uint8_t)petMode);  // remembered after power-off
  applyMode();
  Serial.printf("DuckPet: switched to %s\n", petMode == MODE_DOG ? "puppy" : "duck");
}

// ---------- every frame ----------
static void tick(lv_timer_t *) {
  uint32_t now = lv_tick_get();
  t += FRAME_MS / 1000.0f;
  imuUpdate(FRAME_MS / 1000.0f);
  timerUpdate(now);
  skyUpdate(now);
  if (petMode == MODE_DOG) dogUpdate(now);
  else duckUpdate(now);
}

// ---------- public API ----------
// Manual tilt (-1..1), added on top of the sensor. Handy for testing.
void setTilt(float tx) { manualTilt = constrain(tx, -1.0f, 1.0f); }

void create() {
  scr = lv_scr_act();
  lv_obj_clean(scr);
  lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(scr, LV_OBJ_FLAG_CLICKABLE);

  // Duck images (open/closed eyes, both directions, plus reflections)
  bool ok = true;
  for (int i = 0; i < 2; i++) {
    ok &= buildImg(&imgOpen[i], DUCK_ART_OPEN, i == 1, false);
    ok &= buildImg(&imgClosed[i], DUCK_ART_CLOSED, i == 1, false);
    ok &= buildImg(&imgRefl[i], DUCK_ART_OPEN, i == 1, true);
  }
  ok &= buildArt(&imgRays, SUN_RAYS, SUN_ART_SIZE, SUN_ART_SIZE);
  ok &= buildArt(&imgSunOpen, SUN_FACE_OPEN, SUN_ART_SIZE, SUN_ART_SIZE);
  ok &= buildArt(&imgSunClosed, SUN_FACE_CLOSED, SUN_ART_SIZE, SUN_ART_SIZE);
  ok &= buildArt(&imgCloudBig, CLOUD_BIG, CLOUD_BIG_W, CLOUD_BIG_H);
  ok &= buildArt(&imgCloudSmall, CLOUD_SMALL, CLOUD_SMALL_W, CLOUD_SMALL_H);
  const uint8_t *dogArt[5] = {DOG_WALK_A, DOG_STAND, DOG_WALK_B, DOG_BLINK, DOG_BARK};
  for (int f = 0; f < 5; f++)
    for (int m = 0; m < 2; m++) ok &= buildArt(&imgDog[f][m], dogArt[f], DOG_W, DOG_H, m == 1);
  ok &= buildArt(&imgTail[0], DOG_TAIL, TAIL_W, TAIL_H);
  ok &= buildArt(&imgTail[1], DOG_TAIL, TAIL_W, TAIL_H, true);
  ok &= buildArt(&imgTuft, GRASS_TUFT, TUFT_W, TUFT_H);
  ok &= buildArt(&imgFlowerPink, FLOWER_PINK, FLOWER_W, FLOWER_H);
  ok &= buildArt(&imgFlowerWhite, FLOWER_WHITE, FLOWER_W, FLOWER_H);
  size_t bsz = LV_CANVAS_BUF_SIZE_TRUE_COLOR_ALPHA(SCR, WATER_H);
  size_t fsz = LV_CANVAS_BUF_SIZE_TRUE_COLOR_ALPHA(FRONT_W, FRONT_H);
  backBuf = (uint8_t *)heap_caps_malloc(bsz, MALLOC_CAP_SPIRAM);
  frontBuf = (uint8_t *)heap_caps_malloc(fsz, MALLOC_CAP_SPIRAM);
  if (!ok || !backBuf || !frontBuf) {
    Serial.println("DuckPet: PSRAM allocation failed. Set Tools > PSRAM to OPI PSRAM.");
    return;
  }

  // Colour tables
  lv_color_t shallow = lv_color_hex(COL_WATER_SHALLOW), deep = lv_color_hex(COL_WATER_DEEP);
  for (int y = 0; y < WATER_H; y++) {
    int m = constrain((y - (WATER_LEVEL - WATER_TOP)) * 255 / (SCR - WATER_LEVEL), 0, 255);
    rowColor[y] = lv_color_mix(deep, shallow, (uint8_t)m);
  }
  for (int d = 0; d < 18; d++) lightMix[d] = (uint8_t)((18 - d) * 120 / 18);
  for (int i = 0; i < 256; i++) sinTab[i] = (int8_t)lroundf(127.0f * sinf(i * 2.0f * (float)M_PI / 256.0f));
  lightWater = lv_color_hex(COL_WATER_LIGHT);
  foam = lv_color_mix(lv_color_hex(COL_FOAM), lightWater, 170);
  for (int y = 0; y < WATER_H; y++) { rowPh1[y] = (uint8_t)esp_random(); rowPh2[y] = (uint8_t)esp_random(); }
  glint = lv_color_hex(0xFFFFFF);

  // Sky, sun, clouds
  lv_obj_t *sky = blob(scr, 0, 0, SCR, SCR, COL_SKY_TOP, 0);
  lv_obj_set_style_bg_grad_color(sky, lv_color_hex(COL_SKY_BOTTOM), 0);
  lv_obj_set_style_bg_grad_dir(sky, LV_GRAD_DIR_VER, 0);
  // Small far cloud behind the sun, big cloud in front of it.
  cloud2 = artImg(&imgCloudSmall);
  sunRays = artImg(&imgRays);
  lv_img_set_pivot(sunRays, SUN_ART_SIZE / 2, SUN_ART_SIZE / 2);
  sunFace = artImg(&imgSunOpen);
  cloud1 = artImg(&imgCloudBig);
  sunBlinkAt = lv_tick_get() + 3000;

  // Layers, back to front: back water, duck, front wave, reflection
  // Duck scene lives in its own layer so it can be hidden for the puppy
  duckLayer = lv_obj_create(scr);
  lv_obj_remove_style_all(duckLayer);
  lv_obj_set_size(duckLayer, SCR, SCR);
  lv_obj_clear_flag(duckLayer, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

  backCv = lv_canvas_create(duckLayer);
  lv_canvas_set_buffer(backCv, backBuf, SCR, WATER_H, LV_IMG_CF_TRUE_COLOR_ALPHA);
  lv_obj_set_pos(backCv, 0, WATER_TOP);

  duckImg = lv_img_create(duckLayer);
  lv_img_set_src(duckImg, &imgOpen[0]);
  lv_img_set_pivot(duckImg, DUCK_W / 2, DUCK_WATERLINE);
  lv_img_set_antialias(duckImg, true);

  frontCv = lv_canvas_create(duckLayer);
  lv_canvas_set_buffer(frontCv, frontBuf, FRONT_W, FRONT_H, LV_IMG_CF_TRUE_COLOR_ALPHA);

  reflImg = lv_img_create(duckLayer);

  lv_img_set_src(reflImg, &imgRefl[0]);

  lv_obj_t *layers[] = {backCv, duckImg, frontCv, reflImg};
  for (lv_obj_t *o : layers) lv_obj_clear_flag(o, LV_OBJ_FLAG_CLICKABLE);

  buildDogScene();

  // Speech bubble
  bubble = lv_label_create(scr);
  lv_label_set_text(bubble, "Quack!");
  lv_obj_set_style_bg_color(bubble, lv_color_hex(0xFFFFFF), 0);
  lv_obj_set_style_bg_opa(bubble, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(bubble, 12, 0);
  lv_obj_set_style_pad_all(bubble, 8, 0);
  lv_obj_set_style_text_color(bubble, lv_color_hex(0x8A5A00), 0);
  lv_obj_clear_flag(bubble, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_flag(bubble, LV_OBJ_FLAG_HIDDEN);

  // Study timer: progress ring around the edge + pill with the countdown
  ring = lv_arc_create(scr);
  lv_obj_remove_style_all(ring);  // no knob, no padding
  lv_obj_set_size(ring, SCR, SCR);
  lv_obj_set_pos(ring, 0, 0);
  lv_arc_set_rotation(ring, 270);  // start at the top
  lv_arc_set_bg_angles(ring, 0, 360);
  lv_arc_set_range(ring, 0, 1000);
  lv_arc_set_value(ring, 1000);
  lv_obj_set_style_arc_width(ring, 8, LV_PART_MAIN);
  lv_obj_set_style_arc_color(ring, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
  lv_obj_set_style_arc_opa(ring, LV_OPA_40, LV_PART_MAIN);
  lv_obj_set_style_arc_width(ring, 8, LV_PART_INDICATOR);
  lv_obj_set_style_arc_color(ring, lv_color_hex(COL_RING), LV_PART_INDICATOR);
  lv_obj_set_style_arc_rounded(ring, true, LV_PART_INDICATOR);
  lv_obj_clear_flag(ring, LV_OBJ_FLAG_CLICKABLE);

  timerPill = lv_obj_create(scr);
  lv_obj_remove_style_all(timerPill);
  lv_obj_set_size(timerPill, 156, 100);
  lv_obj_align(timerPill, LV_ALIGN_TOP_MID, 0, 16);
  lv_obj_set_style_bg_color(timerPill, lv_color_hex(0xFFFFFF), 0);
  lv_obj_set_style_bg_opa(timerPill, LV_OPA_80, 0);
  lv_obj_set_style_radius(timerPill, 22, 0);
  lv_obj_clear_flag(timerPill, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

  timerLabel = lv_label_create(timerPill);
  lv_obj_set_style_text_font(timerLabel, DUCKPET_TIMER_FONT, 0);
  lv_obj_set_style_text_color(timerLabel, lv_color_hex(COL_TIMER_TEXT), 0);
  lv_obj_align(timerLabel, LV_ALIGN_TOP_MID, 0, 6);

  timerHint = lv_label_create(timerPill);
  lv_obj_set_style_text_color(timerHint, lv_color_hex(COL_TIMER_TEXT), 0);
  lv_obj_set_style_text_opa(timerHint, LV_OPA_70, 0);
  lv_obj_align(timerHint, LV_ALIGN_TOP_MID, 0, 40);

  // Two round buttons: play/pause and reset
  btnPlay = blob(timerPill, 0, 0, 38, 38, 0xFFE9A8, LV_RADIUS_CIRCLE);
  lv_obj_align(btnPlay, LV_ALIGN_BOTTOM_MID, -26, -6);
  playIcon = lv_label_create(btnPlay);
  lv_obj_set_style_text_color(playIcon, lv_color_hex(COL_TIMER_TEXT), 0);
  lv_obj_center(playIcon);
  btnReset = blob(timerPill, 0, 0, 38, 38, 0xFFE9A8, LV_RADIUS_CIRCLE);
  lv_obj_align(btnReset, LV_ALIGN_BOTTOM_MID, 26, -6);
  lv_obj_t *resetIcon = lv_label_create(btnReset);
  lv_label_set_text(resetIcon, LV_SYMBOL_REFRESH);
  lv_obj_set_style_text_color(resetIcon, lv_color_hex(COL_TIMER_TEXT), 0);
  lv_obj_center(resetIcon);
  timerReset();
  lv_label_set_text(timerHint, "tap to start");
  resetMsgEnd = 0;
  timerUpdate(lv_tick_get());

  // Pet switch button at the bottom
  switchBtn = lv_obj_create(scr);
  lv_obj_remove_style_all(switchBtn);
  lv_obj_set_size(switchBtn, 112, 36);
  lv_obj_align(switchBtn, LV_ALIGN_BOTTOM_MID, 0, -26);
  lv_obj_set_style_bg_color(switchBtn, lv_color_hex(0xFFFFFF), 0);
  lv_obj_set_style_bg_opa(switchBtn, LV_OPA_80, 0);
  lv_obj_set_style_radius(switchBtn, 18, 0);
  lv_obj_clear_flag(switchBtn, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
  switchLabel = lv_label_create(switchBtn);
  lv_obj_set_style_text_color(switchLabel, lv_color_hex(COL_TIMER_TEXT), 0);
  lv_obj_center(switchLabel);

  prefs.begin("duckpet", false);
  petMode = (PetMode)prefs.getUChar("pet", MODE_DUCK);
  applyMode();

  lv_obj_add_event_cb(scr, onPress, LV_EVENT_PRESSED, nullptr);
  lv_obj_add_event_cb(scr, onRelease, LV_EVENT_RELEASED, nullptr);
  lv_obj_add_event_cb(scr, onRelease, LV_EVENT_PRESS_LOST, nullptr);

  // Version tag so you can tell this build is running (disappears after 3 s)
  Serial.println("DuckPet v8 running");
  lv_obj_t *ver = lv_label_create(scr);
  lv_label_set_text(ver, "DuckPet v8");
  lv_obj_set_style_text_color(ver, lv_color_hex(0x2A6FA8), 0);
  lv_obj_align(ver, LV_ALIGN_CENTER, 0, -30);
  lv_obj_del_delayed(ver, 3000);

  randomSeed(esp_random());
  nextBlink = lv_tick_get() + 2000;
  nextWander = lv_tick_get() + 3000;
  imuInit();
  computeSurfaces();
  drawLayer(backBuf, 0, SCR, WATER_TOP, WATER_H, surf1, foam);
  drawFront();
  lv_timer_create(tick, FRAME_MS, nullptr);
}

}  // namespace duckpet
