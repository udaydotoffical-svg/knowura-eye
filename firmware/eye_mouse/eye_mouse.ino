#include "esp_camera.h"
#include "img_converters.h"
#include <Preferences.h>
#include <HijelHID_BLEMouse.h>

HijelBLEMouse mouse;
Preferences prefs;

// saved to flash, so the board works standalone after setup
struct Cfg {
  int thr, maxStep, sw, sh;
  float sens, sm;
  bool mouseOn, clickOn, calibrated;
  float cfX[6], cfY[6], nmx, nmy, nsx, nsy;
  int calErr;
} C = {60, 25, 1755, 1097, 0.4, 0.35, true, true, false, {0}, {0}, 0, 0, 1, 1, 0};

const int NP = 13;  // calibration targets, % of screen
const uint8_t PT[NP][2] = {{50,50},{5,5},{95,5},{95,95},{5,95},{50,5},{95,50},{50,95},{5,50},{27,27},{73,27},{73,73},{27,73}};
float sampX[NP], sampY[NP], calSX = 0, calSY = 0, px = 0, py = 0, sx = -1, sy = -1;
int calIdx = 0, calN = 0, missing = 0, frames = 0, fps = 0, curX = 0, curY = 0, tick = 0;
bool calActive = false, found = false;
unsigned long calT = 0, lastClick = 0, t0 = 0, lastState = 0;

void save() { prefs.begin("eye", false); prefs.putBytes("c", &C, sizeof C); prefs.end(); }
void load() {
  prefs.begin("eye", true);
  if (prefs.getBytesLength("c") == sizeof C) prefs.getBytes("c", &C, sizeof C);
  prefs.end();
}

void sendPkt(uint8_t type, const uint8_t* d, size_t n) {
  uint8_t h[5] = {0xAA, 0x55, type, (uint8_t)n, (uint8_t)(n >> 8)};
  Serial.write(h, 5);
  Serial.write(d, n);
}

void feat(float x, float y, float* f) {
  float u = constrain((x - C.nmx) / C.nsx, -1.3, 1.3), v = constrain((y - C.nmy) / C.nsy, -1.3, 1.3);
  f[0] = 1; f[1] = u; f[2] = v; f[3] = u * v; f[4] = u * u; f[5] = v * v;
}

void toScreen(float x, float y, int& ox, int& oy) {
  float f[6], a = 0, b = 0;
  feat(x, y, f);
  for (int i = 0; i < 6; i++) { a += C.cfX[i] * f[i]; b += C.cfY[i] * f[i]; }
  ox = constrain((int)a, 0, C.sw);
  oy = constrain((int)b, 0, C.sh);
}

// least-squares quadratic fit: pupil (x,y) -> screen (X,Y)
bool fitModel() {
  float lx = 1e9, hx = -1e9, ly = 1e9, hy = -1e9;
  C.nmx = C.nmy = 0;
  for (int i = 0; i < NP; i++) {
    C.nmx += sampX[i]; C.nmy += sampY[i];
    lx = min(lx, sampX[i]); hx = max(hx, sampX[i]);
    ly = min(ly, sampY[i]); hy = max(hy, sampY[i]);
  }
  C.nmx /= NP; C.nmy /= NP;
  C.nsx = max((hx - lx) / 2, 1.0f); C.nsy = max((hy - ly) / 2, 1.0f);

  double M[6][8] = {};
  for (int k = 0; k < NP; k++) {
    float f[6]; feat(sampX[k], sampY[k], f);
    double tX = PT[k][0] * C.sw / 100.0, tY = PT[k][1] * C.sh / 100.0;
    for (int i = 0; i < 6; i++) {
      for (int j = 0; j < 6; j++) M[i][j] += f[i] * f[j];
      M[i][6] += f[i] * tX; M[i][7] += f[i] * tY;
    }
  }
  for (int i = 1; i < 6; i++) M[i][i] += 0.01;
  for (int c = 0; c < 6; c++) {
    int p = c;
    for (int r = c + 1; r < 6; r++) if (fabs(M[r][c]) > fabs(M[p][c])) p = r;
    for (int j = 0; j < 8; j++) { double t = M[c][j]; M[c][j] = M[p][j]; M[p][j] = t; }
    if (fabs(M[c][c]) < 1e-9) return false;
    for (int r = 0; r < 6; r++) if (r != c) {
      double m = M[r][c] / M[c][c];
      for (int j = c; j < 8; j++) M[r][j] -= m * M[c][j];
    }
  }
  for (int i = 0; i < 6; i++) { C.cfX[i] = M[i][6] / M[i][i]; C.cfY[i] = M[i][7] / M[i][i]; }

  double err = 0;
  for (int k = 0; k < NP; k++) {
    int ox, oy; toScreen(sampX[k], sampY[k], ox, oy);
    double dx = ox - PT[k][0] * C.sw / 100.0, dy = oy - PT[k][1] * C.sh / 100.0;
    err += dx * dx + dy * dy;
  }
  C.calErr = (int)sqrt(err / NP);
  return true;
}

void homeCursor() {
  if (!mouse.isPaired()) return;
  for (int i = 0; i < 20; i++) { mouse.moveTo(-100, -100); delay(4); }
  curX = curY = 0;
}

void startCal() { calActive = true; C.calibrated = false; calIdx = 0; calN = 0; calSX = calSY = 0; calT = millis(); }

void feedCal(float x, float y) {
  calSX += x; calSY += y;
  if (++calN < 20) return;
  sampX[calIdx] = calSX / calN; sampY[calIdx] = calSY / calN;
  calSX = calSY = 0; calN = 0; calT = millis();
  if (++calIdx >= NP) {
    calActive = false;
    C.calibrated = fitModel();
    if (C.calibrated) { save(); homeCursor(); }
  }
}

bool findPupil(camera_fb_t* fb, float& x, float& y) {
  long sX = 0, sY = 0, n = 0;
  for (int j = 0; j < fb->height; j++)
    for (int i = 0; i < fb->width; i++)
      if (fb->buf[j * fb->width + i] < C.thr) { sX += i; sY += j; n++; }
  if (n < 15 || n > 2500) return false;
  x = (float)sX / n; y = (float)sY / n;
  return true;
}

void cmd(String s) {
  if (s == "save") { save(); return; }
  int e = s.indexOf('=');
  if (e < 0) return;
  String k = s.substring(0, e), v = s.substring(e + 1);
  if (k == "thr") C.thr = v.toInt();
  else if (k == "sens") C.sens = v.toFloat();
  else if (k == "sm") C.sm = v.toFloat();
  else if (k == "ms") C.maxStep = v.toInt();
  else if (k == "sw") C.sw = v.toInt();
  else if (k == "sh") C.sh = v.toInt();
  else if (k == "mo") C.mouseOn = v.toInt();
  else if (k == "ck") C.clickOn = v.toInt();
  else if (k == "cal") {
    if (v == "start") startCal();
    else if (v == "stop") calActive = false;
    else homeCursor();
  }
}

void readSerial() {
  static String b;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { b.trim(); if (b.length()) cmd(b); b = ""; }
    else if (b.length() < 64) b += c;
  }
}

void sendState() {
  char b[160];
  int n = snprintf(b, sizeof b, "%.1f,%.1f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%d,%d,%d",
    px, py, found, calIdx < NP ? calIdx : 0, calActive, C.calibrated, C.calErr, calN * 5,
    mouse.isPaired(), fps, C.thr, C.sens, C.sm, C.maxStep, C.mouseOn, C.clickOn);
  sendPkt(1, (uint8_t*)b, n);
}

void setup() {
  Serial.setTxBufferSize(16384);
  Serial.begin(921600);
  load();

  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = 11; c.pin_d1 = 9; c.pin_d2 = 8; c.pin_d3 = 10;
  c.pin_d4 = 12; c.pin_d5 = 18; c.pin_d6 = 17; c.pin_d7 = 16;
  c.pin_xclk = 15; c.pin_pclk = 13; c.pin_vsync = 6; c.pin_href = 7;
  c.pin_sscb_sda = 4; c.pin_sscb_scl = 5; c.pin_pwdn = -1; c.pin_reset = -1;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_GRAYSCALE; c.frame_size = FRAMESIZE_QQVGA;
  c.jpeg_quality = 12; c.fb_count = 1;
  c.fb_location = CAMERA_FB_IN_PSRAM; c.grab_mode = CAMERA_GRAB_LATEST;
  if (esp_camera_init(&c) != ESP_OK) { for (;;) { sendPkt(3, (uint8_t*)"cam", 3); delay(1000); } }

  mouse.begin();
  t0 = millis();
}

void loop() {
  readSerial();

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return;
  float x, y;
  bool f = findPupil(fb, x, y);

  // preview frame every 3rd loop (skipped while calibrating)
  if (++tick % 3 == 0 && !calActive) {
    uint8_t* j = NULL; size_t l = 0;
    if (frame2jpg(fb, 40, &j, &l)) { sendPkt(2, j, l); free(j); }
  }
  esp_camera_fb_return(fb);

  frames++;
  if (millis() - t0 >= 1000) { fps = frames; frames = 0; t0 = millis(); }
  if (millis() - lastState >= 100) { sendState(); lastState = millis(); }

  found = f;
  if (!f) { missing++; return; }
  px = x; py = y;

  // blink = pupil gone 2-12 frames
  if (missing >= 2 && missing <= 12 && C.calibrated && !calActive && C.clickOn &&
      mouse.isPaired() && millis() - lastClick > 400) {
    mouse.click(MouseButton::Left);
    lastClick = millis();
  }
  missing = 0;

  if (sx < 0) { sx = x; sy = y; }
  else { sx += C.sm * (x - sx); sy += C.sm * (y - sy); }

  if (calActive) {
    if (millis() - calT < 600) return;  // let your eyes land on the new ball
    feedCal(sx, sy);
    return;
  }

  if (!C.calibrated || !C.mouseOn || !mouse.isPaired()) return;

  int tx, ty;
  toScreen(sx, sy, tx, ty);
  int mx = constrain((int)((tx - curX) * C.sens), -C.maxStep, C.maxStep);
  int my = constrain((int)((ty - curY) * C.sens), -C.maxStep, C.maxStep);
  if (mx || my) { mouse.moveTo(mx, my); curX += mx; curY += my; }
}
