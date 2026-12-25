/*
 * 360° サーボ 2 輪ローバー（2026-12-24）
 *   AtomS3R-CAM + AtomMotion V1.2 + M5Stack 360° サーボ ×2（左右に 1 個ずつ。車輪を直に回す差動 2 輪）
 *   マルチパッド（StickS3）から ESP-NOW（ch1、24Mbps）で操作する。ToF タンクと同じ形（'#' + 1 文字 + int32 x 8）
 *
 * 360° サーボ: パルス 1500µs 付近で止まり、そこから離すほど速く回る（向きはずれの符号）。
 *   パルス = 止まる点 + 向き × 速さ % × SPAN / 100。止まる点は個体ごとにずれるので、シリアルの center で合わせて NVS に保存
 *   左右は鏡像に付くので、向きは L = +1、R = -1 から始める（前進で両輪が前へ回るように dir で直す）
 *
 * 受け:
 *   #?            → #! を送ってきた相手へ（接続確認）
 *   #v [0] 前 % [2] 旋回 %（左が +）   500ms 届かなければ止まる
 *   #s / #f       止まる
 *   文字 "stream" / "stop" / "b"（電池 "V7.6" を返す）
 * 送り:
 *   映像（最後に話しかけてきた相手宛て。まだ誰も話しかけていなければ送らない）: [0x01 先頭 / 0x00 続き][長さ] + 240 バイト … [0xFF][0][1 枚の大きさ 4 バイト]（XL330・ToF タンクと同じ）
 *   #d [0] -1（ToF 無し）[1] 0 [2] 0 [3] 電池 1/100 V   100ms ごと
 *      → パッドは #d から AtomMotion の機体の MAC を覚えるので、パッドを書き換えずに「ToF Tank」の欄で操作できる
 *   #i [3] 電池 1/100 V   1 秒ごと
 *
 * USB シリアル（調整用）: help で一覧
 */
#include <M5Unified.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_camera.h>
#include <driver/i2c.h>
#include <Preferences.h>
#include <M5AtomicMotion.h>

static const uint8_t INA226_ADDR = 0x40;          // AtomMotion V1.2 の電圧・電流（Wire1）

// ── カメラ（AtomS3R-CAM）──────────────────────────
#define CAM_PIN_XCLK 21
#define CAM_PIN_SIOD 12
#define CAM_PIN_SIOC 9
#define CAM_PIN_D0 3
#define CAM_PIN_D1 42
#define CAM_PIN_D2 46
#define CAM_PIN_D3 48
#define CAM_PIN_D4 4
#define CAM_PIN_D5 17
#define CAM_PIN_D6 11
#define CAM_PIN_D7 13
#define CAM_PIN_VSYNC 10
#define CAM_PIN_HREF 14
#define CAM_PIN_PCLK 40
#define CAM_PIN_POWER 18

M5AtomicMotion AtomicMotion;
static Preferences prefs;
static bool motionOk = false, inaOk = false, camOk = false;

// ── 調整値（NVS "rover"）───────────────────────────
//   ポートはシリアルの ch で変えられる（初め: S2 = 左、S4 = 右。ブラケットに巻いたケーブルが届くポート、2026-12-24 実機）
static int chL = 1, chR = 3;                      // AtomMotion のサーボ ch（0..3 = S1..S4）
static float centerL = 1500, centerR = 1500;      // 止まる点（µs）
static int dirL = 1, dirR = -1;                   // 回る向き（前進が + になるように）
static float SPAN = 500;                          // 100% のときの止まる点からのずれ（µs）
static void loadPrefs() {
  prefs.begin("rover", true);
  chL = prefs.getInt("chL", 1); chR = prefs.getInt("chR", 3);
  centerL = prefs.getFloat("cL", 1500); centerR = prefs.getFloat("cR", 1500);
  dirL = prefs.getInt("dirL", 1); dirR = prefs.getInt("dirR", -1);
  SPAN = prefs.getFloat("span", 500);
  prefs.end();
}
static void savePrefs() {
  prefs.begin("rover", false);
  prefs.putInt("chL", chL); prefs.putInt("chR", chR);
  prefs.putFloat("cL", centerL); prefs.putFloat("cR", centerR);
  prefs.putInt("dirL", dirL); prefs.putInt("dirR", dirR);
  prefs.putFloat("span", SPAN);
  prefs.end();
}

// ── 車輪（360° サーボ）──────────────────────────────
static const float DEADBAND = 3.0f;               // これより小さい % は止まる点に（ゆっくり這うのを防ぐ）
static const float ACCEL_PPS = 400.0f;            // 速さの変わり方の上限（%/s。急に逆転して跳ねないように）
static float wheelTgtL = 0, wheelTgtR = 0, wheelL = 0, wheelR = 0, usL = 1500, usR = 1500;
static uint32_t driveUntil = 0, rawUntil = 0;     // rawUntil: シリアルの p でパルスを直に出している間は上書きしない

static void servoPulse(int ch, float us) {
  if (!motionOk) return;
  AtomicMotion.setServoPulse(ch, (uint16_t)constrain(us, 500.0f, 2500.0f));
}
static float wheelUs(float pct, float center, int dir) {
  if (fabsf(pct) < DEADBAND) return center;
  return center + dir * constrain(pct, -100.0f, 100.0f) * SPAN / 100.0f;
}
static void wheelsWrite() {
  usL = wheelUs(wheelL, centerL, dirL);
  usR = wheelUs(wheelR, centerR, dirR);
  servoPulse(chL, usL);
  servoPulse(chR, usR);
}
static void wheelsUpdate(uint32_t dtMs) {
  float step = ACCEL_PPS * dtMs / 1000.0f;
  wheelL += constrain(wheelTgtL - wheelL, -step, step);
  wheelR += constrain(wheelTgtR - wheelR, -step, step);
  wheelsWrite();
}
static void wheels(float l, float r) { wheelTgtL = constrain(l, -100.0f, 100.0f); wheelTgtR = constrain(r, -100.0f, 100.0f); }
static void drive(float fwd, float turn, uint32_t holdMs) {   // turn: 左が +
  wheels(fwd - turn, fwd + turn);
  driveUntil = (fwd || turn) ? millis() + holdMs : 0;
}
static void stopAll() { wheels(0, 0); driveUntil = 0; }
static void stopNow() { stopAll(); wheelL = wheelR = 0; rawUntil = 0; wheelsWrite(); }   // 非常停止: ゆっくりにしない

// ── 電池（INA226 のバス電圧、1.25mV/LSB）───────────────
static float battV = 0;
static void readBattery() {
  if (!inaOk) return;
  Wire1.beginTransmission(INA226_ADDR);
  Wire1.write(0x02);
  if (Wire1.endTransmission(false) != 0) return;
  if (Wire1.requestFrom((int)INA226_ADDR, 2) != 2) return;
  uint16_t v = (Wire1.read() << 8) | Wire1.read();
  battV = v * 0.00125f;
}

// ── ESP-NOW ──────────────────────────────────────
struct Msg { char message[2]; int32_t value[8]; };   // 36 バイト（2 バイト空き）
static uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
struct RxPkt { uint8_t mac[6]; uint8_t len; uint8_t data[64]; };
static QueueHandle_t rxQ;

static void ensurePeer(const uint8_t* mac) {
  if (esp_now_is_peer_exist(mac)) return;
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, mac, 6);
  esp_now_add_peer(&p);
}
static void onRecv(const uint8_t* mac, const uint8_t* data, int len) {   // Wi-Fi のタスク: 積むだけ（I2C は loop で）
  RxPkt p;
  memcpy(p.mac, mac, 6);
  p.len = (uint8_t)min(len, 64);
  memcpy(p.data, data, p.len);
  xQueueSend(rxQ, &p, 0);
}
static void sendMsg(const uint8_t* to, char c, const int32_t* v, int n) {
  Msg m = {};
  m.message[0] = '#'; m.message[1] = c;
  for (int i = 0; i < n && i < 8; i++) m.value[i] = v[i];
  esp_now_send(to, (const uint8_t*)&m, sizeof(m));
}

// ── 映像（ToF タンクと同じ。品質は 1 枚の大きさで自動）──────────
static volatile bool streaming = true;
static const uint32_t FPV_INTERVAL_MS = 250;
static const size_t FPV_CHUNK = 240, FPV_SIZE_LIMIT = 16384;
static size_t FPV_SIZE_HI = 14000, FPV_SIZE_LO = 9000;   // 1 コマの大きさの目標（シリアルの vsize で変えて測る）
static volatile bool vUni = true;                        // true: 話しかけてきた相手宛て、false: 全員宛て（シリアルの vmode u|b）
static volatile uint32_t vFrames = 0, vAbort = 0, vSendMs = 0, vPkts = 0, vOk = 0, vFail = 0;
static void onSent(const uint8_t*, esp_now_send_status_t st) { if (st == ESP_NOW_SEND_SUCCESS) vOk++; else vFail++; }
static int jpgQ = 40;
// 映像は最後に話しかけてきた相手（PAD・アダプタ）宛てに送る（2026-12-25）。全員宛ては受け取りの確認も送り直しも無く、
// 1 コマ ~48 個のうち 1 個落ちるとコマが捨てられた（AtomS3U で 35% しかそろわなかった）。宛先があれば ESP-NOW が送り直す
static uint8_t viewer[6];
static volatile bool hasViewer = false;
static void setViewer(const uint8_t* mac) {
  if (hasViewer && !memcmp(viewer, mac, 6)) return;
  ensurePeer(mac);
  hasViewer = false; memcpy(viewer, mac, 6); hasViewer = true;
}
static bool sendPkt(const uint8_t* p, size_t n) {
  uint32_t t0 = millis();
  for (;;) {
    esp_err_t e = esp_now_send(vUni ? viewer : BCAST, p, n);
    if (e == ESP_OK) vPkts++;
    if (e == ESP_OK) return true;
    if (e != ESP_ERR_ESPNOW_NO_MEM || millis() - t0 > 300) return false;   // 宛先ありは受け取りの確認を待つので 50ms では諦めすぎた
    vTaskDelay(1);
  }
}
static void sendFrame(camera_fb_t* fb) {
  uint8_t* jpg = nullptr;
  size_t len = 0;
  if (!frame2jpg(fb, jpgQ, &jpg, &len)) { if (jpg) free(jpg); return; }
  if (len > FPV_SIZE_HI) jpgQ = max(10, jpgQ - (len > FPV_SIZE_LIMIT ? 10 : 5));
  else if (len < FPV_SIZE_LO) jpgQ = min(40, jpgQ + 2);
  if (len > FPV_SIZE_LIMIT) { free(jpg); return; }
  uint8_t pkt[FPV_CHUNK + 2];
  uint32_t ts = millis();
  for (size_t off = 0; off < len; off += FPV_CHUNK) {
    size_t n = min(FPV_CHUNK, len - off);
    pkt[0] = off == 0 ? 0x01 : 0x00;
    pkt[1] = (uint8_t)n;
    memcpy(&pkt[2], jpg + off, n);
    if (!sendPkt(pkt, n + 2)) { free(jpg); vAbort++; return; }
  }
  pkt[0] = 0xFF; pkt[1] = 0;
  uint32_t L = len;
  memcpy(&pkt[2], &L, 4);
  sendPkt(pkt, 6);
  vFrames++; vSendMs += millis() - ts;
  free(jpg);
}
static void cameraTask(void*) {
  uint32_t last = 0;
  for (;;) {
    if (!streaming || (vUni && !hasViewer) || millis() - last < FPV_INTERVAL_MS) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
    last = millis();
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { vTaskDelay(pdMS_TO_TICKS(33)); continue; }
    sendFrame(fb);
    esp_camera_fb_return(fb);
  }
}
static bool cameraInit() {
  pinMode(CAM_PIN_POWER, OUTPUT);
  digitalWrite(CAM_PIN_POWER, LOW);
  delay(500);
  Wire.end();
  Wire1.end();
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = CAM_PIN_D0; c.pin_d1 = CAM_PIN_D1; c.pin_d2 = CAM_PIN_D2; c.pin_d3 = CAM_PIN_D3;
  c.pin_d4 = CAM_PIN_D4; c.pin_d5 = CAM_PIN_D5; c.pin_d6 = CAM_PIN_D6; c.pin_d7 = CAM_PIN_D7;
  c.pin_xclk = CAM_PIN_XCLK; c.pin_pclk = CAM_PIN_PCLK; c.pin_vsync = CAM_PIN_VSYNC; c.pin_href = CAM_PIN_HREF;
  c.pin_sccb_sda = CAM_PIN_SIOD; c.pin_sccb_scl = CAM_PIN_SIOC;
  c.pin_pwdn = -1; c.pin_reset = -1;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_RGB565;
  c.frame_size = FRAMESIZE_QVGA;
  c.fb_count = 1;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) { Serial.printf("# camera: init failed 0x%x\n", err); return false; }
  sensor_t* sn = esp_camera_sensor_get();
  if (sn) sn->set_vflip(sn, 1);                     // ToF タンクと同じ（向きが違えば実機で直す）
  return true;
}

// ── 受けたものを実行（loop から）──────────────────────────
static void handle(const RxPkt& p) {
  setViewer(p.mac);                               // 話しかけてきた相手 = 映像の宛先
  if (p.len >= (int)sizeof(Msg) && p.data[0] == '#') {
    Msg m;
    memcpy(&m, p.data, sizeof(m));
    const int32_t* v = m.value;
    switch (m.message[1]) {
      case '?': { ensurePeer(p.mac); int32_t z[8] = {}; sendMsg(p.mac, '!', z, 8); break; }
      case 'v': rawUntil = 0; drive(v[0], v[2], 500); break;
      case 's': case 'f': stopAll(); break;
      // #L（ジンバル）・#G・#C（タンクの調整）は無いので受け流す
    }
    return;
  }
  char s[24] = {};
  memcpy(s, p.data, min((int)p.len, 23));
  if (!strcmp(s, "stream")) streaming = true;
  else if (!strcmp(s, "stop")) streaming = false;
  else if (!strcmp(s, "b")) {
    char r[12];
    snprintf(r, sizeof(r), "V%.1f", battV);
    ensurePeer(p.mac);
    esp_now_send(p.mac, (const uint8_t*)r, strlen(r) + 1);
  }
}

// ── USB シリアル ────────────────────────────────────
//   止まる点の合わせ方: p <ch> <µs> で 1500 前後を 5µs ずつ動かし、止まった範囲の真ん中を center L|R に入れる
static void printInfo() {
  Serial.printf("# ch L S%d R S%d | center L %.0f R %.0f us | dir L %d R %d | span %.0f us\n",
                chL + 1, chR + 1, centerL, centerR, dirL, dirR, SPAN);
  Serial.printf("# wheel L %.0f%% (%.0f us) R %.0f%% (%.0f us) | batt %.2f V | motion %d ina %d cam %d | MAC %s\n",
                wheelL, usL, wheelR, usR, battV, motionOk, inaOk, camOk, WiFi.macAddress().c_str());
}
static void serialCmd() {
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch != '\n' && ch != '\r') { if (line.length() < 64) line += ch; continue; }
    line.trim();
    if (!line.length()) continue;
    char c1[8] = {}, side = 0;
    float a = 0, b = 0;
    int n = sscanf(line.c_str(), "%7s %f %f", c1, &a, &b);
    String cmd = c1;
    if (line.length() > cmd.length() + 1 && (cmd == "center" || cmd == "dir")) {
      side = toupper(line.charAt(cmd.length() + 1));
      sscanf(line.c_str() + cmd.length() + 2, "%f", &a);
    }
    if (cmd == "p" && n >= 3) { stopAll(); servoPulse((int)a, b); rawUntil = millis() + 10000; Serial.printf("# servo ch%d (S%d) %.0fus (10s)\n", (int)a, (int)a + 1, b); }
    else if (cmd == "center" && (side == 'L' || side == 'R')) { (side == 'L' ? centerL : centerR) = constrain(a, 1000.0f, 2000.0f); savePrefs(); printInfo(); }
    else if (cmd == "dir" && (side == 'L' || side == 'R')) { (side == 'L' ? dirL : dirR) = a < 0 ? -1 : 1; savePrefs(); printInfo(); }
    else if (cmd == "span" && n >= 2) { SPAN = constrain(a, 50.0f, 1000.0f); savePrefs(); printInfo(); }
    else if (cmd == "ch" && n >= 3) {               // ch <左 1..4> <右 1..4>（S の番号）
      int l = (int)a - 1, r = (int)b - 1;
      if (l >= 0 && l < 4 && r >= 0 && r < 4 && l != r) { servoPulse(chL, centerL); servoPulse(chR, centerR); chL = l; chR = r; savePrefs(); }
      printInfo();
    }
    else if (cmd == "m" && n >= 3) { rawUntil = 0; wheels(a, b); driveUntil = millis() + 1000; Serial.printf("# wheels L %.0f%% R %.0f%% (1s)\n", a, b); }
    else if (cmd == "reset") { chL = 1; chR = 3; centerL = centerR = 1500; dirL = 1; dirR = -1; SPAN = 500; savePrefs(); printInfo(); }
    else if (cmd == "vmode" && line.length() >= 7) { vUni = (line.charAt(6) == 'u'); Serial.printf("# video %s\n", vUni ? "unicast (last sender)" : "broadcast"); }
    else if (cmd == "vsize" && n >= 3) { FPV_SIZE_LO = (size_t)a; FPV_SIZE_HI = (size_t)b; Serial.printf("# video size target %u..%u bytes\n", (unsigned)FPV_SIZE_LO, (unsigned)FPV_SIZE_HI); }
    else if (cmd == "vstat") {   // 前の vstat からの数
      Serial.printf("# vstat %s target %u..%u q %d | frames %lu abort %lu avg send %lu ms | pkts %lu ok %lu fail %lu\n", vUni ? "uni" : "bcast", (unsigned)FPV_SIZE_LO, (unsigned)FPV_SIZE_HI, jpgQ,
                    (unsigned long)vFrames, (unsigned long)vAbort, (unsigned long)(vFrames ? vSendMs / vFrames : 0), (unsigned long)vPkts, (unsigned long)vOk, (unsigned long)vFail);
      vFrames = vAbort = vSendMs = vPkts = vOk = vFail = 0;
    }
    else if (cmd == "info") printInfo();
    else Serial.println("# cmd: p <ch0-3> <us> | center L|R <us> | dir L|R <1|-1> | span <us> | ch <L S1-4> <R S1-4> | m <L%> <R%> | reset | info");
    line = "";
  }
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);
  delay(1500);
  Serial.println("== Servo360 Rover ==");
  loadPrefs();

  camOk = cameraInit();
  Serial.printf("# camera %s\n", camOk ? "OK" : "FAIL");

  // AtomMotion（Wire1 G38/G39）。ToF タンクと同じ順番（カメラの後で I2C を作り直す）
  i2c_driver_delete(I2C_NUM_0);
  i2c_driver_delete(I2C_NUM_1);
  for (int i = 0; i < 6 && !motionOk; i++) {
    motionOk = AtomicMotion.begin(&Wire1, M5_ATOMIC_MOTION_I2C_ADDR, 38, 39, 100000);
    if (!motionOk) delay(500);
  }
  Serial.printf("# AtomMotion %s\n", motionOk ? "OK" : "FAIL");
  if (motionOk) {
    Wire1.beginTransmission(INA226_ADDR);
    inaOk = Wire1.endTransmission() == 0;
    Serial.printf("# INA226 %s\n", inaOk ? "OK" : "not found");
    stopNow();                                      // 止まる点を出しておく
  }

  rxQ = xQueueCreate(16, sizeof(RxPkt));
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() == ESP_OK) {
    esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_24M);
    esp_now_register_recv_cb(onRecv);
    esp_now_register_send_cb(onSent);
    ensurePeer(BCAST);
  } else Serial.println("# esp_now_init failed");
  printInfo();

  if (camOk) xTaskCreatePinnedToCore(cameraTask, "cam", 8192, nullptr, 1, nullptr, 0);
}

void loop() {
  static uint32_t lastMs = millis(), telMs = 0, statMs = 0, battMs = 0, rateMs = 0;
  uint32_t now = millis();
  M5.update();
  RxPkt p;
  while (xQueueReceive(rxQ, &p, 0) == pdTRUE) handle(p);
  serialCmd();

  if (driveUntil && (int32_t)(now - driveUntil) >= 0) stopAll();   // 指令が途切れたら止まる
  if (M5.BtnA.wasPressed()) { stopNow(); Serial.println("# E-STOP"); }

  if (now - lastMs >= 20) {
    if (!rawUntil || (int32_t)(now - rawUntil) >= 0) { if (rawUntil) { rawUntil = 0; wheelL = wheelR = 0; } wheelsUpdate(now - lastMs); }
    lastMs = now;
  }
  if (now - battMs >= 500) { battMs = now; readBattery(); }
  if (now - telMs >= 100) {
    telMs = now;
    int32_t v[4] = {-1, 0, 0, (int32_t)lroundf(battV * 100)};
    sendMsg(BCAST, 'd', v, 4);
  }
  if (now - statMs >= 1000) {
    statMs = now;
    int32_t v[4] = {0, 0, 0, (int32_t)lroundf(battV * 100)};
    sendMsg(BCAST, 'i', v, 4);
  }
  if (now - rateMs >= 5000) { rateMs = now; esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_24M); }
  delay(1);
}
