/*
  智能宠物喂食机 · Wokwi 仿真版（自包含，无需任何第三方库）
  ------------------------------------------------------------
  主控: ESP32 DevKit
  功能:
    1. 步进电机分粮轮出粮（4 线直驱，仿真里的步进电机会转动）
    2. 电位器 RV1 模拟粮仓余量传感器（0~30cm）
    3. 电位器 RV2 模拟食碗检测（缺失 / 空碗 / 有粮）
    4. OLED(SSD1306, I2C 0x3C) 显示时钟、余量、碗状态、今日份数、网络
    5. 蜂鸣器提示音 / 双色 LED 指示
    6. 按键手动投喂
    7. 定时投喂（软时钟，开机 10 秒后触发 07:30 那一档，便于演示）
    8. WiFi + Web 控制台（http://<设备IP>/）
    9. ntfy.sh 桥接手机实时看板（发状态/事件，收命令）

  引脚:
    步进 IN1..IN4 : 27, 13, 14, 26
    RV1 粮仓      : 34     RV2 食碗 : 39
    蜂鸣器        : 2      按键     : 4 (按下为高)
    LED 正常/告警 : 5, 18
    OLED SDA/SCL  : 21, 22
  ------------------------------------------------------------
*/

#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Wire.h>

// ================= 引脚 =================
#define PIN_IN1        27
#define PIN_IN2        13
#define PIN_IN3        14
#define PIN_IN4        26
#define PIN_POT_FOOD   34
#define PIN_POT_BOWL   39
#define PIN_BUZZER      2
#define PIN_BUTTON      4
#define PIN_LED_OK      5
#define PIN_LED_WARN   18

#define OLED_ADDR      0x3C

// ================= WiFi =================
const char* WIFI_SSID = "Wokwi-GUEST";
const char* WIFI_PASS = "";

// ============ 手机看板主题(可改) ============
// 改这里时，把 手机实时看板.html 里的主题前缀改成一样的
const char* TOPIC_PREFIX = "feeder-wokwi-pet001";

WebServer server(80);

// ================= 软时钟 =================
// 仿真没有 DS3231，用 millis 模拟；起点 07:29:50，约 10 秒后触发 07:30 定时投喂
unsigned long clockBaseMs = 0;
long clockBaseSec = 7L * 3600 + 29L * 60 + 50;
int nowH = 7, nowM = 29, nowS = 50;

// ================= 参数 =================
const int STEPS_PER_POCKET = 341;   // 分粮轮转一格
const int FOOD_LOW_CM      = 8;     // 余量告警阈值

// ================= 状态 =================
int  foodLevelCm  = 24;
bool bowlPresent  = true;
bool hasFoodInBowl = true;
int  portionsToday = 0;
bool feeding      = false;

// ================= 定时计划 =================
const int SCHED_COUNT = 3;
const int schedH[SCHED_COUNT] = {7, 12, 18};
const int schedM[SCHED_COUNT] = {30, 0, 30};
const int schedP[SCHED_COUNT] = {2, 1, 2};
long lastFiredKey = -1;

// ================= 运行变量 =================
unsigned long lastBtnMs   = 0;
unsigned long lastPubMs   = 0;
unsigned long lastPollMs  = 0;
unsigned long lastOledMs  = 0;
bool   firstPoll    = true;
String lastCmdId    = "";
int    lastHttpCode = 0;
bool   netOk        = false;

// ================= 声明 =================
void oledInit();
void oledClear();
void oledText(int page, const char* s);
void oledRefresh();
void publishStatus();
void publishEvent(const char* type, const char* detail);
void pollCommands();
void handleCmd(const String& cmd);
const char* feedStatusLine();
bool feedPortion(int n);
void stepMotor(long steps, int dir, int stepUs);
String timeStr();

// ================= 5x7 字库 =================
struct Glyph { char c; uint8_t col[5]; };
static const Glyph FONT[] = {
  {' ', {0x00,0x00,0x00,0x00,0x00}},
  {'!', {0x00,0x00,0x5F,0x00,0x00}},
  {'%', {0x23,0x13,0x08,0x64,0x62}},
  {'-', {0x08,0x08,0x08,0x08,0x08}},
  {'.', {0x00,0x60,0x60,0x00,0x00}},
  {':', {0x00,0x36,0x36,0x00,0x00}},
  {'0', {0x3E,0x51,0x49,0x45,0x3E}},
  {'1', {0x00,0x42,0x7F,0x40,0x00}},
  {'2', {0x42,0x61,0x51,0x49,0x46}},
  {'3', {0x21,0x41,0x45,0x4B,0x31}},
  {'4', {0x18,0x14,0x12,0x7F,0x10}},
  {'5', {0x27,0x45,0x45,0x45,0x39}},
  {'6', {0x3C,0x4A,0x49,0x49,0x30}},
  {'7', {0x01,0x71,0x09,0x05,0x03}},
  {'8', {0x36,0x49,0x49,0x49,0x36}},
  {'9', {0x06,0x49,0x49,0x29,0x1E}},
  {'A', {0x7E,0x11,0x11,0x11,0x7E}},
  {'B', {0x7F,0x49,0x49,0x49,0x36}},
  {'C', {0x3E,0x41,0x41,0x41,0x22}},
  {'D', {0x7F,0x41,0x41,0x22,0x1C}},
  {'E', {0x7F,0x49,0x49,0x49,0x41}},
  {'F', {0x7F,0x09,0x09,0x09,0x01}},
  {'G', {0x3E,0x41,0x49,0x49,0x7A}},
  {'H', {0x7F,0x08,0x08,0x08,0x7F}},
  {'I', {0x00,0x41,0x7F,0x41,0x00}},
  {'J', {0x20,0x40,0x41,0x3F,0x01}},
  {'K', {0x7F,0x08,0x14,0x22,0x41}},
  {'L', {0x7F,0x40,0x40,0x40,0x40}},
  {'M', {0x7F,0x02,0x0C,0x02,0x7F}},
  {'N', {0x7F,0x04,0x08,0x10,0x7F}},
  {'O', {0x3E,0x41,0x41,0x41,0x3E}},
  {'P', {0x7F,0x09,0x09,0x09,0x06}},
  {'Q', {0x3E,0x41,0x51,0x21,0x5E}},
  {'R', {0x7F,0x09,0x19,0x29,0x46}},
  {'S', {0x46,0x49,0x49,0x49,0x31}},
  {'T', {0x01,0x01,0x7F,0x01,0x01}},
  {'U', {0x3F,0x40,0x40,0x40,0x3F}},
  {'V', {0x1F,0x20,0x40,0x20,0x1F}},
  {'W', {0x3F,0x40,0x38,0x40,0x3F}},
  {'X', {0x63,0x14,0x08,0x14,0x63}},
  {'Y', {0x07,0x08,0x70,0x08,0x07}},
  {'Z', {0x61,0x51,0x49,0x45,0x43}},
};

// ================= OLED 驱动 =================
static void oledCmd(uint8_t c) {
  Wire.beginTransmission(OLED_ADDR);
  Wire.write(0x00);
  Wire.write(c);
  Wire.endTransmission();
}

void oledInit() {
  oledCmd(0xAE);
  oledCmd(0xD5); oledCmd(0x80);
  oledCmd(0xA8); oledCmd(0x3F);
  oledCmd(0xD3); oledCmd(0x00);
  oledCmd(0x40);
  oledCmd(0x8D); oledCmd(0x14);
  oledCmd(0x20); oledCmd(0x00);
  oledCmd(0xA1);
  oledCmd(0xC8);
  oledCmd(0xDA); oledCmd(0x12);
  oledCmd(0x81); oledCmd(0xCF);
  oledCmd(0xD9); oledCmd(0xF1);
  oledCmd(0xDB); oledCmd(0x40);
  oledCmd(0xA4);
  oledCmd(0xA6);
  oledCmd(0x2E);
  oledCmd(0xAF);
  oledClear();
}

void oledClear() {
  for (uint8_t p = 0; p < 8; p++) {
    oledCmd(0xB0 | p);
    oledCmd(0x00);
    oledCmd(0x10);
    for (int k = 0; k < 2; k++) {
      Wire.beginTransmission(OLED_ADDR);
      Wire.write(0x40);
      for (int i = 0; i < 64; i++) Wire.write(0x00);
      Wire.endTransmission();
    }
  }
}

void oledText(int page, const char* s) {
  char line[22];
  int n = strlen(s);
  if (n > 21) n = 21;
  memcpy(line, s, n);
  for (int i = n; i < 21; i++) line[i] = ' ';
  line[21] = 0;

  oledCmd(0xB0 | page);
  oledCmd(0x00);
  oledCmd(0x10);

  for (int idx = 0; idx < 21; idx++) {
    uint8_t buf[6] = {0, 0, 0, 0, 0, 0};
    for (unsigned i = 0; i < sizeof(FONT) / sizeof(FONT[0]); i++) {
      if (FONT[i].c == line[idx]) {
        for (int k = 0; k < 5; k++) buf[k] = FONT[i].col[k];
        break;
      }
    }
    Wire.beginTransmission(OLED_ADDR);
    Wire.write(0x40);
    Wire.write(buf, 6);
    Wire.endTransmission();
  }
}

String timeStr() {
  char b[10];
  snprintf(b, sizeof(b), "%02d:%02d:%02d", nowH, nowM, nowS);
  return String(b);
}

void oledRefresh() {
  char l[26];

  snprintf(l, sizeof(l), "TIME %02d:%02d:%02d", nowH, nowM, nowS);
  oledText(0, l);

  snprintf(l, sizeof(l), "FOOD %2dCM %s", foodLevelCm, foodLevelCm >= FOOD_LOW_CM ? "OK" : "LOW");
  oledText(1, l);

  const char* b = !bowlPresent ? "NONE" : (hasFoodInBowl ? "FULL" : "EMPTY");
  snprintf(l, sizeof(l), "BOWL %s", b);
  oledText(2, l);

  snprintf(l, sizeof(l), "TODAY %d PORTION", portionsToday);
  oledText(3, l);

  snprintf(l, sizeof(l), "NET %s %d", netOk ? "OK" : "NO", lastHttpCode);
  oledText(4, l);

  snprintf(l, sizeof(l), "IP %s", WiFi.localIP().toString().c_str());
  oledText(5, l);

  // 下一档定时
  int best = 24 * 60 + 1, idx = -1;
  for (int i = 0; i < SCHED_COUNT; i++) {
    int m = schedH[i] * 60 + schedM[i];
    if (m > nowH * 60 + nowM && m < best) { best = m; idx = i; }
  }
  if (idx >= 0) snprintf(l, sizeof(l), "NEXT %02d:%02d %dP", schedH[idx], schedM[idx], schedP[idx]);
  else          snprintf(l, sizeof(l), "NEXT TOMORROW");
  oledText(6, l);

  oledText(7, feedStatusLine());
}

const char* feedStatusLine() {
  if (feeding) return "FEEDING...";
  if (!bowlPresent) return "NO BOWL! CHECK";
  if (foodLevelCm < FOOD_LOW_CM) return "LOW FOOD, REFILL";
  return "PRESS BUTTON FEED";
}

// ================= 步进电机 =================
static int coilPhase = 0;

static void coilWrite(int p) {
  digitalWrite(PIN_IN1, (p == 0 || p == 3) ? HIGH : LOW);
  digitalWrite(PIN_IN2, (p == 0 || p == 1) ? HIGH : LOW);
  digitalWrite(PIN_IN3, (p == 1 || p == 2) ? HIGH : LOW);
  digitalWrite(PIN_IN4, (p == 2 || p == 3) ? HIGH : LOW);
}

void stepMotor(long steps, int dir, int stepUs) {
  for (long i = 0; i < steps; i++) {
    coilPhase = (coilPhase + (dir >= 0 ? 1 : 3)) & 3;
    coilWrite(coilPhase);
    delayMicroseconds(stepUs);
  }
  coilWrite(-1);  // 全部断电
}

// ================= 提示音 =================
static void beepOk()   { tone(PIN_BUZZER, 1800, 90); }
static void beepErr()  { tone(PIN_BUZZER, 500, 300); delay(120); tone(PIN_BUZZER, 500, 300); }
static void beepDone() { tone(PIN_BUZZER, 2400, 80); delay(120); tone(PIN_BUZZER, 2800, 120); }

// ================= 传感器 =================
void readSensors() {
  int v = analogRead(PIN_POT_FOOD);          // 0..4095 -> 0..30cm
  foodLevelCm = map(v, 0, 4095, 0, 30);
  int b = analogRead(PIN_POT_BOWL);
  if (b < 700)        { bowlPresent = false; hasFoodInBowl = false; }
  else if (b < 2200)  { bowlPresent = true;  hasFoodInBowl = false; }
  else                { bowlPresent = true;  hasFoodInBowl = true;  }
  digitalWrite(PIN_LED_WARN, (foodLevelCm < FOOD_LOW_CM || !bowlPresent) ? HIGH : LOW);
}

// ================= 时钟 =================
void updateClock() {
  long t = clockBaseSec + (long)((millis() - clockBaseMs) / 1000UL);
  t %= 86400;
  nowH = t / 3600;
  nowM = (t % 3600) / 60;
  nowS = t % 60;
}

// ================= 投喂 =================
bool feedPortion(int n) {
  if (feeding) return false;
  if (!bowlPresent) { beepErr(); publishEvent("error", "食碗缺失，无法投喂"); return false; }

  feeding = true;
  digitalWrite(PIN_LED_OK, HIGH);
  beepOk();
  oledRefresh();

  for (int i = 0; i < n; i++) {
    stepMotor(STEPS_PER_POCKET, 1, 1500);
    delay(120);
  }

  portionsToday += n;
  digitalWrite(PIN_LED_OK, LOW);
  feeding = false;
  beepDone();
  readSensors();
  oledRefresh();

  char buf[40];
  snprintf(buf, sizeof(buf), "投喂 %d 份完成", n);
  publishEvent("feed", buf);
  return true;
}

// ================= ntfy: 发状态 =================
void publishStatus() {
  if (WiFi.status() != WL_CONNECTED) { netOk = false; return; }

  HTTPClient http;
  http.setConnectTimeout(1500);
  http.setTimeout(1500);

  String url = String("http://ntfy.sh/") + TOPIC_PREFIX + "-status";
  if (!http.begin(url)) return;
  http.addHeader("Content-Type", "text/plain");
  http.addHeader("Title", "FeederStatus");

  String p = "{";
  p += "\"time\":\"" + timeStr() + "\"";
  p += ",\"foodLevel\":" + String(foodLevelCm);
  p += ",\"foodOk\":" + String(foodLevelCm >= FOOD_LOW_CM ? "true" : "false");
  p += ",\"bowlPresent\":" + String(bowlPresent ? "true" : "false");
  p += ",\"hasFoodInBowl\":" + String(hasFoodInBowl ? "true" : "false");
  p += ",\"portionsToday\":" + String(portionsToday);
  p += ",\"feeding\":" + String(feeding ? "true" : "false");
  p += ",\"uptime\":" + String(millis() / 1000);
  p += ",\"ip\":\"" + WiFi.localIP().toString() + "\"";
  p += "}";

  int code = http.POST((uint8_t*)p.c_str(), p.length());
  http.end();
  lastHttpCode = code;
  netOk = (code >= 200 && code < 300);
}

// ================= ntfy: 发事件 =================
void publishEvent(const char* type, const char* detail) {
  if (WiFi.status() != WL_CONNECTED) return;

  HTTPClient http;
  http.setConnectTimeout(1500);
  http.setTimeout(1500);

  String url = String("http://ntfy.sh/") + TOPIC_PREFIX + "-event";
  if (!http.begin(url)) return;
  http.addHeader("Content-Type", "text/plain");
  http.addHeader("Title", "FeederEvent");

  String p = "{";
  p += "\"type\":\"" + String(type) + "\"";
  p += ",\"detail\":\"" + String(detail) + "\"";
  p += ",\"ts\":" + String(millis() / 1000);
  p += "}";

  http.POST((uint8_t*)p.c_str(), p.length());
  http.end();
}

// ================= ntfy: 收命令 =================
String jsonStr(const String& line, const char* key) {
  String pat = String("\"") + key + "\":\"";
  int i = line.indexOf(pat);
  if (i < 0) return "";
  i += pat.length();
  int j = line.indexOf('"', i);
  if (j < 0) return "";
  return line.substring(i, j);
}

void pollCommands() {
  if (WiFi.status() != WL_CONNECTED) return;

  HTTPClient http;
  http.setConnectTimeout(1200);
  http.setTimeout(1200);

  String url = String("http://ntfy.sh/") + TOPIC_PREFIX + "-cmd/json?poll=1&since=20s";
  if (!http.begin(url)) return;
  int code = http.GET();
  if (code != 200) { http.end(); return; }

  String body = http.getString();
  http.end();

  int pos = 0;
  while (pos < (int)body.length()) {
    int nl = body.indexOf('\n', pos);
    if (nl < 0) nl = body.length();
    String line = body.substring(pos, nl);
    pos = nl + 1;

    if (line.indexOf("\"message\"") < 0) continue;

    String id  = jsonStr(line, "id");
    String msg = jsonStr(line, "message");
    if (msg.length() == 0) continue;

    if (firstPoll) {           // 首轮只记录，不执行历史命令
      lastCmdId = id;
      firstPoll = false;
      continue;
    }
    if (id == lastCmdId) continue;
    lastCmdId = id;
    handleCmd(msg);
  }
}

void handleCmd(const String& cmd) {
  Serial.print("[看板] 命令: ");
  Serial.println(cmd);
  if (cmd == "feed1")      { feedPortion(1); publishStatus(); }
  else if (cmd == "feed2") { feedPortion(2); publishStatus(); }
  else if (cmd == "refresh") { oledRefresh(); publishStatus(); }
  else if (cmd == "beep")  { beepOk(); publishEvent("info", "蜂鸣器测试"); }
}

// ================= 按键 =================
// HTTP 请求会阻塞主循环上百毫秒，用中断锁存，避免漏按
volatile bool btnIrq = false;
void IRAM_ATTR onBtnPress() { btnIrq = true; }

void handleButton() {
  if (!btnIrq) return;
  btnIrq = false;
  if (millis() - lastBtnMs > 500) {
    lastBtnMs = millis();
    Serial.println("[按键] 手动投喂 1 份");
    if (feedPortion(1)) publishEvent("feed", "按键投喂 1 份");
  }
}

// ================= 定时 =================
void checkSchedule() {
  bool inSlot = false;
  for (int i = 0; i < SCHED_COUNT; i++) {
    if (nowH == schedH[i] && nowM == schedM[i]) {
      inSlot = true;
      if ((long)i == lastFiredKey) continue;   // 本分钟已投喂过
      lastFiredKey = (long)i;
      Serial.printf("[定时] %02d:%02d 投喂 %d 份\n", schedH[i], schedM[i], schedP[i]);
      char d[40];
      snprintf(d, sizeof(d), "定时投喂 %d 份", schedP[i]);
      feedPortion(schedP[i]);
      publishEvent("schedule", d);
    }
  }
  if (!inSlot) lastFiredKey = -1;   // 离开该分钟，次日可再次触发
}

// ================= Web =================
void handleRoot() {
  String s = "<html><head><meta charset='utf-8'>";
  s += "<meta http-equiv='refresh' content='3'>";
  s += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  s += "<style>body{font-family:sans-serif;background:#111;color:#eee;padding:18px}";
  s += "a{color:#4ade80;font-size:18px;margin-right:12px}</style></head><body>";
  s += "<h2>Feeder Console</h2>";
  s += "<p>Time: " + timeStr() + "</p>";
  s += "<p>Food: " + String(foodLevelCm) + " cm</p>";
  s += "<p>Bowl: " + String(bowlPresent ? (hasFoodInBowl ? "FULL" : "EMPTY") : "NONE") + "</p>";
  s += "<p>Today: " + String(portionsToday) + " portion</p>";
  s += "<p><a href='/api/feed?n=1'>FEED 1</a><a href='/api/feed?n=2'>FEED 2</a><a href='/'>REFRESH</a></p>";
  s += "</body></html>";
  server.send(200, "text/html", s);
}

void handleApiStatus() {
  String p = "{\"foodLevel\":" + String(foodLevelCm);
  p += ",\"bowlPresent\":" + String(bowlPresent ? "true" : "false");
  p += ",\"hasFoodInBowl\":" + String(hasFoodInBowl ? "true" : "false");
  p += ",\"portionsToday\":" + String(portionsToday) + "}";
  server.send(200, "application/json", p);
}

void handleApiFeed() {
  int n = server.arg("n").toInt();
  if (n < 1) n = 1;
  if (n > 5) n = 5;
  bool ok = feedPortion(n);
  server.send(200, "application/json", ok ? "{\"ok\":true}" : "{\"ok\":false}");
}

// ================= setup =================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Wokwi 智能喂食机 仿真启动 ===");

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_OK, OUTPUT);
  pinMode(PIN_LED_WARN, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLDOWN);

  Wire.begin(21, 22);
  Wire.setClock(400000);
  oledInit();
  oledText(0, "BOOTING...");

  attachInterrupt(digitalPinToInterrupt(PIN_BUTTON), onBtnPress, RISING);
  clockBaseMs = millis();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("WiFi 连接中");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(300);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[OK] IP = %s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("\n[WARN] WiFi 未连接，离线运行");
  }

  server.on("/", handleRoot);
  server.on("/api/status", handleApiStatus);
  server.on("/api/feed", handleApiFeed);
  server.begin();
  Serial.println("[OK] Web 服务已启动");

  readSensors();
  updateClock();
  oledRefresh();
  beepOk();

  publishStatus();
  Serial.printf("[NET] 首次上报 HTTP=%d\n", lastHttpCode);
  Serial.println("[OK] 启动完成");
}

// ================= loop =================
void loop() {
  updateClock();
  readSensors();
  handleButton();
  checkSchedule();
  server.handleClient();

  if (millis() - lastOledMs > 300) {
    lastOledMs = millis();
    oledRefresh();
  }

  if (millis() - lastPubMs > 3000) {
    lastPubMs = millis();
    publishStatus();
  }

  if (millis() - lastPollMs > 2500) {
    lastPollMs = millis();
    pollCommands();
  }
}
