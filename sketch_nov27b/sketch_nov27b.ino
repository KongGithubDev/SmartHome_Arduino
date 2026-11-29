/*
  Smart House - ESP-12E (NodeMCU 1.0) + บอร์ดฐาน HW-389
  1) เปิดประตูรั้วอัตโนมัติเมื่อมีรถมา        (HC-SR04 #1 ที่ประตูรั้ว หันออกถนน)
  2) ระบบจัดการน้ำท่วม                     (HC-SR04 #2 ติดด้านบน ยิงลงผิวน้ำ)
     2.1 น้ำถึงระดับ 1 -> ลดที่กั้นน้ำตรงประตูรั้ว + เปิดปั๊ม
     2.2 ยังสูงถึงระดับ 2 -> ยกตัวบ้านขึ้น
  3) หน้าเว็บดูสถานะ/ควบคุม ผ่าน WiFi

  ---------------- การต่อสาย ----------------
  HC-SR04 #1 (รถ)   TRIG -> D1   ECHO -> D2   (ต่อตรง - ยอมรับความเสี่ยง 5V)
  HC-SR04 #2 (น้ำ)  TRIG -> D5   ECHO -> D6   (ต่อตรง - ยอมรับความเสี่ยง 5V)
  เซอร์โวประตูรั้ว            -> D7
  เซอร์โวที่กั้นน้ำ (ที่ประตูรั้ว) -> D8
  เซอร์โวยกบ้าน MG90S x4:
     มุมซ้าย 2 ตัว (หน้า+หลัง)  -> D4  (ต่อสายสัญญาณรวมกัน)
     มุมขวา 2 ตัว (หน้า+หลัง)   -> D3  (ต่อสายสัญญาณรวมกัน)
     ** ไฟ 5V 3A แยก ต่อ GND ร่วมกับบอร์ด **
  รีเลย์ปั๊มน้ำ                -> D0

  ---------------- การเข้าเว็บ ----------------
  ต่อ WiFi ชื่อ "SmartHouse" รหัส "12345678" แล้วเปิด http://192.168.4.1
  ถ้าใส่ WIFI_SSID/WIFI_PASS ของเราเตอร์ บอร์ดจะต่อเน็ตบ้านด้วย (ดู IP ใน Serial Monitor)
*/

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <DNSServer.h>
#include <Servo.h>

// ---------- WiFi ----------
const char* AP_SSID   = "SmartHouse";
const char* AP_PASS   = "12345678";      // อย่างน้อย 8 ตัวอักษร
const char* WIFI_SSID = "";              // WiFi บ้าน (เว้นว่าง = ไม่ใช้)
const char* WIFI_PASS = "";

// ---------- ขา ----------
const uint8_t PIN_CAR_TRIG    = D1;
const uint8_t PIN_CAR_ECHO    = D2;
const uint8_t PIN_WATER_TRIG  = D5;
const uint8_t PIN_WATER_ECHO  = D6;
const uint8_t PIN_GATE_SERVO  = D7;
const uint8_t PIN_BARRIER_SRV = D8;
const uint8_t PIN_LIFT_LEFT   = D4;      // MG90S มุมซ้าย 2 ตัว
const uint8_t PIN_LIFT_RIGHT  = D3;      // MG90S มุมขวา 2 ตัว
const uint8_t PIN_PUMP_RELAY  = D0;

// ---------- ตั้งค่าประตูรั้ว ----------
const float    CAR_DISTANCE_CM = 8.0;
const uint32_t CAR_CONFIRM_MS  = 1000;
const uint32_t GATE_CLOSE_MS   = 5000;

// ---------- ตั้งค่าระดับน้ำ (ซม. จากพื้นตู้) ----------
float          SENSOR_HEIGHT_CM = 0;     // 0 = วัดเองตอนเปิดเครื่อง (ตู้ต้องแห้ง)
const float    LEVEL1_CM        = 2.0;
const float    LEVEL2_CM        = 4.0;
const float    HYSTERESIS_CM    = 0.5;
const uint32_t WATER_CONFIRM_MS = 2000;
const uint32_t FLOOD_CLEAR_MS   = 30000;

const bool PUMP_ACTIVE_LOW = true;

const int GATE_CLOSED = 0,  GATE_OPEN = 90;
const int BARRIER_UP  = 0,  BARRIER_DOWN = 90;   // ใช้เมื่อเป็นเซอร์โวปกติ 180°
// เซอร์โวที่กั้นน้ำเป็นรุ่นหมุนรอบตัว 360° -> สั่งด้วย "หมุนกี่ ms" แทนมุม
const bool BARRIER_360   = false;        // เปลี่ยนเป็น SG90 180° แล้ว
int  barrierStopUs  = 1500;   // พัลส์ที่ทำให้หยุดนิ่ง (ปรับได้: พิมพ์ bstop=1480)
int  barrierSpeedUs = 300;    // ความเร็ว (ห่างจากจุดหยุด)          (bspeed=200)
int  barrierMoveMs  = 400;    // หมุนนานเท่าไรถึงจะลง/ขึ้นพอดี       (bms=500)
bool barrierDownDir = true;   // หมุนผิดทาง -> พิมพ์ bdir
const int HOUSE_DOWN  = 0,  HOUSE_UP = 90;
// เซอร์โวฝั่งขวาติดกลับด้าน (หันเข้าหาฝั่งซ้ายแบบกระจก) -> true
const bool     LIFT_RIGHT_REVERSED = true;
const uint32_t LIFT_STEP_MS        = 15; // ยกช้าๆ ทีละ 1 องศา บ้านไม่กระตุก/ไฟไม่ตก

// ---------- สถานะ ----------
enum FloodState { NORMAL, FLOOD_L1, FLOOD_L2 };
FloodState floodState = NORMAL;
const char* stateName[] = { "NORMAL", "FLOOD_L1", "FLOOD_L2" };

Servo gateServo, barrierServo, liftLeft, liftRight;
int liftAngle = HOUSE_DOWN, liftTarget = HOUSE_DOWN;
ESP8266WebServer server(80);
DNSServer dns;                           // captive portal: มือถือเด้งหน้าเว็บเอง

bool autoMode = true;                    // false = ควบคุมเองจากเว็บ
bool installMode = false;                // true = โหมดติดตั้ง ล็อกเซอร์โวไว้ที่ตำแหน่งฐาน
bool gateOpen = false, barrierDown = false, pumpOn = false, houseUp = false;

uint32_t carSeenSince = 0, carLastSeen = 0;
uint32_t l1Since = 0, l2Since = 0, clearSince = 0;
float lastCarCm = -1;
float waterLevelCm = 0;
float lastWaterRawCm = -1;               // ระยะดิบจากเซนเซอร์น้ำ (ไว้ดูในหน้าทดสอบ)
bool  waterSensorOk = false;

// โหมดจำลองระดับน้ำ (หน้าทดสอบ) - ทดสอบระบบน้ำท่วมได้โดยไม่ต้องเทน้ำ
bool  simOn = false;
float simLevelCm = 0;
const uint32_t SIM_CLEAR_MS = 5000;      // ตอนจำลอง รอน้ำลดแค่ 5 วินาที
uint32_t pumpOffAt = 0;                  // ทดสอบปั๊มแบบหยุดเอง

bool waterDebug = false;                 // พิมพ์ wdbg เพื่อดูค่าดิบเซนเซอร์น้ำทุกครั้ง

// เซอร์โว/รีเลย์ขยับแล้วเกิดสัญญาณรบกวนเข้าขา Echo -> ช่วงนั้นไม่อ่าน HC-SR04
uint32_t quietUntil = 0;
void noteMotion(uint32_t ms) {
  uint32_t t = millis() + ms;
  if ((int32_t)(t - quietUntil) > 0) quietUntil = t;
}
bool sensorsQuiet(uint32_t now) { return (int32_t)(now - quietUntil) >= 0; }
uint32_t lastGoodWaterMs = 0;
const uint32_t WATER_LOST_MS = 3000;     // ไม่มีค่าที่เชื่อได้นานเท่านี้ = เซนเซอร์หาย หยุดตัดสินใจ

float curLevel() { return simOn ? simLevelCm : waterLevelCm; }

// ---------- สั่งอุปกรณ์ ----------
void setGate(bool open)    { if (open != gateOpen) noteMotion(700); gateOpen = open; gateServo.write(open ? GATE_OPEN : GATE_CLOSED); }
uint32_t barrierStopAt = 0;
void setBarrier(bool down) {
  if (down != barrierDown) noteMotion(700);
  if (!BARRIER_360) { barrierDown = down; barrierServo.write(down ? BARRIER_DOWN : BARRIER_UP); return; }
  if (down == barrierDown) return;       // อยู่ตำแหน่งนั้นแล้ว ไม่ต้องหมุนซ้ำ
  barrierDown = down;
  bool fwd = (down == barrierDownDir);
  barrierServo.writeMicroseconds(barrierStopUs + (fwd ? barrierSpeedUs : -barrierSpeedUs));
  barrierStopAt = millis() + barrierMoveMs;
}
void updateBarrier(uint32_t now) {
  if (barrierStopAt && (int32_t)(now - barrierStopAt) >= 0) {
    barrierServo.writeMicroseconds(barrierStopUs);
    barrierStopAt = 0;
  }
}
void setHouse(bool up)     { houseUp = up;       liftTarget = up ? HOUSE_UP : HOUSE_DOWN; }

void writeLift(int a) {
  liftLeft.write(a);
  liftRight.write(LIFT_RIGHT_REVERSED ? 180 - a : a);
}

// ขยับเซอร์โวยกบ้านทั้ง 4 ตัวพร้อมกันทีละ 1 องศา
void updateLift(uint32_t now) {
  static uint32_t lastStep = 0;
  if (liftAngle == liftTarget || now - lastStep < LIFT_STEP_MS) return;
  lastStep = now;
  noteMotion(500);                       // ระหว่างยกบ้านไม่อ่านเซนเซอร์
  liftAngle += (liftTarget > liftAngle) ? 1 : -1;
  writeLift(liftAngle);
}
// รีเลย์ใช้ไฟ 5V แต่ ESP ส่ง HIGH ได้แค่ 3.3V -> ปิดไม่สนิท (ไฟเขียวติดอ่อนๆ)
// แก้: ปิด = INPUT (ปล่อยขาลอย รีเลย์ดึงตัวเองขึ้น 5V), เปิด = OUTPUT LOW
void setPump(bool on) {
  if (on != pumpOn) noteMotion(400);
  pumpOn = on;
  if (PUMP_ACTIVE_LOW) {
    if (on) { pinMode(PIN_PUMP_RELAY, OUTPUT); digitalWrite(PIN_PUMP_RELAY, LOW); }
    else    { pinMode(PIN_PUMP_RELAY, INPUT); }
  } else {
    pinMode(PIN_PUMP_RELAY, OUTPUT);
    digitalWrite(PIN_PUMP_RELAY, on ? HIGH : LOW);
  }
}

// ---------- HC-SR04 ----------
float readDistanceCm(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long us = pulseIn(echo, HIGH, 15000);   // ~2.5 m พอสำหรับโมเดล และไม่บล็อกเว็บนาน
  if (us == 0) return -1;
  return us / 58.0;
}

float median5(const float a[5]) {
  float b[5];
  memcpy(b, a, sizeof(b));
  for (int i = 1; i < 5; i++)
    for (int j = i; j > 0 && b[j] < b[j - 1]; j--) { float t = b[j]; b[j] = b[j - 1]; b[j - 1] = t; }
  return b[2];
}

void sampleWater() {
  static float buf[5];
  static uint8_t n = 0, idx = 0;
  float d = readDistanceCm(PIN_WATER_TRIG, PIN_WATER_ECHO);
  lastWaterRawCm = d;
  if (waterDebug) Serial.printf("[WRAW] %lu %.1f\n", millis(), d);
  uint32_t now = millis();
  if (waterSensorOk && now - lastGoodWaterMs > WATER_LOST_MS) {
    waterSensorOk = false;               // เงียบนานเกิน -> ไม่เชื่อค่าเก่า
    n = 0;
    Serial.println("[WATER] sensor lost - flood logic paused");
  }
  // ค่าที่เป็นไปไม่ได้: ไกลกว่าพื้นตู้ หรือใกล้เกินที่ HC-SR04 วัดได้
  if (d < 2 || d > SENSOR_HEIGHT_CM + 2) return;
  buf[idx] = d; idx = (idx + 1) % 5;
  if (n < 5) { n++; if (n < 5) return; }

  float s[5];
  memcpy(s, buf, sizeof(s));
  for (int i = 1; i < 5; i++)
    for (int j = i; j > 0 && s[j] < s[j - 1]; j--) { float t = s[j]; s[j] = s[j - 1]; s[j - 1] = t; }
  if (s[3] - s[1] > 1.0) return;         // 5 ค่าล่าสุดยังไม่นิ่ง (กระเพื่อม/สัญญาณรบกวน)

  float level = SENSOR_HEIGHT_CM - s[2];
  waterLevelCm = level < 0 ? 0 : level;
  waterSensorOk = true;
  lastGoodWaterMs = now;
}

// วัดความสูงตู้: ต้องได้ 7 ค่าที่ใกล้กันมาก (ต่างกันไม่เกิน 1 ซม.) ถึงจะยอมรับ
bool calibrateWaterSensor() {
  float buf[7];
  int got = 0;
  for (int tries = 0; tries < 30 && got < 7; tries++) {
    float d = readDistanceCm(PIN_WATER_TRIG, PIN_WATER_ECHO);
    if (d >= 3 && d <= 60) buf[got++] = d;
    delay(60);
  }
  if (got < 7) {
    Serial.printf("[WATER] calibrate FAILED - only %d echoes, check HC-SR04 #2\n", got);
    return false;
  }
  float mn = buf[0], mx = buf[0], sum = 0;
  for (int i = 0; i < 7; i++) { mn = min(mn, buf[i]); mx = max(mx, buf[i]); sum += buf[i]; }
  if (mx - mn > 1.0) {
    Serial.printf("[WATER] calibrate FAILED - unstable %.1f..%.1f cm\n", mn, mx);
    return false;
  }
  SENSOR_HEIGHT_CM = sum / 7;
  lastGoodWaterMs = millis();
  Serial.printf("[WATER] calibrated: sensor -> floor = %.1f cm\n", SENSOR_HEIGHT_CM);
  return true;
}

bool heldFor(bool cond, uint32_t &since, uint32_t ms, uint32_t now) {
  if (!cond) { since = 0; return false; }
  if (since == 0) since = now ? now : 1;
  return now - since >= ms;
}

// ---------- อัตโนมัติ: น้ำท่วม ----------
void applyFloodState() {
  switch (floodState) {
    case NORMAL:   setPump(false); setBarrier(false); setHouse(false); break;
    case FLOOD_L1: setGate(false); setBarrier(true);  setPump(true);   break;
    case FLOOD_L2: setGate(false); setBarrier(true);  setPump(true); setHouse(true); break;
  }
}

void enterState(FloodState s) {
  floodState = s;
  if (autoMode) applyFloodState();
  Serial.printf("[FLOOD] water %.1f cm%s -> %s\n", curLevel(), simOn ? " (SIM)" : "", stateName[s]);
}

void updateFlood(uint32_t now) {
  if (!waterSensorOk && !simOn) return;
  float lv = curLevel();
  bool aboveL1 = lv >= LEVEL1_CM;
  bool aboveL2 = lv >= LEVEL2_CM;
  bool belowL1 = lv < LEVEL1_CM - HYSTERESIS_CM;

  bool l1Confirmed = heldFor(aboveL1, l1Since, WATER_CONFIRM_MS, now);
  bool l2Confirmed = heldFor(aboveL2, l2Since, WATER_CONFIRM_MS, now);
  bool cleared     = heldFor(belowL1, clearSince, simOn ? SIM_CLEAR_MS : FLOOD_CLEAR_MS, now);

  switch (floodState) {
    case NORMAL:
      if (l2Confirmed)      enterState(FLOOD_L2);
      else if (l1Confirmed) enterState(FLOOD_L1);
      break;
    case FLOOD_L1:
      if (l2Confirmed)  enterState(FLOOD_L2);
      else if (cleared) enterState(NORMAL);
      break;
    case FLOOD_L2:
      if (cleared) enterState(NORMAL);
      break;
  }
}

// ---------- อัตโนมัติ: ประตูรั้ว ----------
void updateGate(uint32_t now) {
  float d = readDistanceCm(PIN_CAR_TRIG, PIN_CAR_ECHO);
  lastCarCm = d;
  bool car = d > 0 && d < CAR_DISTANCE_CM;
  if (car) carLastSeen = now;
  bool confirmed = heldFor(car, carSeenSince, CAR_CONFIRM_MS, now);

  if (!autoMode) return;
  // ที่กั้นน้ำอยู่ที่ประตูรั้ว: ระหว่างน้ำท่วมจะไม่เปิดประตูอัตโนมัติ
  if (floodState != NORMAL) return;

  if (!gateOpen && confirmed) {
    setGate(true);
    Serial.printf("[GATE] car at %.1f cm -> OPEN\n", d);
  } else if (gateOpen && !car && now - carLastSeen >= GATE_CLOSE_MS) {
    setGate(false);
    Serial.println("[GATE] no car -> CLOSE");
  }
}

// ---------- หน้าเว็บ ----------
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="th"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Smart House</title>
<style>
body{font-family:sans-serif;margin:0;padding:16px;background:#f4f6f8;color:#222;max-width:520px;margin:auto}
h1{font-size:22px;margin:4px 0 12px}
.card{background:#fff;border-radius:12px;padding:14px;margin-bottom:12px;box-shadow:0 1px 3px #0001}
.row{display:flex;justify-content:space-between;align-items:center;padding:6px 0}
.big{font-size:28px;font-weight:bold}
.bar{height:14px;background:#e3e8ee;border-radius:7px;overflow:hidden;margin-top:6px}
.bar div{height:100%;background:#378add;transition:width .4s}
.st{padding:4px 10px;border-radius:12px;font-size:14px}
.NORMAL{background:#dff3e6;color:#1d6b3a}.FLOOD_L1{background:#fff1d6;color:#8a5a00}.FLOOD_L2{background:#fde2e2;color:#a32d2d}
button{font-size:15px;padding:8px 14px;border:0;border-radius:8px;background:#e3e8ee;cursor:pointer;min-width:90px}
button.on{background:#378add;color:#fff}
.mode{width:100%;padding:12px;font-size:16px}
small{color:#666}
</style></head><body>
<h1>Smart House</h1>
<div class="card">
 <div class="row"><span>ระดับน้ำ</span><span class="big" id="lv">-</span></div>
 <div class="bar"><div id="lvbar" style="width:0"></div></div>
 <div class="row"><small id="lvinfo"></small><span class="st" id="st">-</span></div>
 <div class="row"><span>ระยะรถจากประตู</span><span id="car">-</span></div>
</div>
<div class="card">
 <button class="mode" id="mode" onclick="cmd('mode')">-</button>
 <div class="row"><span>ประตูรั้ว</span><button id="gate" onclick="cmd('gate')">-</button></div>
 <div class="row"><span>ที่กั้นน้ำ (ประตูรั้ว)</span><button id="barrier" onclick="cmd('barrier')">-</button></div>
 <div class="row"><span>ปั๊มน้ำ</span><button id="pump" onclick="cmd('pump')">-</button></div>
 <div class="row"><span>ตัวบ้าน</span><button id="house" onclick="cmd('house')">-</button></div>
 <small>กดปุ่มอุปกรณ์ = เปลี่ยนเป็นโหมดควบคุมเอง</small>
</div>
<div class="card"><button class="mode" id="inst" onclick="cmd('install')">โหมดติดตั้ง: เซอร์โวทุกตัวไปตำแหน่งฐาน</button>
 <small id="insthint">ประตูปิด / ที่กั้นยกเก็บ / บ้านอยู่พื้น แล้วหยุดอัตโนมัติ - ใส่แขนเซอร์โวตอนนี้ เสร็จแล้วกดปุ่มโหมดด้านบนเพื่อกลับอัตโนมัติ</small></div>
<div class="card"><button onclick="cmd('calibrate')">วัดความสูงตู้ใหม่ (ตู้ต้องแห้ง)</button>
 <a href="/test" style="float:right;margin-top:8px">หน้าทดสอบ &rarr;</a></div>
<script>
const label={gate:['ปิดอยู่','เปิดอยู่'],barrier:['ยกเก็บ','กั้นน้ำ'],pump:['ปิด','กำลังสูบ'],house:['ระดับพื้น','ยกขึ้น']};
const thState={NORMAL:'ปกติ',FLOOD_L1:'น้ำท่วมระดับ 1',FLOOD_L2:'น้ำท่วมระดับ 2'};
function show(s){
 document.getElementById('lv').textContent=s.waterOk?s.water.toFixed(1)+' ซม.':'ไม่มีค่า';
 document.getElementById('lvbar').style.width=Math.min(100,s.water/(s.l2*1.25)*100)+'%';
 document.getElementById('lvinfo').textContent='ระดับ 1 = '+s.l1+' ซม. / ระดับ 2 = '+s.l2+' ซม.';
 const st=document.getElementById('st');st.textContent=thState[s.state];st.className='st '+s.state;
 document.getElementById('car').textContent=s.car<0?'ไม่พบ':s.car.toFixed(1)+' ซม.';
 document.getElementById('inst').className='mode'+(s.install?' on':'');
 document.getElementById('inst').textContent=s.install?'กำลังอยู่ในโหมดติดตั้ง (ล็อกไว้)':'โหมดติดตั้ง: เซอร์โวทุกตัวไปตำแหน่งฐาน';
 const m=document.getElementById('mode');m.textContent=s.auto?'โหมด: อัตโนมัติ':'โหมด: ควบคุมเอง (กดเพื่อกลับอัตโนมัติ)';m.className='mode'+(s.auto?' on':'');
 for(const k in label){const b=document.getElementById(k);b.textContent=label[k][+s[k]];b.className=s[k]?'on':'';}
}
function poll(){fetch('/api/status').then(r=>r.json()).then(show).catch(()=>{});}
function cmd(c){fetch('/api/cmd?c='+c).then(r=>r.json()).then(show);}
setInterval(poll,1000);poll();
</script></body></html>)HTML";

// ---------- หน้าทดสอบทีละขั้น (/test) ----------
const char TEST_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="th"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Smart House Test</title>
<style>
body{font-family:sans-serif;margin:auto;padding:16px;background:#f4f6f8;color:#222;max-width:560px}
h1{font-size:22px;margin:4px 0}
.card{background:#fff;border-radius:12px;padding:14px;margin-bottom:12px;box-shadow:0 1px 3px #0001;border-left:6px solid #ccc}
.card.pass{border-left-color:#1d9e75}
h2{font-size:17px;margin:0 0 6px;display:flex;justify-content:space-between}
.badge{font-size:13px;padding:2px 10px;border-radius:10px;background:#eee;color:#555}
.pass .badge{background:#dff3e6;color:#1d6b3a}
.live{font-size:22px;font-weight:bold;margin:6px 0}
.hint{color:#555;font-size:14px;margin:4px 0 8px}
button{font-size:15px;padding:8px 12px;border:0;border-radius:8px;background:#e3e8ee;margin:3px 4px 3px 0;cursor:pointer}
button.p{background:#378add;color:#fff}
label{display:block;margin-top:8px;font-size:15px}
#prog{height:10px;background:#e3e8ee;border-radius:5px;overflow:hidden;margin:8px 0 14px}
#prog div{height:100%;background:#1d9e75;width:0;transition:width .3s}
.st{font-weight:bold}
a{color:#185fa5}
</style></head><body>
<h1>ทดสอบระบบ Smart House</h1>
<div id="ptext">ผ่าน 0 / 7</div><div id="prog"><div></div></div>

<div class="card" id="c1"><h2>1. เซนเซอร์ตรวจจับรถ <span class="badge">รอทดสอบ</span></h2>
<div class="live" id="car">-</div>
<div class="hint">ยื่นมือหรือรถของเล่นเข้าใกล้เซนเซอร์ ค่าต้องลดลงตาม และต่ำกว่า <span id="lim">8</span> ซม. ได้ (ผ่านอัตโนมัติ)</div></div>

<div class="card" id="c2"><h2>2. ประตูรั้ว (D7) <span class="badge">รอทดสอบ</span></h2>
<div class="hint">กดเปิด/ปิด ดูว่าประตูขยับถูกทาง แล้วลองแบบอัตโนมัติ: กด "โหมดอัตโนมัติ" แล้วยื่นมือใกล้เซนเซอร์ค้าง 1 วินาที ประตูต้องเปิดเอง และปิดเองหลังเอามือออก 5 วินาที</div>
<button onclick="c('gate1')">เปิด</button><button onclick="c('gate0')">ปิด</button><button class="p" onclick="c('auto')">โหมดอัตโนมัติ</button>
<div>สถานะ: <span class="st" id="gate">-</span></div>
<label><input type="checkbox" data-k="c2"> ประตูขยับถูกทาง และเปิด/ปิดเองได้</label></div>

<div class="card" id="c3"><h2>3. ที่กั้นน้ำ (D8) <span class="badge">รอทดสอบ</span></h2>
<div class="hint">กดลง/ขึ้น ดูว่าที่กั้นปิดช่องประตูรั้วได้สนิท</div>
<button onclick="c('barrier1')">ลง (กั้นน้ำ)</button><button onclick="c('barrier0')">ขึ้น (เก็บ)</button>
<div>สถานะ: <span class="st" id="barrier">-</span></div>
<label><input type="checkbox" data-k="c3"> ที่กั้นขยับถูกทาง ปิดช่องได้</label></div>

<div class="card" id="c4"><h2>4. ยกบ้าน MG90S x4 (D3, D4) <span class="badge">รอทดสอบ</span></h2>
<div class="hint">กดยก/ลด บ้านต้องขึ้นตรงๆ ไม่เอียง ถ้าเอียงไปฝั่งเดียว แปลว่าฝั่งขวาหมุนกลับทิศ</div>
<button onclick="c('house1')">ยกขึ้น</button><button onclick="c('house0')">ลดลง</button>
<div>สถานะ: <span class="st" id="house">-</span></div>
<label><input type="checkbox" data-k="c4"> บ้านยกขึ้น-ลงตรง ไม่เอียง</label></div>

<div class="card" id="c5"><h2>5. ปั๊มน้ำ (D0) <span class="badge">รอทดสอบ</span></h2>
<div class="hint">ปั๊มต้องจุ่มน้ำก่อน! กดแล้วปั๊มจะทำงาน 2 วินาทีแล้วหยุดเอง (ได้ยินรีเลย์ดังคลิก)</div>
<button class="p" onclick="c('pumptest')">ทดสอบปั๊ม 2 วินาที</button>
<div>สถานะ: <span class="st" id="pump">-</span></div>
<label><input type="checkbox" data-k="c5"> รีเลย์คลิก และปั๊มสูบน้ำออก</label></div>

<div class="card" id="c6"><h2>6. เซนเซอร์วัดน้ำ <span class="badge">รอทดสอบ</span></h2>
<div class="live" id="real">-</div>
<div class="hint">ระยะดิบ: <span id="raw">-</span> | เซนเซอร์ถึงพื้นตู้: <span id="sh">-</span><br>
วางกล่องสูง ~3 ซม. ใต้เซนเซอร์ ระดับต้องขึ้นมาใกล้ 3 ซม. (ผ่านอัตโนมัติเมื่อเกิน 1 ซม.) ถ้าย้ายเซนเซอร์ ให้กด "วัดความสูงตู้ใหม่" ตอนตู้แห้ง<br>
ระวัง: ถ้าค้างเกิน 2 ซม. ระบบจะเริ่มเปิดปั๊ม</div>
<button onclick="c('calibrate')">วัดความสูงตู้ใหม่</button></div>

<div class="card" id="c7"><h2>7. จำลองน้ำท่วม (ไม่ต้องใช้น้ำ) <span class="badge">รอทดสอบ</span></h2>
<div class="hint">กดตามลำดับ รอแต่ละขั้น 2-3 วินาที แล้วดูอุปกรณ์จริง<br>
A) 2.5 ซม. &rarr; ประตูปิด ที่กั้นลง ปั๊มทำงาน<br>
B) 4.5 ซม. &rarr; บ้านยกขึ้นด้วย<br>
C) 0 ซม. &rarr; รอ 5 วินาที ทุกอย่างกลับปกติ<br>
ถอดสายปั๊มไว้ก่อน ถ้าปั๊มยังไม่ได้จุ่มน้ำ</div>
<button onclick="c('sim=2.5')">A) น้ำ 2.5 ซม.</button><button onclick="c('sim=4.5')">B) น้ำ 4.5 ซม.</button><button onclick="c('sim=0')">C) น้ำ 0 ซม.</button>
<div>ระดับน้ำ (จำลอง): <span class="st" id="sim">-</span> | สถานะ: <span class="st" id="state">-</span></div>
<div class="hint" id="simsteps">A ⬜ B ⬜ C ⬜</div></div>

<div class="card"><button class="p" onclick="c('simoff');c('auto')">จบการทดสอบ: ปิดการจำลอง + กลับโหมดอัตโนมัติ</button>
<button onclick="reset()">ล้างผลทดสอบ</button>
<p><a href="/">&larr; กลับหน้าควบคุม</a></p></div>

<script>
const TH={NORMAL:'ปกติ',FLOOD_L1:'ระดับ 1',FLOOD_L2:'ระดับ 2'};
let P={};try{P=JSON.parse(localStorage.getItem('shTest')||'{}')}catch(e){}
function save(){try{localStorage.setItem('shTest',JSON.stringify(P))}catch(e){}}
function mark(k,v){if(v)P[k]=true;else delete P[k];save();draw()}
function draw(){let n=0;for(let i=1;i<=7;i++){const k='c'+i,e=document.getElementById(k),ok=!!P[k];if(ok)n++;
 e.classList.toggle('pass',ok);e.querySelector('.badge').textContent=ok?'ผ่าน':'รอทดสอบ';
 const cb=e.querySelector('input');if(cb)cb.checked=ok;}
 document.getElementById('ptext').textContent='ผ่าน '+n+' / 7';
 document.querySelector('#prog div').style.width=(n/7*100)+'%';
 document.getElementById('simsteps').textContent='A '+(P.sA?'✅':'⬜')+'  B '+(P.sB?'✅':'⬜')+'  C '+(P.sC?'✅':'⬜');}
document.querySelectorAll('input[data-k]').forEach(cb=>cb.onchange=()=>mark(cb.dataset.k,cb.checked));
function reset(){P={};save();draw()}
const $=id=>document.getElementById(id);
function show(s){
 $('lim').textContent=s.carLimit;
 $('car').textContent=s.car<0?'ไม่พบวัตถุ':s.car.toFixed(1)+' ซม.';
 if(s.car>0&&s.car<s.carLimit&&!P.c1)mark('c1',1);
 $('gate').textContent=(s.gate?'เปิด':'ปิด')+(s.auto?' (อัตโนมัติ)':' (ควบคุมเอง)');
 $('barrier').textContent=s.barrier?'ลง (กั้นน้ำ)':'ขึ้น (เก็บ)';
 $('house').textContent=s.house?'ยกขึ้น':'ระดับพื้น';
 $('pump').textContent=s.pump?'กำลังสูบ':'ปิด';
 $('real').textContent=s.waterOk?s.realWater.toFixed(1)+' ซม.':'ไม่มีค่า';
 $('raw').textContent=s.waterRaw<0?'ไม่พบ':s.waterRaw.toFixed(1)+' ซม.';
 $('sh').textContent=s.sensorH.toFixed(1)+' ซม.';
 if(s.waterOk&&s.realWater>=1&&!P.c6)mark('c6',1);
 $('sim').textContent=s.sim?s.water.toFixed(1)+' ซม.':'ปิด';
 $('state').textContent=TH[s.state];
 if(s.sim){
  if(s.state=='FLOOD_L1'&&s.barrier&&s.pump&&!s.gate&&!P.sA)P.sA=1;
  if(s.state=='FLOOD_L2'&&s.house&&P.sA&&!P.sB)P.sB=1;
  if(s.state=='NORMAL'&&!s.house&&!s.barrier&&!s.pump&&P.sB&&!P.sC)P.sC=1;
  if(P.sA&&P.sB&&P.sC&&!P.c7)P.c7=true;
  save();draw();}
}
function poll(){fetch('/api/status').then(r=>r.json()).then(show).catch(()=>{})}
function c(x){fetch('/api/cmd?c='+encodeURIComponent(x)).then(r=>r.json()).then(show)}
draw();setInterval(poll,700);poll();
</script></body></html>)HTML";

void sendStatus() {
  char json[480];
  snprintf(json, sizeof(json),
    "{\"water\":%.1f,\"waterOk\":%s,\"l1\":%.1f,\"l2\":%.1f,\"state\":\"%s\",\"car\":%.1f,"
    "\"carLimit\":%.1f,\"auto\":%s,\"gate\":%s,\"barrier\":%s,\"pump\":%s,\"house\":%s,"
    "\"sim\":%s,\"realWater\":%.1f,\"waterRaw\":%.1f,\"sensorH\":%.1f,\"install\":%s}",
    curLevel(), waterSensorOk ? "true" : "false", LEVEL1_CM, LEVEL2_CM,
    stateName[floodState], lastCarCm, CAR_DISTANCE_CM,
    autoMode ? "true" : "false", gateOpen ? "true" : "false", barrierDown ? "true" : "false",
    pumpOn ? "true" : "false", houseUp ? "true" : "false",
    simOn ? "true" : "false", waterLevelCm, lastWaterRawCm, SENSOR_HEIGHT_CM,
    installMode ? "true" : "false");
  server.send(200, "application/json", json);
}

// คำสั่งเดียวกันใช้ได้ทั้งจากเว็บและ Serial Monitor
// toggle: gate / barrier / pump / house   สั่งตรง: gate1 gate0 barrier1 ... house0
// อื่นๆ : mode / auto / calibrate / pumptest / sim=3.5 / simoff / install
// โหมดติดตั้ง: ส่งเซอร์โวทุกตัวไปตำแหน่งฐาน แล้วหยุดอัตโนมัติ ไม่ให้อะไรขยับระหว่างประกอบ
//   ประตูรั้ว = ปิด (0°)   ที่กั้นน้ำ = ยกเก็บ (0°)   ยกบ้าน = ระดับพื้น (ซ้าย 0° / ขวา 180°)
// ใส่แขนเซอร์โวตอนอยู่ในโหมดนี้ ให้ตรงกับตำแหน่ง "ปิด/เก็บ/บ้านอยู่พื้น" ของตัวบ้านจริง
void enterInstallMode() {
  installMode = true;
  autoMode = false;
  simOn = false;
  pumpOffAt = 0;
  setPump(false);
  setGate(false);   gateServo.write(GATE_CLOSED);
  setBarrier(false); if (!BARRIER_360) barrierServo.write(BARRIER_UP);
  setHouse(false);                       // ยกบ้านค่อยๆ ลดลงสู่ฐาน (กันบ้านกระแทกถ้าติดตั้งแล้ว)
  writeLift(liftAngle);
  Serial.println("[INSTALL] all servos at base position, automation OFF. type 'auto' when done");
}

void doCmd(const String& c) {
  if (c != "install" && c != "wdbg" && installMode) {
    if (c == "auto" || c == "mode") installMode = false;
    else { Serial.println("[INSTALL] locked - type 'auto' to exit install mode"); return; }
  }
  if (c == "install") {
    enterInstallMode();
  } else if (c == "mode") {
    autoMode = !autoMode;
    if (autoMode) { applyFloodState(); if (floodState == NORMAL) setGate(false); }
  } else if (c == "auto") {
    autoMode = true;
    applyFloodState();
    if (floodState == NORMAL) setGate(false);
  } else if (c == "calibrate") {
    waterSensorOk = false;
    calibrateWaterSensor();
  } else if (c.startsWith("sim=")) {
    simOn = true;
    simLevelCm = constrain(c.substring(4).toFloat(), 0.0f, 20.0f);
    if (!autoMode) { autoMode = true; applyFloodState(); }
  } else if (c.startsWith("bstop=")) {    // ปรับจุดหยุดของเซอร์โว 360°
    barrierStopUs = constrain(c.substring(6).toInt(), 1000, 2000);
    barrierServo.writeMicroseconds(barrierStopUs);
  } else if (c.startsWith("bspeed=")) {
    barrierSpeedUs = constrain(c.substring(7).toInt(), 20, 500);
  } else if (c.startsWith("bms=")) {
    barrierMoveMs = constrain(c.substring(4).toInt(), 50, 5000);
  } else if (c == "bdir") {
    barrierDownDir = !barrierDownDir;
  } else if (c == "bnudge+" || c == "bnudge-") {   // หมุนนิดเดียว 100 ms ไว้จัดตำแหน่งเริ่มต้น
    barrierServo.writeMicroseconds(barrierStopUs + (c == "bnudge+" ? barrierSpeedUs : -barrierSpeedUs));
    barrierStopAt = millis() + 100;
  } else if (c == "wdbg") {
    waterDebug = !waterDebug;
  } else if (c == "simoff") {
    simOn = false;
  } else if (c == "pumptest") {           // เปิดปั๊ม 2 วินาทีแล้วหยุดเอง
    autoMode = false;
    setPump(true);
    pumpOffAt = millis() + 2000;
  } else {
    autoMode = false;                    // สั่งเอง -> หยุดอัตโนมัติ
    if      (c == "gate")    setGate(!gateOpen);
    else if (c == "barrier") setBarrier(!barrierDown);
    else if (c == "pump")    setPump(!pumpOn);
    else if (c == "house")   setHouse(!houseUp);
    else if (c == "gate1")    setGate(true);
    else if (c == "gate0")    setGate(false);
    else if (c == "barrier1") setBarrier(true);
    else if (c == "barrier0") setBarrier(false);
    else if (c == "pump0")    setPump(false);
    else if (c == "house1")   setHouse(true);
    else if (c == "house0")   setHouse(false);
    if (c.startsWith("pump")) pumpOffAt = 0;
  }
  Serial.printf("[CMD] %s auto=%d gate=%d barrier=%d pump=%d house=%d\n",
                c.c_str(), autoMode, gateOpen, barrierDown, pumpOn, houseUp);
}

void handleCmd() {
  doCmd(server.arg("c"));
  sendStatus();
}

void handleSerial() {
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      line.trim();
      if (line.length()) doCmd(line);
      line = "";
    } else if (line.length() < 20) {
      line += ch;
    }
  }
}

void setupWifi() {
  if (strlen(WIFI_SSID) > 0) {
    WiFi.mode(WIFI_AP_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  } else {
    WiFi.mode(WIFI_AP);
  }
  WiFi.setSleepMode(WIFI_NONE_SLEEP);    // ตอบเว็บเร็วขึ้น
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("[WIFI] AP \"%s\" -> http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  // ทุกชื่อเว็บชี้มาที่บอร์ด -> มือถือรู้ว่าเป็น WiFi ที่ต้อง "ลงชื่อเข้าใช้" และเปิดหน้านี้ให้เอง
  dns.start(53, "*", WiFi.softAPIP());

  server.on("/", []() {
    Serial.printf("[WEB] page from %s\n", server.client().remoteIP().toString().c_str());
    server.send_P(200, "text/html; charset=utf-8", PAGE);
  });
  server.onNotFound([]() {               // หน้าตรวจเน็ตของ Android/iOS/Windows -> ส่งไปหน้าหลัก
    server.sendHeader("Location", "http://192.168.4.1/", true);
    server.send(302, "text/plain", "");
  });
  server.on("/api/status", sendStatus);
  server.on("/api/cmd", handleCmd);
  server.on("/test", []() { server.send_P(200, "text/html; charset=utf-8", TEST_PAGE); });
  server.begin();
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nSmart House starting...");

  pinMode(PIN_CAR_TRIG, OUTPUT);
  pinMode(PIN_CAR_ECHO, INPUT);
  pinMode(PIN_WATER_TRIG, OUTPUT);
  pinMode(PIN_WATER_ECHO, INPUT);
  pinMode(PIN_PUMP_RELAY, INPUT);        // เริ่มต้นปิดรีเลย์ (ดู setPump)

  gateServo.attach(PIN_GATE_SERVO, 500, 2400);
  barrierServo.attach(PIN_BARRIER_SRV, 500, 2400);
  if (BARRIER_360) barrierServo.writeMicroseconds(barrierStopUs);   // เริ่มต้นหยุดนิ่ง
  liftLeft.attach(PIN_LIFT_LEFT, 500, 2400);
  liftRight.attach(PIN_LIFT_RIGHT, 500, 2400);
  writeLift(liftAngle);
  setGate(false);
  setPump(false);
  setBarrier(false);
  setHouse(false);

  delay(1000);                           // รอเซอร์โวขยับไปตำแหน่งเริ่มต้นเสร็จก่อนวัดตู้
  if (SENSOR_HEIGHT_CM <= 0) calibrateWaterSensor();
  setupWifi();
}

void loop() {
  static uint32_t lastPing = 0;
  static bool turnCar = true;
  uint32_t now = millis();

  dns.processNextRequest();
  server.handleClient();
  handleSerial();

  if (now - lastPing >= 60) {            // ยิงเซนเซอร์สลับกัน ไม่ให้รบกวนกัน
    lastPing = now;
    if (!sensorsQuiet(now)) { /* เซอร์โวกำลังขยับ ข้ามการวัด */ }
    else if (turnCar) updateGate(now);
    else if (SENSOR_HEIGHT_CM > 0) sampleWater();
    turnCar = !turnCar;
  }
  updateFlood(now);
  updateLift(now);
  updateBarrier(now);
  if (pumpOffAt && (int32_t)(now - pumpOffAt) >= 0) { setPump(false); pumpOffAt = 0; }

  static uint32_t lastLog = 0;
  if (now - lastLog >= 2000) {
    lastLog = now;
    Serial.printf("car=%.1fcm water=%.1fcm%s state=%s auto=%d gate=%d barrier=%d pump=%d house=%d\n",
                  lastCarCm, curLevel(), simOn ? "(SIM)" : "", stateName[floodState], autoMode,
                  gateOpen, barrierDown, pumpOn, houseUp);
  }
}
