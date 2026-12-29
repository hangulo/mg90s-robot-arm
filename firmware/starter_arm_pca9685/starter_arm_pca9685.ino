/*
  Starter robot arm: four servos and a web page with a slider for each joint,
  poses that you save and play back, and "put the hand here".

  Board: Freenove ESP32-S3 WROOM, Arduino ESP32 core 3.x, no extra libraries.

  Servo board (PCA9685), four wires from the ESP32:
    GND -> GND rail    SCL -> 42 (hole j17)    SDA -> 41 (hole j18)    VCC -> 3.3V rail
  Leave the board's OE pin and the V+ pin next to VCC empty.

  Servo plugs, brown wire on the black pin (GND):
    Base turn -> 0    Shoulder -> 1    Elbow -> 2    Claw -> 3

  Servo power: ONLY from the 5 V supply, on the servo board's green screws.
  Never feed four servos from the ESP32 or its 5V rail.

  1. Upload. The ESP32 joins the last Wi-Fi it was on. If it has none, it makes its own
     network, "Starter arm setup", with a page where you type yours once.
  2. The Serial Monitor (115200) says whether the servo board answers, then shows an
     address, such as 192.168.1.50. Open it on your phone or Mac on the same Wi-Fi.
     http://arm.local usually works too.
  3. Press "Wake up". Every servo goes to its middle. That is the position for
     putting the printed parts on (see Build it).
*/

#include <ESPmDNS.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>
#include "kinematics.h"
// Updates over Wi-Fi, so the USB cable can stay alone. Only switched on when a file
// called ota_secret.h sits next to this sketch, with one line: #define OTA_PASSWORD "..."
#if __has_include("ota_secret.h")
#include <ArduinoOTA.h>
#include "ota_secret.h"
#endif

const int SDA_PIN = 41;
const int SCL_PIN = 42;
const uint8_t SERVO_BOARD = 0x40;   // its address while the board's six address pads are open

// From the servo's box: 500 microseconds is 0 degrees and 2500 is 180.
const float PULSE_0 = 500;
const float PULSE_180 = 2500;

struct Joint {
  const char* name;
  int channel;      // its place on the servo board, 0 to 15
  float lo, hi;     // how far it may go, in degrees
  float home;       // its angle when the servo is at its middle
  int8_t dir;       // which way the servo sits
  const char* less; // what a smaller and a larger number do
  const char* more;
};

// 0 means: arm straight ahead, upper arm level, elbow straight, claw shut.
const Joint J[JOINTS] = {
  {"Base turn",  0, -80, 80,   0,  1, "left", "right"},
  {"Shoulder",   1, -30, 75,   0, -1, "down", "up"},
  {"Elbow",      2, -100, 60, -20,  1, "down", "up"},
  {"Claw",       3,   2, 50,  25, -1, "shut", "open"},
};

const float SPEED = 90;          // degrees per second, at full speed
const float EASE = 360;          // how quickly a joint speeds up, degrees per second, per second
const float KEEP_AWAY = 2;       // millimetres to keep between the arm and everything else

float trimDeg[JOINTS] = {};      // small corrections, set on the page
bool flipped[JOINTS] = {};
float now[JOINTS], target[JOINTS], velocity[JOINTS], limitSpeed[JOINTS];
volatile bool awake = false;
bool guard = true;               // the desk and base check. Switch it on the page. On again after a restart.
bool boardFound = false;
String note = "Asleep. Press Wake up.";

WebServer server(80);
Preferences flash;
SemaphoreHandle_t lock;          // the web page and the motion task share the numbers above

// ---------- Servos ----------

// A servo reads its angle from the length of a pulse, sent 50 times a second.
// The servo board makes the pulses. The ESP32 only tells it how long they should be.
bool boardWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(SERVO_BOARD);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Sets the board up with every servo off. Returns false if it doesn't answer.
bool boardBegin() {
  if (!boardWrite(0x00, 0x10)) return false;   // sleep, so that the speed can be set
  boardWrite(0xFD, 0x10);                      // all pulses off
  boardWrite(0xFE, 121);                       // 50 pulses a second
  boardWrite(0x01, 0x04);
  boardWrite(0x00, 0x20);                      // run
  delay(1);
  return true;
}

// One pulse period is 4096 steps, about 4.9 microseconds each.
void servoPulse(int channel, float us) {
  const uint16_t steps = lroundf(us * 4096 / 20000);
  Wire.beginTransmission(SERVO_BOARD);
  Wire.write(0x06 + 4 * channel);
  Wire.write(0);
  Wire.write(0);
  Wire.write(steps & 0xFF);
  Wire.write(steps >> 8);
  Wire.endTransmission();
}

void sendJoint(int j) {
  const float turn = (now[j] - J[j].home) * J[j].dir * (flipped[j] ? -1 : 1) + trimDeg[j];
  const float servo = constrain(90 + turn, 0.0f, 180.0f);
  const float us = PULSE_0 + servo * (PULSE_180 - PULSE_0) / 180;
  servoPulse(J[j].channel, us);
}

// No pulses: the servo stops pushing.
void servoOff(int j) { boardWrite(0x09 + 4 * J[j].channel, 0x10); }

// ---------- Motion ----------

// Moving the hand in a straight line: the hand's way point slides toward the goal,
// and the shoulder and elbow follow it. r is how far out, z the height above the desk.
const float HAND_SPEED = 140;    // millimetres per second, at full speed
const float GRAB_SPEED = 30;     // the claw's degrees per second when it grabs
float pace = 0.7;
bool straight = false;
float wayR, wayZ, goalR, goalZ;

bool inRange(int j, float angle) { return angle >= J[j].lo && angle <= J[j].hi; }

void straightStep(float dt) {
  const float dr = goalR - wayR, dz = goalZ - wayZ;
  const float left = sqrtf(dr * dr + dz * dz), step = HAND_SPEED * pace * dt;
  if (left <= step) { wayR = goalR; wayZ = goalZ; straight = false; }
  else { wayR += dr * step / left; wayZ += dz * step / left; }
  float s, e;
  // If the straight line leaves the reachable area, bend the joints directly to the goal.
  if (!bend(wayR, wayZ, s, e) || !inRange(SHOULDER, s) || !inRange(ELBOW, e)) {
    straight = false;
    if (!bend(goalR, goalZ, s, e)) return;
  }
  target[SHOULDER] = s;
  target[ELBOW] = e;
  limitSpeed[SHOULDER] = limitSpeed[ELBOW] = SPEED;
}

// Runs by itself 50 times a second. Each joint speeds up, cruises and slows down.
// Before every small step it checks that the arm wouldn't hit its base or the desk,
// unless you switched that check off on the page.
void motionTask(void*) {
  const float dt = 0.02;
  TickType_t wake = xTaskGetTickCount();
  while (true) {
    xSemaphoreTake(lock, portMAX_DELAY);
    if (awake) {
      if (straight) straightStep(dt);
      float next[JOINTS], speed[JOINTS];
      memcpy(next, now, sizeof(next));
      bool moving = false;
      for (int j = 0; j < JOINTS; j++) {
        const float gap = target[j] - now[j];
        const float wanted = constrain(gap * 6, -limitSpeed[j], limitSpeed[j]);
        speed[j] = velocity[j] + constrain(wanted - velocity[j], -EASE * dt, EASE * dt);
        if (fabsf(gap) < 0.05 && fabsf(speed[j]) < 2) { next[j] = target[j]; speed[j] = 0; }
        else { next[j] = now[j] + speed[j] * dt; moving = true; }
      }
      if (moving) {
        const float gap = clearance(next);
        if (!guard || gap >= KEEP_AWAY || gap >= clearance(now)) {
          memcpy(now, next, sizeof(now));
          memcpy(velocity, speed, sizeof(velocity));
        } else {
          straight = false;
          memcpy(target, now, sizeof(target));
          memset(velocity, 0, sizeof(velocity));
          note = deskGap(next) < KEEP_AWAY
                     ? "Stopped: the claw is almost at the desk. Raise the shoulder first."
                     : "Stopped: that move would touch the arm's own base.";
        }
      }
      for (int j = 0; j < JOINTS; j++) sendJoint(j);
    }
    xSemaphoreGive(lock);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
  }
}

// Sends all joints to a pose so that they arrive together.
void goTo(const float* pose, float pace) {
  straight = false;
  float longest = 1;
  for (int j = 0; j < JOINTS; j++) longest = fmaxf(longest, fabsf(pose[j] - now[j]));
  for (int j = 0; j < JOINTS; j++) {
    target[j] = constrain(pose[j], J[j].lo, J[j].hi);
    limitSpeed[j] = fmaxf(4, SPEED * pace * fabsf(target[j] - now[j]) / longest);
  }
}

bool arrived() {
  if (straight) return false;
  for (int j = 0; j < JOINTS; j++) if (fabsf(target[j] - now[j]) > 1) return false;
  return true;
}

// Servos can't say where they are, so the first move after power-on is a jump.
// Waking them one by one keeps that gentle on the power supply.
void wakeUp() {
  if (awake) return;
  straight = false;
  boardFound = boardBegin();       // also sets it up again if it lost power
  if (!boardFound) {
    note = "The servo board doesn't answer. Check its four wires: GND, SCL, SDA and VCC.";
    return;
  }
  for (int j = 0; j < JOINTS; j++) {
    now[j] = target[j] = J[j].home;
    velocity[j] = 0;
    limitSpeed[j] = SPEED;
    sendJoint(j);
    delay(300);
  }
  awake = true;
  note = "Awake. Every servo is at its middle.";
}

void goToSleep() {
  awake = false;
  straight = false;
  for (int j = 0; j < JOINTS; j++) servoOff(j);
  note = "Asleep. The arm is limp now.";
}

// ---------- Poses that you save, and moves that come with it ----------

const int MAX_POSES = 24;
struct Saved { uint8_t count; float pose[MAX_POSES][JOINTS]; } saved = {};

struct Step { float pose[JOINTS]; uint16_t rest; };   // rest in milliseconds
const Step WAVE[] = {
  {{  0, 65,  45, 25}, 100},
  {{  0, 65,  10, 45}, 0},
  {{  0, 65,  55, 25}, 0},
  {{  0, 65,  10, 45}, 0},
  {{  0, 65,  55, 25}, 200},
  {{  0,  0, -20, 25}, 0},
};
const Step LOOK[] = {
  {{-60, 15, -15, 25}, 500},
  {{ 60, 15, -15, 25}, 500},
  {{  0,  0, -20, 25}, 0},
};

enum { NOTHING, WAVING, LOOKING, SAVED_POSES };
int playing = NOTHING;
bool repeatPlay = false;
int stepNumber = 0;
uint32_t restUntil = 0;

void play(int what) {
  playing = what;
  stepNumber = 0;
  restUntil = 0;
}

void playTick() {
  if (playing == NOTHING || !awake) return;
  xSemaphoreTake(lock, portMAX_DELAY);
  const bool there = arrived();
  const bool stopped = note.startsWith("Stopped");
  xSemaphoreGive(lock);
  if (stopped) { playing = NOTHING; return; }
  if (!there) { restUntil = 0; return; }

  const int total = playing == WAVING ? sizeof(WAVE) / sizeof(WAVE[0])
                  : playing == LOOKING ? sizeof(LOOK) / sizeof(LOOK[0]) : saved.count;
  const Step* list = playing == WAVING ? WAVE : LOOK;
  if (stepNumber > 0) {
    const int rest = playing == SAVED_POSES ? 250 : list[stepNumber - 1].rest;
    if (!restUntil) restUntil = millis() + rest + 1;
    if ((int32_t)(millis() - restUntil) < 0) return;
  }
  restUntil = 0;
  if (stepNumber >= total) {
    if (playing == SAVED_POSES && repeatPlay && total > 1) stepNumber = 0;
    else {
      playing = NOTHING;
      xSemaphoreTake(lock, portMAX_DELAY);
      note = "Done.";
      xSemaphoreGive(lock);
      return;
    }
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  goTo(playing == SAVED_POSES ? saved.pose[stepNumber] : list[stepNumber].pose, pace);
  xSemaphoreGive(lock);
  stepNumber++;
}

// ---------- Live messages ----------

// Keeps the last lines in memory for the page, and prints them to the Serial Monitor too.
const int LOG_LINES = 100;
struct Line { uint32_t at; String text; } lines[LOG_LINES];
uint32_t lineCount = 0;          // how many there have been since the start

void say(const String& text) {
  Serial.println(text);
  lines[lineCount % LOG_LINES] = { millis(), text };
  lineCount++;
}

// Watches the arm and writes a line when its message changes or it arrives somewhere.
void logTick() {
  static String last;
  static bool wasMoving = false;
  static uint32_t still = 0;
  xSemaphoreTake(lock, portMAX_DELAY);
  const String n = note;
  const bool on = awake, moving = awake && !arrived();
  float q[JOINTS];
  memcpy(q, target, sizeof(q));
  xSemaphoreGive(lock);
  if (n != last) { last = n; if (n.length()) say(n); }
  if (moving) { wasMoving = true; still = millis(); }
  else if (wasMoving && millis() - still > 300) {   // it has really stopped, not just paused between two steps
    wasMoving = false;
    if (on) say("Now at: base " + String(q[TURN], 0) + ", shoulder " + String(q[SHOULDER], 0) + ", elbow " + String(q[ELBOW], 0) + ", claw " + String(q[CLAW], 0));
  }
}

// ---------- Web page ----------

const char PAGE[] = R"html(<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>Starter robot arm</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
body{margin:0 auto;max-width:820px;padding:16px;font:17px system-ui,sans-serif;color:#111;background:#fff}
h2{font-size:19px;margin:28px 0 8px}
#n{min-height:26px;margin:0 0 12px;font-weight:600}
.row{display:flex;gap:8px;margin-bottom:12px;flex-wrap:wrap}
button,input[type=number]{font:inherit;min-height:48px;border:1px solid #767676;border-radius:4px;background:#fff;color:#111}
button{flex:1;padding:0 12px;touch-action:manipulation}
button:active{background:#ddd}
button.on{background:#0b57d0;border-color:#0b57d0;color:#fff}
.j{display:grid;grid-template-columns:1fr auto;gap:0 12px;margin-bottom:14px}
.j input{grid-column:1/3;width:100%;height:32px;margin:0}
.j small{color:#555}
.j small:last-child{text-align:right}
output{font-variant-numeric:tabular-nums}
.xyz label{flex:1;min-width:80px}
.xyz input{width:100%;box-sizing:border-box;padding:0 8px}
.t{display:flex;align-items:center;gap:8px;margin-bottom:8px}
.t span{flex:1}
.t button{flex:0 0 52px;padding:0}
.t button:last-child{flex:0 0 84px}
p{margin:0 0 12px}
[hidden]{display:none!important}
.views{display:flex;flex-wrap:wrap;gap:12px;align-items:flex-end}
figure{margin:0;min-width:0}
figcaption{color:#555;font-size:15px;text-align:center}
svg{display:block;width:100%;height:auto}
svg text{font-size:12px;fill:#555}
#side text{font-size:8px;fill:#333}
.p{fill:#f6f6f4;stroke:#55585e;stroke-width:1}
.k{fill:#1c1c1e}
.v{fill:#55524a}
.hit{fill:transparent;stroke:transparent;stroke-width:9;stroke-linejoin:round}
.d{cursor:grab;touch-action:none;outline:none}
.d.on .p,.d:focus-visible .p{stroke:#0b57d0;stroke-width:2.5}
.d.on .p{fill:#dbe7ff}
#top .p{stroke-width:1.5}
.lh{display:flex;justify-content:space-between;align-items:end;margin-bottom:8px}.lh h2{margin-bottom:0}.lh button{flex:0 0 100px}
#lg2{height:220px;overflow-y:auto;border:1px solid #c4c7cc;border-radius:4px;padding:8px 10px;font:14px/1.5 ui-monospace,Menlo,monospace;overflow-wrap:anywhere}
#lg2 div{display:flex;gap:10px}#lg2 span{color:#555;flex:none}
.z{fill:#cdebd3;stroke:#cdebd3;stroke-width:2;stroke-linejoin:round}
.h{cursor:grab;touch-action:none;outline:none}
.h circle:last-child{fill:rgba(11,87,208,.12);stroke:#0b57d0;stroke-width:3}
.h.on circle:last-child,.h:focus-visible circle:last-child{fill:rgba(11,87,208,.35)}
.off .h{opacity:.45;cursor:default}
#hb{margin-top:12px}#gp{font-size:15px;margin:0 0 8px}#hb .row+.row{margin-top:8px}#savg,#savl{font-size:14px}#hb button{touch-action:manipulation;user-select:none;-webkit-user-select:none}
.knob{fill:#0b57d0;stroke:#fff;stroke-width:3}
#ghost path,#tg{fill:none;stroke:#b3261e;stroke-width:1.2;stroke-dasharray:4 3;pointer-events:none}
#tg{stroke-width:2}
.off .d{cursor:default}.off .d,.off .knob{opacity:.45}
#r{margin-top:12px}
.c{flex:1 1 60px;box-sizing:border-box;border:1px solid #c4c7cc;border-radius:4px;padding:6px;font-size:14px}
.c b{display:block;font-size:19px;font-variant-numeric:tabular-nums}
.c.on{border-color:#0b57d0;background:#dbe7ff}
header{position:sticky;top:0;background:#fff;z-index:2;padding-top:8px;border-bottom:1px solid #c4c7cc;margin-bottom:12px}
header .row{margin-bottom:8px}header #n{margin-bottom:8px}
.shell{display:grid;grid-template-columns:120px minmax(0,1fr);gap:20px;align-items:start}
nav{display:flex;flex-direction:column;gap:8px;position:sticky;top:120px}
nav button{flex:none;text-align:left}
section h2:first-child,section .lh h2{margin-top:0}
summary{min-height:48px;line-height:48px;cursor:pointer;font-weight:600}
#lg2{height:55vh}
nav button{border:0;border-radius:0;background:none;color:#555}
nav button:active{background:none}
nav button.on{background:none;color:#111;font-weight:700;text-decoration:underline;text-decoration-thickness:3px;text-underline-offset:8px}
@media(max-width:600px){
body{padding:0 12px 16px}
header,.shell,main{display:contents}
body{display:flex;flex-direction:column}
nav{order:-2;display:grid;grid-template-columns:repeat(4,1fr);position:sticky;top:0;z-index:3;background:#fff;gap:0;padding:4px 0 0;margin-bottom:6px;border-bottom:1px solid #c4c7cc}
nav button{min-height:40px;text-align:center;padding:0;font-size:15px}
nav button.on{text-decoration:none;box-shadow:inset 0 -3px #111}
header .row{order:-1;position:sticky;top:45px;z-index:3;background:#fff;margin:0;padding:0 0 6px;gap:4px;border-bottom:1px solid #c4c7cc}
header .row button{min-height:40px}
header #n{order:0;min-height:20px;margin:6px 0;font-size:14px}
section{order:1}
#move h2{display:none}
#move>.row{margin-bottom:8px}
#move>.row button{min-height:40px}
#tip{font-size:14px;margin-bottom:4px}
#pic:not([hidden]){display:flex;flex-direction:column}
.views{display:contents}
.views figure{flex:none!important}
#side{max-height:300px}
#hb{order:1;margin:8px 0}
.views figure+figure,#r,#gl{order:2}
#pic>p#tip{order:0}
}
.lbl{margin:8px 0 4px;font-size:14px;font-weight:600}
#steer{display:grid;gap:6px 10px;grid-template-columns:minmax(0,1fr) minmax(0,1fr);grid-template-areas:"top top" "view view" "c1 c2" "grip grip" "save save";margin:8px 0 12px;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none}
#steer[hidden],#steer [hidden]{display:none}
#steer button{min-width:0;min-height:40px;margin:0;padding:4px;touch-action:manipulation}
.s3top{grid-area:top;display:flex;gap:4px}.s3top button{flex:1;font-size:14px}.s3top [data-m].on{background:#111;color:#fff}
#steer .s3full{display:none}
.s3view{grid-area:view;display:flex;flex-direction:column;min-height:0}.s3view div{position:relative;height:clamp(200px,calc(100vh - 400px),300px)}#steer.pad .s3view div{height:200px}#s3cv{position:absolute;inset:0;width:100%;height:100%;touch-action:none}
#s3st{margin:0;font-size:13px;min-height:34px}
.s3a{grid-area:c1;align-self:center}.s3b{grid-area:c2;align-self:center}
.s3stick{width:128px;height:128px;box-sizing:border-box;border:1px solid #777b81;border-radius:50%;margin:0 auto;position:relative;touch-action:none}
.s3stick i{position:absolute;left:39px;top:39px;width:48px;height:48px;border-radius:50%;background:#0b57d0;pointer-events:none}
.s3stick span{position:absolute;font-size:11px;color:#555;pointer-events:none;text-align:center}
.s3stick .n{top:5px;left:0;right:0}.s3stick .s{bottom:5px;left:0;right:0}.s3stick .w{left:5px;top:55px}.s3stick .e{right:5px;top:55px}
.s3grip{grid-area:grip;display:flex;gap:6px}.s3grip button{flex:1}.s3save{grid-area:save;display:flex;gap:6px}.s3save button{flex:1;font-size:14px}
@media(orientation:landscape) and (max-height:520px) and (pointer:coarse){
#steer{position:fixed;inset:0;z-index:10;background:#fff;margin:0;touch-action:none;padding:max(6px,env(safe-area-inset-top)) max(10px,env(safe-area-inset-right)) max(8px,env(safe-area-inset-bottom)) max(10px,env(safe-area-inset-left));grid-template-columns:140px minmax(0,1fr) 140px;grid-template-rows:auto minmax(0,1fr) auto;grid-template-areas:"c1 top c2" "c1 view c2" "c1 grip c2"}
#steer.fin{grid-template-columns:0 minmax(0,1fr) 0;column-gap:0}
#steer .s3full{display:block}
.s3view div,#steer.pad .s3view div{flex:1;min-height:0;height:auto}
.s3save{display:none!important}
#s3st{min-height:18px}
}
</style></head><body>
<header><p id="n" role="status">Connecting...</p>
<div class="row"><button id="w">Wake up</button><button data-go="stop">Stop</button></div></header>
<div class="shell">
<nav aria-label="Sections"><button data-tab="move">Move</button><button data-tab="poses">Poses</button><button data-tab="log">Messages</button><button data-tab="set">Settings</button></nav>
<main>
<section id="move"><h2>Move</h2>
<p class="lbl">Control type</p>
<div class="row"><button id="md">3D</button><button id="mh">Hand</button><button id="mp">Joints</button></div>
<div id="steer" hidden>
<div class="s3top"><button id="s3back" class="s3full">Back</button><button data-m="fin">Fingers</button><button data-m="pad">Pads</button><button id="s3w" class="s3full">Sleep</button><button data-go="stop" class="s3full">Stop</button></div>
<div class="s3view"><div><canvas id="s3cv" aria-label="The arm"></canvas></div><p id="s3st" role="status"></p></div>
<div class="s3a" data-for="pad"><div class="s3stick" id="s3s1"><span class="n">reach out</span><span class="s">pull back</span><span class="w">turn</span><span class="e">turn</span><i></i></div></div>
<div class="s3b" data-for="pad"><div class="s3stick" id="s3s2"><span class="n">up</span><span class="s">down</span><span class="w">tighter</span><span class="e">looser</span><i></i></div></div>
<div class="s3grip"><button id="s3gr">Grab</button><button id="s3lg">Let go</button><button id="s3ti">Tighter</button><button id="s3lo">Looser</button></div>
<div class="s3save"><button id="s3sg">Save as grab</button><button id="s3sl">Save as let go</button></div>
</div>
<div id="s" hidden></div>
<div id="pic">
<p id="tip"></p>
<div class="views">
<figure style="flex:5 1 280px"><svg id="side" viewBox="-162 -238 240 250" role="group" aria-label="The arm from the side">
<path id="zs" class="z"/><rect x="-162" y="0" width="240" height="12" fill="#d5d8dc"/><text x="74" y="9" text-anchor="end">desk</text>
<g transform="scale(-1,-1)">
<path d="M-64,0L64,0L64,3L28,48L-28,48L-64,3Z" fill="#1d4fc4"/><rect class="p" x="-28" y="48.5" width="56" height="7" rx="2"/><rect class="p" x="-14" y="55" width="26" height="41" rx="1.5"/>
<g id="a1"><g id="a2"><g class="d" data-j="2"><path class="hit" d="M0,-10L26,-10.5L64,-10.5L92,-8.5L92,-4.6L85.3,-4.6A3.5,3.5 0 0 1 78.7,-4.6L64,-4.6L64,10.5L26,10.5L0,10A10,10 0 0 1 0,-10Z"/><path class="p" d="M0,-10L26,-10.5L64,-10.5L92,-8.5L92,-4.6L85.3,-4.6A3.5,3.5 0 0 1 78.7,-4.6L64,-4.6L64,10.5L26,10.5L0,10A10,10 0 0 1 0,-10Z"/><rect class="v" x="33" y="-6.4" width="23" height="12.8"/></g>
<g id="a3" class="d" data-j="3"><path class="hit" d="M0,10A10,10 0 0 1 0,-10L19.5,-4.3L28.7,-4.3A3.5,3.5 0 0 0 35.3,-4.3L42,-4.3L42,-.5L24,6Z"/><path class="p" d="M0,10A10,10 0 0 1 0,-10L19.5,-4.3L28.7,-4.3A3.5,3.5 0 0 0 35.3,-4.3L42,-4.3L42,-.5L24,6Z"/><path class="k" d="M0,-3.4L15,-2A2,2 0 0 1 15,2L0,3.4Z"/><circle class="k" r="3.4"/><circle r="1.5" fill="#c9ccd1"/></g></g>
<g class="d" data-j="1"><path class="hit" d="M0,-10L36,-10.5L74,-10.5L74,10.5L36,10.5L0,10A10,10 0 0 1 0,-10Z"/><path class="p" d="M0,-10L36,-10.5L74,-10.5L74,10.5L36,10.5L0,10A10,10 0 0 1 0,-10Z"/><rect class="v" x="43" y="-6.4" width="23" height="12.8"/><path class="k" d="M0,-3.4L15,-2A2,2 0 0 1 15,2L0,3.4Z"/><circle class="k" r="3.4"/><circle r="1.5" fill="#c9ccd1"/></g></g>
<g id="ghost"><g id="b1"><g id="b2"><path d="M0,-10L26,-10.5L64,-10.5L92,-8.5L92,-4.6L85.3,-4.6A3.5,3.5 0 0 1 78.7,-4.6L64,-4.6L64,10.5L26,10.5L0,10A10,10 0 0 1 0,-10Z"/><g id="b3"><path d="M0,10A10,10 0 0 1 0,-10L19.5,-4.3L28.7,-4.3A3.5,3.5 0 0 0 35.3,-4.3L42,-4.3L42,-.5L24,6Z"/></g></g><path d="M0,-10L36,-10.5L74,-10.5L74,10.5L36,10.5L0,10A10,10 0 0 1 0,-10Z"/></g></g>
</g><g id="hs" class="h" tabindex="0" role="button" aria-label="Hand. Arrow keys move it."><circle class="hit" r="17"/><circle r="12"/></g></svg><figcaption>From the side</figcaption></figure>
<figure style="flex:4 1 240px"><svg id="top" viewBox="-190 -72 380 262" role="group" aria-label="The arm from above">
<path id="zt" class="z"/><circle r="64" fill="#1d4fc4"/><path d="M-169.4,29.9A172,172 0 0 0 169.4,29.9" fill="none" stroke="#a3a8ae" stroke-width="2"/>
<g id="tb"><path id="tg" d="M0,0V172"/></g>
<g id="ta" class="d" data-j="0"><path class="hit" d="M6,0V172" style="stroke-width:44"/><circle class="p" r="28"/><path d="M0,28V163" stroke="#a3a8ae" stroke-width="2"/><rect id="tf" class="p" x="4" width="16" rx="2"/><rect id="tu" class="p" x="12" width="12" rx="2"/><circle class="knob" cy="172" r="12"/></g>
<g id="ht" class="h"><circle class="hit" r="20"/><circle r="14"/></g>
<text x="-186" y="20">left</text><text x="186" y="20" text-anchor="end">right</text></svg><figcaption>From above, with the arm facing you</figcaption></figure>
</div>
<div id="hb"><div class="row"><button id="gr">Grab</button><button id="lg">Let go</button><button id="up">Lift</button><button id="dn">Lower</button></div>
<div class="row"><button id="tight">Tighter</button><button id="loose">Looser</button><button id="savg">Save as grab</button><button id="savl">Save as let go</button></div>
<p id="gp"></p>
</div>
<div class="row" id="r"></div>
<p id="gl">The dashed outline is where the code thinks the arm is until it catches up.</p>
</div>
<label for="p">Speed</label><input id="p" type="range" min="20" max="100" value="70" style="width:100%;height:32px">
<div class="row" style="margin-top:12px"><button data-go="save">Save this pose (<span id="c2">0</span> saved)</button></div>
<details><summary>Put the hand at exact numbers</summary>
<p>Millimetres from the middle of the base. Right is your right as you face the arm. Height is from the desk.</p>
<div id="h"></div>
</details>
</section>
<section id="poses" hidden><h2>Poses</h2>
<p><span id="c">0</span> saved. Move the joints, save, and repeat. Then play them in order.</p>
<div class="row"><button data-go="save">Save this pose</button><button data-go="undo">Remove last</button><button data-go="clear">Remove all</button></div>
<div class="row"><button data-go="play?n=poses">Play once</button><button data-go="play?n=poses&again=1">Play again and again</button></div>
<h2>Ready-made moves</h2>
<div class="row"><button data-go="play?n=wave">Wave</button><button data-go="play?n=look">Turn and reach</button></div>
</section>
<section id="log" hidden>
<div class="lh"><h2>Live messages</h2><button id="ps">Pause</button></div>
<div id="lg2" tabindex="0" role="log" aria-label="Live messages"></div>
</section>
<section id="set" hidden><h2>Safety</h2>
<div class="row"><button id="g">Desk and base check</button></div>
<p id="gt"></p>
<h2>Fine adjustment</h2>
<p>If a joint is slightly off after you put its part on, correct it here. Flip a joint only if it moves the wrong way. Both are remembered.</p>
<div id="t"></div>
</section>
</main>
</div>
<script>
const $=i=>document.getElementById(i);let st,busy=false,queue=null;
const go=async u=>{try{const r=await fetch('/'+u);draw(await r.json())}catch(e){$('n').textContent='No answer from the arm. Is it on, and on this Wi-Fi?'}};
// While you drag, only the newest position is sent.
const live=async u=>{queue=u;if(busy)return;busy=true;while(queue){const q=queue;queue=null;await go(q)}busy=false};
const el=(t,p,x)=>{const e=document.createElement(t);if(x!=null)e.textContent=x;p.append(e);return e};
const build=()=>{
 st.joints.forEach((j,i)=>{
  const d=el('div',$('s'));d.className='j';const l=el('label',d,j.name);l.htmlFor='j'+i;j.o=el('output',d);
  const r=el('input',d);r.type='range';r.id='j'+i;r.min=j.lo;r.max=j.hi;r.oninput=()=>live('set?j='+i+'&v='+r.value);
  el('small',d,j.less);el('small',d,j.more);
  const t=el('div',$('t'));t.className='t';el('span',t,j.name);const v=el('output',t);v.id='t'+i;
  for(const[a,b]of[['\u2212',-1],['+',1]]){const k=el('button',t,a);k.setAttribute('aria-label',j.name+(b<0?' less':' more'));k.onclick=()=>go('trim?j='+i+'&d='+b)}
  const f=el('button',t,'Flip');f.id='f'+i;f.onclick=()=>{if(st.awake){$('n').textContent='Put the arm to sleep before you flip a joint.';return}go('flip?j='+i)}
 });
 st.hands.forEach((h,a)=>{
  const f=el('form',$('h'));f.className='row xyz';
  ['Right','Forward','Height'].forEach((n,k)=>{const l=el('label',f,n);const i=el('input',l);i.type='number';i.id='h'+a+k;i.value=Math.round(h[k])});
  const b=el('button',f,'Move');b.type='submit';
  f.onsubmit=e=>{e.preventDefault();go('reach?arm='+a+'&x='+$('h'+a+0).value+'&y='+$('h'+a+1).value+'&z='+$('h'+a+2).value)};
  const p=el('p',$('h'));p.id='at'+a;
 });
}
const draw=s=>{
 const first=!st;st=s;if(first)build();
 $('n').textContent=s.note||'Awake.';$('w').textContent=s.awake?'Sleep':'Wake up';$('w').className=s.awake?'':'on';$('c').textContent=$('c2').textContent=s.poses;
 $('g').textContent='Desk and base check: '+(s.guard?'on':'off');$('g').className=s.guard?'on':'';
 $('gt').textContent=s.guard?'The arm stops before it reaches the desk or its own base.':'Nothing stops the arm now. If a joint pushes against something, back it off right away.';
 s.joints.forEach((j,i)=>{const r=$('j'+i);r.previousSibling.textContent=Math.round(j.now)+'\u00b0';if(document.activeElement!==r||!busy)r.value=j.to;
  $('t'+i).textContent=j.trim+'\u00b0';$('f'+i).className=j.flip?'on':''});
 pic();
 s.hands.forEach((h,a)=>$('at'+a).textContent='The hand is now at right '+Math.round(h[0])+', forward '+Math.round(h[1])+', height '+Math.round(h[2])+'.');
}
const tab=n=>{if(!['move','poses','log','set'].includes(n))n='move';for(const b of document.querySelectorAll('[data-tab]')){const me=b.dataset.tab==n;$(b.dataset.tab).hidden=!me;b.className=me?'on':'';if(me)b.setAttribute('aria-current','page');else b.removeAttribute('aria-current')}
 if(n=='log')$('lg2').scrollTop=$('lg2').scrollHeight;try{localStorage.tab=n}catch(e){}};
for(const b of document.querySelectorAll('[data-tab]'))b.onclick=()=>tab(b.dataset.tab);
let t0;try{t0=localStorage.tab}catch(e){}tab(t0);
$('w').onclick=()=>go(st&&st.awake?'sleep':'wake');
$('g').onclick=()=>go('guard?on='+(st&&st.guard?0:1));
document.querySelectorAll('[data-go]').forEach(b=>b.onclick=()=>go(b.dataset.go));
$('p').onchange=e=>go('pace?v='+e.target.value);
// ---- The picture. Sizes are millimetres, the same as in kinematics.h. ----
let drag=null,view='h',shape=null;const all=q=>[...document.querySelectorAll(q)],cap=(v,a,b)=>Math.min(b,Math.max(a,v)),R=Math.PI/180;
const mode=m=>{view=m;$('pic').hidden=m=='s'||m=='d';$('steer').hidden=m!='d';$('s').hidden=m!='s';for(const i of['hb','hs','ht','zs','zt'])$(i).style.display=m=='h'?'':'none';
 $('tip').textContent=m=='h'?'Drag the blue ring to move the hand. Green is where it can reach.':'Drag a part to move it.';for(const k of['d','h','p']){const b=$('m'+k);b.className=k==m?'on':'';b.setAttribute('aria-pressed',k==m)}try{localStorage.view2=m}catch(e){}if(st)pic()};
const put=(k,q)=>{$(k+'1').setAttribute('transform','translate(0,81.4) rotate('+q[1]+')');$(k+'2').setAttribute('transform','translate(60,0) rotate('+q[2]+')');$(k+'3').setAttribute('transform','translate(50,0) rotate('+q[3]+')')};
const bar=(id,a,b)=>{$(id).setAttribute('y',Math.min(a,b));$(id).setAttribute('height',Math.abs(a-b))};
const pic=()=>{
 const q=aimed(),n=st.joints.map(j=>j.now);
 $('gp').textContent='Grip: '+Math.round(q[3])+'\u00b0 (0 is shut). Grab: '+st.grip[0]+'\u00b0, let go: '+st.grip[1]+'\u00b0. If the claw buzzes, press Looser.';
 if(view=='h'){
  const[r,z]=hand(q),t=q[0]*R,S=12.25;$('hs').setAttribute('transform','translate('+-r+','+-z+')');
  $('ht').setAttribute('transform','translate('+(r*Math.sin(t)+S*Math.cos(t))+','+(r*Math.cos(t)-S*Math.sin(t))+')');
  for(const i of['hs','ht'])$(i).setAttribute('class','h'+(drag&&drag.hand?' on':''));
  zones(z);
 }
 put('a',q);put('b',n);
 $('ghost').style.display=st.awake&&[1,2,3].some(i=>Math.abs(q[i]-n[i])>1.5)?'':'none';
 $('ta').setAttribute('transform','rotate('+-q[0]+')');$('tb').setAttribute('transform','rotate('+-n[0]+')');
 $('tb').style.display=st.awake&&Math.abs(q[0]-n[0])>1.5?'':'none';
 const e=60*Math.cos(q[1]*R),c=Math.cos((q[1]+q[2])*R);bar('tu',-10,e+14*Math.cos(q[1]*R));bar('tf',e-10*c,e+92*c);
 $('pic').className=st.awake?'':'off';
 if(!$('r').children.length)st.joints.forEach(j=>{const d=el('div',$('r'),j.name);d.className='c';el('b',d)});
 q.forEach((v,i)=>{const d=$('r').children[i];d.lastChild.textContent=Math.round(v)+'\u00b0';d.className=drag&&drag.j==i?'c on':'c'});
 all('.d').forEach(g=>{const i=+g.dataset.j,j=st.joints[i];g.classList.toggle('on',!!drag&&drag.j==i);
  const a={tabindex:0,role:'slider','aria-label':j.name,'aria-valuemin':j.lo,'aria-valuemax':j.hi,'aria-valuenow':Math.round(q[i])};for(const k in a)g.setAttribute(k,a[k])});
};
// ---- The hand. The same sums as bend(), handFromSide() and clearance() in kinematics.h. ----
const hand=q=>{const a=q[1]*R,b=a+q[2]*R;return[60*Math.cos(a)+82*Math.cos(b)+4.45*Math.sin(b),81.4+60*Math.sin(a)+82*Math.sin(b)-4.45*Math.cos(b)]};
const bend=(r,z)=>{
 const h=z-81.4,l=Math.hypot(82,4.45),c=(r*r+h*h-3600-l*l)/(120*l);if(c>1||c<-1)return null;
 const w=-Math.acos(c),s=(Math.atan2(h,r)-Math.atan2(l*Math.sin(w),60+l*Math.cos(w)))/R,e=(w+Math.atan2(4.45,82))/R,J=st.joints;
 return s>=J[1].lo&&s<=J[1].hi&&e>=J[2].lo&&e<=J[2].hi?[s,e]:null;
};
const gap=(s,e)=>{
 const a=s*R,b=a+e*R;let g=999;
 for(const[f,,u,k]of shape.upper)g=Math.min(g,81.4+f*Math.sin(a)+u*Math.cos(a)-k);
 for(const[f,u]of shape.desk)g=Math.min(g,81.4+60*Math.sin(a)+f*Math.sin(b)+u*Math.cos(b));
 for(const[f,y,u,k]of shape.fore){
  const o=Math.hypot(60*Math.cos(a)+f*Math.cos(b)-u*Math.sin(b),y),z=81.4+60*Math.sin(a)+f*Math.sin(b)+u*Math.cos(b);
  g=Math.min(g,Math.max(((o-64)*45+(z-3)*36)/Math.hypot(36,45),o-64,z-48)-k);
 }
 return g;
};
const can=(r,z)=>{const b=bend(r,z);return!!b&&(!st.guard||!shape||gap(b[0],b[1])>=shape.keep+1)};
// The green areas: every spot in a 3 mm grid that the hand can reach.
let spots=[],zoneKey='',zoneTop='';
const zones=z=>{
 const key=st.guard+' '+!!shape;
 if(key!=zoneKey){
  zoneKey=key;zoneTop='';spots=[];let d='';
  for(let h=0;h<235;h+=3){let a=null;for(let r=-120;r<=153;r+=3){const ok=r<153&&can(r,h);if(ok){spots.push([r,h]);if(a==null)a=r}else if(a!=null){d+='M'+-a+','+-(h-1.5)+'H'+-(r-3)+'V'+-(h+1.5)+'H'+-a+'Z';a=null}}}
  $('zs').setAttribute('d',d);
 }
 const k=key+Math.round(z/2);if(k==zoneTop)return;zoneTop=k;
 let a=null,d='';const J=st.joints[0],P=(r,t)=>(r*Math.sin(t*R)+12.25*Math.cos(t*R)).toFixed(1)+','+(r*Math.cos(t*R)-12.25*Math.sin(t*R)).toFixed(1);
 for(let r=0;r<=154;r+=2){const ok=r<154&&can(r,z);if(ok&&a==null)a=r;if(!ok&&a!=null){const p=[];for(let t=J.lo;t<=J.hi;t+=5)p.push(P(r-2,t));for(let t=J.hi;t>=J.lo;t-=5)p.push(P(a,t));d+='M'+p.join('L')+'Z';a=null}}
 $('zt').setAttribute('d',d);
};
// The reachable spot nearest to r, z.
const near=(r,z)=>{
 if(can(r,z))return[r,z];
 let b=null,m=1e9;for(const[x,y]of spots){const d=(x-r)**2+(y-z)**2;if(d<m){m=d;b=[x,y]}}
 if(!b)return null;
 for(let i=0,s=.5;i<6;i++,s/=2){const x=b[0]+(r-b[0])*s,y=b[1]+(z-b[1])*s;if(can(x,y))b=[x,y]}
 return b;
};
// Where every joint is headed.
const aimed=()=>{
 const q=st.joints.map((j,i)=>drag&&drag.j==i?drag.v:j.to),g=drag&&drag.hand||st.goal;
 if(g){const b=bend(g[0],g[1]);if(b){q[1]=b[0];q[2]=b[1]}}
 if(drag&&drag.hand)q[0]=drag.t;return q;
};
const toHand=(p,t)=>live('hand?r='+p[0].toFixed(1)+'&z='+p[1].toFixed(1)+(t==null?'':'&t='+t.toFixed(1)));
const spot=(v,e)=>{const p=new DOMPoint(e.clientX,e.clientY).matrixTransform($(v).getScreenCTM().inverse());return[p.x,p.y]};
const startHand=(g,v,e)=>{
 const q=aimed(),h=hand(q),p=spot(v,e),t=q[0]*R,at=v=='side'?[-h[0],-h[1]]:[h[0]*Math.sin(t)+12.25*Math.cos(t),h[0]*Math.cos(t)-12.25*Math.sin(t)];
 g.setPointerCapture(e.pointerId);drag={hand:h,t:q[0],v:v,off:[at[0]-p[0],at[1]-p[1]],z:h[1],id:e.pointerId};pic();
};
const moveHand=e=>{
 const p=spot(drag.v,e),x=p[0]+drag.off[0],y=p[1]+drag.off[1];let h;
 if(drag.v=='side')h=near(-x,-y);
 else{
  const r=Math.sqrt(Math.max(1,x*x+y*y-150)),t=(Math.atan2(x,y)-Math.atan2(12.25,r))/R;
  let b=null;for(let k=0;k<=150;k++){if(can(r+k,drag.z)){b=r+k;break}if(can(r-k,drag.z)){b=r-k;break}}
  if(b==null)return;h=[b,drag.z];drag.t=cap(t,st.joints[0].lo,st.joints[0].hi);
 }
 if(!h)return;drag.hand=h;toHand(h,drag.v=='top'?drag.t:null);pic();
};
const nudge=(dr,dz)=>{
 if(!st||!st.awake){$('n').textContent='Press Wake up first.';return}
 const h=hand(aimed());let b=null;
 for(let k=1;k>0&&!b;k-=.1)if(can(h[0]+dr*k,h[1]+dz*k))b=[h[0]+dr*k,h[1]+dz*k];
 if(!b&&!can(h[0],h[1]))b=near(h[0]+dr,h[1]+dz);
 if(!b){$('n').textContent='That is as far as it goes this way.';return}
 st.goal=b;pic();toHand(b);
};
// Tighter and Looser move the claw a little. Grab and Let go jump to the two values you saved.
const grip=d=>{
 if(!st||!st.awake){$('n').textContent='Press Wake up first.';return}
 const j=st.joints[3],v=cap(Math.round(j.to)+d,j.lo,j.hi);j.to=v;pic();go('grab?v='+v);
};
for(const[i,k]of[['gr',0],['lg',1]])$(i).onclick=()=>grip(st?st.grip[k]-st.joints[3].to:0);
for(const[i,k]of[['savg',0],['savl',1]])$(i).onclick=()=>go('grip?k='+k);
// A tap does one step, holding keeps going. Lift and Lower move 10 mm a step.
for(const[i,step]of[['tight',()=>grip(-3)],['loose',()=>grip(3)],['up',()=>nudge(0,10)],['dn',()=>nudge(0,-10)]]){
 const b=$(i);let w=null;const off=()=>{clearInterval(w);w=null};
 b.onpointerdown=e=>{if(e.button)return;b.setPointerCapture(e.pointerId);step();off();w=setInterval(step,250)};
 b.onpointerup=b.onpointercancel=b.onlostpointercapture=off;b.oncontextmenu=e=>e.preventDefault();
 b.onclick=e=>{if(!e.detail)step()};
}
fetch('/shape').then(r=>r.json()).then(s=>{shape=s;if(st)pic()}).catch(()=>{});
// The direction of your finger, in degrees, seen from the joint that you're turning.
const aim=(j,ev)=>{
 const v=$(j?'side':'top'),p=new DOMPoint(ev.clientX,ev.clientY).matrixTransform(v.getScreenCTM().inverse());
 if(!j)return Math.atan2(p.x,p.y)/R;
 const a=st.joints[1].to*R,b=a+st.joints[2].to*R;let x=0,y=81.4;
 if(j>1){x+=60*Math.cos(a);y+=60*Math.sin(a)}
 if(j>2){x+=50*Math.cos(b);y+=50*Math.sin(b)}
 return Math.atan2(-p.y-y,-p.x-x)/R;
};
const send=(j,v)=>live('set?j='+j+'&v='+Math.round(v));
const endDrag=j=>{if(drag.hand){st.goal=drag.hand;st.joints[0].to=drag.t}else st.joints[j].to=drag.v;drag=null;pic()};
for(const[i,v]of[['hs','side'],['ht','top']]){
 const g=$(i);
 g.onpointerdown=e=>{if(!st||drag||e.button)return;if(!st.awake){$('n').textContent='Press Wake up first.';return}startHand(g,v,e)};
 g.onpointermove=e=>{if(drag&&drag.id==e.pointerId)moveHand(e)};
 g.onpointerup=g.onpointercancel=e=>{if(drag&&drag.id==e.pointerId)endDrag(0)};
}
$('hs').onkeydown=e=>{const s={ArrowUp:[0,3],ArrowDown:[0,-3],ArrowLeft:[3,0],ArrowRight:[-3,0]}[e.key];if(s){e.preventDefault();nudge(s[0],s[1])}};
all('.d').forEach(g=>{
 const j=+g.dataset.j;
 g.onpointerdown=e=>{
  if(!st||drag||e.button)return;
  if(!st.awake){$('n').textContent='Press Wake up first.';return}
  if(view=='h'&&(j||!e.target.classList.contains('knob')))return startHand(g,j?'side':'top',e);
  g.setPointerCapture(e.pointerId);const v=st.joints[j].to;drag={j,v,raw:v,last:aim(j,e),id:e.pointerId};pic();
 };
 g.onpointermove=e=>{
  if(!drag||drag.id!=e.pointerId)return;
  if(drag.hand)return moveHand(e);
  const a=aim(j,e);let d=a-drag.last;d-=360*Math.round(d/360);drag.last=a;drag.raw+=d;
  const v=Math.round(cap(drag.raw,st.joints[j].lo,st.joints[j].hi));
  if(v!=drag.v){drag.v=v;send(j,v)}pic();
 };
 g.onpointerup=g.onpointercancel=e=>{if(drag&&drag.id==e.pointerId){endDrag(j)}};
 g.onkeydown=e=>{
  const s={ArrowUp:1,ArrowRight:1,ArrowDown:-1,ArrowLeft:-1}[e.key];if(!s||!st||!st.awake)return;
  e.preventDefault();const k=st.joints[j];k.to=cap(k.to+2*s,k.lo,k.hi);pic();send(j,k.to);
 };
});
$('md').onclick=()=>mode('d');$('mh').onclick=()=>mode('h');$('mp').onclick=()=>mode('p');
let m0;try{m0=localStorage.view2}catch(e){}mode(['d','h','p'].includes(m0)?m0:'d');
// Asks more often while the arm is moving, so that the picture keeps up.
const tick=async()=>{if(!busy)await go('state');setTimeout(tick,st&&st.joints.some(j=>Math.abs(j.now-j.to)>1)||st&&st.goal?150:700)};
tick();
// ---- Live messages. While paused, the board keeps the lines and they arrive when you go on. ----
let seen=0,paused=false;
const logs=async()=>{
 if(!paused&&!document.hidden)try{
  const s=await(await fetch('/log?since='+seen)).json(),b=$('lg2'),end=b.scrollHeight-b.scrollTop-b.clientHeight<30;
  if(s.next<seen)el('div',b,'The board restarted.');
  s.lines.forEach(([at,x])=>{const d=el('div',b);el('span',d,new Date(Date.now()-s.now+at).toLocaleTimeString());el('b',d,x).style.fontWeight=400});
  seen=s.next;while(b.children.length>300)b.firstChild.remove();if(end&&s.lines.length)b.scrollTop=b.scrollHeight;
 }catch(e){}
 setTimeout(logs,1000);
};
$('ps').onclick=()=>{paused=!paused;$('ps').textContent=paused?'Go on':'Pause';$('ps').className=paused?'on':''};
logs();
// ---- Steering in 3D: thumb pads or fingers on the picture. ----
{
const box=$('steer'),cv=$('s3cv');let kind='pad',T=null,shown=null,last=0,sent=0,dirty=false;
const sticks=[[0,0],[0,0]],pts=new Map();
const awake=()=>st&&st.awake;
const sync=()=>{const q=aimed(),h=hand(q);T={t:q[0],r:h[0],z:h[1]}};
// Move toward the asked spot as far as the arm can go, then remember to send it.
const move=(t,r,z)=>{
 const J=st.joints[0],line=(r1,z1)=>{if(can(r1,z1)){T.r=r1;T.z=z1;return}const r0=T.r,z0=T.z;if(!can(r0,z0))return;let lo=0,hi=1;for(let i=0;i<8;i++){const m=(lo+hi)/2;can(r0+(r1-r0)*m,z0+(z1-z0)*m)?lo=m:hi=m}T.r=r0+(r1-r0)*lo;T.z=z0+(z1-z0)*lo};
 if(!can(T.r,T.z)){const p=near(r,z);if(p){T.r=p[0];T.z=p[1]}}
 else{line(r,z);if(Math.abs(T.z-z)>.5)line(T.r,z);if(Math.abs(T.r-r)>.5)line(r,T.z)}
 T.t=cap(t,J.lo,J.hi);dirty=true;
};
const xy=(t,r)=>[r*Math.sin(t*R)+12.25*Math.cos(t*R),r*Math.cos(t*R)-12.25*Math.sin(t*R)];
// x is to your right and y is toward you, as you face the arm.
const moveXY=(x,y,z)=>{const r=Math.sqrt(Math.max(1,x*x+y*y-150));move(y>1?(Math.atan2(x,y)-Math.atan2(12.25,r))/R:x<0?-180:180,r,z)};
const begin=()=>{if(!awake()){$('s3st').textContent='Press Wake up first.';return false}sync();return true};
const fit=(c,g)=>{const d=devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;if(c.width!==Math.round(w*d)||c.height!==Math.round(h*d)){c.width=w*d;c.height=h*d}g.setTransform(d,0,0,d,0,0);g.clearRect(0,0,w,h);return[w,h]};
const g=cv.getContext('2d'),EL=26*R;let S=1,ox=0,oy=0;
const P=(x,y,z)=>[ox+x*S,oy-(z*Math.cos(EL)-y*Math.sin(EL))*S];
const path=a=>{g.beginPath();a.forEach((p,i)=>i?g.lineTo(...p):g.moveTo(...p))};
const bar=(a,b,w)=>{g.lineCap='round';for(const[c,k]of[['#55585d',w*S+3],['#f6f6f4',w*S]]){g.strokeStyle=c;g.lineWidth=k;path([a,b]);g.stroke()}};
const ring=(c,x,y,z,r,pt)=>{c.beginPath();for(let i=0;i<=36;i++){const a=i/36*Math.PI*2,p=pt(x+r*Math.cos(a),y+r*Math.sin(a),z);i?c.lineTo(...p):c.moveTo(...p)}};
const reachAt=z=>{let lo=null,hi=null;for(let r=0;r<=156;r+=3)if(can(r,z)){if(lo===null)lo=r;hi=r}return lo===null?null:[lo,hi]};
const band=(c,b,pt)=>{if(!b)return;const J=st.joints[0];c.beginPath();for(let t=J.lo;t<=J.hi;t+=5)c.lineTo(...pt(...xy(t,b[1])));for(let t=J.hi;t>=J.lo;t-=5)c.lineTo(...pt(...xy(t,b[0])));c.closePath();c.fillStyle='#cdebd3';c.fill()};
const draw3=(q,want)=>{
 const[W,H]=fit(cv,g);S=Math.min(W/290,H/220);ox=W/2;oy=H/2+(68*Math.cos(EL)-45*Math.sin(EL))*S;
 g.strokeStyle='#e1e3e6';g.lineWidth=1;for(let x=-140;x<=140;x+=35){path([P(x,-35,0),P(x,140,0)]);g.stroke()}for(let y=-35;y<=140;y+=35){path([P(-140,y,0),P(140,y,0)]);g.stroke()}
 const b=reachAt(want.z);band(g,b,(x,y)=>P(x,y,0));
 const disc=(z,r,f)=>{ring(g,0,0,z,r,P);g.fillStyle=f;g.fill();g.strokeStyle='#163d99';g.lineWidth=1.5;g.stroke()};
 disc(0,60,'#1d4fc4');disc(30,34,'#2a62dd');disc(48,28,'#f6f6f4');
 const t=q[0]*R,at=(r,z,s)=>P(r*Math.sin(t)+s*Math.cos(t),r*Math.cos(t)-s*Math.sin(t),z),a=q[1]*R,f=a+q[2]*R;
 const sh=[0,81.4],elb=[60*Math.cos(a),81.4+60*Math.sin(a)],wr=[elb[0]+55*Math.cos(f),elb[1]+55*Math.sin(f)],tip=hand(q),o=2+q[3]*.28;
 bar(at(0,50,0),at(...sh,0),22);bar(at(...sh,0),at(...elb,0),16);bar(at(...elb,6),at(...wr,6),13);
 for(const p of[sh,elb]){g.beginPath();g.arc(...at(...p,0),4.5*S,0,7);g.fillStyle='#26272a';g.fill()}
 const k=[tip[0]-7*Math.cos(f),tip[1]-7*Math.sin(f)],e=[tip[0]+7*Math.cos(f),tip[1]+7*Math.sin(f)];
 for(const s of[-1,1]){bar(at(...wr,12.25),at(...k,12.25+s*(o+3)),5);bar(at(...k,12.25+s*(o+3)),at(...e,12.25+s*o),4)}
 // Where you asked the hand to go, and its spot on the desk.
 const[x,y]=xy(want.t,want.r),top=P(x,y,want.z),floor=P(x,y,0);
 g.strokeStyle='#0b57d0';g.lineWidth=2;ring(g,x,y,0,12,P);g.stroke();g.setLineDash([5,4]);path([top,floor]);g.stroke();g.setLineDash([]);
 g.beginPath();g.arc(...top,7,0,7);g.lineWidth=3;g.stroke();
};
const frame=now=>{
 if(box.hidden){last=0;return}
 const dt=Math.min(.05,(now-last)/1000||0);last=now;
 if(st&&cv.clientWidth){
  const[[tx,ty],[cx,cy]]=sticks;
  if(kind=='pad'&&awake()&&T&&(tx||ty||cy))move(T.t+tx*Math.abs(tx)*55*dt,T.r+ty*Math.abs(ty)*45*dt,T.z+cy*Math.abs(cy)*45*dt);
  if(dirty&&now-sent>90){dirty=false;sent=now;st.goal=[T.r,T.z];st.joints[0].to=T.t;toHand([T.r,T.z],T.t)}
  if(!shown)shown=st.joints.map(j=>j.now);else shown=shown.map((v,i)=>v+(st.joints[i].now-v)*Math.min(1,dt*14));
  const q=aimed(),h=hand(q),held=pts.size||sticks.some(s=>s[0]||s[1]),want=held&&T?T:{t:q[0],r:h[0],z:h[1]};
  draw3(shown,want);
  $('s3w').textContent=st.awake?'Sleep':'Wake up';
  $('s3st').textContent=(st.note||(st.awake?'Height '+Math.round(want.z)+' mm, reach '+Math.round(want.r)+' mm, grip '+Math.round(st.joints[3].to)+'\u00b0.':'Asleep. Press Wake up.'))+(kind=='fin'?' Drag to move, two fingers to reach (spread) and turn (twist).':'');
 }
 requestAnimationFrame(frame);
};
const setKind=k=>{kind=k;sticks[0]=[0,0];sticks[1]=[0,0];pts.clear();box.className=k;
 box.querySelectorAll('[data-m]').forEach(b=>b.classList.toggle('on',b.dataset.m==k));
 box.querySelectorAll('[data-for]').forEach(e=>e.hidden=e.dataset.for!=k);try{localStorage.steer2=k}catch(e){}};
box.querySelectorAll('[data-m]').forEach(b=>b.onclick=()=>setKind(b.dataset.m));
let k0;try{k0=localStorage.steer2}catch(e){}setKind(['pad','fin'].includes(k0)?k0:'fin');
['s3s1','s3s2'].forEach((id,i)=>{const s=$(id),knob=s.querySelector('i');let on=null,claw=null;
 const put=e=>{const r=s.getBoundingClientRect();let x=(e.clientX-r.left-64)/46,y=(e.clientY-r.top-64)/46;const l=Math.max(1,Math.hypot(x,y));x/=l;y/=l;knob.style.transform='translate('+x*39+'px,'+y*39+'px)';
  // Only a clear push counts, so turning doesn't creep into reaching.
  sticks[i]=[Math.abs(x)>.25?x:0,Math.abs(y)>.25?-y:0]};
 const off=()=>{on=null;sticks[i]=[0,0];knob.style.transform='';clearInterval(claw);claw=null};
 s.onpointerdown=e=>{if(on!==null||!begin())return;on=e.pointerId;s.setPointerCapture(on);put(e);if(i)claw=setInterval(()=>{const x=sticks[1][0];if(Math.abs(x)>.6)grip(x<0?-2:2)},200)};
 s.onpointermove=e=>{if(e.pointerId===on)put(e)};s.onpointerup=s.onpointercancel=s.onlostpointercapture=e=>{if(e.pointerId===on)off()}});
const two=()=>{const[a,b]=[...pts.values()];return{d:Math.hypot(b.x-a.x,b.y-a.y),a:Math.atan2(b.y-a.y,b.x-a.x)}};
cv.onpointerdown=e=>{if(kind!='fin'||pts.size>1||!begin()&&!pts.size)return;cv.setPointerCapture(e.pointerId);pts.set(e.pointerId,{x:e.clientX,y:e.clientY})};
cv.onpointermove=e=>{const p=pts.get(e.pointerId);if(!p||!T)return;const dx=(e.clientX-p.x)/S,dy=(e.clientY-p.y)/S,was=pts.size>1&&two();p.x=e.clientX;p.y=e.clientY;
 if(was){const n=two();let da=n.a-was.a;da=Math.atan2(Math.sin(da),Math.cos(da));move(T.t+da/R,T.r+(n.d-was.d)*.6,T.z)}
 else{const[x,y]=xy(T.t,T.r);moveXY(x+dx,y,T.z-dy/Math.cos(EL))}};
cv.onpointerup=cv.onpointercancel=cv.onlostpointercapture=e=>pts.delete(e.pointerId);
cv.addEventListener('wheel',e=>{if(kind!='fin')return;e.preventDefault();if(begin())move(T.t,T.r-e.deltaY*.25,T.z)},{passive:false});
$('s3back').onclick=()=>mode('h');
$('s3sg').onclick=()=>$('savg').onclick();$('s3sl').onclick=()=>$('savl').onclick();
$('s3w').onclick=()=>go(awake()?'sleep':'wake');
$('s3gr').onclick=()=>$('gr').onclick();$('s3lg').onclick=()=>$('lg').onclick();
for(const[i,d]of[['s3ti',-3],['s3lo',3]]){const b=$(i);let w=null;const off=()=>{clearInterval(w);w=null};
 b.onpointerdown=e=>{b.setPointerCapture(e.pointerId);grip(d);off();w=setInterval(()=>grip(d),250)};b.onpointerup=b.onpointercancel=b.onlostpointercapture=off;b.onclick=e=>{if(!e.detail)grip(d)}}
new MutationObserver(()=>{if(!box.hidden&&!last){shown=null;last=1;requestAnimationFrame(frame)}}).observe(box,{attributes:true,attributeFilter:['hidden']});
if(!box.hidden){last=1;requestAnimationFrame(frame)}
}
</script></body></html>)html";

// The claw angles the Grab and Let go buttons jump to. Kept on the board, so phone and Mac agree.
int grip[2] = { 20, 40 };

void sendState() {
  xSemaphoreTake(lock, portMAX_DELAY);
  String s = "{\"awake\":";
  s += awake ? "true" : "false";
  s += ",\"guard\":";
  s += guard ? "true" : "false";
  s += ",\"grip\":[" + String(grip[0]) + "," + String(grip[1]) + "]";
  s += ",\"note\":\"" + note + "\",\"poses\":" + String(saved.count) + ",\"joints\":[";
  for (int j = 0; j < JOINTS; j++) {
    if (j) s += ',';
    s += "{\"name\":\"" + String(J[j].name) + "\",\"lo\":" + String(J[j].lo, 0) + ",\"hi\":" + String(J[j].hi, 0)
       + ",\"less\":\"" + J[j].less + "\",\"more\":\"" + J[j].more
       + "\",\"now\":" + String(now[j], 1) + ",\"to\":" + String(target[j], 1)
       + ",\"trim\":" + String(trimDeg[j], 0) + ",\"flip\":" + (flipped[j] ? "true" : "false") + "}";
  }
  s += "]";
  if (straight) s += ",\"goal\":[" + String(goalR, 1) + "," + String(goalZ, 1) + "]";
  s += ",\"hands\":[";
  const Vec h = handAt(now);
  s += "[" + String(h.x, 1) + "," + String(h.y, 1) + "," + String(h.z, 1) + "]";
  s += "]}";
  xSemaphoreGive(lock);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", s);
}

// The messages from number "since" on.
void sendLog() {
  uint32_t from = strtoul(server.arg("since").c_str(), NULL, 10);
  if (from > lineCount) from = 0;                   // the board has restarted
  if (lineCount - from > LOG_LINES) from = lineCount - LOG_LINES;
  String s = "{\"next\":" + String(lineCount) + ",\"from\":" + String(from) + ",\"now\":" + String(millis()) + ",\"lines\":[";
  for (uint32_t i = from; i < lineCount; i++) {
    const Line& l = lines[i % LOG_LINES];
    if (i > from) s += ',';
    s += "[" + String(l.at) + ",\"" + l.text + "\"]";
  }
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", s + "]}");
}

int jointArg() {
  const int j = server.arg("j").toInt();
  return server.hasArg("j") && j >= 0 && j < JOINTS ? j : -1;
}

void handleSet() {
  const int j = jointArg();
  xSemaphoreTake(lock, portMAX_DELAY);
  playing = NOTHING;
  if (!awake) note = "Press Wake up first.";
  else if (j >= 0) {
    if (j == SHOULDER || j == ELBOW) straight = false;
    target[j] = constrain(server.arg("v").toFloat(), J[j].lo, J[j].hi);
    limitSpeed[j] = SPEED;
    note = "";
  }
  xSemaphoreGive(lock);
  sendState();
}

void handleReach() {
  const Vec p = { server.arg("x").toFloat(), server.arg("y").toFloat(), server.arg("z").toFloat() };
  float angle[3], pose[JOINTS];
  xSemaphoreTake(lock, portMAX_DELAY);
  playing = NOTHING;
  memcpy(pose, target, sizeof(pose));
  bool ok = reach(p, angle);
  for (int i = 0; ok && i < 3; i++) {
    ok = angle[i] >= J[i].lo && angle[i] <= J[i].hi;
    pose[i] = angle[i];
  }
  if (!awake) note = "Press Wake up first.";
  else if (!ok) note = "The hand can't get there.";
  else if (guard && clearance(pose) < KEEP_AWAY) note = deskGap(pose) < KEEP_AWAY ? "The arm would touch the desk there." : "The arm would touch its own base there.";
  else {
    goTo(pose, pace);
    note = "Turn " + String(angle[0], 0) + ", shoulder " + String(angle[1], 0) + ", elbow " + String(angle[2], 0) + " degrees.";
  }
  xSemaphoreGive(lock);
  sendState();
}

// Drag the hand: r and z from the side, and t to turn the base with it.
void handleHand() {
  const float r = server.arg("r").toFloat(), z = server.arg("z").toFloat();
  float pose[JOINTS];
  xSemaphoreTake(lock, portMAX_DELAY);
  playing = NOTHING;
  memcpy(pose, target, sizeof(pose));
  const bool ok = bend(r, z, pose[SHOULDER], pose[ELBOW]) && inRange(SHOULDER, pose[SHOULDER]) && inRange(ELBOW, pose[ELBOW]);
  if (!awake) note = "Press Wake up first.";
  else if (!ok) note = "The hand can't get there.";
  else if (guard && clearance(pose) < KEEP_AWAY) note = deskGap(pose) < KEEP_AWAY ? "The arm would touch the desk there." : "The arm would touch its own base there.";
  else {
    if (!straight) handFromSide(target, wayR, wayZ);
    goalR = r;
    goalZ = z;
    straight = true;
    if (server.hasArg("t")) {
      target[TURN] = constrain(server.arg("t").toFloat(), J[TURN].lo, J[TURN].hi);
      limitSpeed[TURN] = SPEED;
    }
    note = "";
  }
  xSemaphoreGive(lock);
  sendState();
}

// Moves only the claw, slowly.
void handleGrip() {
  xSemaphoreTake(lock, portMAX_DELAY);
  int k = server.arg("k").toInt() == 1 ? 1 : 0;
  if (!awake) note = "Press Wake up first.";
  else {
    grip[k] = lroundf(target[CLAW]);
    flash.putBytes("grip", grip, sizeof(grip));
    note = String(k ? "Let go" : "Grab") + " saved at " + String(grip[k]) + " degrees.";
  }
  xSemaphoreGive(lock);
  sendState();
}

void handleGrab() {
  xSemaphoreTake(lock, portMAX_DELAY);
  playing = NOTHING;
  if (!awake) note = "Press Wake up first.";
  else {
    target[CLAW] = constrain(server.arg("v").toFloat(), J[CLAW].lo, J[CLAW].hi);
    limitSpeed[CLAW] = GRAB_SPEED;
    note = "";
  }
  xSemaphoreGive(lock);
  sendState();
}

// Adds a list of numbers from kinematics.h to a JSON text.
void addNumbers(String& s, const char* name, const float* v, int rows, int columns) {
  s += String(",\"") + name + "\":[";
  for (int i = 0; i < rows; i++) {
    s += i ? ",[" : "[";
    for (int k = 0; k < columns; k++) { if (k) s += ','; s += String(v[i * columns + k], 1); }
    s += ']';
  }
  s += ']';
}

// The arm's size and shape, so that the page can color where the hand can go.
void sendShape() {
  String s = "{\"keep\":" + String(KEEP_AWAY, 1);
  addNumbers(s, "upper", &UPPER_BALLS[0][0], sizeof(UPPER_BALLS) / sizeof(UPPER_BALLS[0]), 4);
  addNumbers(s, "fore", &FOREARM_BALLS[0][0], sizeof(FOREARM_BALLS) / sizeof(FOREARM_BALLS[0]), 4);
  addNumbers(s, "desk", &DESK_POINTS[0][0], sizeof(DESK_POINTS) / sizeof(DESK_POINTS[0]), 2);
  s += "}";
  server.send(200, "application/json", s);
}

void handlePlay() {
  const String n = server.arg("n");
  if (!awake) note = "Press Wake up first.";
  else if (n == "poses" && saved.count == 0) note = "Save a pose first.";
  else {
    xSemaphoreTake(lock, portMAX_DELAY);
    note = "Playing";
    xSemaphoreGive(lock);
    repeatPlay = server.arg("again") == "1";
    play(n == "wave" ? WAVING : n == "look" ? LOOKING : SAVED_POSES);
  }
  sendState();
}

void handleStop() {
  xSemaphoreTake(lock, portMAX_DELAY);
  playing = NOTHING;
  straight = false;
  memcpy(target, now, sizeof(target));
  note = "Stopped by you.";
  xSemaphoreGive(lock);
  sendState();
}

void handleAdjust(bool flip) {
  const int j = jointArg();
  xSemaphoreTake(lock, portMAX_DELAY);
  if (j >= 0 && flip && !awake) flipped[j] = !flipped[j];
  if (j >= 0 && !flip) trimDeg[j] = constrain(trimDeg[j] + server.arg("d").toFloat(), -30.0f, 30.0f);
  flash.putBytes("trim", trimDeg, sizeof(trimDeg));
  flash.putBytes("flip", flipped, sizeof(flipped));
  xSemaphoreGive(lock);
  sendState();
}

void savePoses() { flash.putBytes("poses", &saved, sizeof(saved)); }

// ---------- Wi-Fi ----------

// The ESP32 keeps the last network it joined, password included, in its own memory.
// Uploading new code doesn't erase it. So there's nothing to type here.
bool waitForWiFi(int seconds) {
  for (int i = 0; i < seconds * 4 && WiFi.status() != WL_CONNECTED; i++) { delay(250); Serial.print("."); }
  return WiFi.status() == WL_CONNECTED;
}

const char WIFI_PAGE[] = R"html(<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>Starter arm Wi-Fi</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
body{margin:0 auto;max-width:420px;padding:16px;font:17px system-ui,sans-serif;color:#111;background:#fff}
label{display:block;margin-bottom:12px}
input,button{display:block;width:100%;box-sizing:border-box;font:inherit;min-height:48px;padding:0 10px;border:1px solid #767676;border-radius:4px}
button{background:#0b57d0;border-color:#0b57d0;color:#fff}
</style></head><body>
<h1 style="font-size:22px">Put the arm on your Wi-Fi</h1>
<p>Use a 2.4 GHz network. The arm remembers it, so you only do this again if the network changes.</p>
<form method="post" action="/join"><label>Network name<input name="n" maxlength="32" required autocapitalize="none" autocorrect="off"></label>
<label>Password<input name="p" type="password" maxlength="63"></label><button>Save and connect</button></form>
</body></html>)html";

// Only if the saved network can't be found: the ESP32 makes its own network with a page
// that asks for yours. After three minutes it restarts and tries the saved one again.
void askForWiFi() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("Starter arm setup", "starterarm");
  Serial.println("\nNo Wi-Fi. On your phone, join \"Starter arm setup\" (password: starterarm),");
  Serial.println("then open http://192.168.4.1");
  server.on("/", [] { server.send(200, "text/html", WIFI_PAGE); });
  server.on("/join", HTTP_POST, [] {
    const String n = server.arg("n"), p = server.arg("p");
    server.send(200, "text/html", "<!doctype html><meta name=viewport content='width=device-width'><p style='font:17px system-ui'>Trying it now. Go back to your own Wi-Fi and open <a href='http://arm.local'>http://arm.local</a> in about 20 seconds. If \"Starter arm setup\" shows up again, the name or password was wrong.</p>");
    delay(500);
    WiFi.begin(n.c_str(), p.c_str());   // this also saves it
    waitForWiFi(15);
    ESP.restart();
  });
  server.begin();
  const uint32_t start = millis();
  while (millis() - start < 180000 || WiFi.softAPgetStationNum() > 0) { server.handleClient(); delay(2); }
  ESP.restart();
}

// ---------- Start and run ----------

void setup() {
  Serial.begin(115200);
  lock = xSemaphoreCreateMutex();
  for (int j = 0; j < JOINTS; j++) {
    now[j] = target[j] = J[j].home;
    limitSpeed[j] = SPEED;
  }
  // The board remembers its last pulses through an ESP32 restart, so switch them off first.
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  boardFound = boardBegin();
  say(boardFound ? "Servo board found." : "Servo board NOT found. Check GND, SCL, SDA and VCC.");
  if (!boardFound) note = "The servo board doesn't answer. Check its four wires: GND, SCL, SDA and VCC.";

  flash.begin("starter-arm");
  flash.getBytes("trim", trimDeg, sizeof(trimDeg));
  flash.getBytes("grip", grip, sizeof(grip));
  flash.getBytes("flip", flipped, sizeof(flipped));
  if (flash.getBytesLength("poses") == sizeof(saved)) flash.getBytes("poses", &saved, sizeof(saved));
  if (saved.count > MAX_POSES) saved.count = 0;

  xTaskCreate(motionTask, "motion", 6144, NULL, 2, NULL);

  WiFi.mode(WIFI_STA);
  WiFi.begin();                    // no name or password: use the saved ones
  WiFi.setSleep(false);
  if (!waitForWiFi(20)) askForWiFi();
  const String ip = WiFi.localIP().toString();
  MDNS.begin("arm");
#ifdef OTA_PASSWORD
  ArduinoOTA.setHostname("arm");
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.setMdnsEnabled(false);          // the line above already named the board
  ArduinoOTA.onStart([] { say("A Wi-Fi update is loading."); });
  ArduinoOTA.begin();
  say("Wi-Fi updates are on. The arm must be asleep to take one.");
#endif
  Serial.println();
  say("On Wi-Fi. Open http://" + ip + " or http://arm.local");
  say("Free memory: " + String(ESP.getFreeHeap() / 1024) + " KB");

  server.on("/", [] { server.send(200, "text/html", PAGE); });
  server.on("/state", sendState);
  server.on("/wake", [] { playing = NOTHING; wakeUp(); sendState(); });
  server.on("/sleep", [] {
    xSemaphoreTake(lock, portMAX_DELAY);
    playing = NOTHING;
    goToSleep();
    xSemaphoreGive(lock);
    sendState();
  });
  server.on("/set", handleSet);
  server.on("/reach", handleReach);
  server.on("/hand", handleHand);
  server.on("/grab", handleGrab);
  server.on("/grip", handleGrip);
  server.on("/shape", sendShape);
  server.on("/log", sendLog);
  server.on("/play", handlePlay);
  server.on("/stop", handleStop);
  server.on("/trim", [] { handleAdjust(false); });
  server.on("/flip", [] { handleAdjust(true); });
  server.on("/guard", [] {
    xSemaphoreTake(lock, portMAX_DELAY);
    guard = server.arg("on") != "0";
    note = guard ? "Desk and base check is on." : "Desk and base check is off.";
    xSemaphoreGive(lock);
    sendState();
  });
  server.on("/pace", [] { pace = constrain(server.arg("v").toFloat() / 100, 0.2f, 1.0f); sendState(); });
  server.on("/save", [] {
    if (saved.count < MAX_POSES) {
      xSemaphoreTake(lock, portMAX_DELAY);
      float* pose = saved.pose[saved.count++];
      memcpy(pose, target, sizeof(target));
      if (straight) bend(goalR, goalZ, pose[SHOULDER], pose[ELBOW]);   // still on its way: save where it's going
      xSemaphoreGive(lock);
      savePoses();
    } else note = "That's the most it can remember.";
    sendState();
  });
  server.on("/undo", [] { if (saved.count) { saved.count--; savePoses(); } sendState(); });
  server.on("/clear", [] { saved.count = 0; savePoses(); sendState(); });
  server.begin();
}

void loop() {
#ifdef OTA_PASSWORD
  if (!awake) ArduinoOTA.handle();           // never restart while the arm is holding something up
#endif
  server.handleClient();
  playTick();
  logTick();
}
