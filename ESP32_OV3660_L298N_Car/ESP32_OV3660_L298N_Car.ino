/*
 * ESP32 + OV3660 + L298N | LOW LATENCY PRIORITY DRIVE + MJPEG
 * Arduino ESP32 core 3.x | esp_camera.h (bundled with ESP32 core)
 *
 * Camera profile: AI Thinker compatible by default; change to WROVER below.
 * The OV3660 must be on a suitable powered DVP camera breakout/connector.
 *
 * L298N: IN1=12 IN2=13 IN3=14 IN4=15; install ENA + ENB jumpers.
 * IMPORTANT: GPIO12 is a boot strapping pin. Keep it LOW during reset.
 * Use a 10k pull-down from GPIO12 to GND (recommended on all motor inputs).
 * Motors use their own suitable power supply; join the grounds.
 */

#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "sdkconfig.h"
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>

// Select exactly ONE camera wiring profile.
#define CAMERA_PROFILE_AI_THINKER
// #define CAMERA_PROFILE_WROVER_KIT

#if defined(CAMERA_PROFILE_AI_THINKER) && defined(CAMERA_PROFILE_WROVER_KIT)
#error "Select only one camera wiring profile"
#endif

#if defined(CAMERA_PROFILE_AI_THINKER)
  #define CAM_PWDN    32
  #define CAM_RESET   -1
  #define CAM_XCLK     0
  #define CAM_SDA     26
  #define CAM_SCL     27
  #define CAM_D0       5
  #define CAM_D1      18
  #define CAM_D2      19
  #define CAM_D3      21
  #define CAM_D4      36
  #define CAM_D5      39
  #define CAM_D6      34
  #define CAM_D7      35
  #define CAM_VSYNC   25
  #define CAM_HREF    23
  #define CAM_PCLK    22
#elif defined(CAMERA_PROFILE_WROVER_KIT)
  #define CAM_PWDN    -1
  #define CAM_RESET   -1
  #define CAM_XCLK    21
  #define CAM_SDA     26
  #define CAM_SCL     27
  #define CAM_D0       4
  #define CAM_D1       5
  #define CAM_D2      18
  #define CAM_D3      19
  #define CAM_D4      36
  #define CAM_D5      39
  #define CAM_D6      34
  #define CAM_D7      35
  #define CAM_VSYNC   25
  #define CAM_HREF    23
  #define CAM_PCLK    22
#else
  #error "Select a camera wiring profile"
#endif

static constexpr int MOTOR_IN1 = 12;  // Left motor, input 1
static constexpr int MOTOR_IN2 = 13;  // Left motor, input 2
static constexpr int MOTOR_IN3 = 14;  // Right motor, input 3
static constexpr int MOTOR_IN4 = 15;  // Right motor, input 4

// TRADEOFF: Controls are more important than video frames or image sharpness.
static constexpr uint32_t STOP_TIMEOUT_MS = 350;   // Heartbeat every 85ms (JS)
static constexpr uint32_t MOTOR_TASK_PERIOD_MS = 2;
static constexpr uint8_t VIDEO_FPS_WHILE_MOVING = 12;
static constexpr uint8_t VIDEO_FPS_WHILE_STOPPED = 20;
static const char *AP_NAME = "Camera-Rover-Demo";
static const char *AP_PASS = "ChangeThisDemoPassword";  // CHANGE for real use!

static httpd_handle_t uiServer = nullptr;
static httpd_handle_t mjpegServer = nullptr;
static bool cameraOK = false;
static bool hasPSRAM = false;
static volatile bool clarityMode = false;
static volatile bool appliedClarityMode = false;
static volatile uint16_t measuredFPS = 0;
static volatile bool videoStreaming = false;
static portMUX_TYPE driveMux = portMUX_INITIALIZER_UNLOCKED;
static char requestedDirection = 's';
static uint32_t lastDrivePacket = 0;
static uint32_t lastWsCommandMs = 0; // Prevent delayed HTTP fallback overriding live WebSocket stop.
static volatile char appliedDirection = 's';
static TaskHandle_t motorTaskHandle = nullptr;

static void allMotorPinsLow() {
  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);
  digitalWrite(MOTOR_IN3, LOW);
  digitalWrite(MOTOR_IN4, LOW);
}

// Drive pins have one single writer: motorTask, so no GPIO write race.
static void applyMotorDirection(char d) {
  allMotorPinsLow();       // L298N coast, not active brake
  delayMicroseconds(180); // Dead time when reversing direction
  switch (d) {
    case 'f': digitalWrite(MOTOR_IN1, HIGH); digitalWrite(MOTOR_IN3, HIGH); break;
    case 'b': digitalWrite(MOTOR_IN2, HIGH); digitalWrite(MOTOR_IN4, HIGH); break;
    case 'l': digitalWrite(MOTOR_IN2, HIGH); digitalWrite(MOTOR_IN3, HIGH); break;
    case 'r': digitalWrite(MOTOR_IN1, HIGH); digitalWrite(MOTOR_IN4, HIGH); break;
    default: break;
  }
}
static bool validDirection(char d) {
  return d=='f' || d=='b' || d=='l' || d=='r' || d=='s';
}
static void acceptDirection(char d, bool fromWebSocket=false) {
  if (!validDirection(d)) return;
  bool accepted=false;
  const uint32_t now=millis();
  portENTER_CRITICAL(&driveMux);
  // Stale HTTP commands may finish after a WebSocket STOP. Ignore them.
  if (fromWebSocket || lastWsCommandMs==0 || (uint32_t)(now-lastWsCommandMs)>=STOP_TIMEOUT_MS) {
    if (fromWebSocket) lastWsCommandMs=now;
    requestedDirection=d;
    lastDrivePacket=now;
    accepted=true;
  }
  portEXIT_CRITICAL(&driveMux);
  if (accepted && motorTaskHandle) xTaskNotifyGive(motorTaskHandle);
}
static void motorTask(void *parameter) {
  char previous='s';
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MOTOR_TASK_PERIOD_MS));
    const uint32_t now=millis();
    char next;
    uint32_t latest;
    portENTER_CRITICAL(&driveMux);
    next=requestedDirection;
    latest=lastDrivePacket;
    if (next!='s' && (uint32_t)(now-latest)>STOP_TIMEOUT_MS) {
      next='s'; requestedDirection='s';
    }
    portEXIT_CRITICAL(&driveMux);
    if (next!=previous) {
      applyMotorDirection(next);
      previous=next;
      appliedDirection=next;
    }
  }
}

static const char INDEX_HTML[] PROGMEM = R"ROVER_HTML(
<!doctype html>
<html lang="ar" dir="rtl">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<meta name="theme-color" content="#09121e">
<title>TronicsHub | Rover Control</title>
<style>
:root{color-scheme:dark;--bg:#07111c;--pane:#101e2c;--panel:#132435;--border:#284056;--txt:#eef6fc;--muted:#91a5b5;--mint:#38e3c4;--danger:#ff677e;--blue:#75b8ff}
*{box-sizing:border-box}html,body{margin:0;min-height:100%;font-family:system-ui,-apple-system,"Segoe UI",Tahoma,sans-serif}body{background:radial-gradient(ellipse at 20% -10%,#13304a 0%,transparent 42%),var(--bg);color:var(--txt);-webkit-tap-highlight-color:transparent}
button{font:inherit;cursor:pointer}button:focus-visible{outline:2px solid var(--mint);outline-offset:3px}
.shell{width:min(1200px,100%);margin:auto;padding:clamp(14px,3vw,32px)}
header{display:flex;justify-content:space-between;align-items:center;gap:18px;margin-bottom:24px;flex-wrap:wrap}
.brand{display:flex;align-items:center;gap:14px}.brand-mark{width:48px;height:48px;border:1px solid #3c7d8f;border-radius:16px;display:grid;place-items:center;color:var(--mint);background:#183545;font-weight:900;letter-spacing:-2px}.brand h1{font-size:clamp(19px,2.4vw,26px);margin:0 0 3px;font-weight:800;letter-spacing:.2px}.brand small{color:var(--muted);font-size:12px;letter-spacing:.4px}
.badge{display:inline-flex;align-items:center;gap:8px;padding:10px 14px;border:1px solid var(--border);border-radius:100px;background:var(--pane);font-size:13px;color:var(--muted)}.dot{display:inline-block;width:9px;height:9px;border-radius:50%;background:#e7b15a;box-shadow:0 0 0 4px #e7b15a1f}.dot.online{background:var(--mint);box-shadow:0 0 0 4px #38e3c41a}.dot.offline{background:var(--danger);box-shadow:0 0 0 4px #ff677e20}
.layout{display:grid;grid-template-columns:minmax(0,1.55fr) minmax(300px,.85fr);gap:20px;align-items:start}.panel{background:linear-gradient(145deg,#102031,#0c1927);border:1px solid var(--border);border-radius:22px;overflow:hidden;box-shadow:0 15px 45px #0002}.panel-title{display:flex;align-items:center;justify-content:space-between;gap:12px;padding:18px 20px}.eyebrow{display:block;color:var(--mint);font-size:10px;letter-spacing:2.2px;font-weight:800;text-transform:uppercase;margin-bottom:5px}.panel h2{margin:0;font-size:19px;font-weight:760}.sub{color:var(--muted);font-size:12px}.feed{position:relative;aspect-ratio:4/3;background:radial-gradient(circle at center,#18354b 0%,#081421 65%);display:flex;align-items:center;justify-content:center;overflow:hidden;border-top:1px solid var(--border);border-bottom:1px solid var(--border)}.feed img{width:100%;height:100%;object-fit:contain;display:block}.empty{position:absolute;inset:0;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:10px;color:#bad0db;pointer-events:none;text-align:center}.empty svg{opacity:.7}.empty p{font-size:12px;margin:0;color:var(--muted)}.crosshair{position:absolute;top:50%;left:50%;width:34px;height:34px;border:1px solid #ffffff44;border-radius:100px;transform:translate(-50%,-50%);pointer-events:none}.crosshair:after,.crosshair:before{content:"";position:absolute;background:#ffffff66}.crosshair:before{width:12px;height:1px;top:16px;left:10px}.crosshair:after{width:1px;height:12px;top:10px;left:16px}.feed-overlay{position:absolute;top:12px;right:12px;display:flex;gap:8px;direction:ltr}.chip{background:#061521bb;backdrop-filter:blur(7px);border:1px solid #53728788;padding:6px 10px;border-radius:8px;color:#d6e9f2;font-size:11px;font-weight:700}.live{color:var(--mint)}.feed-bottom{display:flex;gap:10px;flex-wrap:wrap;align-items:center;justify-content:space-between;padding:14px 20px}.segmented{display:flex;gap:5px;border:1px solid var(--border);border-radius:12px;padding:4px;background:#071420}.segmented button{border:0;padding:8px 12px;border-radius:8px;color:var(--muted);background:transparent;font-size:12px;font-weight:700}.segmented button.selected{background:#1a4d53;color:#b4fff0}.statline{display:flex;align-items:center;gap:15px;color:var(--muted);font-size:12px}.statline strong{color:var(--txt);font-variant-numeric:tabular-nums}
.drive-body{padding:10px 20px 20px}.instruction{display:flex;align-items:center;gap:10px;padding:12px 14px;border:1px solid #295463;border-radius:12px;background:#102b37;color:#adced7;font-size:12px;line-height:1.6;margin-bottom:20px}.pad{width:min(310px,100%);margin:auto;display:grid;grid-template-columns:repeat(3,minmax(0,1fr));grid-template-rows:repeat(3,83px);gap:10px;direction:ltr}.arrow{border:1px solid #31506a;border-radius:19px;background:linear-gradient(160deg,#203749,#142a3d);color:#dceffd;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:3px;box-shadow:0 5px 0 #07131f;touch-action:none;user-select:none;-webkit-user-select:none;transition:background .08s,transform .08s}.arrow b{font-size:30px;line-height:1}.arrow span{font-size:10px;color:#a2bdcd}.arrow:active,.arrow.active{background:#176258;border-color:var(--mint);box-shadow:0 2px 0 #07131f;transform:translateY(3px);color:#fff}.arrow.active span{color:#d4fff3}.up{grid-area:1/2}.left{grid-area:2/1}.stop{grid-area:2/2;border-color:#8c3b55;background:linear-gradient(145deg,#4e2437,#351b2e);color:#ffcdd5}.stop b{font-size:23px}.right{grid-area:2/3}.down{grid-area:3/2}.stop:active{background:#953a51}.drive-state{text-align:center;border-top:1px solid var(--border);margin-top:26px;padding-top:20px}.drive-state .label{font-size:12px;color:var(--muted);margin-bottom:6px}.drive-state strong{font-size:23px;color:var(--mint)}.footnote{color:var(--muted);font-size:12px;line-height:1.9;padding:14px 20px 20px;border-top:1px solid var(--border)}.key{display:inline-block;border:1px solid #395063;border-bottom-width:3px;padding:2px 7px;background:#112436;border-radius:6px;font-size:10px;color:#d1e7f4;margin:0 2px;direction:ltr}
footer{color:#647f91;text-align:center;margin-top:24px;font-size:11px;letter-spacing:.4px}#toast{position:fixed;left:16px;bottom:16px;background:#172b3b;border:1px solid #446278;border-radius:12px;box-shadow:0 12px 40px #0005;padding:10px 14px;max-width:min(360px,calc(100% - 32px));color:#dff4f8;font-size:12px;opacity:0;transform:translateY(15px);transition:.25s;pointer-events:none}#toast.show{opacity:1;transform:translateY(0)}
@media(max-width:850px){.layout{grid-template-columns:1fr}.pad{width:min(330px,100%)}}@media(max-width:480px){.shell{padding:12px}.panel{border-radius:17px}.panel-title{padding:15px}.brand-mark{width:42px;height:42px}.feed-bottom{padding:12px;align-items:start}.pad{grid-template-rows:repeat(3,72px);gap:9px}.drive-body{padding:8px 14px 18px}.arrow{border-radius:15px}.statline{gap:10px}}
</style>
</head>
<body>
<div class="shell">
  <header>
    <div class="brand"><div class="brand-mark">TH</div><div><h1>TronicsHub <span style="font-weight:450;color:#95b0c2">ROVER</span></h1><small>ONE CIRCUIT AT A TIME · REMOTE CONTROL</small></div></div>
    <div class="badge"><span id="dot" class="dot"></span><span id="conn">جارٍ الاتصال بوحدة التحكم…</span></div>
  </header>
  <main class="layout">
    <section class="panel">
      <div class="panel-title"><div><span class="eyebrow">Live camera / OV3660</span><h2>البث المباشر</h2></div><span class="sub" id="cameraText">جارٍ الفحص</span></div>
      <div class="feed">
        <img id="feed" alt="بث كاميرا السيارة" decoding="async">
        <div id="empty" class="empty"><svg width="54" height="54" fill="none" stroke="currentColor" stroke-width="1.3" viewBox="0 0 24 24"><rect x="2" y="5" width="15" height="14" rx="2"/><path d="m17 10 5-3v10l-5-3M7 12h5"/></svg><strong>بانتظار إشارة الكاميرا</strong><p>يبدأ البث تلقائيًا عند جاهزية الكاميرا</p></div>
        <div class="crosshair" aria-hidden="true"></div><div class="feed-overlay"><span class="chip live">● LIVE</span><span class="chip" id="fps">-- FPS</span></div>
      </div>
      <div class="feed-bottom"><div class="segmented" role="group" aria-label="وضع بث الكاميرا"><button class="selected" id="modeFast" type="button">أولوية القيادة</button><button id="modeClear" type="button">صورة أوضح</button></div><div class="statline"><span>الذاكرة <strong id="heap">--</strong></span><span id="controlType" style="color:var(--mint)">جارٍ الاتصال</span><span>PSRAM <strong id="psram">--</strong></span></div></div>
      <div style="padding:0 20px 14px"><button id="videoToggle" type="button" style="background:#123143;border:1px solid #32657c;color:#d9e9f2;border-radius:10px;padding:9px 16px;font-weight:700">إيقاف الفيديو</button></div>
    </section>
    <section class="panel">
      <div class="panel-title"><div><span class="eyebrow">Drive / L298N</span><h2>لوحة القيادة</h2></div><span class="sub">Hold to move</span></div>
      <div class="drive-body">
        <div class="instruction">القيادة أولوية قصوى. اضغط للتحرك وارفع إصبعك للتوقف. تنفذ وحدة التحكم إيقافًا آليًا عند فقد أوامر الحركة.</div>
        <div class="pad" id="pad">
          <button class="arrow up" data-dir="f" type="button" aria-label="للأمام"><b>↑</b><span>أمام</span></button>
          <button class="arrow left" data-dir="l" type="button" aria-label="لليسار"><b>←</b><span>يسار</span></button>
          <button class="arrow stop" data-dir="s" type="button" aria-label="توقف"><b>■</b><span>توقف</span></button>
          <button class="arrow right" data-dir="r" type="button" aria-label="لليمين"><b>→</b><span>يمين</span></button>
          <button class="arrow down" data-dir="b" type="button" aria-label="للخلف"><b>↓</b><span>خلف</span></button>
        </div>
        <div class="drive-state"><div class="label">حالة الحركة</div><strong id="motion">متوقف</strong></div>
      </div>
      <div class="footnote">التحكم من لوحة المفاتيح: <span class="key">↑</span><span class="key">↓</span><span class="key">←</span><span class="key">→</span> أو <span class="key">W</span><span class="key">S</span><span class="key">A</span><span class="key">D</span> · للإيقاف <span class="key">Space</span></div>
    </section>
  </main>
  <footer>TRONICSHUB ROVER · ESP32 ACCESS POINT · LOCAL CONTROL</footer>
</div>
<div id="toast" role="status" aria-live="polite"></div>
<script>
'use strict';
const $=id=>document.getElementById(id);
const names={s:'متوقف',f:'يتحرك للأمام',b:'يتحرك للخلف',l:'يدور يسارًا',r:'يدور يمينًا'};
const keys={arrowup:'f',w:'f',arrowdown:'b',s:'b',arrowleft:'l',a:'l',arrowright:'r',d:'r'};
let drive='s',heldKey=null,pointer=null,activeButton=null;
let ws=null,wsRetry=null,wsReady=false,usingHttp=false,httpBusy=false,httpDesired='s',httpLastSent='s';
let videoWanted=true,feedStarted=false,videoRetry=null,toastTimer=null;
const WATCHDOG_HEARTBEAT_MS=85;
const feed=$('feed');
function toast(message){const el=$('toast');el.textContent=message;el.classList.add('show');clearTimeout(toastTimer);toastTimer=setTimeout(()=>el.classList.remove('show'),2600)}
function controlBadge(){const el=$('controlType');if(el)el.textContent=wsReady?'WebSocket':(usingHttp?'HTTP احتياطي':'جارٍ الاتصال');}
function safeStopLocal(){drive='s';heldKey=null;pointer=null;$('motion').textContent=names.s;if(activeButton)activeButton.classList.remove('active');activeButton=null;}
function send(dir){
  if(wsReady && ws && ws.readyState===WebSocket.OPEN){
    // A congested websocket is not allowed to accumulate a backlog of stale commands.
    if(ws.bufferedAmount>128){ws.close();safeStopLocal();return;}
    try{ws.send(dir);return;}catch(e){wsReady=false;}
  }
  httpDesired=dir;
  if(usingHttp)flushHttp();
}
function flushHttp(){
  if(!usingHttp || wsReady || httpBusy)return;
  // Only the newest desired command is retained; no parallel fetch queue.
  const d=httpDesired;
  httpBusy=true;
  const ctrl=new AbortController();
  const deadline=setTimeout(()=>ctrl.abort(),200);
  fetch('/cmd?d='+encodeURIComponent(d),{cache:'no-store',signal:ctrl.signal}).catch(()=>{}).finally(()=>{
    clearTimeout(deadline);
    httpBusy=false;httpLastSent=d;
    if(httpDesired!==d)flushHttp();
  });
}
function startDrive(dir,button=null){
  if(dir==='s'){stopDrive();return;}
  if(drive===dir)return;
  drive=dir;$('motion').textContent=names[dir];
  if(activeButton)activeButton.classList.remove('active');activeButton=button;
  if(button)button.classList.add('active');send(dir);
}
function stopDrive(){safeStopLocal();send('s');}
// Stop is sent on pointer release, blur, and network disconnect; server also has watchdog.
setInterval(()=>{if(drive!=='s')send(drive)},WATCHDOG_HEARTBEAT_MS);

function connectWebSocket(){
  if(ws && (ws.readyState===WebSocket.OPEN || ws.readyState===WebSocket.CONNECTING))return;
  let sock;
  try{sock=new WebSocket('ws://'+location.host+'/ws');}catch(e){usingHttp=true;controlBadge();return;}
  ws=sock;
  sock.onopen=()=>{
    if(ws!==sock){sock.close();return;}
    wsReady=true;usingHttp=false;httpDesired='s';controlBadge();
    safeStopLocal();sock.send('s');
  };
  sock.onclose=()=>{
    if(ws!==sock)return;
    wsReady=false;usingHttp=true;safeStopLocal();
    // Make sure an outstanding fallback request does not leave motors moving.
    httpDesired='s';flushHttp();controlBadge();
    clearTimeout(wsRetry);wsRetry=setTimeout(connectWebSocket,900);
  };
  sock.onerror=()=>{try{sock.close();}catch(e){}};
}
connectWebSocket();
// Do not block driving while websocket handshake is pending.
setTimeout(()=>{if(!wsReady){usingHttp=true;controlBadge();httpDesired='s';flushHttp()}},600);

for(const btn of document.querySelectorAll('.arrow')){
  const dir=btn.dataset.dir;
  btn.addEventListener('pointerdown',e=>{
    e.preventDefault();
    if(dir==='s'){stopDrive();return;}
    if(pointer!==null)return;
    pointer=e.pointerId;btn.setPointerCapture(e.pointerId);startDrive(dir,btn);
  });
  function release(e){if(pointer===e.pointerId){pointer=null;stopDrive()}}
  btn.addEventListener('pointerup',release);
  btn.addEventListener('pointercancel',release);
  btn.addEventListener('lostpointercapture',release);
}
window.addEventListener('keydown',e=>{
  const k=e.key.toLowerCase();
  if(k===' '||k==='escape'){e.preventDefault();stopDrive();return;}
  if(!(k in keys))return;
  e.preventDefault();
  if(e.repeat||pointer!==null)return;
  if(heldKey===k)return;
  heldKey=k;startDrive(keys[k]);
});
window.addEventListener('keyup',e=>{if(e.key.toLowerCase()===heldKey){heldKey=null;stopDrive()}});
window.addEventListener('blur',stopDrive);
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopDrive()});
window.addEventListener('pagehide',stopDrive);

function beginVideo(){
  if(!videoWanted||feedStarted)return;
  feedStarted=true;
  feed.onload=()=>{$('empty').style.display='none';$('cameraText').textContent='البث نشط'};
  feed.onerror=()=>{
    if(!videoWanted)return;
    $('empty').style.display='flex';$('cameraText').textContent='إعادة الاتصال بالكاميرا…';
    clearTimeout(videoRetry);videoRetry=setTimeout(()=>{
      if(videoWanted)feed.src='http://'+location.hostname+':81/stream?t='+Date.now();
    },1500);
  };
  feed.src='http://'+location.hostname+':81/stream?t='+Date.now();
}
function toggleVideo(){
  videoWanted=!videoWanted;
  $('videoToggle').textContent=videoWanted?'إيقاف الفيديو':'تشغيل الفيديو';
  if(!videoWanted){
    clearTimeout(videoRetry);feed.onload=null;feed.onerror=null;
    feed.removeAttribute('src');feedStarted=false;
    $('empty').style.display='flex';$('cameraText').textContent='البث متوقف لتسريع التحكم';
  }else{beginVideo()}
}
$('videoToggle').addEventListener('click',toggleVideo);
async function status(){
  try{
    const r=await fetch('/status',{cache:'no-store'});if(!r.ok)throw new Error('offline');
    const data=await r.json();$('dot').className='dot online';$('conn').textContent='متصل · '+data.clients+' جهاز';
    $('fps').textContent=data.fps+' FPS';$('heap').textContent=Math.round(data.heap/1024)+' KB';
    $('psram').textContent=data.psram?'نعم':'لا';
    if(!data.camera){$('cameraText').textContent='الكاميرا غير جاهزة'}else if(videoWanted)beginVideo();
    $('modeFast').classList.toggle('selected',data.mode==='fast');
    $('modeClear').classList.toggle('selected',data.mode==='clear');
  }catch(e){
    $('dot').className='dot offline';$('conn').textContent='اتصال الشبكة غير مستقر';$('fps').textContent='-- FPS';
    // This fetch can fail independently of the control websocket. Do not infer motor state from it.
  }
}
async function mode(v){
  try{
    const r=await fetch('/mode?value='+v,{cache:'no-store'});if(!r.ok)throw new Error();
    $('modeFast').classList.toggle('selected',v==='fast');$('modeClear').classList.toggle('selected',v==='clear');
    toast(v==='fast'?'كاميرا صغيرة وتأخير أقل':'وضوح أكبر، أداء أقل أثناء القيادة');
  }catch(e){toast('تعذر تغيير إعداد الكاميرا')}
}
$('modeFast').addEventListener('click',()=>mode('fast'));
$('modeClear').addEventListener('click',()=>mode('clear'));
status();setInterval(status,2200);
</script>
</body>
</html>
)ROVER_HTML";

static esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t commandHandler(httpd_req_t *req) {
  char query[36]={};
  char value[8]={};
  if (httpd_req_get_url_query_str(req,query,sizeof(query))!=ESP_OK ||
      httpd_query_key_value(query,"d",value,sizeof(value))!=ESP_OK ||
      value[0]=='\0' || value[1]!='\0' || !validDirection(value[0])) {
    return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid direction");
  }
  acceptDirection(value[0]);
  httpd_resp_set_type(req,"text/plain");
  httpd_resp_set_hdr(req,"Cache-Control","no-store");
  return httpd_resp_sendstr(req,"OK");
}

// Native, persistent WebSocket. One-byte command: f/b/l/r/s.
// Uses a separate HTTP server task from camera streaming.
#if defined(CONFIG_HTTPD_WS_SUPPORT) && CONFIG_HTTPD_WS_SUPPORT
static esp_err_t wsHandler(httpd_req_t *req) {
  if (req->method==HTTP_GET) return ESP_OK;  // Handshake
  uint8_t value[8]={};
  httpd_ws_frame_t frame={};
  frame.type=HTTPD_WS_TYPE_TEXT;
  frame.payload=value;
  const esp_err_t err=httpd_ws_recv_frame(req,&frame,sizeof(value));
  if (err!=ESP_OK) return err;
  if (frame.type==HTTPD_WS_TYPE_TEXT && frame.len==1 && validDirection((char)value[0])) {
    acceptDirection((char)value[0],true);
  }
  return ESP_OK;
}
#endif

static esp_err_t statusHandler(httpd_req_t *req) {
  char json[200];
  snprintf(json, sizeof(json),
           "{\"camera\":%s,\"psram\":%s,\"fps\":%u,\"heap\":%u,\"clients\":%u,\"mode\":\"%s\",\"drive\":\"%c\"}",
           cameraOK ? "true" : "false", hasPSRAM ? "true" : "false",
           (unsigned)measuredFPS, (unsigned)ESP.getFreeHeap(),
           (unsigned)WiFi.softAPgetStationNum(), clarityMode ? "clear" : "fast", (char)appliedDirection);
  httpd_resp_set_type(req, "application/json; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_sendstr(req, json);
}

static esp_err_t modeHandler(httpd_req_t *req) {
  if (!cameraOK) return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"No camera");
  char query[48]={}, value[12]={};
  if (httpd_req_get_url_query_str(req,query,sizeof(query))!=ESP_OK ||
      httpd_query_key_value(query,"value",value,sizeof(value))!=ESP_OK)
    return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Missing mode");
  if (strcmp(value,"fast")==0) clarityMode=false;
  else if (strcmp(value,"clear")==0) clarityMode=true;
  else return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid mode");
  // The stream worker changes camera sensor settings only BETWEEN frames.
  return httpd_resp_sendstr(req,"OK");
}

#define PART_BOUNDARY "frame"
static const char *STREAM_MIME = "multipart/x-mixed-replace; boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";

static esp_err_t streamHandler(httpd_req_t *req) {
  if (!cameraOK) return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"Camera offline");
  const int socketFd=httpd_req_to_sockfd(req);
  // Video connections must FAIL FAST on a stalled TCP receiver.
  // Do not let video produce a queue of seconds-old frames.
  struct timeval sendTimeout={0,500000}; // 180ms (socket timeout; OS may round)
  setsockopt(socketFd,SOL_SOCKET,SO_SNDTIMEO,&sendTimeout,sizeof(sendTimeout));
  int noDelay=1;
  setsockopt(socketFd,IPPROTO_TCP,TCP_NODELAY,&noDelay,sizeof(noDelay));
  esp_err_t result=httpd_resp_set_type(req,STREAM_MIME);
  if(result!=ESP_OK)return result;
  httpd_resp_set_hdr(req,"Cache-Control","no-store, no-cache, must-revalidate");
  httpd_resp_set_hdr(req,"Access-Control-Allow-Origin","*");
  videoStreaming=true;
  uint32_t fpsStart=millis(),frameCount=0;
  uint32_t nextFrameMs=millis();
  char partHeader[80];
  while(true){
    // Drop frames / slow video FIRST; reserve bandwidth for control commands.
    const uint32_t now=millis();
    if ((int32_t)(nextFrameMs-now)>0) {
      vTaskDelay(pdMS_TO_TICKS(2));
      continue;
    }
    const bool moving=(appliedDirection!='s');
    const uint32_t framePeriod=1000U/(moving?VIDEO_FPS_WHILE_MOVING:VIDEO_FPS_WHILE_STOPPED);
    nextFrameMs=millis()+framePeriod;

    const bool clear=clarityMode;
    if (clear!=appliedClarityMode){
      sensor_t *s=esp_camera_sensor_get();
      if(s){
        // Fast=160x120; Clear=320x240 (never VGA while driving).
        if(s->set_framesize(s,clear?FRAMESIZE_QVGA:FRAMESIZE_QQVGA)==0){
          s->set_quality(s,clear?18:24); // Larger number = more JPEG compression.
          appliedClarityMode=clear;
        }
      }
    }
    camera_fb_t *fb=esp_camera_fb_get();
    if(!fb){result=ESP_FAIL;break;}
    if(fb->format!=PIXFORMAT_JPEG){esp_camera_fb_return(fb);result=ESP_FAIL;break;}
    const int n=snprintf(partHeader,sizeof(partHeader),
      "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",(unsigned)fb->len);
    result=httpd_resp_send_chunk(req,STREAM_BOUNDARY,strlen(STREAM_BOUNDARY));
    if(result==ESP_OK)result=httpd_resp_send_chunk(req,partHeader,n);
    if(result==ESP_OK)result=httpd_resp_send_chunk(req,(const char*)fb->buf,fb->len);
    esp_camera_fb_return(fb); // No extra framebuffer allocation.
    if(result!=ESP_OK)break;    // Drop slow/disconnected stream immediately.
    frameCount++;
    const uint32_t elapsed=millis()-fpsStart;
    if(elapsed>=1000){measuredFPS=frameCount*1000UL/elapsed;fpsStart=millis();frameCount=0;}
    vTaskDelay(1);
  }
  videoStreaming=false;
  measuredFPS=0;
  return result;
}

static bool initializeCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = CAM_D0; c.pin_d1 = CAM_D1; c.pin_d2 = CAM_D2; c.pin_d3 = CAM_D3;
  c.pin_d4 = CAM_D4; c.pin_d5 = CAM_D5; c.pin_d6 = CAM_D6; c.pin_d7 = CAM_D7;
  c.pin_xclk = CAM_XCLK;
  c.pin_pclk = CAM_PCLK;
  c.pin_vsync = CAM_VSYNC;
  c.pin_href = CAM_HREF;
  c.pin_sccb_sda = CAM_SDA;
  c.pin_sccb_scl = CAM_SCL;
  c.pin_pwdn = CAM_PWDN;
  c.pin_reset = CAM_RESET;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_QQVGA;
  c.jpeg_quality = 24;
  hasPSRAM = psramFound();
  c.fb_count = hasPSRAM ? 2 : 1;
  c.fb_location = hasPSRAM ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = hasPSRAM ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t e = esp_camera_init(&c);
  if (e != ESP_OK) {
    Serial.printf("Camera init failed, error: 0x%x\n", (unsigned)e);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s && s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1); // Adjust to match module mounting direction.
  }
  Serial.printf("Camera initialized. PSRAM: %s, framebuffer count: %d\n",
                hasPSRAM ? "YES" : "NO", (int)c.fb_count);
  return true;
}

static bool startWebServers() {
  httpd_config_t cfg=HTTPD_DEFAULT_CONFIG();
  cfg.server_port=80;
  cfg.core_id=1;
  cfg.task_priority=9;            // Control server: HIGH
  cfg.max_uri_handlers=6;
  cfg.max_open_sockets=5;
  cfg.stack_size=4096;
  cfg.lru_purge_enable=false;
  cfg.send_wait_timeout=1;
  cfg.recv_wait_timeout=1;
  if(httpd_start(&uiServer,&cfg)!=ESP_OK)return false;
  httpd_uri_t index={.uri="/",.method=HTTP_GET,.handler=indexHandler,.user_ctx=nullptr};
  httpd_uri_t cmd={.uri="/cmd",.method=HTTP_GET,.handler=commandHandler,.user_ctx=nullptr};
  httpd_uri_t status={.uri="/status",.method=HTTP_GET,.handler=statusHandler,.user_ctx=nullptr};
  httpd_uri_t mode={.uri="/mode",.method=HTTP_GET,.handler=modeHandler,.user_ctx=nullptr};
  httpd_register_uri_handler(uiServer,&index);
  httpd_register_uri_handler(uiServer,&cmd);
  httpd_register_uri_handler(uiServer,&status);
  httpd_register_uri_handler(uiServer,&mode);
#if defined(CONFIG_HTTPD_WS_SUPPORT) && CONFIG_HTTPD_WS_SUPPORT
  httpd_uri_t ws={.uri="/ws",.method=HTTP_GET,.handler=wsHandler,.user_ctx=nullptr,.is_websocket=true};
  httpd_register_uri_handler(uiServer,&ws);
#else
  Serial.println("Native WS disabled by this core: HTTP fallback enabled.");
#endif

  cfg.server_port=81;
  cfg.ctrl_port+=1;
  cfg.core_id=1;
  cfg.task_priority=3;            // Video server: LOW (interruptible)
  cfg.max_uri_handlers=1;
  cfg.max_open_sockets=2;
  cfg.stack_size=4096;
  cfg.lru_purge_enable=true;
  cfg.send_wait_timeout=1;
  cfg.recv_wait_timeout=1;
  if(httpd_start(&mjpegServer,&cfg)!=ESP_OK)return false;
  httpd_uri_t stream={.uri="/stream",.method=HTTP_GET,.handler=streamHandler,.user_ctx=nullptr};
  httpd_register_uri_handler(mjpegServer,&stream);
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(MOTOR_IN1,OUTPUT); pinMode(MOTOR_IN2,OUTPUT);
  pinMode(MOTOR_IN3,OUTPUT); pinMode(MOTOR_IN4,OUTPUT);
  allMotorPinsLow();
  lastDrivePacket=millis();
  // Core 1: motor control is notified on every command; otherwise polls watchdog each 2ms.
  const BaseType_t started=xTaskCreatePinnedToCore(
      motorTask,"motorRT",3072,nullptr,12,&motorTaskHandle,1);
  if(started!=pdPASS){
    Serial.println("FATAL: motor task failed. Vehicle disabled.");
    allMotorPinsLow();
    return;
  }
  cameraOK=initializeCamera();
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192,168,4,1),IPAddress(192,168,4,1),IPAddress(255,255,255,0));
  if(!WiFi.softAP(AP_NAME,AP_PASS,6,false,2)){
    Serial.println("FATAL: AP creation failed; motors remain stopped.");
    return;
  }
  WiFi.setSleep(false);
  if(!startWebServers())Serial.println("HTTP server startup failed");
  Serial.println("=== TronicsHub Rover / Low Latency ===");
  Serial.printf("AP=%s  password=%s  URL=http://%s\n",AP_NAME,AP_PASS,WiFi.softAPIP().toString().c_str());
  Serial.printf("PSRAM=%s | motor task core=1 priority=12 | stream priority=3\n",hasPSRAM?"YES":"NO");
  if(!cameraOK)Serial.println("Camera offline. Steering can still work.");
}
void loop() {
  // Motor timing is NOT coupled to Arduino loop or video-frame delivery.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
