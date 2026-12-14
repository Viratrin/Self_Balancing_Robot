// esp_remote.ino  (ESP8266 NodeMCU)
//
// Receives joystick commands from a phone over WiFi and passes them to the Uno.
// The Uno does all the balancing; this board only relays commands.
//
// Wiring:
//   NodeMCU D4 (GPIO2, Serial1 TX) -> Uno D4     commands, 38400 baud, one direction only
//   NodeMCU GND                    -> Uno GND    required
//   NodeMCU VIN                    -> RedBoard VIN (battery), 470 uF from VIN to GND
//   (Disconnect VIN while the NodeMCU is plugged into the computer by USB.)
//
// Use:
//   1. Board: "NodeMCU 1.0 (ESP-12E Module)". Upload with the arm jumper OUT.
//   2. On the phone, join WiFi "BalanceBot" (password below). If the phone warns that the
//      network has no internet, choose to stay connected (turn mobile data off if needed).
//   3. Open http://192.168.4.1 in the phone's browser and drag the joystick.
//      Up/down = forward/back, left/right = turn. Letting go = stop.
//
// Message to the Uno, 10 times a second: 4 bytes
//   0xFF          start marker (never used by the other bytes, so the Uno can't lose track)
//   f + 100       forward, -100..100 sent as 0..200 (percent of full joystick)
//   t + 100       turn,    -100..100 sent as 0..200
//   check         (f+100 + 3*(t+100)) % 199: the Uno ignores any message where it doesn't match
// Short and fast on purpose: the Uno receives in software, and while a byte arrives it can't
// service its other interrupts (including the IMU's I2C). 4 bytes at 38400 baud = ~1 ms.
// If the phone stops sending (page closed, screen off, out of range) for PHONE_TIMEOUT_MS,
// this board sends zeros. The Uno also stops on its own if messages stop arriving.
// The blue LED on the NodeMCU flickers with every message (it shares GPIO2).

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>

const char *AP_SSID = "BalanceBot";
const char *AP_PASS = "balance123";        // WPA2 needs at least 8 characters
const long UNO_BAUD = 38400;               // must match REMOTE_BAUD in config.h
const unsigned long SEND_MS = 100;         // message to the Uno every 0.1 s
const unsigned long PHONE_TIMEOUT_MS = 500;

ESP8266WebServer server(80);
int fwd = 0, turn = 0;                     // latest joystick values from the phone
unsigned long lastPhoneMs = 0, lastSendMs = 0;

// The phone page: a round joystick pad. It asks /c?f=..&t=.. every 100 ms (each request
// waits for the previous one, so they can't pile up). Pointer events cover touch and mouse.
// Everything is inline: the phone has no internet while it is on the robot's WiFi.
const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>BalanceBot</title>
<style>
body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center;
     touch-action:none;user-select:none;-webkit-user-select:none}
#pad{width:80vmin;height:80vmin;margin:4vmin auto;border-radius:50%;background:#222;
     border:2px solid #555;position:relative}
#knob{width:30%;height:30%;border-radius:50%;background:#4a90e2;position:absolute;left:35%;top:35%}
#s{font-size:5vmin}
</style></head><body>
<h3>BalanceBot</h3>
<div id="pad"><div id="knob"></div></div>
<div id="s">connecting...</div>
<script>
const pad=document.getElementById('pad'),knob=document.getElementById('knob'),s=document.getElementById('s');
let f=0,t=0,active=false;
function place(x,y){knob.style.left=(35+x*35)+'%';knob.style.top=(35+y*35)+'%';}
function move(e){
  const r=pad.getBoundingClientRect();
  let x=(e.clientX-r.left)/r.width*2-1, y=(e.clientY-r.top)/r.height*2-1;
  const m=Math.hypot(x,y); if(m>1){x/=m;y/=m;}
  t=Math.round(x*100); f=Math.round(-y*100); place(x,y);
}
function end(){active=false;f=0;t=0;place(0,0);}
pad.addEventListener('pointerdown',e=>{active=true;pad.setPointerCapture(e.pointerId);move(e);});
pad.addEventListener('pointermove',e=>{if(active)move(e);});
pad.addEventListener('pointerup',end);
pad.addEventListener('pointercancel',end);
async function send(){
  try{
    const r=await fetch('/c?f='+f+'&t='+t,{cache:'no-store'});
    s.textContent=r.ok?('forward '+f+'   turn '+t):'error';
  }catch(e){s.textContent='no connection';}
  setTimeout(send,100);
}
send();
</script></body></html>)rawliteral";

void handleRoot() {
  server.send_P(200, "text/html", PAGE);
}

// /c?f=..&t=..  from the page. Values are limited to -100..100 whatever the page sends.
void handleCommand() {
  fwd = constrain((int)server.arg("f").toInt(), -100, 100);
  turn = constrain((int)server.arg("t").toInt(), -100, 100);
  lastPhoneMs = millis();
  server.send(200, "text/plain", "ok");
}

void setup() {
  Serial.begin(115200);        // USB: debug messages only
  Serial1.begin(UNO_BAUD);     // GPIO2 = D4: to the Uno (UART1 can only transmit)

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", handleRoot);
  server.on("/c", handleCommand);
  server.begin();

  Serial.println();
  Serial.print(F("WiFi \"")); Serial.print(AP_SSID);
  Serial.print(F("\" ready. Open http://")); Serial.println(WiFi.softAPIP());
}

void loop() {
  server.handleClient();

  unsigned long now = millis();
  if (now - lastSendMs >= SEND_MS) {
    lastSendMs = now;
    bool fresh = now - lastPhoneMs < PHONE_TIMEOUT_MS;   // phone still sending?
    uint8_t fb = (fresh ? fwd : 0) + 100;    // 0..200
    uint8_t tb = (fresh ? turn : 0) + 100;   // 0..200
    uint8_t msg[4] = {0xFF, fb, tb, (uint8_t)((fb + 3 * tb) % 199)};
    Serial1.write(msg, sizeof(msg));
  }
}
