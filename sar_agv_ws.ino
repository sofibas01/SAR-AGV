/*
  SAR AGV - Motores + brazo + ToF frontal + enlace WebSocket con la GUI de Python
  Placa: ESP32-S3 DevKitC-1 (ESP32S3 Dev Module), core esp32 3.x
  Librerias: "SparkFun VL53L5CX Arduino Library" y "WebSockets" (Markus Sattler)

  Es el sketch de referencia con UN agregado: servidor WebSocket en el puerto 81 que entiende
  los mensajes de agv_link.py. La pagina web (http://192.168.4.1) sigue funcionando igual.
  GUI -> ESP32 (WebSocket, texto)
    W,vL,vR           ruedas -100..100 % (heartbeat a 20 Hz; sin heartbeat 500 ms -> paro)
    J,q1,q2,q3,q4     angulo de SERVO (0..180) de base, hombro, codo, muneca
    E,roll,grip       roll de muneca (angulo de servo 0..180) y gripper (angulo de servo 0..180, directo)
    B,volts           (ESP32 -> GUI, 2 Hz) voltaje de la bateria
    S,s1..s5 (ESP32 -> GUI, 10 Hz) angulos de servo actuales (base, hombro, codo, muneca, roll)
    V,deg_s           velocidad de los servos 10..180 grados/s (Modulo 4: 30 para aproximar, 100+ para seguir; reposo 40)
    H                 brazo a su posicion inicial, lento (VEL_HOME = 15 grados/s)
    C,x,y,z,phi,modo  Modo C: pendiente (no hace nada todavia)

  Uso:
    1. La primera vez con USB (sin bateria). Despues por WiFi (OTA): ota.h debe estar en la
       misma carpeta. IDE: Tools > Port > "sar-agv at 192.168.4.1" (clave rescate2026),
       o el navegador: http://192.168.4.1/update con el .ino.bin (Sketch > Export Compiled Binary).
    2. Conecta la bateria. WiFi "SAR_AGV", clave "rescate2026", abre http://192.168.4.1
    3. Motores: un slider por rueda (positivo = adelante). Brazo: un slider por servo.
    Si cierras la pagina o se pierde el WiFi, los motores se detienen solos en 0.5 s.
    Gripper: botones AGARRAR / SOLTAR; el slider no deja pasar del tope calibrado.
    ToF frontal (J10): mas cerca de 20 cm no deja avanzar (si deja retroceder);
    entre 20 y 45 cm avanza mas lento.

  Nota tecnica: el ESP32-S3 tiene 8 canales PWM (LEDC). Los 6 servos usan los canales 0..5
  y cada motor usa UN canal (6 y 7) que se pasa al pin A (adelante) o al pin B (atras).
*/

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Wire.h>
#include <SparkFun_VL53L5CX_Library.h>
#include "ota.h"                 // programar por WiFi

// ======================= AJUSTES =======================
const char* AP_SSID = "SAR_AGV";
const char* AP_PASS = "rescate2026";

// Motores: con el slider en positivo, las DOS ruedas deben girar hacia adelante.
// Se invirtio la izquierda porque giraba al reves de la derecha.
// Si ahora las dos van hacia ATRAS, cambia a: INVERT_MOT_L = false, INVERT_MOT_R = true;
bool INVERT_MOT_L = true, INVERT_MOT_R = false;
bool INVERT_ENC_L = false, INVERT_ENC_R = false;

bool DEBUG_RUEDAS = false;        // true = imprime por Serial lo que recibe y manda a las ruedas
float CAL_BAT = 1.000f;          // calibracion de la lectura de bateria (multimetro / ESP32)

// ToF frontal (J10)
bool USAR_TOF = false;           // false = ToF apagado: sin freno por obstaculo, no se inicia el sensor
int ZONA_STOP_MM  = 200;         // mas cerca: no deja avanzar
int ZONA_LENTA_MM = 450;         // entre STOP y LENTA: avanza mas lento
int IGNORAR_FILA  = -1;          // fila del ToF que ve el piso (0..3), -1 = usar todas

// Gripper NUEVO: todavia SIN calibrar. Rango conservador alrededor de 90 (cuerno montado a medio recorrido).
// Cuando tengas ABIERTO / CONTACTO / TOPE del calibrador, cambia estos 4 numeros (o pasamelos):
const int GRIP_MIN      = 0;     // SIN limites (0..180). Cuidado con el tope mecanico (~135)
const int GRIP_ABIERTO  = 77;    // posicion inicial y boton SOLTAR de la pagina web
const int GRIP_AGARRAR  = 132;   // boton AGARRAR de la pagina web
const int GRIP_MAX      = 180;   // sin limite

// ---- Angulos de la GUI (J,q1..q4 y E,roll) -> angulo de servo ----
// Los sliders de la GUI ya son angulo de servo (0..180), asi que offset = 0 y signo = +1.
// (Para el Modo C / IK habra que convertir de angulo cinematico a servo con offset y signo propios.)
//                          Base  Hombro  Codo  Muneca
const float J_OFFSET[4] = {   0,     0,      0,    0  };
const float J_SIGN[4]   = {   1,     1,      1,    1  };
const float ROLL_OFFSET = 0, ROLL_SIGN = 1;         // roll de muneca: servo = roll (0..180)
const int   J_ROLL = 4, J_GRIP = 5;

const uint32_t WHEEL_TIMEOUT_MS = 500;              // sin comandos de ruedas -> paro

// ======================= PINES =======================
const int M1A = 10, M1B = 11, M2A = 12, M2B = 13;          // MDD3A (J17): izq = M1, der = M2
const int ENC_L_A = 16, ENC_L_B = 17, ENC_R_A = 18, ENC_R_B = 14;
const int PIN_BAT = 1;
const int PIN_SDA = 8, PIN_SCL = 9;
const int LPN_FRONT = 39, LPN_WRIST = 40;                   // J10, J11

// ======================= SERVOS =======================
struct Joint { const char* name; uint8_t pin; int minDeg, maxDeg, homeDeg, minUs, maxUs; float scale; };
Joint joints[] = {
  // nombre        GPIO min  max  home  minUs maxUs  suavidad
  {"Base",           4,  0, 180,  90,  500, 2500, 1.0f},   // J3  MG996R
  {"Hombro",         5,  0, 180,  90,  500, 2500, 0.5f},   // J4  MG996R (mitad de velocidad)
  // Posiciones iniciales nuevas (28/11). Codo y Muneca regresados a su pin correcto;
  // cada uno conserva la postura fisica que tenia en la foto (codo 180, muneca 0).
  {"Codo",           6,  0, 180, 180,  500, 2500, 0.5f},   // GPIO6  MG996R
  {"Muneca",         7,  2, 180,   2,  500, 2500, 0.5f},   // GPIO7  MG996R (en 0 temblaba)
  {"Muneca roll",   15,  0, 180,  90,  500, 2400, 1.0f},   // J7  MG90S
  {"Gripper",       41, GRIP_MIN, GRIP_MAX, GRIP_ABIERTO, 500, 2400, 0.5f},   // J20 MG90S (lento)
};
const int N_JOINTS = sizeof(joints) / sizeof(joints[0]);
const uint32_t SERVO_FREQ = 50, SERVO_PERIOD_US = 20000;
const uint8_t  SERVO_BITS = 14;
const uint32_t SERVO_MAX_DUTY = (1u << SERVO_BITS) - 1;
float currentDeg[N_JOINTS], velDeg[N_JOINTS];
float outDeg[N_JOINTS];          // posicion que realmente se manda al servo (ya filtrada)
// Suavizado extra: 0.10 = muy suave / lento en responder, 0.40 = casi sin filtro
float SUAVIZADO = 0.20f;
int   targetDeg[N_JOINTS];
// Velocidad de los servos, FIJA: porcentaje de SERVO_VMAX_DEG_S (100 % = 100 grados/s).
// Base y roll van a esta velocidad; hombro, codo y muneca a la mitad (scale = 0.5 en la tabla).
const float SERVO_VMAX_DEG_S = 100.0f;
const int   SERVO_SPEED_PCT  = 40;
float servoSpeed = SERVO_VMAX_DEG_S * SERVO_SPEED_PCT / 100.0f;   // 40 grados/s
float servoAccel = servoSpeed * 1.5f;                              // rampa de arranque y frenado
// Boton "Posicion inicial": siempre va a esta velocidad lenta (grados/s), sin importar el slider
float VEL_HOME = 15.0f;
bool homing = false;
// Al prender: tiempo de espera entre que se activa un servo y el siguiente (ms)
const int PAUSA_ARRANQUE_MS = 1000;

// ======================= MOTORES =======================
const uint32_t MOT_FREQ = 20000;
const uint8_t  MOT_BITS = 10;
struct Motor { int pinA, pinB, ch, dir; bool inv; };
Motor motL = {M1A, M1B, 6, 0, false};
Motor motR = {M2A, M2B, 7, 0, false};
int targetL = 0, targetR = 0;          // -100..100 %
float dutyL = 0, dutyR = 0;
uint32_t lastCmd = 0;

volatile long countL = 0, countR = 0;
volatile uint8_t lastL = 0, lastR = 0;
const int8_t QDEC[16] = {0, +1, -1, 0, -1, 0, 0, +1, +1, 0, 0, -1, 0, -1, +1, 0};

// false = no manda B,volts a la GUI (para descartar que cause desconexiones)
const bool ENVIAR_BATERIA = true;
float vBat = 0;
float velL = 0, velR = 0;              // velocidad de cada rueda en cuentas/s (para odometria)

SparkFun_VL53L5CX tof;
VL53L5CX_ResultsData tofData;
bool tofOk = false;
int distMin = -1;
uint32_t lastTof = 0;
String estado = "Iniciando";
WebServer server(80);
WebSocketsServer ws(81);          // GUI de Python (agv_link.py)

// ======================= PAGINA =======================
const char PAGE[] PROGMEM = R"html(
<!doctype html><html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>SAR AGV</title>
<style>
body{margin:0;font-family:system-ui,sans-serif;background:#0f1724;color:#e8edf6}
main{max-width:600px;margin:0 auto;padding:14px;display:grid;gap:12px}
.card{background:#18233a;border-radius:10px;padding:12px 14px}
h2{margin:2px 0;font-size:20px}h3{margin:0 0 6px;font-size:16px}
.top{display:flex;justify-content:space-between;align-items:baseline}.v{color:#f08a3c;font-weight:700}
input[type=range]{width:100%;height:30px;accent-color:#f08a3c}
.mut{color:#93a1b8;font-size:13px}
button{font:inherit;font-weight:700;padding:12px;border:0;border-radius:8px;color:#fff;cursor:pointer}
.row{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.red{background:#e5534b}.blue{background:#3b5bdb}.green{background:#2f6f4f}
#bat{font-weight:800}.ok{background:#1f5e47!important}.warn{background:#7a5a12!important}.bad{background:#7a1f1f!important}
</style></head><body><main>
<div class="top"><h2>SAR AGV</h2><span class="mut">Bater&iacute;a: <span id="bat">--</span></span></div>

<div class="card"><div class="top"><span>Frente (ToF J10)</span><b id="tof">--</b></div>
 <div id="est" style="margin-top:6px;padding:6px 10px;border-radius:8px;font-weight:700;background:#1f5e47">--</div></div>

<div class="card"><h3>Motores</h3>
 <div class="top"><span>Rueda izquierda (J8)</span><span class="v" id="lv">0 %</span></div>
 <input type="range" id="l" min="-100" max="100" value="0">
 <div class="top"><span>Rueda derecha (J9)</span><span class="v" id="rv">0 %</span></div>
 <input type="range" id="r" min="-100" max="100" value="0">
 <label class="mut"><input type="checkbox" id="link"> Mover las dos juntas</label>
 <div class="row" style="margin-top:8px"><button class="red" id="stop">DETENER MOTORES</button><button class="blue" id="zero">Reiniciar cuentas</button></div>
 <p class="mut" id="enc">--</p>
</div>

<div class="card"><div class="top"><h3>Brazo</h3><button class="blue" id="home" style="padding:8px 12px">Posici&oacute;n inicial</button></div>
 <div class="row" style="margin:6px 0 10px"><button class="green" id="grab">AGARRAR</button><button class="blue" id="rel">SOLTAR</button></div>
 <div id="joints"></div>
 <div class="top"><span>Velocidad del brazo</span><span class="v" id="sspV">40 &deg;/s</span></div>
 <input type="range" id="ssp" min="10" max="180" step="5" value="40">
</div>
</main><script>
const $=id=>document.getElementById(id);
function get(u){return fetch(u).then(r=>r.ok?r:Promise.reject()).catch(()=>{});}
// ---- motores ----
const l=$('l'),r=$('r');
function showM(){$('lv').textContent=l.value+' %';$('rv').textContent=r.value+' %';}
l.oninput=()=>{if($('link').checked)r.value=l.value;showM();};
r.oninput=()=>{if($('link').checked)l.value=r.value;showM();};
$('stop').onclick=()=>{l.value=0;r.value=0;showM();get('/state?l=0&r=0');};
$('zero').onclick=()=>get('/zero');
setInterval(()=>{get('/state?l='+l.value+'&r='+r.value).then(x=>x&&x.json()).then(s=>{if(!s)return;
 $('bat').textContent=s.bat.toFixed(2)+' V';
 $('enc').textContent='Encoders: izq '+s.cl+'  /  der '+s.cr;
 $('tof').textContent=s.d<0?'libre':s.d+' mm';$('est').textContent=s.e;$('est').className=s.c;});},250);
// ---- brazo ----
const last={};
function sendJ(i,v,f){const n=Date.now();if(!f&&last[i]&&n-last[i]<150)return;last[i]=n;get('/servo?j='+i+'&v='+v);}
function build(s){const box=$('joints');box.innerHTML='';
 s.joints.forEach((j,i)=>{const d=document.createElement('div');
  d.innerHTML='<div class="top"><span></span><span class="v"></span></div><input type="range" step="1">';
  d.querySelector('span').textContent=j.name;const v=d.querySelector('.v'),sl=d.querySelector('input');
  sl.min=j.min;sl.max=j.max;sl.value=j.t;v.textContent=j.t+'°';
  sl.oninput=()=>{v.textContent=sl.value+'°';sendJ(i,sl.value,false);};sl.onchange=()=>sendJ(i,sl.value,true);
  box.appendChild(d);});
 $('ssp').value=s.ssp;$('sspV').textContent=s.ssp+' °/s';}
function load(){get('/arm').then(x=>x&&x.json()).then(s=>s&&build(s));}
$('home').onclick=()=>get('/home').then(load);
$('grab').onclick=()=>get('/grip?a=1').then(load);
$('rel').onclick=()=>get('/grip?a=0').then(load);
$('ssp').oninput=()=>$('sspV').textContent=$('ssp').value+' °/s';
$('ssp').onchange=()=>get('/sspeed?v='+$('ssp').value);
load();
</script></body></html>
)html";

// ======================= UTILIDADES =======================
void IRAM_ATTR isrL() { uint8_t s = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B); countL += QDEC[(lastL << 2) | s]; lastL = s; }
void IRAM_ATTR isrR() { uint8_t s = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B); countR += QDEC[(lastR << 2) | s]; lastR = s; }

void servoWriteUs(int i, int us) {
  ledcWrite(joints[i].pin, (uint32_t)((uint64_t)us * SERVO_MAX_DUTY / SERVO_PERIOD_US));
}
int degToUs(int i, float deg) {
  return joints[i].minUs + (int)lroundf(deg / 180.0f * (joints[i].maxUs - joints[i].minUs));
}

// El canal PWM del motor se pasa al pin A (adelante) o al B (atras); el otro pin queda en bajo
void motorOut(Motor &m, float pct) {
  if (m.inv) pct = -pct;
  int dir = pct > 0.5f ? 1 : (pct < -0.5f ? -1 : 0);
  if (dir != m.dir) {
    if (m.dir == 1)  ledcDetach(m.pinA);
    if (m.dir == -1) ledcDetach(m.pinB);
    pinMode(m.pinA, OUTPUT); digitalWrite(m.pinA, LOW);
    pinMode(m.pinB, OUTPUT); digitalWrite(m.pinB, LOW);
    int pin = (dir == 1) ? m.pinA : m.pinB;
    if (dir != 0 && !ledcAttachChannel(pin, MOT_FREQ, MOT_BITS, m.ch))
      Serial.printf("ERROR: no se pudo poner PWM en GPIO %d (canal %d)\n", pin, m.ch);
    m.dir = dir;
  }
  if (dir != 0) ledcWrite(dir == 1 ? m.pinA : m.pinB, (uint32_t)(fabsf(pct) / 100.0f * ((1 << MOT_BITS) - 1)));
}

// Fija el objetivo de un servo limitado a su rango
void setTarget(int j, float deg) {
  homing = false;                                    // un comando de la GUI cancela el regreso lento a home
  targetDeg[j] = constrain((int)lroundf(deg), joints[j].minDeg, joints[j].maxDeg);
}

// ======================= WEBSOCKET (GUI de Python) =======================
void handleMsg(const char* msg) {
  if (msg[0] == 'W') {
    int l, r;
    if (sscanf(msg, "W,%d,%d", &l, &r) == 2) {
      targetL = constrain(l, -100, 100);
      targetR = constrain(r, -100, 100);
      lastCmd = millis();
    }
  } else if (msg[0] == 'J') {
    float q[4];
    if (sscanf(msg, "J,%f,%f,%f,%f", &q[0], &q[1], &q[2], &q[3]) == 4) {
      for (int i = 0; i < 4; i++) setTarget(i, J_OFFSET[i] + J_SIGN[i] * q[i]);
    }
  } else if (msg[0] == 'E') {
    float roll, grip;
    if (sscanf(msg, "E,%f,%f", &roll, &grip) == 2) {
      setTarget(J_ROLL, ROLL_OFFSET + ROLL_SIGN * roll);
      setTarget(J_GRIP, grip);                                    // angulo de servo directo (abre al bajar, cierra al subir)
    }
  } else if (msg[0] == 'V') {                       // velocidad de los servos en grados/s (10..180)
    int v;
    if (sscanf(msg, "V,%d", &v) == 1) {
      servoSpeed = constrain(v, 10, 180);
      servoAccel = servoSpeed * 1.5f;
    }
  } else if (msg[0] == 'H') {                       // posicion inicial, a velocidad lenta (VEL_HOME)
    for (int i = 0; i < J_GRIP; i++) targetDeg[i] = joints[i].homeDeg;   // brazo; el gripper no se toca
    homing = true;
  } else if (msg[0] == 'C') {
    // TODO Modo C: cinematica inversa; responder "R,1,q1,q2,q3,q4,T" o "R,0,motivo"
  }
}

void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED:
      Serial.printf("GUI conectada (cliente %u)\n", num);
      break;
    case WStype_DISCONNECTED:
      targetL = 0; targetR = 0;                 // se cae el enlace -> paro de ruedas
      Serial.printf("GUI desconectada (cliente %u)\n", num);
      break;
    case WStype_TEXT:
      handleMsg((const char*)payload);
      break;
    default: break;
  }
}

// ======================= RUTAS =======================
void handleState() {
  if (server.hasArg("l")) {
    targetL = constrain(server.arg("l").toInt(), -100, 100);
    targetR = constrain(server.arg("r").toInt(), -100, 100);
    lastCmd = millis();
  }
  long cl = INVERT_ENC_L ? -countL : countL, cr = INVERT_ENC_R ? -countR : countR;
  String cls = (estado.startsWith("STOP") || estado.startsWith("ToF")) ? "bad" : (estado.startsWith("LENTO") ? "warn" : "ok");
  String s = "{\"bat\":" + String(vBat, 2) + ",\"cl\":" + String(cl) + ",\"cr\":" + String(cr) +
             ",\"d\":" + String(distMin) + ",\"e\":\"" + estado + "\",\"c\":\"" + cls + "\"}";
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", s);
}

// /enc -> cuentas de los encoders para odometria (no mueve nada)
//   {"t": ms desde que prendio, "cl": cuentas izq, "cr": cuentas der, "vl": cuentas/s izq, "vr": cuentas/s der}
//   Positivo = la rueda avanzo hacia adelante. /zero pone las cuentas en 0.
void handleEnc() {
  noInterrupts(); long l = countL, r = countR; interrupts();
  if (INVERT_ENC_L) l = -l;
  if (INVERT_ENC_R) r = -r;
  String s = "{\"t\":" + String(millis()) + ",\"cl\":" + String(l) + ",\"cr\":" + String(r) +
             ",\"vl\":" + String(velL, 1) + ",\"vr\":" + String(velR, 1) + "}";
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", s);
}

void handleServo() {
  int j = server.arg("j").toInt();
  if (j < 0 || j >= N_JOINTS) { server.send(400, "text/plain", "servo invalido"); return; }
  targetDeg[j] = constrain(server.arg("v").toInt(), joints[j].minDeg, joints[j].maxDeg);
  homing = false;                   // si mueves un slider, deja de ir lento a home
  server.send(200, "text/plain", "ok");
}

void handleArm() {
  String s = "{\"ssp\":" + String((int)servoSpeed) + ",\"joints\":[";
  for (int i = 0; i < N_JOINTS; i++) {
    if (i) s += ",";
    s += "{\"name\":\"" + String(joints[i].name) + "\",\"min\":" + String(joints[i].minDeg) +
         ",\"max\":" + String(joints[i].maxDeg) + ",\"t\":" + String(targetDeg[i]) + "}";
  }
  s += "]}";
  server.send(200, "application/json", s);
}

// ======================= MOVIMIENTO =======================
void leerTof() {
  if (!tofOk) return;
  if (tof.isDataReady() && tof.getRangingData(&tofData)) {
    int m = 99999;
    for (int i = 0; i < 16; i++) {
      if (IGNORAR_FILA >= 0 && i / 4 == IGNORAR_FILA) continue;
      uint8_t st = tofData.target_status[i];
      if ((st == 5 || st == 9) && tofData.distance_mm[i] > 0 && tofData.distance_mm[i] < m) m = tofData.distance_mm[i];
    }
    distMin = (m == 99999) ? -1 : m;
    lastTof = millis();
  }
}

// Cuanto se permite AVANZAR (0..1). Retroceder siempre se permite.
float factorAvance() {
  if (!USAR_TOF)                   { estado = "LIBRE (sin ToF)";   return 1; }
  if (!tofOk)                      { estado = "ToF sin respuesta"; return 0; }
  if (millis() - lastTof > 500)    { estado = "ToF sin datos";     return 0; }
  if (distMin < 0 || distMin >= ZONA_LENTA_MM) { estado = "LIBRE"; return 1; }
  if (distMin <= ZONA_STOP_MM)     { estado = "STOP obstaculo";    return 0; }
  estado = "LENTO obstaculo";
  return 0.25f + 0.75f * (float)(distMin - ZONA_STOP_MM) / (ZONA_LENTA_MM - ZONA_STOP_MM);
}

void updateMotors() {
  if (millis() - lastCmd > WHEEL_TIMEOUT_MS) { targetL = 0; targetR = 0; }   // sin comandos (GUI cerrada o sin WiFi) -> paro
  float f = factorAvance();
  float wantL = targetL > 0 ? targetL * f : targetL;             // solo se limita el avance
  float wantR = targetR > 0 ? targetR * f : targetR;
  float stepL = (f == 0 && dutyL > 0) ? 15.0f : 4.0f;            // ante obstaculo frena mas rapido
  float stepR = (f == 0 && dutyR > 0) ? 15.0f : 4.0f;
  dutyL += constrain(wantL - dutyL, -stepL, stepL);              // rampa: 0 -> 100 % en 0.5 s
  dutyR += constrain(wantR - dutyR, -stepR, stepR);
  motorOut(motL, dutyL);
  motorOut(motR, dutyR);
}

void updateServos(float dt) {        // perfil trapezoidal (LSPB) + filtro de salida
  for (int i = 0; i < N_JOINTS; i++) {
    float err = targetDeg[i] - currentDeg[i];
    if (fabsf(err) < 0.05f && fabsf(velDeg[i]) < 1.0f) {
      velDeg[i] = 0; currentDeg[i] = targetDeg[i];
    } else {
      float vMax = (homing ? fminf(VEL_HOME, servoSpeed) : servoSpeed) * joints[i].scale;
      float aMax = servoAccel * joints[i].scale;
      float dir = err >= 0 ? 1.0f : -1.0f;
      float vWanted = dir * fminf(vMax, sqrtf(2.0f * aMax * fabsf(err)));
      velDeg[i] += constrain(vWanted - velDeg[i], -aMax * dt, aMax * dt);
      float step = velDeg[i] * dt;
      if ((dir > 0 && step > err) || (dir < 0 && step < err)) { step = err; velDeg[i] = 0; }
      currentDeg[i] += step;
    }
    // Filtro de primer orden: quita los "escalones" cuando el slider manda posiciones a saltos
    float d = currentDeg[i] - outDeg[i];
    if (fabsf(d) > 0.02f) {
      outDeg[i] += d * SUAVIZADO;
      servoWriteUs(i, degToUs(i, outDeg[i]));
    }
  }
}

// Antes de actualizar por WiFi: motores apagados y gripper suelto en abierto
void detenerTodo() {
  targetL = targetR = 0; dutyL = dutyR = 0;
  motorOut(motL, 0); motorOut(motR, 0);
  servoWriteUs(N_JOINTS - 1, degToUs(N_JOINTS - 1, GRIP_ABIERTO));
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(115200);
  motL.inv = INVERT_MOT_L; motR.inv = INVERT_MOT_R;
  for (int p : {M1A, M1B, M2A, M2B}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }

  for (int i = 0; i < N_JOINTS; i++) {     // servos uno por uno a su posicion inicial
    if (!ledcAttachChannel(joints[i].pin, SERVO_FREQ, SERVO_BITS, i))
      Serial.printf("ERROR: servo %s en GPIO %d\n", joints[i].name, joints[i].pin);
    currentDeg[i] = targetDeg[i] = outDeg[i] = joints[i].homeDeg; velDeg[i] = 0;
    servoWriteUs(i, degToUs(i, outDeg[i]));
    delay(PAUSA_ARRANQUE_MS);           // uno por uno y con pausa para que no arranquen todos de golpe
  }

  for (int p : {ENC_L_A, ENC_L_B, ENC_R_A, ENC_R_B}) pinMode(p, INPUT_PULLUP);
  lastL = (digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B);
  lastR = (digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B);
  attachInterrupt(ENC_L_A, isrL, CHANGE); attachInterrupt(ENC_L_B, isrL, CHANGE);
  attachInterrupt(ENC_R_A, isrR, CHANGE); attachInterrupt(ENC_R_B, isrR, CHANGE);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BAT, ADC_11db);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);                        // sin ahorro de energia del Wi-Fi: evita caidas por inactividad
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/state", handleState);
  server.on("/servo", handleServo);
  server.on("/arm", handleArm);
  server.on("/enc", handleEnc);
  server.on("/home", []() { for (int i = 0; i < N_JOINTS; i++) targetDeg[i] = joints[i].homeDeg; homing = true;
                            server.send(200, "text/plain", "ok"); });
  server.on("/sspeed", []() { servoSpeed = constrain(server.arg("v").toInt(), 10, 180); server.send(200, "text/plain", "ok"); });
  server.on("/grip", []() { homing = false; targetDeg[N_JOINTS - 1] = server.arg("a").toInt() ? GRIP_AGARRAR : GRIP_ABIERTO;
                            server.send(200, "text/plain", "ok"); });
  otaSetup(server, detenerTodo);
  server.on("/zero", []() { noInterrupts(); countL = countR = 0; interrupts();
                            server.sendHeader("Access-Control-Allow-Origin", "*"); server.send(200, "text/plain", "ok"); });
  server.begin();
  ws.begin();                                  // WebSocket para la GUI de Python (puerto 81)
  ws.onEvent(onWsEvent);
  Serial.printf("Listo. WiFi %s -> http://192.168.4.1  |  WebSocket ws://192.168.4.1:81\n", AP_SSID);

  // ToF frontal (el de la muneca se deja apagado)
  if (!USAR_TOF) return;
  pinMode(LPN_FRONT, OUTPUT); pinMode(LPN_WRIST, OUTPUT);
  digitalWrite(LPN_WRIST, LOW); digitalWrite(LPN_FRONT, HIGH);
  delay(50);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Serial.println("Iniciando ToF frontal (~10 s)...");
  tofOk = tof.begin();
  if (tofOk) { tof.setResolution(4 * 4); tof.setRangingFrequency(15); tof.startRanging(); Serial.println("ToF OK"); }
  else Serial.println("ERROR: ToF frontal no responde (el robot no va a avanzar)");
}

void loop() {
  server.handleClient();
  ws.loop();
  otaLoop();
  leerTof();
  static uint32_t tCtl = 0, tAdc = 0;
  uint32_t now = millis();
  if (now - tCtl >= 20) {                       // 50 Hz
    float dt = (now - tCtl) / 1000.0f;
    if (dt > 0.1f) dt = 0.02f;
    tCtl = now;
    updateMotors();
    updateServos(dt);
  }
  static uint32_t tVel = 0; static long pL = 0, pR = 0;
  if (now - tVel >= 100) {                      // velocidad de las ruedas cada 100 ms
    noInterrupts(); long l = countL, r = countR; interrupts();
    float dt = (now - tVel) / 1000.0f;
    velL = (INVERT_ENC_L ? -1 : 1) * (l - pL) / dt;
    velR = (INVERT_ENC_R ? -1 : 1) * (r - pR) / dt;
    pL = l; pR = r; tVel = now;
  }
  if (DEBUG_RUEDAS) {                           // diagnostico por Serial (115200): que llega y que sale
    static uint32_t tDbg = 0;
    if (now - tDbg >= 300 && (targetL != 0 || targetR != 0 || dutyL != 0 || dutyR != 0)) {
      tDbg = now;
      Serial.printf("RUEDAS recibido L=%d R=%d | duty L=%.0f R=%.0f | dir L=%d R=%d | %s\n",
                    targetL, targetR, dutyL, dutyR, motL.dir, motR.dir, estado.c_str());
    }
  }
  static uint32_t tRep = 0;
  if (now - tRep >= 100) {                      // angulos de servo para el Modulo 3: hasta 10 Hz, solo si cambian (o 1 Hz de keepalive)
    tRep = now;
    static float lastS[5] = {-999, -999, -999, -999, -999};
    static uint32_t tLastS = 0;
    bool cambio = false;
    for (int i = 0; i < 5; i++) if (fabsf(currentDeg[i] - lastS[i]) >= 0.1f) cambio = true;
    if (ws.connectedClients() > 0 && (cambio || now - tLastS >= 1000)) {
      for (int i = 0; i < 5; i++) lastS[i] = currentDeg[i];
      tLastS = now;
      char buf[72];
      snprintf(buf, sizeof(buf), "S,%.1f,%.1f,%.1f,%.1f,%.1f",
               currentDeg[0], currentDeg[1], currentDeg[2], currentDeg[3], currentDeg[4]);
      ws.broadcastTXT(buf);
    }
  }
  if (now - tAdc >= 500) {
    tAdc = now;
    uint32_t s = 0;
    for (int i = 0; i < 8; i++) s += analogReadMilliVolts(PIN_BAT);
    vBat = s / 8.0f / 1000.0f * (122.0f / 22.0f) * CAL_BAT;
    static uint32_t tBatTx = 0;
    if (ENVIAR_BATERIA && ws.connectedClients() > 0 && now - tBatTx >= 2000) {   // cada 2 s: voltaje para la GUI
      tBatTx = now;
      char b[24];
      snprintf(b, sizeof(b), "B,%.2f", vBat);
      ws.broadcastTXT(b);
    }
  }
}