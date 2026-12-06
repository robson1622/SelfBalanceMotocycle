/*
 * Self Balance Motorcycle - Teste integrado (ESP32-S3 Zero)
 *  - Servo, 2 motores DC (ponte H), display SSD1306 128x32
 *  - MPU6050 por registradores diretos (Wire), com re-inicializacao automatica
 *  - Contador de pulsos por minuto (PPM) + RPM no photoswitch (GPIO11, interrupcao)
 *  - Pagina web com telemetria por SSE (Server-Sent Events) + cubo 3D
 *
 * Sem ArduinoJson: o JSON e montado com snprintf (sem risco de estouro de pool).
 * Funciona com ESP32 Arduino core 2.x e 3.x.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ===================== Configuracao =====================
const char* ssid     = "TONROB";
const char* password = "37geladeira34tonrob";

#define I2C_SDA   1
#define I2C_SCL   2
#define I2C_FREQ  100000          // suba p/ 400000 se o barramento for curto e estavel

#define PIN_M1_IN1 3              // motor do volante
#define PIN_M1_IN2 4
#define PIN_M2_IN1 8             // motor de tracao
#define PIN_M2_IN2 9
#define PIN_SERVO  5
#define PIN_PHOTO  7             // photoswitch (entrada digital + interrupcao)

#define CH_M1_IN1 0
#define CH_M1_IN2 1
#define CH_M2_IN1 2
#define CH_M2_IN2 3
#define CH_SERVO  4

#define MOTOR_FREQ 25000
#define MOTOR_RES  10
#define MOTOR_MAX  1023

// Servo: 50 Hz, 12 bits (4096 passos em 20 ms). 0,5 ms = 102 ; 2,5 ms = 512
#define SERVO_FREQ      50
#define SERVO_RES       12
#define SERVO_DUTY_MIN  102
#define SERVO_DUTY_MAX  512

// Photoswitch
#define PULSOS_POR_VOLTA   1      // furos/aletas do disco por volta
#define PULSE_DEBOUNCE_US  500    // ignora pulsos mais proximos que isso
#define PULSE_TIMEOUT_US   2000000UL  // sem pulso por 2 s => 0 PPM instantaneo
#define PULSE_EDGE         FALLING    // troque por RISING se o modulo for ativo em alto

// MPU6050
#define MPU_FALHAS_REINIT  20     // falhas consecutivas antes de reinicializar

// ===================== Objetos =====================
AsyncWebServer server(80);
AsyncEventSource events("/events");
Adafruit_SSD1306 display(128, 32, &Wire, -1);

// ===================== Estado =====================
char displayText[24] = "ESP32-S3 Zero";
int  servoAngle = 90, motor1Speed = 0, motor2Speed = 0;

// MPU
uint8_t mpuAddr = 0x68;
bool    mpuOk = false;
uint8_t mpuWhoAmI = 0;
char    mpuStatus[32] = "Nao testado";
char    i2cScan[96]   = "";
float ax = 0, ay = 0, az = 0;       // m/s^2
float gx = 0, gy = 0, gz = 0;       // graus/s
float tempC = 0, angX = 0, angY = 0;
uint32_t leiturasOk = 0, leiturasErro = 0;
uint8_t  falhasSeguidas = 0;

// Pulsos
portMUX_TYPE pulseMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t pulseCount = 0;
volatile uint32_t lastPulseUs = 0;
volatile uint32_t periodUs = 0;
volatile bool resetPulsos = false;
float ppmJanela = 0, ppmInst = 0, rpm = 0;

String ipStr = "";

// ===================== PWM (core 2.x e 3.x) =====================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  inline void pwmInit(uint8_t pin, uint8_t ch, uint32_t f, uint8_t res) { ledcAttach(pin, f, res); }
  inline void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty)          { ledcWrite(pin, duty); }
#else
  inline void pwmInit(uint8_t pin, uint8_t ch, uint32_t f, uint8_t res) { ledcSetup(ch, f, res); ledcAttachPin(pin, ch); }
  inline void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty)          { ledcWrite(ch, duty); }
#endif

void setServoAngle(int angle) {
  angle = constrain(angle, 0, 180);
  pwmWrite(PIN_SERVO, CH_SERVO, map(angle, 0, 180, SERVO_DUTY_MIN, SERVO_DUTY_MAX));
}

void setMotor(uint8_t pinA, uint8_t chA, uint8_t pinB, uint8_t chB, int speed) {
  if (speed > 0)      { pwmWrite(pinA, chA, speed);  pwmWrite(pinB, chB, 0); }
  else if (speed < 0) { pwmWrite(pinA, chA, 0);      pwmWrite(pinB, chB, -speed); }
  else                { pwmWrite(pinA, chA, 0);      pwmWrite(pinB, chB, 0); }
}

// ===================== Photoswitch (ISR) =====================
void IRAM_ATTR isrPulso() {
  uint32_t now = micros();
  portENTER_CRITICAL_ISR(&pulseMux);
  uint32_t dt = now - lastPulseUs;
  if (dt >= PULSE_DEBOUNCE_US) {
    periodUs = dt;
    lastPulseUs = now;
    pulseCount++;
  }
  portEXIT_CRITICAL_ISR(&pulseMux);
}

void atualizaPulsos(uint32_t nowMs) {
  static uint32_t tJanela = 0, cntAnterior = 0;

  if (resetPulsos) {
    portENTER_CRITICAL(&pulseMux);
    pulseCount = 0;
    portEXIT_CRITICAL(&pulseMux);
    cntAnterior = 0;
    resetPulsos = false;
  }

  uint32_t cnt, last, per;
  portENTER_CRITICAL(&pulseMux);
  cnt = pulseCount; last = lastPulseUs; per = periodUs;
  portEXIT_CRITICAL(&pulseMux);

  // PPM instantaneo (pelo periodo do ultimo pulso; cai suavemente se parar)
  uint32_t desde = micros() - last;
  if (per > 0 && desde < PULSE_TIMEOUT_US) {
    ppmInst = 60000000.0f / (float)max(per, desde);
  } else {
    ppmInst = 0;
  }

  // PPM em janela de 1 s (mais estavel)
  if (nowMs - tJanela >= 1000) {
    ppmJanela = (float)(cnt - cntAnterior) * 60000.0f / (float)(nowMs - tJanela);
    cntAnterior = cnt;
    tJanela = nowMs;
    rpm = ppmJanela / PULSOS_POR_VOLTA;
  }
}

// ===================== I2C / MPU6050 =====================
void escaneiaI2C() {
  i2cScan[0] = '\0';
  int n = 0;
  size_t len = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      len += snprintf(i2cScan + len, sizeof(i2cScan) - len, "0x%02X ", addr);
      n++;
      if (len >= sizeof(i2cScan) - 8) break;
    }
  }
  if (n == 0) snprintf(i2cScan, sizeof(i2cScan), "NENHUM dispositivo!");
}

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuReadReg(uint8_t addr, uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

bool inicializaMPU() {
  // procura o MPU em 0x68 e 0x69 (WHO_AM_I = reg 0x75)
  bool achou = false;
  const uint8_t enderecos[2] = {0x68, 0x69};
  for (uint8_t a : enderecos) {
    uint8_t who;
    if (mpuReadReg(a, 0x75, who)) { mpuAddr = a; mpuWhoAmI = who; achou = true; break; }
  }
  if (!achou) { snprintf(mpuStatus, sizeof(mpuStatus), "MPU sem resposta"); return false; }

  if (!mpuWrite(0x6B, 0x80)) return false;   // reset do dispositivo
  delay(100);
  if (!mpuWrite(0x6B, 0x01)) return false;   // acorda, clock = PLL do giro X
  delay(10);
  if (!mpuWrite(0x1A, 0x03)) return false;   // DLPF ~44 Hz
  if (!mpuWrite(0x1B, 0x08)) return false;   // giro  +-500 deg/s (65.5 LSB)
  if (!mpuWrite(0x1C, 0x10)) return false;   // acel  +-8 g       (4096 LSB/g)

  snprintf(mpuStatus, sizeof(mpuStatus), "MPU OK 0x%02X (id 0x%02X)", mpuAddr, mpuWhoAmI);
  return true;
}

bool lerMPU() {
  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);                                   // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(mpuAddr, (uint8_t)14) != 14) return false;

  uint8_t d[14];
  for (int i = 0; i < 14; i++) d[i] = Wire.read();

  int16_t rAx = (int16_t)((d[0]  << 8) | d[1]);
  int16_t rAy = (int16_t)((d[2]  << 8) | d[3]);
  int16_t rAz = (int16_t)((d[4]  << 8) | d[5]);
  int16_t rT  = (int16_t)((d[6]  << 8) | d[7]);
  int16_t rGx = (int16_t)((d[8]  << 8) | d[9]);
  int16_t rGy = (int16_t)((d[10] << 8) | d[11]);
  int16_t rGz = (int16_t)((d[12] << 8) | d[13]);

  ax = rAx / 4096.0f * 9.80665f;
  ay = rAy / 4096.0f * 9.80665f;
  az = rAz / 4096.0f * 9.80665f;
  gx = rGx / 65.5f;
  gy = rGy / 65.5f;
  gz = rGz / 65.5f;
  tempC = rT / 340.0f + 36.53f;

  angX = atan2f(ay, sqrtf(ax * ax + az * az)) * 180.0f / PI;
  angY = atan2f(ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;
  return true;
}

// ===================== Display =====================
void desenhaDisplay() {
  char l0[24], l1[24], l2[24];
  snprintf(l0, sizeof(l0), "%s", ipStr.length() ? ipStr.c_str() : "Sem WiFi");
  if (mpuOk) snprintf(l1, sizeof(l1), "X%+6.1f Y%+6.1f", angX, angY);
  else       snprintf(l1, sizeof(l1), "MPU FALHOU");
  snprintf(l2, sizeof(l2), "P:%.0f %s", ppmJanela, displayText);

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);  display.print(l0);
  display.setCursor(0, 10); display.print(l1);
  display.setCursor(0, 20); display.print(l2);
  display.display();
}

// ===================== Pagina web =====================
const char index_html[] PROGMEM = R"=====(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Self Balance - Teste</title>
  <style>
    body { font-family: sans-serif; margin: 20px; background: #f0f0f0; }
    .container { display: flex; flex-wrap: wrap; gap: 20px; }
    .card { background: white; padding: 20px; border-radius: 8px; box-shadow: 0 2px 5px rgba(0,0,0,0.1); flex: 1; min-width: 300px; }
    #canvas-container { width: 100%; height: 300px; background: #222; border-radius: 4px; }
    input[type=range] { width: 100%; }
    #status { color: blue; font-weight: bold; font-size: 18px; }
    .diag { font-family: monospace; font-size: 12px; color: #555; }
    .big { font-size: 28px; font-weight: bold; }
    .ok { color: green; }
    .erro { color: red; }
    button { padding: 6px 12px; margin-top: 6px; }
    .stop { background: #c00; color: #fff; border: 0; border-radius: 4px; }
  </style>
</head>
<body>
  <h1>Self Balance - Teste</h1>
  <p>Status: <span id="status">Aguardando...</span></p>

  <div class="container">
    <div class="card">
      <h3>Controles</h3>
      <label>Servo (0-180): <span id="servoVal">90</span></label>
      <input type="range" id="servo" min="0" max="180" value="90" oninput="sendCmd('servo', this.value)">
      <label>Motor 1 - volante (-1023 a 1023): <span id="m1Val">0</span></label>
      <input type="range" id="m1" min="-1023" max="1023" value="0" oninput="sendCmd('m1', this.value)">
      <label>Motor 2 - tracao (-1023 a 1023): <span id="m2Val">0</span></label>
      <input type="range" id="m2" min="-1023" max="1023" value="0" oninput="sendCmd('m2', this.value)">
      <button class="stop" onclick="stopMotors()">PARAR MOTORES</button>
      <hr>
      <label>Texto do display:</label>
      <input type="text" id="txt" value="ESP32-S3 Zero">
      <button onclick="sendCmd('txt', document.getElementById('txt').value)">Atualizar</button>
    </div>

    <div class="card">
      <h3>Photoswitch (GPIO11)</h3>
      <p>PPM (janela 1 s): <span id="ppm" class="big">0</span></p>
      <p>PPM (instantaneo): <span id="ppmInst">0</span></p>
      <p>RPM: <span id="rpm">0</span></p>
      <p>Pulsos totais: <span id="pulsos">0</span> | Nivel: <span id="nivel">-</span></p>
      <button onclick="sendCmd('reset', 1)">Zerar contador</button>
    </div>

    <div class="card">
      <h3>MPU6050</h3>
      <p>Angulo com X: <span id="angX">0</span>&deg;</p>
      <p>Angulo com Y: <span id="angY">0</span>&deg;</p>
      <div class="diag">
        <p>Status: <span id="mpuStatus">...</span></p>
        <p>Scan I2C: <span id="i2cScan">...</span></p>
        <p>Acel (m/s&sup2;): X=<span id="ax">0</span> Y=<span id="ay">0</span> Z=<span id="az">0</span></p>
        <p>Giro (&deg;/s): X=<span id="gx">0</span> Y=<span id="gy">0</span> Z=<span id="gz">0</span></p>
        <p>Temp: <span id="temp">0</span> &deg;C</p>
        <p>Leituras OK: <span id="ok">0</span> / Erros: <span id="erro" class="erro">0</span></p>
      </div>
    </div>

    <div class="card">
      <h3>Orientacao 3D</h3>
      <div id="canvas-container"></div>
      <p id="3dStatus" class="diag">Carregando Three.js...</p>
    </div>
  </div>

  <script>
    var statusEl = document.getElementById('status');
    var status3dEl = document.getElementById('3dStatus');
    var lastT = {}, pend = {};

    function $(id) { return document.getElementById(id); }
    function setTxt(id, v) { var e = $(id); if (e) e.innerText = v; }

    function doSend(cmd, val) {
      lastT[cmd] = Date.now();
      fetch('/set?cmd=' + encodeURIComponent(cmd) + '&val=' + encodeURIComponent(val))
        .then(function(r) { return r.text(); })
        .then(function(d) { statusEl.innerText = 'OK: ' + cmd + '=' + val; })
        .catch(function(e) { statusEl.innerText = 'ERRO: ' + e; });
    }

    // limita a ~12 req/s por comando, garantindo que o ultimo valor seja enviado
    function sendCmd(cmd, val) {
      setTxt(cmd + 'Val', val);
      var dt = Date.now() - (lastT[cmd] || 0);
      clearTimeout(pend[cmd]);
      if (dt < 80) { pend[cmd] = setTimeout(function() { doSend(cmd, val); }, 80 - dt); }
      else { doSend(cmd, val); }
    }

    function stopMotors() {
      ['m1', 'm2'].forEach(function(id) { $(id).value = 0; sendCmd(id, 0); });
    }

    function carregaInfo() {
      fetch('/info').then(function(r) { return r.json(); }).then(function(d) {
        setTxt('mpuStatus', d.mpuStatus);
        $('mpuStatus').className = d.mpuOk ? 'ok' : 'erro';
        setTxt('i2cScan', d.i2cScan);
      }).catch(function() {});
    }

    if (!!window.EventSource) {
      var source = new EventSource('/events');
      source.onopen = function() { statusEl.innerText = 'SSE conectado'; carregaInfo(); };
      // evento SEM nome => cai em onmessage
      source.onmessage = function(e) {
        var d;
        try { d = JSON.parse(e.data); } catch (x) { return; }   // ignora o "hello!"
        setTxt('angX', d.angX.toFixed(1));
        setTxt('angY', d.angY.toFixed(1));
        setTxt('ax', d.ax.toFixed(3)); setTxt('ay', d.ay.toFixed(3)); setTxt('az', d.az.toFixed(3));
        setTxt('gx', d.gx.toFixed(2)); setTxt('gy', d.gy.toFixed(2)); setTxt('gz', d.gz.toFixed(2));
        setTxt('temp', d.temp.toFixed(1));
        setTxt('ok', d.ok); setTxt('erro', d.erro);
        setTxt('ppm', d.ppm.toFixed(0));
        setTxt('ppmInst', d.ppmInst.toFixed(0));
        setTxt('rpm', d.rpm.toFixed(1));
        setTxt('pulsos', d.pulsos);
        setTxt('nivel', d.nivel);
        if (window.atualiza3D) window.atualiza3D(d.angX, d.angY);
      };
      source.onerror = function() { statusEl.innerText = 'SSE reconectando...'; };
    } else {
      statusEl.innerText = 'SSE nao suportado';
    }
  </script>

  <script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
  <script>
    if (typeof THREE !== 'undefined') {
      try {
        var container = document.getElementById('canvas-container');
        var scene = new THREE.Scene();
        scene.background = new THREE.Color(0x222222);
        var camera = new THREE.PerspectiveCamera(75, container.clientWidth / container.clientHeight, 0.1, 1000);
        var renderer = new THREE.WebGLRenderer();
        renderer.setSize(container.clientWidth, container.clientHeight);
        container.appendChild(renderer.domElement);
        var cube = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshNormalMaterial());
        scene.add(cube);
        scene.add(new THREE.AxesHelper(2));
        camera.position.z = 3;
        (function animate() { requestAnimationFrame(animate); renderer.render(scene, camera); })();
        window.addEventListener('resize', function() {
          var w = container.clientWidth, h = container.clientHeight;
          renderer.setSize(w, h); camera.aspect = w / h; camera.updateProjectionMatrix();
        });
        window.atualiza3D = function(angX, angY) {
          cube.rotation.x += (THREE.MathUtils.degToRad(angX) - cube.rotation.x) * 0.2;
          cube.rotation.y += (THREE.MathUtils.degToRad(angY) - cube.rotation.y) * 0.2;
        };
        status3dEl.innerText = '3D OK';
        status3dEl.className = 'diag ok';
      } catch (e) {
        status3dEl.innerText = 'Erro 3D: ' + e.message;
        status3dEl.className = 'diag erro';
      }
    } else {
      status3dEl.innerText = 'Three.js nao carregou (CDN bloqueada / sem internet no cliente?)';
      status3dEl.className = 'diag erro';
    }
  </script>
</body>
</html>
)=====";

// ===================== Setup =====================
void setup() {
  Serial.begin(115200);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_FREQ);
  Wire.setTimeOut(50);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) { Serial.println("Display falhou"); for (;;); }
  display.setRotation(2);
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print("Iniciando...");
  display.display();

  escaneiaI2C();
  Serial.printf("Scan I2C: %s\n", i2cScan);

  mpuOk = inicializaMPU();
  if (!mpuOk && mpuStatus[0] == 'N') snprintf(mpuStatus, sizeof(mpuStatus), "MPU FALHOU");
  Serial.printf("%s\n", mpuStatus);

  // Servo e motores
  pwmInit(PIN_SERVO, CH_SERVO, SERVO_FREQ, SERVO_RES);
  setServoAngle(90);
  pwmInit(PIN_M1_IN1, CH_M1_IN1, MOTOR_FREQ, MOTOR_RES);
  pwmInit(PIN_M1_IN2, CH_M1_IN2, MOTOR_FREQ, MOTOR_RES);
  pwmInit(PIN_M2_IN1, CH_M2_IN1, MOTOR_FREQ, MOTOR_RES);
  pwmInit(PIN_M2_IN2, CH_M2_IN2, MOTOR_FREQ, MOTOR_RES);
  setMotor(PIN_M1_IN1, CH_M1_IN1, PIN_M1_IN2, CH_M1_IN2, 0);
  setMotor(PIN_M2_IN1, CH_M2_IN1, PIN_M2_IN2, CH_M2_IN2, 0);

  // Photoswitch: entrada digital com interrupcao (NAO usar analogRead: GPIO11 e ADC2,
  // que nao funciona com o Wi-Fi ligado)
  pinMode(PIN_PHOTO, INPUT_PULLUP);
  lastPulseUs = micros();
  attachInterrupt(digitalPinToInterrupt(PIN_PHOTO), isrPulso, PULSE_EDGE);

  // Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(250);
  if (WiFi.status() == WL_CONNECTED) {
    ipStr = WiFi.localIP().toString();
    Serial.printf("WiFi OK: %s\n", ipStr.c_str());
  } else {
    Serial.println("WiFi falhou");
  }

  // Rotas
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
    req->send_P(200, "text/html", index_html);
  });

  server.on("/info", HTTP_GET, [](AsyncWebServerRequest *req) {
    char buf[256];
    snprintf(buf, sizeof(buf), "{\"mpuOk\":%s,\"mpuStatus\":\"%s\",\"i2cScan\":\"%s\"}",
             mpuOk ? "true" : "false", mpuStatus, i2cScan);
    req->send(200, "application/json", buf);
  });

  // Os handlers rodam na task do AsyncTCP: aqui NAO se usa I2C (display/MPU),
  // so se altera estado/PWM. O display e atualizado no loop().
  server.on("/set", HTTP_GET, [](AsyncWebServerRequest *req) {
    if (!req->hasParam("cmd") || !req->hasParam("val")) { req->send(400, "text/plain", "faltam parametros"); return; }
    String cmd = req->getParam("cmd")->value();
    String v   = req->getParam("val")->value();
    int val = v.toInt();

    if (cmd == "servo")      { servoAngle = constrain(val, 0, 180); setServoAngle(servoAngle); }
    else if (cmd == "m1")    { motor1Speed = constrain(val, -MOTOR_MAX, MOTOR_MAX); setMotor(PIN_M1_IN1, CH_M1_IN1, PIN_M1_IN2, CH_M1_IN2, motor1Speed); }
    else if (cmd == "m2")    { motor2Speed = constrain(val, -MOTOR_MAX, MOTOR_MAX); setMotor(PIN_M2_IN1, CH_M2_IN1, PIN_M2_IN2, CH_M2_IN2, motor2Speed); }
    else if (cmd == "txt")   { strlcpy(displayText, v.c_str(), sizeof(displayText)); }
    else if (cmd == "reset") { resetPulsos = true; }
    else { req->send(400, "text/plain", "cmd invalido"); return; }

    req->send(200, "text/plain", "OK");
  });

  events.onConnect([](AsyncEventSourceClient *client) {
    client->send("hello", NULL, millis(), 1000);
  });
  server.addHandler(&events);
  server.begin();
  Serial.println("Servidor iniciado");
}

// ===================== Loop =====================
void loop() {
  uint32_t now = millis();
  static uint32_t tSensor = 0, tSend = 0, tDisp = 0, tRetry = 0;

  // --- MPU a 50 Hz, com recuperacao automatica ---
  if (now - tSensor >= 20) {
    tSensor = now;
    if (mpuOk) {
      if (lerMPU()) {
        leiturasOk++;
        falhasSeguidas = 0;
      } else {
        leiturasErro++;
        if (++falhasSeguidas >= MPU_FALHAS_REINIT) {
          mpuOk = false;
          snprintf(mpuStatus, sizeof(mpuStatus), "MPU perdido, reiniciando");
          falhasSeguidas = 0;
        }
      }
    } else if (now - tRetry >= 2000) {      // tenta reiniciar a cada 2 s
      tRetry = now;
      mpuOk = inicializaMPU();
    }
  }

  // --- Pulsos ---
  atualizaPulsos(now);

  // --- Telemetria SSE a 10 Hz (evento sem nome => onmessage no navegador) ---
  if (now - tSend >= 100) {
    tSend = now;
    uint32_t cnt;
    portENTER_CRITICAL(&pulseMux);
    cnt = pulseCount;
    portEXIT_CRITICAL(&pulseMux);

    char buf[384];
    snprintf(buf, sizeof(buf),
      "{\"angX\":%.1f,\"angY\":%.1f,"
      "\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
      "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"temp\":%.1f,"
      "\"ok\":%lu,\"erro\":%lu,"
      "\"ppm\":%.1f,\"ppmInst\":%.1f,\"rpm\":%.1f,\"pulsos\":%lu,\"nivel\":%d}",
      angX, angY, ax, ay, az, gx, gy, gz, tempC,
      (unsigned long)leiturasOk, (unsigned long)leiturasErro,
      ppmJanela, ppmInst, rpm, (unsigned long)cnt, digitalRead(PIN_PHOTO));
    events.send(buf, NULL, now);
  }

  // --- Display a ~3 Hz (unico lugar que usa o display, no mesmo contexto do MPU) ---
  if (now - tDisp >= 330) {
    tDisp = now;
    desenhaDisplay();
  }

  delay(1);
}
