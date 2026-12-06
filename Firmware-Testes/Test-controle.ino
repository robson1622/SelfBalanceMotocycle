/*
 * Self Balance Motorcycle - Teste de dinamica / malha PD (ESP32-S3 Zero)
 *
 *  - Terminal serial bidirecional (Matlab / qualquer monitor serial), linhas terminadas em \n
 *  - Malha PD a 1 kHz sobre o angulo do eixo X com a gravidade (MPU6050, registradores diretos)
 *  - Motor do volante: PWM de 25 kHz, 10 bits, valor assinado -1023..1023 (GPIO9 / GPIO10)
 *  - Velocidade do volante: contador de pulsos por hardware (PCNT) no photoswitch (GPIO11)
 *  - Display SSD1306 128x32 atualizado a 24 Hz (transferido em pedacos entre as leituras do MPU,
 *    porque display e MPU dividem o mesmo barramento I2C)
 *
 *  Tasks:
 *    ctrlTask (core 1, prioridade alta): 1 kHz -> MPU, PCNT, PD, PWM, enfileira telemetria, serve o OLED
 *    commTask (core 0): esvazia a fila de telemetria para a serial e interpreta comandos
 *    loop()   (core 1, prioridade baixa): desenha o frame do display a 24 Hz
 *
 *  Protocolo (ASCII, uma linha por mensagem):
 *    D,<t_us>,<campos visiveis...>   dado de telemetria (colunas conforme #COLS)
 *    #COLS,t_us,speed_rpm,...        cabecalho (reenviado sempre que as colunas mudam)
 *    #OK ... / #ERR ... / #INFO ...  respostas a comandos
 *    #EVT,...                        eventos (limite de angulo, MPU perdido, calibracao, etc.)
 *
 *  Digite "help" no terminal para a lista de comandos.
 *  Padrao seguro ao ligar: controle DESLIGADO, Kp = Kd = 0, nenhuma coluna visivel.
 */



#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #include "driver/pulse_cnt.h"
#else
  #include "driver/pcnt.h"
#endif

// ============================ Configuracao ============================
#define SERIAL_BAUD        115200     // ignorado se a serial for USB-CDC nativa
#define I2C_SDA            1
#define I2C_SCL            2
#define I2C_FREQ           400000     // necessario p/ 1 kHz (MPU + display no mesmo barramento)
#define OLED_ADDR          0x3C
#define OLED_CHUNK         16         // bytes de display por ciclo de 1 ms (512 / 16 = 32 ciclos)
#define DISPLAY_HZ         24

#define PIN_VOL_IN1        3          // motor do volante
#define PIN_VOL_IN2        4
#define PIN_TRAC_IN1       8          // motor de tracao: mantido parado (ponte inativa)
#define PIN_TRAC_IN2       9
#define PIN_PHOTO          7         // photoswitch -> PCNT

#define PWM_FREQ           25000
#define PWM_RES            10
#define PWM_MAX            1023
#define CH_VOL_IN1         0
#define CH_VOL_IN2         1

#define DEFAULT_PPREV      256        // pulsos por volta
#define PHOTO_COUNT_BOTH_EDGES 0      // 0 = so borda de subida; 1 = as duas bordas (dobra os pulsos)
#define PHOTO_GLITCH_NS    1000       // filtro de glitch do PCNT

#define MPU_DLPF           2          // 94 Hz acel / 98 Hz giro (atraso ~3 ms), saida a 1 kHz
#define GYRO_SIGN          1.0f       // troque para -1.0f se o sinal do giro vier invertido
#define D_LPF_HZ           50.0f      // filtro da derivada quando dmode = 1
#define RAD2DEG            57.29578f

// ============================ Estado compartilhado ============================
// Parametros ajustaveis por comando (escritos pela commTask, lidos pela ctrlTask)
volatile float   g_kp = 0.0f, g_kd = 0.0f, g_sp = 0.0f;          // PWM/grau, PWM/(grau/s), graus
volatile float   g_alpha = 0.995f;                               // filtro complementar (0 = so acelerometro)
volatile float   g_umax = 1023.0f, g_angmax = 30.0f, g_deadband = 0.0f;
volatile int32_t g_pprev = DEFAULT_PPREV, g_spdwin = 20, g_txdiv = 1;
volatile int32_t g_dmode = 0, g_dir = 1, g_manualPwm = 0;
volatile int32_t g_stepPwm = 0, g_stepMs = 0;
volatile bool    g_ctrlOn = false, g_ctrlJustOn = false;
volatile bool    g_calReq = false, g_stepReq = false, g_stop = false, g_clrStats = false;
volatile uint8_t g_mask = 0;

// Snapshots para display / status
volatile float    s_speed = 0, s_angle = 0, s_err = 0, s_rate = 0, s_gyroBias = 0;
volatile int32_t  s_pwm = 0;
volatile bool     s_mpuOk = false;
volatile uint32_t s_cycles = 0, s_overruns = 0, s_maxDt = 0, g_drops = 0;

// Colunas de telemetria
#define M_SPEED 0x01
#define M_PWM   0x02
#define M_ANGLE 0x04
#define M_RATE  0x08
#define M_ERR   0x10
#define M_ALL   0x1F

struct Rec { uint32_t t; float speed; float angle; float rate; float err; int16_t pwm; uint8_t mask; };
QueueHandle_t qTx, qEvt;

enum : uint8_t { EVT_ANGLE_LIMIT = 1, EVT_MPU_LOST, EVT_MPU_OK, EVT_CAL_DONE, EVT_STEP_DONE };
static inline void evt(uint8_t c) { xQueueSend(qEvt, &c, 0); }

// ============================ PWM (core 2.x e 3.x) ============================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  static inline void pwmInit(uint8_t pin, uint8_t ch, uint32_t f, uint8_t res) { ledcAttach(pin, f, res); }
  static inline void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty)          { ledcWrite(pin, duty); }
#else
  static inline void pwmInit(uint8_t pin, uint8_t ch, uint32_t f, uint8_t res) { ledcSetup(ch, f, res); ledcAttachPin(pin, ch); }
  static inline void pwmWrite(uint8_t pin, uint8_t ch, uint32_t duty)          { ledcWrite(ch, duty); }
#endif

static inline void setMotor(int v) {
  if (v > PWM_MAX) v = PWM_MAX;
  if (v < -PWM_MAX) v = -PWM_MAX;
  if (v > 0) {
    pwmWrite(PIN_VOL_IN2, CH_VOL_IN2, 0);
    pwmWrite(PIN_VOL_IN1, CH_VOL_IN1, v);
  } else if (v < 0) {
    pwmWrite(PIN_VOL_IN1, CH_VOL_IN1, 0);
    pwmWrite(PIN_VOL_IN2, CH_VOL_IN2, -v);
  } else {
    pwmWrite(PIN_VOL_IN1, CH_VOL_IN1, 0);
    pwmWrite(PIN_VOL_IN2, CH_VOL_IN2, 0);
  }
}

// ============================ PCNT (contagem de pulsos em hardware) ============================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static pcnt_unit_handle_t pcntUnit = nullptr;

void pcntInit() {
  pcnt_unit_config_t ucfg = {};
  ucfg.low_limit = -32000;
  ucfg.high_limit = 32000;
  ESP_ERROR_CHECK(pcnt_new_unit(&ucfg, &pcntUnit));

  pcnt_glitch_filter_config_t fcfg = {};
  fcfg.max_glitch_ns = PHOTO_GLITCH_NS;
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(pcntUnit, &fcfg));

  pcnt_chan_config_t ccfg = {};
  ccfg.edge_gpio_num = PIN_PHOTO;
  ccfg.level_gpio_num = -1;
  pcnt_channel_handle_t ch = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(pcntUnit, &ccfg, &ch));
  #if PHOTO_COUNT_BOTH_EDGES
    pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  #else
    pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD);
  #endif
  ESP_ERROR_CHECK(pcnt_unit_enable(pcntUnit));
  ESP_ERROR_CHECK(pcnt_unit_clear_count(pcntUnit));
  ESP_ERROR_CHECK(pcnt_unit_start(pcntUnit));
}
static inline int  pcntRead()  { int c = 0; pcnt_unit_get_count(pcntUnit, &c); return c; }
static inline void pcntClear() { pcnt_unit_clear_count(pcntUnit); }

#else
void pcntInit() {
  pcnt_config_t cfg = {};
  cfg.pulse_gpio_num = PIN_PHOTO;
  cfg.ctrl_gpio_num  = PCNT_PIN_NOT_USED;
  cfg.channel        = PCNT_CHANNEL_0;
  cfg.unit           = PCNT_UNIT_0;
  cfg.pos_mode       = PCNT_COUNT_INC;
  cfg.neg_mode       = PHOTO_COUNT_BOTH_EDGES ? PCNT_COUNT_INC : PCNT_COUNT_DIS;
  cfg.lctrl_mode     = PCNT_MODE_KEEP;
  cfg.hctrl_mode     = PCNT_MODE_KEEP;
  cfg.counter_h_lim  = 32000;
  cfg.counter_l_lim  = -32000;
  pcnt_unit_config(&cfg);
  pcnt_set_filter_value(PCNT_UNIT_0, (uint16_t)(PHOTO_GLITCH_NS * 80UL / 1000UL));  // ciclos de APB (80 MHz)
  pcnt_filter_enable(PCNT_UNIT_0);
  pcnt_counter_pause(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_0);
  pcnt_counter_resume(PCNT_UNIT_0);
}
static inline int pcntRead() { int16_t c = 0; pcnt_get_counter_value(PCNT_UNIT_0, &c); return c; }
static inline void pcntClear() { pcnt_counter_clear(PCNT_UNIT_0); }
#endif

// ============================ MPU6050 ============================
uint8_t mpuAddr = 0x68;
volatile bool mpuOkFlag = false;

static bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool mpuReadReg(uint8_t addr, uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

bool mpuInit() {
  const uint8_t cand[2] = {0x68, 0x69};
  bool found = false;
  for (int i = 0; i < 2; i++) {
    uint8_t who;
    if (mpuReadReg(cand[i], 0x75, who)) { mpuAddr = cand[i]; found = true; break; }
  }
  if (!found) return false;
  if (!mpuWriteReg(0x6B, 0x80)) return false;     // reset
  delay(100);
  if (!mpuWriteReg(0x6B, 0x01)) return false;     // acorda, clock = PLL do giro X
  delay(10);
  if (!mpuWriteReg(0x19, 0x00)) return false;     // SMPLRT_DIV = 0 -> 1 kHz com DLPF ligado
  if (!mpuWriteReg(0x1A, MPU_DLPF)) return false; // DLPF
  if (!mpuWriteReg(0x1B, 0x08)) return false;     // giro  +-500 deg/s (65.5 LSB/(deg/s))
  if (!mpuWriteReg(0x1C, 0x08)) return false;     // acel  +-4 g
  return true;
}

// Le ax, ay, az, (temp ignorada) e gx em uma unica transacao de 10 bytes (~0,3 ms a 400 kHz)
static bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx) {
  Wire.beginTransmission(mpuAddr);
  Wire.write((uint8_t)0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)mpuAddr, (uint8_t)10) != 10) return false;
  uint8_t d[10];
  for (int i = 0; i < 10; i++) d[i] = Wire.read();
  ax = (int16_t)((d[0] << 8) | d[1]);
  ay = (int16_t)((d[2] << 8) | d[3]);
  az = (int16_t)((d[4] << 8) | d[5]);
  gx = (int16_t)((d[8] << 8) | d[9]);
  return true;
}

// ============================ Display ============================
Adafruit_SSD1306 display(128, 32, &Wire, -1, 400000UL, 400000UL);
bool oledOk = false;
static uint8_t txBuf[512];
volatile bool frameReady = false, frameBusy = false;

static void oledCommands(const uint8_t *c, size_t n) {
  Wire.beginTransmission(OLED_ADDR);
  Wire.write((uint8_t)0x00);
  Wire.write(c, n);
  Wire.endTransmission();
}

// Chamado 1x por ciclo pela ctrlTask: envia no maximo OLED_CHUNK bytes do frame pendente
static void oledService() {
  static uint16_t off = 0;
  if (!oledOk) return;
  if (frameBusy) {
    Wire.beginTransmission(OLED_ADDR);
    Wire.write((uint8_t)0x40);
    Wire.write(txBuf + off, OLED_CHUNK);
    Wire.endTransmission();
    off += OLED_CHUNK;
    if (off >= sizeof(txBuf)) { off = 0; frameBusy = false; }
  } else if (frameReady) {
    static const uint8_t cmd[] = {0x21, 0, 127, 0x22, 0, 3};   // colunas 0..127, paginas 0..3
    oledCommands(cmd, sizeof(cmd));
    frameBusy = true;      // ordem importa: nunca deixar os dois flags falsos durante a transicao
    frameReady = false;
    off = 0;
  }
}

static void renderFrame() {
  char b[22];
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  snprintf(b, sizeof(b), "V:%+5.0frpm U:%+5d", (double)s_speed, (int)s_pwm);
  display.setCursor(0, 0);  display.print(b);
  snprintf(b, sizeof(b), "Kp:%.2f Kd:%.3f", (double)g_kp, (double)g_kd);
  display.setCursor(0, 8);  display.print(b);
  snprintf(b, sizeof(b), "Ang:%+6.2f Sp:%+5.1f", (double)s_angle, (double)g_sp);
  display.setCursor(0, 16); display.print(b);
  snprintf(b, sizeof(b), "Err:%+6.2f CTRL:%s", (double)s_err, g_ctrlOn ? "ON" : "OFF");
  display.setCursor(0, 24); display.print(b);
}

// ============================ Tarefa de controle (1 kHz) ============================
static inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

void controlTask(void *) {
  TickType_t xLast = xTaskGetTickCount();
  uint32_t tPrev = micros();

  float angle = 0, rate = 0, errPrev = 0, dFilt = 0, gyroBias = 0;
  bool angleInit = false, mpuOk = mpuOkFlag;
  uint8_t failCnt = 0;
  uint32_t tRetry = 0, txCount = 0;
  int pwmPrev = 0;

  // calibracao do giro
  bool calActive = false; uint16_t calN = 0; double calSum = 0;
  // degrau em malha aberta
  bool stepActive = false; uint32_t stepEnd = 0; int stepPwm = 0;
  // velocidade (janela deslizante de pulsos por ms)
  static uint16_t winBuf[256];
  uint8_t winIdx = 0; uint32_t winSum = 0; int winLast = 20;
  int lastCnt = 0; int8_t dirEst = 1;

  for (;;) {
    vTaskDelayUntil(&xLast, 1);                       // 1 ms (tick do FreeRTOS = 1000 Hz)
    uint32_t tNow = micros();
    uint32_t dtUs = tNow - tPrev; tPrev = tNow;
    float dt = dtUs * 1e-6f;
    if (dt < 2e-4f || dt > 1e-2f) dt = 1e-3f;

    if (g_clrStats) { g_clrStats = false; s_overruns = 0; s_maxDt = 0; s_cycles = 0; }
    s_cycles++;
    if (dtUs > 1500) s_overruns++;
    if (dtUs > s_maxDt) s_maxDt = dtUs;

    if (g_stop) { g_stop = false; stepActive = false; }
    if (g_calReq) { g_calReq = false; calActive = true; calN = 0; calSum = 0; }

    // ---------- MPU ----------
    int16_t rax = 0, ray = 0, raz = 0, rgx = 0;
    if (mpuOk) {
      if (mpuRead(rax, ray, raz, rgx)) {
        failCnt = 0;
        float gRaw = (float)rgx / 65.5f;                                   // deg/s
        float aAcc = atan2f((float)ray, sqrtf((float)rax * rax + (float)raz * raz)) * RAD2DEG;
        rate = (gRaw - gyroBias) * GYRO_SIGN;
        if (calActive) {
          calSum += gRaw;
          if (++calN >= 1000) {
            gyroBias = (float)(calSum / calN);
            s_gyroBias = gyroBias;
            calActive = false;
            evt(EVT_CAL_DONE);
          }
        }
        if (!angleInit) { angle = aAcc; angleInit = true; }
        else { float a = g_alpha; angle = a * (angle + rate * dt) + (1.0f - a) * aAcc; }
      } else if (++failCnt >= 10) {
        mpuOk = false; s_mpuOk = false;
        g_ctrlOn = false; g_manualPwm = 0; stepActive = false;
        evt(EVT_MPU_LOST);
      }
    } else if (tNow - tRetry > 1000000UL) {                                // tenta recuperar a cada 1 s
      tRetry = tNow;
      if (mpuInit()) { mpuOk = true; s_mpuOk = true; failCnt = 0; angleInit = false; evt(EVT_MPU_OK); }
    }

    // ---------- Velocidade do volante (PCNT) ----------
    int c = pcntRead();
    int dp = c - lastCnt;
    if (dp < 0) dp = 0;
    lastCnt = c;
    if (c > 16000) { pcntClear(); lastCnt = 0; }       // evita estourar o contador (pode perder 1 pulso raro)

    int w = (int)g_spdwin; if (w < 1) w = 1; if (w > 250) w = 250;
    winBuf[winIdx++] = (uint16_t)dp;
    if (w != winLast) {
      winSum = 0;
      for (int i = 1; i <= w; i++) winSum += winBuf[(uint8_t)(winIdx - i)];
      winLast = w;
    } else {
      winSum += (uint32_t)dp - winBuf[(uint8_t)(winIdx - 1 - w)];
    }
    float pprev = (float)g_pprev; if (pprev < 1.0f) pprev = 1.0f;
    float rpmAbs = (float)winSum * (60000.0f / (float)w) / pprev;
    // Com um unico photoswitch nao ha sentido de giro: o sinal vem do comando de PWM.
    // So troca quando o volante esta parado (sem pulsos na janela), ou seja, passa por zero ao inverter.
    if (winSum == 0 && pwmPrev != 0) dirEst = (pwmPrev > 0) ? 1 : -1;
    float speed = dirEst * rpmAbs;

    // ---------- Controle PD ----------
    float err = g_sp - angle;
    if (g_ctrlJustOn) { g_ctrlJustOn = false; errPrev = err; dFilt = 0; }
    float dterm;
    if (g_dmode == 0) {
      dterm = -rate;                                   // d(erro)/dt = -dtheta/dt (setpoint constante), via giroscopio
    } else {
      float de = (err - errPrev) / dt;
      dFilt += (dt / (dt + 1.0f / (6.2831853f * D_LPF_HZ))) * (de - dFilt);
      dterm = dFilt;
    }
    errPrev = err;

    if (g_stepReq) {
      g_stepReq = false;
      stepActive = true;
      stepPwm = clampi((int)g_stepPwm, -PWM_MAX, PWM_MAX);
      stepEnd = tNow + (uint32_t)g_stepMs * 1000UL;
    }
    if (stepActive && (int32_t)(tNow - stepEnd) >= 0) { stepActive = false; evt(EVT_STEP_DONE); }

    int cmd = 0;
    if (!mpuOk || calActive) {
      cmd = 0;
    } else if (stepActive) {
      cmd = stepPwm;
    } else if (g_ctrlOn) {
      if (fabsf(angle) > g_angmax) {
        g_ctrlOn = false; g_manualPwm = 0; cmd = 0;
        evt(EVT_ANGLE_LIMIT);
      } else {
        float u = (g_kp * err + g_kd * dterm) * (float)g_dir;
        float mag = fabsf(u);
        if (mag < 0.5f) mag = 0.0f; else mag += g_deadband;
        float um = g_umax; if (um > PWM_MAX) um = PWM_MAX;
        if (mag > um) mag = um;
        cmd = (int)(mag + 0.5f);
        if (u < 0) cmd = -cmd;
      }
    } else {
      cmd = clampi((int)g_manualPwm, -PWM_MAX, PWM_MAX);
    }
    setMotor(cmd);
    pwmPrev = cmd;

    // ---------- Snapshots e telemetria ----------
    s_speed = speed; s_angle = angle; s_err = err; s_rate = rate; s_pwm = cmd;
    uint8_t mask = g_mask;
    if (mask && ++txCount >= (uint32_t)g_txdiv) {
      txCount = 0;
      Rec r = { tNow, speed, angle, rate, err, (int16_t)cmd, mask };
      if (xQueueSend(qTx, &r, 0) != pdTRUE) g_drops++;
    }

    oledService();                                     // por ultimo: nao atrasa a saida do PWM
  }
}

// ============================ Comunicacao serial ============================
static uint8_t commLastMask = 0xFF;
static char outBuf[2048];

static void reply(const char *fmt, ...) {
  char b[200];
  va_list ap; va_start(ap, fmt);
  int n = vsnprintf(b, sizeof(b) - 1, fmt, ap);
  va_end(ap);
  if (n < 0) return;
  if (n > (int)sizeof(b) - 2) n = sizeof(b) - 2;
  b[n++] = '\n';
  Serial.write((uint8_t *)b, n);
}

static bool parseNum(const char *s, float &out) {
  char *e = nullptr;
  out = strtof(s, &e);
  return e != s && *e == '\0';
}

static uint8_t argMask(const char *a) {
  if (!a) return 0;
  if (!strcmp(a, "speed")) return M_SPEED;
  if (!strcmp(a, "pwm"))   return M_PWM;
  if (!strcmp(a, "angle")) return M_ANGLE;
  if (!strcmp(a, "rate"))  return M_RATE;
  if (!strcmp(a, "err"))   return M_ERR;
  if (!strcmp(a, "all"))   return M_ALL;
  return 0;
}

static int writeHeader(char *o, size_t n, uint8_t m) {
  int l = snprintf(o, n, "#COLS,t_us");
  if (m & M_SPEED) l += snprintf(o + l, n - l, ",speed_rpm");
  if (m & M_PWM)   l += snprintf(o + l, n - l, ",pwm");
  if (m & M_ANGLE) l += snprintf(o + l, n - l, ",angle_deg");
  if (m & M_RATE)  l += snprintf(o + l, n - l, ",rate_dps");
  if (m & M_ERR)   l += snprintf(o + l, n - l, ",err_deg");
  o[l++] = '\n';
  return l;
}

static int fmtRec(char *o, size_t n, const Rec &r) {
  int l = snprintf(o, n, "D,%lu", (unsigned long)r.t);
  if (r.mask & M_SPEED) l += snprintf(o + l, n - l, ",%.1f", (double)r.speed);
  if (r.mask & M_PWM)   l += snprintf(o + l, n - l, ",%d", (int)r.pwm);
  if (r.mask & M_ANGLE) l += snprintf(o + l, n - l, ",%.3f", (double)r.angle);
  if (r.mask & M_RATE)  l += snprintf(o + l, n - l, ",%.2f", (double)r.rate);
  if (r.mask & M_ERR)   l += snprintf(o + l, n - l, ",%.3f", (double)r.err);
  o[l++] = '\n';
  return l;
}

static void printHelp() {
  reply("#HELP show|hide speed|pwm|angle|rate|err|all   (colunas da telemetria)");
  reply("#HELP set setpoint <graus> | kp <v> | kd <v> | pprev <n>");
  reply("#HELP set pwm <-1023..1023>   (malha aberta, so com ctrl off)");
  reply("#HELP set umax|angmax|deadband|alpha|dmode|dir|spdwin|txdiv <v>");
  reply("#HELP ctrl on|off | stop | cal | step <pwm> <ms> | status | clear | help");
}

static void printStatus() {
  reply("#INFO ctrl=%d kp=%g kd=%g setpoint=%g dir=%d dmode=%d alpha=%g", (int)g_ctrlOn, (double)g_kp, (double)g_kd,
        (double)g_sp, (int)g_dir, (int)g_dmode, (double)g_alpha);
  reply("#INFO pprev=%d spdwin=%d txdiv=%d umax=%g angmax=%g deadband=%g", (int)g_pprev, (int)g_spdwin, (int)g_txdiv,
        (double)g_umax, (double)g_angmax, (double)g_deadband);
  reply("#INFO mask=%u mpu=%d gyro_bias=%.3f angle=%.3f speed=%.1f pwm=%d", (unsigned)g_mask, (int)s_mpuOk,
        (double)s_gyroBias, (double)s_angle, (double)s_speed, (int)s_pwm);
  reply("#INFO cycles=%lu overruns=%lu max_dt_us=%lu tx_drops=%lu", (unsigned long)s_cycles, (unsigned long)s_overruns,
        (unsigned long)s_maxDt, (unsigned long)g_drops);
}

static void handleCommand(char *line) {
  for (char *p = line; *p; ++p) *p = (char)tolower((unsigned char)*p);
  char *save = nullptr;
  char *cmd = strtok_r(line, " \t", &save);
  if (!cmd) return;
  char *a1 = strtok_r(nullptr, " \t", &save);
  char *a2 = strtok_r(nullptr, " \t", &save);

  if (!strcmp(cmd, "show") || !strcmp(cmd, "hide")) {
    uint8_t m = argMask(a1);
    if (!m) { reply("#ERR uso: %s speed|pwm|angle|rate|err|all", cmd); return; }
    if (cmd[0] == 's') g_mask |= m; else g_mask &= (uint8_t)~m;
    commLastMask = 0xFF;                               // forca reenvio do cabecalho
    reply("#OK mask=%u", (unsigned)g_mask);

  } else if (!strcmp(cmd, "set")) {
    float v;
    if (!a1 || !a2) { reply("#ERR uso: set <nome> <valor>"); return; }
    if (!parseNum(a2, v)) { reply("#ERR numero invalido: %s", a2); return; }

    if (!strcmp(a1, "kp"))                              { g_kp = v;  reply("#OK kp=%g", (double)v); }
    else if (!strcmp(a1, "kd"))                         { g_kd = v;  reply("#OK kd=%g", (double)v); }
    else if (!strcmp(a1, "setpoint") || !strcmp(a1, "sp")) { g_sp = v; reply("#OK setpoint=%g", (double)v); }
    else if (!strcmp(a1, "pprev")) {
      if (v < 1 || v > 1000000) { reply("#ERR pprev 1..1000000"); return; }
      g_pprev = (int32_t)v; reply("#OK pprev=%d", (int)g_pprev);
    }
    else if (!strcmp(a1, "pwm")) {
      if (g_ctrlOn) { reply("#ERR desligue o controle antes (ctrl off)"); return; }
      if (v < -PWM_MAX || v > PWM_MAX) { reply("#ERR pwm -1023..1023"); return; }
      g_manualPwm = (int32_t)v; reply("#OK pwm=%d", (int)g_manualPwm);
    }
    else if (!strcmp(a1, "umax"))     { if (v < 0 || v > PWM_MAX) { reply("#ERR umax 0..1023"); return; } g_umax = v; reply("#OK umax=%g", (double)v); }
    else if (!strcmp(a1, "angmax"))   { if (v < 1 || v > 90) { reply("#ERR angmax 1..90"); return; } g_angmax = v; reply("#OK angmax=%g", (double)v); }
    else if (!strcmp(a1, "deadband")) { if (v < 0 || v > 500) { reply("#ERR deadband 0..500"); return; } g_deadband = v; reply("#OK deadband=%g", (double)v); }
    else if (!strcmp(a1, "alpha"))    { if (v < 0 || v > 1) { reply("#ERR alpha 0..1"); return; } g_alpha = v; reply("#OK alpha=%g", (double)v); }
    else if (!strcmp(a1, "dmode"))    { if (v != 0 && v != 1) { reply("#ERR dmode 0|1"); return; } g_dmode = (int32_t)v; reply("#OK dmode=%d", (int)g_dmode); }
    else if (!strcmp(a1, "dir"))      { if (v != 1 && v != -1) { reply("#ERR dir 1|-1"); return; } g_dir = (int32_t)v; reply("#OK dir=%d", (int)g_dir); }
    else if (!strcmp(a1, "spdwin"))   { if (v < 1 || v > 250) { reply("#ERR spdwin 1..250 (ms)"); return; } g_spdwin = (int32_t)v; reply("#OK spdwin=%d", (int)g_spdwin); }
    else if (!strcmp(a1, "txdiv"))    { if (v < 1 || v > 1000) { reply("#ERR txdiv 1..1000"); return; } g_txdiv = (int32_t)v; reply("#OK txdiv=%d", (int)g_txdiv); }
    else reply("#ERR parametro desconhecido: %s", a1);

  } else if (!strcmp(cmd, "ctrl")) {
    if (a1 && !strcmp(a1, "on")) {
      if (!s_mpuOk) { reply("#ERR MPU indisponivel"); return; }
      g_manualPwm = 0; g_ctrlJustOn = true; g_ctrlOn = true;
      reply("#OK ctrl=on");
    } else if (a1 && !strcmp(a1, "off")) {
      g_ctrlOn = false; g_manualPwm = 0;
      reply("#OK ctrl=off");
    } else reply("#ERR uso: ctrl on|off");

  } else if (!strcmp(cmd, "stop")) {
    g_ctrlOn = false; g_manualPwm = 0; g_stop = true;
    reply("#OK stop");

  } else if (!strcmp(cmd, "cal")) {
    if (g_ctrlOn) { reply("#ERR desligue o controle antes (ctrl off)"); return; }
    g_calReq = true;
    reply("#OK calibrando giro por 1 s (mantenha a moto parada)");

  } else if (!strcmp(cmd, "step")) {
    float p, ms;
    if (!a1 || !a2 || !parseNum(a1, p) || !parseNum(a2, ms)) { reply("#ERR uso: step <pwm> <ms>"); return; }
    if (g_ctrlOn) { reply("#ERR desligue o controle antes (ctrl off)"); return; }
    if (p < -PWM_MAX || p > PWM_MAX || ms < 1 || ms > 60000) { reply("#ERR pwm -1023..1023, ms 1..60000"); return; }
    g_stepPwm = (int32_t)p; g_stepMs = (int32_t)ms; g_stepReq = true;
    reply("#OK step pwm=%d ms=%d", (int)p, (int)ms);

  } else if (!strcmp(cmd, "status")) {
    printStatus();
  } else if (!strcmp(cmd, "clear")) {
    g_clrStats = true; g_drops = 0; reply("#OK estatisticas zeradas");
  } else if (!strcmp(cmd, "help")) {
    printHelp();
  } else {
    reply("#ERR comando desconhecido: %s (digite help)", cmd);
  }
}

void commTask(void *) {
  char line[96]; size_t ll = 0;
  Rec r;
  for (;;) {
    // 1) telemetria -> serial (em lote)
    size_t olen = 0;
    int n = 0;
    while (n < 200 && xQueueReceive(qTx, &r, 0) == pdTRUE) {
      n++;
      if (olen + 200 > sizeof(outBuf)) { Serial.write((uint8_t *)outBuf, olen); olen = 0; }
      if (r.mask != commLastMask) { olen += writeHeader(outBuf + olen, sizeof(outBuf) - olen, r.mask); commLastMask = r.mask; }
      olen += fmtRec(outBuf + olen, sizeof(outBuf) - olen, r);
    }
    if (olen) Serial.write((uint8_t *)outBuf, olen);

    // 2) eventos da ctrlTask
    uint8_t e;
    while (xQueueReceive(qEvt, &e, 0) == pdTRUE) {
      switch (e) {
        case EVT_ANGLE_LIMIT: reply("#EVT,angle_limit,ctrl=off,angle=%.2f", (double)s_angle); break;
        case EVT_MPU_LOST:    reply("#EVT,mpu_lost,ctrl=off"); break;
        case EVT_MPU_OK:      reply("#EVT,mpu_ok"); break;
        case EVT_CAL_DONE:    reply("#EVT,cal_done,gyro_bias=%.4f", (double)s_gyroBias); break;
        case EVT_STEP_DONE:   reply("#EVT,step_done"); break;
      }
    }

    // 3) comandos recebidos
    while (Serial.available()) {
      int ch = Serial.read();
      if (ch == '\n' || ch == '\r') {
        if (ll) { line[ll] = '\0'; handleCommand(line); ll = 0; }
      } else if (ll < sizeof(line) - 1) {
        line[ll++] = (char)ch;
      }
    }
    vTaskDelay(1);
  }
}

// ============================ Setup / loop ============================
void setup() {
  Serial.begin(SERIAL_BAUD);

  pinMode(PIN_TRAC_IN1, OUTPUT); digitalWrite(PIN_TRAC_IN1, LOW);   // ponte de tracao inativa
  pinMode(PIN_TRAC_IN2, OUTPUT); digitalWrite(PIN_TRAC_IN2, LOW);

  // PWM do volante: 25 kHz, 10 bits (duty 0..1023)
  pwmInit(PIN_VOL_IN1, CH_VOL_IN1, PWM_FREQ, PWM_RES);
  pwmInit(PIN_VOL_IN2, CH_VOL_IN2, PWM_FREQ, PWM_RES);
  setMotor(0);

  // I2C: display e MPU no mesmo barramento
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(I2C_FREQ);
  Wire.setTimeOut(20);

  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false);
  if (oledOk) {
    display.setRotation(0);
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.print("Iniciando...");
    display.display();
  }
  Wire.setClock(I2C_FREQ);          // a biblioteca restaura 100 kHz depois de cada transacao propria

  mpuOkFlag = mpuInit();
  s_mpuOk = mpuOkFlag;

  // PCNT no photoswitch
  pinMode(PIN_PHOTO, INPUT_PULLUP);
  pcntInit();

  qTx  = xQueueCreate(400, sizeof(Rec));
  qEvt = xQueueCreate(8, sizeof(uint8_t));

  if (configTICK_RATE_HZ < 1000) Serial.println("#WARN tick do FreeRTOS < 1 kHz: taxa de amostragem sera menor");
  Serial.printf("#BOOT selfbalance_dinamica mpu=%d oled=%d pprev=%d (digite help)\n", (int)mpuOkFlag, (int)oledOk, DEFAULT_PPREV);

  xTaskCreatePinnedToCore(controlTask, "ctrl", 6144, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
  xTaskCreatePinnedToCore(commTask,    "comm", 8192, nullptr, 2, nullptr, 0);

  g_calReq = true;                  // calibra o bias do giro no boot (moto parada por 1 s)
}

void loop() {
  static uint32_t next = 0;
  uint32_t now = micros();
  if ((int32_t)(now - next) >= 0 && oledOk && !frameReady && !frameBusy) {
    renderFrame();
    memcpy(txBuf, display.getBuffer(), sizeof(txBuf));
    __sync_synchronize();
    frameReady = true;
    next += 1000000UL / DISPLAY_HZ;
    if ((int32_t)(now - next) > 0) next = now + 1000000UL / DISPLAY_HZ;
  }
  vTaskDelay(1);
}
