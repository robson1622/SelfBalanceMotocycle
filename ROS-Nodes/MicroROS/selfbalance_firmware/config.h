#pragma once
#include <Arduino.h>

/*
 * Configuracao central do firmware Self Balance Motorcycle (ESP32-S3 SuperMini).
 * Tudo que e pino, constante de tempo, topico ou credencial fica aqui.
 */

// ============================== Pinagem (descricao_firmware.md) ==============================
// ATENCAO: o documento lista GPIO1 como "SDL" e GPIO2 como "SDA". O hardware validado em
// testeSensoresAtuadores.cpp (e em main_dinamica.c) usa SDA = GPIO1 e SCL = GPIO2, entao e isso
// que esta aqui. Se a sua placa for o oposto, basta trocar estes dois defines.
#define PIN_I2C_SDA          1
#define PIN_I2C_SCL          2
#define PIN_INERTIAL_IN1     3      // volante de inercia (IN1/IN2 da ponte H)
#define PIN_INERTIAL_IN2     4
#define PIN_SERVO            5      // servo do guidao
#define PIN_PHOTO            7      // LED photoswitch do volante (PCNT)
#define PIN_MOVE_IN1         8      // motor de tracao
#define PIN_MOVE_IN2         9

// ============================== I2C / Display ==============================
#define I2C_FREQ_HZ         400000UL
#define OLED_ADDR           0x3C
#define OLED_WIDTH          128
#define OLED_HEIGHT         32
#define OLED_ROTATION       0       // 0 = normal, 2 = 180 graus
#define OLED_CHUNK_BYTES    16      // bytes enviados por ciclo (512 / 16 = 32 ciclos por frame)
#define DISPLAY_HZ          24

// ============================== MPU6050 / AngleSensor ==============================
#define MPU_DLPF_CFG        2       // 94 Hz acel / 98 Hz giro, saida a 1 kHz
#define GYRO_SIGN           1.0f    // troque para -1.0f se o giro vier com sinal invertido
#define RAD2DEG_F           57.29578f
#define ANGLE_ALPHA_DEFAULT 0.995f  // filtro complementar (0 = so acelerometro)
#define MPU_FAILS_BEFORE_LOST 10
#define MPU_RETRY_MS        1000
#define GYRO_CAL_SAMPLES    1000    // 1 s a 1 kHz

// ============================== Motores / PWM ==============================
#define MOTOR_PWM_FREQ      25000
#define MOTOR_PWM_RES       10
#define MOTOR_PWM_MAX       1023    // setPWMValue(): -1023 .. 1023

// Servo (50 Hz, 12 bits: 4096 passos em 20 ms; 0,5 ms = 102, 2,5 ms = 512)
#define SERVO_PWM_FREQ      50
#define SERVO_PWM_RES       12
#define SERVO_PWM_CHANNEL   4       // canais 0..3 ficam com os motores
#define SERVO_DUTY_MIN      102
#define SERVO_DUTY_MAX      512
#define SERVO_ANGLE_MIN     20.0f   // value 0   -> 20 graus
#define SERVO_ANGLE_MAX     140.0f  // value 255 -> 140 graus
#define SERVO_CENTER_VALUE  128
#define STEER_INVERT        0       // 1 inverte esquerda/direita do guidao

// ============================== SpeedSensor (PCNT) ==============================
#define SPEED_PULSES_PER_REV_DEFAULT 256
#define SPEED_WINDOW_MS_DEFAULT      20
#define SPEED_GLITCH_NS              1000
#define SPEED_BOTH_EDGES             0   // 0 = so borda de subida; 1 = as duas

// ============================== ControlPID ==============================
#define PID_PERIOD_TICKS    1       // 1 tick = 1 ms (FreeRTOS a 1000 Hz) -> 1 kHz
#define PID_KP_INIT         0.0f    // valores iniciais (sobrescritos pelo topico de ganhos)
#define PID_KI_INIT         0.0f
#define PID_KD_INIT         0.0f
#define PID_ANGMAX_DEFAULT  30.0f   // graus: acima disso o controle desliga sozinho
#define PID_TELEMETRY_QUEUE 400

// ============================== Terminal (UART) ==============================
#define TERMINAL_PORT       Serial  // use Serial0 para forcar os pinos TX/RX fisicos com USB-CDC no boot
#define TERMINAL_BAUD       115200  // 115200 nao comporta 1 kHz; com 115200 use "set txdiv 10"

// ============================== Wi-Fi / micro-ROS ==============================
static char WIFI_SSID[] = "TONROB";
static char WIFI_PASS[] = "37geladeira34tonrob";
static char AGENT_IP[]  = "192.168.1.112";
#define AGENT_PORT          8888

#define NODE_BALANCE_NAME        "balance_node"
#define NODE_CONTROL_NAME        "control_node"
#define TOPIC_BALANCE_TELEMETRY  "/selfbalance/balance/telemetry"  // Float32MultiArray [angulo_deg, taxa_dps, vel_rpm, pwm]
#define TOPIC_PID_GAINS          "/selfbalance/balance/pid_gains"   // Float32MultiArray [kp, ki, kd]
#define TOPIC_CONTROL_TELEMETRY  "/selfbalance/control/telemetry"   // Float32MultiArray [guidao, tracao, pwm_tracao]
#define TOPIC_CONTROL_CMD        "/selfbalance/control/cmd"         // Float32MultiArray [guidao -1..1, tracao -1..1]

#define ROS_PUBLISH_PERIOD_MS    50     // 20 Hz
#define CMD_TIMEOUT_MS           1000   // sem comando por este tempo => tracao 0
#define MICROROS_EXECUTOR_HANDLES 4
