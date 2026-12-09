# Self-Balancing Robotic Motorcycle (ROS 2 & micro-ROS)

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-blue.svg)](https://docs.ros.org/)
[![micro-ROS](https://img.shields.io/badge/micro--ROS-ESP32--S3-brightgreen.svg)](https://micro.ros.org/)
[![Platform](https://img.shields.io/badge/Hardware-ESP32--S3%20Zero-orange.svg)]()

Projeto completo de uma **motocicleta robótica autoequilibrante** de duas rodas equipada com volante de inércia (*reaction wheel*) e controlada por meio de uma arquitetura distribuída baseada em **ROS 2** e **micro-ROS**.

Repositório oficial: [https://github.com/robson1622/SelfBalanceMotocycle.git](https://github.com/robson1622/SelfBalanceMotocycle.git)

---

## 📋 Visão Geral do Projeto

Veículos de duas rodas possuem dinâmica lateral intrinsecamente instável. Este projeto implementa uma plataforma mecatrônica capaz de manter seu equilíbrio lateral utilizando o torque de reação gerado por um volante de inércia acionado por um controlador PID discreto operando a **1 kHz** embarcado em um **ESP32-S3 Zero**, enquanto permite teleoperação remota via joystick e ajuste dinâmico de ganhos pela rede **ROS 2** via Wi-Fi (XRCE-DDS).

### Principais Funcionalidades
- **Estabilização Ativa (1 kHz):** Leitura inercial via MPU6050 com filtro complementar, medição de RPM do volante via sensor óptico (*photoswitch* + periférico PCNT em hardware) e malha PID embarcada.
- **Arquitetura Distribuída ROS 2 / micro-ROS:**
  - `balance_node` (MCU): Publica telemetria inercial, velocidade do volante e PWM; recebe ganhos $K_p, K_i, K_d$ e habilitação da malha em tempo real.
  - `control_node` (MCU): Recebe comandos normalizados de esterçamento e tração e publica o estado dos atuadores.
  - `command_node` (Host PC): Lê joystick diretamente via `evdev`, oferece interface interativa por terminal e monitora a telemetria da motocicleta.
- **Depuração Serial & Identificação de Sistemas:** Interface UART dedicada (`ControllerTerminal`) que permite operar a motocicleta de forma autônoma em bancada e exportar telemetria de alta taxa para sintonia de controladores no **MATLAB System Identification Toolbox**.

---

## 🛠️ Especificações de Hardware

| Subsistema | Componente / Especificação |
| :--- | :--- |
| **Microcontrolador** | ESP32-S3 Zero (Dual-Core Xtensa LX7, Wi-Fi integrado) |
| **Sensor Inercial (IMU)** | MPU6050 (Acelerômetro + Giroscópio via I2C a 400 kHz) |
| **Sensor de Rotação** | Chave óptica (*Photoswitch*) acoplada ao disco de inércia |
| **Motor do Volante** | Motor DC escovado 24V, 30W, torque nominal de $400\text{ gf}\cdot\text{cm}$ |
| **Motor de Tração** | Motor DC 5V acoplado à roda traseira |
| **Atuador de Direção** | Micro servomotor SG90 (9g) no garfo dianteiro |
| **Drivers de Potência** | 2x Pontes H DRV8871 (pico de até 3A) |
| **Alimentação & Regulação** | Bateria LiPo 3S (11.1V–12.6V, 450mAh, 35C) + PCI customizada com conversor Buck DC-DC (5.6V) |
| **Display Local** | OLED I2C SSD1306 ($128 \times 32$ pixels) |

---

## 📂 Estrutura do Repositório

```text
SelfBalanceMotocycle/
├── ROS-Nodes/                  # Códigos-fonte dos nós ROS 2 e micro-ROS (veja ROS-Nodes/README.md)
│   ├── <firmware_microros>/    # Projeto Arduino/C++ para ESP32-S3 Zero + biblioteca micro-ROS compilada
│   └── selfbalance_command/    # Pacote ROS 2 (Python) do nó de comando e teleoperação no computador
├── CAD/                        # Modelos 3D da estrutura mecânica (Autodesk Fusion 360 - V1 a V3)
├── PCB/                        # Arquivos de projeto da Placa de Circuito Impresso (Revisões 1 a 3)
└── README.md                   # Documentação principal do projeto
```

---

## 🚀 Como Executar

Para instruções detalhadas de instalação da biblioteca **micro-ROS**, gravação no **ESP32-S3 Zero**, inicialização do **micro-ROS Agent** e execução do nó de comando no **Ubuntu 22.04 LTS (ROS 2 Humble)**, consulte o guia específico:

👉 **[Guia de Execução dos Nós ROS 2 e micro-ROS (`ROS-Nodes/README.md`)](ROS-Nodes/readme.md)**

---

## 👥 Autores

- **Robson Borges dos Santos** — Universidade Tecnológica Federal do Paraná (UTFPR)
- **Rudinei Kuznier Silva** — Universidade Tecnológica Federal do Paraná (UTFPR)
