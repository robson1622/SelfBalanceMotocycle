# Guia de Configuração e Execução — ROS 2 e micro-ROS

Este diretório contém os dois subsistemas de software responsáveis pela comunicação distribuída da motocicleta autoequilibrante:

1. **Firmware micro-ROS (ESP32-S3 Zero):** Executa os nós embarcados (`balance_node` e `control_node`), a malha de controle PID a 1 kHz, a leitura dos sensores e o acionamento dos motores.
2. **Nó de Comando (`selfbalance_command`):** Pacote ROS 2 em Python executado no computador hospedeiro (Ubuntu 22.04 LTS) para teleoperação via joystick, envio de ganhos PID e monitoramento de telemetria.

---

## Pré-requisitos

- **Sistema Operacional (Host):** Ubuntu 22.04 LTS
- **Distribuição ROS 2:** ROS 2 Humble Hawksbill instalado em `/opt/ros/humble`
- **IDE Embarcada:** Arduino IDE (com suporte a placas ESP32 instalado)
- **Hardware:** Placa **ESP32-S3 Zero** (selecionada como *ESP32S3 Dev Module* na Arduino IDE) e cabo USB

---

## 1. Instalação e Execução do micro-ROS Agent (Computador)

Para interfaciar os nós micro-ROS do microcontrolador com a rede ROS 2 do computador via Wi-Fi (UDP), é necessário compilar e executar o **micro-ROS Agent**.

1. Siga o tutorial oficial do Vulcanexus / micro-ROS para preparar o ambiente e compilar o agente no Linux:
   - 🔗 [Tutorial Oficial micro-ROS — First Application Linux](https://micro.vulcanexus.org/docs/tutorials/core/first_application_linux/)

2. Após concluir a compilação do workspace do agente, inicie o servidor UDP na porta `8888`:

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

> **Nota:** Mantenha este terminal aberto durante toda a operação da motocicleta.

---

## 2. Configuração e Gravação do Firmware micro-ROS (ESP32-S3 Zero)

Dentro do diretório do firmware micro-ROS neste repositório encontra-se a **biblioteca `micro_ros_arduino` já pré-compilada para o ESP32-S3 Zero** (arquitetura Xtensa LX7).

### Passo 2.1 — Instalar a Biblioteca no Arduino
1. Localize a pasta da biblioteca `micro_ros_arduino` compilada dentro do diretório do micro-ROS.
2. Copie essa pasta para o diretório de bibliotecas da sua Arduino IDE:
   ```bash
   ~/Arduino/libraries/
   ```
   *(Caso a Arduino IDE já esteja aberta, reinicie-a para que a biblioteca seja reconhecida).*

### Passo 2.2 — Configurar Rede Wi-Fi e IP do Host (`config.h`)
1. No terminal do Ubuntu 22.04 LTS, descubra o endereço IP local da sua máquina na rede Wi-Fi executando:
   ```bash
   ip a
   ```
   *(Copie o endereço IPv4 da sua interface sem fio, por exemplo `192.168.1.100`).*

2. Abra o projeto do firmware na Arduino IDE, acesse o arquivo **`config.h`** e preencha suas credenciais de rede e o IP do computador:
   ```cpp
   static char WIFI_SSID[] = "SUA_REDE_WIFI";
   static char WIFI_PASS[] = "SUA_SENHA_WIFI";
   static char AGENT_IP[]  = "192.168.1.100"; // Cole aqui o IP obtido com 'ip a'
   #define AGENT_PORT          8888
   ```
   > **Importante:** O computador e o ESP32-S3 devem estar conectados na mesma rede Wi-Fi (2.4 GHz).

### Passo 2.3 — Compilar e Gravar no Microcontrolador
1. Conecte o **ESP32-S3 Zero** à porta USB do computador.
2. Na Arduino IDE, selecione a placa **ESP32S3 Dev Module** e a porta serial correspondente (`/dev/ttyACM0` ou `/dev/ttyUSB0`).
3. Compile e faça o upload (*Carregar*) do firmware para o microcontrolador.
4. Após a conclusão da gravação, **pressione o botão RESET** no ESP32-S3 Zero.
5. Verifique o **display OLED** da motocicleta: ele exibirá imediatamente as informações dos sensores (ângulo, velocidade do volante) e o status de conexão com o agente ROS (`ROS:OK`).

---

## 3. Instalação e Execução do Nó de Comando (`selfbalance_command`)

Em um **novo terminal** no Ubuntu 22.04 LTS, siga os passos abaixo para compilar e executar o pacote ROS 2 do computador:

```bash
# 1. Adicione o pacote ao seu workspace ROS 2
cd ~/$seu_workspace/src
unzip ~/Downloads/selfbalance_command.zip     # ajuste o caminho do zip ou copie a pasta diretamente

# 2. Compile o pacote
cd ~/$seu_workspace
source /opt/ros/humble/setup.bash
colcon build --packages-select selfbalance_command

# 3. Carregue o workspace e rode o nó de comando
source install/setup.bash
ros2 run selfbalance_command command_node
```

---

## 4. Comandos Disponíveis no Terminal Interativo

Com o `command_node` em execução, você pode controlar a motocicleta pelo **joystick** ou digitar comandos diretamente no console:

| Comando | Descrição |
| :--- | :--- |
| `pid <kp> <ki> <kd>` | Envia novas constantes PID para o ESP32-S3 em tempo real (sem reiniciar o MCU). |
| `pid on` / `pid off` | Liga ou desliga a malha de estabilização (equivalente ao botão `308` do joystick). |
| `level <1-4>` | Ajusta o limite máximo de tração em quartos: `1` (25%), `2` (50%), `3` (75%), `4` (100%). |
| `steer <-1..1>` | Comanda o esterçamento do guidão pelo terminal (valores negativos = esquerda). |
| `trac <-1..1>` | Comanda a tração pelo terminal (`+` = frente, `-` = ré). |
| `stop` | Zera imediatamente o guidão e a tração. |
| `joy` | Retorna o controle da motocicleta para o joystick físico. |
| `show` / `hide <balance\|control\|all>` | Exibe ou oculta a impressão da telemetria no terminal. |
| `status` | Mostra o modo atual, status do joystick, ganhos ativos e comandos enviados. |
| `help` | Lista todos os comandos disponíveis. |
| `quit` | Encerra o nó enviando comando zero de segurança para os motores. |