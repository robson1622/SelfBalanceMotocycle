#!/usr/bin/env python3
"""
No de comando (computador) da Self Balance Motorcycle.

 - Assina 'joy' (sensor_msgs/Joy, publicado pelo joystick_node) e publica o par [guidao, tracao],
   ambos em [-1, 1], em /selfbalance/control/cmd a 20 Hz.
 - Terminal interativo: ajusta Kp/Ki/Kd, comanda guidao e tracao, mostra/oculta a telemetria da moto.
 - Assina a telemetria dos nos da moto e a imprime (limitada a 2 Hz por topico).
"""
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_msgs.msg import Float32MultiArray

TOPIC_CMD = '/selfbalance/control/cmd'                 # [guidao, tracao]
TOPIC_GAINS = '/selfbalance/balance/pid_gains'         # [kp, ki, kd]
TOPIC_BALANCE = '/selfbalance/balance/telemetry'       # [angulo_deg, taxa_dps, vel_rpm, pwm]
TOPIC_CONTROL = '/selfbalance/control/telemetry'       # [guidao, tracao, pwm_tracao]

LABELS = {
    'balance': ('angulo_deg', 'taxa_dps', 'vel_rpm', 'pwm'),
    'control': ('guidao', 'tracao', 'pwm_tracao'),
}

HELP = """Comandos:
  pid <kp> <ki> <kd>      envia as constantes do PID (aplicadas na hora, sem reiniciar o MCU)
  steer <-1..1>           guidao (negativo = esquerda); passa a comandar pelo terminal
  trac <-1..1>            tracao (positivo = frente, negativo = re); idem
  stop                    guidao 0 e tracao 0 (modo terminal)
  joy                     volta a comandar pelo joystick
  show|hide <balance|control|all>   mostra / oculta a exibicao de um topico de telemetria
  status                  modo atual, comando enviado, ultimos ganhos, topicos exibidos
  help                    esta ajuda
  quit                    sai (envia comando zero antes)"""


def clamp(x, lo=-1.0, hi=1.0):
    return max(lo, min(hi, x))


class CommandNode(Node):
    def __init__(self):
        super().__init__('command_node')

        # Mapeamento do joystick (joystick_node: axes[0]=ABS_X, [1]=ABS_Y, [2]=ABS_RX, [3]=ABS_RY).
        # Obs.: os gatilhos (axes[4], [5]) vao de 0 a 255 e o joystick_node divide por 32767,
        # entao ficam em ~0..0,008 e nao servem como eixo. Por isso a tracao usa o analogico direito.
        self.declare_parameter('axis_steer', 0)          # analogico esquerdo, eixo X
        self.declare_parameter('axis_traction', 3)       # analogico direito, eixo Y
        self.declare_parameter('invert_steer', False)
        self.declare_parameter('invert_traction', True)  # no evdev, "para cima" e negativo
        self.declare_parameter('deadzone', 0.10)
        self.declare_parameter('max_traction', 1.0)      # limite de tracao em [0, 1]
        self.declare_parameter('cmd_rate_hz', 20.0)
        self.declare_parameter('joy_timeout_s', 0.5)     # sem 'joy' por este tempo => comando zero
        self.declare_parameter('print_period_s', 0.5)

        self.mode = 'joy'                                # 'joy' ou 'term'
        self.joy_steer = 0.0
        self.joy_trac = 0.0
        self.last_joy = 0.0
        self.term_steer = 0.0
        self.term_trac = 0.0
        self.last_cmd = (0.0, 0.0)
        self.last_gains = None
        self.show = {'balance': True, 'control': True}
        self.last_print = {'balance': 0.0, 'control': 0.0}

        self.pub_cmd = self.create_publisher(Float32MultiArray, TOPIC_CMD, 10)
        self.pub_gains = self.create_publisher(Float32MultiArray, TOPIC_GAINS, 10)
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        # A moto publica em best effort: o assinante precisa ser best effort tambem.
        self.create_subscription(Float32MultiArray, TOPIC_BALANCE, self.on_balance, qos_profile_sensor_data)
        self.create_subscription(Float32MultiArray, TOPIC_CONTROL, self.on_control, qos_profile_sensor_data)
        self.create_timer(1.0 / float(self.get_parameter('cmd_rate_hz').value), self.publish_cmd)

        self.get_logger().info('No de comando iniciado (digite help)')

    # ------------------------------------------------------------------ joystick -> comando
    def _axis(self, msg, idx):
        v = msg.axes[idx] if 0 <= idx < len(msg.axes) else 0.0
        dz = float(self.get_parameter('deadzone').value)
        if abs(v) < dz:
            return 0.0
        mag = clamp((abs(v) - dz) / (1.0 - dz), 0.0, 1.0)      # reescala para voltar a chegar em 1
        return mag if v > 0 else -mag

    def on_joy(self, msg):
        steer = self._axis(msg, int(self.get_parameter('axis_steer').value))
        trac = self._axis(msg, int(self.get_parameter('axis_traction').value))
        if self.get_parameter('invert_steer').value:
            steer = -steer
        if self.get_parameter('invert_traction').value:
            trac = -trac
        max_t = clamp(float(self.get_parameter('max_traction').value), 0.0, 1.0)
        self.joy_steer = clamp(steer)
        self.joy_trac = clamp(trac * max_t)
        self.last_joy = time.monotonic()

    def publish_cmd(self):
        if self.mode == 'joy':
            fresh = (time.monotonic() - self.last_joy) < float(self.get_parameter('joy_timeout_s').value)
            steer, trac = (self.joy_steer, self.joy_trac) if fresh else (0.0, 0.0)
        else:
            steer, trac = self.term_steer, self.term_trac
        steer, trac = clamp(steer), clamp(trac)
        self.last_cmd = (steer, trac)
        msg = Float32MultiArray()
        msg.data = [float(steer), float(trac)]
        self.pub_cmd.publish(msg)

    # ------------------------------------------------------------------ telemetria da moto
    def _print_topic(self, key, msg):
        if not self.show[key]:
            return
        now = time.monotonic()
        if now - self.last_print[key] < float(self.get_parameter('print_period_s').value):
            return
        self.last_print[key] = now
        vals = ' '.join(f'{name}={v:+.2f}' for name, v in zip(LABELS[key], msg.data))
        print(f'[{key}] {vals}')

    def on_balance(self, msg):
        self._print_topic('balance', msg)

    def on_control(self, msg):
        self._print_topic('control', msg)

    # ------------------------------------------------------------------ terminal
    def handle(self, line):
        """Executa um comando do terminal. Retorna False para sair."""
        parts = line.split()
        if not parts:
            return True
        cmd, args = parts[0].lower(), parts[1:]

        try:
            if cmd in ('quit', 'exit', 'q'):
                return False

            elif cmd == 'help':
                print(HELP)

            elif cmd == 'pid':
                if len(args) != 3:
                    print('uso: pid <kp> <ki> <kd>')
                else:
                    kp, ki, kd = (float(a) for a in args)
                    msg = Float32MultiArray()
                    msg.data = [kp, ki, kd]
                    self.pub_gains.publish(msg)
                    self.last_gains = (kp, ki, kd)
                    print(f'PID enviado: kp={kp} ki={ki} kd={kd}')

            elif cmd == 'steer':
                self.term_steer = clamp(float(args[0]))
                self.mode = 'term'
                print(f'guidao={self.term_steer:+.2f} (modo terminal)')

            elif cmd == 'trac':
                self.term_trac = clamp(float(args[0]))
                self.mode = 'term'
                print(f'tracao={self.term_trac:+.2f} (modo terminal)')

            elif cmd == 'stop':
                self.term_steer = self.term_trac = 0.0
                self.mode = 'term'
                print('guidao=0 tracao=0 (modo terminal)')

            elif cmd == 'joy':
                self.mode = 'joy'
                print('comando pelo joystick')

            elif cmd in ('show', 'hide'):
                key = args[0].lower()
                keys = list(self.show) if key == 'all' else [key]
                if any(k not in self.show for k in keys):
                    print('uso: show|hide <balance|control|all>')
                else:
                    for k in keys:
                        self.show[k] = (cmd == 'show')
                    print('exibindo: ' + (', '.join(k for k, v in self.show.items() if v) or 'nenhum'))

            elif cmd == 'status':
                shown = ', '.join(k for k, v in self.show.items() if v) or 'nenhum'
                print(f'modo={self.mode} cmd=[guidao {self.last_cmd[0]:+.2f}, tracao {self.last_cmd[1]:+.2f}] '
                      f'ganhos={self.last_gains} exibindo={shown}')

            else:
                print(f'comando desconhecido: {cmd} (digite help)')

        except (ValueError, IndexError):
            print('argumento invalido (digite help)')
        return True

    def shutdown(self):
        """Envia comando zero antes de sair."""
        msg = Float32MultiArray()
        msg.data = [0.0, 0.0]
        self.pub_cmd.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CommandNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print(HELP)
    try:
        while rclpy.ok():
            if not node.handle(input('> ')):
                break
    except (EOFError, KeyboardInterrupt):
        pass
    finally:
        node.shutdown()
        time.sleep(0.1)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
