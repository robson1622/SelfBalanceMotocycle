#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
import evdev
from evdev import InputDevice, ecodes
import threading
import time

class JoystickNode(Node):
    def __init__(self):
        super().__init__('joystick_node')
        self.pub = self.create_publisher(Joy, 'joy', 10)
        self.device = None
        self.device_path = '/dev/input/event16'  # ajuste conforme seu dispositivo
        self.device_name = 'Microsoft X-Box 360 pad'
        self.lock = threading.Lock()
        self.latest_axes = []
        self.latest_buttons = []
        self.connected = False
        self.running = True

        # Thread de leitura do dispositivo (com reconexão automática)
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()

        # Temporizador de publicação 30Hz
        self.timer = self.create_timer(1.0 / 30.0, self._publish_callback)

        self.get_logger().info('Nó Joy iniciado (30Hz)')

    def _find_device(self):
        """Encontra o dispositivo pelo nome, retorna None se não encontrar."""
        for path in evdev.list_devices():
            try:
                dev = InputDevice(path)
                if self.device_name in dev.name:
                    return dev
                dev.close()
            except (OSError, PermissionError):
                pass
        return None

    def _reader_loop(self):
        """Thread de leitura: responsável por conectar, ler, reconectar."""
        while self.running:
            # Tenta conectar
            with self.lock:
                if self.device is None:
                    dev = self._find_device()
                    if dev is None:
                        if self.connected:
                            self.get_logger().warn('Controle desconectado, aguardando reconexão...')
                            self.connected = False
                        time.sleep(1.0)
                        continue
                    self.device = dev
                    self.connected = True
                    self.get_logger().info(f'Controle conectado: {dev.name} ({dev.path})')
                    # Inicializa arrays de estado de tamanho fixo
                    self.latest_axes = [0.0] * 8
                    self.latest_buttons = [0] * 16

            # Lê eventos (bloqueante)
            try:
                for event in self.device.read_loop():
                    if not self.running:
                        break
                    with self.lock:
                        if event.type == ecodes.EV_ABS:
                            # Mapeia eixo para índice (simplificado, ajuste conforme seu controle)
                            idx = self._abs_to_index(event.code)
                            if idx is not None:
                                # Normaliza para -1.0 ~ 1.0
                                self.latest_axes[idx] = event.value / 32767.0
                        elif event.type == ecodes.EV_KEY:
                            idx = self._key_to_index(event.code)
                            if idx is not None:
                                self.latest_buttons[idx] = event.value
            except (OSError, IOError) as e:
                # Desconexão do dispositivo
                self.get_logger().warn(f'Dispositivo desconectado: {e}')
                with self.lock:
                    if self.device:
                        try:
                            self.device.close()
                        except Exception:
                            pass
                    self.device = None
                    self.connected = False
                time.sleep(0.5)  # Evita loop ocupado

    def _abs_to_index(self, code):
        """Mapeia código de eixo para índice no array axes."""
        mapping = {
            ecodes.ABS_X: 0, ecodes.ABS_Y: 1,   # analógico esquerdo
            ecodes.ABS_RX: 2, ecodes.ABS_RY: 3, # analógico direito
            ecodes.ABS_Z: 4, ecodes.ABS_RZ: 5,  # gatilhos
            ecodes.ABS_HAT0X: 6, ecodes.ABS_HAT0Y: 7,  # d-pad
        }
        return mapping.get(code)

    def _key_to_index(self, code):
        """Mapeia código de botão para índice no array buttons."""
        mapping = {
            ecodes.BTN_SOUTH: 0, ecodes.BTN_EAST: 1,
            ecodes.BTN_NORTH: 2, ecodes.BTN_WEST: 3,
            ecodes.BTN_TL: 4, ecodes.BTN_TR: 5,
            ecodes.BTN_START: 6, ecodes.BTN_SELECT: 7,
        }
        return mapping.get(code)

    def _publish_callback(self):
        """Publica 30Hz, apenas quando conectado."""
        with self.lock:
            if not self.connected:
                return
            msg = Joy()
            msg.axes = list(self.latest_axes)
            msg.buttons = list(self.latest_buttons)
            msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)

    def destroy_node(self):
        self.running = False
        if self.device:
            try:
                self.device.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = JoystickNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
