#!/usr/bin/env python3
import sys
import termios
import tty
import select
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

MENU_MSG = """
============================================================
   CONTROL DE MISIÓN - AUTEL EVO MAX 4T (STN 500 kV)
============================================================
 [p] : PAUSAR vuelo y sostener posición actual (Hover)
 [r] : ROTAR sobre el eje Z (Giro de inspección panorámica)
 [s] : DETENER rotación (Mantiene posición en Hover)
 [l] : DESCENDER de manera controlada al suelo (Z = 0.5 m)
 [c] : REANUDAR misión (Asciende a 55 m y sigue la ruta)
 [q] : Salir del panel de teclado
============================================================
"""


class MissionKeyboardController(Node):
    def __init__(self):
        super().__init__('mission_keyboard_controller')
        self.pub_cmd = self.create_publisher(String, '/mission_cmd', 10)
        self.settings = termios.tcgetattr(sys.stdin)
        print(MENU_MSG)

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def run(self):
        key_map = {
            'p': ('PAUSE', 'Vuelo PAUSADO -> Sosteniendo posición actual.'),
            'r': ('ROTATE_Z', 'ROTACIÓN Z activa -> Girando sobre su propio eje.'),
            's': ('PAUSE', 'Rotación detenida -> Sosteniendo posición (Hover).'),
            'l': ('LAND', 'DESCENSO controlado iniciado hacia el suelo.'),
            'c': ('RESUME', 'REANUDANDO vuelo -> Ascendiendo a 55 m y continuando ruta.')
        }

        try:
            while rclpy.ok():
                key = self.get_key().lower()
                if key in key_map:
                    cmd_str, log_text = key_map[key]
                    msg = String()
                    msg.data = cmd_str
                    self.pub_cmd.publish(msg)
                    print(f'>> Comando enviado [{cmd_str}]: {log_text}')
                elif key == 'q' or key == '\x03':  # 'q' o Ctrl+C
                    print('\nCerrando panel de control por teclado...')
                    break
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)


def main(args=None):
    rclpy.init(args=args)
    node = MissionKeyboardController()
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
