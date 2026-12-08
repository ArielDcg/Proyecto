"""Punto de entrada automatico al energizar la ESP-WROOM-32.

Subir junto con mando_main.py, mando_config.py y kinematic.py a la raiz (/)
de la placa en MicroPython para que arranque sin necesidad de Thonny.
"""

from mando_main import main

main()
