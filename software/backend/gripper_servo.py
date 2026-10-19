"""Control del servo de la pinza (MG996R) por GPIO de la Raspberry Pi.

Esto NO pasa por la Octopus/Klipper: el servo se alimenta de un conversor DC-DC aparte (5-6V, no el riel
de 5V de la Pi) y la señal PWM sale de un GPIO de la Pi (por defecto BCM18 = pin fisico 12). Usa gpiozero
(backend lgpio) para generar los pulsos de 50Hz que espera un servo de RC.

gpiozero vive en los paquetes del sistema (apt), no en pip — el venv del backend lo ve via un archivo
.pth que agrega /usr/lib/python3/dist-packages (ver venv/lib/python3.13/site-packages/system-gpio.pth).
"""

import asyncio
import os

PIN = int(os.environ.get("COBOT_GRIPPER_PIN", "18"))  # BCM18 = pin fisico 12
OPEN_DEG = float(os.environ.get("COBOT_GRIPPER_OPEN_DEG", "90"))
CLOSED_DEG = float(os.environ.get("COBOT_GRIPPER_CLOSED_DEG", "0"))
# Tras moverse, se deja de mandar pulsos (el servo no sostiene torque, no zumba, no calienta de mas).
# 0 o negativo = mantener el pulso siempre (usar si el mecanismo necesita sostenerse con el servo).
DETACH_S = float(os.environ.get("COBOT_GRIPPER_DETACH_S", "0.6"))
MIN_PULSE_S = float(os.environ.get("COBOT_GRIPPER_MIN_PULSE_MS", "0.5")) / 1000
MAX_PULSE_S = float(os.environ.get("COBOT_GRIPPER_MAX_PULSE_MS", "2.5")) / 1000

_servo = None
_error = None
_detach_task = None


def _init():
    global _servo, _error
    if _servo is not None or _error is not None:
        return
    try:
        from gpiozero import AngularServo

        # initial_angle=None: al crear el objeto NO manda ningun pulso (no se mueve solo al arrancar el
        # backend o al consultar /api/status) — recien se mueve cuando se llama set_open() de verdad.
        _servo = AngularServo(
            PIN, initial_angle=None, min_angle=0, max_angle=180,
            min_pulse_width=MIN_PULSE_S, max_pulse_width=MAX_PULSE_S,
        )
    except Exception as e:
        _error = str(e)
        print(f"[gripper_servo] no disponible en GPIO{PIN}: {e}", flush=True)


def available():
    _init()
    return _servo is not None


def error():
    _init()
    return _error


def set_open(open_: bool):
    """Mueve el servo a la posicion abierta/cerrada (instantaneo: solo cambia el ciclo de trabajo del PWM).
    Lanza RuntimeError si el servo no esta disponible. El detach (soltar el pulso) queda agendado aparte,
    sin bloquear a quien llama."""
    _init()
    if _servo is None:
        raise RuntimeError(_error or "servo no inicializado")
    global _detach_task
    if _detach_task is not None and not _detach_task.done():
        _detach_task.cancel()
    _servo.angle = OPEN_DEG if open_ else CLOSED_DEG
    if DETACH_S > 0:
        async def _detach_later():
            try:
                await asyncio.sleep(DETACH_S)
                _servo.detach()
            except asyncio.CancelledError:
                pass

        _detach_task = asyncio.create_task(_detach_later())
