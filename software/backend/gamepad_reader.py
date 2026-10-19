"""Lee el mando (USB o Bluetooth) conectado directamente a la Raspberry Pi (no al
navegador) y mantiene su estado normalizado en memoria, en un hilo aparte
(evdev.read_loop() bloquea hasta que llega un evento nuevo).

Por que aca y no en el navegador: la Gamepad API del navegador solo ve
mandos enchufados en el dispositivo donde corre EL NAVEGADOR. Si la web se
mira desde el celular o por el tunel de Cloudflare, el navegador remoto
jamas va a ver un mando enchufado en la Raspberry. Leyendolo aca y
transmitiendo el estado por WebSocket (ver /ws/gamepad en main.py), el
brazo se controla con el mando de la Raspberry sin importar desde donde se
mire la pagina.

El estado se transmite con la misma forma que la Gamepad API del navegador
(axes: numeros -1..1, buttons: {pressed, value}), asi el frontend reusa el
mismo mapeo de joints que ya tenia pensado para un mando local.
"""

import threading
import time

import evdev
from evdev import ecodes

# Mismo orden que el "standard gamepad" del navegador para los indices que
# usa el frontend (0=cara inferior/Cruz, 4/5=LB-RB, 6/7=LT-RT analogicos,
# 8=Select/Share). Los demas indices se completan para no romper nada que
# los lea, pero el frontend actual solo usa los de arriba.
BUTTON_CODES = [
    ecodes.BTN_SOUTH, ecodes.BTN_EAST, ecodes.BTN_WEST, ecodes.BTN_NORTH,
    ecodes.BTN_TL, ecodes.BTN_TR, ecodes.BTN_TL2, ecodes.BTN_TR2,
    ecodes.BTN_SELECT, ecodes.BTN_START, ecodes.BTN_MODE,
    ecodes.BTN_THUMBL, ecodes.BTN_THUMBR,
]
# L2/R2 en la mayoria de los mandos (incluido el DualShock 4) llegan como
# eje analogico de presion (0..255), no solo como click digital. Si el
# mando los reporta asi, ese valor pisa al de BTN_TL2/BTN_TR2 para que el
# frontend reciba 0..1 en vez de 0/1 (igual que gp.buttons[6].value en la
# Gamepad API del navegador).
TRIGGER_AXIS_TO_BUTTON = {ecodes.ABS_Z: ecodes.BTN_TL2, ecodes.ABS_RZ: ecodes.BTN_TR2}
AXIS_CODES = [ecodes.ABS_X, ecodes.ABS_Y, ecodes.ABS_RX, ecodes.ABS_RY]

# El D-pad no es un eje analogico ni una tecla EV_KEY: es un "hat" digital
# (ABS_HAT0X/ABS_HAT0Y, valores -1/0/1). Se expone como 4 botones extra al
# final del array (indices despues de BUTTON_CODES) para que el frontend lo
# lea igual que cualquier otro boton {pressed, value}.
DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT = range(len(BUTTON_CODES), len(BUTTON_CODES) + 4)
NUM_BUTTONS = len(BUTTON_CODES) + 4

_IGNORE_NAME_SUBSTR = ("touchpad", "motion sensor", "consumer control")


class GamepadState:
    def __init__(self):
        self._lock = threading.Lock()
        self.connected = False
        self.name = None
        self._axes = [0.0] * len(AXIS_CODES)
        self._buttons = [{"pressed": False, "value": 0.0} for _ in range(NUM_BUTTONS)]
        self.path = None  # dispositivo evdev del mando (para la vibracion)
        self._touch = {}          # slot -> {"down": bool, "x": 0..1|None, "y": 0..1|None}
        self._touch_click = False

    def snapshot(self):
        with self._lock:
            fingers = [
                {"id": slot, "x": f["x"], "y": f["y"]}
                for slot, f in sorted(self._touch.items())
                if f["down"] and f["x"] is not None and f["y"] is not None
            ]
            return {
                "connected": self.connected,
                "name": self.name,
                "axes": list(self._axes),
                "buttons": [dict(b) for b in self._buttons],
                "touch": {"fingers": fingers, "click": self._touch_click},
            }

    def set_touch(self, slot, down=None, x=None, y=None):
        with self._lock:
            f = self._touch.setdefault(slot, {"down": False, "x": None, "y": None})
            if down is not None:
                f["down"] = down
                if not down:
                    f["x"] = f["y"] = None
            if x is not None:
                f["x"] = x
            if y is not None:
                f["y"] = y

    def set_touch_click(self, pressed):
        with self._lock:
            self._touch_click = pressed

    def clear_touch(self):
        with self._lock:
            self._touch = {}
            self._touch_click = False

    def set_connected(self, connected, name=None, path=None):
        with self._lock:
            self.connected = connected
            if name is not None:
                self.name = name
            self.path = path if connected else None
            if not connected:
                self._axes = [0.0] * len(AXIS_CODES)
                self._buttons = [{"pressed": False, "value": 0.0} for _ in range(NUM_BUTTONS)]

    def set_axis(self, code, value):
        with self._lock:
            self._axes[AXIS_CODES.index(code)] = value

    def set_trigger_axis(self, code, value):
        btn_code = TRIGGER_AXIS_TO_BUTTON[code]
        idx = BUTTON_CODES.index(btn_code)
        with self._lock:
            self._buttons[idx] = {"pressed": value > 0.05, "value": value}

    def set_button(self, code, pressed):
        idx = BUTTON_CODES.index(code)
        with self._lock:
            self._buttons[idx] = {"pressed": pressed, "value": 1.0 if pressed else 0.0}

    def set_dpad(self, is_x, value):
        """value: -1, 0 o 1 (crudo del hat). En X, -1=izquierda/+1=derecha;
        en Y, -1=arriba/+1=abajo (convencion tipica del hat en Linux)."""
        neg_idx, pos_idx = (DPAD_LEFT, DPAD_RIGHT) if is_x else (DPAD_UP, DPAD_DOWN)
        with self._lock:
            self._buttons[neg_idx] = {"pressed": value < 0, "value": 1.0 if value < 0 else 0.0}
            self._buttons[pos_idx] = {"pressed": value > 0, "value": 1.0 if value > 0 else 0.0}


state = GamepadState()


def _pick_device():
    """Primer dispositivo evdev con ejes Y botones (descarta el touchpad y
    los sensores de movimiento del DualShock 4, que son dispositivos evdev
    separados con el mismo mando)."""
    for path in evdev.list_devices():
        try:
            dev = evdev.InputDevice(path)
        except OSError:
            continue
        name = (dev.name or "").lower()
        if any(s in name for s in _IGNORE_NAME_SUBSTR):
            continue
        caps = dev.capabilities()
        if ecodes.EV_ABS in caps and ecodes.EV_KEY in caps:
            return dev
    return None


def _axis_scaler(dev, code):
    lo, hi = dev.absinfo(code).min, dev.absinfo(code).max
    span = (hi - lo) or 1
    if code in TRIGGER_AXIS_TO_BUTTON:
        return lambda v: max(0.0, min(1.0, (v - lo) / span))
    center = (lo + hi) / 2
    half = (span / 2) or 1
    return lambda v: max(-1.0, min(1.0, (v - center) / half))


def _run():
    while True:
        dev = _pick_device()
        if not dev:
            state.set_connected(False)
            time.sleep(2)
            continue

        scalers = {}
        for code in AXIS_CODES + list(TRIGGER_AXIS_TO_BUTTON.keys()):
            try:
                scalers[code] = _axis_scaler(dev, code)
            except OSError:
                pass

        # Algunos mandos (DualShock 4 incluido) mandan L2/R2 como eje
        # analogico (presion 0..255) Y ADEMAS como click digital al llegar a
        # fondo — si se procesan los dos, el click pisa el valor analogico
        # cada vez que llega, y si ese click rebota (tipico por Bluetooth)
        # el gatillo tiembla aunque el eje analogico este quieto. Con el eje
        # disponible, el click digital de esos dos botones se ignora.
        redundant_click_codes = {
            btn for axis, btn in TRIGGER_AXIS_TO_BUTTON.items() if axis in scalers
        }

        state.set_connected(True, dev.name, dev.path)
        try:
            for event in dev.read_loop():
                if event.type == ecodes.EV_KEY and event.code in BUTTON_CODES:
                    if event.code in redundant_click_codes:
                        continue
                    state.set_button(event.code, bool(event.value))
                elif event.type == ecodes.EV_ABS and event.code == ecodes.ABS_HAT0X:
                    state.set_dpad(True, event.value)
                elif event.type == ecodes.EV_ABS and event.code == ecodes.ABS_HAT0Y:
                    state.set_dpad(False, event.value)
                elif event.type == ecodes.EV_ABS and event.code in scalers:
                    scaled = scalers[event.code](event.value)
                    if event.code in TRIGGER_AXIS_TO_BUTTON:
                        state.set_trigger_axis(event.code, scaled)
                    else:
                        state.set_axis(event.code, scaled)
        except OSError:
            pass  # mando desenchufado a mitad de lectura
        finally:
            state.set_connected(False)
            time.sleep(1)


def _pick_touchpad():
    for path in evdev.list_devices():
        try:
            dev = evdev.InputDevice(path)
        except OSError:
            continue
        if "touchpad" in (dev.name or "").lower() and ecodes.EV_ABS in dev.capabilities():
            return dev
    return None


def _run_touchpad():
    """El trackpad del DualShock 4 es un dispositivo evdev APARTE (multitouch, hasta 2 dedos):
    posicion normalizada 0..1 de cada dedo y el clic al presionar el pad."""
    while True:
        dev = _pick_touchpad()
        if not dev:
            state.clear_touch()
            time.sleep(2)
            continue
        try:
            xi = dev.absinfo(ecodes.ABS_MT_POSITION_X)
            yi = dev.absinfo(ecodes.ABS_MT_POSITION_Y)
            xspan = (xi.max - xi.min) or 1
            yspan = (yi.max - yi.min) or 1
            slot = 0
            for ev in dev.read_loop():
                if ev.type == ecodes.EV_ABS:
                    if ev.code == ecodes.ABS_MT_SLOT:
                        slot = ev.value
                    elif ev.code == ecodes.ABS_MT_TRACKING_ID:
                        state.set_touch(slot, down=ev.value != -1)
                    elif ev.code == ecodes.ABS_MT_POSITION_X:
                        state.set_touch(slot, x=max(0.0, min(1.0, (ev.value - xi.min) / xspan)))
                    elif ev.code == ecodes.ABS_MT_POSITION_Y:
                        state.set_touch(slot, y=max(0.0, min(1.0, (ev.value - yi.min) / yspan)))
                elif ev.type == ecodes.EV_KEY and ev.code == ecodes.BTN_LEFT:
                    state.set_touch_click(bool(ev.value))
        except OSError:
            pass  # mando desconectado a mitad de lectura
        finally:
            state.clear_touch()
            try:
                dev.close()
            except OSError:
                pass
            time.sleep(1)


# ---------------- Vibracion (force feedback FF_RUMBLE por evdev) ----------------
# (fuerza motor grande 0..1, fuerza motor chico 0..1, duracion ms, pausa despues ms)
RUMBLE_PRESETS = {
    "leve": [(0.0, 0.4, 150, 0)],
    "debil": [(0.0, 0.7, 500, 0)],
    "fuerte": [(1.0, 0.0, 500, 0)],
    "ambos": [(1.0, 1.0, 500, 0)],
    "doble": [(0.0, 0.7, 90, 90), (0.0, 0.7, 90, 0)],
    "alerta": [(1.0, 1.0, 250, 120), (1.0, 1.0, 250, 0)],
}
_rumble_lock = threading.Lock()


def _rumble_step(dev, strong, weak, ms):
    from evdev import ff

    mag = lambda v: int(max(0.0, min(1.0, float(v))) * 0xFFFF)
    ms = int(max(20, min(2000, ms)))
    effect = ff.Effect(
        ecodes.FF_RUMBLE, -1, 0, ff.Trigger(0, 0), ff.Replay(ms, 0),
        ff.EffectType(ff_rumble_effect=ff.Rumble(strong_magnitude=mag(strong), weak_magnitude=mag(weak))),
    )
    effect_id = dev.upload_effect(effect)
    try:
        dev.write(ecodes.EV_FF, effect_id, 1)
        time.sleep(ms / 1000 + 0.05)
    finally:
        dev.erase_effect(effect_id)


def rumble(steps):
    """steps: lista de (fuerte, debil, ms, pausa_ms). Bloquea hasta terminar (max ~4 s en total)."""
    path = state.path
    if not path:
        raise RuntimeError("No hay mando conectado")
    total = sum(min(2000, s[2]) + s[3] for s in steps)
    if total > 4000:
        raise ValueError("Vibracion demasiado larga (max 4 s)")
    with _rumble_lock:
        dev = evdev.InputDevice(path)  # se abre aparte para no tocar el hilo que lee botones
        try:
            for strong, weak, ms, gap in steps:
                _rumble_step(dev, strong, weak, ms)
                if gap:
                    time.sleep(gap / 1000)
        finally:
            dev.close()


def start_background_reader():
    threading.Thread(target=_run, daemon=True, name="gamepad-reader").start()
    threading.Thread(target=_run_touchpad, daemon=True, name="touchpad-reader").start()
