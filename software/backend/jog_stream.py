"""Jog continuo por velocidad con motores reales.

El jog viejo mandaba tramos de posicion (1 pedido HTTP por tramo, cada uno con
su rampa): a saltos y con atraso. Aca la web manda solo la VELOCIDAD deseada de
cada joint y este motor genera el perfil: segmentos cortos a velocidad
constante (MANUAL_STEPPER ... ACCEL=0, sin rampa propia; Klipper los encola uno
detras de otro) con rampa de aceleracion generada por software.

Solo se mantiene encolado ~LOOKAHEAD_S de movimiento: es todo lo que el motor
sigue moviendose despues de soltar, mas la rampa de frenado. Si dejan de llegar
mensajes de la web (soltaste, se corto la red, se cerro la pestana) actua el
"hombre muerto" y la velocidad objetivo pasa a 0.

Este modulo es logica pura (sin red ni Klipper) para poder probarlo sin mover
nada: step() devuelve lineas de gcode.
"""

import math
import os

TICK_S = float(os.environ.get("COBOT_JOG_TICK_S", "0.025"))          # duracion de cada segmento
LOOKAHEAD_S = float(os.environ.get("COBOT_JOG_LOOKAHEAD_S", "0.5"))  # movimiento encolado en regimen
RAMP_S = float(os.environ.get("COBOT_JOG_RAMP_S", "0.3"))              # de 0 a velocidad maxima (y al reves)
START_DELAY_S = 0.30   # Klipper agenda el primer movimiento ~0.25 s en el futuro cuando esta ocioso
MAX_HOLD_S = 1.0          # tope de la tolerancia que puede pedir la web
MIN_SPEED_DEG_S = 0.001   # por debajo de esto un joint se da por parado (y jamas se manda SPEED=0)
DEADMAN_S = float(os.environ.get("COBOT_JOG_DEADMAN_S", "0.25"))       # sin mensajes de la web => frenar


DEFAULT_FEEL = (RAMP_S, LOOKAHEAD_S)


def set_feel(ramp_s=None, lookahead_s=None):
    """Ajusta en vivo que tan directo responde el jog: rampa (0 -> velocidad maxima) y cola de movimiento encolado."""
    global RAMP_S, LOOKAHEAD_S
    if ramp_s is not None:
        RAMP_S = min(1.5, max(0.03, float(ramp_s)))
    if lookahead_s is not None:
        LOOKAHEAD_S = min(1.0, max(0.04, float(lookahead_s)))
    return RAMP_S, LOOKAHEAD_S


class JogEngine:
    def __init__(self, caps, start, now):
        """caps: {indice_joint(0-5): velocidad maxima en grados/s}. Solo esos joints se mueven.
        start: pose asumida (6 angulos) en la que esta Klipper al empezar."""
        self.caps = dict(caps)
        self.pos = list(start)          # posicion al final de lo ya encolado
        self.base = list(start)         # posicion fisica de los segmentos ya cumplidos
        self.segs = []                  # (t_inicio, t_fin, joint, x0, x1) todavia no cumplidos
        self.v = [0.0] * 6              # velocidad del ultimo segmento emitido
        self.intent = [0.0] * 6
        self.hold = None
        self.last_intent = now
        self.q_end = 0.0                # instante (reloj monotonic) donde termina lo encolado

    def set_intent(self, vel, now, hold=None):
        """hold: segundos que se mantiene esta velocidad si no llega otro mensaje (tolera el jitter de la red).
        Sin hold rige DEADMAN_S. Un mensaje de velocidad cero siempre frena de inmediato."""
        try:
            hold = float(hold) if hold is not None else None
        except (TypeError, ValueError):
            hold = None
        self.hold = min(MAX_HOLD_S, max(DEADMAN_S, hold)) if hold is not None and math.isfinite(hold) else None
        for i in range(6):
            cap = self.caps.get(i)
            try:
                v = float(vel[i]) if i < len(vel) else 0.0
            except (TypeError, ValueError):
                v = 0.0
            if not math.isfinite(v):
                v = 0.0  # NaN/inf jamas deben volverse velocidad maxima (min(cap, nan) da cap)
            self.intent[i] = 0.0 if cap is None else max(-cap, min(cap, v))
        self.last_intent = now

    def _target(self, now):
        if now - self.last_intent > (self.hold or DEADMAN_S):
            return [0.0] * 6
        return list(self.intent)

    def _emit_segment(self, target, lines):
        # Aceleracion / frenado PROPORCIONAL: el cambio de velocidad se limita por el joint mas exigente y se aplica
        # con el mismo factor a todos. Asi un movimiento diagonal (dos joints a la vez) no se tuerce al arrancar o
        # frenar, y todos llegan a velocidad 0 a la vez.
        scale = 1.0
        for i, cap in self.caps.items():
            adv = abs(target[i] - self.v[i])
            max_dv = cap / RAMP_S * TICK_S
            if adv > max_dv:
                scale = min(scale, max_dv / adv)
        for i, cap in self.caps.items():
            dv = target[i] - self.v[i]
            self.v[i] = target[i] if scale >= 1.0 else self.v[i] + dv * scale
            # Al frenar, la rampa por pasos puede dejar un residuo de coma flotante (~1e-16) en vez de 0: se
            # formatearia como SPEED=0.00000, Klipper rechaza el bloque entero y se pierde la pose.
            if abs(self.v[i]) < MIN_SPEED_DEG_S:
                self.v[i] = 0.0
            d = self.v[i] * TICK_S
            if d != 0.0:
                x0 = self.pos[i]
                self.pos[i] += d
                self.segs.append((self.q_end, self.q_end + TICK_S, i, x0, self.pos[i]))
                lines.append(
                    f"MANUAL_STEPPER STEPPER=joint{i + 1} MOVE={self.pos[i]:.5f} "
                    f"SPEED={abs(self.v[i]):.5f} ACCEL=0 SYNC=0"
                )
        self.q_end += TICK_S

    def step(self, now):
        """Llamar cada TICK_S. Devuelve las lineas de gcode a mandar a Klipper (pueden ser 0)."""
        target = self._target(now)
        lines = []
        if self.q_end <= now:
            # Cola vacia: si estaba en movimiento (se acaba de agotar) el motor ya paro.
            self.v = [0.0] * 6
            if not any(abs(x) > 1e-9 for x in target):
                return lines
            self.q_end = now + START_DELAY_S
            fill_to = self.q_end + LOOKAHEAD_S
        else:
            fill_to = now + LOOKAHEAD_S
        while self.q_end < fill_to:
            # Nada pedido y ya frenado: no encolar segmentos vacios (harian avanzar q_end).
            if not any(abs(x) > 1e-9 for x in target) and not any(abs(x) > 1e-9 for x in self.v):
                break
            self._emit_segment(target, lines)
        return lines

    def finished(self, now):
        """Sesion terminada: nada pedido, motor parado y cola agotada."""
        return (
            all(abs(x) < 1e-9 for x in self._target(now))
            and all(abs(x) < 1e-9 for x in self.v)
            and self.q_end <= now
        )

    def est_state(self, now):
        """(posiciones, velocidades) FISICAS estimadas. Lo encolado va por delante del motor, y
        durante el retardo de arranque de Klipper el motor todavia no salio. La velocidad deja
        que la web interpole a 60 fps entre mensajes."""
        pos = list(self.base)
        vel = [0.0] * 6
        keep = []
        for (t0, t1, i, x0, x1) in self.segs:
            if now >= t1:
                self.base[i] = x1
                pos[i] = x1
            else:
                keep.append((t0, t1, i, x0, x1))
                if now > t0:
                    pos[i] = x0 + (x1 - x0) * (now - t0) / (t1 - t0)
                    vel[i] = (x1 - x0) / (t1 - t0)
        self.segs = keep
        return pos, vel

    def est_position(self, now):
        return self.est_state(now)[0]


# ---------------------------------------------------------------------------
# Reproduccion de un PLAN completo (dibujo, trayectorias) con el reloj del backend.
#
# El jog por velocidad depende de que lleguen mensajes de la web a tiempo: un corte de red de medio segundo
# deja al brazo atrasado y todo lo que sigue sale corrido. Aca la web manda el plan entero UNA vez (posiciones de
# cada joint cada `dt` segundos) y el backend lo recorre solo. Pausar / frenar no cambia la forma del camino: se
# enlentece el RELOJ del plan (todas las articulaciones a la vez, proporcionalmente).
# ---------------------------------------------------------------------------

RATE_RAMP_S = float(os.environ.get("COBOT_PLAN_RATE_RAMP_S", "0.4"))   # de velocidad 1 a 0 (y al reves)
PLAN_HEARTBEAT_S = float(os.environ.get("COBOT_PLAN_HEARTBEAT_S", "1.5"))  # sin mensajes de la web => frena solo


class PlanEngine:
    def __init__(self, caps, start, dt, samples, now):
        """caps: {indice_joint: grados/s maximos}. start: pose asumida actual (6). samples: lista de poses (6 angulos)
        cada `dt` segundos, la primera es donde arranca el plan."""
        self.caps = dict(caps)
        self.dt = float(dt)
        self.samples = [list(map(float, q)) for q in samples]
        self.T = self.dt * (len(self.samples) - 1)
        # el plan parte de la pose que Klipper cree tener: se desplaza todo por la diferencia (normalmente ~0)
        self.offset = [start[i] - self.samples[0][i] for i in range(6)]
        self.base = list(start)
        self.pos = list(start)
        self.segs = []
        self.tau = 0.0             # tiempo del plan ya encolado
        self.rate = 0.0            # velocidad del reloj del plan (0..1)
        self.target_rate = 1.0
        self.q_end = 0.0           # instante fisico (monotonic) donde termina lo encolado
        self.started = False
        self.cancelled = False
        self.last_msg = now
        self.last_rate = 1.0

    def touch(self, now):
        self.last_msg = now

    def control(self, cmd, now):
        self.touch(now)
        if cmd == "pause":
            self.target_rate = 0.0
        elif cmd == "resume" and not self.cancelled:
            self.target_rate = 1.0
        elif cmd == "cancel":
            self.target_rate = 0.0
            self.cancelled = True

    def _q(self, tau, i):
        f = min(max(tau / self.dt, 0.0), len(self.samples) - 1.0)
        k = int(f)
        if k >= len(self.samples) - 1:
            return self.samples[-1][i] + self.offset[i]
        a = self.samples[k][i]
        b = self.samples[k + 1][i]
        return a + (b - a) * (f - k) + self.offset[i]

    def _emit(self, lines):
        # el reloj del plan acelera / frena de a poco hacia target_rate
        step = TICK_S / RATE_RAMP_S
        if self.rate < self.target_rate:
            self.rate = min(self.target_rate, self.rate + step)
        elif self.rate > self.target_rate:
            self.rate = max(self.target_rate, self.rate - step)
        tau_next = min(self.T, self.tau + self.rate * TICK_S)
        for i, cap in self.caps.items():
            q1 = self._q(tau_next, i)
            d = q1 - self.pos[i]
            speed = abs(d) / TICK_S
            if speed < MIN_SPEED_DEG_S:
                continue
            speed = min(speed, cap * 1.05)  # el plan ya respeta el tope; esto es solo un seguro
            self.segs.append((self.q_end, self.q_end + TICK_S, i, self.pos[i], q1))
            self.pos[i] = q1
            lines.append(f"MANUAL_STEPPER STEPPER=joint{i + 1} MOVE={q1:.5f} SPEED={speed:.5f} ACCEL=0 SYNC=0")
        self.tau = tau_next
        self.q_end += TICK_S

    def step(self, now):
        if now - self.last_msg > PLAN_HEARTBEAT_S:
            self.target_rate = 0.0   # la web dejo de dar señales de vida: frenar (se puede reanudar)
        lines = []
        moving = self.rate > 0.0 or self.target_rate > 0.0
        if self.tau >= self.T:
            return lines
        if self.q_end <= now:
            if not moving or self.target_rate == 0.0 and self.rate == 0.0:
                return lines
            self.rate = min(self.rate, 1.0)
            self.q_end = now + START_DELAY_S
            fill_to = self.q_end + LOOKAHEAD_S
        else:
            fill_to = now + LOOKAHEAD_S
        while self.q_end < fill_to and self.tau < self.T:
            if self.rate == 0.0 and self.target_rate == 0.0:
                break
            self._emit(lines)
        return lines

    def finished(self, now):
        """Termino (o se cancelo y ya frenó): plan agotado y cola vacia; o frenado sin nada pendiente."""
        drained = self.q_end <= now
        if self.tau >= self.T:
            return drained
        return self.cancelled and self.rate == 0.0 and drained

    def stopped(self, now):
        """Detenido a mitad (pausa): reloj en 0 y cola vacia."""
        return self.rate == 0.0 and self.target_rate == 0.0 and self.q_end <= now and self.tau < self.T

    def est_state(self, now):
        pos = list(self.base)
        vel = [0.0] * 6
        keep = []
        for (t0, t1, i, x0, x1) in self.segs:
            if now >= t1:
                self.base[i] = x1
                pos[i] = x1
            else:
                keep.append((t0, t1, i, x0, x1))
                if now > t0:
                    pos[i] = x0 + (x1 - x0) * (now - t0) / (t1 - t0)
                    vel[i] = (x1 - x0) / (t1 - t0)
        self.segs = keep
        return pos, vel

    def final_pose(self):
        return list(self.pos)
