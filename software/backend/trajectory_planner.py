"""Planificador de trayectoria multi-joint sincronizado (perfil trapezoidal).

Misma logica que trajectoryPlanner.js (el frontend la usa para la animacion
en pantalla) — este modulo es la version que eventualmente va a alimentar
los comandos MANUAL_STEPPER hacia Klipper/Moonraker una vez haya hardware
real conectado (tarjeta Spider + TMC2209 + Raspberry Pi).

Para cada movimiento, en vez de "cada joint a su propia velocidad", se
calcula cuanto tiempo necesita CADA joint (el mas lento manda), y todos se
re-escalan para arrancar y terminar exactamente juntos, con una rampa de
aceleracion/crucero/desaceleracion (no arranque/parada en seco).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class JointLimits:
    max_vel: float  # grados/seg
    max_accel: float  # grados/seg^2


# Limites de partida por joint — no vienen de una hoja de datos real del
# motor todavia. J1-J3 (reduccion 50.3:1) mueven mas masa/inercia, van mas
# lento. J4-J6 (35.44:1 medido en banco, muñeca) tienen menos carga, pueden ir
# mas rapido.
# Ajustar con los valores reales una vez el hardware este conectado.
DEFAULT_JOINT_LIMITS: list[JointLimits] = [
    JointLimits(max_vel=60, max_accel=90),    # J1 - base
    JointLimits(max_vel=55, max_accel=80),    # J2 - hombro
    JointLimits(max_vel=65, max_accel=100),   # J3 - codo
    JointLimits(max_vel=90, max_accel=150),   # J4 - muñeca 1
    JointLimits(max_vel=90, max_accel=150),   # J5 - muñeca 2
    JointLimits(max_vel=120, max_accel=200),  # J6 - giro pinza
]


def _trap_time(distance: float, max_vel: float, max_accel: float) -> float:
    """Tiempo minimo (seg) para recorrer `distance` grados respetando los
    limites, triangular si nunca llega a max_vel, trapezoidal si si."""
    if distance <= 1e-9:
        return 0.0
    accel_dist_full = (max_vel * max_vel) / max_accel
    if accel_dist_full >= distance:
        ta = math.sqrt(distance / max_accel)
        return 2 * ta
    ta = max_vel / max_accel
    cruise_dist = distance - accel_dist_full
    tc = cruise_dist / max_vel
    return 2 * ta + tc


@dataclass
class _JointProfile:
    sign: float
    dist: float
    vp: float
    accel: float


@dataclass
class Trajectory:
    duration: float
    from_angles: list[float]
    _profiles: list[_JointProfile] = field(repr=False)
    _ta: float = field(repr=False, default=0.0)

    def sample(self, t: float) -> list[float]:
        tt = min(max(t, 0.0), self.duration)
        out = []
        for start, prof in zip(self.from_angles, self._profiles):
            if prof.dist == 0:
                out.append(start)
                continue
            if tt < self._ta:
                travelled = 0.5 * prof.accel * tt * tt
            elif tt < self.duration - self._ta:
                travelled = 0.5 * prof.accel * self._ta ** 2 + prof.vp * (tt - self._ta)
            else:
                td = self.duration - tt
                travelled = prof.dist - 0.5 * prof.accel * td * td
            out.append(start + prof.sign * travelled)
        return out


def plan_sync_move(
    from_angles: list[float],
    to_angles: list[float],
    joint_limits: list[JointLimits] | None = None,
    blend: float = 0.25,
    min_duration: float = 0.25,
) -> Trajectory:
    """Arma un movimiento de los 6 joints sincronizado (mismo inicio/fin de
    tiempo para todos), con rampa de aceleracion/crucero/desaceleracion."""
    limits = joint_limits or DEFAULT_JOINT_LIMITS
    deltas = [t - f for f, t in zip(from_angles, to_angles)]
    dists = [abs(d) for d in deltas]

    duration = min_duration
    for i, dist in enumerate(dists):
        lim = limits[i] if i < len(limits) else limits[-1]
        t = _trap_time(dist, lim.max_vel, lim.max_accel)
        duration = max(duration, t)

    if duration < 1e-6:
        return Trajectory(duration=0.0, from_angles=list(to_angles), _profiles=[], _ta=0.0)

    ta = blend * duration
    profiles = []
    for delta, dist in zip(deltas, dists):
        if dist < 1e-9:
            profiles.append(_JointProfile(sign=0.0, dist=0.0, vp=0.0, accel=0.0))
            continue
        sign = 1.0 if delta > 0 else -1.0
        vp = dist / (duration - ta)
        accel = vp / ta
        profiles.append(_JointProfile(sign=sign, dist=dist, vp=vp, accel=accel))

    return Trajectory(duration=duration, from_angles=list(from_angles), _profiles=profiles, _ta=ta)


if __name__ == "__main__":
    # Prueba manual (no hay hardware todavia para probar contra Klipper de
    # verdad): confirma que los 6 joints arrancan y terminan juntos, con
    # una rampa suave en vez de velocidad constante.
    start = [0, -90, 20, 0, -10, 0]
    end = [45, -20, 60, 10, 30, 180]
    traj = plan_sync_move(start, end)
    print(f"duracion: {traj.duration:.3f}s")
    steps = 10
    for i in range(steps + 1):
        t = traj.duration * i / steps
        angles = traj.sample(t)
        print(f"t={t:5.3f}  " + ", ".join(f"{a:7.2f}" for a in angles))
    final = traj.sample(traj.duration)
    assert all(abs(a - b) < 1e-6 for a, b in zip(final, end)), "no llega exacto al target"
    print("OK: llega exacto al target y todos los joints terminan juntos")
