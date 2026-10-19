"""Backend del cobot corriendo LOCAL en la Raspberry Pi, junto a Klipper —
asi el control de motores en tiempo real no depende del servidor sasquatch
(que tiene impresoras reales corriendo) ni de la red para llegar a Moonraker.

Habla con Moonraker en localhost, calcula trayectorias sincronizadas (mismo
algoritmo que la app web) y mueve los motores reales con MANUAL_STEPPER.
"""

import asyncio
import json
import math
import os
import secrets
import time
from collections import deque
from datetime import datetime, timezone

import httpx
from fastapi import Depends, FastAPI, Header, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

import bluetooth_manager
import gamepad_reader
import gripper_servo
import jog_stream
import webcam
from trajectory_planner import DEFAULT_JOINT_LIMITS, JointLimits, plan_sync_move

MOONRAKER_URL = "http://localhost:7125"
# Nombres segun la cinematica (J3 codo, J4 muñeca1, J5 muñeca2...). Que slot de
# driver usa cada uno lo decide printer.cfg, no este archivo.
JOINT_STEPPERS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
STATIC_DIR = os.path.join(os.path.dirname(__file__), "static")

# Solo las articulaciones con motor fisico montado reciben comandos. Las demas
# se siguen en la pose (para que la cinematica cuadre) pero no se mueven ni
# alargan la duracion del movimiento sincronizado.
ACTIVE_JOINTS = [
    j.strip()
    for j in os.environ.get("COBOT_ACTIVE_JOINTS", "joint3,joint4,joint5").split(",")
    if j.strip()
]

# Tope de RPM del EJE DEL MOTOR. Los limites del planificador estan en grados/s
# de articulacion, pero lo que atasca un paso a paso es la velocidad del motor
# (a 12V el NEMA de 34mm se freno a 335 RPM). Con la reduccion que se lee de
# Klipper se traduce a grados/s por articulacion.
MAX_MOTOR_RPM = float(os.environ.get("COBOT_MAX_MOTOR_RPM", "300"))

# Tope de RPM POR articulacion, para las que van mas despacio que el resto
# (ej. "joint2:100,joint3:100"). Las que no aparecen usan MAX_MOTOR_RPM. Se
# aplica tanto al planificador de movimientos como a lo que la web le deja
# pedir al jog (ver joint_max_rpm en /api/status).
def _parse_joint_rpm(text):
    out = {}
    for part in text.split(","):
        if ":" in part:
            name, rpm = part.split(":", 1)
            out[name.strip()] = float(rpm)
    return out


JOINT_MAX_RPM = _parse_joint_rpm(os.environ.get("COBOT_JOINT_MAX_RPM", ""))
DEFAULT_JOINT_MAX_RPM = dict(JOINT_MAX_RPM)  # lo que dice el .env, para "restablecer"

# Los sliders de velocidad por motor de la web (pestaña Control) se guardan aca y pisan al .env al arrancar.
# Minimo = lo mas lento que se deja pedir; maximo = MAX_MOTOR_RPM (lo que soporta el motor/driver).
MIN_JOINT_RPM = float(os.environ.get("COBOT_MIN_JOINT_RPM", "5"))
JOINT_SPEEDS_FILE = os.environ.get("COBOT_JOINT_SPEEDS_FILE") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "joint_speeds.json")


def _load_joint_speeds():
    try:
        with open(JOINT_SPEEDS_FILE) as f:
            data = json.load(f)
        for name, rpm in data.items():
            rpm = float(rpm)
            if math.isfinite(rpm):
                JOINT_MAX_RPM[str(name)] = min(MAX_MOTOR_RPM, max(MIN_JOINT_RPM, rpm))
    except FileNotFoundError:
        pass
    except Exception as e:  # archivo dañado: se ignora, quedan los valores del .env
        print(f"joint_speeds.json ignorado: {e}")


def joint_rpm(joint):
    return min(MAX_MOTOR_RPM, JOINT_MAX_RPM.get(joint, MAX_MOTOR_RPM))


_load_joint_speeds()

# Respuesta del jog del mando (rampa y cola de movimiento encolado), ajustable en vivo desde la web.
JOG_FEEL_FILE = os.environ.get("COBOT_JOG_FEEL_FILE") or os.path.join(os.path.dirname(os.path.abspath(__file__)), "jog_feel.json")


def _load_jog_feel():
    try:
        with open(JOG_FEEL_FILE) as f:
            d = json.load(f)
        jog_stream.set_feel(d.get("ramp_s"), d.get("lookahead_s"))
    except FileNotFoundError:
        pass
    except Exception as e:
        print(f"jog_feel.json ignorado: {e}")


_load_jog_feel()

# Tiempo que tarda cada articulacion en llegar a su velocidad maxima. Fija la
# aceleracion como velocidad_max / rampa: todas arrancan y frenan con la misma
# suavidad. Klipper solo hace rampas lineales (sin curva en S) en manual_stepper,
# asi que alargar la rampa es lo que evita el golpe que hace vibrar.
RAMP_S = float(os.environ.get("COBOT_RAMP_S", "0.8"))

# Un joint activo cuyo objetivo difiere menos que esto de la pose asumida no se
# mueve: evita que el ruido del jog (ej. un stick que se cuela en el otro eje)
# active motores a 0.2-0.8 grados/s junto al joint que si se esta moviendo.
MIN_JOINT_MOVE_DEG = float(os.environ.get("COBOT_MIN_JOINT_MOVE_DEG", "0.05"))

# Detras del tunel de Cloudflare la app queda accesible desde internet. Todo lo
# que mueve o detiene el hardware exige token.
API_TOKEN = os.environ.get("COBOT_API_TOKEN")


def require_token(x_api_key: str = Header(None)):
    if not API_TOKEN:
        raise HTTPException(503, "COBOT_API_TOKEN no esta configurado en el servidor")
    if not x_api_key or not secrets.compare_digest(x_api_key, API_TOKEN):
        raise HTTPException(401, "Token invalido o ausente (cabecera X-API-Key)")


app = FastAPI(title="cobot-control backend (Raspberry Pi)")

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.on_event("startup")
def _start_gamepad_reader():
    gamepad_reader.start_background_reader()


@app.on_event("startup")
def _start_webcam_reader():
    webcam.start_background_reader()


# Los motores solo deben estar energizados mientras se mueven (calientan). Los
# mecanismos son autobloqueantes: sin corriente el brazo se queda en su lugar y
# no se puede mover a mano, asi que apagar es seguro. Cada movimiento termina con ENABLE=0, pero
# si se corta a mitad quedaria alguno energizado: este vigilante los apaga tras
# unos segundos sin movimientos.
#
# COBOT_IDLE_DISABLE_S <= 0 desactiva este apagado: los motores quedan HABILITADOS en reposo,
# sosteniendo con la corriente de reposo del propio driver (hold_current en printer.cfg, mas baja
# que run_current) en vez de cortarse del todo. El chip TMC2209 baja solo a esa corriente apenas
# dejan de llegar pasos; no hace falta nada mas de este lado.
IDLE_DISABLE_S = float(os.environ.get("COBOT_IDLE_DISABLE_S", "2"))
_last_motion_end = 0.0
_needs_disable = False


def _mark_motion_ended():
    global _last_motion_end, _needs_disable
    _last_motion_end = time.monotonic()
    _needs_disable = True


async def _disable_joints(joints):
    if not joints:
        return
    script = "\n".join(f"MANUAL_STEPPER STEPPER={j} ENABLE=0" for j in joints)
    try:
        await run_gcode(script, timeout=5)
    except BaseException:
        pass  # Klipper apagado (paro/shutdown): ya no hay corriente que cortar


async def _idle_disable_loop():
    global _needs_disable
    if IDLE_DISABLE_S <= 0:
        return  # deshabilitado: los motores quedan enable=1, sosteniendo a hold_current
    while True:
        await asyncio.sleep(1)
        if _needs_disable and not move_lock.locked() and time.monotonic() - _last_motion_end > IDLE_DISABLE_S:
            _needs_disable = False
            await _disable_joints(ACTIVE_JOINTS)


@app.on_event("startup")
async def _start_idle_disable():
    asyncio.create_task(_idle_disable_loop())


@app.middleware("http")
async def no_cache_dev_assets(request: Request, call_next):
    # App en desarrollo activo: sin esto el navegador (o Cloudflare, si se
    # pone detras de un tunnel) cachea .js/.css viejos y no se ve el codigo
    # nuevo hasta forzar refresco.
    response = await call_next(request)
    path = request.url.path
    if path == "/" or path.endswith((".html", ".js", ".css", ".json")):
        # Tambien el HTML: si el navegador guarda un index.html viejo, el JS nuevo busca elementos
        # que no estan (ej. el contenedor de los avisos) y falla en silencio.
        response.headers["Cache-Control"] = "no-store"
    return response


history = deque(maxlen=100)
last_angles = [0.0] * 6

# Pose que se asume tiene el brazo fisico (ultimo objetivo completado). Klipper
# pierde su posicion interna al reiniciar, asi que antes de cada movimiento se le
# impone esta con SET_POSITION. None = desconocida (backend recien arrancado o
# paro de emergencia a mitad de movimiento).
robot_angles: list[float] | None = None
move_lock = asyncio.Lock()
# Cambia con cada paro de emergencia: un movimiento que estaba en curso cuando se
# pulso no debe dar por alcanzado su objetivo aunque la llamada vuelva sin error.
estop_generation = 0


class Position(BaseModel):
    x: float
    y: float
    z: float


class PosePayload(BaseModel):
    angles: list[float]
    position: Position
    gripper_open: bool = True


class MoveRequest(BaseModel):
    to_angles: list[float]
    from_angles: list[float] | None = None
    speed_factor: float = 1.0
    # Rampa de aceleracion pedida por quien mueve (el jog del mando usa una mas
    # corta para que los tramos chicos no salgan lentos). None = RAMP_S.
    ramp_s: float | None = None


class SyncRequest(BaseModel):
    angles: list[float]


def _parse_ratio(text):
    """'50.3:1' -> 50.3. Klipper admite varias etapas separadas por comas."""
    ratio = 1.0
    for stage in text.split(","):
        a, b = stage.split(":")
        ratio *= float(a) / float(b)
    return ratio


def _moonraker_error(response):
    try:
        return response.json()["error"]["message"]
    except Exception:
        return response.text[:300]


# Modo de prueba: run_gcode NO manda nada a Klipper, solo guarda las lineas. Sirve
# para verificar el jog con una instancia aparte (COBOT_JOG_DRYRUN=1) sin mover motores.
JOG_DRYRUN = os.environ.get("COBOT_JOG_DRYRUN") == "1"
dryrun_log: list[str] = []


async def run_gcode(script, timeout):
    if JOG_DRYRUN:
        dryrun_log.extend(script.split("\n"))
        return
    async with httpx.AsyncClient(timeout=timeout) as client:
        r = await client.post(f"{MOONRAKER_URL}/printer/gcode/script", params={"script": script})
    if r.status_code >= 400:
        raise HTTPException(502, f"Klipper rechazo el comando: {_moonraker_error(r)}")


@app.get("/api/health")
async def health():
    moonraker_ok = False
    try:
        async with httpx.AsyncClient(timeout=3) as client:
            r = await client.get(f"{MOONRAKER_URL}/printer/info")
            moonraker_ok = r.status_code == 200
    except Exception:
        moonraker_ok = False
    return {"status": "ok", "mode": "raspberry-pi", "moonraker_reachable": moonraker_ok}


async def read_arm_status():
    """Estado real del brazo. OJO: los [manual_stepper] NO aparecen en
    /printer/objects/list (Klipper no les registra objeto de status), hay que
    leerlos de configfile.config. Los objetos 'tmc2209 ...' si aparecen, y que
    reporten run_current prueba que el driver contesta por UART — o sea que la
    placa esta realmente conectada y cableada, no solo que el config carga."""
    status = {
        "connected": False,
        "klipper_state": None,
        "joints_configured": [],
        "joints_missing": [],
        "drivers_responding": [],
        "gear_ratios": {},
        "detail": "",
    }
    try:
        async with httpx.AsyncClient(timeout=5) as client:
            info = (await client.get(f"{MOONRAKER_URL}/printer/info")).json()["result"]
            status["klipper_state"] = info.get("state")

            cfg = (await client.get(
                f"{MOONRAKER_URL}/printer/objects/query?configfile"
            )).json()["result"]["status"]["configfile"]["config"]

            tmc_query = "&".join(f"tmc2209%20manual_stepper%20{j}" for j in JOINT_STEPPERS)
            tmc = (await client.get(
                f"{MOONRAKER_URL}/printer/objects/query?{tmc_query}"
            )).json()["result"]["status"]
    except KeyError:
        # Mientras Klipper reinicia, Moonraker responde {"error": ...} sin la
        # clave "result". No es un fallo de red, es un estado transitorio.
        status["detail"] = "Klipper esta reiniciando, sin datos todavia"
        return status
    except Exception as e:
        status["detail"] = f"No se pudo hablar con Moonraker: {type(e).__name__}"
        return status

    for j in JOINT_STEPPERS:
        section = cfg.get(f"manual_stepper {j}")
        (status["joints_configured"] if section else status["joints_missing"]).append(j)
        if section and "gear_ratio" in section:
            status["gear_ratios"][j] = _parse_ratio(section["gear_ratio"])
        if tmc.get(f"tmc2209 manual_stepper {j}", {}).get("run_current") is not None:
            status["drivers_responding"].append(j)

    n_cfg = len(status["joints_configured"])
    n_drv = len(status["drivers_responding"])
    status["connected"] = (
        status["klipper_state"] == "ready" and n_cfg == 6 and n_drv == 6
    )
    if status["connected"]:
        status["detail"] = "Brazo conectado: 6 articulaciones configuradas y 6 drivers respondiendo"
    elif status["klipper_state"] != "ready":
        status["detail"] = f"Klipper no esta listo (estado: {status['klipper_state']})"
    elif n_cfg < 6:
        status["detail"] = f"Faltan articulaciones en printer.cfg: {', '.join(status['joints_missing'])}"
    else:
        status["detail"] = f"Solo {n_drv}/6 drivers responden por UART; revisar cableado o alimentacion"
    return status


@app.get("/api/status")
async def arm_status():
    s = await read_arm_status()
    s["active_joints"] = ACTIVE_JOINTS
    s["reference_known"] = robot_angles is not None
    s["robot_angles"] = robot_angles
    s["max_motor_rpm"] = MAX_MOTOR_RPM
    s["joint_max_rpm"] = {j: joint_rpm(j) for j in JOINT_STEPPERS}
    s["joint_default_rpm"] = {j: min(MAX_MOTOR_RPM, DEFAULT_JOINT_MAX_RPM.get(j, MAX_MOTOR_RPM)) for j in JOINT_STEPPERS}
    s["min_joint_rpm"] = MIN_JOINT_RPM
    s["jog_feel"] = {"ramp_s": jog_stream.RAMP_S, "lookahead_s": jog_stream.LOOKAHEAD_S,
                     "default_ramp_s": jog_stream.DEFAULT_FEEL[0], "default_lookahead_s": jog_stream.DEFAULT_FEEL[1]}
    s["gripper_available"] = gripper_servo.available()
    s["gripper_error"] = gripper_servo.error()
    return s


class GripperRequest(BaseModel):
    open: bool


@app.post("/api/gripper", dependencies=[Depends(require_token)])
async def set_gripper(req: GripperRequest):
    """Mueve el servo real de la pinza (GPIO de la Pi, no pasa por la Octopus)."""
    if not gripper_servo.available():
        raise HTTPException(503, f"Servo de la pinza no disponible: {gripper_servo.error()}")
    try:
        gripper_servo.set_open(req.open)
    except Exception as e:
        raise HTTPException(500, f"No se pudo mover la pinza: {e}")
    return {"ok": True, "open": req.open}


@app.post("/api/pose")
def receive_pose(payload: PosePayload):
    global last_angles
    last_angles = payload.angles
    entry = {
        "ts": datetime.now(timezone.utc).isoformat(),
        "angles": payload.angles,
        "position": payload.position.model_dump(),
        "gripper_open": payload.gripper_open,
    }
    history.append(entry)
    print(f"[pose] {entry}", flush=True)
    return {"ok": True, "received": entry}


@app.get("/api/pose/last")
def last_poses(limit: int = 20):
    return {"history": list(history)[-limit:]}


@app.post("/api/plan_move")
def plan_move(payload: MoveRequest):
    """Calcula la trayectoria sincronizada (no mueve nada todavia) — util
    para probar el planificador sin hardware."""
    from_angles = payload.from_angles or last_angles
    traj = plan_sync_move(from_angles, payload.to_angles)
    n = 20
    points = [
        {"t": traj.duration * i / (n - 1), "angles": traj.sample(traj.duration * i / (n - 1))}
        for i in range(n)
    ]
    return {"duration": traj.duration, "points": points}


def _speed_for_duration(dist, accel, duration):
    """Velocidad de crucero para que un perfil trapezoidal recorra `dist` en
    exactamente `duration` segundos. Klipper hace su propia rampa, asi que no
    basta con dist/duration: el tiempo real de un trapecio es dist/v + v/accel.
    Despejando v: v^2 - (accel*duration)*v + accel*dist = 0, se toma la raiz
    menor (la rama con crucero, no la que dispara la velocidad)."""
    at = accel * duration
    disc = at * at - 4 * accel * dist
    if disc < 0:
        return dist / duration  # no alcanza el tiempo; aproximacion
    return (at - math.sqrt(disc)) / 2


@app.post("/api/move_real", dependencies=[Depends(require_token)])
async def move_real(payload: MoveRequest):
    """Mueve los motores reales hasta to_angles (grados de articulacion; Klipper
    los pasa a pasos con el gear_ratio). Cada articulacion activa recibe la
    SPEED que la hace terminar a la vez que las demas."""
    global robot_angles
    if len(payload.to_angles) != 6:
        raise HTTPException(422, f"to_angles debe tener 6 angulos, llegaron {len(payload.to_angles)}")

    async with move_lock:
        status = await read_arm_status()
        if not status["connected"]:
            raise HTTPException(409, status["detail"])

        if robot_angles is None:
            if not payload.from_angles or len(payload.from_angles) != 6:
                raise HTTPException(409, "Pose fisica desconocida: pulsa Sincronizar antes de mover")
            robot_angles = list(payload.from_angles)

        generation = estop_generation
        current = list(robot_angles)
        target = list(payload.to_angles)
        active = [i for i, j in enumerate(JOINT_STEPPERS) if j in ACTIVE_JOINTS]
        factor = min(max(payload.speed_factor, 0.08), 1.0)
        ramp_s = RAMP_S if payload.ramp_s is None else min(max(payload.ramp_s, 0.15), 2.0)
        # ramp_s solo lo manda el jog del mando (tramos cortos seguidos). Entre tramos
        # NO se apagan los motores: apagar y volver a energizar en cada tramo da un
        # tiron entre ellos; el vigilante de inactividad los apaga al terminar el jog.
        jog = payload.ramp_s is not None

        limits = []
        for i, j in enumerate(JOINT_STEPPERS):
            base = DEFAULT_JOINT_LIMITS[i]
            hw_vel = joint_rpm(j) * 6.0 / status["gear_ratios"].get(j, 1.0)  # RPM motor -> grados/s junta
            max_vel = min(base.max_vel, hw_vel)
            limits.append(JointLimits(
                max_vel=max_vel * factor,
                max_accel=min(base.max_accel, max_vel / ramp_s) * factor,
            ))

        # Las articulaciones sin motor no deben alargar la duracion: para el
        # planificador se dan por ya llegadas.
        plan_from = [current[i] if i in active else target[i] for i in range(6)]
        traj = plan_sync_move(plan_from, target, joint_limits=limits)

        moved, moves = [], []
        achieved = list(target)
        for i in active:
            dist = abs(target[i] - current[i])
            if dist < MIN_JOINT_MOVE_DEG:
                # Ya esta ahi (SPEED=0 seria invalido) o es un desvio tan chico
                # que solo despertaria el motor: no se mueve y la pose asumida
                # conserva el residuo, asi se acumula hasta superar el umbral.
                achieved[i] = current[i]
                continue
            speed = _speed_for_duration(dist, limits[i].max_accel, traj.duration)
            moves.append(
                f"MANUAL_STEPPER STEPPER={JOINT_STEPPERS[i]} MOVE={target[i]:.4f} "
                f"SPEED={speed:.4f} ACCEL={limits[i].max_accel:.4f} SYNC=0"
            )
            moved.append(JOINT_STEPPERS[i])

        if not moves:
            robot_angles = achieved
            return {"ok": True, "duration": 0.0, "moved": [], "sent": []}

        commands = (
            # Klipper arranca cada manual_stepper en posicion 0 y MOVE= es absoluto
            # contra esa referencia: se le impone la pose que asumimos.
            [f"MANUAL_STEPPER STEPPER={JOINT_STEPPERS[i]} SET_POSITION={current[i]:.4f}" for i in active]
            + moves
            # SYNC=1 en CADA motor movido: cada manual_stepper lleva su propio reloj
            # y ENABLE=0 no espera a nadie, asi que sin esto apagaria un motor a
            # mitad de giro.
            + [f"MANUAL_STEPPER STEPPER={j} SYNC=1" for j in moved]
            # Se apagan al terminar para que no calienten (salvo que IDLE_DISABLE_S <= 0: ahi se
            # deja habilitado, sosteniendo con hold_current del driver en vez de cortar del todo).
            + ([] if (jog or IDLE_DISABLE_S <= 0) else [f"MANUAL_STEPPER STEPPER={j} ENABLE=0" for j in moved])
        )
        try:
            await run_gcode("\n".join(commands), timeout=max(30.0, traj.duration * 2 + 10))
        except BaseException:
            # Si el script se corta a mitad (error de Klipper, paro, timeout),
            # los ENABLE=0 del final no se ejecutaron: no dejar motores energizados.
            await _disable_joints(moved)
            raise
        finally:
            _mark_motion_ended()

        if generation != estop_generation:
            raise HTTPException(409, "Movimiento interrumpido por paro de emergencia")
        robot_angles = achieved
        return {"ok": True, "duration": traj.duration, "moved": moved, "sent": commands}


# ---------------- Velocidad por motor (sliders de la web) ----------------

def _jog_caps(status):
    """Velocidad maxima (grados/s de articulacion) de cada joint activo segun los RPM configurados."""
    caps = {}
    for j in ACTIVE_JOINTS:
        idx = JOINT_STEPPERS.index(j)
        ratio = status["gear_ratios"].get(j)
        if ratio:
            caps[idx] = joint_rpm(j) * 6.0 / ratio
    return caps


class JointSpeedsRequest(BaseModel):
    rpm: dict[str, float] = {}   # {"joint3": 150, ...} RPM del eje del motor
    reset: bool = False          # volver a lo que dice el .env


@app.post("/api/joint_speeds", dependencies=[Depends(require_token)])
async def set_joint_speeds(req: JointSpeedsRequest):
    """Ajusta el tope de RPM de cada motor (entre MIN_JOINT_RPM y MAX_MOTOR_RPM). Se guarda en
    joint_speeds.json y rige para el jog, las trayectorias y el dibujo. No mueve nada."""
    if req.reset:
        JOINT_MAX_RPM.clear()
        JOINT_MAX_RPM.update(DEFAULT_JOINT_MAX_RPM)
        try:
            os.remove(JOINT_SPEEDS_FILE)
        except FileNotFoundError:
            pass
        return {"joint_max_rpm": {j: joint_rpm(j) for j in JOINT_STEPPERS}}
    for name, rpm in req.rpm.items():
        if name not in JOINT_STEPPERS:
            raise HTTPException(422, f"Articulacion desconocida: {name}")
        if not math.isfinite(rpm) or rpm < MIN_JOINT_RPM or rpm > MAX_MOTOR_RPM:
            raise HTTPException(422, f"{name}: {rpm} RPM fuera de rango ({MIN_JOINT_RPM:g} a {MAX_MOTOR_RPM:g})")
    for name, rpm in req.rpm.items():
        JOINT_MAX_RPM[name] = float(rpm)
    try:
        with open(JOINT_SPEEDS_FILE, "w") as f:
            json.dump({j: JOINT_MAX_RPM[j] for j in JOINT_STEPPERS if j in JOINT_MAX_RPM}, f, indent=1)
    except OSError as e:
        raise HTTPException(500, f"No se pudo guardar joint_speeds.json: {e}")
    return {"joint_max_rpm": {j: joint_rpm(j) for j in JOINT_STEPPERS}}


def _num(x, default):
    try:
        v = float(x)
        return v if math.isfinite(v) else default
    except (TypeError, ValueError):
        return default


class JogFeelRequest(BaseModel):
    ramp_s: float | None = None        # 0 -> velocidad maxima, en segundos (mas chico = mas directo, mas brusco)
    lookahead_s: float | None = None   # movimiento que queda encolado (mas chico = frena antes al soltar)
    reset: bool = False


@app.post("/api/jog_feel", dependencies=[Depends(require_token)])
async def set_jog_feel(req: JogFeelRequest):
    """Ajusta que tan directo responde el jog del mando. Rige desde el proximo movimiento; no mueve nada."""
    if req.reset:
        jog_stream.set_feel(*jog_stream.DEFAULT_FEEL)
        try:
            os.remove(JOG_FEEL_FILE)
        except FileNotFoundError:
            pass
    else:
        for name, v in (("ramp_s", req.ramp_s), ("lookahead_s", req.lookahead_s)):
            if v is not None and not math.isfinite(v):
                raise HTTPException(422, f"{name} invalido")
        jog_stream.set_feel(req.ramp_s, req.lookahead_s)
        try:
            with open(JOG_FEEL_FILE, "w") as f:
                json.dump({"ramp_s": jog_stream.RAMP_S, "lookahead_s": jog_stream.LOOKAHEAD_S}, f)
        except OSError as e:
            raise HTTPException(500, f"No se pudo guardar jog_feel.json: {e}")
    return {"ramp_s": jog_stream.RAMP_S, "lookahead_s": jog_stream.LOOKAHEAD_S}


# ---------------- Jog continuo por velocidad (ver jog_stream.py) ----------------

@app.get("/api/jog/dryrun_log", dependencies=[Depends(require_token)])
async def jog_dryrun_log():
    return {"dryrun": JOG_DRYRUN, "lines": dryrun_log[-400:]}


@app.websocket("/ws/jog")
async def jog_ws(ws: WebSocket):
    """La web manda la velocidad deseada de cada joint (grados/s) varias veces
    por segundo y recibe la posicion estimada. Sin mensajes durante
    DEADMAN_S los motores frenan (soltar el stick, red caida, pestana cerrada)."""
    global robot_angles
    await ws.accept()
    try:
        auth = await asyncio.wait_for(ws.receive_json(), timeout=5)
    except Exception:
        await ws.close(code=1008)
        return
    # La clave va en el primer mensaje y no en la URL: asi no queda en los logs del servidor.
    if not API_TOKEN or not secrets.compare_digest(str(auth.get("token", "")), API_TOKEN):
        await ws.send_json({"type": "error", "detail": "Token invalido"})
        await ws.close(code=1008)
        return

    status = await read_arm_status()
    caps = _jog_caps(status)
    await ws.send_json({"type": "ready", "caps": {str(k): v for k, v in caps.items()}})

    latest = {"v": [0.0] * 6, "t": time.monotonic(), "closed": False, "plan": None, "ctrl": [], "hold": None}

    async def reader():
        try:
            while True:
                msg = await ws.receive_json()
                if isinstance(msg.get("v"), list):
                    latest["v"] = msg["v"][:6]
                    latest["hold"] = msg.get("hold")  # tolerancia al jitter de la red (ver JogEngine.set_intent)
                    latest["t"] = time.monotonic()
                elif msg.get("type") == "plan":
                    # Plan completo (dibujo / trayectoria): {"type":"plan","dt":0.05,"q":[[6 angulos], ...]}
                    q = msg.get("q")
                    dt = msg.get("dt")
                    ok = (
                        isinstance(q, list) and 2 <= len(q) <= 40000 and isinstance(dt, (int, float)) and 0.005 <= dt <= 1.0
                        and all(isinstance(p, list) and len(p) == 6 and all(isinstance(x, (int, float)) and math.isfinite(x) for x in p) for p in q)
                    )
                    latest["plan"] = {"dt": float(dt), "q": q} if ok else {"invalid": True}
                    latest["t"] = time.monotonic()
                elif msg.get("type") in ("pause", "resume", "cancel", "hb"):
                    latest["ctrl"].append(msg["type"])
                    latest["t"] = time.monotonic()
        except BaseException:
            latest["closed"] = True

    reader_task = asyncio.create_task(reader())
    engine = None
    lock_held = False
    generation = estop_generation

    async def release(final_pose):
        nonlocal engine, lock_held
        engine = None
        if lock_held:
            move_lock.release()
            lock_held = False
        _mark_motion_ended()
        return final_pose

    try:
        while True:
            now = time.monotonic()
            if engine is None:
                def _nonzero(x):
                    try:
                        return math.isfinite(float(x)) and abs(float(x)) > 1e-9
                    except (TypeError, ValueError):
                        return False
                plan_req = latest["plan"]
                latest["plan"] = None
                if plan_req is not None and not latest["closed"]:
                    if plan_req.get("invalid"):
                        await ws.send_json({"type": "error", "detail": "Plan invalido"})
                    elif robot_angles is None:
                        await ws.send_json({"type": "error", "detail": "Pose fisica desconocida: pulsa Sincronizar antes de mover"})
                    elif not status.get("connected"):
                        await ws.send_json({"type": "error", "detail": status.get("detail", "Brazo no conectado")})
                    else:
                        await move_lock.acquire()
                        lock_held = True
                        generation = estop_generation
                        caps = _jog_caps(status)
                        latest["ctrl"].clear()
                        engine = jog_stream.PlanEngine(caps, robot_angles, plan_req["dt"], plan_req["q"], now)
                        await run_gcode(
                            "\n".join(f"MANUAL_STEPPER STEPPER={JOINT_STEPPERS[i]} SET_POSITION={robot_angles[i]:.5f}" for i in caps),
                            timeout=5,
                        )
                        await ws.send_json({"type": "plan_started"})
                wants = engine is None and any(_nonzero(x) for x in latest["v"]) and now - latest["t"] < max(0.25, min(jog_stream.MAX_HOLD_S, _num(latest["hold"], 0.0)))
                if wants and not latest["closed"]:
                    if robot_angles is None:
                        await ws.send_json({"type": "error", "detail": "Pose fisica desconocida: pulsa Sincronizar antes de mover"})
                        latest["v"] = [0.0] * 6
                    elif not status.get("connected"):
                        await ws.send_json({"type": "error", "detail": status.get("detail", "Brazo no conectado")})
                        latest["v"] = [0.0] * 6
                    else:
                        await move_lock.acquire()
                        lock_held = True
                        generation = estop_generation
                        caps = _jog_caps(status)  # los sliders de velocidad pueden haber cambiado desde que abrio el socket
                        engine = jog_stream.JogEngine(caps, robot_angles, now)
                        await run_gcode(
                            "\n".join(f"MANUAL_STEPPER STEPPER={JOINT_STEPPERS[i]} SET_POSITION={robot_angles[i]:.5f}" for i in caps),
                            timeout=5,
                        )
                if engine is None:
                    if latest["closed"]:
                        break
                    await asyncio.sleep(jog_stream.TICK_S)
                    continue

            if latest["closed"]:
                latest["v"] = [0.0] * 6
                latest["t"] = now
            is_plan = isinstance(engine, jog_stream.PlanEngine)
            if is_plan:
                for cmd in latest["ctrl"]:
                    engine.control(cmd, now)
                latest["ctrl"].clear()
                if latest["closed"]:
                    engine.control("cancel", now)  # se cerro la conexion: frenar y terminar
                elif latest["t"] > engine.last_msg:
                    engine.touch(latest["t"])
            else:
                engine.set_intent(latest["v"], latest["t"], latest["hold"])
            if generation != estop_generation:
                # Paro de emergencia: Klipper ya esta detenido, la pose ya no se conoce.
                await release(None)
                robot_angles = None
                break
            lines = engine.step(now)
            if lines:
                try:
                    await run_gcode("\n".join(lines), timeout=5)
                except BaseException as e:
                    await release(None)
                    robot_angles = None  # se cortó a mitad: la pose real ya no se conoce
                    if not latest["closed"]:
                        await ws.send_json({"type": "error", "detail": f"Klipper rechazo el jog: {getattr(e, 'detail', e)}"})
                    break
            if not latest["closed"]:
                est, est_vel = engine.est_state(now)
                full = list(robot_angles)
                for i in caps:
                    full[i] = est[i]
                try:
                    await ws.send_json({"type": "pos", "angles": full, "vel": est_vel, "moving": True})
                except BaseException:
                    latest["closed"] = True
            if engine.finished(now):
                robot_angles = list(robot_angles)
                for i in caps:
                    robot_angles[i] = engine.pos[i]
                final = list(robot_angles)
                done_plan = is_plan
                completed = bool(is_plan and engine.tau >= engine.T)
                await release(final)
                if not latest["closed"]:
                    try:
                        await ws.send_json({"type": "idle", "angles": final, "moving": False, "plan_done": bool(done_plan), "completed": completed})
                    except BaseException:
                        latest["closed"] = True
                if latest["closed"]:
                    break
            await asyncio.sleep(jog_stream.TICK_S)
    finally:
        reader_task.cancel()
        if lock_held:
            # Salida inesperada con la sesion abierta: no dejar el lock tomado.
            if engine is not None:
                robot_angles = None
            await release(None)
        try:
            await ws.close()
        except BaseException:
            pass


@app.post("/api/sync", dependencies=[Depends(require_token)])
async def sync_reference(req: SyncRequest):
    """Declara que los motores estan fisicamente en esta pose (la que muestra la app)."""
    global robot_angles
    if len(req.angles) != 6:
        raise HTTPException(422, f"angles debe tener 6 angulos, llegaron {len(req.angles)}")
    async with move_lock:
        robot_angles = list(req.angles)
    return {"ok": True, "robot_angles": robot_angles}


@app.post("/api/unsync", dependencies=[Depends(require_token)])
async def unsync_reference():
    """Olvida la pose fisica asumida: hasta volver a sincronizar, el backend no mueve los motores. No mueve nada."""
    global robot_angles
    if move_lock.locked():
        raise HTTPException(409, "Hay un movimiento en curso: esperá a que termine")
    async with move_lock:
        robot_angles = None
    return {"ok": True, "robot_angles": None}


@app.post("/api/estop", dependencies=[Depends(require_token)])
async def estop():
    """Paro inmediato (M112). No toma el lock: tiene que poder cortar un
    movimiento que lo tiene tomado."""
    global robot_angles, estop_generation
    estop_generation += 1
    robot_angles = None  # se detuvo a mitad de camino: la pose fisica ya no se conoce
    async with httpx.AsyncClient(timeout=5) as client:
        r = await client.post(f"{MOONRAKER_URL}/printer/emergency_stop")
    if r.status_code >= 400:
        raise HTTPException(502, f"No se pudo ejecutar el paro: {_moonraker_error(r)}")
    return {"ok": True}


@app.post("/api/estop/release", dependencies=[Depends(require_token)])
async def estop_release():
    """Tras un M112 Klipper queda en shutdown; hay que reiniciar el firmware."""
    try:
        async with httpx.AsyncClient(timeout=10) as client:
            await client.post(f"{MOONRAKER_URL}/printer/firmware_restart")
    except httpx.HTTPError:
        pass  # Moonraker puede cortar la conexion mientras Klipper se reinicia
    for _ in range(30):
        await asyncio.sleep(1)
        if (await read_arm_status())["klipper_state"] == "ready":
            return {"ok": True, "detail": "Klipper listo. La pose fisica se desconoce: sincroniza antes de mover"}
    raise HTTPException(504, "Klipper no volvio a estar listo en 30s")


class BluetoothDevice(BaseModel):
    mac: str


async def _bt(coro):
    try:
        return await coro
    except ValueError as e:
        raise HTTPException(422, str(e))
    except asyncio.TimeoutError:
        raise HTTPException(504, "bluetoothctl no respondio a tiempo")


# Emparejar dispositivos por el tunel publico no puede ser libre: todo lo de
# Bluetooth exige el mismo token que mueve los motores.
@app.get("/api/bluetooth/devices", dependencies=[Depends(require_token)])
async def bluetooth_devices():
    return {"devices": await _bt(bluetooth_manager.list_devices())}


@app.post("/api/bluetooth/scan", dependencies=[Depends(require_token)])
async def bluetooth_scan(seconds: int = 10):
    return {"devices": await _bt(bluetooth_manager.scan(min(max(seconds, 3), 20)))}


@app.post("/api/bluetooth/pair", dependencies=[Depends(require_token)])
async def bluetooth_pair(dev: BluetoothDevice):
    return await _bt(bluetooth_manager.pair_and_connect(dev.mac))


@app.post("/api/bluetooth/connect", dependencies=[Depends(require_token)])
async def bluetooth_connect(dev: BluetoothDevice):
    return await _bt(bluetooth_manager.connect(dev.mac))


@app.post("/api/bluetooth/disconnect", dependencies=[Depends(require_token)])
async def bluetooth_disconnect(dev: BluetoothDevice):
    return await _bt(bluetooth_manager.disconnect(dev.mac))


@app.post("/api/bluetooth/forget", dependencies=[Depends(require_token)])
async def bluetooth_forget(dev: BluetoothDevice):
    return await _bt(bluetooth_manager.forget(dev.mac))


class RumbleRequest(BaseModel):
    preset: str | None = None   # leve, debil, fuerte, ambos, doble, alerta
    strong: float = 0.0         # motor grande, 0..1 (solo si no se pide preset)
    weak: float = 0.0           # motor chico, 0..1
    ms: int = 300


@app.post("/api/gamepad/rumble", dependencies=[Depends(require_token)])
async def gamepad_rumble(req: RumbleRequest):
    """Hace vibrar el mando conectado a la Raspberry (USB o Bluetooth)."""
    if req.preset:
        steps = gamepad_reader.RUMBLE_PRESETS.get(req.preset)
        if not steps:
            raise HTTPException(422, f"Preset desconocido: {req.preset}")
    else:
        steps = [(req.strong, req.weak, req.ms, 0)]
    try:
        await asyncio.to_thread(gamepad_reader.rumble, steps)
    except ValueError as e:
        raise HTTPException(422, str(e))
    except RuntimeError as e:
        raise HTTPException(409, str(e))
    except OSError as e:
        raise HTTPException(500, f"El mando no acepto la vibracion: {e}")
    return {"ok": True}


@app.get("/api/webcam/status")
def webcam_status():
    """Si hay un frame reciente de la cámara USB conectada a la Raspberry (no tiene nada que ver con Klipper/el
    brazo): el visor de la web lo usa para mostrar "Sin cámara" en vez de un cuadro roto."""
    return webcam.status()


@app.get("/api/webcam/stream")
def webcam_stream():
    """MJPEG en vivo (multipart/x-mixed-replace): un <img src="/api/webcam/stream"> del navegador ya lo muestra
    solo, sin JS. Sirve el ÚLTIMO frame leído por el hilo de fondo (webcam.py) — no abre la cámara por pedido."""
    return StreamingResponse(webcam.mjpeg_generator(), media_type="multipart/x-mixed-replace; boundary=frame")


@app.get("/api/gamepad/state")
def gamepad_state():
    """Snapshot del mando USB leido en la Raspberry (no depende de que el
    navegador que mira la pagina tenga el mando enchufado)."""
    return gamepad_reader.state.snapshot()


@app.websocket("/ws/gamepad")
async def gamepad_ws(websocket: WebSocket):
    """Transmite el estado del mando ~60 veces por segundo mientras la
    pestaña este abierta, para que cualquier navegador (celular, laptop,
    por el tunel) vea en vivo el mando que esta enchufado aca."""
    await websocket.accept()
    try:
        while True:
            await websocket.send_json(gamepad_reader.state.snapshot())
            await asyncio.sleep(1 / 60)
    except WebSocketDisconnect:
        pass


# El frontend (la app web) tambien vive aca, sirviendolo con este mismo
# proceso — va AL FINAL para que las rutas /api/* de arriba tengan
# prioridad. html=True hace que "/" sirva index.html.
app.mount("/", StaticFiles(directory=STATIC_DIR, html=True), name="static")
