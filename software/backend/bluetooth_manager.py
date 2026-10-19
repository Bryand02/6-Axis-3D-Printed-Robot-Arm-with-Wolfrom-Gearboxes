"""Escaneo, emparejado y conexion de mandos Bluetooth desde la web, usando
bluetoothctl (el mismo flujo que se hacia a mano por terminal)."""

import asyncio
import re

MAC_RE = re.compile(r"^([0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}$")
_ANSI = re.compile(r"\x1b\[[0-9;]*[a-zA-Z]|\x01|\x02")

# Una sola operacion Bluetooth a la vez: bluetoothctl no tolera bien varias
# sesiones de escaneo/emparejado en paralelo.
_lock = asyncio.Lock()


def valid_mac(mac):
    return bool(MAC_RE.match(mac or ""))


async def _run(steps, timeout):
    """steps: lista de (comando, segundos_a_esperar_despues). Devuelve la salida
    de bluetoothctl sin codigos de color."""
    proc = await asyncio.create_subprocess_exec(
        "bluetoothctl",
        stdin=asyncio.subprocess.PIPE,
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.STDOUT,
    )

    async def feed():
        for cmd, wait in steps:
            proc.stdin.write((cmd + "\n").encode())
            await proc.stdin.drain()
            await asyncio.sleep(wait)
        proc.stdin.write(b"quit\n")
        await proc.stdin.drain()

    async def drive():
        # No usar proc.communicate(): con stdin=PIPE lo cierra al arrancar y
        # las escrituras de feed() fallan con "Connection lost".
        feeder = asyncio.create_task(feed())
        out = await proc.stdout.read()
        await feeder
        await proc.wait()
        return out

    try:
        out = await asyncio.wait_for(drive(), timeout=timeout)
    except BaseException:
        if proc.returncode is None:
            proc.kill()
        raise
    return _ANSI.sub("", out.decode(errors="replace"))


def _parse_devices(text):
    devices = {}
    for m in re.finditer(r"Device ((?:[0-9A-F]{2}:){5}[0-9A-F]{2}) (.+)", text):
        mac, name = m.group(1), m.group(2).strip()
        devices[mac] = name
    return devices


async def list_devices():
    async with _lock:
        out = await _run([("devices", 1)], timeout=10)
        names = _parse_devices(out)
        if not names:
            return []
        info_out = await _run([(f"info {mac}", 0.4) for mac in names], timeout=20)
    result = []
    for mac, name in names.items():
        block = info_out.split(f"Device {mac} (", 1)
        text = block[1].split("Device ", 1)[0] if len(block) > 1 else ""
        result.append({
            "mac": mac,
            "name": name,
            "named": name.replace("-", ":") != mac,
            "paired": "Paired: yes" in text,
            "connected": "Connected: yes" in text,
            "trusted": "Trusted: yes" in text,
            "icon": (re.search(r"Icon: (\S+)", text) or [None, None])[1],
        })
    result.sort(key=lambda d: (not d["connected"], not d["paired"], not d["named"], d["name"]))
    return result


async def scan(seconds=10):
    async with _lock:
        await _run([("power on", 0.5), ("scan on", seconds), ("scan off", 0.5)], timeout=seconds + 15)
    return await list_devices()


async def pair_and_connect(mac):
    if not valid_mac(mac):
        raise ValueError("MAC invalida")
    async with _lock:
        out = await _run(
            [
                ("power on", 0.5),
                ("agent NoInputNoOutput", 0.3),
                ("default-agent", 0.3),
                (f"pair {mac}", 7),
                (f"trust {mac}", 1),
                (f"connect {mac}", 4),
            ],
            timeout=40,
        )
    return {
        "paired": "Pairing successful" in out or "AlreadyExists" in out,
        "connected": "Connection successful" in out,
        "output": out[-600:],
    }


async def connect(mac):
    if not valid_mac(mac):
        raise ValueError("MAC invalida")
    async with _lock:
        out = await _run([("power on", 0.5), (f"connect {mac}", 5)], timeout=20)
    return {"connected": "Connection successful" in out, "output": out[-400:]}


async def disconnect(mac):
    if not valid_mac(mac):
        raise ValueError("MAC invalida")
    async with _lock:
        out = await _run([(f"disconnect {mac}", 2)], timeout=15)
    return {"disconnected": "Successful disconnected" in out, "output": out[-300:]}


async def forget(mac):
    if not valid_mac(mac):
        raise ValueError("MAC invalida")
    async with _lock:
        out = await _run([(f"remove {mac}", 1)], timeout=15)
    return {"removed": "has been removed" in out, "output": out[-300:]}
