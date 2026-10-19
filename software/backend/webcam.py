"""Cámara USB conectada a la Raspberry, para el visor de la web (no tiene nada que ver con el brazo/Klipper).

La cámara ya entrega MJPEG nativo por hardware (confirmado con `v4l2-ctl --list-formats-ext`): se lee el JPEG tal
cual con `linuxpy` (paquete puro Python, sin compilar nada — a diferencia de gpiozero/lgpio, este SÍ se pudo
instalar con pip normal), sin ffmpeg ni opencv de por medio.

Un solo hilo de fondo mantiene la cámara abierta y guarda el ÚLTIMO frame en un buffer compartido: la mayoría de las
cámaras USB solo admiten un lector a la vez, así que el endpoint HTTP no abre el dispositivo por pedido, sirve el
último frame ya leído a cualquier cantidad de pestañas/clientes que se conecten.
"""
import threading
import time

try:
    from linuxpy.video.device import BufferType, Device
except ImportError:
    Device = None
    BufferType = None

DEVICE_PATH = "/dev/video0"
WIDTH, HEIGHT = 1280, 720
TARGET_FPS = 15  # de sobra para ver el brazo en vivo; menos carga en la Raspberry y menos ancho de banda

_lock = threading.Lock()
_latest_jpeg = None
_last_frame_at = 0.0
_error = None
_frame_event = threading.Event()


def _run():
    global _latest_jpeg, _last_frame_at, _error
    if Device is None:
        _error = "falta el paquete linuxpy (pip install linuxpy)"
        return
    while True:
        dev = None
        try:
            dev = Device(DEVICE_PATH)
            dev.open()
            dev.set_format(BufferType.VIDEO_CAPTURE, WIDTH, HEIGHT, "MJPG")
            _error = None
            min_interval = 1.0 / TARGET_FPS
            last_emit = 0.0
            for frame in dev:
                now = time.time()
                if now - last_emit < min_interval:
                    continue
                last_emit = now
                with _lock:
                    _latest_jpeg = bytes(frame)
                    _last_frame_at = now
                _frame_event.set()
                _frame_event.clear()
        except OSError as e:
            _error = f"cámara no disponible ({DEVICE_PATH}): {e}"
        finally:
            if dev is not None:
                try:
                    dev.close()
                except Exception:
                    pass
            with _lock:
                _latest_jpeg = None
            time.sleep(2)  # reintenta (sirve tanto si nunca estuvo como si se desconectó a mitad de uso)


def start_background_reader():
    threading.Thread(target=_run, daemon=True, name="webcam-reader").start()


def get_jpeg():
    with _lock:
        return _latest_jpeg


def status():
    with _lock:
        age = (time.time() - _last_frame_at) if _last_frame_at else None
    # "disponible" exige un frame reciente (2s), no solo que alguna vez haya llegado uno: si la camara se
    # desconecta, _latest_jpeg se borra en el finally de _run(), así que esto ya alcanza, pero el margen de
    # tiempo evita un falso "disponible" en el instante exacto de una reconexión que todavía no trajo frame.
    return {"available": age is not None and age < 2.0, "error": _error, "last_frame_age_s": age}


def mjpeg_generator():
    """multipart/x-mixed-replace: cada parte es un JPEG completo. El navegador lo muestra directo en un <img src=...>,
    sin JS ni WebSocket del lado del cliente."""
    boundary = b"--frame"
    while True:
        frame = get_jpeg()
        if frame is None:
            time.sleep(0.5)
            continue
        yield (
            boundary + b"\r\nContent-Type: image/jpeg\r\nContent-Length: "
            + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n"
        )
        _frame_event.wait(timeout=1.0 / TARGET_FPS)
