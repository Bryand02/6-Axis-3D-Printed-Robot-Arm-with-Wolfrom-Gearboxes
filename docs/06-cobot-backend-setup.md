# 06 — Installing the cobot web app

This is the actual arm controller — the backend that solves inverse kinematics, talks to
Moonraker, reads the gamepad, drives the gripper servo, and serves the web app (PWA) you
control everything from.

Everything in this step lives in `software/backend/` (you already cloned the repo in docs/04).

## 1. Create a Python virtual environment

```bash
cd ~/6-axis-robot-arm/software/backend
python3 -m venv venv
```

## 2. Give the virtual environment access to gpiozero/lgpio

The gripper servo code (`gripper_servo.py`) uses `gpiozero`, which you installed as a **system**
package via `apt` in docs/04 (not through pip — pip-installed GPIO libraries are unreliable on
recent Raspberry Pi OS). A plain venv is isolated from system packages by default, so it won't
see `gpiozero` unless you explicitly point it there:

```bash
SITE_PACKAGES="venv/lib/python$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')/site-packages"
echo "/usr/lib/python3/dist-packages" > "$SITE_PACKAGES/system-gpio.pth"
```

That writes a `.pth` file telling the venv's Python "also look here for packages" — specifically
*only* the system `dist-packages` directory (not a blanket `--system-site-packages` flag), so
the venv still manages its own pip packages independently and won't get version conflicts.

Check it worked:
```bash
venv/bin/python3 -c "import gpiozero; print('ok')"
```

## 3. Install the Python dependencies

```bash
venv/bin/pip install --upgrade pip
venv/bin/pip install -r requirements.txt
```

## 4. Configure your `.env`

```bash
cp .env.example .env
```

Edit `.env` and set at least `COBOT_API_TOKEN` to something random — generate one with:
```bash
python3 -c "import secrets; print(secrets.token_urlsafe(32))"
```
Paste the result in as `COBOT_API_TOKEN=...`. The web app's frontend already knows to send this
token automatically once it's set — you don't type it in anywhere by hand. The other variables
in `.env.example` are explained inline; their defaults are safe to leave alone for a first run.

## 5. Test it manually first

Before setting up the always-on service, run it in the foreground and watch for errors:

```bash
./start.sh
```

If it starts cleanly, open `http://<your-pi's-address>:8100` in a browser — you should see the
web app, with a 3D model of the arm. Check the **"brazo conectado" / arm connected** indicator
at the bottom of the Control tab — if it's red, confirm Klipper/Moonraker are running
(`sudo systemctl status klipper moonraker`) and that `printer.cfg` is the one from this repo
(docs/05).

Stop it with Ctrl+C once you've confirmed it works.

## 6. Install it as a service (so it survives reboots)

```bash
sudo cp ~/6-axis-robot-arm/software/systemd/cobot-api.service /etc/systemd/system/
```

If you cloned the repo somewhere other than `~/6-axis-robot-arm`, edit the copied service file
first and fix the `WorkingDirectory=` and `ExecStart=` paths to match.

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now cobot-api
sudo systemctl status cobot-api
```

From now on, the web app starts automatically on boot. Useful commands:
```bash
sudo systemctl restart cobot-api    # after editing .env or pulling new code
journalctl -u cobot-api -f          # live log / error output
```

---

Next: [07 — First run and calibration](07-first-run-and-calibration.md) — **read this before
you jog a single joint**, this design has no physical limit switches.
