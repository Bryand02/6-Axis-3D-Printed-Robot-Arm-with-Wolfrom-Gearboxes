# 09 — Troubleshooting

Real problems hit while building and running this exact design, and how they were fixed.

## Klipper won't connect / "mcu 'mcu': Unable to connect"

- Check `[mcu] serial:` in `printer.cfg` matches exactly what `ls /dev/serial/by-id/` shows —
  it changes if you flash with different firmware options, or plug into a different USB port on
  some setups.
- Confirm your board's **crystal variant** matches what you built the firmware for (docs/05) —
  flashing firmware built for an 8MHz crystal onto a 12MHz board (or vice versa) connects but
  behaves incorrectly, or doesn't connect at all.
- `journalctl -u klipper -e` for the actual error.

## A joint spins the wrong direction

Don't touch the gearbox. In `printer.cfg`, toggle the `!` prefix on that joint's `dir_pin`
(e.g. `dir_pin: PC1` → `dir_pin: !PC1`), then `sudo systemctl restart klipper`.

## The commanded angle doesn't match the real arm's angle

This means the configured `gear_ratio` for that joint doesn't match the gearbox's *actual*
reduction. Symptom: ask for `MOVE=90` and the joint visibly moves less (or more) than 90°. Fix:
re-measure the real ratio (method in docs/07) and update `gear_ratio` **and** `velocity`/`accel`
together (`velocity = motor_rpm * 6 / gear_ratio`, `accel = velocity / 0.8`) — don't change the
ratio without recalculating the other two, they'll be wrong for the new ratio otherwise.

## TMC2209 driver overheats / Klipper shuts down mid-move

If Klipper reports an `MCU shutdown` and the driver's `DRV_STATUS` shows `otpw`/`ot` (over
temperature warning/error), the `run_current` for that joint is too high for how long it's
running continuously. This project hit this specifically on a joint carrying constant load
during long sustained movement (not brief lifts) at ~85-100% of the driver's rated current —
**sustained duty cycle heats a TMC2209 a lot more than brief current spikes do**, so a current
that's fine for an occasional quick move can still overheat during a long continuous motion.
Fix: lower `run_current` on that joint (try ~75-80% of what failed), and/or add a heatsink/fan
over that specific driver if you need to keep the higher current.

## Missed steps / erratic motion at high speed

This shows up more on joints configured for 256 microsteps (the default in this repo's
`printer.cfg`) running at high RPM (443 motor RPM on this build's "fast" joints) — the step
pulse rate at max microstepping and max speed can exceed what the MCU reliably generates,
especially with several joints moving at once. Fix: lower `microsteps` on just the affected
joint(s) — try 16 or 32 — while keeping `interpolate: True`. The TMC2209 still smooths the
motion internally at a lower configured step count; you're trading a small amount of resolution
for a step rate the MCU can actually sustain.

## `ModuleNotFoundError: No module named 'gpiozero'` (gripper doesn't work)

`gpiozero` needs to be installed via `apt`, not `pip` (docs/04), **and** the backend's venv
needs the `.pth` file pointing at system `dist-packages` (docs/06, step 2) — a plain venv is
isolated from system packages by default. Check both:
```bash
dpkg -l | grep python3-gpiozero          # confirm apt package is installed
cat software/backend/venv/lib/python*/site-packages/system-gpio.pth   # confirm the .pth exists
```

## Drivers reset randomly / intermittent weirdness under load

Almost always a power wiring issue: the Octopus Pro's `POWER` terminal block needs to be fed
*in addition to* `MOTOR-POWER` (docs/03). Without it, the TMC2209 driver logic runs off USB
power and browns out when a motor switches under load, silently resetting that driver's
configuration mid-session.

## Web app says the arm isn't connected

- Confirm Klipper and Moonraker are both running: `sudo systemctl status klipper moonraker`.
- Confirm the cobot backend can reach Moonraker (default `http://127.0.0.1:7125` — see
  `MOONRAKER_URL` near the top of `software/backend/main.py` if you changed Moonraker's port).
- `journalctl -u cobot-api -f` for the backend's own error output.

## Nothing moves even though everything looks connected

Did you Sync? (docs/07) — the backend intentionally refuses to move real motors until you tell
it where the arm physically is, after every restart or emergency stop.

## Gamepad isn't detected

- USB: try a different cable/port first — some USB cables are power-only.
- Bluetooth: pair it from the web app's Bluetooth tab (uses `bluetoothctl` under the hood).
- If neither shows up at all, confirm your user account is in the `input` group (it's the
  default on a stock Raspberry Pi OS user, but worth checking if you created a custom account):
  ```bash
  groups $USER   # should list "input"
  sudo usermod -aG input $USER   # if it's missing, then log out/in
  ```

## Webcam feed is blank / "no camera" in the web app

- Confirm the camera outputs MJPEG natively: `v4l2-ctl --list-formats-ext` (install with
  `sudo apt install v4l-utils` if you don't have it). `software/backend/webcam.py` reads MJPEG
  directly and doesn't transcode — a camera that only offers YUYV/raw formats isn't supported
  without modifying that file.
- Confirm the device path: `webcam.py` defaults to `/dev/video0` — if you have more than one
  video device, you may need multiple cameras can register as `/dev/video0`, `/dev/video1`,
  etc. for the same physical camera (one is usually the actual stream, others are metadata) —
  check `v4l2-ctl --list-devices` and adjust `DEVICE_PATH` in that file if needed.
