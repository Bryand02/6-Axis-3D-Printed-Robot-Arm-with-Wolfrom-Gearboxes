# 05 — Installing Klipper, Moonraker, and Mainsail

This arm is driven by the exact same software stack most 3D printers use:

- **[Klipper](https://www.klipper3d.org/)** — the firmware that actually talks to the stepper
  drivers and moves the motors smoothly. Runs partly on the Raspberry Pi, partly as compiled
  firmware on the Octopus Pro.
- **[Moonraker](https://moonraker.readthedocs.io/)** — a web API server that sits in front of
  Klipper. This repo's backend talks to Moonraker, not to Klipper directly.
- **[Mainsail](https://docs.mainsail.xyz/)** — a web UI for Klipper/Moonraker. You don't need it
  to control the *arm* (that's this repo's own web app), but it's extremely useful for the
  low-level stuff: watching the Klipper console/log, sending raw `MANUAL_STEPPER` commands while
  calibrating, and seeing driver errors immediately.

The easiest way to install all three is **[KIAUH](https://github.com/dw-0/kiauh)**, a
menu-driven installer script used by most of the Klipper community. It is a separate,
third-party tool (not part of this repo) — follow its own README, but in short:

```bash
cd ~
git clone https://github.com/dw-0/kiauh.git
./kiauh/kiauh.sh
```

From KIAUH's menu, in order:
1. **Install** → Klipper
2. **Install** → Moonraker
3. **Install** → Mainsail (when it asks about a config, you can decline — this repo supplies
   `printer.cfg` directly, see step 3 below)

When it's done, Klipper and Moonraker will be running as systemd services
(`klipper.service`, `moonraker.service`), and Mainsail will be reachable at
`http://<your-pi's-address>/` on port 80.

## 1. Flash the Octopus Pro

Klipper's firmware needs to be compiled and flashed onto the Octopus Pro board itself, once.

1. **Find your board's crystal variant.** BigTreeTech has shipped the Octopus Pro with more
   than one microcontroller/crystal combination over the years. This repo's `printer.cfg` is
   tuned for the **STM32F446 with a 12MHz crystal** — check your board (silkscreen, or BTT's own
   docs for your purchase date/revision) before flashing. If yours is different, you'll pick the
   matching options in step 3 below instead, and update `[mcu]` accordingly.
2. Put the Octopus Pro in bootloader mode: hold the board's **BOOT0** button, tap **RESET**,
   release **BOOT0**. Connect it to the Pi via USB.
3. On the Pi:
   ```bash
   cd ~/klipper
   make menuconfig
   ```
   Set:
   - Micro-controller Architecture → **STMicroelectronics STM32**
   - Processor model → **STM32F446**
   - Bootloader offset → **32KiB bootloader**
   - Clock Reference → **12 MHz crystal** (match whatever your board actually has)
   - Communication interface → **USB (on PA11/PA12)**

   Save and exit, then:
   ```bash
   make clean
   make
   ```
4. Flash it (the exact command depends on whether the board enumerates as a USB drive or a
   serial DFU device in bootloader mode — Klipper's own
   [Octopus flashing docs](https://www.klipper3d.org/Installation.html) cover both cases; the
   common case for this board is copying `out/klipper.bin` onto the USB drive that appears).
5. After flashing and a normal power cycle (not bootloader mode this time), confirm the board
   shows up:
   ```bash
   ls /dev/serial/by-id/
   ```
   You should see something like
   `usb-Klipper_stm32f446xx_XXXXXXXXXXXXXXXXXXXXXXXX-if00`. **Copy this exact string** — you'll
   need it in the next step.

## 2. Drop in this repo's printer.cfg

```bash
cp ~/6-axis-robot-arm/firmware/printer.cfg ~/printer_data/config/printer.cfg
```

Edit `~/printer_data/config/printer.cfg` and replace the placeholder `[mcu] serial:` line with
the exact string you copied above.

Restart Klipper so it picks up the new config:
```bash
sudo systemctl restart klipper
```

## 3. Check it worked

Open Mainsail (`http://<your-pi's-address>/` in a browser) — the status should go to
**"Printer is ready"** (green). If it shows an error instead, check:
- The `[mcu] serial:` line matches exactly what `ls /dev/serial/by-id/` shows.
- `journalctl -u klipper -e` for the actual error message.
- docs/09-troubleshooting.md for common first-boot issues.

You can also try moving one joint by hand from Mainsail's console, to confirm the connection
works end-to-end, **before** connecting this repo's web app:
```
MANUAL_STEPPER STEPPER=joint1 MOVE=5 SPEED=5
```
This should turn J1's motor a tiny amount. If a different joint turns, or it turns the wrong
exact amount, that's normal at this stage — docs/07 is exactly about calibrating that. The goal
here is just confirming Klipper can talk to the board and move a motor at all.

---

Next: [06 — Installing the cobot web app](06-cobot-backend-setup.md)
