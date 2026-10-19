# 04 — Raspberry Pi OS setup

## 1. Flash the OS

1. Download [Raspberry Pi Imager](https://www.raspberrypi.com/software/) on any computer.
2. Insert your microSD card.
3. In Raspberry Pi Imager:
   - **Device**: your Pi model (e.g. Raspberry Pi 4).
   - **OS**: "Raspberry Pi OS (64-bit)" — the regular desktop version is fine, or "Lite" if you
     don't need a desktop and only plan to use SSH.
   - **Storage**: your microSD card.
4. Click the gear icon (⚙) / "Edit Settings" **before** writing — this is the easiest way to
   get SSH and WiFi working without ever plugging in a monitor:
   - Set a hostname (e.g. `cobot-pi`).
   - Enable SSH, "Use password authentication" (or add your SSH key if you have one).
   - Set a username/password you'll remember.
   - Configure your WiFi SSID/password (or skip this if you'll use ethernet).
5. Write the image, then boot the Pi with the card inserted.

## 2. First connection

Find the Pi on your network (check your router's device list, or try
`ping cobot-pi.local` from another computer on the same network), then:

```bash
ssh <your-username>@cobot-pi.local
```

## 3. Update the system and install base tools

```bash
sudo apt update && sudo apt full-upgrade -y
sudo apt install -y git python3-venv python3-pip
```

## 4. Install the GPIO libraries (for the gripper servo)

The gripper servo code uses `gpiozero`, which on modern Raspberry Pi OS works best installed as
a **system package**, not through pip (pip install often fails or silently doesn't talk to the
hardware correctly on recent Pi OS releases):

```bash
sudo apt install -y python3-gpiozero python3-lgpio python3-rpi-lgpio
```

docs/06 shows how the backend's Python virtual environment is set up to see these system
packages even though it's isolated from the rest of the system for everything else.

## 5. (Recommended) give your user dialout/serial access

Lets your account talk to the Octopus Pro's USB serial port without needing `sudo` every time:

```bash
sudo usermod -aG dialout $USER
```

Log out and back in (or reboot) for this to take effect.

## 6. Clone this repository

Every later step refers back to files in this repo, so grab it now:

```bash
cd ~
git clone https://github.com/Bryand02/6-Axis-3D-Printed-Robot-Arm-with-Wolfrom-Gearboxes.git 6-axis-robot-arm
```

(All the docs from here on assume it's cloned to `~/6-axis-robot-arm` — rename the folder if
you'd like, just adjust the paths and the `WorkingDirectory`/`ExecStart` lines in
`software/systemd/cobot-api.service` to match.)

---

Next: [05 — Klipper, Moonraker, and Mainsail](05-klipper-moonraker-mainsail.md)
