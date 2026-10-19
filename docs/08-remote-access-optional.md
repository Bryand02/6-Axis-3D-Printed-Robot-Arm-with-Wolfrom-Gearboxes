# 08 — Remote access (optional)

By default, the web app is only reachable from devices on your home network
(`http://<your-pi's-address>:8100`). This page covers two ways to reach it from anywhere —
pick one, you don't need both.

## Option A: Tailscale (recommended — simplest, free for personal use)

[Tailscale](https://tailscale.com/) creates a private mesh VPN between your devices. Once it's
set up, any device logged into your Tailscale account can reach the Pi at a stable private IP,
from anywhere, with no port forwarding and no public exposure of your home network.

```bash
# 1. Install (official script, detects your OS/architecture automatically)
curl -fsSL https://tailscale.com/install.sh | sh

# 2. Make sure the service is enabled
sudo systemctl enable --now tailscaled

# 3. Connect this Pi to your Tailscale account
#    --ssh also lets you SSH into the Pi through Tailscale, no separate key setup needed
sudo tailscale up --ssh
```

That last command prints a login URL — open it on *any* device (your phone is fine) and sign in
(Google/GitHub/Microsoft accounts all work, no new account needed).

Then:
```bash
tailscale ip -4   # prints the Pi's private Tailscale IP, e.g. 100.x.x.x
```

From any other device signed into the same Tailscale account, open
`http://<that-ip>:8100` — same web app, from anywhere.

**Tip:** since this Pi runs unattended, open
[the Tailscale admin console](https://login.tailscale.com/admin/machines), click the Pi, and
disable key expiry — otherwise it'll ask you to re-authenticate after a few months.

## Option B: Cloudflare Tunnel

If you'd rather have a real public URL (e.g. to share with someone who doesn't have Tailscale
installed) instead of a private-network-only address, a
[Cloudflare Tunnel](https://developers.cloudflare.com/cloudflare-one/connections/connect-networks/)
exposes a local port through a domain you control, without opening any ports on your router.
This requires owning a domain added to Cloudflare — follow Cloudflare's own
[Tunnel setup guide](https://developers.cloudflare.com/cloudflare-one/connections/connect-networks/get-started/)
to create a tunnel pointed at `http://localhost:8100`, then run `cloudflared` as a service on
the Pi so it reconnects automatically on boot.

## ⚠️ If you expose this publicly

Anything reachable from the internet should be treated more carefully than a home-network-only
setup:

- Keep `COBOT_API_TOKEN` (in `.env`) secret and random — it's the only thing standing between
  "anyone with the URL" and "anyone with the URL who can move the arm."
- Prefer Tailscale (Option A) if you don't specifically need a public URL — it never exposes
  anything to the open internet at all, which is a meaningfully smaller attack surface than a
  public tunnel.
- Remember this is a physical machine that moves with real force — think about who could
  plausibly end up with that link before deciding how public to make it.
