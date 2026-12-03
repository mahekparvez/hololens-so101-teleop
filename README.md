# HoloLens SO-101 teleoperation

OpenXR wrist pose and pinch → authenticated WebSockets → robot-local clutch mapping, IK and limits → simulated or calibrated SO-101. A second WebSocket returns the robot camera and measured joints to the headset. Simulation and hardware use the same protocol, controller and IK.

Your original `~/Desktop/hand_robot` stays in place. This repository adapts its `HandIntentSource.cs` tracker calls and pinch measurement. The discoverable source specifies Unity 2021.3 as a starting point for a UWP ARM64 IL2CPP build. See [headset setup](hololens/README.md).

## 1. Simulation

From the repository root, with Python 3.12:

```sh
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
./deploy/fetch-model.sh
cp -n .env.example .env
```

Generate a key with `openssl rand -hex 32` and place it in `.env` as `TELEOP_KEY`. Start the server:

```sh
set -a; . ./.env; set +a
python -m teleop.server
```

In a second terminal from the repository root:

```sh
. .venv/bin/activate
set -a; . ./.env; set +a
python -m teleop.demo
```

When the demo connects, type `enable` in the server terminal. The demo performs a small synthetic move, checks measured joints and JPEG delivery, and verifies disarm on tracking loss. Run `python -m unittest discover -s tests -v` for the automated suite.

## 2. Same network

Keep the simulation server running first. On the robot computer, use Caddy as the TLS endpoint. Replace the example address with the robot computer's LAN address. The headset must trust the certificate chain for this address. For this local CA setup, install Caddy's root CA into the headset's trusted root store before connecting.

```sh
export TELEOP_DOMAIN=https://192.168.1.50
caddy run --config deploy/Caddyfile --adapter caddyfile
```

Set the headset origin to `wss://192.168.1.50`. Connect, type `enable` on the robot computer, tap **Enable** with the clutch released, then hold **Move**.

## 3. Different networks

Use a VPS you control with SSH remote forwarding enabled, Caddy installed, a DNS record for your domain, and ports 80 and 443 reachable. From the robot computer, with the server running:

```sh
export TELEOP_DOMAIN=robot.example.org
export TELEOP_VPS=user@robot.example.org
scp deploy/Caddyfile "$TELEOP_VPS:hololens.Caddyfile"
ssh "$TELEOP_VPS" "sudo env TELEOP_DOMAIN=$TELEOP_DOMAIN caddy run --config hololens.Caddyfile --adapter caddyfile"
```

In a second terminal on the robot computer:

```sh
export TELEOP_VPS=user@robot.example.org
ssh -NT -o ExitOnForwardFailure=yes -o ServerAliveInterval=10 -o ServerAliveCountMax=3 \
    -R 127.0.0.1:8765:127.0.0.1:8765 "$TELEOP_VPS"
```

On a separate network, connect the headset to `wss://robot.example.org` or run the demo with `python -m teleop.demo --origin wss://robot.example.org` and the same key. Both devices make outbound connections. This WSS relay architecture uses TLS, bearer authentication, and reverse SSH. STUN/TURN and WebRTC signaling apply to ICE-based transports and are absent from this fallback. Caddy terminates TLS, so the VPS operator can see the traffic.

## Hardware configuration and stop behavior

The hardware backend targets the existing `mahek_follower` calibration using your pinned LeRobot snapshot. Set the robot port, calibration ID and camera in `.env`. On the robot station, set `SO101_EXISTING_LOCK="$HOME/Desktop/hand_robot/.follower.lock"` if the original app is present. Stop any other servo clients before running this station. Verify all five joint directions and URDF-zero encoder ticks, the calibrated jaw endpoints, supported startup pose, workspace box and velocity register behavior on the actual station before setting `SO101_COMMISSIONED=yes`. The workspace box constrains the tool point and does not model link or scene collisions.

```sh
. .venv/bin/activate
python -m pip install -r requirements-hardware.txt
set -a; . ./.env; set +a
python -m teleop.server --hardware
```

The server starts disarmed, requires torque disabled at hardware startup, and checks the stored servo calibration. It writes and reads back present-position goals before the first torque enable. Type `stop` at the robot console for a software stop. Clutch release or recenter commands a measured-position hold and requires a fresh clutch engagement. Tracking loss, expiration, disconnect, or local stop also disarms and requires local `enable` followed by headset **Enable** with the clutch released. A hold writes measured position to the servo goal registers and checks readback. The arm keeps torque to support its weight. A software hold depends on functioning host, serial bus, and servos. Use a physical emergency stop appropriate to the station and support the arm against gravity. Serial timeouts and OS scheduling can delay the watchdog and the stop write.

See [wire format and upstream review](PROTOCOL.md) and [verification](TESTED.md).
