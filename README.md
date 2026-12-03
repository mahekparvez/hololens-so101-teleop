# HoloLens SO-101 teleoperation

Use HoloLens 2 hand tracking to control a simulated or calibrated SO-101 arm. Hold the clutch and move your wrist to move the robot. Pinch to close the gripper. The headset displays the robot camera, measured joint positions, and connection status.

**Start on a Mac with the simulator.** The robot server and synthetic headset demo run on macOS. Building and deploying the HoloLens app requires Windows with Unity UWP build support and Visual Studio ARM64 tools. The HoloLens build and physical arm are still awaiting device verification. See [what was tested](TESTED.md).

## How it works

```mermaid
flowchart LR
    subgraph headset["HoloLens 2"]
        hand["OpenXR wrist pose, pinch, and clutch"]
        display["Camera, measured joints, and status"]
    end
    subgraph host["Robot computer"]
        sockets["Authenticated WebSocket endpoints"]
        adapter["Coordinate conversion and input freshness"]
        controller["Clutch-relative mapping, IK, and motion limits"]
        backend["MuJoCo simulator or LeRobot SO-101"]
        feedback["Camera and measured joint state"]
    end
    hand -->|"Pose samples · /motion"| sockets
    sockets --> adapter --> controller -->|"Joint targets"| backend
    backend --> feedback --> sockets
    sockets -->|"JPEG + JSON · /video"| display
```

1. Connect the headset, type `enable` at the robot console, and tap **Enable** on the headset with the clutch released.
2. Hold **Move** to capture your current wrist pose and the robot tool pose. From that point the robot follows relative hand movement. **Recenter** clears the reference so you can release and engage again from a comfortable pose.
3. The robot computer converts Unity coordinates, checks sample freshness, solves inverse kinematics using the SO-101 model, and limits joint positions, speed, and tool workspace before sending commands.
4. Release **Move** to hold position. Tracking loss, stale input, disconnect, or a local stop also clears motion authority. Reconnecting requires both enables again.

### Technology stack

| Layer | Technology |
| --- | --- |
| Headset | C# and Unity with Microsoft Mixed Reality OpenXR hand tracking. The checked-in component adapts the tracker from `hand_robot`. Unity 2021.3 LTS is the starting point for the HoloLens UWP ARM64 IL2CPP build. |
| Network | Python 3.12 and `aiohttp` serve two authenticated WebSockets. Unity uses `ClientWebSocket`. The motion socket accepts one fresh pose per challenge. The feedback socket returns measured state as JSON and camera frames as JPEG. |
| Control | NumPy and the pinned `vr-teleop-kit` clutch mapper and IK solver use TheRobotStudio's SO-101 URDF. OpenCV handles camera capture and JPEG encoding. |
| Robot backends | MuJoCo provides the kinematic simulation. A pinned LeRobot build provides the Feetech driver for the calibrated physical follower. |
| Deployment | Caddy terminates TLS. For different networks, an outbound reverse SSH connection links the robot computer to a VPS. See the [LiveKit compatibility review](PROTOCOL.md#upstream-review-and-attribution) for the transport decision. |

## Install on the robot computer

Use Git, Python 3.12, and OpenSSL. These commands install the simulator and fetch its pinned robot model. If you already have the repository locally, start at the `cd` command.

```sh
git clone https://github.com/mahekparvez/hololens-so101-teleop.git
cd hololens-so101-teleop
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
./deploy/fetch-model.sh
cp -n .env.example .env
openssl rand -hex 32
```

Copy the generated value into `TELEOP_KEY` in `.env` and keep it private. The headset and demo use the same key. Hardware-only settings are documented below.

## 1. Run the local simulation

Start the server from the repository root:

```sh
. .venv/bin/activate
set -a; . ./.env; set +a
python -m teleop.server
```

In a second terminal, from the same directory:

```sh
. .venv/bin/activate
set -a; . ./.env; set +a
python -m teleop.demo
```

When the demo says it's waiting, type `enable` in the **server terminal**. The synthetic headset sends a small movement, checks measured joint motion and JPEG delivery, then verifies disarm on tracking loss. Run `python -m unittest discover -s tests -v` for the automated suite.

The temporary Mac webcam demo is outside this repository. Its index-guided fixed jaw, thumb-driven moving jaw, wrist-roll and elbow-to-wrist-flex mapping are specific to that demo. The checked-in HoloLens client sends wrist position, wrist orientation, and thumb–index pinch.

## Install the HoloLens client

On Windows, use the existing Unity/OpenXR project if you have one. Add the [headset component](hololens/HandIntentSource.cs), wire its clutch and display controls, then build and deploy the UWP ARM64 app from Visual Studio. Follow the [scene setup and deployment guide](hololens/README.md) for the Unity capabilities, OpenXR profile, and UI bindings. Once deployed, the headset can connect to the simulation or robot server on your Mac.

## 2. Same network

Keep the simulation server running. Install Caddy on the robot computer and use it as the TLS endpoint. Replace the example address with the robot computer's LAN address. The headset must trust the certificate chain for this address. For this local CA setup, install Caddy's root CA into the headset's trusted root store before connecting.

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
