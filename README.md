# HoloLens SO-101 teleoperation

Use HoloLens 2 hand tracking to control a simulated or calibrated SO-101 arm. Hold the clutch and move your wrist to move the robot. Pinch to close the gripper. The headset displays the robot camera, measured joint positions, and connection status.

**Start with the simulator on the laptop that will sit beside the arm.** The HoloLens app connects to the same robot API from any network that can reach its WSS endpoint. The native headset build and physical arm are awaiting device verification. See [what was tested](TESTED.md).

## What runs where

| Device | Responsibility |
| --- | --- |
| HoloLens 2 | Tracks the operator's wrist and fingers through OpenXR, sends hand poses and clutch commands, and displays the robot camera and measured joints. |
| One laptop next to the SO-101 | Runs input validation, inverse kinematics, motion limits and the watchdog. It reads joint positions and a camera aimed at the workspace. In hardware mode the laptop owns the USB servo connection. In simulation mode it runs the virtual arm. |
| SO-101 | Receives joint targets from the laptop over USB and moves using its servo controllers. |
| Optional HTTPS relay | Gives the headset a trusted, reachable address and forwards traffic. Robot control runs on the robot-side laptop. A local Caddy endpoint can serve a same-network setup without a public relay. |

One robot-side laptop and the headset are enough for the runtime. The supported native Unity packaging workflow uses a Windows build environment separately. The [Holoweld WebXR prototype](https://github.com/mahekparvez/holoweld/tree/main/stage-2-mixed-reality) serves assets from a laptop and runs its own simulation and hand tracking in HoloLens Edge. Use it to check headset input before the native build. Its browser simulation is separate from this repository's robot controller.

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

## Choose the robot-side operating system

The headset uses the same WSS protocol and build regardless of the robot host. Host differences live in the installation, USB port, camera device, and site configuration.

| Robot host | What to run |
| --- | --- |
| macOS | Follow the shell commands below. The simulator and public WSS round trip were tested on Apple silicon. Hardware mode uses a local `/dev/cu.*` serial port and an OpenCV camera index. Physical commissioning is pending. |
| Linux | Follow the same shell commands with Python 3.12. Use the robot's stable `/dev/serial/by-id/…` path when available, or its `/dev/ttyACM*` / `/dev/ttyUSB*` device. Give the station account access to serial and camera devices. Hardware mode uses POSIX serial locking. Linux has yet to be verified in this project. |
| Windows | Use the Windows laptop for the native Unity build. To run the current robot host on a Windows laptop, use a Linux environment with servo and camera USB passthrough, or use a separate macOS or Linux laptop as the robot host. The current hardware backend requires `fcntl` and `termios`. A native Windows COM-port backend and Linux guest USB passthrough have yet to be verified here. |

## Install on the robot computer

Use Git, Python 3.12, OpenSSL, and a POSIX shell on the chosen robot host. The repository and its pinned hardware dependency are private, so the installer needs access to both repositories. These commands install the simulator and fetch its pinned robot model. If you already have the repository locally, start at the `cd` command.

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

On Windows, use the existing Unity/OpenXR project if you have one. Add the [headset component](hololens/HandIntentSource.cs), wire its clutch and display controls, then build and deploy the UWP ARM64 app from Visual Studio. Follow the [scene setup and deployment guide](hololens/README.md) for the Unity capabilities, OpenXR profile, and UI bindings. For [Holoweld](https://github.com/mahekparvez/holoweld), use its pinned Unity 2022.3.62f1 project under `stage-2-mixed-reality/Unity`. Add the teleop component and scene bindings before using Holoweld's `Build-HoloLens.ps1`. Once deployed, point the headset at the simulator on the chosen robot host first.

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

## Set up a new customer site

The installer and site owner should identify the robot host, SO-101 follower, camera, robot base location, tool, work area, and network endpoint. Configure each installation in its own local `.env`. The checked-in example contains a previous station's device names as examples.

1. **Bring up the network and camera.** Connect the camera to the robot laptop and aim it so the operator can see the tool and work area. Choose the LAN or different-network route above. Set a fresh `TELEOP_KEY` for the site, then test that the headset can see simulation video and joint state before switching to hardware.
2. **Calibrate this follower.** Use LeRobot's calibration procedure with the station's installed driver. Set `SO101_CALIBRATION_ID` to the calibration saved for this physical arm. If migrating an already calibrated arm, copy its matching calibration to the LeRobot calibration directory for the station account. The backend checks the file against the servo calibration before motion.
3. **Measure the station in the robot base frame.** Define a conservative tool-point box in meters, with X forward, Y left and Z up. Consider the actual table, fixtures, attached tool, and surrounding equipment. Measure the five URDF-zero encoder values and verify each joint direction. Commission the permitted servo speed and jaw endpoints on that arm.
4. **If the customer provides a CAD model, simulation, or Unity scene**, identify the robot base origin and orientation, length units, tool tip, and fixture locations. Use those measurements to configure the workspace box. A customer Unity scene can host the teleop UI and headset component. Site CAD and obstacle meshes are not currently imported into the robot controller, and the tool-point box does not check collisions with fixtures or other arm links. A different tool geometry, full collision model, or different robot needs an explicit model or controller integration before use.
5. **Rehearse before enabling.** Keep `SO101_COMMISSIONED=no` while configuring. Verify the headset against simulation and check stop, tracking loss, and reconnect. Before powered motion, confirm the configured serial device, saved joint readings and torque-off startup, and arrange mechanical support and a reachable physical stop. Close any other servo client.

### Per-site settings

Copy [`.env.example`](.env.example) to `.env` and replace the station-specific values. Keep keys and calibration data local to the site.

| Setting | What the site owner supplies |
| --- | --- |
| `TELEOP_KEY`, `TELEOP_HAND` | Site-specific key shared with the headset and selected tracking hand. |
| `SO101_PORT`, `SO101_CAMERA` | USB device path for the follower and OpenCV camera index or capture source on this laptop. |
| `SO101_CALIBRATION_ID` | Saved LeRobot calibration ID for this follower. |
| `SO101_ZERO_TICKS`, `SO101_JOINT_SIGNS` | Five comma-separated encoder zero values and five `+1` or `-1` directions, in shoulder pan, shoulder lift, elbow flex, wrist flex, wrist roll order. |
| `SO101_WORKSPACE` | Quoted JSON, `'[[xmin,ymin,zmin],[xmax,ymax,zmax]]'` in meters in the robot base frame. Substitute measured numbers for the six labels. |
| `SO101_SERVO_SPEED`, `SO101_COMMISSIONED` | Verified servo velocity-register value and the local commissioning gate. Set the gate to `yes` only after the checks above are complete. |
| `SO101_MODEL_DIR` | Path to the pinned SO-101 model checkout created by `deploy/fetch-model.sh`. The server checks its revision. |
| `SO101_EXISTING_LOCK` | Existing station lock path if coordinating with the original `hand_robot` application. Leave it blank if the original app is absent. |

Moving the robot, changing the tool, moving fixtures, or switching the camera can invalidate the site setup. Review the workspace and camera view and repeat the relevant checks before enabling at the new site.

### Start the commissioned follower

```sh
. .venv/bin/activate
python -m pip install -r requirements-hardware.txt
set -a; . ./.env; set +a
python -m teleop.server --hardware
```

The server starts disarmed, requires torque disabled at hardware startup, and checks the stored servo calibration. It writes and reads back present-position goals before the first torque enable. Type `stop` at the robot console for a software stop. Clutch release or recenter commands a measured-position hold and requires a fresh clutch engagement. Tracking loss, expiration, disconnect, or local stop also disarms and requires local `enable` followed by headset **Enable** with the clutch released. A hold writes measured position to the servo goal registers and checks readback. The arm keeps torque to support its weight. A software hold depends on functioning host, serial bus, and servos. Use a physical emergency stop appropriate to the station and support the arm against gravity. Serial timeouts and OS scheduling can delay the watchdog and the stop write.

See [wire format and upstream review](PROTOCOL.md) and [verification](TESTED.md).
