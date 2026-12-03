# Verification

Tested on macOS arm64 with Python 3.12.15.

- Fresh simulation environment installed from pinned requirements. The sparse-fetch script checked out the pinned SO-ARM100 model from GitHub. The real SO-101 URDF compiled in MuJoCo and produced synthetic camera frames.
- Eight automated tests exercised basis and quaternion conversion, invalid input, clutch and recenter, URDF joint and workspace limits, arm and gripper step limits, tracking loss, watchdog, local stop and deliberate re-enable, authenticated JPEG and state delivery, connection exclusivity, reconnect disarm, and stale sequence, timestamp, token and deadline rejection.
- The exact pinned LeRobot fork installed, passed dependency checks and loaded the local `mahek_follower` calibration without a serial connection.
- A driver contract test used a Feetech bus double to exercise goal pre-sync, torque-enable ordering, measured-position hold and failed hold readback. This tests the host's driver calls and error handling.
- The CLI demo passed over loopback WebSockets and over an authenticated public WSS round trip through a temporary Cloudflare Tunnel. Both runs verified movement in measured simulation joints, JPEG delivery, and disarm on tracking loss. The public test used one workstation as both endpoints.

Pending on real equipment:

- Unity editor and IL2CPP/UWP ARM64 compilation, deployment, XR clutch events, web socket, JPEG display, camera timing, LAN certificate trust, and a headset on separate Wi-Fi using the documented VPS route.
- Physical port and camera enumeration, servo direction/zero checks against the new-calibration URDF, observed speed and gripper endpoints, and fault/hold behavior under real serial and power conditions. The station had no matching USB serial device attached. No physical servo port was opened or motion commanded.
