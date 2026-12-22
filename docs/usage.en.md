# Usage · tuning · troubleshooting

[README](../README.en.md) · [한국어](usage.md)

## Usage

### Running
1. Start the receiver on the PC. If the watch is on the right wrist, add `--hand right`.
   ```powershell
   python pc\receiver.py
   ```
   If a Windows Firewall dialog appears on first run, allow **private networks**.
2. Open **http://127.0.0.1:8000** in a browser.
3. On the watch, open the **이기어검 밴드** app and press **전송 시작** (start streaming).
   - It works when the watch status changes to `Wi-Fi · 약 100 Hz` and the top of the viewer to `연결 · 약 100 Hz` (connected · ~100 Hz).
   - The default address `255.255.255.255` means "send to the whole Wi-Fi". If the router blocks it, enter the PC's IP (from `ipconfig`).
4. Stretch the arm straight in front of the body and press **정면 보정** (forward calibration) in the viewer. Pressing Enter in the console does the same. (It also calibrates once automatically on the first packet.)

### Gestures

| Current state | Gesture | Result |
|---|---|---|
| Sheathed | **Flick** the forearm down (thrust out) | **Draw**: the sword flies to 1.5 m where the hand points |
| Drawn | **Flick** down again | **Thrust**: the sword extends to 3 m and returns after 0.5 s |
| Drawn | **Jerk** the forearm up (pull back) | **Sheathe**: the sword returns beside the right hip |
| Drawn | **Swing** the wrist fast | **Slash** |
| Any | Watch **draw/sheathe button** | Each press **toggles** draw and sheathe |

```mermaid
flowchart LR
    START(["first packet"]) -- "button value 0" --> SH["Sheathed<br/>sword at HOME<br/>(beside the right hip)"]
    START -- "button value 1" --> DR["Drawn<br/>sword 1.5 m along the fingertip"]
    SH -- "thrust out: value > threshold<br/>or button<br/>→ 0.7 s detection block" --> DR
    DR -- "pull back: value < −threshold<br/>or button<br/>→ 0.7 s detection block" --> SH
    DR -- "thrust out: value > threshold" --> TH["Thrust<br/>sword out to 3 m"]
    TH -- "0.5 s elapsed<br/>(0.2 s more detection block)" --> DR
    TH -- "button" --> SH
    DR -- "slash: gyro > 7 rad/s<br/>→ 0.4 s detection block" --> SL["Slash<br/>(event only, stays drawn)"]
    SL --> DR
```

- Detection only looks at **fast** changes of the arm angle. Slow arm movement while aiming is ignored.
- After a gesture changes the state, the watch button label may not match the real state. The real state is shown at the top of the viewer. The button always switches to the opposite of the current state.

### Command-line options (`pc/receiver.py`)
| Option | Default | Description |
|---|---|---|
| `--hand left\|right` | `left` | Wrist wearing the watch |
| `--mode pitch\|velocity` | `pitch` | Gesture detection method (see [`pc/receiver.py`](architecture.en.md#pcreceiverpy)) |
| `--thrust N` | pitch: 120°/s, velocity: 0.8 m/s | Thrust-out (draw, thrust) threshold. Lower triggers more easily |
| `--pull N` | pitch: 120°/s, velocity: 0.8 m/s | Pull-back (sheathe) threshold |
| `--port N` | `5005` | UDP receive port (must match the watch app) |
| `--web-port N` | `8000` | Viewer port |
| `--no-web` | | Console only, no viewer |
| `--duration N` | | Exit after N seconds (for tests) |

`pc/sender_sim.py` accepts `--host`, `--port`, `--format igeo1|igeo2` (mimic the old/new watch app), `--yaw-offset` (arbitrary heading of the watch, to test calibration) and `--duration`.

### Reading the console
The console prints a line every 0.2 s (in Korean).
```
[연결  98.0Hz 손실 0] 발검  방향 yaw  12.3° pitch  5.1°  목표 ( 1.45,  0.31,  1.53)  각속 +250.00/-30.00 °/s (기준 +120.00/-120.00, pitch, 원본)
```
- `연결` / `끊김`: connected / disconnected. `손실`: number of packets lost in between
- `발검` / `회수`: drawn / sheathed
- `방향` (direction): where the hand points. yaw is left-right (+ = left), pitch is up-down (+ = up)
- `목표` (target): where the sword (drone) should go, in m. x forward, y left, z up
- `각속 +a/-b`: over the last second, the maximum (downward) and minimum (upward) arm-angle rate. **Look at these numbers when tuning sensitivity.** (`속도` / `가속` in velocity mode or with the old app.)
- `기준`: current thresholds. The last word, `원본` / `옛 앱`: an IGEO2 packet with raw acceleration, or an old IGEO1 packet

## Tuning values

At the top of `SwordState` in `pc/receiver.py`.

| Value | Default | Meaning |
|---|---|---|
| `PITCH_FLICK` | 120 °/s | Pitch-mode threshold. A real Watch4 gave about +250°/s when drawing |
| `PITCH_WINDOW` | 0.12 s | Window over which the angle rate is measured |
| `GESTURE_COOLDOWN` | 0.7 s | Time detection is blocked after a gesture |
| `REACH` / `THRUST_REACH` | 1.5 / 3.0 m | Distance to the sword normally / while thrusting |
| `THRUST_TIME` | 0.5 s | How long a thrust lasts |
| `SLASH_GYRO` | 7 rad/s | Slash angular-rate threshold |
| `SMOOTH` | 0.25 | How smoothly the target follows (smaller = smoother but slower) |
| `HOME` | (0.3, −0.5, 1.0) m | Sheathed position (beside the right hip) |
| `SHOULDER` | (0, 0, 1.4) m | Point the sword extends from |
| `THRUST_VEL` / `PULL_VEL` | 0.8 m/s | Velocity-mode thresholds |
| `VEL_TAU` | 0.3 s | Velocity mode: time for the velocity estimate to decay to 0 |
| `GRAVITY_TAU` | 1.0 s | Velocity mode: time to pull the gyro-tracked gravity toward the raw accelerometer |
| `THRUST_ACCEL_LIN` / `PULL_ACCEL_LIN` | 3 m/s² | Thresholds with the old watch app (IGEO1) |

> Changing these also changes the Stage 2 C++ test reference values. Regenerate them with `python brain_cpp/test/make_golden.py`, or CI will fail.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Viewer does not open | Use **http://127.0.0.1:8000** instead of `localhost`. If another program uses port 8000, use `--web-port 8765` |
| Viewer keeps saying "not connected" | Check that Python is allowed through the firewall. Try entering the PC's IP in the watch address field |
| Watch status stuck at `Wi-Fi 대기` (waiting for Wi-Fi) | Check the watch's Wi-Fi. If needed, turn the watch's Bluetooth off for a moment so it switches to Wi-Fi |
| Draw never triggers / triggers too easily | Watch `각속 +a/-b` in the console and set `--thrust` and `--pull` slightly below (or above) it |
| Raising the arm lowers the sword | Use the other `--hand` |
| Direction slowly rotates | Rotation-sensor drift. Press **forward calibration** again |
| Low Hz | Keep the watch screen on and turn off power saving |
| Strange test numbers (194 Hz, thousands lost) | A real watch and the fake watch are mixed on one port. Use `--port 5099` for the fake watch |
| Android Studio pairing dialog does not proceed | The Watch4 is ADB Wi-Fi v1.0. Connect from PowerShell as in [Wireless connection (using PowerShell)](watch-app.en.md#wireless-connection-using-powershell) |
| `protocol fault` from `adb pair` | The port number was entered instead of the code. Enter the 6-digit **pairing code** |
| App does not install on the phone | Expected. It is a watch-only app |
