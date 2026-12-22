# uav_sword — 以氣御劍 wrist controller

[한국어](README.md)

Move your wrist and the sword flies. This project tries to build **以氣御劍 (Igeo-eogeom)**, the wuxia art of flying a sword with one's *qi*, using a drone.

![Viewer driven by the fake watch: draw, thrust, slash, sheathe](docs/images/viewer.gif)

<sub>The viewer driven by the fake watch (`pc/sender_sim.py`), not by a real wrist or drone. The viewer UI is in Korean.</sub>

1. A **Galaxy Watch4** reads the direction and motion of the wrist and sends them to a PC over Wi-Fi.
2. The PC computes the **target position** for the sword (later, the drone) and shows it in 3D in a browser.
3. A C++ port of the same computation, [`brain_cpp/`](brain_cpp/README.en.md), passes it through a safety fence and issues drone position commands.

```mermaid
flowchart LR
    W["Galaxy Watch4<br/>Kotlin"] -- "UDP ~100 Hz" --> P["pc/receiver.py<br/>direction · gestures · target"]
    P --> V["3D viewer in a browser"]
    W -. "same UDP<br/>(only one at a time)" .-> B["brain_cpp<br/>C++ brain · safety fence"]
    B --> D["Simulated drone<br/>or Crazyflie (not flown yet)"]
```

## What works now

| Feature | Status |
|---|---|
| Watch → PC real-time stream (Wi-Fi UDP, ~100 Hz) | ✅ Verified on a real Watch4 |
| Aim the sword where the hand points | ✅ Verified on a real Watch4 |
| Draw the sword with a gesture (flick the forearm down) | ✅ Verified on a real Watch4 (angular rate about +250°/s) |
| Thrust / slash / sheathe gestures | 🟡 Verified with the simulator, real-wrist tuning in progress |
| C++ brain bridging to a drone (Stage 2, [`brain_cpp/`](brain_cpp/README.en.md)) | 🟡 Verified with a simulated drone and fake watch; not with a real watch or drone |
| Real drone control (Crazyflie) | ⬜ Code only, not flown yet |

## Quick start: run without a watch

You only need Python 3. There is nothing else to install.

Start the receiver from the repository root.
```powershell
python pc\receiver.py
```
In another PowerShell window, start the fake watch.
```powershell
python pc\sender_sim.py
```
Open **http://127.0.0.1:8000** in a browser.

> Some PCs do not open `localhost`. Always use `127.0.0.1`.

The sword sways left and right while **thrust out (draw) → thrust → slash → pull back (sheathe)** repeats, and at 10 s and 12 s the sword is drawn and sheathed as if the watch button were pressed (16 s cycle, see [how the fake watch runs](docs/architecture.en.md#pcsender_simpy)).

> If a real watch is streaming on the same Wi-Fi, its data mixes with the fake watch. Use another port for both, e.g. `--port 5099`.

To use a real watch, [install the watch app](docs/watch-app.en.md) and follow the [usage guide](docs/usage.en.md).

## Documents

| Document | Contents |
|---|---|
| [Watch app](docs/watch-app.en.md) | Build, watch developer mode, wireless connection and install |
| [Usage · tuning · troubleshooting](docs/usage.en.md) | Running, gestures, command-line options, sensitivity, common problems |
| [Structure and code flow](docs/architecture.en.md) | Overall structure, folder layout, file connections, per-file flowcharts |
| [Packets and coordinate frames](docs/protocol.en.md) | UDP packet format; watch, world and user frames |
| [C++ brain](brain_cpp/README.en.md) | Tremor filtering, safety fence, connecting a drone |
| [Development log](docs/devlog.md) (Korean) | Trial and error, and the reasons behind decisions |

## Next steps

```mermaid
flowchart LR
    S1["Stage 1 ✅<br/>watch → PC aim and draw<br/>(pc/ · watch-app/ in this repo)"] --> S2["Stage 2 🟡<br/>C++ brain brain_cpp/<br/>verified with a simulated drone"]
    S2 --> S2b["record with a real watch ·<br/>first Crazyflie flight (inside a net)"]
    S2b --> S3["Stage 3 ⬜<br/>sword-shaped frame<br/>ducted propellers in the blade"]
    S3 --> S4["Stage 4 ⬜<br/>several swords (formation)<br/>swarm control"]
```

1. **Real tuning of thrust, slash and sheathe**: match the thresholds while watching the console numbers.
2. **Real drone link**: send `setpoint` (x, y, z, yaw) as a position command to a small drone with indoor positioning (Crazyflie + Lighthouse). The C++ brain is in [`brain_cpp/`](brain_cpp/README.en.md); it has not flown yet.
3. **Sword-shaped frame**: build an airframe shaped like a sword with small ducted propellers in the blade.
4. **Several swords (formation)**: move several drones together with swarm control.

### Safety and regulations
- The blade must be a **blunt material** and the propellers must be enclosed by **ducts or guards**.
- Develop **inside an indoor net**.
- Most of the Han River area in Seoul is a no-fly or restricted zone, so **flight approval from the Capital Defense Command** (via the Drone One-Stop civil service) is needed, and filming needs a separate permit. For outdoor demos, look first at the designated **Han River drone parks**.
- Rules change often; before flying, check the location with the **Ready to fly** app from the Ministry of Land, Infrastructure and Transport and the Korea Transportation Safety Authority.
