# brain_cpp — Stage 2: the C++ brain between the watch and the drone

[한국어](README.md)

Stage 1 (`pc/receiver.py`) aims and draws an on-screen sword from Galaxy Watch4 wrist motion.
Stage 2 **ports that computation to C++ so it can send position commands to a real drone**.
For the same input it produces **the same result as Stage 1** (checked by tests), and then adds what a drone needs: jitter filtering, a safety fence, a link-loss watchdog and a drone output.

No real drone or watch is available right now, so **a simulated drone is the default backend**.
The code goes in first and hardware verification comes later. The table below says what has been checked and what has not.

## Verification status

| Item | Status | How |
|---|---|---|
| Same result as the Stage 1 Python code (direction, target, draw/thrust/slash/sheath, loss count) | ✅ | `test_parity.cpp`: reference values produced by the real `receiver.py` for 7 cases (IGEO1/IGEO2, pitch/velocity, left/right hand, threshold overrides, jitter/loss/garbage/app restart/recalibration), compared packet by packet, tolerance 1e-9 |
| Reference values match the current Python code | ✅ CI | `make_golden.py --check` |
| No heap allocation on the real-time path | ✅ | `test_realtime.cpp` counts global `operator new` over parse → brain → sim drone/CSV output: 0 |
| Fence, max speed, keep-out cylinder around the user | ✅ sim | gtest + `sword_replay --check` (3 synthetic recordings + a 120 s rough one, both attitude modes) |
| Link loss → hold → land → stop; re-arm only after recalibration | ✅ sim | gtest `WatchdogHoldThenLandThenStop`; replay stops ~4.3 s after the last packet |
| Real UDP input (fake watch `pc/sender_sim.py` → `sword_brain`) | ✅ Windows local, CI Linux & Windows | ~92 Hz, no loss, recorded and replayed |
| Crazyflie CRTP command byte layout | ✅ | `test_crtp.cpp` (same layout as cflib `commander.py`) |
| Crazyflie backend compiles and links | ✅ CI Linux | `-DBRAIN_WITH_CRAZYFLIE=ON` (no radio, so it stops at the expected connection failure) |
| **Running the C++ brain from a real Galaxy Watch4** | ⬜ not verified | Same packet format as Stage 1, so it should work, but it has not been tried |
| **Whether the attitude complementary filter (`--attitude fused`) helps on a real wrist** | ⬜ not verified | Synthetic data only (less jitter; a brief 20° attitude glitch is reduced below 7°). Real gyro noise and latency are unknown |
| **Whether the One-Euro settings (1.5 Hz, β 1.5) suit real hand tremor** | ⬜ not verified | Synthetic noise only |
| **Real Crazyflie flight** (Crazyradio link, Lighthouse positioning, takeoff/tracking/landing) | ⬜ not verified | No airframe or radio; nothing has ever been sent. First flight must be inside a net with a low `--vmax` |
| End-to-end latency (watch → drone command) | ⬜ not verified | Only the processing time inside the brain was measured (see "Latency") |

## Quick start

### Build and test

CMake 3.16+ and a C++17 compiler. gtest is downloaded if not installed.

```bash
cmake -S brain_cpp -B brain_cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build brain_cpp/build
ctest --test-dir brain_cpp/build --output-on-failure
```

On Windows run the same commands from an "x64 Native Tools Command Prompt for VS" (checked with Visual Studio Build Tools 2022).

### Without a watch: replay a recording

```bash
brain_cpp/build/sword_replay brain_cpp/test/data/igeo2_clean.rec --check
brain_cpp/build/sword_replay brain_cpp/test/data/igeo2_rough.rec --attitude fused --out cmds.csv
python brain_cpp/test/make_golden.py --synth long.rec --duration 120 --rough   # make a synthetic recording
```

`--check` exits with code 1 if the fence, speed limit or keep-out zone is violated, or if the drone does not stop after the input ends.

### Without a watch: live, with the fake watch

```bash
brain_cpp/build/sword_brain --port 5099              # terminal 1 (simulated drone)
python pc/sender_sim.py --port 5099                  # terminal 2 (Stage 1 fake watch)
```

### With the real watch (not verified)

Start the watch app as in Stage 1 and run `sword_brain`. It uses the same port (5005) as `receiver.py`, so run only one of them.

```bash
brain_cpp/build/sword_brain --record session.rec     # record packets to replay them later
```

While running, **Enter** = take the current hand direction as forward (also re-arms after landing/stop). Sending `CALIBRATE` over UDP does the same.

### With a Crazyflie (not verified)

```bash
cmake -S brain_cpp -B brain_cpp/build -DBRAIN_WITH_CRAZYFLIE=ON    # Linux needs libusb-1.0-0-dev
cmake --build brain_cpp/build
brain_cpp/build/sword_brain --backend crazyflie --uri radio://0/80/2M/E7E7E7E7E7 \
    --arena 1.0,0.0,0.0,0 --vmax 0.5 --fence-max 2,1,1.5 --log flight.csv
```

`--arena x,y,z,yaw` gives where the user stands and faces in arena (Lighthouse) coordinates.
The Crazyflie must have a positioning system running and its estimator must know its position.

## Structure

### Data flow

```mermaid
flowchart LR
    W["Galaxy Watch4<br/>(Stage 1 watch-app)"] -- "UDP 5005<br/>IGEO1/IGEO2 CSV<br/>~100 Hz" --> U
    subgraph B["sword_brain (single thread)"]
        U["UdpReceiver<br/>select + non-blocking"] --> P["parse_packet"]
        P --> A["AttitudeFilter<br/>watch: pass-through<br/>fused: gyro + watch attitude"]
        A --> L["SwordLogic<br/>= receiver.py SwordState<br/>direction · gestures · target"]
        L --> F["Jitter filter<br/>One-Euro (default)<br/>or Stage 1 lerp"]
        F --> S["SafetyFilter<br/>fence · keep-out · max speed"]
        S --> C["Command"]
        T["on_tick 100 Hz<br/>link-loss watchdog"] --> C
    end
    C --> K{{"CommandSink"}}
    K --> SIM["SimDrone<br/>simulated drone (default)"]
    K --> CSV["CsvSink<br/>command log"]
    K --> CF["CrazyflieSink<br/>CRTP position setpoint"]
    CF -- "Crazyradio" --> D["Crazyflie<br/>+ Lighthouse"]
    U -. "--record" .-> R[("recording .rec")]
    R -. "sword_replay" .-> P
```

### Code flow: one packet

```mermaid
flowchart TD
    A["recvfrom → buffer (512 B on the stack)"] --> B{"parse_packet<br/>IGEO1 14 fields / IGEO2 17<br/>non-finite values rejected"}
    B -- "fail" --> X["drop (bad-format count +1)"]
    B -- "ok" --> C["AttitudeFilter.update<br/>dt = watch timestamp difference"]
    C --> D["SwordLogic.update(pkt, receive time)"]
    D --> E{"attitude present?<br/>|q|² ≥ 0.5"}
    E -- "no" --> Y["no command<br/>(watchdog handles it)"]
    E -- "yes" --> F{"flight mode"}
    F -- "Land / Stop" --> Z["ignored<br/>until recalibrated"]
    F -- "Idle + calibrated" --> G["arm: start from start position"]
    F -- "Track / Hold" --> H
    G --> H["desired = One-Euro(hand target)<br/>or Stage 1 lerp target"]
    H --> I["SafetyFilter.step<br/>clamp to fence → speed limit<br/>→ slide around the keep-out cylinder"]
    I --> J["Command(Track) → CommandSink.send"]
```

### Flight modes

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Track: first packet with attitude (forward calibration)
    Track --> Hold: no packet for 0.25 s
    Hold --> Track: packets resume
    Hold --> Land: no packet for 2 s
    Track --> Land: no packet for 2 s
    Land --> Stop: height < 0.08 m (motors off)
    Land --> Idle: recalibrate (re-arm)
    Stop --> Idle: recalibrate (re-arm)
```

Landing and stop are not released by new packets. This keeps an accidental hand movement from launching the drone again.

### File map

```mermaid
flowchart LR
    subgraph core["sword_core (static library, no sockets or drone libraries)"]
        vec["vec.hpp<br/>Vec3 · Quat"]
        ring["ring.hpp<br/>fixed-size ring buffer"]
        pkt["packet.hpp/.cpp"]
        logic["sword_logic.hpp/.cpp"]
        filt["filters.hpp/.cpp<br/>complementary · One-Euro"]
        safe["safety.hpp/.cpp"]
        cmd["command.hpp<br/>Command · CommandSink · ArenaFrame"]
        brain["brain.hpp/.cpp"]
        sinks["sinks.hpp/.cpp<br/>SimDrone · CsvSink · FanoutSink"]
        crtp["crtp.hpp<br/>CRTP bytes"]
        rec["recording.hpp"]
        lat["latency.hpp"]
    end
    pkt --> vec
    logic --> pkt & ring
    brain --> logic & filt & safe & cmd
    sinks --> cmd & safe
    main_brain["src/main_brain.cpp<br/>sword_brain"] --> brain & sinks & rec & lat & udp["src/udp.hpp/.cpp"] & opts["src/options.hpp"]
    main_brain -. "BRAIN_WITH_CRAZYFLIE" .-> cfs["src/crazyflie_sink.cpp"] --> crtp & cfl["crazyflie-link-cpp"]
    main_replay["src/main_replay.cpp<br/>sword_replay"] --> brain & sinks & rec & lat & opts
    tests["test/*.cpp (gtest)"] --> core
    golden["test/make_golden.py"] --> recv["pc/receiver.py"] & sim["pc/sender_sim.py<br/>FakeWatch"]
    golden --> data[("test/data<br/>*.rec · *.expected.csv")]
    tests --> data
```

## Coordinates and commands

Same as Stage 1: **+X = user's forward, +Y = left, +Z = up, origin = at the user's feet, metres.**
Forward is the horizontal direction the hand points at on the first packet (or on Enter).

| Value | Default | Meaning |
|---|---|---|
| `shoulder` | (0, 0, 1.4) | Point the sword extends from (same as Stage 1) |
| `home` | (0.3, −0.5, 1.0) | Beside the right hip (same as Stage 1) |
| Fence | x −3…3.5, y −3…3, z 0.3…2.5 | An indoor net that fits a 3 m thrust and headroom |
| Keep-out cylinder | radius 0.5 m | Swinging from front to back goes around the user, not through |
| Max speed | 2.0 m/s, vertical 1.0 m/s | A thrust (1.5 → 3 m) takes about 0.75 s |
| Link loss | 0.25 s hold, 2 s land (0.4 m/s descent) | |
| Start position | (0.3, −0.5, 0) | On the floor below `home` |

The drone gets **position + sword-tip heading (yaw)**. For a Crazyflie this is the generic commander position setpoint (port 7, type 7: x, y, z, yaw).

## Design decisions

### Why Crazyflie (not PX4 + MAVSDK)

- Stage 1's README and devlog already chose **Crazyflie + Lighthouse** as the next step. A palm-sized airframe inside a net fits this project's safety constraints.
- It accepts position setpoints and closes the position loop on board; the brain only says "where".
- `crazyflie-link-cpp` depends only on libusb, and a command is 17 bytes. MAVSDK needs a PX4 vehicle, offboard mode switching and heartbeats.
- Output sits behind the `CommandSink` interface, so a PX4 backend (MAVSDK `Offboard::set_position_ned`) can be added later without touching the brain.

### Attitude: why the complementary filter is optional

The watch already sends a Game Rotation Vector attitude (gyro + accelerometer, no magnetometer). According to Stage 1's devlog (section 5), it **mistakes hand acceleration for tilt during fast thrusts**.
`--attitude fused` predicts the attitude by rotating the previous one with the gyro (`q ⊗ exp(ω dt/2)`) and pulls it toward the watch attitude by `dt/(τ+dt)` (τ = 0.3 s).
The gyro rejects short glitches; the watch attitude corrects long-term drift. In synthetic tests a 20° glitch lasting 0.1 s is reduced below 7°.
It **has not been checked on a real watch** and it changes results relative to Stage 1, so the default stays `watch`, identical to Stage 1.

### Jitter: One-Euro

Stage 1's `target = lerp(target, raw, 0.25)` moves 25% **per packet**, so smoothing changes when packets are dropped or bunched.
One-Euro uses the time step (watch timestamp): it filters at 1.5 Hz when still and raises the cutoff when moving fast to cut lag.
It follows a 1.5 m jump to 90% within 0.2 s and reduces 2 cm jitter below 30% (tests).
`--smoothing lerp` gives exactly Stage 1's target.

### Latency: no allocation in the loop

- All state lives inside the objects with fixed sizes. The pitch history is a 256-slot ring buffer (Python uses a list with `pop(0)`).
- The packet buffer is on the stack; CSV and recording file buffers are allocated once at start.
- A test replaces global `operator new` and checks the real-time path makes 0 calls.
- One thread: `select` waits until a packet arrives or the next watchdog tick; packets are processed and sent immediately (no waiting for a period).

Measured processing time inside the brain (parse → brain → output; laptop, Windows 11, MSVC Release):

| Situation | Mean | p99 |
|---|---|---|
| Replay (back-to-back, warm cache) | 1–2 µs | 2–4 µs |
| gtest full path + CSV log | 4–8 µs | 7–14 µs |
| Live UDP (10 ms idle between packets) | 26 µs | 42 µs |
| Live UDP + recording + CSV log | 52 µs | 73 µs |

That is small compared with the 10 ms packet interval. Watch → PC Wi-Fi latency and Crazyradio latency were not measured (see status table).
The Crazyflie backend's `Connection::send` queues inside the library and may allocate; this has to be measured on hardware.

## Same values as the Python code

```mermaid
flowchart LR
    FW["pc/sender_sim.py<br/>FakeWatch.packet(t)<br/>t = 0, 0.01, 0.02 …"] --> MG["test/make_golden.py"]
    MG -- "adds jitter · loss · garbage · restart<br/>· recalibration" --> REC[("*.rec")]
    MG -- "replaces time.monotonic<br/>with the recorded time" --> RX["pc/receiver.py<br/>SwordState.update"]
    RX --> EXP[("*.expected.csv")]
    REC --> GT["test_parity.cpp<br/>SwordLogic.update"]
    EXP --> GT
```

- `make_golden.py` imports the Stage 1 code unchanged; it only swaps the `time.monotonic()` that `receiver.py` calls for the recorded receive time.
- Compared: direction and target (1e-9), gesture metric and yaw (1e-7 relative), drawn/thrusting state, loss count and events (exact), accepted/rejected packets (identical).
- The operation order matches Python and FMA contraction is disabled (`-ffp-contract=off`, MSVC `/fp:precise`).
- One deliberate difference: the C++ code rejects packets containing `nan` or `inf`. Python accepts them and its state can be corrupted (`Packet.RejectsNonFiniteOnPurpose`).
- If the Stage 1 Python code changes, regenerate with `python brain_cpp/test/make_golden.py`; CI runs `--check`. Because math libraries differ in the last digit across operating systems, `--check` compares numbers with a tolerance rather than text.

## Recording format

```
<receive time ms>;<watch packet as received>
<receive time ms>;CALIBRATE
```

Written by `sword_brain --record`, read by `sword_replay` and gtest. A recording from a real watch can be replayed any number of times without a drone.

## Command-line options

| Option | Default | Meaning |
|---|---|---|
| `--hand left\|right` | left | Hand wearing the watch |
| `--mode pitch\|velocity` | pitch | Gesture detection (same as Stage 1) |
| `--thrust X` / `--pull X` | | Threshold overrides (same as Stage 1) |
| `--attitude watch\|fused` | watch | Attitude complementary filter |
| `--attitude-tau S` | 0.3 | Complementary filter time constant |
| `--smoothing oneeuro\|lerp` | oneeuro | Jitter filter |
| `--min-cutoff HZ`, `--beta B` | 1.5, 1.5 | One-Euro parameters |
| `--fence-min`, `--fence-max` | −3,−3,0.3 / 3.5,3,2.5 | Fence (m) |
| `--keepout R` | 0.5 | Keep-out radius around the user (m) |
| `--vmax V`, `--vzmax V` | 2.0, 1.0 | Max speed (m/s) |
| `--hold-after S`, `--land-after S` | 0.25, 2.0 | Link loss → hold / land |
| `--start x,y,z` | 0.3,−0.5,0 | Drone start position |
| `sword_brain --port N` | 5005 | Watch UDP port |
| `sword_brain --backend sim\|log\|crazyflie` | sim | Command output |
| `sword_brain --log FILE`, `--record FILE` | | Command CSV, packet recording |
| `sword_brain --uri`, `--arena x,y,z,yaw` | | Crazyflie address, arena frame |
| `sword_replay --check`, `--out FILE` | | Safety check, command CSV |

## Remaining work

1. **Run `sword_brain` from a real Watch4**: record with `--record`, add real wrist recordings to the repository, and tune `--attitude fused` and One-Euro on real data.
2. **First Crazyflie flight** (inside a net): `--vmax 0.5` and a small fence; takeoff → home → follow when drawn → land on link loss. Keep `--log` and the Crazyflie's own position-estimate log to compare command and actual position.
3. **Measure latency** from the watch sensor timestamp to the drone starting to move. Watch and PC clocks differ, so measure round trip.
4. Based on real flights, decide whether to add an acceleration limit (only speed is limited now) and a yaw-rate limit.
