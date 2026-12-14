# uav_sword — 以氣御劍 wrist controller

[한국어](README.md)

**以氣御劍 (Igeo-eogeom)** is a martial art from Korean/Chinese wuxia fiction: flying a sword with one's *qi*, without touching it. This project tries to build it with a drone.

This repository is **Stage 1**. A **Galaxy Watch4** reads the direction and motion of the wrist and sends them to a PC; the PC computes the **target position** for the sword (later, the drone) and shows it in 3D in a browser.
For **Stage 2**, that computation was ported to C++ as a brain that sends position commands to a real drone, in [`brain_cpp/`](brain_cpp/README.en.md).

| Feature | Status |
|---|---|
| Watch → PC real-time stream (Wi-Fi UDP, ~100 Hz) | ✅ Verified on a real Watch4 |
| Aim the sword where the hand points | ✅ Verified on a real Watch4 |
| Draw the sword with a gesture (flick the forearm down) | ✅ Verified on a real Watch4 (angular rate about +250°/s) |
| Thrust / slash / sheathe gestures | 🟡 Verified with the simulator, real-wrist tuning in progress |
| C++ brain bridging to a drone (Stage 2, [`brain_cpp/`](brain_cpp/README.en.md)) | 🟡 Verified with a simulated drone and fake watch; not with a real watch or drone |
| Real drone control (Crazyflie) | ⬜ Code only, not flown yet |

---

## Contents
1. [Overall structure](#1-overall-structure)
2. [Folder layout](#2-folder-layout)
3. [Code connections](#3-code-connections)
4. [Quick start: run without a watch](#4-quick-start-run-without-a-watch)
5. [Building and installing the watch app](#5-building-and-installing-the-watch-app)
6. [Usage](#6-usage)
7. [Code flow (flowcharts)](#7-code-flow-flowcharts)
8. [Packet format and coordinate frames](#8-packet-format-and-coordinate-frames)
9. [Tuning values](#9-tuning-values)
10. [Troubleshooting](#10-troubleshooting)
11. [Next steps](#11-next-steps)

Trial and error during development and the reasons behind decisions are in [docs/devlog.md](docs/devlog.md) (Korean).

---

## 1. Overall structure

The watch packs its sensor values into one CSV line and broadcasts it over Wi-Fi UDP. `receiver.py` on the PC receives it and computes direction, gestures and the target position. The browser viewer fetches the result every 0.033 s and draws it. The Stage 2 C++ brain (`sword_brain`) receives the same packets and issues drone position commands.

```mermaid
flowchart LR
    subgraph W["Galaxy Watch4 · watch-app (Kotlin)"]
        direction TB
        S1["Game Rotation Vector<br/>attitude quaternion (no magnetometer)"]
        S2["Gyroscope<br/>rad/s"]
        S3["Linear acceleration<br/>filtered by the device"]
        S4["Accelerometer<br/>raw, includes gravity"]
        BTN["Draw/sheathe button<br/>drawn 0 ↔ 1"]
        MA["MainActivity.send<br/>one IGEO2 CSV line"]
        WIFI["DatagramSocket<br/>bound to the Wi-Fi network"]
        S1 & S2 & S3 --> MA
        S4 -- "sent on each of these events" --> MA
        BTN --> MA
        MA --> WIFI
    end

    WIFI -- "UDP 5005<br/>255.255.255.255 broadcast<br/>~100 Hz" --> RX
    SIM["pc/sender_sim.py<br/>fake watch (FakeWatch)"] -. "test UDP<br/>same format" .-> RX

    subgraph P["PC · pc/ (Python standard library only)"]
        direction TB
        RX["udp_loop thread<br/>parse_packet"]
        ST[("SwordState<br/>guarded by a lock")]
        WEB["HTTP server thread<br/>127.0.0.1:8000"]
        CON["Main loop<br/>console line every 0.2 s · Enter = calibrate"]
        RX -- "update(pkt)" --> ST
        WEB -- "snapshot()" --> ST
        CON -- "snapshot()" --> ST
    end

    subgraph B["Browser · pc/viewer.html"]
        V["tick() every 33 ms<br/>3D view · top view · status panel"]
    end
    WEB -- "GET /state → JSON" --> V
    V -- "POST /calibrate" --> WEB

    subgraph C2["Stage 2 · brain_cpp/ (C++)"]
        BR["sword_brain<br/>same gesture logic + jitter filter<br/>+ safety fence + link-loss watchdog"]
    end
    WIFI -. "same UDP 5005<br/>(run either this or receiver.py)" .-> BR
    BR -- "position + yaw command" --> DR["Simulated drone (default)<br/>or Crazyflie (not verified)"]
```

This is the order in which one packet reaches the screen.

```mermaid
sequenceDiagram
    autonumber
    participant SEN as Watch sensors
    participant APP as MainActivity (worker thread)
    participant UDP as udp_loop thread
    participant ST as SwordState
    participant WEB as HTTP server thread
    participant VW as viewer.html
    SEN->>APP: onSensorChanged (attitude · gyro · linear accel → only stored)
    SEN->>APP: onSensorChanged (accelerometer)
    APP->>APP: send - check hasQuat, build the CSV line, seq + 1
    APP->>UDP: UDP datagram (about 120 bytes)
    UDP->>UDP: parse_packet - IGEO1 14 fields or IGEO2 17 fields
    UDP->>ST: update(pkt) - direction · gestures · target, inside the lock
    loop every 33 ms
        VW->>WEB: GET /state
        WEB->>ST: snapshot() - read inside the lock
        ST-->>WEB: dict
        WEB-->>VW: JSON (setpoint, direction, drawn, thrusting, events …)
        VW->>VW: updatePanel · drawView · drawTop
    end
    VW->>WEB: POST /calibrate (forward-calibration button)
    WEB->>ST: request_calibration() - re-capture yaw0 on the next packet
```

---

## 2. Folder layout

```
uav_sword/
├── README.md / README.en.md
├── brain_cpp/                 Stage 2 C++ brain (watch UDP → safety fence → drone position command) → brain_cpp/README.en.md
├── docs/
│   └── devlog.md              Development log (trial and error, reasons for decisions)
├── pc/                        PC side (only Python 3 needed, nothing to install)
│   ├── receiver.py            UDP receive · direction · gesture detection · web server
│   ├── viewer.html            Browser 3D viewer
│   └── sender_sim.py          Fake watch for testing without a watch (FakeWatch)
└── watch-app/                 Wear OS app (Kotlin, no external libraries)
    ├── settings.gradle.kts
    ├── build.gradle.kts
    └── app/
        ├── build.gradle.kts
        └── src/main/
            ├── AndroidManifest.xml
            └── java/com/igeo/wristsword/MainActivity.kt
```

---

## 3. Code connections

### 3-1. Between files

Solid lines are direct calls or imports; dotted lines are network links (UDP, HTTP).

```mermaid
flowchart LR
    KT["watch-app/.../MainActivity.kt<br/>sensors → CSV → UDP"]
    SIM["pc/sender_sim.py<br/>FakeWatch → UDP"]
    RX["pc/receiver.py<br/>SwordState · HTTP server"]
    VW["pc/viewer.html<br/>browser drawing"]
    DEV["docs/devlog.md<br/>why the detection method changed"]
    MG["brain_cpp/test/make_golden.py<br/>C++ test reference values"]
    BR["brain_cpp/ (C++)<br/>sword_brain · sword_replay"]

    KT -. "UDP 5005<br/>IGEO2" .-> RX
    SIM -. "UDP 5005 / --port<br/>IGEO1 · IGEO2" .-> RX
    RX -- "read at startup<br/>served on GET /" --> VW
    VW -. "GET /state (33 ms)<br/>POST /calibrate" .-> RX
    KT -. "same UDP 5005" .-> BR
    SIM -. "UDP --port" .-> BR
    MG -- "import SwordState<br/>parse_packet" --> RX
    MG -- "import FakeWatch" --> SIM
    MG -- "*.rec · *.expected.csv" --> BR
    DEV -. "explains" .- RX
```

### 3-2. Inside `watch-app/.../MainActivity.kt`

```mermaid
flowchart TD
    onCreate["onCreate<br/>keep screen on · get services"] --> buildUi["buildUi<br/>address field · stream button · draw button · status text"]
    buildUi -. "start clicked" .-> startStreaming["startStreaming<br/>HandlerThread igeo-worker<br/>save address · create socket"]
    buildUi -. "stop clicked" .-> stopStreaming["stopStreaming<br/>unregister sensors · release Wi-Fi request<br/>close socket · quit thread"]
    buildUi -. "draw button clicked" .-> drawnFlag["drawn = !drawn<br/>(@Volatile)"]
    onStop["onStop<br/>app hidden"] --> stopStreaming
    startStreaming --> requestWifi["requestWifi<br/>NetworkRequest TRANSPORT_WIFI"]
    startStreaming --> registerSensors["registerSensors<br/>4 sensors · 10 ms · worker thread"]
    requestWifi -. "callback" .-> wifiCb["NetworkCallback<br/>onAvailable: bindSocket<br/>onLost: default socket"]
    wifiCb --> sock[("socket<br/>DatagramSocket")]
    startStreaming --> sock
    registerSensors -. "callback" .-> onSensorChanged["onSensorChanged<br/>copy into quat · gyro · lin · acc arrays"]
    onSensorChanged --> send["send(tMs)<br/>String.format IGEO2<br/>rate · status display"]
    drawnFlag -. "read by the next send" .-> send
    send --> sock
    send --> setStatus["setStatus<br/>runOnUiThread"]
    wifiCb --> setStatus
```

### 3-3. Inside `pc/receiver.py`

```mermaid
flowchart TD
    main["main<br/>argparse · console encoding"] --> SS["SwordState(hand, mode)<br/>thrust_override · pull_override"]
    main -. "Thread" .-> udp_loop["udp_loop<br/>bind · recvfrom · 0.5 s timeout"]
    main -. "Thread" .-> serve["ThreadingHTTPServer.serve_forever<br/>make_handler(state)"]
    main -. "Thread (console only)" .-> stdin_loop["stdin_loop<br/>Enter or c"]
    main --> loop["0.2 s loop<br/>console line · new events"]

    udp_loop --> parse_packet["parse_packet<br/>IGEO1 14 fields · IGEO2 17 fields → dict"]
    parse_packet --> update["SwordState.update"]
    update --> quat_rotate["quat_rotate<br/>watch → world"]
    update --> rotate_z["rotate_z<br/>forward calibration"]
    update --> vec["norm · dot · lerp"]
    update --> set_drawn["_set_drawn<br/>change state · cooldown"]
    update --> event["_event<br/>last 20"]
    set_drawn --> event

    serve --> do_GET["Handler.do_GET"]
    serve --> do_POST["Handler.do_POST"]
    do_GET -- "/" --> PAGE["PAGE<br/>viewer.html text"]
    do_GET -- "/state" --> snapshot["SwordState.snapshot<br/>to JSON"]
    do_POST -- "/calibrate" --> reqcal["request_calibration<br/>calibrate_next = True"]
    stdin_loop --> reqcal
    loop --> snapshot
    reqcal -. "on the next update" .-> update
```

### 3-4. Inside `pc/viewer.html` and `pc/sender_sim.py`

```mermaid
flowchart LR
    subgraph VWF["viewer.html (script)"]
        direction TB
        tick["tick<br/>reschedules itself every 33 ms"] --> fetchState["fetch /state → S"]
        fetchState --> updatePanel["updatePanel<br/>connection · state · target · rate · events"]
        tick --> drawView["drawView<br/>grid · person · sword · shadow"]
        tick --> drawTop["drawTop<br/>top-down view"]
        drawView --> line3["line3<br/>3D segment"] --> project["project<br/>CAM perspective"]
        cal["calibrate button"] --> post["fetch POST /calibrate"]
    end
    subgraph SIMF["sender_sim.py"]
        direction TB
        smain["main<br/>every 10 ms"] --> FW["FakeWatch.packet(t)<br/>attitude · button · accel · gyro"]
        FW --> qyp["quat_from_yaw_pitch"]
        FW --> rinv["rotate_inv<br/>gravity into watch frame"]
        smain --> sendto["socket.sendto"]
    end
```

### 3-5. Where `SwordState` values go

Which values `update` changes and which field of the `snapshot()` JSON they end up in.

```mermaid
flowchart LR
    subgraph IN["values changed by update"]
        direction TB
        a1["yaw0 · calibrate_next<br/>forward calibration"]
        a2["direction<br/>calibrated fingertip direction"]
        a3["drawn · button_prev<br/>draw state"]
        a4["thrust_until · gesture_block_until<br/>thrust · cooldown"]
        a5["grav_dev · vel · last_t_ms<br/>velocity mode"]
        a6["pitch_hist<br/>pitch mode (last 0.5 s)"]
        a7["target<br/>smoothed target"]
        a8["received · lost · last_seq · rate_hz<br/>receive statistics"]
        a9["events · fwd_hist<br/>20 events · 1 s of metric"]
    end
    subgraph OUT["snapshot() JSON"]
        direction TB
        o1["connected · rate_hz · received · lost"]
        o2["drawn · thrusting"]
        o3["direction · yaw_deg · pitch_deg"]
        o4["setpoint x, y, z, yaw_deg"]
        o5["fwd_max · fwd_min · metric · metric_unit"]
        o6["events (last 6, seconds ago)"]
    end
    a8 --> o1
    a3 --> o2
    a4 --> o2
    a2 --> o3
    a7 --> o4
    a2 --> o4
    a9 --> o5
    a9 --> o6
    o4 -. "becomes the drone position command in Stage 2" .-> DRONE["brain_cpp"]
```

---

## 4. Quick start: run without a watch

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

The sword sways left and right while **thrust out (draw) → thrust → slash → pull back (sheathe)** repeats, and at 10 s and 12 s the sword is drawn and sheathed as if the watch button were pressed (16 s cycle, see [7-4](#7-4-pcsender_simpy)).

> If a real watch is streaming on the same Wi-Fi, its data mixes with the fake watch. Use another port for both, e.g. `--port 5099`.

---

## 5. Building and installing the watch app

> From the Galaxy Watch4 on, the OS is **Wear OS (Android for the wrist)**, so development uses **Android Studio**.
> Samsung *Watch Face Studio* is only for watch-face design and *Tizen Studio* is for Watch3 and earlier; neither is used here.

```mermaid
flowchart TD
    A["Install Android Studio<br/>Setup Wizard: Standard"] --> B["File → Open<br/>uav_sword\watch-app folder"]
    B --> C{"Gradle Sync succeeded?"}
    C -- "android-34 missing" --> C1["SDK Manager<br/>install Android 14 (API 34)"] --> C
    C -- "yes" --> D["Build → Make Project<br/>check BUILD SUCCESSFUL"]
    D --> E["Watch developer mode<br/>tap software version 7 times"]
    E --> F["Turn on ADB debugging · wireless debugging<br/>same Wi-Fi as the PC"]
    F --> G{"First connection?"}
    G -- "yes" --> H["adb pair IP:pairing-port<br/>enter the 6-digit code"]
    G -- "no" --> I
    H --> I["adb connect IP:connect-port<br/>(different from the pairing port)"]
    I --> J["check with adb devices"]
    J --> K["pick SM-R870 in the device list<br/>▶ Run"]
```

### 5-1. Build
1. Install [Android Studio](https://developer.android.com/studio). On first launch choose **Standard** in the Setup Wizard.
2. In **File → Open**, open the **`uav_sword\watch-app` folder**. Opening the repository root is not recognized as a project.
3. Wait for **Gradle Sync** (bottom right) to finish. The first time takes about 5–10 minutes.
   - If *Failed to find target android-34* appears, install **Android 14 (API 34)** in **Tools → SDK Manager**.
   - The *AGP Upgrade Assistant* can be closed.
4. Press **Build → Make Project** (`Ctrl+F9`) and check that the **Build Output** tab shows `BUILD SUCCESSFUL`.
   - Build Analyzer warnings about *Configuration cache* or *Windows Defender* are speed recommendations and can be ignored.

### 5-2. Watch developer mode
1. On the watch, tap **Settings → About watch → Software information → Software version** 7 times.
2. In **Settings → Developer options**, turn on **ADB debugging** and **Wireless debugging**.
3. Connect the PC and the watch to the **same Wi-Fi**. If the network blocks device-to-device traffic (company or school Wi-Fi), connect both to a phone hotspot.

### 5-3. Wireless connection (using PowerShell)
The Watch4 uses the old wireless debugging (*ADB Wi-Fi v1.0*), so Android Studio's **Pair Devices Using Wi-Fi** dialog stops at *Waiting for ... to enter pairing mode*. **Connect directly from PowerShell instead.**

**① Pair (once)**
On the watch, tap **Wireless debugging → Pair new device**. The screen shows two things.
```
Wi-Fi pairing code     ######              ← 6-digit code
IP address & port      192.168.x.x:PPPPP   ← pairing address
```
Start pairing with that address.
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" pair 192.168.x.x:PPPPP
```
At `Enter pairing code:` type **the 6-digit code, not the port number**. The code is valid only while that screen is open.

**② Connect (every time)**
Connect to the IP:port shown on the **first wireless-debugging screen**. This port is **different** from the pairing port.
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" connect 192.168.x.x:CCCCC
```
Check the connection.
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" devices
```

**③ Install**
Pick **SM-R870** (Watch4) in Android Studio's device list at the top and press **▶ Run**.
Do not pick an emulator such as the default *Medium Phone*. The app is watch-only.

> Turning wireless debugging off and on changes the connect port. Then repeat only ② with the new port.

---

## 6. Usage

### 6-1. Running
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

### 6-2. Gestures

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

### 6-3. Command-line options (`pc/receiver.py`)
| Option | Default | Description |
|---|---|---|
| `--hand left\|right` | `left` | Wrist wearing the watch |
| `--mode pitch\|velocity` | `pitch` | Gesture detection method (see [7-2](#7-2-pcreceiverpy)) |
| `--thrust N` | pitch: 120°/s, velocity: 0.8 m/s | Thrust-out (draw, thrust) threshold. Lower triggers more easily |
| `--pull N` | pitch: 120°/s, velocity: 0.8 m/s | Pull-back (sheathe) threshold |
| `--port N` | `5005` | UDP receive port (must match the watch app) |
| `--web-port N` | `8000` | Viewer port |
| `--no-web` | | Console only, no viewer |
| `--duration N` | | Exit after N seconds (for tests) |

`pc/sender_sim.py` accepts `--host`, `--port`, `--format igeo1|igeo2` (mimic the old/new watch app), `--yaw-offset` (arbitrary heading of the watch, to test calibration) and `--duration`.

### 6-4. Reading the console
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

---

## 7. Code flow (flowcharts)

### 7-1. `watch-app/.../MainActivity.kt`
The app reads sensors on the watch and sends them to the PC. Sensor callbacks and network sends all run on a worker thread (`HandlerThread "igeo-worker"`), because the main thread may not use the network.

```mermaid
flowchart TD
    A([App starts]) --> B["onCreate<br/>FLAG_KEEP_SCREEN_ON (sensors slow down when the screen is off)<br/>get SensorManager · ConnectivityManager"]
    B --> B2["buildUi<br/>address field (saved, default 255.255.255.255)<br/>start · draw (disabled) · status text"]
    B2 --> C{"Start streaming<br/>button"}

    C --> D["startStreaming (UI thread)<br/>save address · streaming = true<br/>enable draw button · lock address field"]
    D --> D2["start HandlerThread igeo-worker"]
    D2 --> D3{"on the worker thread<br/>InetAddress.getByName<br/>DatagramSocket(broadcast)"}
    D3 -- "fails" --> D4["show 'address error'<br/>→ stopStreaming"]
    D3 -- "ok" --> D5["reset seq · error count · hasQuat"]
    D5 --> E["requestWifi<br/>TRANSPORT_WIFI, also routers without internet"]
    D5 --> F["registerSensors<br/>Game Rotation Vector (else Rotation Vector)<br/>gyro · linear accel · accelerometer<br/>10 ms period, callbacks on the worker thread"]

    E --> E1{"NetworkCallback"}
    E1 -- "onAvailable" --> E2["network.bindSocket on a new socket<br/>close and replace the old one · onWifi = true<br/>(bypasses the phone's Bluetooth proxy)"]
    E1 -- "onLost" --> E3["onWifi = false<br/>replace with a default-route socket"]

    F --> G{"onSensorChanged<br/>sensor type"}
    G -- "not streaming" --> G0([ignore])
    G -- "gyro" --> H1["copy gyro[3]"]
    G -- "linear accel" --> H2["copy lin[3]"]
    G -- "rotation vector" --> H3["getQuaternionFromVector → quat[w,x,y,z]<br/>hasQuat = true"]
    G -- "accelerometer" --> H4["copy acc[3]"]
    H3 --> H5{"device without<br/>accelerometer?"}
    H5 -- "yes" --> S
    H5 -- "no" --> G
    H4 --> S["send(event time ms)"]
    H1 --> G
    H2 --> G

    S --> S1{"hasQuat and<br/>socket · address set?"}
    S1 -- "no" --> G
    S1 -- "yes" --> S2["build IGEO2 CSV (Locale.US)<br/>seq++ · t_ms · quat · gyro · lin · drawn · acc"]
    S2 --> S3{"DatagramSocket.send"}
    S3 -- "exception" --> S4["sendErrors++"]
    S3 -- "ok" --> S5
    S4 --> S5["rate every 1 s<br/>status every 0.5 s<br/>'Wi-Fi · N Hz · sent · errors'"]
    S5 --> G

    M{"Draw button"} --> N["flip drawn · change button label<br/>(carried from the next packet)"]
    O{"Stop button<br/>or onStop (app left)"} --> P["stopStreaming<br/>unregister sensors · release Wi-Fi request<br/>close socket and quit on the worker thread<br/>drawn = false · reset UI"]
```

Key points
- **A packet is sent on every accelerometer event**, so that momentary acceleration peaks are not missed. The other sensors contribute their latest values.
- When the watch is paired to a phone over Bluetooth, it communicates through the phone, and UDP does not reach a PC on the same router. So `requestWifi` brings up Wi-Fi directly and binds the socket to it.
- Nothing is sent before the first attitude (quaternion) arrives (`hasQuat`).
- `t_ms` is the sensor event time (ns since boot) in ms. Its origin differs from the PC clock.

### 7-2. `pc/receiver.py`
Three flows run at the same time: the UDP receive thread, the web server thread and the main loop that prints to the console. When run from a console there is one more thread reading Enter. All share one `SwordState` through a lock (`threading.Lock`).

```mermaid
flowchart LR
    subgraph T1["udp_loop thread (daemon)"]
        u1["socket.bind 0.0.0.0:5005<br/>SO_REUSEADDR · 0.5 s timeout"] --> u2["recvfrom(1024)"]
        u2 -- "timeout" --> u5{"stop signal?"}
        u2 -- "received" --> u3["decode ascii → parse_packet"]
        u3 -- "None" --> u5
        u3 -- "dict" --> u4["state.update(pkt)"]
        u4 --> u5
        u5 -- "no" --> u2
    end
    subgraph T2["HTTP server thread (ThreadingHTTPServer, one thread per request)"]
        h1["GET /"] --> h1b["viewer.html (text read at startup)"]
        h2["GET /state"] --> h2b["snapshot() → JSON<br/>Cache-Control: no-store"]
        h3["POST /calibrate"] --> h3b["request_calibration() → 204"]
    end
    subgraph T3["Main loop"]
        m1["sleep 0.2 s"] --> m2["snapshot() → print a line"]
        m2 --> m3["print new events (compare event id)"]
        m3 --> m4{"--duration passed<br/>or Ctrl+C?"}
        m4 -- "no" --> m1
        m4 -- "yes" --> m5["stop.set() → exit"]
    end
    subgraph T4["stdin thread (console only)"]
        s1["read a line"] --> s2{"empty or c?"} -- "yes" --> s3["request_calibration()"]
    end
    ST[("SwordState<br/>self.lock")]
    u4 --> ST
    h2b --> ST
    h3b --> ST
    m2 --> ST
    s3 --> ST
```

This is the flow of `SwordState.update()`, which runs for every incoming packet. Every step runs inside the lock.

```mermaid
flowchart TD
    A([packet arrives · now = time.monotonic]) --> B["received++ · rate_hz every 1 s"]
    B --> B2{"compare seq"}
    B2 -- "seq > previous + 1" --> B3["lost += number missing"]
    B2 -- "seq < previous" --> B4["lost = 0 (watch app restarted)"]
    B2 -- "consecutive" --> C
    B3 --> C
    B4 --> C
    C{"quaternion norm² ≥ 0.5 ?"}
    C -- "no (no attitude yet)" --> Z([stop here])
    C -- "yes" --> D["d_world = quat_rotate(q, forearm axis)<br/>left hand +X · right hand −X"]
    D --> E{"calibrate_next ?<br/>(first packet · calibrate button · Enter)"}
    E -- "yes" --> E2["yaw0 = atan2(d_world.y, d_world.x)<br/>event 'forward calibration'"]
    E -- "no" --> F
    E2 --> F["d = rotate_z(d_world, −yaw0), normalized<br/>→ forward = +X · store direction"]

    F --> G{"button value"}
    G -- "first packet" --> G1["drawn = button value (no event)"]
    G -- "changed" --> G2["_set_drawn(opposite state, 'button')<br/>cancel thrust · 0.7 s cooldown"]
    G -- "same" --> R
    G1 --> R
    G2 --> R

    R{"raw acceleration present?<br/>(IGEO2)"}
    R -- "yes" --> V1["dt = watch time difference, clamped to 0.001–0.1 s"]
    V1 --> V2["track gravity (watch frame)<br/>g ← g − dt · (ω × g)<br/>g ← lerp(g, raw, dt / (1.0 + dt))"]
    V2 --> V3["forearm accel = (raw − g) · forearm axis"]
    V3 --> V4["vel ← vel · e^(−dt/0.3) + accel · dt<br/>value = vel · threshold 0.8 m/s"]
    R -- "no (IGEO1)" --> L1["rotate linear accel into the world frame<br/>component along d · threshold 3 m/s²"]

    V4 --> MODE
    L1 --> MODE
    MODE{"--mode"}
    MODE -- "velocity" --> TH
    MODE -- "pitch" --> P1["pitch = asin(d.z) (deg)<br/>append (watch time, pitch) to pitch_hist<br/>drop entries older than 0.5 s"]
    P1 --> P2["find the oldest entry within 0.12 s<br/>if more than 0.03 s apart<br/>rate = angle difference / time difference"]
    P2 --> P3["value = −rate (down +, up −)<br/>threshold 120 °/s"]
    P3 --> TH

    TH["pick thresholds: --thrust / --pull if given<br/>append (now, value) to fwd_hist, drop older than 1 s"]
    TH --> J{"now > gesture_block_until ?"}
    J -- "no (cooldown)" --> T
    J -- "yes" --> K1{"sheathed and value > threshold"}
    K1 -- "yes" --> A1["_set_drawn(drawn, 'thrust out')<br/>0.7 s cooldown"]
    K1 -- "no" --> K2{"drawn and value > threshold"}
    K2 -- "yes" --> A2["thrust: thrust_until = now + 0.5<br/>detection block = thrust_until + 0.2"]
    K2 -- "no" --> K3{"drawn and value < −threshold"}
    K3 -- "yes" --> A3["_set_drawn(sheathed, 'pull back')<br/>0.7 s cooldown"]
    K3 -- "no" --> K4{"drawn and |gyro| > 7 rad/s"}
    K4 -- "yes" --> A4["slash · 0.4 s detection block"]
    K4 -- "no" --> T
    A1 --> T
    A2 --> T
    A3 --> T
    A4 --> T

    T{"drawn ?"}
    T -- "drawn" --> T1["reach = 3.0 m while thrusting, else 1.5 m<br/>raw = shoulder (0, 0, 1.4) + d × reach<br/>z not below 0.3 m"]
    T -- "sheathed" --> T2["raw = HOME (0.3, −0.5, 1.0)"]
    T1 --> T3["target ← target + (raw − target) × 0.25<br/>(follow 25% per packet)"]
    T2 --> T3
    T3 --> Y([done · snapshot exposes it as setpoint])
```

Key points
- **Forward calibration**: the watch rotation sensor does not use the magnetometer (less jumpy indoors), so it has no north reference. Hence "where the arm points now = forward".
- **Detection order**: draw → thrust → sheathe → slash. Once one fires, the rest are skipped.
- **Cooldown**: when the arm is flicked down, it immediately swings back, producing motion in the opposite direction. To keep that from being read as a sheathe, detection is blocked for 0.7 s after a gesture (0.7 s for a thrust as well, 0.4 s for a slash).
- **Gravity in velocity mode**: the watch attitude mistakes acceleration for tilt during fast thrusts. So instead of the attitude, gravity is tracked directly by rotating it with the gyro ([devlog section 5](docs/devlog.md)).
- **Target position (`setpoint`)**: x, y, z (m) and yaw (deg). In Stage 2 [`brain_cpp/`](brain_cpp/README.en.md) this value (or the same computation in C++) becomes the drone position command.

### 7-3. `pc/viewer.html`

```mermaid
flowchart TD
    A([page opens]) --> A1["prepare two canvases<br/>CAM: behind-right-above the user at (−2.6, −3.6, 3.2)<br/>looking at (1.2, 0, 1.0)"]
    A1 --> B["tick()"]
    B --> C{"fetch /state"}
    C -- "ok" --> D["S = JSON<br/>updatePanel"]
    D --> D1["connection pill: 'connected · N Hz · lost n' / 'not connected'"]
    D --> D2["state pill: thrust! / drawn / sheathed"]
    D --> D3["target x y z · yaw<br/>direction yaw · pitch · metric max/min"]
    D --> D4["recent gestures (newest first, seconds ago)"]
    C -- "fails" --> D5["show 'receiver off' (S keeps the last value)"]
    D1 & D2 & D3 & D4 & D5 --> E["drawView"]
    E --> E1["floor grid · stick figure (head at 1.6 m)"]
    E1 --> E2{"S present?"}
    E2 -- "no" --> F
    E2 -- "yes" --> E3["if drawn, thin line shoulder → target"]
    E3 --> E4["sword: centered on the target, tip 0.45 m along direction<br/>guard horizontal, perpendicular to direction<br/>glows red while thrusting, blue otherwise"]
    E4 --> E5["floor shadow"]
    E5 --> F["drawTop<br/>top view: 1 · 2 · 3 m circles<br/>screen up = +X (forward), left = +Y<br/>sword dot and direction bar"]
    F --> G["setTimeout 33 ms"] --> B
    H{"calibrate button"} --> I["fetch POST /calibrate"]
```

The 3D projection (`project`) rotates back by the camera yaw and pitch and divides by a focal length of `f = 620` pixels. Points closer than 0.1 m in front of the camera are not drawn.

### 7-4. `pc/sender_sim.py`
The fake watch. The waveform lives in `FakeWatch.packet(t)`, so live sending (`main`) and the Stage 2 C++ test reference generator (`brain_cpp/test/make_golden.py`) use the same waveform.

```mermaid
flowchart TD
    A([main]) --> A1["UDP socket · FakeWatch(format, yaw_offset)<br/>t0 = now"]
    A1 --> B["t = now − t0"]
    B --> B1{"--duration passed?"}
    B1 -- "yes" --> Z([exit])
    B1 -- "no" --> C["watch.packet(t)"]

    subgraph FW["FakeWatch.packet(t)"]
        direction TB
        C1["yaw = yaw_offset + 0.6 · sin(0.8 t)<br/>pitch = 0.25 · sin(0.5 t)"]
        C1 --> C2["gestures only in the first 8 s of 16<br/>pitch dips −35° at 1.0 s · 2.5 s (0.4 s)<br/>pitch rises +35° at 5.5 s"]
        C2 --> C3["q = quat_from_yaw_pitch<br/>(left-hand +X points that way)"]
        C3 --> C4["button: 1 during 10–12 s of 16"]
        C4 --> C5["arm acceleration burst<br/>start +12 m/s² 0.15 s → stop −25 m/s² 0.072 s<br/>(+ at 1.0 · 2.5 s, − at 5.5 s)"]
        C5 --> C6["gyro = 2 · (q_prev⁻¹ ⊗ q).xyz / dt<br/>+ slash at 4.0–4.15 s (9 rad/s about z)"]
        C6 --> C7{"format"}
        C7 -- "igeo2" --> C8["raw accel = rotate_inv(q, gravity 9.81) + burst<br/>IGEO2 17 fields"]
        C7 -- "igeo1" --> C9["linear accel = burst × 0.16 (small, like a Watch4)<br/>IGEO1 14 fields"]
        C8 --> C10["seq++ · return the string"]
        C9 --> C10
    end
    C --> C1
    C10 --> D["send over UDP (host:port)"]
    D --> E["sleep 10 ms"] --> B
```

One 16-second cycle:

```mermaid
gantt
    title sender_sim 16 s cycle (top: gestures, bottom: watch button)
    dateFormat x
    axisFormat %S s
    tickInterval 1second
    section Gestures
    thrust out → draw   :a1, 1000, 1400
    thrust              :a2, 2500, 2900
    slash (gyro 9 rad/s) :a3, 4000, 4150
    pull back → sheathe :a4, 5500, 5900
    no gestures (8–16 s) :done, a5, 8000, 16000
    section Button
    button 1 → draw     :b1, 10000, 12000
    button 0 → sheathe  :milestone, b2, 12000, 12000
```

---

## 8. Packet format and coordinate frames

A one-line CSV UDP packet; the default port is 5005.

```
IGEO2,seq,t_ms,qw,qx,qy,qz,gx,gy,gz,lax,lay,laz,drawn,ax,ay,az
```

| Index | Field | Unit | Description |
|---|---|---|---|
| 0 | `IGEO2` | | Header (`IGEO1` for the old app) |
| 1 | `seq` | | Sequence number (for loss counting) |
| 2 | `t_ms` | ms | Watch sensor time |
| 3–6 | `qw..qz` | | Rotation watch frame → world frame (world Z = up) |
| 7–9 | `gx..gz` | rad/s | Gyroscope (watch frame) |
| 10–12 | `lax..laz` | m/s² | Linear acceleration computed by the device. Filtered, so it comes out small |
| 13 | `drawn` | 0/1 | Watch draw button value (toggles on each press) |
| 14–16 | `ax..az` | m/s² | Raw accelerometer (includes gravity) |

The old `IGEO1` format has only the first 14 fields (up to `drawn`). The receiver accepts both and drops packets whose header or field count does not match, or that contain a non-numeric field.

```mermaid
flowchart LR
    subgraph WC["Watch frame (looking at the screen)"]
        wx["+X = 3 o'clock<br/>(fingertip on the left hand)"]
        wy["+Y = 12 o'clock"]
        wz["+Z = out of the screen"]
    end
    subgraph WD["World frame (watch rotation sensor)"]
        gz["+Z = up<br/>horizontal heading arbitrary (no magnetometer)"]
    end
    subgraph UC["User frame (after calibration, metres)"]
        ux["+X = user's forward"]
        uy["+Y = left"]
        uz["+Z = up · origin = at the user's feet"]
    end
    WC -- "quaternion q" --> WD
    WD -- "rotate_z(−yaw0)<br/>forward calibration" --> UC
```

---

## 9. Tuning values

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

---

## 10. Troubleshooting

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
| Android Studio pairing dialog does not proceed | The Watch4 is ADB Wi-Fi v1.0. Connect from PowerShell as in [5-3](#5-3-wireless-connection-using-powershell) |
| `protocol fault` from `adb pair` | The port number was entered instead of the code. Enter the 6-digit **pairing code** |
| App does not install on the phone | Expected. It is a watch-only app |

---

## 11. Next steps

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
