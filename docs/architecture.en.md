# Structure and code flow

[README](../README.en.md) · [한국어](architecture.md)

How watch sensor values become the picture on screen and the drone commands: overall structure, file connections and the code flow of each file.

## Overall structure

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

## Folder layout

```
uav_sword/
├── README.md / README.en.md
├── brain_cpp/                 Stage 2 C++ brain (watch UDP → safety fence → drone position command) → brain_cpp/README.en.md
├── docs/
│   ├── architecture.md       structure and code flow
│   ├── watch-app.md          building and installing the watch app
│   ├── usage.md              usage · tuning · troubleshooting
│   ├── protocol.md           packets and coordinate frames
│   ├── images/               screen capture used in the README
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

## Code connections

### Between files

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

### Inside `watch-app/.../MainActivity.kt`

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

### Inside `pc/receiver.py`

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

### Inside `pc/viewer.html` and `pc/sender_sim.py`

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

### Where `SwordState` values go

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

## Code flow (flowcharts)

### `watch-app/.../MainActivity.kt`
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

### `pc/receiver.py`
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
- **Gravity in velocity mode**: the watch attitude mistakes acceleration for tilt during fast thrusts. So instead of the attitude, gravity is tracked directly by rotating it with the gyro ([devlog section 5](devlog.md)).
- **Target position (`setpoint`)**: x, y, z (m) and yaw (deg). In Stage 2 [`brain_cpp/`](../brain_cpp/README.en.md) this value (or the same computation in C++) becomes the drone position command.

### `pc/viewer.html`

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

### `pc/sender_sim.py`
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
