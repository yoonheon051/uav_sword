# uav_sword — 以氣御劍 손목 컨트롤러

[English](README.en.md)

무협지의 **이기어검(以氣御劍)**, 곧 손을 대지 않고 기(氣)로 검을 날려 부리는 무공을 드론으로 구현해 보는 프로젝트다.

이 저장소는 그 **1단계**다. **갤럭시 워치4**로 손목의 방향과 동작을 읽어 PC로 보내고, PC는 검(나중엔 드론)이 가야 할 **목표 위치**를 계산해 브라우저에 3D로 보여 준다.
**2단계**로, 이 계산을 C++로 옮겨 실제 드론에 위치 명령을 보내는 두뇌를 [`brain_cpp/`](brain_cpp/README.md)에 만들었다.

| 기능 | 상태 |
|---|---|
| 워치 → PC 실시간 전송 (Wi-Fi UDP, 약 100Hz) | ✅ 실제 워치4에서 확인 |
| 손이 가리키는 방향으로 검 조준 | ✅ 실제 워치4에서 확인 |
| 손동작으로 발검 (팔끝을 아래로 툭) | ✅ 실제 워치4에서 확인 (각속 약 +250°/s) |
| 찌르기 / 베기 / 회수 손동작 | 🟡 시뮬레이터로 확인, 실제 손목 튜닝 중 |
| 드론으로 잇는 C++ 두뇌 (2단계, [`brain_cpp/`](brain_cpp/README.md)) | 🟡 모의 드론·가짜 워치로 확인, 실제 워치·드론 미확인 |
| 실제 드론 제어 (Crazyflie) | ⬜ 코드만 있음, 비행 전 |

---

## 목차
1. [전체 구조](#1-전체-구조)
2. [폴더 구성](#2-폴더-구성)
3. [코드 연결도](#3-코드-연결도)
4. [빠른 시작: 워치 없이 돌려 보기](#4-빠른-시작-워치-없이-돌려-보기)
5. [워치 앱 빌드와 설치](#5-워치-앱-빌드와-설치)
6. [사용법](#6-사용법)
7. [코드 동작 흐름 (flowchart)](#7-코드-동작-흐름-flowchart)
8. [패킷 형식과 좌표계](#8-패킷-형식과-좌표계)
9. [튜닝 값](#9-튜닝-값)
10. [문제 해결](#10-문제-해결)
11. [다음 단계](#11-다음-단계)

개발 중 시행착오와 판단 근거는 [docs/devlog.md](docs/devlog.md)에 따로 정리했다.

---

## 1. 전체 구조

워치는 센서 값을 CSV 한 줄로 묶어 Wi-Fi UDP로 뿌리고, PC의 `receiver.py`가 그것을 받아 방향·손동작·목표 위치를 계산한다. 브라우저 뷰어는 0.033초마다 그 결과를 가져가 그린다. 2단계 C++ 두뇌(`sword_brain`)는 같은 패킷을 받아 드론 위치 명령을 낸다.

```mermaid
flowchart LR
    subgraph W["갤럭시 워치4 · watch-app (Kotlin)"]
        direction TB
        S1["Game Rotation Vector<br/>자세 쿼터니언 (지자기 없음)"]
        S2["자이로<br/>rad/s"]
        S3["선형가속도<br/>기기가 걸러 준 값"]
        S4["가속도계<br/>원본, 중력 포함"]
        BTN["발검/회수 버튼<br/>drawn 0 ↔ 1"]
        MA["MainActivity.send<br/>IGEO2 CSV 한 줄"]
        WIFI["Wi-Fi 네트워크에 묶은<br/>DatagramSocket"]
        S1 & S2 & S3 --> MA
        S4 -- "이 이벤트마다 보냄" --> MA
        BTN --> MA
        MA --> WIFI
    end

    WIFI -- "UDP 5005<br/>255.255.255.255 브로드캐스트<br/>약 100 Hz" --> RX
    SIM["pc/sender_sim.py<br/>가짜 워치 (FakeWatch)"] -. "시험용 UDP<br/>같은 형식" .-> RX

    subgraph P["PC · pc/ (Python 표준 라이브러리만)"]
        direction TB
        RX["udp_loop 스레드<br/>parse_packet"]
        ST[("SwordState<br/>잠금(lock)으로 보호")]
        WEB["HTTP 서버 스레드<br/>127.0.0.1:8000"]
        CON["메인 루프<br/>0.2 s 콘솔 출력 · Enter 보정"]
        RX -- "update(pkt)" --> ST
        WEB -- "snapshot()" --> ST
        CON -- "snapshot()" --> ST
    end

    subgraph B["브라우저 · pc/viewer.html"]
        V["tick() 33 ms 주기<br/>3D 뷰 · 위에서 본 뷰 · 상태판"]
    end
    WEB -- "GET /state → JSON" --> V
    V -- "POST /calibrate" --> WEB

    subgraph C2["2단계 · brain_cpp/ (C++)"]
        BR["sword_brain<br/>같은 판정 + 손떨림 거르기<br/>+ 안전 울타리 + 끊김 감시"]
    end
    WIFI -. "같은 UDP 5005<br/>(receiver.py 와 둘 중 하나만)" .-> BR
    BR -- "위치 + yaw 명령" --> DR["모의 드론 (기본)<br/>또는 Crazyflie (미확인)"]
```

패킷 하나가 화면까지 가는 순서는 다음과 같다.

```mermaid
sequenceDiagram
    autonumber
    participant SEN as 워치 센서
    participant APP as MainActivity (작업 스레드)
    participant UDP as udp_loop 스레드
    participant ST as SwordState
    participant WEB as HTTP 서버 스레드
    participant VW as viewer.html
    SEN->>APP: onSensorChanged (자세 · 자이로 · 선형가속도 → 값만 저장)
    SEN->>APP: onSensorChanged (가속도계)
    APP->>APP: send - hasQuat 확인, CSV 한 줄 만들기, seq 1 증가
    APP->>UDP: UDP 데이터그램 (약 120 바이트)
    UDP->>UDP: parse_packet - IGEO1 14칸 또는 IGEO2 17칸 검사
    UDP->>ST: update(pkt) - 잠금 안에서 방향 · 판정 · 목표 계산
    loop 33 ms 마다
        VW->>WEB: GET /state
        WEB->>ST: snapshot() - 잠금 안에서 읽기
        ST-->>WEB: dict
        WEB-->>VW: JSON (setpoint, direction, drawn, thrusting, events …)
        VW->>VW: updatePanel · drawView · drawTop
    end
    VW->>WEB: POST /calibrate (정면 보정 버튼)
    WEB->>ST: request_calibration() - 다음 패킷에서 yaw0 다시 잡기
```

---

## 2. 폴더 구성

```
uav_sword/
├── README.md / README.en.md
├── brain_cpp/                 2단계 C++ 두뇌 (워치 UDP → 안전 울타리 → 드론 위치 명령) → brain_cpp/README.md
├── docs/
│   └── devlog.md              개발 기록 (시행착오와 판단 근거)
├── pc/                        PC 쪽 (Python 3만 있으면 된다, 추가 설치 없음)
│   ├── receiver.py            UDP 수신 · 방향 계산 · 손동작 판정 · 웹 서버
│   ├── viewer.html            브라우저 3D 뷰어
│   └── sender_sim.py          워치 없이 시험하는 가짜 워치 (FakeWatch)
└── watch-app/                 Wear OS 앱 (Kotlin, 외부 라이브러리 없음)
    ├── settings.gradle.kts
    ├── build.gradle.kts
    └── app/
        ├── build.gradle.kts
        └── src/main/
            ├── AndroidManifest.xml
            └── java/com/igeo/wristsword/MainActivity.kt
```

---

## 3. 코드 연결도

### 3-1. 파일 사이 연결

실선은 직접 호출·import, 점선은 네트워크(UDP·HTTP)로 이어진 연결이다.

```mermaid
flowchart LR
    KT["watch-app/.../MainActivity.kt<br/>센서 → CSV → UDP"]
    SIM["pc/sender_sim.py<br/>FakeWatch → UDP"]
    RX["pc/receiver.py<br/>SwordState · HTTP 서버"]
    VW["pc/viewer.html<br/>브라우저 그림"]
    DEV["docs/devlog.md<br/>판정 방식이 바뀐 이유"]
    MG["brain_cpp/test/make_golden.py<br/>C++ 시험 기준값"]
    BR["brain_cpp/ (C++)<br/>sword_brain · sword_replay"]

    KT -. "UDP 5005<br/>IGEO2" .-> RX
    SIM -. "UDP 5005 / --port<br/>IGEO1 · IGEO2" .-> RX
    RX -- "시작할 때 읽어서<br/>GET / 로 내줌" --> VW
    VW -. "GET /state (33 ms)<br/>POST /calibrate" .-> RX
    KT -. "같은 UDP 5005" .-> BR
    SIM -. "UDP --port" .-> BR
    MG -- "import SwordState<br/>parse_packet" --> RX
    MG -- "import FakeWatch" --> SIM
    MG -- "*.rec · *.expected.csv" --> BR
    DEV -. "설명" .- RX
```

### 3-2. `watch-app/.../MainActivity.kt` 안

```mermaid
flowchart TD
    onCreate["onCreate<br/>화면 켜 두기 · 서비스 얻기"] --> buildUi["buildUi<br/>주소칸 · 전송 버튼 · 발검 버튼 · 상태 글"]
    buildUi -. "전송 시작 클릭" .-> startStreaming["startStreaming<br/>HandlerThread igeo-worker<br/>주소 저장 · 소켓 생성"]
    buildUi -. "전송 중지 클릭" .-> stopStreaming["stopStreaming<br/>센서 해제 · Wi-Fi 요청 해제<br/>소켓 닫기 · 스레드 종료"]
    buildUi -. "발검 버튼 클릭" .-> drawnFlag["drawn = !drawn<br/>(@Volatile)"]
    onStop["onStop<br/>앱이 가려짐"] --> stopStreaming
    startStreaming --> requestWifi["requestWifi<br/>NetworkRequest TRANSPORT_WIFI"]
    startStreaming --> registerSensors["registerSensors<br/>센서 4종 · 10 ms · 작업 스레드"]
    requestWifi -. "콜백" .-> wifiCb["NetworkCallback<br/>onAvailable: bindSocket<br/>onLost: 기본 소켓"]
    wifiCb --> sock[("socket<br/>DatagramSocket")]
    startStreaming --> sock
    registerSensors -. "콜백" .-> onSensorChanged["onSensorChanged<br/>quat · gyro · lin · acc 배열에 복사"]
    onSensorChanged --> send["send(tMs)<br/>String.format IGEO2<br/>Hz 계산 · 상태 표시"]
    drawnFlag -. "다음 send 에서 읽음" .-> send
    send --> sock
    send --> setStatus["setStatus<br/>runOnUiThread"]
    wifiCb --> setStatus
```

### 3-3. `pc/receiver.py` 안

```mermaid
flowchart TD
    main["main<br/>argparse · 콘솔 인코딩"] --> SS["SwordState(hand, mode)<br/>thrust_override · pull_override"]
    main -. "Thread" .-> udp_loop["udp_loop<br/>bind · recvfrom · 0.5 s 타임아웃"]
    main -. "Thread" .-> serve["ThreadingHTTPServer.serve_forever<br/>make_handler(state)"]
    main -. "Thread (콘솔일 때)" .-> stdin_loop["stdin_loop<br/>Enter 또는 c"]
    main --> loop["0.2 s 루프<br/>콘솔 한 줄 · 새 사건"]

    udp_loop --> parse_packet["parse_packet<br/>IGEO1 14칸 · IGEO2 17칸 → dict"]
    parse_packet --> update["SwordState.update"]
    update --> quat_rotate["quat_rotate<br/>워치 → 세계"]
    update --> rotate_z["rotate_z<br/>정면 보정"]
    update --> vec["norm · dot · lerp"]
    update --> set_drawn["_set_drawn<br/>상태 바꾸기 · 쿨다운"]
    update --> event["_event<br/>최근 20개"]
    set_drawn --> event

    serve --> do_GET["Handler.do_GET"]
    serve --> do_POST["Handler.do_POST"]
    do_GET -- "/" --> PAGE["PAGE<br/>viewer.html 글"]
    do_GET -- "/state" --> snapshot["SwordState.snapshot<br/>JSON 으로"]
    do_POST -- "/calibrate" --> reqcal["request_calibration<br/>calibrate_next = True"]
    stdin_loop --> reqcal
    loop --> snapshot
    reqcal -. "다음 update 에서" .-> update
```

### 3-4. `pc/viewer.html` · `pc/sender_sim.py` 안

```mermaid
flowchart LR
    subgraph VWF["viewer.html (script)"]
        direction TB
        tick["tick<br/>33 ms 마다 자신을 다시 예약"] --> fetchState["fetch /state → S"]
        fetchState --> updatePanel["updatePanel<br/>연결 · 상태 · 목표 · 각속 · 사건"]
        tick --> drawView["drawView<br/>격자 · 사람 · 검 · 그림자"]
        tick --> drawTop["drawTop<br/>위에서 본 모습"]
        drawView --> line3["line3<br/>3D 선분"] --> project["project<br/>CAM 원근 투영"]
        cal["정면 보정 버튼"] --> post["fetch POST /calibrate"]
    end
    subgraph SIMF["sender_sim.py"]
        direction TB
        smain["main<br/>10 ms 마다"] --> FW["FakeWatch.packet(t)<br/>자세 · 버튼 · 가속 · 자이로"]
        FW --> qyp["quat_from_yaw_pitch"]
        FW --> rinv["rotate_inv<br/>중력을 워치 좌표로"]
        smain --> sendto["socket.sendto"]
    end
```

### 3-5. `SwordState` 의 값이 나가는 곳

`update`가 바꾸는 값이 `snapshot()` JSON의 어느 칸으로 나가는지 그렸다.

```mermaid
flowchart LR
    subgraph IN["update 가 바꾸는 값"]
        direction TB
        a1["yaw0 · calibrate_next<br/>정면 보정"]
        a2["direction<br/>보정된 손끝 방향"]
        a3["drawn · button_prev<br/>발검 상태"]
        a4["thrust_until · gesture_block_until<br/>찌르기 · 쿨다운"]
        a5["grav_dev · vel · last_t_ms<br/>velocity 방식"]
        a6["pitch_hist<br/>pitch 방식 (최근 0.5 s)"]
        a7["target<br/>부드럽게 따라간 목표"]
        a8["received · lost · last_seq · rate_hz<br/>수신 통계"]
        a9["events · fwd_hist<br/>사건 20개 · 판정 값 1 s"]
    end
    subgraph OUT["snapshot() JSON"]
        direction TB
        o1["connected · rate_hz · received · lost"]
        o2["drawn · thrusting"]
        o3["direction · yaw_deg · pitch_deg"]
        o4["setpoint x, y, z, yaw_deg"]
        o5["fwd_max · fwd_min · metric · metric_unit"]
        o6["events (최근 6개, 몇 초 전)"]
    end
    a8 --> o1
    a3 --> o2
    a4 --> o2
    a2 --> o3
    a7 --> o4
    a2 --> o4
    a9 --> o5
    a9 --> o6
    o4 -. "2단계에서 드론 위치 명령이 된다" .-> DRONE["brain_cpp"]
```

---

## 4. 빠른 시작: 워치 없이 돌려 보기

저장소 최상위 폴더에서 수신기를 켠다.
```powershell
python pc\receiver.py
```
다른 PowerShell 창에서 가짜 워치를 켠다.
```powershell
python pc\sender_sim.py
```
브라우저로 **http://127.0.0.1:8000** 을 연다.

> `localhost`로는 안 열리는 PC가 있다. 늘 `127.0.0.1`을 쓴다.

검이 좌우로 흔들리면서 **내지르기(발검) → 찌르기 → 베기 → 당기기(회수)**가 되풀이되고, 10초와 12초에는 워치 버튼을 누른 것처럼 발검과 회수가 일어난다(16초 주기, [7-4](#7-4-pcsender_simpy) 참고).

> 실제 워치가 같은 Wi-Fi에서 전송 중이면 가짜 워치와 데이터가 섞인다. 그럴 때는 둘 다 `--port 5099`처럼 다른 포트를 쓴다.

---

## 5. 워치 앱 빌드와 설치

> 갤럭시 워치4부터는 OS가 **Wear OS(손목용 안드로이드)**라서 **Android Studio**로 개발한다.
> 삼성 *Watch Face Studio*는 워치페이스 디자인 전용이고, *Tizen Studio*는 워치3 이하용이라 이 프로젝트에는 쓰지 않는다.

```mermaid
flowchart TD
    A["Android Studio 설치<br/>Setup Wizard: Standard"] --> B["File → Open<br/>uav_sword\watch-app 폴더"]
    B --> C{"Gradle Sync 성공?"}
    C -- "android-34 없음" --> C1["SDK Manager<br/>Android 14 (API 34) 설치"] --> C
    C -- "예" --> D["Build → Make Project<br/>BUILD SUCCESSFUL 확인"]
    D --> E["워치 개발자 모드<br/>소프트웨어 버전 7번 탭"]
    E --> F["ADB 디버깅 · 무선 디버깅 켜기<br/>PC와 같은 Wi-Fi"]
    F --> G{"처음 연결?"}
    G -- "예" --> H["adb pair IP:페어링포트<br/>6자리 코드 입력"]
    G -- "아니오" --> I
    H --> I["adb connect IP:연결포트<br/>(페어링 포트와 다름)"]
    I --> J["adb devices 로 확인"]
    J --> K["기기 목록에서 SM-R870 선택<br/>▶ Run"]
```

### 5-1. 빌드
1. [Android Studio](https://developer.android.com/studio)를 설치한다. 처음 실행할 때 Setup Wizard에서 **Standard**를 고른다.
2. **File → Open**에서 반드시 **`uav_sword\watch-app` 폴더**를 연다. 저장소 최상위 폴더를 열면 프로젝트로 인식되지 않는다.
3. 오른쪽 아래 **Gradle Sync**가 끝날 때까지 기다린다. 처음에는 5~10분쯤 걸린다.
   - *Failed to find target android-34*가 뜨면 **Tools → SDK Manager**에서 **Android 14 (API 34)**를 설치한다.
   - *AGP Upgrade Assistant*는 닫아도 된다.
4. **Build → Make Project** (`Ctrl+F9`)를 누르고, **Build Output** 탭에 `BUILD SUCCESSFUL`이 뜨는지 확인한다.
   - Build Analyzer의 *Configuration cache*, *Windows Defender* 경고는 속도 관련 권장 사항이라 무시해도 된다.

### 5-2. 워치 개발자 모드
1. 워치에서 **설정 → 워치 정보 → 소프트웨어 정보 → 소프트웨어 버전**을 7번 탭한다.
2. **설정 → 개발자 옵션**에서 **ADB 디버깅**과 **무선 디버깅**을 켠다.
3. PC와 워치를 **같은 Wi-Fi**에 연결한다. 회사나 학교 Wi-Fi처럼 기기끼리 통신이 막혀 있으면 폰 핫스팟에 둘 다 연결한다.

### 5-3. 무선 연결 (PowerShell 사용)
워치4는 구버전 무선 디버깅(*ADB Wi-Fi v1.0*)이라 Android Studio의 **Pair Devices Using Wi-Fi** 창이 *Waiting for ... to enter pairing mode*에서 멈춘다. 그래서 **PowerShell에서 직접 연결한다.**

**① 페어링 (처음 한 번만)**
워치에서 **무선 디버깅 → 새 기기 페어링**을 누르면 화면에 두 가지가 나온다.
```
Wi-Fi 페어링 코드     ######              ← 6자리 코드
IP 주소 및 포트       192.168.x.x:PPPPP   ← 페어링용 주소
```
그 주소로 페어링을 시작한다.
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" pair 192.168.x.x:PPPPP
```
`Enter pairing code:`에는 **포트 번호가 아니라 6자리 코드**를 넣는다. 이 화면이 열려 있는 동안에만 코드가 유효하다.

**② 연결 (매번)**
워치의 **무선 디버깅 첫 화면**에 나온 IP:포트로 연결한다. 이 포트는 페어링 포트와 **다르다.**
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" connect 192.168.x.x:CCCCC
```
연결됐는지 확인한다.
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" devices
```

**③ 설치**
Android Studio 위쪽 기기 목록에서 **SM-R870**(워치4)을 고르고 **▶ Run**을 누른다.
기본으로 선택된 *Medium Phone* 같은 에뮬레이터를 고르면 안 된다. 이 앱은 워치 전용이다.

> 무선 디버깅을 껐다 켜면 연결 포트가 바뀐다. 그때는 ②만 새 포트로 다시 하면 된다.

---

## 6. 사용법

### 6-1. 실행
1. PC에서 수신기를 켠다. 워치를 오른손에 찼다면 `--hand right`를 붙인다.
   ```powershell
   python pc\receiver.py
   ```
   처음 실행할 때 Windows 방화벽 창이 뜨면 **개인 네트워크 허용**을 누른다.
2. 브라우저로 **http://127.0.0.1:8000** 을 연다.
3. 워치에서 **이기어검 밴드** 앱을 열고 **전송 시작**을 누른다.
   - 워치 상태가 `Wi-Fi · 약 100 Hz`로 바뀌고, 뷰어 위쪽이 `연결 · 약 100 Hz`로 바뀌면 정상이다.
   - 주소칸 기본값 `255.255.255.255`는 같은 Wi-Fi 전체에 보낸다는 뜻이다. 공유기가 막으면 PC의 IP(`ipconfig`로 확인)를 넣는다.
4. 팔을 몸 정면으로 쭉 뻗은 채 뷰어의 **정면 보정**을 누른다. 콘솔에서 Enter를 눌러도 된다. (첫 패킷이 올 때도 한 번 저절로 보정한다.)

### 6-2. 손동작

| 지금 상태 | 동작 | 결과 |
|---|---|---|
| 회수 | 팔끝을 아래로 **툭** 내리며 내지르기 | **발검**: 검이 손이 가리키는 곳 1.5m 앞으로 날아간다 |
| 발검 | 다시 아래로 **툭** | **찌르기**: 검이 3m까지 뻗었다가 0.5초 뒤 돌아온다 |
| 발검 | 팔끝을 위로 **홱** 들며 당기기 | **회수**: 검이 허리 오른쪽 옆으로 돌아온다 |
| 발검 | 손목을 빠르게 **휘두르기** | **베기** |
| 언제나 | 워치 **발검/회수 버튼** | 누를 때마다 발검과 회수가 **서로 바뀐다** |

```mermaid
flowchart LR
    START(["첫 패킷"]) -- "버튼 값 0" --> SH["회수<br/>검은 HOME<br/>(허리 오른쪽 옆)"]
    START -- "버튼 값 1" --> DR["발검<br/>검은 손끝 방향 1.5 m"]
    SH -- "내지르기: 값 > 기준<br/>또는 버튼<br/>→ 0.7 s 판정 막음" --> DR
    DR -- "당기기: 값 < −기준<br/>또는 버튼<br/>→ 0.7 s 판정 막음" --> SH
    DR -- "내지르기: 값 > 기준" --> TH["찌르기<br/>검은 3 m 까지"]
    TH -- "0.5 s 지남<br/>(0.2 s 더 판정 막음)" --> DR
    TH -- "버튼" --> SH
    DR -- "베기: 자이로 > 7 rad/s<br/>→ 0.4 s 판정 막음" --> SL["베기<br/>(사건만 남기고 발검 유지)"]
    SL --> DR
```

- 판정은 팔 각도가 **빠르게** 바뀌는 것만 본다. 검을 겨누려고 팔을 천천히 움직이는 것은 무시한다.
- 손동작으로 상태가 바뀐 뒤에는 워치 버튼 글자와 실제 상태가 다를 수 있다. 실제 상태는 뷰어 위쪽에 나온다. 버튼은 언제나 '지금과 반대 상태'로 바꾼다.

### 6-3. 명령행 옵션 (`pc/receiver.py`)
| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--hand left\|right` | `left` | 워치를 찬 손 |
| `--mode pitch\|velocity` | `pitch` | 손동작 판정 방식 ([7-2](#7-2-pcreceiverpy) 참고) |
| `--thrust N` | pitch: 120°/s, velocity: 0.8 m/s | 내지르기(발검·찌르기) 기준. 낮을수록 잘 걸린다 |
| `--pull N` | pitch: 120°/s, velocity: 0.8 m/s | 당기기(회수) 기준 |
| `--port N` | `5005` | UDP 수신 포트 (워치 앱과 같아야 한다) |
| `--web-port N` | `8000` | 뷰어 주소 포트 |
| `--no-web` | | 뷰어 없이 콘솔만 |
| `--duration N` | | N초 뒤 저절로 끝낸다 (시험용) |

`pc/sender_sim.py`는 `--host`, `--port`, `--format igeo1|igeo2`(옛/새 워치 앱 흉내), `--yaw-offset`(워치의 임의 기준 방향, 보정 시험용), `--duration`을 받는다.

### 6-4. 화면 읽는 법
콘솔에는 0.2초마다 한 줄씩 나온다.
```
[연결  98.0Hz 손실 0] 발검  방향 yaw  12.3° pitch  5.1°  목표 ( 1.45,  0.31,  1.53)  각속 +250.00/-30.00 °/s (기준 +120.00/-120.00, pitch, 원본)
```
- `손실`: 중간에 빠진 패킷 수
- `방향`: 손이 가리키는 방향. yaw는 좌우(+는 왼쪽), pitch는 위아래(+는 위)
- `목표`: 검(드론)이 가야 할 위치 (m). x는 앞, y는 왼쪽, z는 위
- `각속 +a/-b`: 최근 1초 동안 팔 각도 변화 속도의 최대(내리는 쪽)와 최소(올리는 쪽). **감도를 맞출 때 이 숫자를 본다.**
- 끝의 `원본` / `옛 앱`: 원본 가속도가 든 IGEO2 패킷인지, 옛 IGEO1 패킷인지

---

## 7. 코드 동작 흐름 (flowchart)

### 7-1. `watch-app/.../MainActivity.kt`
워치에서 센서 값을 읽어 PC로 보내는 앱이다. 센서 콜백과 네트워크 전송은 모두 작업 스레드(`HandlerThread "igeo-worker"`)에서 처리한다. 메인 스레드에서는 네트워크를 쓸 수 없기 때문이다.

```mermaid
flowchart TD
    A([앱 실행]) --> B["onCreate<br/>FLAG_KEEP_SCREEN_ON (화면이 꺼지면 센서가 느려진다)<br/>SensorManager · ConnectivityManager 얻기"]
    B --> B2["buildUi<br/>주소칸 (저장된 값, 기본 255.255.255.255)<br/>전송 시작 · 발검(비활성) · 상태 글"]
    B2 --> C{"전송 시작<br/>버튼"}

    C --> D["startStreaming (UI 스레드)<br/>주소 저장 · streaming = true<br/>발검 버튼 켜기 · 주소칸 잠그기"]
    D --> D2["HandlerThread igeo-worker 시작"]
    D2 --> D3{"작업 스레드에서<br/>InetAddress.getByName<br/>DatagramSocket(broadcast)"}
    D3 -- "실패" --> D4["'주소 오류' 표시<br/>→ stopStreaming"]
    D3 -- "성공" --> D5["seq · 오류 수 · hasQuat 초기화"]
    D5 --> E["requestWifi<br/>TRANSPORT_WIFI, 인터넷 없는 공유기도 허용"]
    D5 --> F["registerSensors<br/>Game Rotation Vector (없으면 Rotation Vector)<br/>자이로 · 선형가속도 · 가속도계<br/>10 ms 주기, 작업 스레드로 콜백"]

    E --> E1{"NetworkCallback"}
    E1 -- "onAvailable" --> E2["새 소켓을 network.bindSocket<br/>옛 소켓 닫고 교체 · onWifi = true<br/>(폰 블루투스 프록시를 우회)"]
    E1 -- "onLost" --> E3["onWifi = false<br/>기본 경로 소켓으로 교체"]

    F --> G{"onSensorChanged<br/>센서 종류"}
    G -- "streaming 아님" --> G0([무시])
    G -- "자이로" --> H1["gyro[3] 복사"]
    G -- "선형가속도" --> H2["lin[3] 복사"]
    G -- "회전 벡터" --> H3["getQuaternionFromVector → quat[w,x,y,z]<br/>hasQuat = true"]
    G -- "가속도계" --> H4["acc[3] 복사"]
    H3 --> H5{"가속도계가<br/>없는 기기?"}
    H5 -- "예" --> S
    H5 -- "아니오" --> G
    H4 --> S["send(이벤트 시각 ms)"]
    H1 --> G
    H2 --> G

    S --> S1{"hasQuat 이고<br/>소켓 · 주소 있음?"}
    S1 -- "아니오" --> G
    S1 -- "예" --> S2["IGEO2 CSV 만들기 (Locale.US)<br/>seq++ · t_ms · quat · gyro · lin · drawn · acc"]
    S2 --> S3{"DatagramSocket.send"}
    S3 -- "예외" --> S4["sendErrors++"]
    S3 -- "성공" --> S5
    S4 --> S5["1 s 마다 Hz 계산<br/>0.5 s 마다 상태 표시<br/>'Wi-Fi · N Hz · 보냄 · 오류'"]
    S5 --> G

    M{"발검 버튼"} --> N["drawn 뒤집기 · 버튼 글자 바꾸기<br/>(다음 패킷부터 실림)"]
    O{"전송 중지 버튼<br/>또는 onStop (앱 나감)"} --> P["stopStreaming<br/>센서 해제 · Wi-Fi 요청 해제<br/>작업 스레드에서 소켓 닫고 스레드 종료<br/>drawn = false · UI 원래대로"]
```

핵심
- **패킷은 가속도계 이벤트마다** 보낸다. 가속도 순간 최대치를 놓치지 않기 위해서다. 다른 센서 값은 마지막 값을 같이 싣는다.
- 워치는 폰과 블루투스로 연결돼 있으면 폰을 거쳐 통신해서, 같은 공유기의 PC로 UDP가 가지 않는다. 그래서 `requestWifi`로 Wi-Fi를 직접 켜고 소켓을 거기에 묶는다.
- 첫 자세 값(쿼터니언)이 오기 전에는 보내지 않는다(`hasQuat`).
- 시각 `t_ms`는 센서 이벤트 시각(부팅 뒤 ns)을 ms로 바꾼 값이다. PC 시각과는 원점이 다르다.

### 7-2. `pc/receiver.py`
세 흐름이 동시에 돈다. UDP 수신 스레드, 웹 서버 스레드, 콘솔 출력을 맡는 메인 루프다. 콘솔에서 실행했다면 Enter를 읽는 스레드가 하나 더 있다. 모두 `SwordState` 하나를 잠금(`threading.Lock`)으로 공유한다.

```mermaid
flowchart LR
    subgraph T1["udp_loop 스레드 (daemon)"]
        u1["socket.bind 0.0.0.0:5005<br/>SO_REUSEADDR · 0.5 s 타임아웃"] --> u2["recvfrom(1024)"]
        u2 -- "타임아웃" --> u5{"stop 신호?"}
        u2 -- "받음" --> u3["ascii 해석 → parse_packet"]
        u3 -- "None" --> u5
        u3 -- "dict" --> u4["state.update(pkt)"]
        u4 --> u5
        u5 -- "아니오" --> u2
    end
    subgraph T2["HTTP 서버 스레드 (ThreadingHTTPServer, 요청마다 스레드)"]
        h1["GET /"] --> h1b["viewer.html (시작할 때 읽어 둔 글)"]
        h2["GET /state"] --> h2b["snapshot() → JSON<br/>Cache-Control: no-store"]
        h3["POST /calibrate"] --> h3b["request_calibration() → 204"]
    end
    subgraph T3["메인 루프"]
        m1["0.2 s 잠"] --> m2["snapshot() → 한 줄 출력"]
        m2 --> m3["새 사건 출력 (event id 비교)"]
        m3 --> m4{"--duration 지남<br/>또는 Ctrl+C?"}
        m4 -- "아니오" --> m1
        m4 -- "예" --> m5["stop.set() → 끝"]
    end
    subgraph T4["stdin 스레드 (콘솔일 때만)"]
        s1["줄 읽기"] --> s2{"빈 줄 또는 c?"} -- "예" --> s3["request_calibration()"]
    end
    ST[("SwordState<br/>self.lock")]
    u4 --> ST
    h2b --> ST
    h3b --> ST
    m2 --> ST
    s3 --> ST
```

패킷 하나가 들어올 때마다 실행되는 `SwordState.update()`의 흐름이다. 모든 단계가 잠금 안에서 돈다.

```mermaid
flowchart TD
    A([패킷 도착 · now = time.monotonic]) --> B["received++ · 1 s 마다 rate_hz 계산"]
    B --> B2{"seq 비교"}
    B2 -- "seq > 직전 + 1" --> B3["lost += 빠진 개수"]
    B2 -- "seq < 직전" --> B4["lost = 0 (워치 앱 재시작)"]
    B2 -- "연속" --> C
    B3 --> C
    B4 --> C
    C{"쿼터니언 크기² ≥ 0.5 ?"}
    C -- "아니오 (자세 값 없음)" --> Z([여기서 끝])
    C -- "예" --> D["d_world = quat_rotate(q, 팔뚝 축)<br/>왼손 +X · 오른손 −X"]
    D --> E{"calibrate_next ?<br/>(처음 패킷 · 보정 버튼 · Enter)"}
    E -- "예" --> E2["yaw0 = atan2(d_world.y, d_world.x)<br/>사건 '정면 보정'"]
    E -- "아니오" --> F
    E2 --> F["d = rotate_z(d_world, −yaw0) 를 단위 벡터로<br/>→ 정면 = +X · direction 저장"]

    F --> G{"버튼 값"}
    G -- "첫 패킷" --> G1["drawn = 버튼 값 (사건 없음)"]
    G -- "직전과 다름" --> G2["_set_drawn(반대 상태, '버튼')<br/>thrust 취소 · 0.7 s 쿨다운"]
    G -- "같음" --> R
    G1 --> R
    G2 --> R

    R{"원본 가속도 있음?<br/>(IGEO2)"}
    R -- "예" --> V1["dt = 워치 시각 차, 0.001~0.1 s 로 자름"]
    V1 --> V2["중력(워치 좌표) 추적<br/>g ← g − dt · (ω × g)<br/>g ← lerp(g, 원본, dt / (1.0 + dt))"]
    V2 --> V3["팔뚝 축 가속 = (원본 − g) · 팔뚝 축"]
    V3 --> V4["vel ← vel · e^(−dt/0.3) + 가속 · dt<br/>값 = vel · 기준 0.8 m/s"]
    R -- "아니오 (IGEO1)" --> L1["선형가속도를 세계 좌표로 돌려<br/>d 방향 성분 · 기준 3 m/s²"]

    V4 --> MODE
    L1 --> MODE
    MODE{"--mode"}
    MODE -- "velocity" --> TH
    MODE -- "pitch" --> P1["pitch = asin(d.z) (도)<br/>pitch_hist 에 (워치 시각, pitch) 추가<br/>0.5 s 넘은 것 버림"]
    P1 --> P2["0.12 s 안쪽에서 가장 오래된 기록 찾기<br/>0.03 s 넘게 떨어졌으면<br/>rate = 각도 차 / 시간 차"]
    P2 --> P3["값 = −rate (내림 +, 올림 −)<br/>기준 120 °/s"]
    P3 --> TH

    TH["기준 정하기: --thrust / --pull 이 있으면 그것<br/>fwd_hist 에 (now, 값) 추가, 1 s 넘은 것 버림"]
    TH --> J{"now > gesture_block_until ?"}
    J -- "아니오 (쿨다운 중)" --> T
    J -- "예" --> K1{"회수 이고 값 > 기준"}
    K1 -- "예" --> A1["_set_drawn(발검, '내지르기')<br/>0.7 s 쿨다운"]
    K1 -- "아니오" --> K2{"발검 이고 값 > 기준"}
    K2 -- "예" --> A2["찌르기: thrust_until = now + 0.5<br/>판정 막기 = thrust_until + 0.2"]
    K2 -- "아니오" --> K3{"발검 이고 값 < −기준"}
    K3 -- "예" --> A3["_set_drawn(회수, '당기기')<br/>0.7 s 쿨다운"]
    K3 -- "아니오" --> K4{"발검 이고 |자이로| > 7 rad/s"}
    K4 -- "예" --> A4["베기 · 0.4 s 판정 막기"]
    K4 -- "아니오" --> T
    A1 --> T
    A2 --> T
    A3 --> T
    A4 --> T

    T{"drawn ?"}
    T -- "발검" --> T1["거리 = 찌르기 중이면 3.0 m, 아니면 1.5 m<br/>raw = 어깨(0, 0, 1.4) + d × 거리<br/>z 는 0.3 m 아래로 못 감"]
    T -- "회수" --> T2["raw = HOME (0.3, −0.5, 1.0)"]
    T1 --> T3["target ← target + (raw − target) × 0.25<br/>(패킷마다 25% 따라가기)"]
    T2 --> T3
    T3 --> Y([끝 · snapshot 이 setpoint 로 내보냄])
```

핵심
- **정면 보정**: 워치의 회전 센서는 지자기를 쓰지 않아서(실내에서 덜 튄다) 북쪽 기준이 없다. 그래서 "지금 팔이 가리키는 방향 = 정면"으로 맞춘다.
- **판정 순서**: 발검 → 찌르기 → 회수 → 베기 순으로 보고, 하나가 걸리면 나머지는 보지 않는다.
- **쿨다운**: 팔을 내리꽂으면 곧바로 원래 각도로 돌아오면서 반대 방향 움직임이 생긴다. 이것을 회수로 착각하지 않도록, 동작 하나를 잡으면 0.7초(찌르기는 0.7초, 베기는 0.4초) 동안 다음 판정을 막는다.
- **velocity 방식의 중력**: 워치 자세 값은 빠르게 내지를 때 가속을 기울어짐으로 착각한다. 그래서 자세 값 대신 자이로로 중력 방향을 직접 돌려 가며 추적한다 ([devlog 5장](docs/devlog.md)).
- **목표 위치(`setpoint`)**: x, y, z(m)와 yaw(도)다. 2단계 [`brain_cpp/`](brain_cpp/README.md)에서는 이 값(또는 같은 계산의 C++ 판)이 드론 위치 명령이 된다.

### 7-3. `pc/viewer.html`

```mermaid
flowchart TD
    A([페이지 열림]) --> A1["캔버스 2개 준비<br/>CAM: 사용자 오른쪽 뒤 위 (−2.6, −3.6, 3.2) 에서<br/>(1.2, 0, 1.0) 을 바라봄"]
    A1 --> B["tick()"]
    B --> C{"fetch /state"}
    C -- "성공" --> D["S = JSON<br/>updatePanel"]
    D --> D1["연결 알약: '연결 · N Hz · 손실 n' / '연결 안 됨'"]
    D --> D2["상태 알약: 찌르기! / 발검 / 회수"]
    D --> D3["목표점 x y z · yaw<br/>방향 yaw · pitch · 판정 값 최대/최소"]
    D --> D4["최근 동작 목록 (새 것이 위, 몇 초 전)"]
    C -- "실패" --> D5["'수신기 꺼짐' 표시 (S 는 직전 값)"]
    D1 & D2 & D3 & D4 & D5 --> E["drawView"]
    E --> E1["바닥 격자 · 막대 사람 (머리 1.6 m)"]
    E1 --> E2{"S 있음?"}
    E2 -- "아니오" --> F
    E2 -- "예" --> E3["발검이면 어깨 → 목표 가는 선"]
    E3 --> E4["검: 목표점 중심, 칼끝은 direction 방향 0.45 m<br/>코등이는 수평으로 direction 에 수직<br/>찌르기면 붉게, 아니면 푸르게 빛남"]
    E4 --> E5["바닥 그림자"]
    E5 --> F["drawTop<br/>위에서 본 모습: 1 · 2 · 3 m 원<br/>화면 위 = +X(정면), 왼쪽 = +Y<br/>검 점과 방향 막대"]
    F --> G["setTimeout 33 ms"] --> B
    H{"정면 보정 버튼"} --> I["fetch POST /calibrate"]
```

3D 투영(`project`)은 카메라 기준으로 yaw, pitch만큼 되돌려 돌린 뒤 `f = 620` 픽셀 초점거리로 나눈다. 카메라 앞 0.1 m보다 가까운 점은 그리지 않는다.

### 7-4. `pc/sender_sim.py`
가짜 워치다. 파형은 `FakeWatch.packet(t)`에 모여 있어서, 실시간 송신(`main`)과 2단계 C++ 시험 기준값 생성(`brain_cpp/test/make_golden.py`)이 같은 파형을 쓴다.

```mermaid
flowchart TD
    A([main]) --> A1["UDP 소켓 · FakeWatch(format, yaw_offset)<br/>t0 = 지금"]
    A1 --> B["t = 지금 − t0"]
    B --> B1{"--duration 지남?"}
    B1 -- "예" --> Z([끝])
    B1 -- "아니오" --> C["watch.packet(t)"]

    subgraph FW["FakeWatch.packet(t)"]
        direction TB
        C1["yaw = yaw_offset + 0.6 · sin(0.8 t)<br/>pitch = 0.25 · sin(0.5 t)"]
        C1 --> C2["16 s 중 앞 8 s 에만 손동작<br/>1.0 s · 2.5 s 에 pitch −35° 꺾임 (0.4 s)<br/>5.5 s 에 pitch +35° 꺾임"]
        C2 --> C3["q = quat_from_yaw_pitch<br/>(왼손 +X 가 그 방향을 가리킴)"]
        C3 --> C4["버튼: 16 s 중 10~12 s 에 1"]
        C4 --> C5["팔 가속 burst<br/>출발 +12 m/s² 0.15 s → 멈춤 −25 m/s² 0.072 s<br/>(1.0 · 2.5 s 는 + 방향, 5.5 s 는 − 방향)"]
        C5 --> C6["자이로 = 2 · (q_prev⁻¹ ⊗ q).xyz / dt<br/>+ 4.0~4.15 s 베기 (z 축 9 rad/s)"]
        C6 --> C7{"format"}
        C7 -- "igeo2" --> C8["원본 가속 = rotate_inv(q, 중력 9.81) + burst<br/>IGEO2 17칸"]
        C7 -- "igeo1" --> C9["선형가속 = burst × 0.16 (워치4처럼 작게)<br/>IGEO1 14칸"]
        C8 --> C10["seq++ · 문자열 반환"]
        C9 --> C10
    end
    C --> C1
    C10 --> D["UDP 전송 (host:port)"]
    D --> E["10 ms 잠"] --> B
```

16초 한 바퀴의 시나리오다.

```mermaid
gantt
    title sender_sim 16초 주기 (위: 손동작, 아래: 워치 버튼)
    dateFormat x
    axisFormat %S초
    tickInterval 1second
    section 손동작
    내지르기 → 발검   :a1, 1000, 1400
    찌르기            :a2, 2500, 2900
    베기 (자이로 9 rad/s) :a3, 4000, 4150
    당기기 → 회수     :a4, 5500, 5900
    손동작 없음 (8~16초) :done, a5, 8000, 16000
    section 버튼
    버튼 1 → 발검     :b1, 10000, 12000
    버튼 0 → 회수     :milestone, b2, 12000, 12000
```

---

## 8. 패킷 형식과 좌표계

CSV 한 줄짜리 UDP 패킷이고, 기본 포트는 5005다.

```
IGEO2,seq,t_ms,qw,qx,qy,qz,gx,gy,gz,lax,lay,laz,drawn,ax,ay,az
```

| 칸 | 필드 | 단위 | 설명 |
|---|---|---|---|
| 0 | `IGEO2` | | 머리말 (옛 앱은 `IGEO1`) |
| 1 | `seq` | | 일련번호 (손실 확인용) |
| 2 | `t_ms` | ms | 워치 센서 시각 |
| 3~6 | `qw..qz` | | 워치 좌표 → 세계 좌표 회전 (세계 Z = 위) |
| 7~9 | `gx..gz` | rad/s | 자이로 (워치 좌표) |
| 10~12 | `lax..laz` | m/s² | 기기가 계산한 선형가속도. 걸러진 값이라 작게 나온다 |
| 13 | `drawn` | 0/1 | 워치 발검 버튼 값 (누를 때마다 바뀐다) |
| 14~16 | `ax..az` | m/s² | 원본 가속도계 값 (중력 포함) |

옛 형식 `IGEO1`은 앞의 14칸(`drawn`까지)만 있다. 수신기는 두 형식을 모두 받고, 머리말과 칸 수가 맞지 않거나 숫자가 아닌 칸이 있으면 버린다.

```mermaid
flowchart LR
    subgraph WC["워치 좌표 (화면을 정면으로 볼 때)"]
        wx["+X = 3시 방향<br/>(왼손이면 손끝)"]
        wy["+Y = 12시 방향"]
        wz["+Z = 화면 밖"]
    end
    subgraph WD["세계 좌표 (워치 회전 센서)"]
        gz["+Z = 위<br/>수평 방향은 임의 (지자기 없음)"]
    end
    subgraph UC["사용자 좌표 (보정 뒤, 단위 m)"]
        ux["+X = 사용자 정면"]
        uy["+Y = 왼쪽"]
        uz["+Z = 위 · 원점 = 발밑"]
    end
    WC -- "쿼터니언 q" --> WD
    WD -- "rotate_z(−yaw0)<br/>정면 보정" --> UC
```

---

## 9. 튜닝 값

`pc/receiver.py`의 `SwordState` 맨 위에 있다.

| 값 | 기본 | 의미 |
|---|---|---|
| `PITCH_FLICK` | 120 °/s | pitch 방식 기준. 실제 워치4에서 발검 때 약 +250°/s가 나왔다 |
| `PITCH_WINDOW` | 0.12 s | 각도 변화 속도를 재는 구간 |
| `GESTURE_COOLDOWN` | 0.7 s | 동작 직후 다음 판정을 막는 시간 |
| `REACH` / `THRUST_REACH` | 1.5 / 3.0 m | 평소/찌르기 때 검까지 거리 |
| `THRUST_TIME` | 0.5 s | 찌르기 유지 시간 |
| `SLASH_GYRO` | 7 rad/s | 베기 판정 각속도 |
| `SMOOTH` | 0.25 | 목표 위치를 따라가는 부드러움 (작을수록 부드럽지만 느리다) |
| `HOME` | (0.3, −0.5, 1.0) m | 회수 위치 (허리 오른쪽 옆) |
| `SHOULDER` | (0, 0, 1.4) m | 검이 뻗어 나가는 기준점 |
| `THRUST_VEL` / `PULL_VEL` | 0.8 m/s | velocity 방식 기준 |
| `VEL_TAU` | 0.3 s | velocity 방식: 속도 추정이 0으로 돌아오는 시간 |
| `GRAVITY_TAU` | 1.0 s | velocity 방식: 자이로로 추적한 중력을 원본 가속도 쪽으로 보정하는 시간 |
| `THRUST_ACCEL_LIN` / `PULL_ACCEL_LIN` | 3 m/s² | 옛 워치 앱(IGEO1)을 쓸 때의 기준 |

> 이 값을 바꾸면 2단계 C++ 시험의 기준값도 바뀐다. `python brain_cpp/test/make_golden.py`로 다시 만들어야 CI가 통과한다.

---

## 10. 문제 해결

| 증상 | 원인 / 해결 |
|---|---|
| 뷰어가 안 열림 | `localhost` 대신 **http://127.0.0.1:8000** 으로 연다. 8000번을 다른 프로그램이 쓰면 `--web-port 8765`로 바꾼다 |
| 뷰어가 계속 "연결 안 됨" | 방화벽에서 Python을 허용했는지 확인한다. 워치 주소칸에 PC IP를 직접 넣어 본다 |
| 워치 상태가 `Wi-Fi 대기`에서 멈춤 | 워치 Wi-Fi 연결을 확인한다. 안 되면 워치 블루투스를 잠시 끄면 Wi-Fi로 넘어간다 |
| 발검이 안 걸림 / 너무 잘 걸림 | 콘솔의 `각속 +a/-b`를 보고 `--thrust`와 `--pull`을 그보다 조금 낮게(또는 높게) 준다 |
| 팔을 올리면 검이 내려감 | `--hand`를 반대로 준다 |
| 방향이 천천히 돌아감 | 회전 센서 드리프트다. **정면 보정**을 다시 누른다 |
| Hz가 낮음 | 워치 화면을 켠 채로 두고, 절전 모드를 끈다 |
| 시험 값이 이상함 (194Hz, 손실 수천) | 실제 워치와 가짜 워치가 같은 포트로 섞였다. 가짜 워치는 `--port 5099`로 |
| Android Studio 페어링 창이 안 넘어감 | 워치4는 ADB Wi-Fi v1.0이다. [5-3](#5-3-무선-연결-powershell-사용)처럼 PowerShell로 연결한다 |
| `adb pair`에서 `protocol fault` | 코드 자리에 포트 번호를 넣은 경우다. 6자리 **페어링 코드**를 넣는다 |
| 앱이 폰에 설치 안 됨 | 정상이다. 워치 전용 앱이다 |

---

## 11. 다음 단계

```mermaid
flowchart LR
    S1["1단계 ✅<br/>워치 → PC 조준·발검<br/>(이 저장소의 pc/ · watch-app/)"] --> S2["2단계 🟡<br/>C++ 두뇌 brain_cpp/<br/>모의 드론으로 확인"]
    S2 --> S2b["실제 워치로 녹화 ·<br/>Crazyflie 첫 비행 (그물망 안)"]
    S2b --> S3["3단계 ⬜<br/>검 모양 프레임<br/>칼날 면에 덕트 프로펠러"]
    S3 --> S4["4단계 ⬜<br/>여러 자루 (검진)<br/>군집 제어"]
```

1. **찌르기 · 베기 · 회수 실제 튜닝**: 콘솔 숫자를 보며 기준값을 맞춘다.
2. **실제 드론 연결**: `setpoint`(x, y, z, yaw)를 실내 위치 추적이 되는 소형 드론(Crazyflie + Lighthouse)에 위치 명령으로 보낸다. C++ 두뇌는 [`brain_cpp/`](brain_cpp/README.md)에 만들었고, 실제 비행은 아직이다.
3. **검 모양 프레임**: 칼날 면에 덕트형 소형 프로펠러를 넣은 검 형태의 기체를 만든다.
4. **여러 자루 (검진)**: 군집 제어로 여러 대를 함께 움직인다.

### 안전과 규정
- 칼날은 반드시 **무딘 소재**로 만들고, 프로펠러는 **덕트나 가드**로 감싼다.
- 개발은 **실내 그물망 안**에서 한다.
- 서울 한강 일대는 대부분 비행금지·제한구역이라 **수도방위사령부 비행승인**(드론 원스톱 민원서비스)이 필요하고, 촬영하려면 촬영 허가도 따로 받아야 한다. 야외 시연은 지정된 **한강 드론공원**을 먼저 알아본다.
- 규정은 자주 바뀌니 날리기 전에 국토교통부·한국교통안전공단의 **Ready to fly** 앱으로 그 위치를 확인한다.
