# brain_cpp — 2단계: 워치에서 드론으로 잇는 C++ 두뇌

[English](README.en.md)

1단계(`pc/receiver.py`)는 갤럭시 워치4 의 손목 움직임으로 화면 속 검을 조준하고 발검했다.
2단계는 그 계산을 **C++ 로 옮겨 실제 드론에 위치 명령을 보낼 수 있게** 한다.
1단계와 **같은 입력이면 같은 결과**를 내고(시험으로 확인), 그 뒤에 드론을 위한 단계(손떨림 거르기·안전 울타리·끊김 감시·드론 출력)를 붙였다.

지금은 실제 드론도 워치도 만질 수 없는 기간이라, **드론 없이 도는 모의 드론이 기본 백엔드**다.
코드를 먼저 올려 두고 실제 장비 검증은 나중에 한다. 무엇을 확인했고 무엇이 남았는지는 아래 표에 있다.

## 확인 상태

| 항목 | 상태 | 어떻게 확인했나 |
|---|---|---|
| 1단계 Python 판과 같은 결과 (방향·목표 위치·발검/찌르기/베기/회수·손실 수) | ✅ | `test_parity.cpp`: 실제 `receiver.py` 로 만든 기준값 7가지 경우(IGEO1/IGEO2, pitch/velocity, 왼손/오른손, 기준값 바꿈, 흔들림·손실·쓰레기 패킷·재시작·다시 보정)와 패킷마다 비교, 허용 오차 1e-9 |
| 기준값이 지금 Python 판과 같은지 | ✅ CI | `make_golden.py --check` |
| 실시간 경로가 메모리를 새로 잡지 않음 | ✅ | `test_realtime.cpp`: 전역 `operator new` 를 세어 패킷 해석→두뇌→모의 드론·CSV 출력 동안 0 번 |
| 울타리·최대 속도·사용자 몸 둘레 금지 구역 | ✅ 모의 | gtest + `sword_replay --check` (합성 녹화 3종 + 120 s 거친 녹화, 자세 두 방식) |
| 입력이 끊기면 제자리 → 착륙 → 정지, 다시 보정해야 재무장 | ✅ 모의 | gtest `WatchdogHoldThenLandThenStop`, 재생 시 마지막 패킷 뒤 약 4.3 s 에 정지 |
| 실제 UDP 로 받기 (가짜 워치 `pc/sender_sim.py` → `sword_brain`) | ✅ Windows 로컬, CI Linux·Windows | 약 92 Hz 수신, 손실 0, 녹화 후 재생 확인까지 |
| Crazyflie CRTP 명령 바이트 배치 | ✅ | `test_crtp.cpp` (cflib `commander.py` 와 같은 배치) |
| Crazyflie 백엔드 컴파일·링크 | ✅ CI Linux | `-DBRAIN_WITH_CRAZYFLIE=ON` (라디오가 없으니 연결 실패까지만) |
| **실제 갤럭시 워치4 로 C++ 두뇌 구동** | ⬜ 미확인 | 패킷 형식은 1단계와 같으므로 될 것으로 보지만 실제로는 안 해 봤다 |
| **자세 상보 필터(`--attitude fused`)가 실제 손목에서 나은지** | ⬜ 미확인 | 합성 데이터로만 시험 (떨림 ↓, 잠깐 튀는 자세 20° → 7° 미만). 실제 워치의 자이로 잡음·지연은 모른다 |
| **One-Euro 값(1.5 Hz, β 1.5)이 실제 손떨림에 맞는지** | ⬜ 미확인 | 합성 잡음으로만 시험 |
| **실제 Crazyflie 비행** (Crazyradio 연결, Lighthouse 위치, 이륙·추종·착륙) | ⬜ 미확인 | 기체·라디오가 없어 한 번도 보내 보지 않았다. 첫 비행은 반드시 그물망 안에서, 낮은 `--vmax` 로 |
| 실제 드론 기준 지연 (워치 → 드론 명령까지) | ⬜ 미확인 | 두뇌 안 처리 시간만 쟀다 (아래 '지연') |

## 빠른 시작

### 빌드와 시험

CMake 3.16+ 와 C++17 컴파일러면 된다. gtest 는 없으면 자동으로 받는다.

```bash
cmake -S brain_cpp -B brain_cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build brain_cpp/build
ctest --test-dir brain_cpp/build --output-on-failure
```

Windows 는 "x64 Native Tools Command Prompt for VS" 에서 같은 명령을 쓴다 (Visual Studio Build Tools 2022 로 확인).

### 워치 없이: 녹화 재생

```bash
brain_cpp/build/sword_replay brain_cpp/test/data/igeo2_clean.rec --check
brain_cpp/build/sword_replay brain_cpp/test/data/igeo2_rough.rec --attitude fused --out cmds.csv
python brain_cpp/test/make_golden.py --synth long.rec --duration 120 --rough   # 합성 녹화 만들기
```

`--check` 는 울타리·속도·몸 둘레를 어기거나 입력이 끊긴 뒤 정지하지 않으면 종료 코드 1 을 낸다.

### 워치 없이: 가짜 워치로 실시간

```bash
brain_cpp/build/sword_brain --port 5099              # 터미널 1 (모의 드론)
python pc/sender_sim.py --port 5099                  # 터미널 2 (1단계 가짜 워치)
```

### 실제 워치로 (미확인)

1단계처럼 워치 앱을 켜고 `sword_brain` 을 실행한다. 1단계 `receiver.py` 와 같은 포트(5005)를 쓰므로 둘 중 하나만 켠다.

```bash
brain_cpp/build/sword_brain --record session.rec     # 받은 패킷을 녹화해 두면 나중에 그대로 재생할 수 있다
```

실행 중 **Enter** = 지금 손 방향을 정면으로 (착륙·정지 뒤 다시 무장도 이것으로). UDP 로 `CALIBRATE` 를 보내도 같다.

### Crazyflie 로 (미확인)

```bash
cmake -S brain_cpp -B brain_cpp/build -DBRAIN_WITH_CRAZYFLIE=ON    # Linux 는 libusb-1.0-0-dev 필요
cmake --build brain_cpp/build
brain_cpp/build/sword_brain --backend crazyflie --uri radio://0/80/2M/E7E7E7E7E7 \
    --arena 1.0,0.0,0.0,0 --vmax 0.5 --fence-max 2,1,1.5 --log flight.csv
```

`--arena x,y,z,yaw` 는 사용자가 선 곳과 바라보는 방향을 비행장(Lighthouse) 좌표로 준다.
Crazyflie 쪽은 위치 추적계가 켜져 있고 추정기가 위치를 알고 있어야 한다.

## 구조

### 데이터 흐름

```mermaid
flowchart LR
    W["갤럭시 워치4<br/>(1단계 watch-app)"] -- "UDP 5005<br/>IGEO1/IGEO2 CSV<br/>약 100 Hz" --> U
    subgraph B["sword_brain (스레드 하나)"]
        U["UdpReceiver<br/>select + 논블로킹"] --> P["parse_packet"]
        P --> A["AttitudeFilter<br/>watch: 그대로<br/>fused: 자이로 + 워치 자세"]
        A --> L["SwordLogic<br/>= receiver.py SwordState<br/>방향 · 손동작 · 목표"]
        L --> F["손떨림 거르기<br/>One-Euro (기본)<br/>또는 1단계 lerp"]
        F --> S["SafetyFilter<br/>울타리 · 몸 둘레 · 최대 속도"]
        S --> C["Command"]
        T["on_tick 100 Hz<br/>끊김 감시"] --> C
    end
    C --> K{{"CommandSink"}}
    K --> SIM["SimDrone<br/>모의 드론 (기본)"]
    K --> CSV["CsvSink<br/>명령 기록"]
    K --> CF["CrazyflieSink<br/>CRTP position setpoint"]
    CF -- "Crazyradio" --> D["Crazyflie<br/>+ Lighthouse"]
    U -. "--record" .-> R[("녹화 .rec")]
    R -. "sword_replay" .-> P
```

### 코드 흐름: 패킷 하나

```mermaid
flowchart TD
    A["recvfrom → 버퍼 (스택 512 B)"] --> B{"parse_packet<br/>IGEO1 14칸 / IGEO2 17칸<br/>숫자가 아니면 버림"}
    B -- "실패" --> X["버림 (형식 오류 수 +1)"]
    B -- "성공" --> C["AttitudeFilter.update<br/>dt = 워치 시각 차"]
    C --> D["SwordLogic.update(pkt, 받은 시각)"]
    D --> E{"자세 값 있음?<br/>|q|² ≥ 0.5"}
    E -- "없음" --> Y["명령 없음<br/>(끊김 감시가 처리)"]
    E -- "있음" --> F{"비행 상태"}
    F -- "Land / Stop" --> Z["무시<br/>다시 보정해야 풀림"]
    F -- "Idle + 보정됨" --> G["무장: 출발 위치에서 시작"]
    F -- "Track / Hold" --> H
    G --> H["목표 = One-Euro(손 방향 목표)<br/>또는 1단계 lerp 목표"]
    H --> I["SafetyFilter.step<br/>울타리로 자르기 → 속도 제한<br/>→ 몸 둘레 원기둥이면 둘레를 따라 돌기"]
    I --> J["Command(Track) → CommandSink.send"]
```

### 비행 상태

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Track: 자세 값 있는 첫 패킷 (정면 보정)
    Track --> Hold: 0.25 s 동안 패킷 없음
    Hold --> Track: 패킷 다시 옴
    Hold --> Land: 2 s 동안 패킷 없음
    Track --> Land: 2 s 동안 패킷 없음
    Land --> Stop: 높이 < 0.08 m (모터 정지)
    Land --> Idle: 정면 보정 (재무장)
    Stop --> Idle: 정면 보정 (재무장)
```

착륙·정지는 패킷이 다시 와도 스스로 풀리지 않는다. 손이 우연히 움직여 드론이 다시 뜨는 일을 막으려는 것이다.

### 파일 연결

```mermaid
flowchart LR
    subgraph core["sword_core (정적 라이브러리, 소켓·드론 라이브러리 없음)"]
        vec["vec.hpp<br/>Vec3 · Quat"]
        ring["ring.hpp<br/>고정 크기 원형 버퍼"]
        pkt["packet.hpp/.cpp"]
        logic["sword_logic.hpp/.cpp"]
        filt["filters.hpp/.cpp<br/>상보 필터 · One-Euro"]
        safe["safety.hpp/.cpp"]
        cmd["command.hpp<br/>Command · CommandSink · ArenaFrame"]
        brain["brain.hpp/.cpp"]
        sinks["sinks.hpp/.cpp<br/>SimDrone · CsvSink · FanoutSink"]
        crtp["crtp.hpp<br/>CRTP 바이트"]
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

## 좌표계와 명령

1단계와 같다: **+X = 사용자 정면, +Y = 왼쪽, +Z = 위, 원점 = 사용자 발밑, 단위 m.**
정면은 첫 패킷(또는 Enter)에서 손이 가리키는 수평 방향이다.

| 값 | 기본 | 뜻 |
|---|---|---|
| 어깨 `shoulder` | (0, 0, 1.4) | 검이 뻗어 나가는 기준점 (1단계와 같음) |
| 회수 위치 `home` | (0.3, −0.5, 1.0) | 오른쪽 허리 옆 (1단계와 같음) |
| 울타리 | x −3~3.5, y −3~3, z 0.3~2.5 | 3 m 찌르기와 머리 위 여유를 담는 실내 그물망 크기 |
| 몸 둘레 금지 원기둥 | 반지름 0.5 m | 정면 → 등 뒤로 손을 돌려도 몸을 관통하지 않고 둘레로 돈다 |
| 최대 속도 | 2.0 m/s, 위아래 1.0 m/s | 찌르기(1.5 → 3 m)는 약 0.75 s 걸린다 |
| 끊김 | 0.25 s 제자리, 2 s 착륙 (0.4 m/s 하강) | |
| 출발 위치 | (0.3, −0.5, 0) | 회수 위치 바로 아래 바닥 |

드론에 가는 명령은 **위치 + 검끝 방향(yaw)** 이다. Crazyflie 로는 generic commander 의 position setpoint(포트 7, type 7: x, y, z, yaw)로 보낸다.

## 설계 판단

### 왜 Crazyflie 인가 (PX4 + MAVSDK 가 아니라)

- 1단계 README·개발 기록이 이미 다음 단계로 **Crazyflie + Lighthouse** 를 정해 두었다. 실내 그물망 안, 손바닥만 한 기체가 이 프로젝트의 안전 조건에 맞다.
- 위치 명령을 그대로 받아 기체 안에서 위치 제어를 한다. 두뇌는 '어디로'만 말하면 된다.
- `crazyflie-link-cpp` 는 의존성이 libusb 하나뿐이고, 명령 패킷은 17 바이트다. MAVSDK 는 PX4 기체·오프보드 모드 전환·heartbeat 가 필요해 무겁다.
- 출력은 `CommandSink` 인터페이스 뒤에 있어서 나중에 PX4(MAVSDK `Offboard::set_position_ned`)를 붙여도 두뇌는 바뀌지 않는다.

### 자세: 상보 필터는 왜 '선택'인가

워치는 이미 Game Rotation Vector(자이로+가속도, 지자기 없음)로 자세를 계산해 보낸다. 1단계 개발 기록 5장에 따르면 이 값은 **빠르게 내지를 때 손의 가속을 기울어짐으로 착각**한다.
`--attitude fused` 는 직전 자세를 자이로로 돌려 예측하고(`q ⊗ exp(ω dt/2)`), 워치 자세 쪽으로 `dt/(τ+dt)` 만큼만 끌어당긴다 (τ = 0.3 s).
짧은 튐은 자이로가 막고, 긴 흐름은 워치 자세가 잡는다. 합성 시험에서 0.1 s 동안 20° 튀는 자세를 7° 미만으로 줄였다.
다만 **실제 워치에서 확인하지 않았고**, 1단계와 결과가 달라지므로 기본값은 1단계와 같은 `watch` 로 두었다.

### 손떨림: One-Euro

1단계의 `target = lerp(target, raw, 0.25)` 는 **패킷마다** 25% 따라간다. 패킷이 빠지거나 몰려 오면 부드러움이 바뀐다.
One-Euro 는 시간 간격(워치 시각)을 보고, 가만히 있을 때는 1.5 Hz 로 떨림을 거르고, 빠르게 움직이면 차단 주파수를 올려 지연을 줄인다.
1.5 m 건너뛰기를 0.2 s 안에 90% 따라가고, 2 cm 떨림은 30% 아래로 줄인다 (시험).
`--smoothing lerp` 를 주면 1단계와 똑같은 목표 위치가 나온다.

### 지연: 메모리를 새로 잡지 않는다

- 모든 상태는 객체 안에 고정 크기로 있다. pitch 기록은 256 칸 원형 버퍼(Python 판은 리스트 `pop(0)`).
- 패킷 버퍼는 스택, CSV·녹화 파일 버퍼는 처음에 한 번 잡는다.
- 시험이 전역 `operator new` 를 바꿔 실시간 경로에서 0 번인지 센다.
- 스레드 하나: `select` 로 '패킷이 오거나 다음 감시 시각'까지 기다리고, 패킷은 오자마자 처리해 바로 보낸다 (주기를 기다리지 않음).

잰 값 (두뇌 안 처리 시간: 패킷 해석 → 두뇌 → 출력, 노트북 Windows 11 · MSVC Release):

| 상황 | 평균 | p99 |
|---|---|---|
| 녹화 재생 (연달아 처리, 캐시가 따뜻함) | 1~2 µs | 2~4 µs |
| gtest 전체 경로 + CSV 기록 | 4~8 µs | 7~14 µs |
| 실시간 UDP (패킷 사이 10 ms 쉼) | 26 µs | 42 µs |
| 실시간 UDP + 녹화 + CSV 기록 | 52 µs | 73 µs |

100 Hz 패킷 간격(10 ms)에 비하면 작다. 워치 → PC Wi-Fi 지연과 Crazyradio 전송 지연은 재지 않았다 (확인 상태 표).
Crazyflie 백엔드의 `Connection::send` 는 라이브러리 안에서 큐에 넣으므로 메모리를 잡을 수 있다. 이 부분은 실제 장비에서 재야 한다.

## Python 판과 같은 값을 내는지

```mermaid
flowchart LR
    FW["pc/sender_sim.py<br/>FakeWatch.packet(t)<br/>t = 0, 0.01, 0.02 …"] --> MG["test/make_golden.py"]
    MG -- "흔들림 · 손실 · 쓰레기 · 재시작<br/>· 다시 보정 섞기" --> REC[("*.rec")]
    MG -- "time.monotonic 을<br/>녹화 시각으로 바꿔 끼움" --> RX["pc/receiver.py<br/>SwordState.update"]
    RX --> EXP[("*.expected.csv")]
    REC --> GT["test_parity.cpp<br/>SwordLogic.update"]
    EXP --> GT
```

- `make_golden.py` 는 1단계 코드를 고치지 않고 그대로 불러 쓴다. `receiver.py` 가 안에서 부르는 `time.monotonic()` 만 녹화 시각으로 바꿔 끼운다.
- 비교: 방향·목표 위치(1e-9), 판정 값·yaw(1e-7 상대), 발검/찌르기 상태·손실 수·사건(정확히 같음), 받는/버리는 패킷(같음).
- 계산 순서를 Python 과 같게 했고, 곱셈-덧셈 합치기(FMA)를 끈다 (`-ffp-contract=off`, MSVC `/fp:precise`).
- 일부러 다르게 한 것 하나: C++ 판은 `nan`·`inf` 값이 든 패킷을 버린다. Python 판은 받아서 상태가 망가질 수 있다 (`Packet.RejectsNonFiniteOnPurpose`).
- 1단계 Python 코드가 바뀌면 `python brain_cpp/test/make_golden.py` 로 기준값을 다시 만들고, CI 는 `--check` 로 기준값이 최신인지 본다.

## 녹화 형식

```
<받은 시각 ms>;<워치 패킷 그대로>
<받은 시각 ms>;CALIBRATE
```

`sword_brain --record` 가 쓰고 `sword_replay`·gtest 가 읽는다. 실제 워치로 녹화해 두면 드론 없이 몇 번이고 같은 손동작을 재생할 수 있다.

## 명령행 옵션

| 옵션 | 기본 | 뜻 |
|---|---|---|
| `--hand left\|right` | left | 워치를 찬 손 |
| `--mode pitch\|velocity` | pitch | 손동작 판정 (1단계와 같음) |
| `--thrust X` / `--pull X` | | 판정 기준 바꾸기 (1단계와 같음) |
| `--attitude watch\|fused` | watch | 자세 상보 필터 |
| `--attitude-tau S` | 0.3 | 상보 필터 시간상수 |
| `--smoothing oneeuro\|lerp` | oneeuro | 손떨림 거르기 |
| `--min-cutoff HZ`, `--beta B` | 1.5, 1.5 | One-Euro 값 |
| `--fence-min`, `--fence-max` | −3,−3,0.3 / 3.5,3,2.5 | 울타리 (m) |
| `--keepout R` | 0.5 | 몸 둘레 금지 반지름 (m) |
| `--vmax V`, `--vzmax V` | 2.0, 1.0 | 최대 속도 (m/s) |
| `--hold-after S`, `--land-after S` | 0.25, 2.0 | 끊김 → 제자리 / 착륙 |
| `--start x,y,z` | 0.3,−0.5,0 | 드론 출발 위치 |
| `sword_brain --port N` | 5005 | 워치 UDP 포트 |
| `sword_brain --backend sim\|log\|crazyflie` | sim | 명령 출력 |
| `sword_brain --log FILE`, `--record FILE` | | 명령 CSV, 패킷 녹화 |
| `sword_brain --uri`, `--arena x,y,z,yaw` | | Crazyflie 주소, 비행장 좌표 |
| `sword_replay --check`, `--out FILE` | | 안전 확인, 명령 CSV |

## 남은 일

1. **실제 워치4 로 `sword_brain` 구동**: `--record` 로 녹화해 저장소에 실제 손목 녹화를 추가하고, `--attitude fused`·One-Euro 값을 실제 데이터로 맞춘다.
2. **Crazyflie 첫 비행** (그물망 안): `--vmax 0.5`, 좁은 울타리로 이륙 → 회수 위치 → 발검 추종 → 입력 끊김 착륙 순서로. `--log` 와 Crazyflie 로그(위치 추정)를 같이 남겨 명령과 실제 위치 차이를 본다.
3. **지연 재기**: 워치 센서 시각 → 드론이 움직이기 시작할 때까지. 워치와 PC 시계가 다르므로 왕복으로 잰다.
4. 실제 비행 결과를 보고 최대 가속 제한(지금은 속도만 제한)과 yaw 변화율 제한을 더할지 정한다.
