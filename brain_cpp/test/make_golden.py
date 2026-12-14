"""
1단계 Python 판(pc/receiver.py 의 SwordState)으로 C++ 시험 기준값을 만든다.

- 워치 패킷은 pc/sender_sim.py 의 FakeWatch 로 0.01 s 간격 합성한다 (실시간이 아니라 결정적으로).
- receiver.py 는 받은 시각을 time.monotonic() 으로 재므로, 그 함수를 '기록된 수신 시각'으로 바꿔 끼워서 돌린다.
- 결과: test/data/*.rec (녹화 형식, C++ sword_replay 로도 돌릴 수 있음), *.expected.csv, cases.csv

    python brain_cpp/test/make_golden.py            # 기준값 다시 만들기
    python brain_cpp/test/make_golden.py --check    # 지금 Python 판으로 만든 값이 저장된 것과 같은지 (CI)
    python brain_cpp/test/make_golden.py --synth out.rec --duration 60 [--format igeo1]
                                                     # 합성 녹화만 만들기 (sword_replay 입력)

녹화 형식 (한 줄 = 한 사건):
    <수신 시각 ms>;<워치 패킷 CSV 그대로>
    <수신 시각 ms>;CALIBRATE                       정면 보정 요청 (뷰어의 보정 버튼 / Enter)
"""

import argparse
import io
import math
import random
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
DATA = HERE / "data"
sys.path.insert(0, str(REPO / "pc"))

import receiver  # noqa: E402
import sender_sim  # noqa: E402

DT = 0.01
RX_OFFSET_S = 5.0  # 수신 시각 = 워치 시각 + 5 s (단조 시계 원점이 서로 다르다는 것만 흉내)

# 사건 이름(receiver.py) -> C++ 사건 비트 이름
EVENT_CODES = {
    "정면 보정": "calib",
    "발검 (버튼)": "draw_button",
    "회수 (버튼)": "sheath_button",
    "발검 (내지르기)": "draw_flick",
    "회수 (당기기)": "sheath_pull",
    "찌르기": "thrust",
    "베기": "slash",
}

# 스트림: 같은 패킷 열을 여러 판정 방식으로 돌린다
STREAMS = {
    # name: (format, yaw_offset, 망가뜨리기)
    "igeo2_clean": ("igeo2", 40.0, False),
    "igeo1_clean": ("igeo1", 40.0, False),
    "igeo2_rough": ("igeo2", -120.0, True),
}

CASES = [
    # name, stream, hand, mode, thrust, pull
    ("igeo2_left_pitch", "igeo2_clean", "left", "pitch", None, None),
    ("igeo2_left_velocity", "igeo2_clean", "left", "velocity", None, None),
    ("igeo2_left_pitch_override", "igeo2_clean", "left", "pitch", 90.0, 200.0),
    ("igeo1_left_velocity", "igeo1_clean", "left", "velocity", None, None),
    ("igeo1_left_pitch", "igeo1_clean", "left", "pitch", None, None),
    ("igeo2_rough_left_pitch", "igeo2_rough", "left", "pitch", None, None),
    ("igeo2_rough_right_velocity", "igeo2_rough", "right", "velocity", None, None),
]


def make_stream(fmt, yaw_offset, rough, duration):
    """녹화 줄 목록을 만든다."""
    watch = sender_sim.FakeWatch(fmt, yaw_offset)
    rng = random.Random(1234)
    lines = []
    n = int(round(duration / DT))
    for k in range(n):
        t = k * DT
        pkt = watch.packet(t)
        rx_ms = (t + RX_OFFSET_S) * 1000.0
        if rough:
            # 실제 Wi-Fi 처럼: 수신 시각 흔들림, 패킷 손실, 처음엔 자세 값 없음, 쓰레기 패킷, 앱 재시작
            rx_ms += rng.uniform(-3.0, 3.0)
            parts = pkt.split(",")
            if k < 5:
                parts[3:7] = ["0", "0", "0", "0"]  # 자세 값이 아직 없음
            if k >= 900:
                parts[1] = str(int(parts[1]) - 900)  # 9 s 에 워치 앱을 다시 켬 -> seq 가 0 부터
            pkt = ",".join(parts)
            if k % 37 == 11:
                continue  # 손실
            if k % 101 == 7:
                lines.append(f"{rx_ms:.3f};{pkt[:40]}")  # 잘린 패킷
                continue
            if k % 151 == 3:
                lines.append(f"{rx_ms:.3f};HELLO,1,2,3")  # 엉뚱한 패킷
            if k == 600:
                lines.append(f"{rx_ms - 0.5:.3f};CALIBRATE")  # 6 s 에 다시 정면 보정
        lines.append(f"{rx_ms:.3f};{pkt}")
    return lines


def run_case(lines, hand, mode, thrust, pull):
    """SwordState 에 녹화를 흘려 넣고 패킷마다 결과 한 줄을 만든다."""
    clock = {"now": 0.0}
    orig = receiver.time.monotonic
    receiver.time.monotonic = lambda: clock["now"]
    try:
        st = receiver.SwordState(hand=hand, mode=mode)
        st.thrust_override = thrust
        st.pull_override = pull
        rows = []
        for i, line in enumerate(lines):
            rx_ms, text = line.split(";", 1)
            clock["now"] = float(rx_ms) / 1000.0
            if text == "CALIBRATE":
                st.request_calibration()
                continue
            pkt = receiver.parse_packet(text)
            if pkt is None:
                continue
            ev_before = st.event_count
            last_metric = st.fwd_hist[-1] if st.fwd_hist else None
            st.update(pkt)
            now = clock["now"]
            new_events = [EVENT_CODES[n] for (eid, _t, n) in st.events if eid > ev_before]
            metric_entry = st.fwd_hist[-1] if st.fwd_hist else None
            has_metric = metric_entry is not None and metric_entry is not last_metric
            d = st.direction
            yaw = math.degrees(math.atan2(d[1], d[0]))
            rows.append(
                [
                    str(i),
                    "1" if st.drawn else "0",
                    "1" if now < st.thrust_until else "0",
                    *(f"{c:.17g}" for c in d),
                    *(f"{c:.17g}" for c in st.target),
                    f"{metric_entry[1]:.17g}" if has_metric else "nan",
                    f"{yaw:.17g}",
                    str(st.lost),
                    "+".join(new_events) if new_events else "-",
                ]
            )
        return rows
    finally:
        receiver.time.monotonic = orig


HEADER = "line,drawn,thrusting,dir_x,dir_y,dir_z,tgt_x,tgt_y,tgt_z,metric,yaw_deg,lost,events"


def build(duration):
    """{파일 이름: 내용} 을 만든다."""
    out = {}
    streams = {}
    for name, (fmt, yaw_offset, rough) in STREAMS.items():
        streams[name] = make_stream(fmt, yaw_offset, rough, duration)
        out[f"{name}.rec"] = "\n".join(streams[name]) + "\n"
    cases = io.StringIO()
    cases.write("name,recording,hand,mode,thrust,pull\n")
    for name, stream, hand, mode, thrust, pull in CASES:
        rows = run_case(streams[stream], hand, mode, thrust, pull)
        out[f"{name}.expected.csv"] = HEADER + "\n" + "\n".join(",".join(r) for r in rows) + "\n"
        cases.write(
            f"{name},{stream}.rec,{hand},{mode},"
            f"{'' if thrust is None else thrust},{'' if pull is None else pull}\n"
        )
    out["cases.csv"] = cases.getvalue()
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true", help="저장된 기준값과 비교만 (다르면 실패)")
    ap.add_argument("--duration", type=float, default=16.0, help="합성 길이 (s). 16 s = 손동작 8 s + 버튼 8 s 한 바퀴")
    ap.add_argument("--synth", type=Path, help="이 파일에 합성 녹화만 쓰고 끝낸다")
    ap.add_argument("--format", choices=["igeo1", "igeo2"], default="igeo2")
    ap.add_argument("--yaw-offset", type=float, default=40.0)
    ap.add_argument("--rough", action="store_true", help="흔들림·손실·쓰레기 패킷 섞기")
    args = ap.parse_args()

    if args.synth:
        lines = make_stream(args.format, args.yaw_offset, args.rough, args.duration)
        args.synth.write_text("\n".join(lines) + "\n", encoding="ascii", newline="\n")
        print(f"{args.synth}: {len(lines)} 줄")
        return 0

    files = build(args.duration)
    if args.check:
        bad = []
        for name, text in files.items():
            p = DATA / name
            if not p.exists() or p.read_text(encoding="utf-8").replace("\r\n", "\n") != text:
                bad.append(name)
        if bad:
            print("기준값이 지금 Python 판과 다르다 (make_golden.py 로 다시 만들 것):", ", ".join(bad))
            return 1
        print(f"기준값 {len(files)}개 파일이 Python 판과 같다")
        return 0

    DATA.mkdir(parents=True, exist_ok=True)
    for name, text in files.items():
        (DATA / name).write_text(text, encoding="utf-8", newline="\n")
        print(f"{DATA / name}  ({text.count(chr(10))} 줄)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
