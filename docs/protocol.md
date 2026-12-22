# 워치 → PC 패킷

[README](../README.md) · [English](protocol.en.md)

## 패킷 형식과 좌표계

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
