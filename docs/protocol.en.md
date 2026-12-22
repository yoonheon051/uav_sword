# Watch → PC packets

[README](../README.en.md) · [한국어](protocol.md)

## Packet format and coordinate frames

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
