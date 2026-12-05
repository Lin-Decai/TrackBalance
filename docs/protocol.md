# Vehicle serial protocol

Bluetooth Classic SPP, 115200 baud, 8N1. The protocol uses text lines. In the browser console, submit commands individually and inspect the reply before starting another operation.

| Command | Purpose |
|---|---|
| `PARAM` | Read common and map parameters |
| `LINE P` / `MODE3 P` | Read optical / segmented parameters |
| `SET M_SPEED 6.0` | Set a parameter; follow an accepted reply with readback |
| `MODE 0` … `MODE 3` | Select optical, map, hybrid or segmented tracking |
| `TRACK 0` / `TRACK 1` | Select the official / small map |
| `MPOS x y h` | Set position in mm and heading in tenths of a degree, positive counterclockwise |
| `START` / `STOP` | Start / stop tracking |
| `DISABLE` / `ESTOP` | Turn off motor output |
| `SAVE` | Save parameters with balance disabled |
| `STATUS`, `MAP`, `PID` | Read telemetry |

`MAP` reports waypoint index `WP`, odometry `ODO` in mm, target speed `SP` and wheel-speed difference `ST` in counts/10 ms and completed-lap calibration `CAL`. Active optical bits appear in `STATUS` as a hexadecimal mask. Responses beginning with `ERR` indicate rejection; diagnose the reason before retrying. The complete command and telemetry definitions are in [comm.c](../firmware/App/communication/comm.c).


## Additional commands and conventions

Commands can be entered as ASCII with CRLF line endings. `GET` reports readiness, `ENC` reports left and right cumulative encoder counts, `MODE3` reports segmented state, and `ENABLE` starts balance. Normal `STOP` ends tracking while balance remains enabled. Disabling balance can trigger automatic settings persistence. See the firmware settings implementation for the current on-flash format and the tuning guides for parameter details.
