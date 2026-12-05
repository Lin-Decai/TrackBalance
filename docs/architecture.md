# Architecture

`App/app_main.c` schedules sensing, navigation and motor control. Drivers convert raw sensor inputs into wheel increments, IMU measurements and five-bit optical masks. The attitude estimator supplies pitch. The tracking layer supplies a target average speed and wheel-speed difference. The balance controller uses speed, pitch and steering feedback to produce motor outputs.

| Layer | Location |
|---|---|
| Board configuration | [App/config](../App/config/) |
| Drivers and sensor input | [App/drivers](../App/drivers/) |
| Attitude, PID, balance | [App/control](../App/control/) |
| Optical, map and segmented tracking | [App/tracking](../App/tracking/) |
| Commands and parameter persistence | [communication](../App/communication/), [storage](../App/storage/) |

The nominal control tick is 10 ms. The speed controller runs at a lower rate. The latest parameter values come from the firmware; the web UI configures the vehicle and collects telemetry. See [engineering notes](../ENGINEERING.md) and the [serial protocol](protocol.md).
