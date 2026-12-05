# Bluetooth tuning console

Install Node.js 24 and use desktop Chrome or Edge. Pair the car over Bluetooth Classic SPP, run `node server.mjs` from this directory, and open the localhost URL shown by the server. In the console select the SPP serial port at 115200 baud. Send `PARAM` to confirm communication.

For MODE 2, select Hybrid, select the course and direction, then click the vehicle’s actual starting position. Confirm `MAP` reports `RDY=1`, hold the chassis upright and start. Use `STOP` to end tracking. To tune, enter the desired value and verify the device readback before running. Save when balance is disabled. The realtime view collects `status.log` and `pid.csv`; click stop recording to finish a session.

See the [illustrated Chinese manual](README.md) and [serial protocol](../../docs/protocol.md).
