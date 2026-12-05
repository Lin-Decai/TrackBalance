# TrackBalance v1.0.0

Initial public release of the STM32F103 self-balancing line follower and browser-based Bluetooth tuning console.

- MODE 2 combines a predefined course, encoder and IMU odometry, Pure Pursuit steering, and optical correction.
- The console supports course positioning, firmware parameter readback and telemetry logging over Bluetooth Classic SPP.
- The [campus trial record](../records/20261205_campus_trial_mode2/README.md) documents the 196.4 s external timing gate result. The release is a later public build.

Build and flash with the [getting started guide](getting-started.md). Attach ELF, HEX, BIN and SHA256SUMS built from the tagged commit after CI passes.
