# Build and run TrackBalance

Install Arm GNU Toolchain (arm-none-eabi-gcc), CMake 3.22+, Ninja, OpenOCD and Node.js 24. Put the executables on PATH. The project has been built with GNU Arm 14.2.1.

From the repository root:

```sh
cd firmware
cmake --preset Release
cmake --build --preset Release
```

Release uses size optimization. The linker reserves the last 1 KiB for settings. The build produces `build/Release/BalanceCar.elf`, `.hex` and `.bin`. Use the linker’s FLASH row to check that the firmware fits in 63 KiB.

Disconnect motor power, keep the controller powered and connect ST-Link (SWDIO, SWCLK, GND and target voltage reference).

```sh
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg -c "adapter speed 100" -c "program build/Release/BalanceCar.elf verify reset exit"
```

Wait for `Verified OK`. A normal firmware update preserves the settings page. Check the active parameters with `PARAM`; a saved compatible record can override compiled defaults. Use [the console guide](../tools/BluetoothConsole/README.md) for pairing, calibration and the first MODE 2 run.

For the host tests, run `pwsh -File firmware/tests/run_host_tests.ps1` from the repository root with a native GCC on PATH.


## Build profiles and verification

GCC Release uses `-Oz -flto`; Debug uses `-O0 -g3` and can exceed the program region. Host checks use minimal HAL stubs to cover control calculations, optical state transitions, map tracking, segmented tracking and telemetry formatting. Build verification, flash verification and vehicle runs are recorded separately in [records](../records/).
