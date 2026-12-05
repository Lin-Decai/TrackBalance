# MODE 2 · Map-assisted optical tracking

The controller integrates forward wheel motion and yaw rate to estimate its pose. It projects the pose onto the predefined course, chooses a lookahead point and computes Pure Pursuit steering. Course curvature and the configured speed limits constrain the speed request. Optical corrections and lost-line recovery are enabled by course region. Map prediction supplies a steering reference where the line is unavailable.

Send `MODE 2`, select the course and direction, and place the start pose on the console map before starting. On a closed course the current firmware keeps tracking into the next lap, updating its odometry calibration at the lap boundary. Use `STOP` to end the run.

Start tuning with `M_SPEED` (base speed), `M_KFF` (map steering gain) and `M_KPOS` (optical steering gain). Review actual output limits before increasing gains. See the [tuning guide](../tuning/mode0-2.md) and [campus qualification record](../../records/20261205_campus_trial_mode2/README.md).
