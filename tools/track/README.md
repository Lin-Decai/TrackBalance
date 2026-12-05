# Course data

`track.json` and `track_small.json` describe course nodes in millimetres. `round_corners.py` constructs sampled paths for firmware and console. Run `python tools/track/round_corners.py --help` from the repository root for generation options. The shipped firmware headers are in `firmware/App/tracking/map/data/`; the console map is `tools/BluetoothConsole/adapters/track.mjs`.

Generated tables are included so a firmware build does not depend on Python. The default generator was checked in a scratch directory. It reproduced the console map byte-for-byte and the firmware path data with a comment-only difference. The historical MODE 3 map and optical landmarks are separate tables.
