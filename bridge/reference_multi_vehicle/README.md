# Multi-vehicle bridge reference files

These files preserve the separately uploaded multi-vehicle bridge variant without replacing the active implementation in `bridge/`.

## Important differences

- This reference configuration declares both `f1tenth_1` and `f1tenth_2`.
- The active `bridge/autodrive_incoming_bridge.py` uses simulator packet timestamps when publishing sensor data and the `map -> f1tenth_1` transform.
- The active `bridge/autodrive_outgoing_bridge.py` includes a 0.35-second command watchdog. The uploaded reference outgoing bridge does not include that timeout protection.

For those reasons, these reference files are not wired into the default run instructions. Do not run the active and reference bridges together; they would publish duplicate topics and/or transforms.

The reference scripts import `autodrive_f1tenth.config`. They are retained as source references and need to be installed as part of that ROS 2 Python package before use. The accompanying `config.py` uses the `attrdict` Python dependency.

The separate `track3_tf_broadcaster.py` in the PID package also publishes `map -> f1tenth_1`; it must not run while either incoming bridge is already publishing that TF edge.
