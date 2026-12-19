# Rocky

Arduino version of the code and other files for the big robot.

- `rocky_walk/`: walking
- `rocky_balance_test/`: tests how far it can lean before it tips
- `rocky_com_measure/`: finds the center of mass
- `rocky_leg_cal/`: calibrates one leg at a time
- `rocky_slow_pose/`: moves slowly to the calibrated pose
- `rocky_straight_out/`: puts the legs straight out
- `servo_tests/`: small servo tests
- `cad/`: the CAD file
- `drivers/`: USB driver for the ESP32
- `data/`: logic analyzer recording of a servo signal

To change robot settings, edit `robot_config.h` in this folder and run `sync_config.bat`
