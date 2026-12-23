# Hardware to-do

Nothing below has been checked against the physical arm. To verify a value,
measure it, put it in the `current` profile of `robot/arm.yaml` and set
`verified: true`. This file is written by `python -m robot.hardware_todo`.

## Not yet told

- [ ] Waist, shoulder and elbow motors fitted now
- [ ] Wrist roll, wrist pitch and gripper motors fitted now
- [ ] Controller board fitted now
- [ ] Servo driver and power supply fitted now
- [ ] Year built, and what changed since

## Unverified values

| Parameter | Value in use | Source |
| --- | --- | --- |
| `geometry.forearm` | 0.14 m | assumed |
| `geometry.jaw_opening` | 0.04 m | assumed |
| `geometry.roll_position` | 0.08 m | assumed |
| `geometry.shoulder_height` | 0.095 m | assumed |
| `geometry.shoulder_offset` | 0.0 m | assumed |
| `geometry.tool_length` | 0.11 m | assumed |
| `geometry.upper_arm` | 0.12 m | assumed |
| `geometry.waist_height` | 0.045 m | assumed |
| `gripper.horn_radius` | 0.012 m | assumed |
| `joints.elbow.home` | -90 deg | assumed |
| `joints.elbow.lower` | -150 deg | assumed |
| `joints.elbow.servo` | mg996r | tutorial |
| `joints.elbow.upper` | 30 deg | assumed |
| `joints.gripper.servo` | sg90 | tutorial |
| `joints.shoulder.home` | 90 deg | assumed |
| `joints.shoulder.lower` | 0 deg | assumed |
| `joints.shoulder.servo` | mg996r | tutorial |
| `joints.shoulder.upper` | 180 deg | assumed |
| `joints.waist.home` | 0 deg | assumed |
| `joints.waist.lower` | -90 deg | assumed |
| `joints.waist.servo` | mg996r | tutorial |
| `joints.waist.upper` | 90 deg | assumed |
| `joints.wrist_pitch.home` | -90 deg | assumed |
| `joints.wrist_pitch.lower` | -90 deg | assumed |
| `joints.wrist_pitch.servo` | sg90 | tutorial |
| `joints.wrist_pitch.upper` | 90 deg | assumed |
| `joints.wrist_roll.home` | 0 deg | assumed |
| `joints.wrist_roll.lower` | -90 deg | assumed |
| `joints.wrist_roll.servo` | sg90 | tutorial |
| `joints.wrist_roll.upper` | 90 deg | assumed |
| `printing.effective_density` | 620 kg/m^3 | assumed |
| `servos.mg996r.armature` | 0.001 kg*m^2 | assumed |
| `servos.mg996r.backlash` | 1.0 deg | assumed |
| `servos.mg996r.damping_ratio` | 1.0 ratio | assumed |
| `servos.mg996r.deadband` | 0.5 deg | assumed |
| `servos.mg996r.full_torque_error` | 5 deg | assumed |
| `servos.mg996r.height` | 0.0429 m | assumed |
| `servos.mg996r.length` | 0.0407 m | assumed |
| `servos.mg996r.mass` | 0.055 kg | datasheet |
| `servos.mg996r.stall_torque` | 9.4 kgf_cm | datasheet |
| `servos.mg996r.time_per_60deg` | 0.19 s | datasheet |
| `servos.mg996r.width` | 0.0197 m | assumed |
| `servos.sg90.armature` | 0.0002 kg*m^2 | assumed |
| `servos.sg90.backlash` | 1.5 deg | assumed |
| `servos.sg90.damping_ratio` | 1.0 ratio | assumed |
| `servos.sg90.deadband` | 0.5 deg | assumed |
| `servos.sg90.full_torque_error` | 5 deg | assumed |
| `servos.sg90.height` | 0.029 m | assumed |
| `servos.sg90.length` | 0.023 m | assumed |
| `servos.sg90.mass` | 0.009 kg | datasheet |
| `servos.sg90.stall_torque` | 1.8 kgf_cm | datasheet |
| `servos.sg90.time_per_60deg` | 0.1 s | datasheet |
| `servos.sg90.width` | 0.0122 m | assumed |
| `supply.voltage` | 5.0 V | tutorial |
