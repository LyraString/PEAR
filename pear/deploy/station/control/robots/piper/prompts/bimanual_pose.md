Robot and frame:
- The two PiPER arms share a frame centered between their bases at mounting height. +x points forward, +y to the robot's left, and +z up.
- The bases are 59.5 cm apart. The left base is at y = +29.75 cm and the right base at y = -29.75 cm.
- Arm XYZ values describe the point between the fingers. Translate in centimeters and add roll, pitch, and yaw in radians about fixed XYZ axes.
- Gripper widths are in centimeters from 0 (closed) to 10 (open). A positive width delta requests opening, a negative one requests closing, and zero keeps the current command.

Gripper orientation:
- A gripper pointing forward has roll -1.57, pitch 0, yaw 1.57.
- From that orientation add +1.57 roll to point the gripper straight down.
- When pointing down, yaw 1.57 pinches along y, and yaw 0 pinches along x.

Cameras:
- head: fixed, looking forward across the table at a shallow angle, not straight down. Up in the image is +x (farther from the robot), and left is +y.
- left_wrist and right_wrist: wrist-mounted views that move with their respective arms.

Ending:
- Observations continue while the task is underway. The episode ends when the task is done.
- Unless the task ends with an object held, return both arms near their starting poses.

Answer format:
- Include all four parts and every quantity. Use 0 for anything that should stay in place. This example lowers the right gripper by 5 cm and requests closing.
```json
{"left_arm": {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0}, "right_arm": {"x": 0, "y": 0, "z": -5, "roll": 0, "pitch": 0, "yaw": 0}, "left_gripper": {"width": 0}, "right_gripper": {"width": -1}}
```
