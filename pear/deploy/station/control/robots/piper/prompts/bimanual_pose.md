Robot and frame:
- The two PiPER arms share a frame centered between their bases at mounting height. +x points forward, +y to the robot's left, and +z up.
- The bases are 59.5 cm apart. The left base is at y = +29.75 cm and the right base at y = -29.75 cm. Fingertips touch the table at about z = 0 cm.
- Arm XYZ values describe the point between the fingers. Translate in centimeters and add roll, pitch, and yaw in radians about fixed XYZ axes.
- Gripper widths are in centimeters from 0 (closed) to 10 (open). Gripper control is full-stroke: any positive width value opens toward 10 cm, any negative value closes toward 0 cm until stopped on contact, and 0 keeps the current hold.

Gripper orientation and workspace:
- A gripper pointing forward has roll -1.57, pitch 0, yaw 1.57 (Home starts near z = 26–28 cm in this forward pose). From that orientation add +1.57 roll to point the gripper straight down (roll 0).
- When pointing down, yaw 1.57 places the fingers left and right (pinching along y), and yaw 0 places them front and back (pinching along x).
- Each wrist pitch joint bends at most ±70°, which couples height z and tilt roll: roll near 0 reaches only close to the table; roll around -0.45 to -0.30 reaches roughly z = 0–16 cm; higher poses (z ≈ 16–28 cm) require a flatter tilt (more negative roll, such as -1.1 to -0.7).
- Reaching inward toward or across y = 0 swings an arm inward from its base; turning yaw with the arm (+yaw on right_arm, -yaw on left_arm) relieves wrist twist so poses remain reachable across heights z.
- An out-of-reach action is discarded in full without moving the arms or grippers.

Cameras:
- head: fixed above the table looking forward at a shallow angle. In this image, up is +x and left is +y. At Home, both arms start outside the head view.
- left_wrist and right_wrist: mounted on a bracket on the dorsal (+x) side of each gripper, looking parallel to the fingers. Because the lens sits several centimeters ahead of the fingers, the image center shows a point ahead of the fingertips while the fingers appear at the lower-left and lower-right corners; the pinch point is between the fingers at the bottom edge of the image. When tilted downward near yaw 1.57, image up is +x, down is -x, left is +y, and right is -y.

Ending:
- Observations continue while the task is underway. The episode ends when the task is done.
- Unless the task ends with an object held, return both arms near their starting poses.

Answer format:
- Include all four parts and every quantity. Use 0 for anything that should stay in place. This example lowers the right gripper by 5 cm and requests closing.
```json
{"left_arm": {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0}, "right_arm": {"x": 0, "y": 0, "z": -5, "roll": 0, "pitch": 0, "yaw": 0}, "left_gripper": {"width": 0}, "right_gripper": {"width": -1}}
```
