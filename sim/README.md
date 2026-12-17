# Python arm simulation

The simulation models the four positioning joints of the arm using Robotics Toolbox for Python and displays them in Matplotlib. The arm firmware uses the same geometry and angle conventions for Cartesian tip control.

## Run

For a fresh setup, install Python 3.12 and Pipenv, then use the lockfile to populate a Python 3.12 virtual environment. Robotics Toolbox may require a C/C++ toolchain, such as the Xcode Command Line Tools on macOS. The existing Pipfile declares Python 3.13, and the locked NumPy version officially supports Python through 3.12. [NumPy 1.26.4 release notes](https://numpy.org/doc/stable/release/1.26.4-notes.html)

Run these commands from the repository root.

```sh
python3.12 -m venv .venv
pipenv requirements | .venv/bin/python -m pip install -r /dev/stdin
.venv/bin/python sim/scripts/manual_control.py
```

The manual viewer opens a 3D window with four joint sliders. Use the following commands for the automated motion sequence and the model tests.

```sh
.venv/bin/python sim/scripts/automated_demo.py
.venv/bin/python sim/scripts/test_arm.py
```

With an existing working Pipenv environment, use `pipenv run python` in place of `.venv/bin/python`.

## Coordinate frame and joint signs

The world frame is right-handed. The XY plane is the floor at Z = 0, +Z is up, and the origin `(0, 0, 0)` is directly below the shared base yaw and shoulder pitch pivot at `(0, 0, 65)` mm. At zero yaw, forward is +X. A +90° yaw points forward along +Y. After yaw, the pitch plane contains the forward heading and +Z. Its positive rotation axis is the rotated local +Y.

Angles are ordered `[base_yaw, shoulder_pitch, elbow_1_pitch, elbow_2_pitch]`. The Python model accepts radians, and the viewer labels angles in degrees.

| Model joint | Pivot and axis | Zero and positive direction | Limits |
| --- | --- | --- | --- |
| J1, base yaw | Shoulder pivot, world +Z | 0° aligns the forward heading with +X. Positive yaw turns +X toward +Y, counterclockwise viewed from above. | ±120° |
| J2, shoulder pitch | Same pivot, local +Y after yaw | 0° points link 1 straight up. +90° points link 1 horizontally forward, and −90° points it horizontally backward. | ±90° |
| J3, first elbow | End of link 1, parallel to the shoulder pitch axis | 0° keeps link 2 in line with link 1. Positive pitch bends it in the same rotational sense as positive shoulder pitch, relative to link 1. | ±120° |
| J4, second elbow | End of link 2, parallel to the shoulder pitch axis | 0° keeps link 3 in line with link 2. Positive pitch adds to the shoulder and first elbow pitch, relative to link 2. | ±120° |

The chain runs shoulder → **101 mm upper arm** → first elbow → **95 mm forearm** → second elbow → **168 mm hand/tool link** → modeled tip. Fully extended reach is 364 mm measured from the shoulder pivot. The tip is a position reference for the rigid end of link 3. Wrist and gripper motion are outside this four-joint model.

| Example pose in degrees (J1, J2, J3, J4) | Tip XYZ in mm |
| --- | --- |
| `(0, 0, 0, 0)` | `(0, 0, 429)`, upright home |
| `(0, 90, 0, 0)` | `(364, 0, 65)`, forward at shoulder height |
| `(90, 90, 0, 0)` | `(0, 364, 65)`, forward after +90° yaw |
| `(0, 0, 90, 0)` | `(263, 0, 166)`, upper arm vertical and both distal links horizontal |

## Model and files

- [`model/robot_params.py`](model/robot_params.py) defines the geometry and joint limits.
- [`model/arm_model.py`](model/arm_model.py) contains the arm state and forward kinematics. The model clamps joint angles by default. Ground-plane checks report joints or the tip below Z = 0 in the resulting pose. [`model/constraints.py`](model/constraints.py)
- [`scripts/view_robot.py`](scripts/view_robot.py) provides the viewer and animation support. [`scripts/automated_demo.py`](scripts/automated_demo.py) contains the waypoint sequence, and [`scripts/test_arm.py`](scripts/test_arm.py) checks reference poses, constraints, and agreement between the two forward-kinematics calculations.

The [firmware kinematics guide](../src/arm/docs/Kinematics_README.md) gives the forward equations, inverse solve, and mapping from model joints to servo joint numbers.
