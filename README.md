# SD403_Sp26_05 Robotic Arm

This senior design project controls a six-joint robotic arm. The Mac app and the handheld remote send commands over Bluetooth Low Energy (BLE) to the arm’s Pico W. The Python simulation runs on its own and models the four joints that position the tip.

## Run the simulation

The simulation is the quickest way to try the project without hardware. Follow the [simulation setup](sim/README.md#run) to install dependencies, then open the interactive 3D viewer from the repository root.

```sh
.venv/bin/python sim/scripts/manual_control.py
```

The simulation guide also lists the automated demo and model tests.

## Program the arm’s Pico W

Install CMake, a build tool such as Make or Ninja, Python 3, the Arm GNU toolchain (`arm-none-eabi-gcc` and `arm-none-eabi-g++`), and `picotool`. Run these commands from the repository root.

```sh
git submodule update --init --recursive src/pico-sdk
cmake -S src/arm -B src/arm/build -DPICO_BOARD=pico_w
cmake --build src/arm/build
```

Hold **BOOTSEL** while plugging the arm’s Pico W into USB, then copy `src/arm/build/robotic_arm.uf2` to the **RPI-RP2** drive. The board restarts and advertises as **ArmCtrl**.

The build defaults to the **buffered direct servo bus**. For the **xArm controller board** used in hardware testing, select the controller backend before building. The [firmware guide](src/arm/README.md#servo-hardware) identifies the setting and wiring for both paths. The arm commands its centered pose at startup.

## Run the Mac app

On macOS 13 or later with Swift 5.10 or later, start the app from the repository root.

```sh
swift run --package-path src/mac-app
```

Allow Bluetooth access, connect to **ArmCtrl**, and select **Take Control**. Use the joint sliders or select **Cartesian Control** to move the tip in X, Y, and Z. See the [Mac app guide](src/mac-app/README.md) for the controls.

## Set up the handheld remote

Use a separate Pico W. Flash the [Pico W MicroPython firmware](https://micropython.org/download/RPI_PICO_W/), copy the six active Python files from [`src/remote_control/`](src/remote_control/README.md#install) to the board, then reset it. It runs `main.py` at startup and looks for **ArmCtrl**. Press **B2** to take control.

## Where things are stored

| Location | What’s there |
| --- | --- |
| [`sim/model/`](sim/model/) and [`sim/scripts/`](sim/scripts/) | Arm dimensions and limits in `robot_params.py`, the kinematics model and constraints, plus the viewer, demo waypoints, and tests. |
| [`src/arm/`](src/arm/README.md) | Pico W firmware. `main.c` holds the control loop and joint calibration, `src/platform/servo_platform_config.h` holds the hardware defaults, and `docs/` holds the protocol references. |
| [`src/mac-app/`](src/mac-app/README.md) | SwiftUI and CoreBluetooth sources in `src/`. Swift build products are stored in `.build/` within this directory. |
| [`src/remote_control/`](src/remote_control/README.md) | MicroPython sources, with button and dial assignments in `controller.py`. The copied scripts live on the remote’s flash filesystem. |
| [`src/flowcharts/`](src/flowcharts/) | Software flowcharts and an annotated repository tree. Open the HTML files locally in a browser. |

Live joint and XYZ targets are held in memory during operation. The controllers use target-based pose estimates, and the simulation generates its motion from the scripts. There is no project database or recorded-run dataset. The arm build uses the Pico SDK submodule at `src/pico-sdk/`. The `src/HiBusServo/` submodule is a reference library.
