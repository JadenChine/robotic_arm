# Handheld arm remote

The handheld controller runs MicroPython on a separate Pico W. It scans for **ArmCtrl**, connects over Bluetooth Low Energy, and shares the [arm’s control protocol](../arm/docs/BLE_README.md) with the Mac app.

## Install

1. Hold **BOOTSEL** while connecting the **remote** Pico W to USB. Copy the UF2 from the [Pico W MicroPython download page](https://micropython.org/download/RPI_PICO_W/) to the **RPI-RP2** drive.
2. Use a MicroPython file tool such as [Thonny](https://thonny.org/) to save the six files below to the root of the remote Pico’s filesystem. Keep their names and capitalization.

   | File | Purpose |
   | --- | --- |
   | [`main.py`](main.py) | Starts the remote on boot |
   | [`controller.py`](controller.py) | Input mapping, control modes, and target state |
   | [`arm_ble.py`](arm_ble.py) | Scanning, GATT discovery, and command transport |
   | [`controller_kinematics.py`](controller_kinematics.py) | Local pose estimates for mode transitions |
   | [`controller_ui.py`](controller_ui.py) | LCD status and target display |
   | [`LCD.py`](LCD.py) | SPI display driver |

3. Reset the remote with the arm Pico powered. The remote boots into joint mode and waits for you to take control. `OLD_controller_code.py` is the earlier standalone prototype.

## Use

| Control | Action |
| --- | --- |
| B1 | Switch between joint and Cartesian modes while in control. |
| B2 | Take or release control. |
| B3, hold | Center the targets. Use this in joint mode to establish a known commanded pose after taking control. |
| B4 | Pause or resume the connection. Holding B4 during startup starts the remote paused. |
| D1–D6 | In joint mode, move J1–J6 by 3° per click. In Cartesian mode, D1–D3 move X/Y/Z by 6 mm per click, D4–D5 adjust J1/J2, and D6 is unused. |

[`controller.py`](controller.py) defines the encoder GPIO pairs and button pins. Encoder and button inputs use pull-ups with switches to ground. [`LCD.py`](LCD.py) defines the display’s SPI and control pins.

The remote waits for confirmed ownership and mode before applying dial input. It sends changed targets at intervals of at least 50 ms and estimates the pose from commands it has sent. The firmware performs the actual Cartesian solve.
