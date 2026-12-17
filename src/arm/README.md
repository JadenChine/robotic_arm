# Arm firmware

The arm’s Pico W receives Bluetooth Low Energy (BLE) commands from the Mac app or the handheld remote and drives six HiWonder servos. See the [project README](../../README.md#program-the-arms-pico-w) for the build and BOOTSEL flashing steps.

## Control and source layout

- [`src/ble/`](src/ble/) runs on core 1, advertises as **ArmCtrl**, tracks ownership, and queues mode, target, and reset events. The [BLE protocol](docs/BLE_README.md) defines the packets shared by both controllers.
- [`main.c`](main.c) handles those events on core 0 and keeps six logical joint targets in RAM in 0.1° units. A 20 Hz timer marks ticks due. The main loop sends changed outputs with a two-count deadband and a 120 ms move time.
- [`src/kinematics/`](src/kinematics/) converts Cartesian XYZ targets into the four positioning joint angles. Wrist and gripper stay under separate joint control. See the [kinematics guide](docs/Kinematics_README.md) for the joint mapping and solver behavior.
- [`src/hal/`](src/hal/) exposes a shared C servo API. [`src/drivers/`](src/drivers/) builds and parses the two UART protocols, and [`src/platform/`](src/platform/) owns Pico pin configuration and buffered UART transport.

The arm starts in joint mode and commands all six logical angles to 0°. Owner release or disconnect also returns it to joint mode and commands this pose.

### From logical joint angle to servo command

Joint mode applies the six incoming logical angles in servo ID order. In Cartesian mode, the firmware solves XYZ in the simulation frame, with the shoulder pivot at `(0, 0, 65)` mm. Model yaw, shoulder pitch, first elbow, and second elbow map to real J6, J5, J4, and J3 respectively. The most recent valid solution stays in effect if a new XYZ solve fails. The joint packet still supplies J1 and J2 for wrist and gripper.

For either mode, the output loop clamps each logical angle, applies the joint’s direction and offset from `g_joint_configs`, clamps again, and maps the calibrated angle to raw position. Calibrated −120°, 0°, and +120° map to 0, 500, and 1000. Real J4 reverses at this output stage, so a positive logical first-elbow target decreases its raw servo position. See the [shared joint signs and forward equations](docs/Kinematics_README.md#forward-kinematics).

## Servo hardware

Both backends use UART0 with TX on GP0 (header pin 1) and RX on GP1 (header pin 2). Check which hardware is connected before flashing.

| Backend | UART and hardware |
| --- | --- |
| **Direct servo bus** | Firmware default. 115200 baud, 8N1, with active-high TX and RX buffer enables on GP2 and GP3. Host-tested, pending verification on the physical servo chain. [Direct servo packet reference](docs/Hiwonder_Bus_Servo_Communication_Protocol.md) |
| **xArm controller board** | Hardware-validated path. 9600 baud, 8N1. Cross Pico TX/RX to the controller’s RX/TX and share ground. Verify the controller’s TX level is compatible with Pico RX. The controller drives the daisy chain. [Controller packet reference](docs/Hiwonder_Servo_Controller_Communication_Protocol.md) |

To build for the xArm controller board, set `SERVO_BUS_DEFAULT_BACKEND` to `1u` in [`servo_platform_config.h`](src/platform/servo_platform_config.h), then rebuild and flash. The default configuration picks the matching baud rate. Code that overrides only the backend after loading the defaults should also set `config.baud_rate = 0` to select the new backend’s default baud.

### Direct bus buffer wiring

The pin numbers below are for the five-pin DBV/SOT-23 packages.

| Pin | TX buffer (SN74AHCT1G126, 5 V) | RX buffer (SN74LVC1G126, 3.3 V) |
| --- | --- | --- |
| 1 (OE) | Pico GP2 (header pin 4) | Pico GP3 (header pin 5) |
| 2 (A) | Pico GP0 (header pin 1) | Shared servo data bus |
| 3 (GND) | Common ground | Common ground |
| 4 (Y) | Shared servo data bus | Pico GP1 (header pin 2) |
| 5 (VCC) | Regulated 5 V | Pico 3V3(OUT), header pin 36 |

The servo data line joins the TX output and RX input. The design uses a 10 kΩ pull-up to 5 V on the bus, 10 kΩ pull-downs on both OE pins, 10 kΩ pull-ups to 3.3 V on Pico RX and the TX buffer input, and 100 nF supply decoupling at each buffer. Share ground between the Pico, buffers, and servo supply. The motor supply is separate from the regulated 5 V logic rail. [Pico pinout](https://datasheets.raspberrypi.com/pico/Pico-R3-A4-Pinout.pdf) · [TX buffer datasheet](https://www.ti.com/lit/ds/symlink/sn74ahct1g126.pdf) · [RX buffer datasheet](https://www.ti.com/lit/ds/symlink/sn74lvc1g126.pdf)

At startup both buffers are disabled until UART is ready. For each packet, firmware disables RX, enables TX through the final stop bit, and immediately returns to listening to preserve fast replies. A direct multi-joint update sends one addressed move per changed joint. The controller-board backend sends a single group packet. Use broadcast ID discovery with one servo connected to avoid colliding replies.

### Status LEDs

| GPIO (header pin) | Color | Meaning |
| --- | --- | --- |
| GP17 (22) | Yellow | Heartbeat, toggles every 500 ms. |
| GP18 (24) | Green | Pico firmware has started. |
| GP19 (25) | Blue | Ownership status: slow blink when idle, 1.5 seconds of fast blinking during a change, and solid when owned. |
| GP20 (26) | Blue | Joint mode, including startup and after a reset to the centered pose. |
| GP21 (27) | Blue | Cartesian mode. |

## Flash helper, logs, and tests

After configuring `src/arm/build`, run `src/arm/scripts/build_and_flash.sh` from the repository root to build and flash with `picotool`. Install `picocom` and add `--connect` to open the USB serial monitor after flashing. For boot diagnostics and control messages on their own, run `src/arm/scripts/serial_connect.sh`. The monitor opens the first matching serial device, so leave just the arm Pico connected over USB when using it.

Run the host regression tests with CMake and a host C/C++ compiler. They cover UART turnaround, both packet backends, and Cartesian kinematics with no Pico attached.

```sh
cmake -S src/arm/tests -B /tmp/robotic-arm-uart-tests
cmake --build /tmp/robotic-arm-uart-tests
ctest --test-dir /tmp/robotic-arm-uart-tests --output-on-failure
```
