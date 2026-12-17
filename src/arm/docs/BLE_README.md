# Bluetooth control protocol

The arm Pico W is the BLE peripheral, advertising as **ArmCtrl** on service `0xFFF0`. The [Mac app](../../mac-app/README.md) and [handheld remote](../../remote_control/README.md) are centrals. The arm supports two simultaneous connections and tracks one control owner by connection handle. The full service UUID is `0000FFF0-0000-1000-8000-00805F9B34FB`. The characteristic UUIDs replace `FFF0` in that UUID with `FFF1` through `FFF4`.

## GATT service `0xFFF0`

| Characteristic | Access | Payload |
| --- | --- | --- |
| `0xFFF1` Control Point | Write with response | `[0x01]` take control, `[0x02]` release control, `[0x03, 0x00]` select joint mode, `[0x03, 0x01]` select Cartesian mode. |
| `0xFFF2` Owner Status | Read | One byte, `0x01` if the requesting connection owns control or `0x00` otherwise. |
| `0xFFF3` Joint Targets | Write with or without response | Six signed little-endian `int16` values (12 bytes), J1–J6 in 0.1° units. |
| `0xFFF4` Cartesian Targets | Write with or without response | Three signed little-endian `int16` values (6 bytes), X/Y/Z in millimeters in the [simulation frame](Kinematics_README.md). |

## Command sequence

1. **Connect and discover.** Find `0xFFF0` and its four characteristics.
2. **Take control.** Write the byte `01` to `0xFFF1` and read `0xFFF2` to verify ownership. The latest successful claim takes over immediately, keeping the previous mode and commanded pose until the owner sends a new command. Poll owner status to detect a later handoff. Each connection gets its own yes/no result.
3. **Select mode.** Write `03 00` for joint mode or `03 01` for Cartesian mode to `0xFFF1`. Use the write response to sequence the first target. Only the owner can switch modes. Entering Cartesian mode seeds the solver from the current joint targets.
4. **Send targets.** In joint mode, `0xFFF3` sets all six joints and XYZ writes have no motion effect. In Cartesian mode, `0xFFF4` sets the tip target and the solver drives J3–J6. Send a full six-value packet to `0xFFF3` for wrist and gripper adjustments. Only its J1 and J2 fields apply in that mode.
5. **Release or disconnect.** Write `02` to give up control while staying connected. Owner release or owner disconnect queues joint mode and commands 0° on all six joints. Disconnecting a non-owner leaves control as it was. Ownership has no inactivity timeout and the protocol requires no pairing or authentication.

## Packet encoding and responses

- **Joint payload** uses real joint order, starting at servo ID 1 and ending at ID 6. Multiply each logical angle in degrees by 10 and round to a signed integer. J1 at −12.5° with J2–J6 at 0° is `83 FF 00 00 00 00 00 00 00 00 00 00`. The logical limits are −120° to +10° for J1, ±90° for J5, and ±120° for J2, J3, J4, and J6.
- **Cartesian payload** uses whole millimeters from the world origin, with signed values in X, Y, Z order. `(-100, 0, 350)` mm is `9C FF 00 00 5E 01`. Both clients expose X and Y from −364 to +364 mm and Z from 0 to 429 mm. Those are input ranges. The firmware’s [inverse kinematics](Kinematics_README.md#inverse-kinematics) determines the resulting pose.
- **Write responses** acknowledge GATT handling. Owner writes with the wrong target length return an invalid-length error. Non-owner target writes return success before payload validation and have no motion effect. Non-owner release and mode writes return insufficient authorization. Set-mode requires exactly two bytes and rejects unsupported mode values. Take and release use single-byte payloads, with any trailing bytes ignored by the firmware. Use a single write with offset zero per payload.

The core 1 BLE handler queues events for core 0. Core 0 coalesces pending updates by target type, applies them before a mode change, and discards them at a reset. A successful target write provides no pose or motion-completion feedback. The only control-status read is ownership.

The Mac normally sends targets without response when supported and checks CoreBluetooth backpressure. The handheld uses writes with response and sequences one GATT operation at a time. Both poll owner status about every 0.5 seconds.

See [`arm_control_service.gatt`](../src/ble/arm_control_service.gatt) for the service definition and [`arm_ble_interface.c`](../src/ble/arm_ble_interface.c) for command handling.
