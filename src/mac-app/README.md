# macOS arm controller

This SwiftUI app controls the physical arm over Bluetooth Low Energy. It offers six joint sliders or an XYZ tip target with separate wrist and gripper controls.

## Run

Use macOS 13 or later and Xcode or the Xcode Command Line Tools with Swift 5.10 or later. Start the app from the repository root.

```sh
swift run --package-path src/mac-app
```

1. Turn on Bluetooth and allow access when macOS prompts you. Check **System Settings → Privacy & Security → Bluetooth** if access is denied.
2. Power the arm’s Pico W, then select **Connect** next to **ArmCtrl**. Use **Scan** if needed.
3. Select **Take Control**. After confirming the mode, the app sends the displayed targets, so the arm can move immediately.
4. Select **Cartesian Control** for XYZ in millimeters or **Joint Control** for individual angles. **Release** relinquishes ownership and the arm commands its centered pose. **Disconnect** closes the Bluetooth connection.

## How it works

- [`ContentView.swift`](src/ContentView.swift) renders the controls and holds the slider values.
- [`BLEManager.swift`](src/BLEManager.swift) is the CoreBluetooth central. It scans for service `0xFFF0`, connects to the selected peripheral, then discovers `0xFFF1` through `0xFFF4`. The connection shows **Connected and ready** once all four characteristics have been found.
- [`ArmKinematics.swift`](src/ArmKinematics.swift) estimates the tip or joint pose for mode transitions. The arm firmware solves the physical motion, and the app displays commanded values.

## Bluetooth commands

**Take Control** writes `01` to `0xFFF1` with response. Once that write succeeds, the app reads ownership from `0xFFF2` and writes the selected mode to `0xFFF1` (`03 00` for joint or `03 01` for Cartesian). The successful mode-write callback attempts to send the current active targets. Ownership is polled every 0.5 seconds to update the UI and gate routine slider sends. **Disconnect** attempts a release before closing the link.

Joint writes to `0xFFF3` carry six little-endian signed 16-bit values in real joint order and 0.1° units. Cartesian writes to `0xFFF4` carry three values in the same encoding, in X/Y/Z order and whole millimeters. In Cartesian mode the app still sends all six fields of the joint packet for wrist and gripper adjustments. The arm applies only J1 and J2 from that packet. [Shared BLE packet reference](../arm/docs/BLE_README.md)

The app keeps the latest pending value for each target packet and attempts sends on a 60 Hz timer. It prefers writes without response when there is capacity. When the characteristic supports only acknowledged writes, the app waits for the previous write to finish before sending the next packet to that characteristic.
