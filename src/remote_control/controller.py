"""Pico W arm remote. Run controller.run() from the REPL or from main.py."""

import machine
import micropython
from struct import pack
from time import sleep_ms, ticks_add, ticks_diff, ticks_ms

from arm_ble import (
    ArmLink, CARTESIAN_TARGET, CONTROL, INSUFFICIENT_AUTHORIZATION, JOINT_TARGET,
    OWNER, RELEASE_CONTROL, SET_MODE, TAKE_CONTROL,
)
from controller_kinematics import (
    HOME_POSE, HOME_TIP, clamp, joints_from_pose, pose_from_joints, solve_tip, tip_position,
)

# Dial order is physical. Each row gives (A GPIO, B GPIO, direction, edges per click).
# Set direction to -1 to reverse a dial. Set edges per click to match its detents.
# The remote's encoder common terminals are wired to ground.
ENCODER_PULL = machine.Pin.PULL_UP
ENCODERS = (
    (27, 28, 1, 4),
    (22, 26, 1, 4),
    (20, 21, 1, 4),
    (18, 19, 1, 4),
    (16, 17, 1, 4),
    (14, 15, 1, 4),
)
JOINT_DIALS = ("J1", "J2", "J3", "J4", "J5", "J6")
CARTESIAN_DIALS = ("X", "Y", "Z", "J1", "J2", None)
JOINT_STEP_DECI_DEGREES = 30
CARTESIAN_STEP_MM = 6

# Button order is physical. Each row gives (GPIO, pressed level, tap, hold).
# The push switches also close to ground, so a press reads 0 with a pull-up.
# Actions are "mode", "ownership", "center", "connection", or None.
BUTTONS = (
    (8, 0, "mode", None),
    (9, 0, "ownership", None),
    (10, 0, None, "center"),
    (11, 0, "connection", None),
)
DEBOUNCE_MS = 25
HOLD_MS = 700

ARM_NAME = "ArmCtrl"
ARM_ADDRESS = None  # Optional bytes address, e.g. b"\xc0\x11\x22\x33\x44\x55".
OWNER_POLL_MS = 500
TARGET_INTERVAL_MS = 50
DISPLAY_INTERVAL_MS = 100

JOINT, CARTESIAN = 0, 1
JOINT_LIMITS = ((-1200, 100), (-1200, 1200), (-1200, 1200),
                (-1200, 1200), (-900, 900), (-1200, 1200))
XYZ_LIMITS = ((-364, 364), (-364, 364), (0, 429))
HOME_JOINTS = (0, 0, 0, 0, 0, 0)
QUADRATURE = (0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0)


class Encoder:
    def __init__(self, a, b, direction, edges_per_click):
        if direction not in (-1, 1) or not 1 <= edges_per_click <= 4:
            raise ValueError("Expected encoder direction +/-1 and 1-4 edges per click")
        self._a = machine.Pin(a, machine.Pin.IN, ENCODER_PULL)
        self._b = machine.Pin(b, machine.Pin.IN, ENCODER_PULL)
        self._direction = direction
        self._edges_per_click = edges_per_click
        self._previous = self._edges = self._clicks = 0

    def enable(self):
        self._previous = (self._a.value() << 1) | self._b.value()
        self._edges = self._clicks = 0
        trigger = machine.Pin.IRQ_RISING | machine.Pin.IRQ_FALLING
        handler = self._edge
        self._a.irq(handler, trigger, hard=True)
        self._b.irq(handler, trigger, hard=True)

    def _edge(self, _pin):
        # Hard IRQ. Only read pins and update small pre-existing integers.
        current = (self._a.value() << 1) | self._b.value()
        previous = self._previous
        self._previous = current
        if (previous ^ current) == 3:
            self._edges = 0
            return
        self._edges += QUADRATURE[(previous << 2) | current]
        if abs(self._edges) == self._edges_per_click:
            self._clicks += 1 if self._edges > 0 else -1
            self._edges = 0

    def read(self):
        irq = machine.disable_irq()
        clicks = self._clicks
        self._clicks = 0
        machine.enable_irq(irq)
        return clicks * self._direction

    def disable(self):
        self._a.irq(handler=None)
        self._b.irq(handler=None)


class Button:
    def __init__(self, gpio, pressed_level, tap, hold):
        pull = machine.Pin.PULL_DOWN if pressed_level else machine.Pin.PULL_UP
        self._pin = machine.Pin(gpio, machine.Pin.IN, pull)
        self._pressed_level = pressed_level
        self.tap = tap
        self.hold = hold
        self._raw = self._pressed = self._pin.value() == pressed_level
        self._changed_at = ticks_ms()
        # A button held through boot must be released before its first action.
        self._pressed_at = None

    @property
    def pressed(self):
        return self._pressed

    def poll(self, now):
        pressed = self._pin.value() == self._pressed_level
        if pressed != self._raw:
            self._raw = pressed
            self._changed_at = now
        if pressed != self._pressed and ticks_diff(now, self._changed_at) >= DEBOUNCE_MS:
            self._pressed = pressed
            if pressed:
                self._pressed_at = now
                if self.hold is None:
                    return self.tap
            else:
                was_pressed = self._pressed_at is not None
                self._pressed_at = None
                if was_pressed and self.hold is not None:
                    return self.tap
        if (
            self.hold is not None and self._pressed_at is not None and self._raw
            and ticks_diff(now, self._pressed_at) >= HOLD_MS
        ):
            self._pressed_at = None
            return self.hold
        return None


class Controller:
    def __init__(self, link, now, enabled=True):
        self.link = link
        self.enabled = enabled
        self._was_ready = False
        self._pending = None
        self._intent = None
        self._poll_at = now
        self._send_at = now
        self._last_target = CARTESIAN_TARGET
        self._reset_motion()
        self.link.set_enabled(enabled, now)

    def _reset_motion(self):
        self.owner = False
        self.note = ""
        self.mode = JOINT
        self._verify_claim = False
        self._mode_confirmed = False
        self._pose_known = False
        self._ik_holding = False
        self._pose = HOME_POSE
        self._sent_joints = HOME_JOINTS
        self._sent_xyz = HOME_TIP
        self.joints = list(HOME_JOINTS)
        self.xyz = list(HOME_TIP)
        self._force_joint = self._force_xyz = False

    @property
    def motion_enabled(self):
        return self.link.ready and self.owner and self._mode_confirmed and self._intent is None

    @property
    def ownership(self):
        if self._intent == "disconnect":
            return "Disconnecting"
        if self._verify_claim or (self._pending and self._pending[0] == "take"):
            return "Taking control"
        if self.owner:
            return "In control"
        return "Standby" if self.link.ready else ""

    @property
    def message(self):
        if self.link.error:
            return self.link.error
        if self.note:
            return self.note
        if self.owner and not self._pose_known:
            return "Pose unknown. Center in Joint mode to establish home."
        if self.owner and self.mode == CARTESIAN and self._ik_holding:
            return "Local estimate is holding at the last reachable pose."
        return ""

    def press(self, action, now):
        if action == "connection":
            if self.enabled:
                self._intent = "disconnect"
            else:
                self.enabled = True
                self.note = ""
                self.link.set_enabled(True, now)
        elif self._intent is None and self.link.ready:
            if action == "ownership":
                operation = self._pending[0] if self._pending else None
                if not self._verify_claim and operation not in ("take", "release"):
                    self._intent = "release" if self.owner else "take"
                    self.note = ""
            elif action in ("mode", "center") and self.motion_enabled:
                self._intent = action

    def turn(self, index, clicks):
        if not clicks or not self.motion_enabled:
            return
        dial_map = JOINT_DIALS if self.mode == JOINT else CARTESIAN_DIALS
        role = dial_map[index]
        if role is None:
            return
        if role in ("X", "Y", "Z"):
            axis = "XYZ".index(role)
            self.xyz[axis] = clamp(
                self.xyz[axis] + clicks * CARTESIAN_STEP_MM, *XYZ_LIMITS[axis]
            )
        else:
            joint = int(role[1]) - 1
            self.joints[joint] = clamp(
                self.joints[joint] + clicks * JOINT_STEP_DECI_DEGREES, *JOINT_LIMITS[joint]
            )
        self.note = ""

    def _center(self):
        self.note = ""
        self.joints[:] = HOME_JOINTS
        self._force_joint = True
        if self.mode == CARTESIAN:
            self.xyz[:] = HOME_TIP
            self._force_xyz = True

    def _apply_mode(self, mode):
        self.note = ""
        if mode == CARTESIAN:
            self._pose = pose_from_joints(self._sent_joints)
            tip = tip_position(self._pose)
            self._sent_xyz = tuple(clamp(value, *limits) for value, limits in zip(tip, XYZ_LIMITS))
            self.xyz[:] = self._sent_xyz
        elif self.mode == CARTESIAN:
            self._sent_joints = joints_from_pose(self._pose, self._sent_joints[:2])
            self.note = "Joint targets seeded from the estimated pose."
        self.joints[:] = self._sent_joints
        self._force_joint = self._force_xyz = False
        self._ik_holding = False
        self.mode = mode
        self._mode_confirmed = True

    def _finish(self, result, now):
        operation, value = self._pending
        self._pending = None
        status, owner_value = result
        if operation == "disconnect":
            self._pause(now)
        elif status == INSUFFICIENT_AUTHORIZATION and operation in ("mode", "release"):
            self._reset_motion()
            self.note = "Control transferred"
            self._poll_at = now
        elif status or (operation in ("owner", "verify") and owner_value is None):
            self._reset_motion()
            if self._intent != "disconnect":
                self._intent = None
            self.link.recover(now, "Arm rejected %s" % operation)
        elif operation == "take":
            self._verify_claim = True
        elif operation in ("owner", "verify"):
            self._verify_claim = False
            if operation == "verify" and owner_value:
                print("[remote] Control granted")
            elif not owner_value:
                if self.owner or operation == "verify":
                    previously_owned = self.owner
                    self._reset_motion()
                    self.note = "Control transferred" if previously_owned else "Control claim failed"
            self.owner = bool(owner_value)
            self._poll_at = ticks_add(now, OWNER_POLL_MS)
        elif operation == "release":
            self._reset_motion()
            self._poll_at = now
            print("[remote] Control released")
        elif operation == "mode":
            self._apply_mode(value)
            print("[remote] Mode confirmed:", "Cartesian" if value == CARTESIAN else "Joint")
        elif operation == "joints":
            self._sent_joints = value
            if self.mode == JOINT:
                self._pose = pose_from_joints(value)
                self._pose_known = True
        elif operation == "xyz":
            self._sent_xyz = value
            estimated = solve_tip(value, self._pose)
            self._ik_holding = estimated is self._pose
            self._pose = estimated

    def _pause(self, now):
        self.enabled = False
        self._intent = None
        self._reset_motion()
        self.link.set_enabled(False, now)

    def _request(self, now, operation, characteristic, payload=None, value=None):
        if self.link.request(now, characteristic, payload):
            self._pending = (operation, value)

    def _set_mode(self, now, mode):
        self._mode_confirmed = False
        self._request(now, "mode", CONTROL, bytes((SET_MODE, mode)), mode)

    def _send_targets(self, now):
        joints = tuple(self.joints)
        xyz = tuple(self.xyz)
        joint_dirty = self._force_joint or joints != self._sent_joints
        xyz_dirty = self.mode == CARTESIAN and (self._force_xyz or xyz != self._sent_xyz)
        if joint_dirty and (not xyz_dirty or self._last_target == CARTESIAN_TARGET):
            self._request(now, "joints", JOINT_TARGET, pack("<6h", *joints), joints)
            self._force_joint = False
            self._last_target = JOINT_TARGET
        elif xyz_dirty:
            self._request(now, "xyz", CARTESIAN_TARGET, pack("<3h", *xyz), xyz)
            self._force_xyz = False
            self._last_target = CARTESIAN_TARGET
        else:
            return
        self._send_at = ticks_add(now, TARGET_INTERVAL_MS)

    def tick(self, now):
        result = self.link.tick(now)
        if not self.link.ready and self._was_ready:
            self._reset_motion()
            self._pending = None
            if self._intent != "disconnect":
                self._intent = None
        elif self.link.ready and not self._was_ready:
            self._poll_at = now
        self._was_ready = self.link.ready
        if result is not None and self._pending is not None:
            self._finish(result, now)
        if self._pending is not None:
            return

        intent = self._intent
        if intent == "disconnect":
            if self.link.ready and self.owner:
                self._request(now, "disconnect", CONTROL, RELEASE_CONTROL)
            else:
                self._pause(now)
            return
        if not self.link.ready:
            return

        self._intent = None
        if intent == "take":
            print("[remote] Requesting control")
            self._request(now, "take", CONTROL, TAKE_CONTROL)
        elif intent == "release":
            self._request(now, "release", CONTROL, RELEASE_CONTROL)
        elif self._verify_claim:
            self._request(now, "verify", OWNER)
        elif self.owner and (intent == "mode" or not self._mode_confirmed):
            mode = 1 - self.mode if intent == "mode" else self.mode
            self._set_mode(now, mode)
        else:
            if intent == "center":
                self._center()
            if ticks_diff(now, self._poll_at) >= 0:
                self._request(now, "owner", OWNER)
            elif self.motion_enabled and ticks_diff(now, self._send_at) >= 0:
                self._send_targets(now)


def _button_hints():
    labels = {
        "mode": "Joint / Cartesian",
        "ownership": "Take / release control",
        "center": "Center",
        "connection": "Pause / resume",
    }
    hints = []
    for index, (_, _, tap, hold) in enumerate(BUTTONS, 1):
        parts = []
        if tap:
            parts.append(labels[tap])
        if hold:
            parts.append("Hold " + labels[hold])
        hints.append("B%d  %s" % (index, " / ".join(parts)))
    return hints


def run():
    print("[remote] Loading LCD driver")
    from controller_ui import ControllerUI

    joint_roles = ("J1", "J2", "J3", "J4", "J5", "J6")
    if len(ENCODERS) != 6 or set(JOINT_DIALS) != set(joint_roles) or len(JOINT_DIALS) != 6:
        raise ValueError("Configure six encoders and one dial per joint")
    if len(CARTESIAN_DIALS) != 6 or set(CARTESIAN_DIALS) != {"X", "Y", "Z", "J1", "J2", None}:
        raise ValueError("Configure one Cartesian dial per axis and wrist joint")
    if len(BUTTONS) > 6:
        raise ValueError("The display supports up to six buttons")

    ui = ControllerUI(_button_hints())
    ui.show_connection("Starting inputs")
    print("[remote] LCD ready. Starting inputs.")
    micropython.alloc_emergency_exception_buf(100)
    encoders = [Encoder(*config) for config in ENCODERS]
    buttons = [Button(*config) for config in BUTTONS]
    # Hold the connection button during power-up to isolate the LCD and radio.
    start_paused = any(
        button.pressed and "connection" in (button.tap, button.hold)
        for button in buttons
    )

    now = ticks_ms()
    link = ArmLink(ARM_NAME, ARM_ADDRESS)
    controller = Controller(link, now, enabled=not start_paused)
    connection = link.status if start_paused else "Starting Bluetooth"
    ui.render(connection, controller.ownership, False, JOINT_DIALS,
              controller.joints, controller.xyz, controller.message)
    print("[remote]", connection)
    display_at = ticks_ms()
    encoders_enabled = False
    try:
        while True:
            now = ticks_ms()
            for button in buttons:
                action = button.poll(now)
                if action is not None:
                    controller.press(action, now)
            controller.tick(now)

            # Encoder movements are discarded until we own a confirmed mode.
            motion_enabled = controller.motion_enabled
            if motion_enabled != encoders_enabled:
                for encoder in encoders:
                    if motion_enabled:
                        encoder.enable()
                    else:
                        encoder.disable()
                encoders_enabled = motion_enabled
            if motion_enabled:
                for index, encoder in enumerate(encoders):
                    controller.turn(index, encoder.read())

            if ticks_diff(now, display_at) >= 0:
                cartesian = controller.mode == CARTESIAN
                ui.render(
                    link.status, controller.ownership, cartesian,
                    CARTESIAN_DIALS if cartesian else JOINT_DIALS,
                    controller.joints, controller.xyz, controller.message,
                )
                display_at = ticks_add(now, DISPLAY_INTERVAL_MS)
            sleep_ms(5)
    finally:
        for encoder in encoders:
            encoder.disable()
        link.close(ticks_ms())


if __name__ == "__main__":
    run()
