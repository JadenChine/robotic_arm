"""MicroPython BLE central for the arm's existing FFF0 GATT service."""

from bluetooth import BLE, UUID
from time import ticks_add, ticks_diff, ticks_ms

CONTROL, OWNER, JOINT_TARGET, CARTESIAN_TARGET = range(4)
TAKE_CONTROL = b"\x01"
RELEASE_CONTROL = b"\x02"
SET_MODE = 0x03 
INSUFFICIENT_AUTHORIZATION = 0x08

_SCAN_RESULT = 5
_SCAN_DONE = 6
_PERIPHERAL_CONNECT = 7
_PERIPHERAL_DISCONNECT = 8
_SERVICE_RESULT = 9
_SERVICE_DONE = 10
_CHARACTERISTIC_RESULT = 11
_CHARACTERISTIC_DONE = 12
_READ_RESULT = 15
_READ_DONE = 16
_WRITE_DONE = 17

_SERVICE_UUID = 0xFFF0
_UUIDS = tuple(
    (UUID(number), UUID("%08x-0000-1000-8000-00805f9b34fb" % number))
    for number in range(_SERVICE_UUID, _SERVICE_UUID + 5)
)
_REQUIRED_PROPERTIES = (0x08, 0x02, 0x08, 0x08)  # Write, read, write, write.
_CONNECTABLE_ADVERTISEMENTS = (0x00, 0x01)
_SCAN_MS = 4000
_CONNECT_MS = 6000
_GATT_MS = 2500
_RETRY_MS = 1000


def _advertises_arm(payload, name):
    service_found = False
    name_found = name is None
    offset = 0
    while offset < len(payload):
        length = payload[offset]
        end = offset + 1 + length
        if length == 0 or end > len(payload):
            break
        field = payload[offset + 1]
        first = offset + 2
        if field in (0x02, 0x03):
            for index in range(first, end - 1, 2):
                if payload[index] == 0xF0 and payload[index + 1] == 0xFF:
                    service_found = True
        elif field in (0x08, 0x09) and name is not None:
            name_found = bytes(payload[first:end]) == name
        offset = end
    return service_found and name_found


class ArmLink:
    def __init__(self, name, address=None):
        self._ble = BLE()
        self._ble.irq(self._irq)
        self._name = name.encode() if name else None
        self._address = address
        self._events = []
        self._state = "idle"
        self._enabled = False
        self._deadline = None
        self._retry_at = None
        self._candidate = None
        self._connection = None
        self._service = None
        self._handles = [None] * 4
        self._request = None
        self._owner_reply = None
        self.error = ""

    @property
    def ready(self):
        return self._state == "ready"

    @property
    def status(self):
        if not self._enabled:
            return "Bluetooth paused"
        return {
            "idle": "Waiting to scan",
            "scan": "Scanning for arm",
            "connect": "Connecting",
            "service": "Finding arm service",
            "characteristics": "Finding controls",
            "ready": "Connected",
        }[self._state]

    def set_enabled(self, enabled, now):
        self._enabled = enabled
        self.error = ""
        if enabled:
            self._retry_at = now
        else:
            self._reset(now)

    def _idle(self, now):
        self._state = "idle"
        self._deadline = None
        self._retry_at = ticks_add(now, _RETRY_MS)
        self._candidate = None
        self._connection = None
        self._service = None
        self._handles = [None] * 4
        self._request = None
        self._owner_reply = None

    def _reset(self, now):
        self._idle(now)
        try:
            if self._ble.active():
                self._ble.active(False)
        finally:
            self._events.clear()
            self._retry_at = ticks_add(ticks_ms(), _RETRY_MS)

    def close(self, now):
        self.set_enabled(False, now)

    def recover(self, now, message):
        if message != self.error:
            print("[remote] Bluetooth:", message)
        self.error = message
        self._reset(now)

    def _start_scan(self):
        if not self._ble.active():
            print("[remote] Starting Bluetooth radio")
            self._ble.active(True)
            print("[remote] Bluetooth radio ready")
        self._candidate = None
        self._state = "scan"
        # Radio startup is synchronous and can take longer than a scan.
        self._deadline = ticks_add(ticks_ms(), _SCAN_MS + 1000)
        self._ble.gap_scan(_SCAN_MS, 60000, 30000, False)

    def _start_connect(self, now):
        print("[remote] Connecting to arm")
        self._state = "connect"
        self._deadline = ticks_add(now, _CONNECT_MS)
        self._ble.gap_scan(None)
        address_type, address = self._candidate
        self._ble.gap_connect(address_type, address, 4000)

    def _irq(self, event, data):
        if event == _SCAN_RESULT:
            if self._state != "scan" or self._candidate is not None:
                return
            address_type, address, adv_type, _, payload = data
            if adv_type in _CONNECTABLE_ADVERTISEMENTS and _advertises_arm(payload, self._name):
                address = bytes(address)
                if self._address is None or address == self._address:
                    self._candidate = (address_type, address)
            return

        # The BLE stack reuses its event buffers. Keep only data we own.
        if event == _PERIPHERAL_CONNECT:
            self._events.append((event, (data[0], data[1], bytes(data[2]))))
        elif event == _SERVICE_RESULT and data[3] in _UUIDS[0]:
            self._events.append((event, (data[0], data[1], data[2])))
        elif event == _CHARACTERISTIC_RESULT:
            for index in range(4):
                if data[4] in _UUIDS[index + 1]:
                    self._events.append((event, (data[0], index, data[2], data[3])))
                    break
        elif event == _READ_RESULT:
            owner = data[2]
            value = owner[0] if len(owner) == 1 and owner[0] in (0, 1) else None
            self._events.append((event, (data[0], data[1], value)))
        elif event == _PERIPHERAL_DISCONNECT:
            self._events.append((event, (data[0],)))
        elif event in (_SCAN_DONE, _SERVICE_DONE,
                       _CHARACTERISTIC_DONE, _READ_DONE, _WRITE_DONE):
            # The callback tuple itself is also reused on some MicroPython ports.
            self._events.append((event, tuple(item for item in data)))

    def _handle_event(self, now, event, data):
        if event == _SCAN_DONE:
            if self._state == "scan" and self._candidate is None:
                self._idle(now)
            return
        if event == _PERIPHERAL_CONNECT and self._state == "connect":
            handle, address_type, address = data
            if (address_type, address) == self._candidate and handle <= 0x0EFF:
                self._connection = handle
                self._state = "service"
                self._deadline = ticks_add(now, _GATT_MS)
                self._ble.gattc_discover_services(handle)
            return
        if event == _PERIPHERAL_DISCONNECT:
            if data[0] == self._connection or self._state == "connect":
                self._idle(now)
            return
        if self._connection is None or data[0] != self._connection:
            return

        if event == _SERVICE_RESULT and self._state == "service":
            self._service = (data[1], data[2])
        elif event == _SERVICE_DONE and self._state == "service":
            if data[1] or self._service is None:
                raise OSError("Arm service unavailable")
            self._state = "characteristics"
            self._deadline = ticks_add(now, _GATT_MS)
            self._ble.gattc_discover_characteristics(self._connection, *self._service)
        elif event == _CHARACTERISTIC_RESULT and self._state == "characteristics":
            _, index, handle, properties = data
            if properties & _REQUIRED_PROPERTIES[index]:
                self._handles[index] = handle
        elif event == _CHARACTERISTIC_DONE and self._state == "characteristics":
            if data[1] or None in self._handles:
                raise OSError("Arm controls unavailable")
            self._deadline = None
            self._state = "ready"
            self.error = ""
            print("[remote] Arm controls ready")
        elif self._request is not None and event in (_READ_RESULT, _READ_DONE, _WRITE_DONE):
            characteristic = self._request
            if data[1] != self._handles[characteristic]:
                return
            if event == _READ_RESULT:
                self._owner_reply = data[2]
            elif event == (_READ_DONE if characteristic == OWNER else _WRITE_DONE):
                self._request = self._deadline = None
                return data[2], self._owner_reply

    def tick(self, now):
        """Advance Bluetooth and return (ATT status, owner reply) on completion."""
        result = None
        try:
            while self._events:
                event, data = self._events.pop(0)
                completed = self._handle_event(now, event, data)
                if completed is not None:
                    result = completed
            if self._deadline is not None and ticks_diff(now, self._deadline) >= 0:
                raise OSError("Bluetooth operation timed out")
            if self._state == "scan" and self._candidate is not None:
                self._start_connect(now)
            elif self._enabled and self._state == "idle" and ticks_diff(now, self._retry_at) >= 0:
                self._start_scan()
        except OSError as error:
            self.recover(now, str(error))
        return result if self.ready else None

    def request(self, now, characteristic, payload=None):
        """Start one acknowledged operation. Discovery supplies the value handles."""
        if not self.ready or self._request is not None:
            return False
        self._request = characteristic
        self._owner_reply = None
        self._deadline = ticks_add(now, _GATT_MS)
        handle = self._handles[characteristic]
        try:
            if characteristic == OWNER:
                self._ble.gattc_read(self._connection, handle)
            else:
                self._ble.gattc_write(self._connection, handle, payload, 1)
        except OSError as error:
            self.recover(now, str(error))
            return False
        return True
