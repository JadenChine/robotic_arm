"""480 x 320 LCD layout for the Pico remote."""

import LCD


class ControllerUI:
    def __init__(self, button_hints):
        self._background = LCD.RGB(8, 16, 25)
        self._text = LCD.RGB(234, 242, 250)
        self._muted = LCD.RGB(155, 177, 197)
        self._accent = LCD.RGB(89, 219, 198)
        self._warning = LCD.RGB(255, 193, 100)
        self._fields = {}

        print("[remote] LCD reset")
        LCD.Init()
        print("[remote] LCD clear")
        LCD.Clear(self._background)
        print("[remote] Drawing title and button labels")
        self._field("Arm remote", 12, 8, 14, self._text, large=True)
        for index, hint in enumerate(button_hints):
            x = 12 + (index % 2) * 240
            y = 264 + (index // 2) * 18
            self._field(hint, x, y, 28, self._muted)

    def _field(self, text, x, y, width, color, large=False):
        # Opaque, padded fields erase old digits. Unchanged fields cost no SPI writes.
        text = text[:width]
        key = (x, y)
        appearance = (text, color)
        old_text, old_color = self._fields.get(key, ("", None))
        if (old_text, old_color) == appearance:
            return
        self._fields[key] = appearance
        length = max(len(old_text), len(text))
        text += " " * (length - len(text))
        if color == old_color:
            old_text += " " * (length - len(old_text))
            start = 0
            while start < length and old_text[start] == text[start]:
                start += 1
            end = length
            while end > start and old_text[end - 1] == text[end - 1]:
                end -= 1
            text = text[start:end]
            x += start * (16 if large else 8)
        if not text:
            return
        draw = LCD.Text2 if large else LCD.Text
        draw(text, x, y, color, self._background)

    def show_connection(self, connection):
        self._field(connection, 12, 48, 28, self._muted)

    def render(self, connection, ownership, cartesian, dial_map, joints, xyz, message):
        self.show_connection(connection)
        color = self._accent if ownership == "In control" else self._muted
        self._field(ownership, 252, 48, 27, color)
        title = "Cartesian targets" if cartesian else "Joint targets"
        self._field(title, 12, 74, 28, self._accent, large=True)

        for index, role in enumerate(dial_map):
            x = 12 + (index % 3) * 156
            y = 120 + (index // 3) * 58
            label, value = self._dial_value(role, joints, xyz)
            if label:
                label = "D%d  %s" % (index + 1, label)
            self._field(label, x, y, 17, self._muted)
            self._field(value, x, y + 17, 9, self._text, large=True)

        self._field(message, 12, 241, 57, self._warning)

    @staticmethod
    def _dial_value(role, joints, xyz):
        if role is None:
            return "", ""
        if role in ("X", "Y", "Z"):
            return role + " (mm)", "%d" % xyz["XYZ".index(role)]
        return "Joint %s (deg)" % role[1], "%+.1f" % (joints[int(role[1]) - 1] / 10)
