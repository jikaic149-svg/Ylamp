from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from debug import verify_can_config_table


class DebugAuditTests(unittest.TestCase):
    def test_can_config_compares_only_the_real_pointer_by_symbol(self):
        layout = {"config_size": 28, "config_bus": 4}
        bus1, relocated_bus1, bus2 = 0x20000010, 0x20000030, 0x20000050

        def symbols(offset, hfdcan1):
            return {
                "g_motor_can_config": (0x08000000 + offset, 5 * 28, ".rodata"),
                "hfdcan1": (hfdcan1, 4, ".bss"),
                "hfdcan2": (bus2, 4, ".bss"),
            }

        # A non-pointer word deliberately looks like a valid handle.
        old = struct.pack("<IIHHfffI", bus2, bus1, 1, 17, 12.5, 30., 10., 0) * 5
        new = b"\0" * 8 + old.replace(struct.pack("<I", bus1), struct.pack("<I", relocated_bus1))

        def verify(image):
            verify_can_config_table(old, image, symbols(0, bus1), symbols(8, relocated_bus1),
                                    layout=layout)

        verify(new)
        for offset, fmt, value, message in (
            (8 + 28 + 8, "<H", 2, "axis 2 non-pointer field bytes changed"),
            (8 + 28 + 4, "<I", bus2, "axis 2 bus changed: hfdcan1 -> hfdcan2"),
        ):
            with self.subTest(message=message):
                modified = bytearray(new)
                struct.pack_into(fmt, modified, offset, value)
                with self.assertRaisesRegex(ValueError, message):
                    verify(modified)
