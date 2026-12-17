"""Export the host tests' actual RGB565 LCD frames as integer-scaled PNG previews."""
from pathlib import Path
import struct

from PIL import Image


ROOT = Path(__file__).resolve().parents[1]


def preview(filename, names, scale=3):
    width = 128 * len(names) + 4 * (len(names) - 1)
    sheet = Image.new("RGB", (width, 128), (3, 12, 22))
    for i, name in enumerate(names):
        path = ROOT / ".pio" / "host-tests" / ("page-" + name + ".rgb565")
        # The host writes the same native-endian uint16_t array sent to SPI.
        pixels = struct.unpack("=16384H", path.read_bytes())
        frame = Image.new("RGB", (128, 128))
        frame.putdata([((p >> 11) * 255 // 31, (p >> 5 & 63) * 255 // 63, (p & 31) * 255 // 31)
                       for p in pixels])
        sheet.paste(frame, (132 * i, 0))
    sheet.resize((width * scale, 128 * scale), Image.Resampling.NEAREST).save(ROOT / filename)


if __name__ == "__main__":
    preview("lcd-preview.png", ["info", "test", "direction"])
    preview("lcd-status.png", ["active", "zero", "wait"])
    preview("lcd-selftest.png", ["test", "calibrating", "calibrated"])
