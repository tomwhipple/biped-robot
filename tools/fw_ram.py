"""Static RAM left in an ESP32 image, read from its linker map.

    python3 tools/fw_ram.py build/firmware-v6arkneel-powerlite [more build dirs or .map files]
    python3 tools/fw_ram.py --floor 8192 <build dir>     # exit 1 below the floor

`make firmware` runs it with the floor (FW_RAM_FLOOR, mk/firmware.mk) on every
image it builds, so an image that still links, but with almost no room left,
fails the gate instead of the next small change.

What it measures: .data + .bss against the linker's dram0_0_seg (180736 B on
the ESP32: the ROM keeps the rest of the DRAM until the app runs), and the code
in iram0_0_seg. That is link-time room. The heap at run time is another
question: it gets what .bss leaves of this region plus ~110 KB the linker
cannot use, so a static byte freed is a heap byte gained; `rec` on
the robot prints what is really free.
"""
import argparse
import pathlib
import re
import sys

# region: the symbol that marks the end of what the linker placed in it
REGIONS = {"dram0_0_seg": "_heap_low_start", "iram0_0_seg": "_iram_end"}


def read_map(text):
    """{region: (used, length)} of an ESP-IDF ESP32 linker map."""
    out = {}
    for region, symbol in REGIONS.items():
        mem = re.search(rf"^{region}\s+(0x[0-9a-f]+)\s+(0x[0-9a-f]+)", text, re.M)
        end = re.search(rf"^\s+(0x[0-9a-f]+)\s+{symbol} = ", text, re.M)
        if not mem or not end:
            raise ValueError(f"no {region} or no {symbol} in the map")
        origin, length = int(mem[1], 16), int(mem[2], 16)
        used = int(end[1], 16) - origin
        if not 0 < used <= length:
            raise ValueError(f"{symbol} is outside {region}")
        out[region] = (used, length)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("image", nargs="+", type=pathlib.Path, help="a build directory, or a .map file")
    ap.add_argument("--floor", type=int, default=0, help="fail when fewer bytes are left in either region")
    args = ap.parse_args(argv)
    rc = 0
    for path in args.image:
        name = path
        if path.is_dir():
            path = path / "bimo_firmware.map"
        try:
            regions = read_map(path.read_text(errors="replace"))
        except (OSError, ValueError) as e:
            print(f"fw_ram: {path}: {e}", file=sys.stderr)
            rc = 1
            continue
        print(f"{name}: " + ", ".join(
            f"{label} {length - used} B left of {length}"
            for label, (used, length) in zip(("static DRAM", "IRAM"), regions.values())))
        for region, (used, length) in regions.items():
            if length - used < args.floor:
                print(f"fw_ram: {name}: {length - used} B left in {region}, under the floor of {args.floor} B. "
                      "The image links, but the next small change may not. Free some: the largest symbols are in "
                      "`xtensa-esp32-elf-nm -SC --size-sort <image>.elf`", file=sys.stderr)
                rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main())
