"""tools/fw_ram.py: the static-RAM floor under every firmware image (#454)."""
import os
import subprocess
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

# The lines of an ESP-IDF 5.4 map that count, with the look-alikes around them.
MAP = """
Memory Configuration

Name             Origin             Length             Attributes
iram0_0_seg      0x40080000         0x00020000         xr
dram0_0_seg      0x3ffb0000         0x0002c200         rw

                0x{heap:08x}                        _heap_start = _heap_low_start
                0x00000000                        _sram1_iram_len = (_iram_end > _sram1_iram_start)?(_iram_end):0x0
                0x400983d0                        _coredump_iram_end = ABSOLUTE (.)
                0x{iram:08x}                        _iram_end = ABSOLUTE (.)
                0x{heap:08x}                        _heap_low_start = ABSOLUTE (.)
"""


def run(tmp_path, dram_left, iram_left, floor=8192, text=MAP):
    (tmp_path / "bimo_firmware.map").write_text(
        text.format(heap=0x3FFB0000 + 0x2C200 - dram_left, iram=0x40080000 + 0x20000 - iram_left))
    return subprocess.run([sys.executable, os.path.join(ROOT, "tools", "fw_ram.py"), "--floor", str(floor),
                           str(tmp_path)], capture_output=True, text=True)


def test_reports_what_is_left(tmp_path):
    r = run(tmp_path, 8192, 31792)
    assert r.returncode == 0, r.stderr
    assert "static DRAM 8192 B left of 180736, IRAM 31792 B left of 131072" in r.stdout


@pytest.mark.parametrize("dram,iram,region", [(8191, 31792, "dram0_0_seg"), (9000, 100, "iram0_0_seg")])
def test_fails_under_the_floor(tmp_path, dram, iram, region):
    r = run(tmp_path, dram, iram)
    assert r.returncode == 1
    assert region in r.stderr


def test_a_map_it_cannot_read_fails(tmp_path):
    assert run(tmp_path, 9000, 9000, text=MAP.replace("_heap_low_start = ABS", "_other = ABS")).returncode == 1
    assert subprocess.run([sys.executable, os.path.join(ROOT, "tools", "fw_ram.py"), str(tmp_path / "none")],
                          capture_output=True).returncode == 1
