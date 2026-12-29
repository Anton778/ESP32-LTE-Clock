# SPDX-License-Identifier: GPL-3.0-only
"""Merge the ESP32 images at their actual addresses. Run after pio run."""
from hashlib import sha256
import os
from pathlib import Path
import struct
import subprocess
import sys

project = Path(__file__).resolve().parents[1]
build = project / '.pio' / 'build' / 'esp32'
core = Path(os.environ.get('PLATFORMIO_CORE_DIR', Path.home() / '.platformio'))
packages = Path(os.environ.get('PLATFORMIO_PACKAGES_DIR', core / 'packages'))
tool = packages / 'tool-esptoolpy' / 'esptool.py'
ota = packages / 'framework-arduinoespressif32' / 'tools' / 'partitions' / 'boot_app0.bin'
images = [(0x1000, build / 'bootloader.bin'), (0x8000, build / 'partitions.bin'),
          (0xe000, ota), (0x10000, build / 'firmware.bin')]
out = Path(sys.argv[1]) if len(sys.argv) > 1 else build / 'LTE-Clock-ESP32-v1.2.0.bin'
table = (build / 'partitions.bin').read_bytes()
expected = [(1, 2, 0x9000, 0x5000, b'nvs'), (1, 0, 0xe000, 0x2000, b'otadata'),
            (0, 16, 0x10000, 0x140000, b'app0'), (1, 0x40, 0x150000, 0x2a0000, b'nightlog'),
            (1, 3, 0x3f0000, 0x10000, b'coredump')]
for i, entry in enumerate(expected):
    magic, kind, sub, start, size, name, flags = struct.unpack_from('<HBBII16sI', table, i*32)
    if magic != 0x50aa or flags or (kind, sub, start, size, name.rstrip(b'\0')) != entry:
        sys.exit('Wrong partition layout, rebuild with partitions.csv')
if out.exists():
    sys.exit('Output exists. Choose a new output filename.')
cmd = [sys.executable, str(tool), '--chip', 'esp32', 'merge_bin', '-o', str(out),
       '--flash_mode', 'dio', '--flash_freq', '40m', '--flash_size', '4MB']
for address, path in images:
    cmd.extend([hex(address), str(path)])
subprocess.run(cmd, check=True)
data = out.read_bytes()
end = 0
for addr, path in images:
    binary = path.read_bytes()
    if addr < end or data[end:addr] != b'\xff'*(addr-end):
        sys.exit('Invalid padding before ' + path.name)
    end = addr + len(binary)
    if data[addr:end] != binary:
        sys.exit('Mismatch at ' + hex(addr) + ' (' + path.name + ')')
    if addr in (0x1000, 0x10000):
        if binary[0] != 0xe9 or binary[23] != 1 or sha256(binary[:-32]).digest() != binary[-32:]:
            sys.exit('Invalid ESP image: ' + path.name)
if data[0x1002:0x1004] != bytes([2,0x20]) or end != len(data) or end > 0x150000:
    sys.exit('Invalid boot configuration or size')
print(f'{out.name}   {len(data)} bytes   0x0   SHA-256 {sha256(data).hexdigest()}')
