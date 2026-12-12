"""Read and verify the EL057TD1 waveform region via UC8159 DAM on a Pi 4."""

import argparse
import hashlib
import mmap
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import time


FLASH_CS, PANEL_CS, MISO, MOSI, SCK, BUSY, RESET, DC = 7, 8, 9, 10, 11, 23, 24, 25
PINS = "7,8,9,10,11,23,24,25"
GPSET0, GPCLR0, GPLEV0 = 0x1C, 0x28, 0x34
HALF_PERIOD_NS = 12_000
LUT_SIZE = 25_031
BLOCK_SIZE = 512

ANCHORS = {
    0x0054B0: bytes.fromhex("01 00 00 11 00 00 00 00"),
    0x0061A8: bytes.fromhex("01 02 06 0E 16 20 28 30 3C 46 78"),
    0x006400: bytes.fromhex("23"),
}


def pinctrl(*args):
    subprocess.run(["pinctrl", "set", *map(str, args)], check=True)


def pause_half_period():
    end = time.perf_counter_ns() + HALF_PERIOD_NS
    while time.perf_counter_ns() < end:
        pass


class Bus:
    def __init__(self, registers):
        self.registers = registers

    def drive(self, pin, high):
        struct.pack_into("<I", self.registers, GPSET0 if high else GPCLR0, 1 << pin)

    def high(self, pin):
        return bool(struct.unpack_from("<I", self.registers, GPLEV0)[0] & (1 << pin))

    def send(self, data):
        for value in data:
            for shift in range(7, -1, -1):
                self.drive(MOSI, (value >> shift) & 1)
                pause_half_period()
                self.drive(SCK, True)
                pause_half_period()
                self.drive(SCK, False)

    def receive(self, count):
        result = bytearray()
        for _ in range(count):
            value = 0
            for _ in range(8):
                pause_half_period()
                self.drive(SCK, True)
                pause_half_period()
                value = (value << 1) | self.high(MISO)
                self.drive(SCK, False)
            result.append(value)
        return bytes(result)

    def set_dam(self, enabled):
        pinctrl(MOSI, "op", "dl")
        self.drive(DC, False)
        self.drive(PANEL_CS, False)
        try:
            self.send(bytes((0x65,)))
            self.drive(DC, True)
            self.send(bytes((int(enabled),)))
        finally:
            self.drive(PANEL_CS, True)

    def read_flash(self, address, count):
        pinctrl(MOSI, "op", "dl")
        self.drive(FLASH_CS, False)
        try:
            self.send(bytes((0x03,)) + address.to_bytes(3, "big"))
            pinctrl(MOSI, "ip", "pn")
            return self.receive(count)
        finally:
            self.drive(FLASH_CS, True)

    def reset(self):
        pinctrl(FLASH_CS, "op", "dh")
        pinctrl(PANEL_CS, "op", "dh")
        pinctrl(f"{MISO},{MOSI},{BUSY}", "ip", "pn")
        pinctrl(f"{SCK},{DC},{RESET}", "op", "dl")
        time.sleep(0.020)
        self.drive(RESET, True)
        time.sleep(0.030)
        deadline = time.monotonic() + 1.0
        while not self.high(BUSY):
            if time.monotonic() >= deadline:
                raise RuntimeError("BUSY stayed low. No read commands sent.")
            time.sleep(0.005)


def verify_anchors(bus):
    for address, expected in ANCHORS.items():
        actual = bus.read_flash(address, len(expected))
        print(f"0x{address:06X}: {actual.hex(' ').upper()}", flush=True)
        if actual != expected:
            raise RuntimeError(
                f"Readback differs at 0x{address:06X}. "
                f"Expected {expected.hex(' ').upper()}. No dump saved."
            )


def read_lut(bus):
    return b"".join(
        bus.read_flash(address, min(BLOCK_SIZE, LUT_SIZE - address))
        for address in range(0, LUT_SIZE, BLOCK_SIZE)
    )


def run(bus, check_only):
    bus.reset()
    bus.set_dam(True)
    try:
        verify_anchors(bus)
        if check_only:
            print("Known bytes match. Check-only mode complete.")
            return None
        first = read_lut(bus)
        print(f"Pass 1: {len(first)} bytes", flush=True)
        second = read_lut(bus)
        print(f"Pass 2: {len(second)} bytes", flush=True)
        if first != second:
            differing = next(i for i, pair in enumerate(zip(first, second)) if pair[0] != pair[1])
            raise RuntimeError(f"Two reads differ at 0x{differing:06X}. No dump saved.")
        for address, expected in ANCHORS.items():
            if address < LUT_SIZE and first[address:address + len(expected)] != expected:
                raise RuntimeError(f"Dump differs from known bytes at 0x{address:06X}.")
        return first
    finally:
        bus.set_dam(False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-only", action="store_true", help="Read only the known bytes")
    parser.add_argument("--output-dir", type=Path, default=Path.cwd())
    args = parser.parse_args()

    if b"brcm,bcm2711\0" not in Path("/proc/device-tree/compatible").read_bytes():
        raise SystemExit("This script requires a BCM2711 Raspberry Pi.")
    if not args.output_dir.is_dir():
        raise SystemExit(f"Output directory does not exist: {args.output_dir}")

    fd = os.open("/dev/gpiomem", os.O_RDWR | os.O_SYNC)
    try:
        with mmap.mmap(fd, 4096, flags=mmap.MAP_SHARED,
                       prot=mmap.PROT_READ | mmap.PROT_WRITE) as registers:
            try:
                data = run(Bus(registers), args.check_only)
            finally:
                pinctrl(PINS, "ip", "pn")
    finally:
        os.close(fd)

    if data is not None:
        folder = Path(tempfile.mkdtemp(prefix="EL057TD1_LUT_", dir=args.output_dir))
        path = folder / "EL057TD1_U1_LUT.bin"
        path.write_bytes(data)
        if os.geteuid() == 0 and "SUDO_UID" in os.environ and "SUDO_GID" in os.environ:
            uid, gid = int(os.environ["SUDO_UID"]), int(os.environ["SUDO_GID"])
            os.chown(path, uid, gid)
            os.chown(folder, uid, gid)
        print(f"Saved: {path}")
        print(f"SHA-256: {hashlib.sha256(data).hexdigest()}")


if __name__ == "__main__":
    main()
