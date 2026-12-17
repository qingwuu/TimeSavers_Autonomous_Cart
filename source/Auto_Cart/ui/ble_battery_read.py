#!/usr/bin/env python3
"""Read one battery using the public Beken status-only protocol and emit NDJSON."""

import argparse
import asyncio
import json
import math
import struct
import sys
import time


def uuid(short_id):
    return f"0000{short_id}-0000-1000-8000-00805f9b34fb"


SERVICE = uuid("ffe0")
NOTIFY = uuid("ffe1")
QUERY = uuid("ffe2")
# Public Redodo/LiTime Beken implementations document this as a status query.
# https://github.com/mkeguy106/bmsmon/blob/main/CLAUDE.md#protocol-details
STATUS_QUERY = bytes.fromhex("00 00 04 01 13 55 aa 17")
STATUS_MARKER = bytes.fromhex("01 93 55 aa")


class StatusBuffer:
    def __init__(self):
        self.pending = bytearray()

    def feed(self, fragment):
        self.pending.extend(fragment)
        while True:
            marker = self.pending.find(STATUS_MARKER, 3)
            if marker < 0:
                self.pending[:] = self.pending[-6:]
                return None
            del self.pending[:marker - 3]
            size = self.pending[2] + 4
            if self.pending[:2] != b"\x00\x00" or size < 95:
                del self.pending[0]
                continue
            if len(self.pending) < size:
                return None
            packet = bytes(self.pending[:size])
            if (sum(packet[:-1]) & 0xff) == packet[-1]:
                del self.pending[:size]
                return packet
            del self.pending[0]


def parse_status(packet, source, cell_count=None):
    # Only called after the complete status frame and checksum have been validated.
    voltage_v = struct.unpack_from("<H", packet, 12)[0] / 1000
    current_a = struct.unpack_from("<i", packet, 48)[0] / 1000
    temperature_c = struct.unpack_from("<h", packet, 52)[0]
    remaining, full = struct.unpack_from("<HH", packet, 62)
    soc = struct.unpack_from("<H", packet, 90)[0]
    cells = [value / 1000 for value in struct.unpack_from("<16H", packet, 16)
             if 1500 <= value <= 5000]
    if (soc > 100 or len(cells) < 4 or (cell_count and len(cells) != cell_count)
            or not math.isclose(voltage_v, sum(cells), rel_tol=0.10, abs_tol=1.0)):
        raise ValueError("The status fields do not match the expected pack; verify the battery and cell count.")
    return {
        "source": f"BLE BMS · {source}",
        "observed_at": time.time(),
        "voltage_v": voltage_v,
        "current_a": current_a,
        "power_w": round(voltage_v * current_a, 2),
        "temperature_c": temperature_c if -60 <= temperature_c <= 130 else None,
        "remaining_ah": remaining / 100 if full and remaining <= full else None,
        "full_capacity_ah": full / 100 if full else None,
        "soc_pct": soc,
        "min_cell_v": min(cells),
        "max_cell_v": max(cells),
        "cell_count": len(cells),
        "cell_voltage_v": cells,
    }


async def discover(scanner, target):
    devices = await scanner.discover(timeout=8, return_adv=True)
    target = target.casefold()
    found = []
    for address, (device, advert) in devices.items():
        name = advert.local_name or device.name or "(unnamed)"
        if target in name.casefold() or target == address.casefold():
            found.append((device, name, advert.service_uuids))
    return found


async def run(options):
    from bleak import BleakClient, BleakScanner
    from bleak.exc import BleakError

    found = await discover(BleakScanner, options.target)
    if not found:
        raise ValueError("Battery not found. Check the Bluetooth name and whether the phone app still holds the connection.")
    if options.mode == "scan":
        for device, name, services in found:
            print(name, device.address, "advertised services:", ", ".join(services) or "(none)")
        return
    if len(found) != 1:
        raise ValueError("More than one device matches. Use the exact address shown by scan.")

    device, name, _ = found[0]
    async with BleakClient(device, timeout=12) as client:
        service = client.services.get_service(SERVICE)
        tx = service.get_characteristic(QUERY) if service else None
        rx = service.get_characteristic(NOTIFY) if service else None
        compatible = tx and rx and any(p in tx.properties for p in ("write", "write-without-response")) and "notify" in rx.properties
        if not compatible:
            raise ValueError("Expected Beken FFE0/FFE1/FFE2 characteristics are missing.")
        if options.mode == "inspect":
            print(f"{name} {device.address}: FFE0 present, FFE1 notify, FFE2 {', '.join(tx.properties)}")
            return

        frame = None
        assembler = StatusBuffer()

        def notified(_characteristic, payload):
            if frame is not None and not frame.done():
                packet = assembler.feed(payload)
                if packet is not None:
                    frame.set_result(packet)

        await client.start_notify(rx, notified)
        while client.is_connected:
            assembler.pending.clear()
            frame = asyncio.get_running_loop().create_future()
            await asyncio.wait_for(
                client.write_gatt_char(tx, STATUS_QUERY, response="write" in tx.properties), 6)
            try:
                packet = await asyncio.wait_for(frame, 6)
            except asyncio.TimeoutError as exc:
                raise BleakError("No complete, checksum-valid Beken status response.") from exc
            print(json.dumps(parse_status(packet, name, options.cells), allow_nan=False), flush=True)
            if options.mode == "once":
                return
            await asyncio.sleep(options.interval)
        raise BleakError("Battery disconnected.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("scan", "inspect", "once", "watch"))
    parser.add_argument("target", help="unique part of the advertised battery name or exact BLE address")
    parser.add_argument("--cells", type=int, choices=range(4, 17), metavar="4–16",
                        help="cell count confirmed in the phone app")
    parser.add_argument("--interval", type=float, default=2.0, help="seconds between watch readings")
    options = parser.parse_args()
    if not options.target.strip():
        parser.error("enter a battery name or address")
    if not math.isfinite(options.interval) or options.interval < 1.5:
        parser.error("interval must be at least 1.5 seconds")
    try:
        from bleak.exc import BleakError
    except ImportError:
        parser.exit(1, "Install bleak in the battery Python environment first.\n")
    try:
        asyncio.run(run(options))
    except KeyboardInterrupt:
        pass
    except (ValueError, BleakError, TimeoutError, OSError) as exc:
        parser.exit(1, f"BLE battery: {exc}\n")


if __name__ == "__main__":
    main()
