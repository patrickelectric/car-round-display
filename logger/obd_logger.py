# /// script
# requires-python = ">=3.11"
# dependencies = ["bleak>=1"]
# ///
"""Log every request and raw reply of the OBD adapter, read-only

uv run obd_logger.py         Poll the supported PIDs
uv run obd_logger.py listen  Log the CAN frames on the bus, without requests
"""

import asyncio
import json
import re
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError

from decode import SIZES, payloads

NAME = "IOS-Vlink"
CHARACTERISTIC = "bef8d6c9-9c21-4c9e-b632-bd58c1009f9f"
TIMEOUT_S = 30  # The automatic protocol search takes several seconds
LISTEN_S = 20
# MAP, rpm, timing, speed, load and barometric pressure, polled between the others
FAST = ("010B", "010C", "010E", "010D", "0143", "0133")

# The only requests that can reach the car. Never add 04 (clears the DTCs),
# 08 (actuates parts) or anything outside of the OBD modes. Never add ATCAF0,
# it sends the bytes as they are and 0104 becomes the service 04.
ALLOWED = re.compile(
    r"ATZ|ATE0|ATL0|ATS0|ATH1|ATSP0"  # Adapter setup
    r"|ATI|ATRV|ATDP|ATDPN"  # Adapter information
    r"|ATSP6|ATCSM1|ATMA"  # Silent CAN monitor, 11 bit 500k
    r"|01([0-9A-F]{2}){1,6}"  # Current data, up to 6 PIDs
    r"|0[69][0-9A-F]{2}"  # Monitor results and vehicle info
    r"|02[0-9A-F]{2}00"  # Freeze frame 0
    r"|03|07|0A"  # Stored, pending and permanent DTCs
)


class Adapter:
    def __init__(self, client, log):
        self.client = client
        self.log = log
        self.reply = bytearray()
        self.prompt = asyncio.Event()
        self.live = False

    def notify(self, _, data):
        self.reply += data
        if self.live:
            self.write_log(rx=data.decode("latin-1"))
        if b">" in data:
            self.prompt.set()

    def write_log(self, **entry):
        time = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        self.log.write(json.dumps({"time": time, **entry}) + "\n")

    async def request(self, command):
        """The only place that sends commands to the adapter.

        A busy ELM327 drops characters, 0104 could turn into 04. Without the
        prompt the timeout ends the session, nothing else can be sent.
        """
        if not ALLOWED.fullmatch(command):
            raise ValueError(f"{command!r} is not a read-only request")
        self.reply.clear()
        self.prompt.clear()
        self.write_log(tx=command)
        try:
            await self.client.write_gatt_char(CHARACTERISTIC, command.encode() + b"\r")
            await asyncio.wait_for(self.prompt.wait(), TIMEOUT_S)
        finally:
            reply = self.reply.decode("latin-1")
            self.write_log(rx=reply)
        return reply

    async def listen(self, seconds):
        """Log the frames as they arrive, the adapter stops when its buffer is full"""
        self.reply.clear()
        self.prompt.clear()
        self.write_log(tx="ATMA")
        self.live = True
        try:
            await self.client.write_gatt_char(CHARACTERISTIC, b"ATMA\r")
            await asyncio.wait_for(self.prompt.wait(), seconds)
        except TimeoutError:
            pass
        finally:
            if not self.prompt.is_set():
                # Any character stops it, a space is ignored if it already did
                await self.client.write_gatt_char(CHARACTERISTIC, b" ")
                await asyncio.wait_for(self.prompt.wait(), TIMEOUT_S)
            self.live = False
        return self.reply.decode("latin-1")

    async def supported(self, mode):
        """Supported PIDs of a mode, from the bitmaps of all the ECUs"""
        frame = "00" if mode == 0x02 else ""
        pids = set()
        for base in range(0x00, 0xE0, 0x20):
            if base and base not in pids:
                break
            for _, p in payloads(await self.request(f"{mode:02X}{base:02X}{frame}")):
                if p[:2] == bytes([mode + 0x40, base]):
                    bitmap = int.from_bytes(p[-4:], "big")
                    pids |= {base + n + 1 for n in range(32) if bitmap >> (31 - n) & 1}
        return [f"{mode:02X}{pid:02X}{frame}" for pid in sorted(pids) if pid % 0x20]


def group(pids):
    """Requests of up to 6 PIDs, alone when the size of the reply is not known"""
    known = [pid[2:] for pid in pids if int(pid[2:], 16) in SIZES]
    groups = ["01" + "".join(known[n : n + 6]) for n in range(0, len(known), 6)]
    return groups + [pid for pid in pids if pid[2:] not in known]


async def setup(adapter, protocol):
    await adapter.request("ATZ")
    await asyncio.sleep(1)  # Anything late from the reset is dropped
    for command in ("ATE0", "ATL0", "ATS0", "ATH1", protocol, "ATI", "ATRV"):
        await adapter.request(command)


async def listen_session(adapter):
    await setup(adapter, "ATSP6")
    # Without this, a silent bus and a bad connection look the same
    print("0100:", (await adapter.request("0100")).split())
    print("Silent monitor:", (await adapter.request("ATCSM1")).split())
    loop = asyncio.get_running_loop()
    end = loop.time() + LISTEN_S
    lines = Counter()
    runs = 0
    while (left := end - loop.time()) > 0:
        runs += 1
        lines.update(re.findall(r"[^\r\n>]+", await adapter.listen(left)))
    print(f"{lines.total()} lines, {len(lines)} different, in {runs} runs")
    for line, count in lines.most_common(20):
        print(count, line)


async def session(adapter):
    await setup(adapter, "ATSP0")

    poll = await adapter.supported(0x01)
    if not poll:
        sys.exit("No ECU answered, is the ignition on?")
    print(f"{len(poll)} PIDs supported: {' '.join(poll)}")

    for command in ("ATDP", "ATDPN", "03", "07", "0A"):
        await adapter.request(command)
    for mode in (0x02, 0x06, 0x09):
        for command in await adapter.supported(mode):
            await adapter.request(command)

    fast = group([pid for pid in FAST if pid in poll])
    slow = group([pid for pid in poll if pid not in FAST])
    print("Polling, Ctrl-C to stop")
    answered = True
    while answered:  # Polling a car that is off would drain the battery
        answered = False
        for command in slow:
            for request in (*fast, command):
                answered |= bool(payloads(await adapter.request(request)))
        await adapter.request("ATRV")
    print("The ECU stopped answering")


async def main(run):
    print(f"Searching for {NAME}, the display must be off")
    device = await BleakScanner.find_device_by_name(NAME, timeout=20)
    if device is None:
        sys.exit(f"{NAME} not found")
    logs = Path(__file__).parent / "logs"
    logs.mkdir(exist_ok=True)
    path = logs / f"{datetime.now():%Y%m%d-%H%M%S}.jsonl"
    async with BleakClient(device) as client:
        # Line buffered, a crash does not lose what was received
        with path.open("x", buffering=1, encoding="utf-8") as log:
            print(f"Logging to {path}")
            adapter = Adapter(client, log)
            await client.start_notify(CHARACTERISTIC, adapter.notify)
            await run(adapter)


if __name__ == "__main__":
    if sys.argv[1:] not in ([], ["listen"]):
        sys.exit(__doc__)
    try:
        asyncio.run(main(listen_session if sys.argv[1:] else session))
    except KeyboardInterrupt:
        print("\nStopped")
    except TimeoutError:
        sys.exit(f"No reply in {TIMEOUT_S} s, disconnected")
    except BleakError as error:
        sys.exit(f"Bluetooth error: {error}")
