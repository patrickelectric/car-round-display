# /// script
# requires-python = ">=3.11"
# dependencies = ["bleak>=1"]
# ///
"""Checks without the car: uv run test_logger.py"""

import asyncio
import io
import json

import obd_logger
from decode import decode, payloads, split
from obd_logger import ALLOWED, Adapter, listen_session, session


class FakeAdapter:
    """ELM327 that stops answering after some polling"""

    replies = {
        "0100": "SEARCHING...\r7E806410000180001\r7E906410080000000\r",
        "0120": "7E806412000002001\r",
        "0140": "7E806414000000010\r",
        "010C0D33": "7E8100841 0C1AF80D00\r7E8213364000000000000\r".replace(" ", ""),
        "01015C": "7E8074101000000005C\r",
        "03": "7E8064302010304A0\r",
        "020000": "7E80742000040000000\r",
        "0900": "7E806490040000000\r",
        "0902": "7E81014490201314731\r7E8214A433534343452\r7E82237323532333637\r",
    }

    def __init__(self):
        self.sent = []
        self.busy = False

    async def write_gatt_char(self, _, data):
        if data == b" ":
            assert self.sent[-1] == "ATMA" and self.busy
            self.answer(b"STOPPED\r\r>")
            return
        assert not self.busy, "Written before the prompt"
        assert data.endswith(b"\r") and data.count(b"\r") == 1
        self.busy = True
        self.sent.append(data[:-1].decode())
        if self.sent[-1] == "ATMA":
            full = self.sent.count("ATMA") == 1
            self.adapter.notify(None, bytearray(b"1A0112233\r"))
            if full:
                self.answer(b"BUFFER FULL\r\r>")
            return
        off = self.sent.count("010C0D33") > 3
        reply = self.replies.get(self.sent[-1], "NO DATA\r") if not off else "NO DATA\r"
        asyncio.get_running_loop().call_soon(self.answer, reply.encode() + b"\r>")

    def answer(self, reply):
        self.busy = False
        for n in range(0, len(reply), 20):  # Split as the default BLE MTU
            self.adapter.notify(None, bytearray(reply[n : n + 20]))


def test_whitelist():
    for service in range(0x100):
        allowed = service in (0x01, 0x02, 0x03, 0x06, 0x07, 0x09, 0x0A)
        for tail in ("", "00", "0000", "FF00", "000000", "FFFFFF"):
            assert allowed or not ALLOWED.fullmatch(f"{service:02X}{tail}")
    assert ALLOWED.fullmatch("010B0C0E0D4333")
    for command in ("", "0", "04", "010B0C0E0D43330F", "010B0", "060104", "0104\r04", "04\r", "0104\n", "010C1", "01 04", "0304",
                    "ATSH7E0", "ATCAF0", "ATPP00SV01", "STP33"):
        assert not ALLOWED.fullmatch(command), command


async def test_session():
    obd_logger.TIMEOUT_S = 0.1
    client, log = FakeAdapter(), io.StringIO()
    client.adapter = Adapter(client, log)
    await session(client.adapter)
    assert client.sent[0] == "ATZ"
    assert {"010C0D33", "01015C", "020200", "0902"} >= {
        c for c in client.sent if c[0] == "0" and len(c) > 2 and not c.endswith(("00", "20", "40"))
    }
    assert client.sent.count("010C0D33") == 4
    entries = [json.loads(line) for line in log.getvalue().splitlines()]
    assert [e["tx"] for e in entries[::2]] == client.sent
    assert all(e["rx"].endswith("\r>") for e in entries[1::2])

    sent = len(client.sent)
    try:
        await client.adapter.request("04")
        assert False, "04 was accepted"
    except ValueError:
        assert len(client.sent) == sent

    client.answer = lambda reply: None
    try:
        await client.adapter.request("0104")
        assert False, "No timeout"
    except TimeoutError:
        assert json.loads(log.getvalue().splitlines()[-1])["rx"] == ""


async def test_listen():
    obd_logger.LISTEN_S = 0.2
    client, log = FakeAdapter(), io.StringIO()
    client.adapter = Adapter(client, log)
    await listen_session(client.adapter)
    assert client.sent.count("ATMA") == 2  # Again after the full buffer
    assert not client.busy, "Still monitoring"
    assert log.getvalue().count("1A0112233") == 2


def test_decode():
    def values(reply):
        return [decode(p)[1] for _, p in payloads(reply)]

    assert values("7E804410C1AF8\r\r>") == [1726]
    assert values("7E803415C5A\r\r>") == [50]
    assert values("18DAF11003410D32\r\r>") == [50]
    assert values("7E805420C001AF8\r\r>") == [1726]
    assert values("7E8064302010304A0\r7E9024300\r\r>") == ["P0103 P04A0", "none"]
    grouped = "7E8100F410B300C0F48\r7E8210E870D00430045\r7E82233640000000000\r\r>"
    [(_, p)] = payloads(grouped)
    assert [decode(m)[1] for m in split(p)] == [48, 978, 3.5, 0, 27.059, 100]
    vin = "7E81014490201314731\r7E8214A433534343452\r7E82237323532333637\r\r>"
    assert values(vin) == ["1G1JC5444R7252367"]
    assert values(vin.replace("7E821", "7E823")) == []
    assert values("NO DATA\r\r>") == values("UNABLE TO CONNECT\r\r>") == []


if __name__ == "__main__":
    test_whitelist()
    test_decode()
    asyncio.run(test_session())
    asyncio.run(test_listen())
    print("ok")
