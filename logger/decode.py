"""Decode a log from obd_logger.py to CSV: uv run decode.py logs/FILE.jsonl > out.csv"""

import csv
import json
import re
import sys


def word(d):
    return d[0] << 8 | d[1]


def percent(d):
    return d[0] * 100 / 255


def trim(d):
    return d[0] * 100 / 128 - 100


def temperature(d):
    return d[0] - 40


def ratio(d):
    return word(d) * 2 / 65536


def catalyst(d):
    return word(d) / 10 - 40


# SAE J1979 mode 01 and 02, other PIDs are kept as hex
PIDS = {
    0x04: ("Engine load", "%", percent),
    0x05: ("Coolant temperature", "°C", temperature),
    0x06: ("Short term fuel trim bank 1", "%", trim),
    0x07: ("Long term fuel trim bank 1", "%", trim),
    0x08: ("Short term fuel trim bank 2", "%", trim),
    0x09: ("Long term fuel trim bank 2", "%", trim),
    0x0A: ("Fuel pressure", "kPa", lambda d: d[0] * 3),
    0x0B: ("Manifold absolute pressure", "kPa", lambda d: d[0]),
    0x0C: ("Engine speed", "rpm", lambda d: word(d) / 4),
    0x0D: ("Vehicle speed", "km/h", lambda d: d[0]),
    0x0E: ("Timing advance", "°", lambda d: d[0] / 2 - 64),
    0x0F: ("Intake air temperature", "°C", temperature),
    0x10: ("MAF air flow rate", "g/s", lambda d: word(d) / 100),
    0x11: ("Throttle position", "%", percent),
    0x1F: ("Run time since engine start", "s", word),
    0x21: ("Distance with MIL on", "km", word),
    0x23: ("Fuel rail gauge pressure", "kPa", lambda d: word(d) * 10),
    **{0x24 + n: (f"O2 sensor {n + 1} equivalence ratio", "", ratio) for n in range(8)},
    0x2E: ("Commanded evaporative purge", "%", percent),
    0x2F: ("Fuel level", "%", percent),
    0x30: ("Warm-ups since codes cleared", "", lambda d: d[0]),
    0x31: ("Distance since codes cleared", "km", word),
    0x33: ("Barometric pressure", "kPa", lambda d: d[0]),
    **{0x34 + n: (f"O2 sensor {n + 1} equivalence ratio", "", ratio) for n in range(8)},
    0x3C: ("Catalyst temperature bank 1 sensor 1", "°C", catalyst),
    0x3D: ("Catalyst temperature bank 2 sensor 1", "°C", catalyst),
    0x3E: ("Catalyst temperature bank 1 sensor 2", "°C", catalyst),
    0x3F: ("Catalyst temperature bank 2 sensor 2", "°C", catalyst),
    0x42: ("Control module voltage", "V", lambda d: word(d) / 1000),
    0x43: ("Absolute load", "%", lambda d: word(d) * 100 / 255),
    0x44: ("Commanded equivalence ratio", "", ratio),
    0x45: ("Relative throttle position", "%", percent),
    0x46: ("Ambient air temperature", "°C", temperature),
    0x47: ("Absolute throttle position B", "%", percent),
    0x49: ("Accelerator pedal position D", "%", percent),
    0x4A: ("Accelerator pedal position E", "%", percent),
    0x4C: ("Commanded throttle actuator", "%", percent),
    0x52: ("Ethanol fuel", "%", percent),
    0x59: ("Fuel rail absolute pressure", "kPa", lambda d: word(d) * 10),
    0x5C: ("Engine oil temperature", "°C", temperature),
    0x5E: ("Engine fuel rate", "L/h", lambda d: word(d) / 20),
}
# Data bytes of the mode 01 PIDs, to split the replies with several of them
SIZES = {
    **dict.fromkeys([*range(0x04, 0x0C), 0x0D, 0x0E, 0x0F, 0x11, 0x12, 0x13, 0x1C, 0x1D, 0x1E], 1),
    **dict.fromkeys([0x2C, 0x2D, 0x2E, 0x2F, 0x30, 0x33, *range(0x45, 0x4D), 0x51, 0x52], 1),
    **dict.fromkeys([0x5A, 0x5B, 0x5C], 1),
    **dict.fromkeys([0x03, 0x0C, 0x10, *range(0x14, 0x1C), 0x1F, 0x21, 0x22, 0x23, 0x31], 2),
    **dict.fromkeys([*range(0x3C, 0x40), 0x42, 0x43, 0x44, 0x4D, 0x4E, 0x59, 0x5D, 0x5E], 2),
    **dict.fromkeys([0x01, *range(0x24, 0x2C), *range(0x34, 0x3C), 0x41], 4),
}
DTC_MODES = {0x43: "Stored DTCs", 0x47: "Pending DTCs", 0x4A: "Permanent DTCs"}
INFO = {0x02: "VIN", 0x04: "Calibration ID", 0x0A: "ECU name"}


def payloads(reply):
    """Complete ISO-TP messages of a raw reply (ATH1, ATS0), as (ECU, bytes)

    shortcut: CAN only, add the other headers if ATDPN is not 6 to 9
    """
    messages = []
    pending = {}  # ECU: [length, next sequence, data]
    for line in re.split(r"[\r\n>]+", reply.replace("SEARCHING...", "").replace(" ", "")):
        if not re.fullmatch(r"[0-9A-F]+", line):
            continue
        # 11 bit headers have 3 digits and 29 bit ones 8, the rest is in pairs
        header = 3 if len(line) % 2 else 8
        ecu, frame = line[:header], bytes.fromhex(line[header:])
        if not frame:
            continue
        kind, low = frame[0] >> 4, frame[0] & 0x0F
        if kind == 0 and 0 < low < len(frame):
            messages.append((ecu, frame[1 : 1 + low]))
        elif kind == 1 and len(frame) > 2:
            pending[ecu] = [low << 8 | frame[1], 1, frame[2:]]
        elif kind == 2 and ecu in pending:
            length, sequence, data = pending.pop(ecu)
            if low != sequence:
                continue  # Lost frame, the message can not be trusted
            data += frame[1:]
            if len(data) >= length:
                messages.append((ecu, data[:length]))
            else:
                pending[ecu] = [length, (sequence + 1) % 16, data]
    return messages


def split(p):
    """One message per PID, the rest is kept together after an unknown one"""
    if p[0] != 0x41:
        return [p]
    messages = []
    data = p[1:]
    while data:
        end = 1 + SIZES.get(data[0], len(data))
        messages.append(p[:1] + data[:end])
        data = data[end:]
    return messages


def dtc(d):
    return f"{'PCBU'[d[0] >> 6]}{d[0] >> 4 & 3}{d[0] & 0xF:X}{d[1]:02X}"


def decode(p):
    """(name, value, unit) of a message, value is hex when it is not known"""
    raw = "", p.hex().upper(), ""
    if p[0] in DTC_MODES and len(p) > 1:
        codes = [dtc(p[n : n + 2]) for n in range(2, len(p) - 1, 2)]
        return DTC_MODES[p[0]], " ".join(codes[: p[1]]) or "none", ""
    if p[0] == 0x49 and len(p) > 3 and p[1] in INFO:
        text = p[3:].replace(b"\0", b" ").decode("latin-1")
        return INFO[p[1]], " ".join(text.split()), ""
    if p[0] in (0x41, 0x42) and len(p) > 1 and p[1] in PIDS:
        name, unit, convert = PIDS[p[1]]
        try:
            # Mode 02 has the frame number after the PID
            return name, round(convert(p[2 if p[0] == 0x41 else 3 :]), 3), unit
        except IndexError:
            pass
    return raw


def main(path):
    out = csv.writer(sys.stdout)
    out.writerow(["time", "request", "ecu", "name", "value", "unit"])
    request = ""
    with open(path, encoding="utf-8") as log:
        for line in log:
            entry = json.loads(line)
            if "tx" in entry:
                request = entry["tx"]
                continue
            messages = [] if request.startswith("AT") else payloads(entry["rx"])
            for ecu, payload in messages:
                for message in split(payload):
                    out.writerow([entry["time"], request, ecu, *decode(message)])
            if not messages:
                text = " ".join(entry["rx"].replace(">", "").split())
                out.writerow([entry["time"], request, "", "", text, ""])


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
