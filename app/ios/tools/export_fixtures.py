"""Writes the app's protocol fixture (CoguTests/Fixtures/protocol_examples.json) from the reference, sim/brain/protocol.py.

The five `protocol.EXAMPLES` are the ADR-005 reference packets (the same ones firmware/medula/test checks); the
`extra` ones are more packets produced by the same reference code (negative and clamped values, every posture and
state, rounding), so the Swift encoder is checked against Python on more than the five.

    python3 app/ios/tools/export_fixtures.py          # from the repo root (only the standard library is needed)
"""

from __future__ import annotations

import dataclasses
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "sim" / "brain"))
import protocol as P  # noqa: E402

OUT = pathlib.Path(__file__).resolve().parents[1] / "CoguTests" / "Fixtures" / "protocol_examples.json"

EXTRA = [
    ("back and turn right", P.Command(seq=0, vx=-0.1, vy=-0.05, wz=-1.0)),
    ("rounding (-0.1234 m/s -> -123 mm/s)", P.Command(seq=1, vx=-0.1234, vy=0.05, wz=-1.0)),
    ("half-way values round to even", P.Command(seq=2, vx=0.0005, vy=0.0015, wz=-0.0025)),
    ("clamped to i16", P.Command(seq=3, vx=40.0, vy=-40.0, wz=33.0)),
    ("lie (request 255), stop", P.Command(seq=255, posture=P.LIE, posture_id=255, stop=True)),
    ("stand (request 0)", P.Command(seq=128, posture=P.STAND, posture_id=0)),
] + [
    (f"state {i} ({name})", P.Telemetry(seq=i, ack=100 + i, state=i, posture_id=i, battery=7.0 + i / 10,
                                         roll=-i * 1.25, pitch=i * 2.5, vx=-0.05 * i, wz=0.1 * i, falls=i))
    for i, name in enumerate(P.STATES)
] + [
    ("all flags, battery clamped, falls 255", P.Telemetry(seq=9, ack=9, state=6, posture_id=200,
                                                          flags=P.WATCHDOG | P.LOW_BATTERY | P.CUTOFF | P.SERVO_FAULT,
                                                          battery=70.0, roll=-180.0, pitch=90.0, vx=0.3, wz=-1.0,
                                                          falls=255)),
    ("default telemetry", P.Telemetry()),
]


def numbers(msg) -> dict:
    """The fields as plain numbers (a bool as 0 / 1), so the Swift test reads them as one type."""
    return {k: int(v) if isinstance(v, bool) else v for k, v in dataclasses.asdict(msg).items()}


def entry(label: str, msg, reference: bool) -> dict:
    data = msg.encode()
    back = type(msg).decode(data)
    return {
        "label": label,
        "kind": "command" if isinstance(msg, P.Command) else "telemetry",
        "reference": reference,
        "fields": numbers(msg),
        "hex": data.hex(" "),
        "decoded": numbers(back),
    }


def main() -> int:
    fixture = {
        "generated_by": "app/ios/tools/export_fixtures.py from sim/brain/protocol.py; do not edit by hand",
        "command_size": P.CMD_SIZE,
        "telemetry_size": P.TEL_SIZE,
        "crc_check": {"ascii": "123456789", "crc": P.crc16(b"123456789")},
        "examples": [entry(label, msg, True) for label, msg in P.EXAMPLES]
        + [entry(label, msg, False) for label, msg in EXTRA],
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(fixture, indent=2) + "\n")
    print(f"{len(fixture['examples'])} packets -> {OUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
