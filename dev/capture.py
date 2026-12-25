"""Records a test session: the log, the entities' values, and everything that the car reports, as JSON.

Run it with ESPHome's Python while the board runs car.yaml:
  ~/.local/share/uv/tools/esphome/bin/python capture.py [address or /dev/ttyACM0] [name of the key in secrets.yaml]

Over USB it needs no Wi-Fi, but states.jsonl then only has what the log shows: no covers, climate or lock.

Each session gets a folder in data/sessions:
  log.txt        the board's log
  replies.jsonl  every reply of the car, with Tesla's field names and as hex. Fields that aren't in our
                 .proto files are in _unknown
  latest.json    the newest reply of each group
  states.jsonl   every new value of an entity
"""

import asyncio
from datetime import datetime
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile

from aioesphomeapi import APIClient, LogLevel
from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
from google.protobuf.json_format import MessageToDict
from google.protobuf.unknown_fields import UnknownFieldSet
import serial

DEV = Path(__file__).parent
PROTOS = DEV.parent / "lib/vehicle-command/pkg/protocol/protobuf"


def load_messages():
    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder, "out")
        timestamp = Path(folder, "google/protobuf/timestamp.proto")  # not every protoc comes with it
        timestamp.parent.mkdir(parents=True)
        timestamp.write_text('syntax = "proto3"; package google.protobuf;'
                             "message Timestamp { int64 seconds = 1; int32 nanos = 2; }")
        subprocess.run(["protoc", f"-I{PROTOS}", f"-I{folder}", "--include_imports", f"--descriptor_set_out={out}",
                        "car_server.proto", "vcsec.proto"], check=True)
        files = descriptor_pb2.FileDescriptorSet.FromString(out.read_bytes())
    pool = descriptor_pool.DescriptorPool()
    for file in files.file:
        pool.Add(file)
    return {kind: message_factory.GetMessageClass(pool.FindMessageTypeByName(name))
            for kind, name in (("I", "CarServer.Response"), ("B", "VCSEC.FromVCSECMessage"))}


def unknown_fields(message, path=""):
    """Fields that the car sends and our .proto files don't have, by their path and number."""
    found = {}
    for field in UnknownFieldSet(message):
        value = field.data
        found[f"{path}{field.field_number}"] = value.hex() if isinstance(value, bytes) else str(value)
    for field, value in message.ListFields():
        if field.message_type is None or field.message_type.GetOptions().map_entry:
            continue
        values = [value] if hasattr(value, "ListFields") else value
        for i, inner in enumerate(values):
            found |= unknown_fields(inner, f"{path}{field.name}{f'[{i}]' if inner is not value else ''}.")
    return found


def parse(message_class, data):
    message = message_class.FromString(data)
    result = MessageToDict(message, preserving_proto_field_name=True)
    if unknown := unknown_fields(message):
        result["_unknown"] = unknown
    return result


def groups(kind, reply):
    """The parts of a reply by group, such as charge_state."""
    if kind == "I":
        return reply.get("vehicleData", {})
    return {"body": reply["vehicleStatus"]} if "vehicleStatus" in reply else {}


async def main():
    messages = load_messages()
    address = sys.argv[1] if len(sys.argv) > 1 else "tesla-dev.local"
    key_name = sys.argv[2] if len(sys.argv) > 2 else "api_key"
    key = re.search(rf'^{key_name}: *"?([^"\s]+)', (DEV / "secrets.yaml").read_text(), re.M)[1]
    folder = DEV / "data/sessions" / datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    folder.mkdir(parents=True)
    log, replies, states = (open(folder / f, "a", buffering=1) for f in ("log.txt", "replies.jsonl", "states.jsonl"))
    latest, names, parts = {}, {}, bytearray()
    print("recording to", folder, flush=True)

    def now():
        return datetime.now().isoformat(timespec="milliseconds")

    def on_log(message):
        nonlocal parts
        text = re.sub(r"\x1b\[[0-9;]*m", "", message.decode(errors="replace")).rstrip()
        match = re.search(r"\[capture[^\]]*\]: ([IB]) (\d+) (\d+) (\d+) (\d+) (\d+) (\S*)", text)
        if match is None:
            log.write(f"{now()} {text}\n")
            return
        kind, (number, offset, size, stack, lost) = match[1], map(int, match.groups()[1:6])
        if offset == 0:
            parts = bytearray()
        if offset != len(parts):
            log.write(f"{now()} CAPTURE: part of reply {number} is missing\n")
            return
        parts += bytes.fromhex(match[7])
        if len(parts) < size:
            return
        try:
            reply = parse(messages[kind], bytes(parts))
        except Exception as err:  # keep it, because it is what the component got
            reply = {"_error": str(err)}
        replies.write(json.dumps({"time": now(), "number": number, "from": {"I": "infotainment", "B": "body"}[kind],
                                  "stack_left": stack, "lost": lost, "reply": reply,
                                  "hex": parts.hex()}) + "\n")
        for group, value in groups(kind, reply).items():
            latest[group] = {"time": now(), "value": value}
        if "_unknown" in reply:
            latest["_unknown"] = latest.get("_unknown", {}) | reply["_unknown"]
        (folder / "latest.json").write_text(json.dumps(latest, indent=2))

    def on_state(state):
        value = {k: v for k, v in state.to_dict().items() if k not in ("key", "device_id")}
        states.write(json.dumps({"time": now(), "entity": names.get(state.key), **value}, default=str) + "\n")

    if address.startswith("/dev/"):
        port = serial.Serial()
        port.port, port.dtr, port.rts = address, False, False  # may restart the board once
        port.open()
        while True:
            line = port.readline()
            on_log(line)
            if match := re.search(rb"'([^']+)' >> (.*?)(?:\x1b.*)?\r?\n", line):
                entity, state = (x.decode(errors="replace") for x in match.groups())
                states.write(json.dumps({"time": now(), "entity": entity, "state": state}) + "\n")

    while True:
        stopped = asyncio.Event()

        async def on_stop(expected):
            stopped.set()

        client = APIClient(address, 6053, None, noise_psk=key, keepalive=5)  # notices a restart soon
        try:
            await client.connect(on_stop=on_stop, login=True)
            entities, _ = await client.list_entities_services()
            names.update({e.key: f"{type(e).__name__.removesuffix('Info')} {e.name}" for e in entities})
            client.subscribe_logs(lambda m: on_log(m.message), log_level=LogLevel.LOG_LEVEL_VERBOSE)
            client.subscribe_states(on_state)
            log.write(f"{now()} CAPTURE: connected to the board\n")
            print(now(), "connected", flush=True)
            await stopped.wait()
        except Exception as err:
            print(now(), "no connection:", err, flush=True)
        log.write(f"{now()} CAPTURE: not connected to the board\n")
        await client.disconnect(force=True)
        await asyncio.sleep(2)


asyncio.run(main())
