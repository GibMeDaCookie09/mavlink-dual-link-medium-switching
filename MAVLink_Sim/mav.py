"""
Small pymavlink helpers shared by every node in the simulation.

Importing this module selects MAVLink 2 (which also parses MAVLink 1 frames),
so it must be imported before anything else imports pymavlink.
"""

import os

os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402  (must follow the env var above)

mavlink = mavutil.mavlink

# Messages that always go out on every link: losing one of these costs control,
# not just a telemetry sample.
CRITICAL_DOWNLINK = frozenset({"HEARTBEAT", "COMMAND_ACK", "STATUSTEXT", "MISSION_ACK"})


def new_parser():
    parser = mavlink.MAVLink(None)
    parser.robust_parsing = True
    return parser


def new_encoder(sysid, compid):
    return mavlink.MAVLink(None, srcSystem=sysid, srcComponent=compid)


def pack(encoder, msg):
    """Serialize `msg` and advance the encoder's sequence number.

    pymavlink only bumps `seq` inside MAVLink.send(); calling pack() directly
    (as we do, since we write to sockets ourselves) would otherwise stamp every
    packet with the same sequence number.
    """
    buf = bytes(msg.pack(encoder))
    encoder.seq = (encoder.seq + 1) % 256
    return buf


def parse(parser, data):
    """Parse one datagram into MAVLink messages, skipping unparseable bytes."""
    try:
        msgs = parser.parse_buffer(data) or []
    except Exception:
        return []
    return [m for m in msgs if m.get_type() != "BAD_DATA"]


def raw_bytes(msg):
    return bytes(msg.get_msgbuf())


def is_vehicle_heartbeat(msg):
    return (msg.get_type() == "HEARTBEAT"
            and msg.type != mavlink.MAV_TYPE_GCS
            and msg.autopilot != mavlink.MAV_AUTOPILOT_INVALID)


def enum_name(enum, value, strip=""):
    try:
        name = mavlink.enums[enum][value].name
    except KeyError:
        return str(value)
    return name[len(strip):] if strip and name.startswith(strip) else name


def command_name(command_id):
    return enum_name("MAV_CMD", command_id, strip="MAV_CMD_")


def result_name(result_code):
    return enum_name("MAV_RESULT", result_code, strip="MAV_RESULT_")
