"""
MAVLink telemetry and command WebSocket server.

Bridges a MAVLink connection (serial Pixhawk or UDP/TCP link, e.g. SITL or a
WiFi/LoRa radio) to a browser dashboard over WebSocket. Serial reads happen on
a background thread and are handed to the asyncio event loop through a queue,
so a slow/blocking link never stalls telemetry broadcast. Commands are
disabled by default; pass --allow-commands to accept ARM/DISARM/TAKEOFF/LAND/
MODE/EMERGENCY_STOP from the dashboard.

Run against SITL:
    python telemetry_server.py --conn udp:127.0.0.1:14550 --allow-commands

Run against a Pixhawk on USB:
    python telemetry_server.py --conn /dev/ttyACM0 --baud 115200 --allow-commands

Read-only dashboard (no command path at all):
    python telemetry_server.py --conn udp:127.0.0.1:14550

Behind the dual-link ground node (run_demo.py starts it this way):
    python telemetry_server.py --conn udpin:127.0.0.1:14550 --allow-commands
"""

import argparse
import asyncio
import json
import math
import queue
import os
import threading
import time

os.environ.setdefault("MAVLINK20", "1")  # must be set before pymavlink is imported

import websockets  # noqa: E402
from pymavlink import mavutil  # noqa: E402

DEFAULT_CONN = "/dev/ttyACM0"
DEFAULT_BAUD = 115200
DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 8765
DEFAULT_HEARTBEAT_TIMEOUT = 3.0
RECONNECT_DELAY = 2.0
BROADCAST_HZ = 10
ACK_TIMEOUT = 3.0
RADIO_LINK_TIMEOUT = 3.0  # how long a LINK report from the dual-link air node stays valid

STREAM_RATES = {
    mavutil.mavlink.MAV_DATA_STREAM_EXTRA1: 30,          # attitude
    mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS: 10,
    mavutil.mavlink.MAV_DATA_STREAM_EXTENDED_STATUS: 2,  # sys_status
    mavutil.mavlink.MAV_DATA_STREAM_POSITION: 10,
}


class MavlinkLink:
    """Thread-safe handle to the current mavutil connection object."""

    def __init__(self):
        self._master = None
        self._lock = threading.Lock()

    def set(self, master):
        with self._lock:
            self._master = master

    def get(self):
        with self._lock:
            return self._master


def mavlink_reader_thread(conn_str, baud, link: MavlinkLink,
                           msg_queue: "queue.Queue", stop_event: threading.Event):
    """Owns the blocking MAVLink connection. Runs on its own thread and never
    touches the asyncio loop directly — messages and connection-state events
    go through msg_queue."""
    while not stop_event.is_set():
        try:
            msg_queue.put(("status", f"connecting to {conn_str} ..."))
            master = mavutil.mavlink_connection(conn_str, baud=baud)
            if not wait_for_vehicle(master, stop_event, msg_queue):
                master.close()
                continue
            for stream, rate in STREAM_RATES.items():
                master.mav.request_data_stream_send(
                    master.target_system, master.target_component, stream, rate, 1
                )
            link.set(master)
            msg_queue.put(("status", "MAVLink connected"))
        except Exception as exc:
            msg_queue.put(("error", f"MAVLink connect failed: {exc}"))
            link.set(None)
            stop_event.wait(RECONNECT_DELAY)
            continue

        last_gcs_heartbeat = 0.0
        while not stop_event.is_set():
            try:
                now = time.monotonic()
                if now - last_gcs_heartbeat >= 1.0:
                    # Identify as a GCS once a second, like QGroundControl/Mission Planner do;
                    # autopilots use this for their GCS-lost failsafe.
                    master.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                              mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    last_gcs_heartbeat = now
                msg = master.recv_match(blocking=True, timeout=0.5)
            except Exception as exc:
                msg_queue.put(("error", f"MAVLink read failed: {exc}"))
                break
            if msg is not None:
                msg_queue.put(("msg", msg))

        link.set(None)
        try:
            master.close()
        except Exception:
            pass
        if not stop_event.is_set():
            msg_queue.put(("status", "MAVLink link lost — reconnecting"))
            stop_event.wait(RECONNECT_DELAY)


def is_vehicle_heartbeat(msg):
    """True for a HEARTBEAT from an autopilot, not from a GCS or a radio/companion component."""
    return (msg.get_type() == "HEARTBEAT"
            and msg.type != mavutil.mavlink.MAV_TYPE_GCS
            and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID)


def wait_for_vehicle(master, stop_event, msg_queue):
    """Block until a vehicle HEARTBEAT arrives and target that vehicle.

    Ignores GCS heartbeats (other ground stations on the same link) so commands
    are never addressed to the wrong system. Returns False if asked to stop."""
    announced = False
    while not stop_event.is_set():
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if msg is not None and is_vehicle_heartbeat(msg):
            master.target_system = msg.get_srcSystem()
            master.target_component = msg.get_srcComponent()
            msg_queue.put(("msg", msg))
            return True
        if not announced:
            msg_queue.put(("status", "waiting for a vehicle HEARTBEAT ..."))
            announced = True
    return False


def describe_path(conn_str):
    scheme = conn_str.split(":", 1)[0].lower()
    if scheme.startswith("udp"):
        return "UDP"
    if scheme.startswith("tcp"):
        return "TCP"
    return "Serial"


def mode_result_name(result_code):
    try:
        return mavutil.mavlink.enums["MAV_RESULT"][result_code].name
    except KeyError:
        return str(result_code)


async def send_command_long(link: MavlinkLink, pending_acks: dict,
                             command_id: int, params: list) -> dict:
    master = link.get()
    if master is None:
        return {"ok": False, "result": "NO_LINK", "message": "MAVLink link not connected"}

    loop = asyncio.get_running_loop()
    fut = loop.create_future()
    pending_acks[command_id] = fut
    try:
        master.mav.command_long_send(
            master.target_system, master.target_component,
            command_id, 0, *params
        )
        result_code = await asyncio.wait_for(fut, timeout=ACK_TIMEOUT)
        result_name = mode_result_name(result_code)
        return {
            "ok": result_code == mavutil.mavlink.MAV_RESULT_ACCEPTED,
            "result": result_name,
            "message": f"COMMAND_ACK: {result_name}",
        }
    except asyncio.TimeoutError:
        return {"ok": False, "result": "TIMEOUT", "message": "no COMMAND_ACK received"}
    finally:
        pending_acks.pop(command_id, None)


async def handle_command(cmd: str, link: MavlinkLink, pending_acks: dict) -> dict:
    master = link.get()
    if master is None:
        return {"command": cmd, "ok": False, "message": "MAVLink link not connected"}

    if cmd == "ARM":
        result = await send_command_long(
            link, pending_acks, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            [1, 0, 0, 0, 0, 0, 0]
        )
    elif cmd == "DISARM":
        result = await send_command_long(
            link, pending_acks, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            [0, 0, 0, 0, 0, 0, 0]
        )
    elif cmd == "LAND":
        result = await send_command_long(
            link, pending_acks, mavutil.mavlink.MAV_CMD_NAV_LAND,
            [0, 0, 0, 0, 0, 0, 0]
        )
    elif cmd.startswith("TAKEOFF"):
        alt = 3.0
        if ":" in cmd:
            try:
                alt = float(cmd.split(":", 1)[1])
            except ValueError:
                return {"command": cmd, "ok": False, "message": "invalid altitude"}
        result = await send_command_long(
            link, pending_acks, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            [0, 0, 0, 0, 0, 0, alt]
        )
    elif cmd.startswith("MODE:"):
        mode_name = cmd.split(":", 1)[1]
        mapping = master.mode_mapping()
        if not mapping or mode_name not in mapping:
            return {"command": cmd, "ok": False, "message": f"unknown mode '{mode_name}'"}
        result = await send_command_long(
            link, pending_acks, mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            [mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mapping[mode_name], 0, 0, 0, 0, 0]
        )
    elif cmd == "EMERGENCY_STOP:CONFIRM":
        result = await send_command_long(
            link, pending_acks, mavutil.mavlink.MAV_CMD_DO_FLIGHTTERMINATION,
            [1, 0, 0, 0, 0, 0, 0]
        )
    elif cmd == "EMERGENCY_STOP":
        return {
            "command": cmd, "ok": False,
            "message": "confirmation required — send EMERGENCY_STOP:CONFIRM",
        }
    else:
        return {"command": cmd, "ok": False, "message": f"unknown command '{cmd}'"}

    result["command"] = cmd
    return result


class TelemetryServer:
    def __init__(self, conn_str, heartbeat_timeout):
        self.link = MavlinkLink()
        self.msg_queue: "queue.Queue" = queue.Queue()
        self.stop_event = threading.Event()
        self.pending_acks: dict = {}
        self.clients: set = set()
        self.last_heartbeat_time = None
        self.heartbeat_timeout = heartbeat_timeout
        self.radio_link_time = None

        self.telemetry = {
            "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
            "throttle": 0,
            "battery": 0.0,
            "lat": None, "lng": None,
            "armed": False,
            "mode": "UNKNOWN",
            "motor_pwm": {"m1": 0, "m2": 0, "m3": 0, "m4": 0},
            "path": describe_path(conn_str),
            "radio_link": None,  # "wifi"/"lora" when fed through the dual-link system
            "heartbeat": False,
            "stale": True,
        }

    def _apply_message(self, msg):
        t = msg.get_type()

        if t == "COMMAND_ACK":
            fut = self.pending_acks.get(msg.command)
            if fut and not fut.done():
                fut.set_result(msg.result)
            return

        if t == "HEARTBEAT":
            master = self.link.get()
            if not is_vehicle_heartbeat(msg):
                return
            if master is not None and master.target_system and msg.get_srcSystem() != master.target_system:
                return
            self.last_heartbeat_time = time.time()
            self.telemetry["armed"] = bool(
                msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            )
            self.telemetry["mode"] = mavutil.mode_string_v10(msg)
        elif t == "ATTITUDE":
            self.telemetry["roll"] = round(math.degrees(msg.roll), 2)
            self.telemetry["pitch"] = round(math.degrees(msg.pitch), 2)
            self.telemetry["yaw"] = round(math.degrees(msg.yaw), 2)
        elif t == "RC_CHANNELS":
            self.telemetry["throttle"] = msg.chan3_raw
        elif t == "SYS_STATUS" and msg.voltage_battery > 0:
            self.telemetry["battery"] = round(msg.voltage_battery / 1000.0, 2)
        elif t == "GLOBAL_POSITION_INT":
            self.telemetry["lat"] = round(msg.lat / 1e7, 6)
            self.telemetry["lng"] = round(msg.lon / 1e7, 6)
        elif t == "NAMED_VALUE_INT":
            name = msg.name if isinstance(msg.name, str) else msg.name.decode(errors="replace")
            if name.rstrip("\x00") == "LINK":  # injected by MAVLink_Sim/interface_manager.py
                self.telemetry["radio_link"] = "wifi" if msg.value == 0 else "lora"
                self.radio_link_time = time.time()
        elif t == "SERVO_OUTPUT_RAW":
            self.telemetry["motor_pwm"] = {
                "m1": msg.servo1_raw, "m2": msg.servo2_raw,
                "m3": msg.servo3_raw, "m4": msg.servo4_raw,
            }

    async def queue_consumer(self):
        loop = asyncio.get_running_loop()
        while True:
            kind, payload = await loop.run_in_executor(None, self.msg_queue.get)
            if kind == "msg":
                self._apply_message(payload)
            elif kind == "status":
                print(f"[server] {payload}")
            elif kind == "error":
                print(f"[server] {payload}")

    async def stale_watchdog(self):
        while True:
            if self.last_heartbeat_time is None:
                self.telemetry["stale"] = True
                self.telemetry["heartbeat"] = False
            else:
                age = time.time() - self.last_heartbeat_time
                stale = age > self.heartbeat_timeout
                self.telemetry["stale"] = stale
                self.telemetry["heartbeat"] = not stale
            if (self.radio_link_time is not None
                    and time.time() - self.radio_link_time > RADIO_LINK_TIMEOUT):
                self.telemetry["radio_link"] = None
            await asyncio.sleep(0.5)

    async def broadcast_loop(self):
        while True:
            if self.clients:
                payload = json.dumps({"type": "telemetry", "data": self.telemetry})
                await asyncio.gather(
                    *(self._safe_send(c, payload) for c in list(self.clients)),
                    return_exceptions=True,
                )
            await asyncio.sleep(1 / BROADCAST_HZ)

    @staticmethod
    async def _safe_send(ws, payload):
        try:
            await ws.send(payload)
        except websockets.ConnectionClosed:
            pass

    async def ws_handler(self, websocket, allow_commands):
        self.clients.add(websocket)
        try:
            async for raw in websocket:
                try:
                    data = json.loads(raw)
                except json.JSONDecodeError:
                    await self._safe_send(websocket, json.dumps(
                        {"type": "error", "data": {"message": "invalid JSON"}}
                    ))
                    continue

                cmd = data.get("command")
                if cmd is None:
                    continue

                if not allow_commands:
                    await self._safe_send(websocket, json.dumps(
                        {"type": "error", "data": {"message": "commands are disabled (read-only mode)"}}
                    ))
                    continue

                result = await handle_command(cmd, self.link, self.pending_acks)
                await self._safe_send(websocket, json.dumps({"type": "ack", "data": result}))
        finally:
            self.clients.discard(websocket)


async def main_async(args):
    server = TelemetryServer(args.conn, args.heartbeat_timeout)
    reader = threading.Thread(
        target=mavlink_reader_thread,
        args=(args.conn, args.baud, server.link, server.msg_queue, server.stop_event),
        daemon=True,
    )
    reader.start()

    async def handler(websocket):
        await server.ws_handler(websocket, args.allow_commands)

    mode = "read+command" if args.allow_commands else "read-only"
    print(f"WebSocket server on ws://{args.host}:{args.port} ({mode})")

    async with websockets.serve(handler, args.host, args.port):
        await asyncio.gather(
            server.queue_consumer(),
            server.stale_watchdog(),
            server.broadcast_loop(),
        )


def parse_args():
    parser = argparse.ArgumentParser(description="MAVLink telemetry/command WebSocket server")
    parser.add_argument("--conn", default=DEFAULT_CONN,
                         help="MAVLink connection string: serial device (e.g. /dev/ttyACM0) "
                              "or udp:HOST:PORT / tcp:HOST:PORT (default: %(default)s)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                         help="baud rate for serial connections (default: %(default)s)")
    parser.add_argument("--host", default=DEFAULT_HOST,
                         help="WebSocket bind address (default: %(default)s — "
                              "use 0.0.0.0 to expose beyond localhost)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT,
                         help="WebSocket port (default: %(default)s)")
    parser.add_argument("--heartbeat-timeout", type=float, default=DEFAULT_HEARTBEAT_TIMEOUT,
                         help="seconds without a HEARTBEAT before telemetry is marked stale "
                              "(default: %(default)s)")
    parser.add_argument("--allow-commands", action="store_true",
                         help="accept ARM/DISARM/TAKEOFF/LAND/MODE/EMERGENCY_STOP from clients "
                              "(default: off, read-only)")
    return parser.parse_args()


if __name__ == "__main__":
    args = parse_args()
    try:
        asyncio.run(main_async(args))
    except KeyboardInterrupt:
        print("\nServer stopped cleanly")
