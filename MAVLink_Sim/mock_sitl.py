"""
Mock flight controller -- stands in for a Pixhawk / ArduPilot SITL so the
dual-link system can be demonstrated without any hardware.

Behaves like a (very) simplified ArduCopter:
  * flies a repeating out-and-back leg from home while ARMED in GUIDED mode,
    so the distance -- and with it the simulated Wi-Fi signal -- rises and falls;
  * streams HEARTBEAT (1 Hz), ATTITUDE (10 Hz), GLOBAL_POSITION_INT (5 Hz),
    SYS_STATUS (1 Hz), RC_CHANNELS and SERVO_OUTPUT_RAW (2 Hz);
  * answers COMMAND_LONG with COMMAND_ACK (ARM/DISARM, TAKEOFF, LAND, RTL,
    DO_SET_MODE, flight termination), and announces every command it executes
    with a STATUSTEXT "... (cmd #N)" -- so you can see that a command sent over
    both links ran exactly once.

Run (normally started for you by run_demo.py):
    python mock_sitl.py
    python mock_sitl.py --max-range 400 --speed 15 --start-disarmed
"""

import argparse
import math
import select
import time

from mav import command_name, mavlink, new_encoder, new_parser, pack, parse, result_name
import sim_config as cfg
from netutil import make_udp_socket, recv_all, safe_sendto

MODES = {"STABILIZE": 0, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9}
MODE_NAMES = {v: k for k, v in MODES.items()}
CLIMB_RATE = 2.0  # m/s

MSG_PERIODS = {"heartbeat": 1.0, "attitude": 0.1, "position": 0.2, "sys_status": 1.0,
               "rc_channels": 0.5, "servo_output": 0.5}


class MockFC:
    def __init__(self, args):
        self.args = args
        self.sock = make_udp_socket(args.bind_ip, args.bind_port)
        self.target = (args.target_ip, args.target_port)
        self.enc = new_encoder(args.sysid, args.compid)
        self.parser = new_parser()
        self.t0 = time.monotonic()

        self.armed = not args.start_disarmed
        self.mode = MODES["GUIDED"]
        self.alt = args.alt if self.armed else 0.0
        self.s = 0.0                  # meters from home along the leg
        self.velocity = 0.0           # m/s along the leg (+ out, - back)
        self.phase = "hover_home"
        self.phase_left = args.hover
        self.battery_v = 16.8
        self.commands_executed = 0

        self.heading = math.radians(args.heading)
        self.next_due = {name: self.t0 for name in MSG_PERIODS}

    # ---- simulation ----------------------------------------------------------
    def step(self, dt):
        a = self.args
        self.velocity = 0.0
        flying = self.armed and self.mode != MODES["LAND"]

        if not self.armed:
            self.alt = max(0.0, self.alt - CLIMB_RATE * dt)
        elif self.mode == MODES["LAND"]:
            self.alt = max(0.0, self.alt - CLIMB_RATE * dt)
            if self.alt == 0.0:
                self.armed = False
                self.mode = MODES["GUIDED"]
                self._statustext("Landed and disarmed")
        elif self.alt < a.alt:
            self.alt = min(a.alt, self.alt + CLIMB_RATE * dt)
        elif self.mode == MODES["RTL"]:
            self._move_toward(0.0, dt)
        elif self.mode == MODES["GUIDED"] and flying:
            self._fly_pattern(dt)

        if self.armed:
            self.battery_v = max(13.2, self.battery_v - 0.0015 * dt)

    def _move_toward(self, target_s, dt):
        step = self.args.speed * dt
        if abs(target_s - self.s) <= step:
            self.s = target_s
        else:
            direction = 1.0 if target_s > self.s else -1.0
            self.s += direction * step
            self.velocity = direction * self.args.speed

    def _fly_pattern(self, dt):
        a = self.args
        if self.phase in ("hover_home", "hover_far"):
            self.phase_left -= dt
            if self.phase_left <= 0:
                self.phase = "out" if self.phase == "hover_home" else "back"
        elif self.phase == "out":
            self._move_toward(a.max_range, dt)
            if self.s >= a.max_range:
                self.phase, self.phase_left = "hover_far", a.hover
        elif self.phase == "back":
            self._move_toward(0.0, dt)
            if self.s <= 0.0:
                self.phase, self.phase_left = "hover_home", a.hover

    def lat_lon(self):
        north = self.s * math.cos(self.heading)
        east = self.s * math.sin(self.heading)
        lat = self.args.home_lat + north / 111_320.0
        lon = self.args.home_lon + east / (111_320.0 * math.cos(math.radians(self.args.home_lat)))
        return lat, lon

    # ---- telemetry -------------------------------------------------------------------
    def _send(self, msg):
        safe_sendto(self.sock, pack(self.enc, msg), self.target)

    def _boot_ms(self):
        return int((time.monotonic() - self.t0) * 1000) & 0xFFFFFFFF

    def _statustext(self, text, severity=mavlink.MAV_SEVERITY_INFO):
        self._send(self.enc.statustext_encode(severity, text.encode()[:50]))

    def send_due(self, now):
        for name, period in MSG_PERIODS.items():
            if now < self.next_due[name]:
                continue
            getattr(self, f"_send_{name}")()
            self.next_due[name] += period
            if self.next_due[name] < now:  # fell behind; don't burst to catch up
                self.next_due[name] = now + period

    def _send_heartbeat(self):
        base_mode = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if self.armed:
            base_mode |= mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        state = mavlink.MAV_STATE_ACTIVE if self.armed else mavlink.MAV_STATE_STANDBY
        self._send(self.enc.heartbeat_encode(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                             base_mode, self.mode, state))

    def _travel_yaw(self):
        return self.heading if self.velocity >= 0 else self.heading + math.pi

    def _send_attitude(self):
        t = time.monotonic() - self.t0
        pitch = -0.12 if self.velocity else 0.0
        roll = 0.03 * math.sin(t * 1.3)
        yaw = math.atan2(math.sin(self._travel_yaw()), math.cos(self._travel_yaw()))
        self._send(self.enc.attitude_encode(self._boot_ms(), roll, pitch, yaw, 0.0, 0.0, 0.0))

    def _send_position(self):
        lat, lon = self.lat_lon()
        vn = self.velocity * math.cos(self.heading)
        ve = self.velocity * math.sin(self.heading)
        hdg = int(math.degrees(self._travel_yaw()) % 360 * 100)
        self._send(self.enc.global_position_int_encode(
            self._boot_ms(), int(lat * 1e7), int(lon * 1e7),
            int((self.args.home_alt + self.alt) * 1000), int(self.alt * 1000),
            int(vn * 100), int(ve * 100), 0, hdg))

    def _send_sys_status(self):
        remaining = int(max(0, min(100, (self.battery_v - 13.2) / (16.8 - 13.2) * 100)))
        current_ca = 1500 if self.armed else 50
        self._send(self.enc.sys_status_encode(0, 0, 0, 250, int(self.battery_v * 1000), current_ca,
                                              remaining, 0, 0, 0, 0, 0, 0))

    def _send_rc_channels(self):
        throttle = 1500 if self.armed else 1000
        chans = [1500, 1500, throttle, 1500] + [1500] * 4 + [0] * 10
        self._send(self.enc.rc_channels_encode(self._boot_ms(), 8, *chans, 254))

    def _send_servo_output(self):
        t = time.monotonic() - self.t0
        if self.armed and self.alt > 0.2:
            motors = [int(1550 + 25 * math.sin(t * 2 + i)) for i in range(4)]
        elif self.armed:
            motors = [1150] * 4
        else:
            motors = [1000] * 4
        self._send(self.enc.servo_output_raw_encode(int((t * 1e6)) & 0xFFFFFFFF, 0, *motors, 0, 0, 0, 0))

    # ---- commands ------------------------------------------------------------------------------
    def handle(self, msg):
        msg_type = msg.get_type()
        if msg_type == "SET_MODE" and msg.target_system in (0, self.args.sysid):
            self.mode = msg.custom_mode
            return
        if msg_type != "COMMAND_LONG" or msg.target_system not in (0, self.args.sysid):
            return

        cmd = msg.command
        result = mavlink.MAV_RESULT_ACCEPTED
        if cmd == mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            self.armed = msg.param1 >= 0.5
            if self.armed:
                self.mode = MODES["GUIDED"]
        elif cmd == mavlink.MAV_CMD_NAV_TAKEOFF:
            if not self.armed:
                result = mavlink.MAV_RESULT_DENIED
            else:
                self.mode = MODES["GUIDED"]
        elif cmd == mavlink.MAV_CMD_NAV_LAND:
            self.mode = MODES["LAND"]
        elif cmd == mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
            self.mode = MODES["RTL"]
        elif cmd == mavlink.MAV_CMD_DO_SET_MODE:
            if int(msg.param2) in MODE_NAMES:
                self.mode = int(msg.param2)
            else:
                result = mavlink.MAV_RESULT_DENIED
        elif cmd == mavlink.MAV_CMD_DO_FLIGHTTERMINATION:
            if msg.param1 >= 0.5:
                self.armed = False
        elif cmd in (mavlink.MAV_CMD_REQUEST_MESSAGE, mavlink.MAV_CMD_SET_MESSAGE_INTERVAL):
            pass
        else:
            result = mavlink.MAV_RESULT_UNSUPPORTED

        self.commands_executed += 1
        name, res = command_name(cmd), result_name(result)
        print(f"[fc] executed {name} -> {res} (command #{self.commands_executed} since start)", flush=True)
        self._send(self.enc.command_ack_encode(cmd, result, 0, 0, msg.get_srcSystem(), msg.get_srcComponent()))
        self._statustext(f"{name} {res} (cmd #{self.commands_executed})")

    # ---- main loop ----------------------------------------------------------------------------------
    def run(self):
        a = self.args
        print(f"Mock FC (sysid {a.sysid}) sending to udp {a.target_ip}:{a.target_port}; "
              f"leg {a.max_range:.0f} m at {a.speed:.0f} m/s, heading {a.heading:.0f} deg, "
              f"{'armed' if self.armed else 'disarmed'}", flush=True)
        last = time.monotonic()
        next_report = last + 10.0
        while True:
            now = time.monotonic()
            timeout = max(0.0, min(min(self.next_due.values()) - now, 0.05))
            readable, _, _ = select.select([self.sock], [], [], timeout)
            if readable:
                for data, _addr in recv_all(self.sock):
                    for msg in parse(self.parser, data):
                        self.handle(msg)
            now = time.monotonic()
            self.step(now - last)
            last = now
            self.send_due(now)
            if now >= next_report:
                print(f"[fc] {'ARMED' if self.armed else 'disarmed'} {MODE_NAMES.get(self.mode, self.mode)} "
                      f"distance {self.s:.0f} m alt {self.alt:.0f} m battery {self.battery_v:.2f} V", flush=True)
                next_report = now + 10.0


def parse_args(argv=None):
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--port-offset", type=int, default=0)
    known, _ = pre.parse_known_args(argv)
    P = cfg.ports(known.port_offset)

    p = argparse.ArgumentParser(description="Mock flight controller (MAVLink over UDP)", parents=[pre])
    p.add_argument("--target-ip", default=cfg.LOCALHOST, help="interface manager IP (default: %(default)s)")
    p.add_argument("--target-port", type=int, default=P["fc"], help="interface manager FC port")
    p.add_argument("--bind-ip", default=cfg.LOCALHOST)
    p.add_argument("--bind-port", type=int, default=0, help="local port (0 = any free port)")
    p.add_argument("--sysid", type=int, default=cfg.FC_SYSID)
    p.add_argument("--compid", type=int, default=cfg.FC_COMPID)
    p.add_argument("--home-lat", type=float, default=18.5204, help="home latitude (default: Pune)")
    p.add_argument("--home-lon", type=float, default=73.8567)
    p.add_argument("--home-alt", type=float, default=560.0, help="home altitude MSL in meters")
    p.add_argument("--alt", type=float, default=30.0, help="flight altitude above home in meters")
    p.add_argument("--heading", type=float, default=60.0, help="direction of the out-and-back leg, degrees")
    p.add_argument("--max-range", type=float, default=250.0, help="how far the leg goes, meters (0 = hover)")
    p.add_argument("--speed", type=float, default=12.0, help="ground speed, m/s")
    p.add_argument("--hover", type=float, default=5.0, help="seconds to hover at each end of the leg")
    p.add_argument("--start-disarmed", action="store_true", help="start on the ground, disarmed")
    return p.parse_args(argv)


if __name__ == "__main__":
    try:
        MockFC(parse_args()).run()
    except KeyboardInterrupt:
        print("\nMock FC stopped.")
