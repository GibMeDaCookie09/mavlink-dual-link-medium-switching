"""
Mock flight controller: sends HEARTBEAT and GLOBAL_POSITION_INT over UDP to
interface_manager.py, cycling outbound and back so the simulated distance
(and therefore simulated Wi-Fi RSSI) rises and falls. Stands in for a real
FC/SITL instance when testing the Interface Manager without hardware.

Run:
    python mock_sitl.py
    python mock_sitl.py --target-ip 127.0.0.1 --target-port 14550
"""

import argparse
import math
import socket
import time

from pymavlink import mavutil

DEFAULT_TARGET_IP = "127.0.0.1"
DEFAULT_TARGET_PORT = 14550
DEFAULT_RATE_HZ = 2.0
DEFAULT_PHASE_DURATION_S = 20.0
DEFAULT_SPEED_MPS = 20.0

HOME_LAT = 340000000
HOME_LON = -1180000000


def run(args):
    encoder = mavutil.mavlink.MAVLink(args.system_id, args.component_id, use_native=False)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    start_time = time.time()

    altitude = 10.0
    latitude, longitude = HOME_LAT, HOME_LON
    travel_phase = 1
    phase_start_time = start_time

    print(f"Mock SITL sending to {args.target_ip}:{args.target_port} "
          f"({args.phase_duration}s out / {args.phase_duration}s back)")

    try:
        while True:
            now = time.time()
            now_ms = int((now - start_time) * 1000)

            if now - phase_start_time >= args.phase_duration:
                travel_phase += 1
                if travel_phase > 2:
                    travel_phase = 1
                    latitude, longitude = HOME_LAT, HOME_LON
                    print("[INFO] Cycle reset: back to home position.")
                phase_start_time = now

            heading = 90.0 if travel_phase == 1 else 270.0

            heartbeat = encoder.heartbeat_encode(
                int(mavutil.mavlink.MAV_TYPE_QUADROTOR),
                int(mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA),
                int(mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED),
                0, int(mavutil.mavlink.MAV_STATE_ACTIVE),
            ).pack(encoder)
            sock.sendto(heartbeat, (args.target_ip, args.target_port))

            altitude += 0.05
            time_step = 1.0 / args.rate_hz
            step_m = args.speed_mps * time_step
            step_e7 = (step_m / 111000.0) * 1e7
            latitude += int(step_e7 * math.cos(math.radians(heading)))
            longitude += int(step_e7 * math.sin(math.radians(heading)))

            position = encoder.global_position_int_encode(
                now_ms, latitude, longitude,
                int(altitude * 1000), int(altitude * 1000),
                int(args.speed_mps * 100), int(args.speed_mps * 100), 0,
                int(heading * 100),
            ).pack(encoder)
            sock.sendto(position, (args.target_ip, args.target_port))

            time.sleep(time_step)
    except KeyboardInterrupt:
        print("\nMock SITL stopped.")
    finally:
        sock.close()


def parse_args():
    parser = argparse.ArgumentParser(description="Mock flight controller MAVLink sender")
    parser.add_argument("--target-ip", default=DEFAULT_TARGET_IP)
    parser.add_argument("--target-port", type=int, default=DEFAULT_TARGET_PORT)
    parser.add_argument("--rate-hz", type=float, default=DEFAULT_RATE_HZ)
    parser.add_argument("--phase-duration", type=float, default=DEFAULT_PHASE_DURATION_S,
                         help="seconds spent moving away before turning back")
    parser.add_argument("--speed-mps", type=float, default=DEFAULT_SPEED_MPS)
    parser.add_argument("--system-id", type=int, default=1)
    parser.add_argument("--component-id", type=int, default=1)
    return parser.parse_args()


if __name__ == "__main__":
    run(parse_args())
