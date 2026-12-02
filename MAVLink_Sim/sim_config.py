"""
Single source of truth for the dual-link simulation's ports and tuning values.

Every runnable module in MAVLink_Sim/ takes its argparse defaults from here, and
run_demo.py shifts all ports by --port-offset if the defaults clash with
something already running on the machine.

Port map (everything binds to 127.0.0.1 by default, so no firewall prompts):

    14550  GCS application (QGroundControl / Mission Planner / telemetry_server.py)
    14555  ground node, GCS-facing socket (GCS replies/commands arrive here)
    14600  interface manager, flight-controller-facing socket (mock_sitl / SITL send here)
    14601  air  Wi-Fi radio  <->  14701 ground Wi-Fi radio
    14602  air  LoRa  radio  <->  14702 ground LoRa  radio
    14800  dashboard status input (air + ground nodes push JSON status here)
    14801  interface manager control input (jam / throttle toggles)
    14802  ground node control input (inject test commands)
     8080  dashboard web UI (HTTP)
     8765  telemetry_server.py WebSocket
"""

LOCALHOST = "127.0.0.1"

PORTS = {
    "gcs_app": 14550,
    "ground_gcs": 14555,
    "fc": 14600,
    "air_wifi": 14601,
    "air_lora": 14602,
    "ground_wifi": 14701,
    "ground_lora": 14702,
    "status": 14800,
    "air_control": 14801,
    "ground_control": 14802,
    "dashboard_http": 8080,
    "telemetry_ws": 8765,
}


def ports(offset=0):
    """Return the port map shifted by `offset` (used by run_demo.py and the tests)."""
    return {name: port + offset for name, port in PORTS.items()}


# --- MAVLink identities -------------------------------------------------------
FC_SYSID = 1                 # vehicle (flight controller) system id
FC_COMPID = 1
GCS_SYSID = 255              # system id used for commands injected from the dashboard
GCS_COMPID = 190             # MAV_COMP_ID_MISSIONPLANNER
PROBE_SYSID = 250            # ground node's per-link keepalive probes (never forwarded to the FC)
PROBE_COMPID = 240           # MAV_COMP_ID_UDP_BRIDGE
RADIO_COMPID = 68            # MAV_COMP_ID_TELEMETRY_RADIO -- the IM reports the active link as this component

# --- Link selection (interface_manager.py) -----------------------------------
WIFI_RSSI_THRESHOLD_DBM = -70.0   # leave Wi-Fi when its RSSI drops below this...
RSSI_HYSTERESIS_DB = 5.0          # ...and only come back once it is this much better again
LINK_TIMEOUT_S = 1.0              # no probe heard on a link for this long => link is down
MAX_USABLE_LOSS = 0.30            # measured probe loss above this => Wi-Fi not usable
RECOVER_MAX_LOSS = 0.10           # Wi-Fi must be below this loss to be considered recovered...
RECOVER_HOLD_S = 2.0              # ...continuously for this long before switching back
LOSS_WINDOW_S = 5.0               # sliding window for sequence-number packet-loss measurement
LORA_TELEMETRY_HZ = 1.0           # non-critical telemetry rate cap per message type while on LoRa

# --- Ground node --------------------------------------------------------------
PROBE_HZ = 4.0                    # keepalive probes per second, per link
DEDUP_WINDOW_S = 2.0              # how long a packet hash is remembered for duplicate detection

# --- Timing -------------------------------------------------------------------
STATUS_HZ = 4.0                   # how often air/ground nodes push status to the dashboard
