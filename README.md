# MAVLink Dual-Link Medium Switching

[![tests](https://github.com/GibMeDaCookie09/mavlink-dual-link-medium-switching/actions/workflows/ci.yml/badge.svg)](https://github.com/GibMeDaCookie09/mavlink-dual-link-medium-switching/actions/workflows/ci.yml)

A UAV command-and-control link that uses **two radios at once — Wi-Fi and LoRa — and fails over
between them automatically**. Wi-Fi is fast but short-range; LoRa is slow but long-range. The
system keeps MAVLink telemetry and commands flowing when one of them degrades or is jammed, and
makes sure a command sent over both radios is executed **exactly once**.

Built with search-and-rescue in mind, where cellular networks are congested or down and a single
radio link is a single point of failure.

![Dual-link dashboard](docs/dashboard.jpg)

---

## Quick start (about 2 minutes)

Needs **Python 3.9 or newer** and an internet connection for the one-time `pip install`.
Everything runs on one computer over local UDP ports; no hardware is needed.

**Windows (PowerShell)**

```powershell
git clone https://github.com/GibMeDaCookie09/mavlink-dual-link-medium-switching.git
cd mavlink-dual-link-medium-switching
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
.venv\Scripts\python run_demo.py
```

**Linux / macOS**

```bash
git clone https://github.com/GibMeDaCookie09/mavlink-dual-link-medium-switching.git
cd mavlink-dual-link-medium-switching
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python run_demo.py
```

`run_demo.py` starts all five processes, prints their output with a coloured prefix, and opens the
dashboard at **http://127.0.0.1:8080**. Press **Ctrl+C** to stop everything.

| Option | Use it when |
|---|---|
| `--no-browser` | you'll open http://127.0.0.1:8080 yourself |
| `--port-offset 100` | the default ports are busy (shifts every port by 100) |
| `--no-gcs` | you want QGroundControl / Mission Planner on UDP 14550 instead of the built-in flight dashboard |
| `--no-mock` | you're connecting real ArduPilot SITL (see [below](#using-real-ardupilot-sitl-or-a-real-gcs)) |
| `--seed 1` | you want the same random fading every run |
| `--duration 60` | it should stop by itself after 60 s |

---

## What to try (5-minute walkthrough)

The simulated drone takes off from home, flies 250 m out, hovers, comes back, and repeats.

1. **Automatic failover on distance.** Watch *Active link*. As the vehicle passes roughly
   **100 m**, Wi-Fi RSSI drops below −70 dBm and the link switches to **LoRa**. The exact
   distance varies between about 70 and 110 m because the channel model includes fading. On
   the way back it returns to **Wi-Fi** once RSSI has stayed above −65 dBm for 2 s. Both
   switches appear in the event log with the reason.
2. **Jam Wi-Fi.** Press *Jam Wi-Fi* while the vehicle is close. Probes stop arriving, and within
   about 1.2 s the air node switches to LoRa. *GCS last heard vehicle* stays green the whole time
   because heartbeats are sent on both links. Press *Unjam*: Wi-Fi comes back once its
   measured loss over the last 5 s is clean again plus the 2 s hold, which takes about 7–10 s.
3. **Jam both links.** The state becomes **BOTH DOWN**, and after 3 s the ground node logs
   *GCS LOST the vehicle*. Unjam either link to recover.
4. **Send a command.** Press *ARM* or *DISARM*. The ground node sends one packet on **both**
   radios. The event log shows which copy reached the air node first and that it was forwarded
   to the flight controller **once**. The FC replies `... ACCEPTED (cmd #N)`, and N goes up by
   exactly one per click.
5. **LoRa bandwidth.** While on LoRa, untick *Limit non-critical telemetry on LoRa*. Full-rate
   telemetry (about 700 B/s) no longer fits the ~684 B/s LoRa channel: *Bandwidth used* hits
   100% and packets start to drop. Tick it again and usage falls back to about 20–30%.
6. **Flight dashboard.** Click *Flight dashboard ↗* (top right). This is the operator's view from
   `telemetry_server.py`: attitude, motors, battery, map. It is fed through the dual link and
   shows **Radio: Wi-Fi / LoRa** in its top-right corner. Its map tiles need internet; nothing
   else does.
7. **After stopping**, summarise the run (every switch, where it happened, time on each link):

   ```bash
   python MAVLink_Sim/analyze_log.py            # summary + plot (plot needs: pip install matplotlib)
   python MAVLink_Sim/analyze_log.py --no-plot  # summary only
   ```

---

## Does the switching actually work?

**Yes, in simulation, and it is tested.** Here is what is verified (the full test suite is
`python -m unittest discover -s tests -v` and takes about 20 s; the GitHub Actions workflow runs
it on Windows and Linux on every push):

| Claim | How it's checked | Typical result |
|---|---|---|
| Fails over to LoRa when Wi-Fi weakens | unit tests on the selector + live runs | switches at ~70–110 m (threshold −70 dBm ≈ 100 m mean) |
| Doesn't flap at the boundary | hysteresis + hold unit tests | 5 dB hysteresis and a 2 s hold before returning |
| Fails over when Wi-Fi is jammed | end-to-end test | ~1.2 s (1.0 s probe timeout + one 0.25 s tick) |
| The GCS never loses the vehicle during failover | end-to-end test measures heartbeat gaps at the GCS | worst gap < 3 s (the "lost" threshold); usually ≤ 1 heartbeat missed |
| A command sent on both links runs once | end-to-end test counts FC executions | exactly one `cmd #1` per ARM |
| Recovers to Wi-Fi after jamming clears | end-to-end test | ~7–10 s |
| Lightweight | measured | all 5 processes together use < 5% of one CPU core |

**What changed from the first version.** The original simulation did switch. It was one-way
(no command path), its heartbeat timeout watched the flight-controller hop instead of the
radios, loss was a step function, sequence-number loss was always 0 (every mock packet had
`seq = 0`), and it busy-polled the CPU. The current version fixes all of these. It also adds the
ground node, per-link probes, two-way deduplication, the dashboard, the launcher and the tests.

---

## How it works

```mermaid
flowchart LR
  FC["Flight controller<br/>mock_sitl.py or ArduPilot SITL"] -- "UDP 14600" --> AIR
  AIR["<b>Air node</b><br/>interface_manager.py<br/>link selection · uplink dedup"]
  AIR <-- "Wi-Fi (simulated)<br/>14601 ⇄ 14701" --> GND
  AIR <-- "LoRa (simulated)<br/>14602 ⇄ 14702" --> GND
  GND["<b>Ground node</b><br/>ground_node.py<br/>probes · downlink dedup"]
  GND -- "UDP 14550" --> GCS["telemetry_server.py → flight dashboard<br/>or QGroundControl / Mission Planner"]
  AIR -. "status 14800" .-> DASH["dashboard.py<br/>http://127.0.0.1:8080"]
  GND -. "status 14800" .-> DASH
  DASH -. "jam / ARM buttons" .-> AIR
  DASH -. "ARM / DISARM" .-> GND
```

- **Air node** (`interface_manager.py`, runs on the companion computer next to the FC). It
  decides which link is *active*, routes the FC's messages, de-duplicates uplink packets so the
  FC sees each command once, and logs every decision.
- **Ground node** (`ground_node.py`, runs next to the GCS). It sends a small **probe** on each
  link 4 times a second, de-duplicates downlink packets, and hands one clean MAVLink stream to
  any GCS app on UDP 14550.
- **Link health is measured, not assumed.** The air node knows a link is alive because probes
  arrive. It measures that link's **packet loss** from gaps in the probes' MAVLink sequence
  numbers. RSSI comes from the radio. In this simulation it comes from the channel model.

### Switching rules (`LinkSelector` in `interface_manager.py`)

| Leave Wi-Fi for LoRa when **any** of these hold (and LoRa is alive) | Return to Wi-Fi when **all** of these hold for 2 s |
|---|---|
| no Wi-Fi probe for 1.0 s | Wi-Fi probes arriving |
| Wi-Fi RSSI below −70 dBm | Wi-Fi RSSI at or above −65 dBm (5 dB hysteresis) |
| measured Wi-Fi loss above 30 % | measured Wi-Fi loss at or below 10 % |

If LoRa dies while Wi-Fi is usable, it goes straight back to Wi-Fi. If both are down the state is
`BOTH_DOWN` and the selector keeps the last choice.

### What goes on which link

| Direction | Traffic | While Wi-Fi is active | While LoRa is active |
|---|---|---|---|
| FC → GCS | `HEARTBEAT`, `COMMAND_ACK`, `STATUSTEXT`, `MISSION_ACK` | **both** links | **both** links |
| FC → GCS | everything else (attitude, position, …) | Wi-Fi | LoRa, capped at 1 Hz per message type |
| GCS → FC | everything (commands, GCS heartbeats, …) | **both** links | **both** links |
| ground → air | probe heartbeat, 4 Hz per link | its own link | its own link |
| air → GCS | `NAMED_VALUE_INT "LINK"` (0 = Wi-Fi, 1 = LoRa), 1 Hz | both | both |

Critical messages and all commands go on both radios, so a failover never drops one. The
receiver keeps the first copy and drops the second using a hash of the packet bytes over a
2 s window. MAVLink sequence numbers make every packet unique, so real repeats are never
confused with duplicates.

### Channel model (simulation only)

Each simulated link has log-distance path loss with ~1 s correlated fading. Its packet loss
rises smoothly with falling RSSI along a logistic curve. Each link also has a bandwidth limit:
LoRa is ~684 B/s, roughly SF7 / 125 kHz, enforced with a token bucket. A *jam* switch forces
100 % loss. Defaults: Wi-Fi gives −70 dBm at about 100 m and 50 % loss at about 200 m. LoRa
stays usable well beyond the 250 m flight leg.

### Ports

| Port | Who listens | What |
|---|---|---|
| UDP 14600 | air node | flight controller connects here |
| UDP 14601 / 14602 | air node | Wi-Fi / LoRa radio, air end |
| UDP 14701 / 14702 | ground node | Wi-Fi / LoRa radio, ground end |
| UDP 14550 | GCS app (telemetry_server.py, QGC, Mission Planner) | clean MAVLink stream out of the ground node |
| UDP 14555 | ground node | replies from the GCS app |
| UDP 14800 | dashboard | status reports from both nodes |
| UDP 14801 / 14802 | air / ground node | dashboard controls (jam, throttle, ARM/DISARM) |
| TCP 8080 | dashboard | web UI |
| TCP 8765 | telemetry_server.py | WebSocket for the flight dashboard |

All of them bind to 127.0.0.1 by default. `--port-offset N` shifts every one by N.

---

## Running the pieces by hand

`run_demo.py` is a convenience. Each piece is a normal script with `--help`, and you can run them
in separate terminals, starting from the repo root:

```bash
python MAVLink_Sim/dashboard.py
python MAVLink_Sim/ground_node.py
python MAVLink_Sim/interface_manager.py
python MAVLink_Sim/mock_sitl.py
python telemetry_server.py --conn udpin:127.0.0.1:14550 --allow-commands
```

Thresholds, timeouts and ports all live in one file, `MAVLink_Sim/sim_config.py`. Most can also
be overridden per run, for example
`python MAVLink_Sim/interface_manager.py --rssi-threshold -75 --recover-hold 3`.

## Using real ArduPilot SITL or a real GCS

- **QGroundControl / Mission Planner instead of the built-in dashboard:** run
  `python run_demo.py --no-gcs` and open QGC or Mission Planner, which listen on UDP 14550 by
  default. To see the active radio in QGC, open *Analyze Tools → MAVLink Inspector* and look at
  the `NAMED_VALUE_INT` `LINK` value (0 = Wi-Fi, 1 = LoRa).
- **ArduPilot SITL instead of the mock FC:** MAVProxy, started by `sim_vehicle.py`, already
  sends to 14550 by default, which would bypass the dual link. So shift the demo's ports and
  point SITL at the shifted FC port:

  ```bash
  python run_demo.py --no-mock --port-offset 100
  sim_vehicle.py -v ArduCopter --out=udp:127.0.0.1:14700
  ```

  Fly it out with GUIDED/AUTO from MAVProxy, or use the *Jam* buttons to trigger failover
  without flying.

---

## Tests

```bash
python -m unittest discover -s tests -v
```

- `tests/test_units.py` covers the deduplicator, sequence-loss tracking (including the 255 → 0
  wrap and sender restarts), the channel and bandwidth model, every switching rule (thresholds,
  hysteresis, hold time, startup grace, `BOTH_DOWN`), the dashboard's control whitelist, and the
  log analyser.
- `tests/test_end_to_end.py` starts the real processes on shifted ports and acts as the GCS
  app itself. It checks telemetry delivery, single execution of a command sent on both links,
  jam → failover with no lost vehicle, and unjam → recovery.

GitHub Actions (`.github/workflows/ci.yml`) runs these, plus a 20-second launcher smoke test, on
Windows (Python 3.9 and 3.12) and Ubuntu (Python 3.10 and 3.12).

---

## Real vs. simulated

| Real (would run unchanged on hardware) | Simulated |
|---|---|
| MAVLink routing, link selection, failover and recovery logic | RSSI: from a distance + fading model, not a radio driver |
| Per-link probes, sequence-gap loss measurement | Packet loss and bandwidth: applied by the model on the air side |
| Two-way deduplication, the command path, `COMMAND_ACK` handling | The "radios" are UDP sockets on 127.0.0.1 |
| `telemetry_server.py` (works with SITL or a Pixhawk over serial/UDP) | `mock_sitl.py` stands in for the flight controller |

**To make it a real dual-radio system you would add** a Wi-Fi RSSI source (for example from
`iw` or the adapter's driver), and a LoRa modem bridged to UDP: an SX127x/SX126x over SPI, or an
AT-command module over UART. You would then feed their RSSI into the air node in place of
`update_channel()`. The selector, the probes, the dedup and the routing do not change.

## Limitations

- No real radios yet, so throughput, latency and switching time are unmeasured on hardware.
- The channel model has no latency and no regulatory airtime limits. Real LoRa links add
  tens to hundreds of milliseconds of airtime per packet (more at higher spreading factors), and some regions (for example the EU 868 MHz
  band) also impose duty-cycle limits that cut usable throughput further.
- Video over LoRa isn't feasible and isn't attempted.
- No encryption or authentication on MAVLink, the dashboard or the WebSocket. This is acceptable
  on 127.0.0.1 for a proof of concept, but must be addressed before any real deployment.
  MAVLink 2 message signing is the natural next step.
- Single vehicle, single GCS; mesh networking is future work.

## Troubleshooting

| Problem | Fix |
|---|---|
| "These ports are already in use" | Another demo is still running, or QGC owns 14550. Stop it, or use `--port-offset 100` / `--no-gcs`. |
| Browser didn't open | Open http://127.0.0.1:8080 manually. |
| Flight dashboard map is blank | The map tiles come from OpenStreetMap and need internet; telemetry still works. |
| `pip install` tries to compile something and fails | Run `python -m pip install --upgrade pip` and retry. |
| Nothing shows *Vehicle connected* with `--no-mock` | Check SITL's `--out` points at the FC port (14600 + offset). |

## Repository layout

| Path | What it is |
|---|---|
| `run_demo.py` | one-command launcher |
| `telemetry_server.py` | MAVLink → WebSocket bridge for the flight dashboard (also works with a real Pixhawk) |
| `index.html`, `dashboard.js`, `styles.css` | flight dashboard (operator view) |
| `MAVLink_Sim/interface_manager.py` | air node: link selection, routing, uplink dedup, CSV log |
| `MAVLink_Sim/ground_node.py` | ground node: probes, downlink dedup, GCS output |
| `MAVLink_Sim/dashboard.py`, `MAVLink_Sim/web/` | link dashboard (web UI on port 8080) |
| `MAVLink_Sim/mock_sitl.py` | simulated flight controller (ArduCopter-style) |
| `MAVLink_Sim/link_base.py`, `link_wifi.py`, `link_lora.py` | simulated radio links and channel model |
| `MAVLink_Sim/metrics_monitor.py` | probe health, sequence-gap loss, position tracking |
| `MAVLink_Sim/deduplicator.py` | duplicate-packet filter |
| `MAVLink_Sim/sim_config.py` | all ports, IDs and thresholds in one place |
| `MAVLink_Sim/analyze_log.py` | run summary and plots from `logs/link_log.csv` |
| `MAVLink_Sim/wificheck.py` | standalone internet-reachability check |
| `tests/` | unit and end-to-end tests |

---

Kaushal Nilesh Chaudhari · Pune Institute of Computer Technology
