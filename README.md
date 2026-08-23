# MAVLink Dual-Link Medium Switching

A proof of concept for keeping a UAV's command-and-control link alive by running
Wi-Fi and LoRa in parallel and switching between them based on live link quality.

Built for search-and-rescue scenarios, where cell networks are usually congested
or down and a single radio link is a single point of failure.

## The problem

Most UAV setups use one radio. Wi-Fi gives you throughput but drops off quickly
with range. LoRa reaches much further but is too slow for anything but small
messages. Neither alone is reliable in a disaster zone, and losing C2 mid-mission
is a safety problem, not just an inconvenience.

## Approach

A companion computer sits between the flight controller and the radios, running
an Interface Manager that decides which link each MAVLink message goes out on.

```
Flight Controller ──serial──> Companion Computer ──┬── Wi-Fi ──┐
                              (Interface Manager)  │           ├──> GCS
                                                   └── LoRa ───┘
```

Wi-Fi is preferred by default. The IM watches RSSI, packet loss derived from
MAVLink sequence numbers, and missed HEARTBEATs, and moves the primary link to
LoRa when Wi-Fi degrades — then back when it recovers.

Critical messages (C2 commands, HEARTBEAT, position and health telemetry) go out
on **both** links regardless. Everything else uses the current primary. The GCS
hashes each packet and drops ones it has already seen, so duplicate commands
never execute twice.

Switching happens at the application layer rather than the network layer, which
means the decision can be per-message and MAVLink-aware.

## Running it

Requires Python 3 and `pymavlink`. Works against SITL or a real flight
controller.

```bash
pip install -r requirements.txt
python interface_manager.py --config config.yaml
```

To watch a failover, degrade the Wi-Fi link with `tc` and check the logs for the
switch event while telemetry keeps arriving at the GCS.

## What's in here

| File | Does |
|---|---|
| `interface_manager.py` | switching logic |
| `metrics_monitor.py` | RSSI, packet loss, HEARTBEAT tracking |
| `mavlink_router.py` | packet handling and routing |
| `link_wifi.py` / `link_lora.py` | per-medium abstractions |
| `deduplicator.py` | duplicate detection at the GCS |

## Limitations

Video over LoRa isn't feasible and isn't attempted. No encryption or
authentication — out of scope for a PoC, and would need addressing before any
real deployment. Single UAV only; mesh networking is future work.

## Status

Failover works and critical messages survive link loss in testing. Not
benchmarked yet — throughput and switch latency numbers are the next thing to
measure.

---

Kaushal Nilesh Chaudhari · Pune Institute of Computer Technology
