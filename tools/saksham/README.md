# SAKSHAM acceptance tools

Tools for demonstrating SAKSHAM UAS capability requirement 47 (MAVLink telemetry forwarding from the GCS
to an external system over Ethernet/UDP).

| File | What it is |
|---|---|
| `saksham_udp_listener.py` | Stands in for the external system: receives and checks the forwarded MAVLink on a laptop |
| `ACCEPTANCE_CHECKLIST.md` | Step-by-step acceptance procedure for clauses 47.1 to 47.5, with a results sheet |

## The listener

Needs Python 3.6 or newer, nothing else to install. Works on Windows, Linux and macOS.

```bash
python3 saksham_udp_listener.py
```

It listens on UDP port 14445 and prints a status block every two seconds: who is sending, the MAVLink
version, message rates, packet loss, and the vehicle's latest heartbeat, position, attitude and battery.
Stop it with Ctrl+C. It never sends anything back to the GCS.

For a timed acceptance run that ends with PASS or FAIL:

```bash
python3 saksham_udp_listener.py --duration 60 --expect v2
```

| Option | Meaning |
|---|---|
| `--port N` | UDP port to listen on (default 14445) |
| `--bind IP` | Listen only on this local IP address (default: all interfaces) |
| `--duration S` | Stop after S seconds and print PASS or FAIL; exit code 0 or 1 |
| `--expect v1` / `--expect v2` | Require every packet to be MAVLink 1.0 / 2.0 |
| `--max-loss P` | Highest packet loss in percent for a PASS (default 1.0) |
| `--csv FILE` | Also write one line per packet to a CSV file, as a record of the run |
| `--interval S` | Seconds between screen updates (default 2) |

Notes:

- On Windows, allow Python through the firewall for private networks the first time it asks, otherwise
  nothing is received.
- Packet loss is measured from the vehicle's MAVLink sequence numbers, which the GCS forwards unchanged.
  It therefore includes packets lost on the radio link between vehicle and GCS, not only on the cable.
- Checksums are verified for every message of the MAVLink `ardupilotmega` dialect in this repository.
  Messages with an id outside that table are counted and reported, but cannot be verified.
