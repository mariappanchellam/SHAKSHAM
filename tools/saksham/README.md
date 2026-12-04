# SAKSHAM acceptance tools

Tools for demonstrating SAKSHAM UAS capability requirement 47 (MAVLink telemetry forwarding from the GCS
to an external system over Ethernet/UDP).

| Path | What it is |
|---|---|
| `saksham_udp_listener/` | Stands in for the external system: a Qt C++ console program which receives and checks the forwarded MAVLink on a laptop |
| `ACCEPTANCE_CHECKLIST.md` | Step-by-step acceptance procedure for clauses 47.1 to 47.5, with a results sheet |

## Building the listener

It is a small Qt console application (Qt Core and Qt Network only; Qt 5.9 or newer, Qt 6 also works).
It uses the MAVLink headers of this repository, so build it from a checkout with the MAVLink submodule:

```bash
git submodule update --init libs/mavlink/include/mavlink/v2.0
```

Then either open `saksham_udp_listener/saksham_udp_listener.pro` in Qt Creator and build, or on a
command line:

```bash
cd tools/saksham/saksham_udp_listener
```

```bash
qmake saksham_udp_listener.pro
```

```bash
make
```

On Windows use `nmake` or `mingw32-make` instead of `make`. To run the program on a laptop without Qt
installed, copy the executable into an empty folder and run `windeployqt saksham_udp_listener.exe`
there once; the folder can then be copied to the laptop.

## Using the listener

```bash
saksham_udp_listener
```

It listens on UDP port 14445 and prints a status block every two seconds: who is sending, the MAVLink
version, message rates, packet loss, and the vehicle's latest heartbeat, position, attitude and battery.
Stop it with Ctrl+C. It never sends anything back to the GCS.

For a timed acceptance run that ends with PASS or FAIL:

```bash
saksham_udp_listener --duration 60 --expect v2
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

- On Windows, allow the program through the firewall for private networks the first time it asks,
  otherwise nothing is received.
- Packet loss is measured from the vehicle's MAVLink sequence numbers, which the GCS forwards unchanged.
  It therefore includes packets lost on the radio link between vehicle and GCS, not only on the cable.
- Checksums are verified for every message of the MAVLink `ardupilotmega` dialect in this repository.
  Messages with an id outside that dialect are counted and reported, but cannot be verified.
