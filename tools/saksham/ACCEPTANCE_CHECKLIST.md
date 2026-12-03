# SAKSHAM UAS capability requirement 47 — acceptance checklist

| | |
|---|---|
| GCS software | SakshamGroundControl, version: ______________ |
| GCS hardware / serial no. | ______________ |
| Vehicle / autopilot firmware | ______________ |
| Date / place | ______________ |
| Tested by / witnessed by | ______________ / ______________ |

## What is needed

- The GCS with SakshamGroundControl installed, and a vehicle connected to it (or a simulator) so that
  there is telemetry to forward.
- A laptop as the external system, with Python 3.6 or newer and `saksham_udp_listener.py` from this folder.
- The Cat-6 Ethernet cable, 5 m, that is supplied with the system.
- An HDMI monitor and HDMI cable.
- A tape measure.

## Setup

1. Connect the laptop to the GCS's RJ-45 port with the 5 m Cat-6 cable.
2. Give both ends a fixed IP address in the same network. Example used below:
   GCS `192.168.10.1`, laptop `192.168.10.2`, subnet mask `255.255.255.0`.
3. On the laptop, allow incoming UDP on port 14445 in the firewall.
4. On the laptop, check the cable link first: `ping 192.168.10.1` must answer.
5. On the GCS open **Application Settings > MAVLink**. The forwarding controls are in the
   *Ground Station* box.

Record the addresses actually used: GCS ______________  laptop ______________

## 47.1 — MAVLink 2.0 / MAVLink 1.0 data to the external system on the RJ-45 interface

| # | Step | Expected | Result |
|---|---|---|---|
| 1.1 | Laptop: note the link speed of the Ethernet adapter (adapter status / `ethtool`). | 100 Mb/s or 1000 Mb/s, link up | ☐ Pass ☐ Fail — speed: ______ |
| 1.2 | GCS: set *External system IP address* to the laptop's address, *External system UDP port* to `14445`, *Forwarded MAVLink version* to **MAVLink 2.0**, tick *Enable MAVLink forwarding*. | Status line reads "Forwarding to <address>:14445 - N messages sent" and N keeps rising | ☐ Pass ☐ Fail |
| 1.3 | Laptop: `python3 saksham_udp_listener.py --duration 60 --expect v2` | `RESULT: PASS`. Sender shown is the GCS's address. The vehicle's heartbeat, position and attitude are shown and follow the vehicle. | ☐ Pass ☐ Fail |
| 1.4 | GCS: change *Forwarded MAVLink version* to **MAVLink 1.0**. Laptop: `python3 saksham_udp_listener.py --duration 60 --expect v1` | `RESULT: PASS`, all packets MAVLink 1.0 | ☐ Pass ☐ Fail |
| 1.5 | Laptop: start the listener without options. Disconnect the Wi-Fi and any other network of the laptop and of the GCS, leaving only the cable. | Data keeps arriving: it travels over the RJ-45 cable | ☐ Pass ☐ Fail |
| 1.6 | Unplug the Ethernet cable for 10 seconds, plug it in again. | Data stops while unplugged and resumes by itself after plugging in | ☐ Pass ☐ Fail |

Notes for 47.1:

- In MAVLink 1.0 mode, messages with an id above 255 are not forwarded; MAVLink 1.0 cannot carry them.
- With *Same as vehicle*, each message is forwarded exactly as the vehicle sent it. Use the two fixed
  settings for steps 1.3 and 1.4 so that the `--expect` check is unambiguous.
- The packet loss the listener reports includes loss on the radio link between vehicle and GCS. If the
  run fails on loss only, compare with the loss shown on the GCS (*MAVLink Link Status*) before blaming
  the cable; `--max-loss` sets the limit.

## 47.2 — Provision to enable telemetry forwarding over UDP

| # | Step | Expected | Result |
|---|---|---|---|
| 2.1 | Laptop: start the listener without options. GCS: untick *Enable MAVLink forwarding*. | Status line reads "Forwarding is off". On the laptop the packet count stops rising. | ☐ Pass ☐ Fail |
| 2.2 | GCS: tick *Enable MAVLink forwarding* again. Do not restart the application. | Within a few seconds the count on the laptop rises again | ☐ Pass ☐ Fail |
| 2.3 | Close and reopen SakshamGroundControl. | Forwarding is still enabled with the same address and port, and data arrives without touching the settings | ☐ Pass ☐ Fail |
| 2.4 | (Optional) Laptop: capture with Wireshark, filter `udp.port == 14445`. | Packets are UDP, from the GCS's address to the laptop's address, port 14445 | ☐ Pass ☐ Fail ☐ Not done |

## 47.3 — External system IP address and port are user configurable

| # | Step | Expected | Result |
|---|---|---|---|
| 3.1 | Laptop: run two listeners in two windows: `--port 14445` and `--port 15000`. GCS: change *External system UDP port* to `15000`. Do not restart. | The 14445 listener stops receiving, the 15000 listener starts | ☐ Pass ☐ Fail |
| 3.2 | Change the laptop's IP address (example `192.168.10.3`) and enter the new address on the GCS. | Data arrives at the new address | ☐ Pass ☐ Fail |
| 3.3 | GCS: enter an address where no system is connected (example `192.168.10.99`). | The laptop receives nothing. The GCS keeps working normally with the vehicle. | ☐ Pass ☐ Fail |
| 3.4 | Restore the laptop's address and port `14445` on the GCS. | Data arrives again | ☐ Pass ☐ Fail |

## 47.4 — HDMI port on the GCS for sharing the feed

| # | Step | Expected | Result |
|---|---|---|---|
| 4.1 | Inspect the GCS. | An HDMI output port is present. Type (HDMI / mini / micro): ______ | ☐ Pass ☐ Fail |
| 4.2 | Connect the monitor to the HDMI port while SakshamGroundControl shows the live video. | The monitor shows the GCS feed. Resolution shown: ______ | ☐ Pass ☐ Fail |
| 4.3 | Keep MAVLink forwarding running (listener on the laptop) while the HDMI monitor is connected, for 5 minutes. | Both keep working together: video on the monitor, telemetry on the laptop | ☐ Pass ☐ Fail |

## 47.5 — Interface cable: Cat-6 standard Ethernet cable, 5 m

| # | Step | Expected | Result |
|---|---|---|---|
| 5.1 | Read the marking printed on the cable jacket. | Marked Cat-6 (or `CAT6` / `Category 6`). Marking: ______________ | ☐ Pass ☐ Fail |
| 5.2 | Measure the cable, connector to connector. | 5 m. Measured: ______ m | ☐ Pass ☐ Fail |
| 5.3 | Confirm that steps 1.1 to 1.6 were done with this cable. | Yes | ☐ Pass ☐ Fail |

## Additional checks (not part of clause 47)

| # | Step | Expected | Result |
|---|---|---|---|
| A.1 | Forwarding is one way. From the laptop send any UDP data to the GCS (for example run a second ground station pointed at the GCS's address). | Nothing changes on the GCS: no extra vehicle appears, the real vehicle's data is unaffected | ☐ Pass ☐ Fail ☐ Not done |
| A.2 | Run the listener for 30 minutes with `--duration 1800 --csv run.csv` during a flight or simulation. | `RESULT: PASS`; keep `run.csv` as the record | ☐ Pass ☐ Fail ☐ Not done |

## Summary

| Clause | Requirement | Result |
|---|---|---|
| 47.1 | MAVLink 2.0 / 1.0 data to the external system on RJ-45 | ☐ Pass ☐ Fail |
| 47.2 | Provision to enable telemetry forwarding over UDP | ☐ Pass ☐ Fail |
| 47.3 | External system IP address and port user configurable | ☐ Pass ☐ Fail |
| 47.4 | HDMI port on the GCS for sharing the feed | ☐ Pass ☐ Fail |
| 47.5 | Cat-6 Ethernet cable, 5 m | ☐ Pass ☐ Fail |

Remarks: ______________________________________________________________

Signatures: ______________________  ______________________
