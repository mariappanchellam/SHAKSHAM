#!/usr/bin/env python3
"""
SAKSHAM external system stand-in: receives the MAVLink that SakshamGroundControl forwards over UDP.

Run it on the laptop at the far end of the Ethernet cable. It needs Python 3.6 or newer and nothing else.

    python3 saksham_udp_listener.py                      listen on UDP port 14445 until Ctrl+C
    python3 saksham_udp_listener.py --port 15000         another port
    python3 saksham_udp_listener.py --duration 60 --expect v2
                                                         acceptance run: 60 seconds, then PASS or FAIL

Every packet is checked (framing and checksum). The screen shows who is sending, the MAVLink version,
the message rates, packet loss and the vehicle's latest heartbeat, position, attitude and battery.
The listener never sends anything back.

Packet loss is counted from gaps in the MAVLink sequence numbers. The GCS forwards the vehicle's own
sequence numbers, so packets lost on the radio link between vehicle and GCS are counted too, not only
those lost on the cable. Raise --max-loss if the radio link is known to be lossy.

Exit code of an acceptance run (--duration): 0 = PASS, 1 = FAIL.
"""

import argparse
import csv
import math
import socket
import struct
import sys
import time

# id:name:crc_extra:max_length, generated from libs/mavlink (dialect ardupilotmega)
_TABLE = """
0:HEARTBEAT:50:9 1:SYS_STATUS:124:31 2:SYSTEM_TIME:137:12 4:PING:237:14 5:CHANGE_OPERATOR_CONTROL:217:28
6:CHANGE_OPERATOR_CONTROL_ACK:104:3 7:AUTH_KEY:119:32 8:LINK_NODE_STATUS:117:36 11:SET_MODE:89:6
20:PARAM_REQUEST_READ:214:20 21:PARAM_REQUEST_LIST:159:2 22:PARAM_VALUE:220:25 23:PARAM_SET:168:23
24:GPS_RAW_INT:24:52 25:GPS_STATUS:23:101 26:SCALED_IMU:170:24 27:RAW_IMU:144:29 28:RAW_PRESSURE:67:16
29:SCALED_PRESSURE:115:16 30:ATTITUDE:39:28 31:ATTITUDE_QUATERNION:246:48 32:LOCAL_POSITION_NED:185:28
33:GLOBAL_POSITION_INT:104:28 34:RC_CHANNELS_SCALED:237:22 35:RC_CHANNELS_RAW:244:22
36:SERVO_OUTPUT_RAW:222:37 37:MISSION_REQUEST_PARTIAL_LIST:212:7 38:MISSION_WRITE_PARTIAL_LIST:9:7
39:MISSION_ITEM:254:38 40:MISSION_REQUEST:230:5 41:MISSION_SET_CURRENT:28:4 42:MISSION_CURRENT:28:2
43:MISSION_REQUEST_LIST:132:3 44:MISSION_COUNT:221:5 45:MISSION_CLEAR_ALL:232:3 46:MISSION_ITEM_REACHED:11:2
47:MISSION_ACK:153:4 48:SET_GPS_GLOBAL_ORIGIN:41:21 49:GPS_GLOBAL_ORIGIN:39:20 50:PARAM_MAP_RC:78:37
51:MISSION_REQUEST_INT:196:5 54:SAFETY_SET_ALLOWED_AREA:15:27 55:SAFETY_ALLOWED_AREA:3:25
61:ATTITUDE_QUATERNION_COV:167:72 62:NAV_CONTROLLER_OUTPUT:183:26 63:GLOBAL_POSITION_INT_COV:119:181
64:LOCAL_POSITION_NED_COV:191:225 65:RC_CHANNELS:118:42 66:REQUEST_DATA_STREAM:148:6 67:DATA_STREAM:21:4
69:MANUAL_CONTROL:243:18 70:RC_CHANNELS_OVERRIDE:124:38 73:MISSION_ITEM_INT:38:38 74:VFR_HUD:20:20
75:COMMAND_INT:158:35 76:COMMAND_LONG:152:33 77:COMMAND_ACK:143:10 80:COMMAND_CANCEL:14:4
81:MANUAL_SETPOINT:106:22 82:SET_ATTITUDE_TARGET:49:51 83:ATTITUDE_TARGET:22:37
84:SET_POSITION_TARGET_LOCAL_NED:143:53 85:POSITION_TARGET_LOCAL_NED:140:51
86:SET_POSITION_TARGET_GLOBAL_INT:5:53 87:POSITION_TARGET_GLOBAL_INT:150:51
89:LOCAL_POSITION_NED_SYSTEM_GLOBAL_OFFSET:231:28 90:HIL_STATE:183:56 91:HIL_CONTROLS:63:42
92:HIL_RC_INPUTS_RAW:54:33 93:HIL_ACTUATOR_CONTROLS:47:81 100:OPTICAL_FLOW:175:34
101:GLOBAL_VISION_POSITION_ESTIMATE:102:117 102:VISION_POSITION_ESTIMATE:158:117
103:VISION_SPEED_ESTIMATE:208:57 104:VICON_POSITION_ESTIMATE:56:116 105:HIGHRES_IMU:93:63
106:OPTICAL_FLOW_RAD:138:44 107:HIL_SENSOR:108:65 108:SIM_STATE:32:84 109:RADIO_STATUS:185:9
110:FILE_TRANSFER_PROTOCOL:84:254 111:TIMESYNC:34:16 112:CAMERA_TRIGGER:174:12 113:HIL_GPS:124:39
114:HIL_OPTICAL_FLOW:237:44 115:HIL_STATE_QUATERNION:4:64 116:SCALED_IMU2:76:24 117:LOG_REQUEST_LIST:128:6
118:LOG_ENTRY:56:14 119:LOG_REQUEST_DATA:116:12 120:LOG_DATA:134:97 121:LOG_ERASE:237:2
122:LOG_REQUEST_END:203:2 123:GPS_INJECT_DATA:250:113 124:GPS2_RAW:87:57 125:POWER_STATUS:203:6
126:SERIAL_CONTROL:220:81 127:GPS_RTK:25:35 128:GPS2_RTK:226:35 129:SCALED_IMU3:46:24
130:DATA_TRANSMISSION_HANDSHAKE:29:13 131:ENCAPSULATED_DATA:223:255 132:DISTANCE_SENSOR:85:39
133:TERRAIN_REQUEST:6:18 134:TERRAIN_DATA:229:43 135:TERRAIN_CHECK:203:8 136:TERRAIN_REPORT:1:22
137:SCALED_PRESSURE2:195:16 138:ATT_POS_MOCAP:109:120 139:SET_ACTUATOR_CONTROL_TARGET:168:43
140:ACTUATOR_CONTROL_TARGET:181:41 141:ALTITUDE:47:32 142:RESOURCE_REQUEST:72:243 143:SCALED_PRESSURE3:131:16
144:FOLLOW_TARGET:127:93 146:CONTROL_SYSTEM_STATE:103:100 147:BATTERY_STATUS:154:54
148:AUTOPILOT_VERSION:178:78 149:LANDING_TARGET:200:60 150:FLEXIFUNCTION_SET:134:42
151:FLEXIFUNCTION_READ_REQ:219:8 152:FLEXIFUNCTION_BUFFER_FUNCTION:208:8
153:FLEXIFUNCTION_BUFFER_FUNCTION_ACK:188:12 154:DIGICAM_CONFIGURE:84:15 155:FLEXIFUNCTION_DIRECTORY:22:13
156:FLEXIFUNCTION_DIRECTORY_ACK:19:6 157:FLEXIFUNCTION_COMMAND:21:15 158:FLEXIFUNCTION_COMMAND_ACK:134:14
160:FENCE_POINT:78:12 161:FENCE_FETCH_POINT:68:3 162:FENCE_STATUS:189:9 163:AHRS:127:28 164:SIMSTATE:154:44
165:HWSTATUS:21:3 166:RADIO:21:9 167:LIMITS_STATUS:144:22 168:WIND:1:12 169:DATA16:234:18
170:SERIAL_UDB_EXTRA_F2_A:73:34 171:SERIAL_UDB_EXTRA_F2_B:181:66 172:SERIAL_UDB_EXTRA_F4:22:98
173:SERIAL_UDB_EXTRA_F5:83:8 174:SERIAL_UDB_EXTRA_F6:167:48 175:SERIAL_UDB_EXTRA_F7:138:19
176:SERIAL_UDB_EXTRA_F8:234:3 177:SERIAL_UDB_EXTRA_F13:240:20 178:SERIAL_UDB_EXTRA_F14:47:24
179:SERIAL_UDB_EXTRA_F15:189:29 180:SERIAL_UDB_EXTRA_F16:52:47 181:ALTITUDES:174:4 182:AIRSPEEDS:229:40
183:SERIAL_UDB_EXTRA_F17:85:2 184:SERIAL_UDB_EXTRA_F18:159:206 185:SERIAL_UDB_EXTRA_F19:186:7
186:SERIAL_UDB_EXTRA_F20:72:29 191:MAG_CAL_PROGRESS:92:27 192:MAG_CAL_REPORT:36:54 193:EKF_STATUS_REPORT:71:26
194:PID_TUNING:98:33 195:DEEPSTALL:120:37 200:GIMBAL_REPORT:134:42 201:GIMBAL_CONTROL:205:14
214:GIMBAL_TORQUE_CMD_REPORT:69:8 215:GOPRO_HEARTBEAT:101:3 216:GOPRO_GET_REQUEST:50:3
217:GOPRO_GET_RESPONSE:202:6 218:GOPRO_SET_REQUEST:17:7 219:GOPRO_SET_RESPONSE:162:2 225:EFI_STATUS:208:65
226:RPM:207:8 230:ESTIMATOR_STATUS:163:42 231:WIND_COV:105:40 232:GPS_INPUT:151:65 233:GPS_RTCM_DATA:35:182
234:HIGH_LATENCY:150:40 235:HIGH_LATENCY2:179:42 241:VIBRATION:90:32 242:HOME_POSITION:104:60
243:SET_HOME_POSITION:85:61 244:MESSAGE_INTERVAL:95:6 245:EXTENDED_SYS_STATE:130:2 246:ADSB_VEHICLE:184:38
247:COLLISION:81:19 248:V2_EXTENSION:8:254 249:MEMORY_VECT:204:36 250:DEBUG_VECT:49:30
251:NAMED_VALUE_FLOAT:170:18 252:NAMED_VALUE_INT:44:18 253:STATUSTEXT:83:54 254:DEBUG:46:9
256:SETUP_SIGNING:71:42 257:BUTTON_CHANGE:131:9 258:PLAY_TUNE:187:232 259:CAMERA_INFORMATION:92:235
260:CAMERA_SETTINGS:146:13 261:STORAGE_INFORMATION:179:61 262:CAMERA_CAPTURE_STATUS:12:22
263:CAMERA_IMAGE_CAPTURED:133:255 264:FLIGHT_INFORMATION:49:28 265:MOUNT_ORIENTATION:26:20
266:LOGGING_DATA:193:255 267:LOGGING_DATA_ACKED:35:255 268:LOGGING_ACK:14:4
269:VIDEO_STREAM_INFORMATION:109:213 270:VIDEO_STREAM_STATUS:59:19 271:CAMERA_FOV_STATUS:22:52
275:CAMERA_TRACKING_IMAGE_STATUS:126:31 276:CAMERA_TRACKING_GEO_STATUS:18:49
280:GIMBAL_MANAGER_INFORMATION:70:33 281:GIMBAL_MANAGER_STATUS:48:13 282:GIMBAL_MANAGER_SET_ATTITUDE:123:35
283:GIMBAL_DEVICE_INFORMATION:74:144 284:GIMBAL_DEVICE_SET_ATTITUDE:99:32
285:GIMBAL_DEVICE_ATTITUDE_STATUS:137:40 286:AUTOPILOT_STATE_FOR_GIMBAL_DEVICE:210:53
287:GIMBAL_MANAGER_SET_PITCHYAW:1:23 288:GIMBAL_MANAGER_SET_MANUAL_CONTROL:20:23 290:ESC_INFO:251:46
291:ESC_STATUS:10:57 299:WIFI_CONFIG_AP:19:98 300:PROTOCOL_VERSION:217:22 301:AIS_VESSEL:243:58
310:UAVCAN_NODE_STATUS:28:17 311:UAVCAN_NODE_INFO:95:116 320:PARAM_EXT_REQUEST_READ:243:20
321:PARAM_EXT_REQUEST_LIST:88:2 322:PARAM_EXT_VALUE:243:149 323:PARAM_EXT_SET:78:147 324:PARAM_EXT_ACK:132:146
330:OBSTACLE_DISTANCE:23:167 331:ODOMETRY:91:232 332:TRAJECTORY_REPRESENTATION_WAYPOINTS:236:239
333:TRAJECTORY_REPRESENTATION_BEZIER:231:109 334:CELLULAR_STATUS:72:10 335:ISBD_LINK_STATUS:225:24
336:CELLULAR_CONFIG:245:84 339:RAW_RPM:199:5 340:UTM_GLOBAL_POSITION:99:70 350:DEBUG_FLOAT_ARRAY:232:252
360:ORBIT_EXECUTION_STATUS:11:25 370:SMART_BATTERY_INFO:75:109 373:GENERATOR_STATUS:117:42
375:ACTUATOR_OUTPUT_STATUS:251:140 380:TIME_ESTIMATE_TO_TARGET:232:20 385:TUNNEL:147:133
390:ONBOARD_COMPUTER_STATUS:156:238 395:COMPONENT_INFORMATION:0:212 400:PLAY_TUNE_V2:110:254
401:SUPPORTED_TUNES:183:6 410:EVENT:160:53 411:CURRENT_EVENT_SEQUENCE:106:3 412:REQUEST_EVENT:33:6
413:RESPONSE_EVENT_ERROR:77:7 9000:WHEEL_DISTANCE:113:137 9005:WINCH_STATUS:117:34
10001:UAVIONIX_ADSB_OUT_CFG:209:20 10002:UAVIONIX_ADSB_OUT_DYNAMIC:186:41
10003:UAVIONIX_ADSB_TRANSCEIVER_HEALTH_REPORT:4:1 11000:DEVICE_OP_READ:134:52
11001:DEVICE_OP_READ_REPLY:15:136 11002:DEVICE_OP_WRITE:234:180 11003:DEVICE_OP_WRITE_REPLY:64:5
11010:ADAP_TUNING:46:49 11011:VISION_POSITION_DELTA:106:44 11020:AOA_SSA:205:16
11030:ESC_TELEMETRY_1_TO_4:144:44 11031:ESC_TELEMETRY_5_TO_8:133:44 11032:ESC_TELEMETRY_9_TO_12:85:44
11033:OSD_PARAM_CONFIG:195:37 11034:OSD_PARAM_CONFIG_REPLY:79:5 11035:OSD_PARAM_SHOW_CONFIG:128:8
11036:OSD_PARAM_SHOW_CONFIG_REPLY:177:34 11037:OBSTACLE_DISTANCE_3D:130:28 11038:WATER_DEPTH:47:38
11039:MCU_STATUS:142:9 12900:OPEN_DRONE_ID_BASIC_ID:114:44 12901:OPEN_DRONE_ID_LOCATION:254:59
12902:OPEN_DRONE_ID_AUTHENTICATION:140:53 12903:OPEN_DRONE_ID_SELF_ID:249:46 12904:OPEN_DRONE_ID_SYSTEM:150:50
12905:OPEN_DRONE_ID_OPERATOR_ID:49:43 12915:OPEN_DRONE_ID_MESSAGE_PACK:94:249 12920:HYGROMETER_SENSOR:20:5
42000:ICAROUS_HEARTBEAT:227:1 42001:ICAROUS_KINEMATIC_BANDS:239:46
"""

MESSAGES = {}
for _entry in _TABLE.split():
    _id, _name, _crc, _len = _entry.split(":")
    MESSAGES[int(_id)] = (_name, int(_crc), int(_len))

# The messages whose content is shown. Fields are in wire order.
DECODERS = {
    0:  ("<IBBBBB",         ("custom_mode", "type", "autopilot", "base_mode", "system_status", "mavlink_version")),
    1:  ("<IIIHHhHHHHHHb",  ("present", "enabled", "health", "load", "voltage_battery", "current_battery", "drop_rate_comm",
                             "errors_comm", "e1", "e2", "e3", "e4", "battery_remaining")),
    24: ("<QiiiHHHHBB",     ("time_usec", "lat", "lon", "alt", "eph", "epv", "vel", "cog", "fix_type", "satellites_visible")),
    30: ("<Iffffff",        ("time_boot_ms", "roll", "pitch", "yaw", "rollspeed", "pitchspeed", "yawspeed")),
    33: ("<IiiiihhhH",      ("time_boot_ms", "lat", "lon", "alt", "relative_alt", "vx", "vy", "vz", "hdg")),
    74: ("<ffffhH",         ("airspeed", "groundspeed", "alt", "climb", "heading", "throttle")),
}

MAV_TYPE_GCS = 6


def x25_crc(data, crc=0xFFFF):
    for byte in data:
        tmp = byte ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


class Packet:
    __slots__ = ("version", "seq", "sysid", "compid", "msgid", "payload", "signed", "crc_ok", "known")


def parse_datagram(data):
    """Yields the MAVLink packets of one UDP datagram. Yields None for bytes which are not MAVLink."""
    pos = 0
    while pos < len(data):
        magic = data[pos]
        if magic == 0xFE and len(data) - pos >= 8:
            length = data[pos + 1]
            header_len, incompat = 6, 0
            seq, sysid, compid, msgid = data[pos + 2], data[pos + 3], data[pos + 4], data[pos + 5]
        elif magic == 0xFD and len(data) - pos >= 12:
            length = data[pos + 1]
            header_len, incompat = 10, data[pos + 2]
            seq, sysid, compid = data[pos + 4], data[pos + 5], data[pos + 6]
            msgid = data[pos + 7] | data[pos + 8] << 8 | data[pos + 9] << 16
        else:
            yield None
            return
        signed = bool(incompat & 0x01)
        total = header_len + length + 2 + (13 if signed else 0)
        if len(data) - pos < total:
            yield None
            return
        packet = Packet()
        packet.version = "v1" if magic == 0xFE else "v2"
        packet.seq, packet.sysid, packet.compid, packet.msgid, packet.signed = seq, sysid, compid, msgid, signed
        packet.payload = data[pos + header_len:pos + header_len + length]
        packet.known = msgid in MESSAGES
        if packet.known:
            crc = x25_crc(data[pos + 1:pos + header_len + length])
            crc = x25_crc(bytes([MESSAGES[msgid][1]]), crc)
            received = data[pos + header_len + length] | data[pos + header_len + length + 1] << 8
            packet.crc_ok = crc == received
        else:
            packet.crc_ok = None    # not in the table: framing only
        yield packet
        pos += total


def decode(packet):
    fmt, names = DECODERS[packet.msgid]
    size = struct.calcsize(fmt)
    payload = packet.payload[:size].ljust(size, b"\0")     # MAVLink 2 drops trailing zeros
    return dict(zip(names, struct.unpack(fmt, payload)))


class Stats:
    def __init__(self):
        self.start = time.time()
        self.datagrams = 0
        self.packets = 0
        self.bad_crc = 0
        self.not_mavlink = 0
        self.unknown = 0
        self.signed = 0
        self.versions = {"v1": 0, "v2": 0}
        self.senders = {}
        self.per_message = {}       # (sysid, msgid) -> count
        self.last_seq = {}          # (sysid, compid) -> seq
        self.lost = 0
        self.vehicles = {}          # sysid -> {message name: fields}
        self.gcs_heartbeats = 0
        self.last_packet_time = None

    def add(self, packet, sender):
        self.senders[sender] = self.senders.get(sender, 0) + 1
        if packet is None:
            self.not_mavlink += 1
            return
        if packet.crc_ok is False:
            self.bad_crc += 1
            return
        self.packets += 1
        self.last_packet_time = time.time()
        self.versions[packet.version] += 1
        self.signed += packet.signed
        self.unknown += not packet.known
        key = (packet.sysid, packet.msgid)
        self.per_message[key] = self.per_message.get(key, 0) + 1
        source = (packet.sysid, packet.compid)
        if source in self.last_seq:
            self.lost += (packet.seq - self.last_seq[source] - 1) & 0xFF
        self.last_seq[source] = packet.seq
        if packet.msgid in DECODERS:
            fields = decode(packet)
            if packet.msgid == 0 and fields["type"] == MAV_TYPE_GCS:
                self.gcs_heartbeats += 1
            else:
                self.vehicles.setdefault(packet.sysid, {})[MESSAGES[packet.msgid][0]] = fields

    def vehicle_packets(self):
        return sum(count for (sysid, _), count in self.per_message.items() if sysid in self.vehicles)

    def loss_percent(self):
        total = self.packets + self.lost
        return 100.0 * self.lost / total if total else 0.0


def vehicle_lines(sysid, data):
    lines = []
    hb = data.get("HEARTBEAT")
    if hb:
        lines.append("  heartbeat   type %d, autopilot %d, %s, custom mode %d" % (
            hb["type"], hb["autopilot"], "ARMED" if hb["base_mode"] & 0x80 else "disarmed", hb["custom_mode"]))
    pos = data.get("GLOBAL_POSITION_INT")
    if pos:
        lines.append("  position    lat %.7f  lon %.7f  alt %.1f m (AMSL)  %.1f m (above home)  heading %s" % (
            pos["lat"] / 1e7, pos["lon"] / 1e7, pos["alt"] / 1000.0, pos["relative_alt"] / 1000.0,
            "-" if pos["hdg"] == 0xFFFF else "%.0f deg" % (pos["hdg"] / 100.0)))
    gps = data.get("GPS_RAW_INT")
    if gps:
        lines.append("  gps         fix type %d, %d satellites" % (gps["fix_type"], gps["satellites_visible"]))
    att = data.get("ATTITUDE")
    if att:
        lines.append("  attitude    roll %.1f  pitch %.1f  yaw %.1f deg" % tuple(
            math.degrees(att[k]) for k in ("roll", "pitch", "yaw")))
    hud = data.get("VFR_HUD")
    if hud:
        lines.append("  speed       ground %.1f m/s  climb %.1f m/s  throttle %d %%" % (
            hud["groundspeed"], hud["climb"], hud["throttle"]))
    sys_status = data.get("SYS_STATUS")
    if sys_status:
        lines.append("  battery     %.2f V  %s" % (
            sys_status["voltage_battery"] / 1000.0,
            "" if sys_status["battery_remaining"] < 0 else "%d %%" % sys_status["battery_remaining"]))
    return lines


def report(stats, port, final=False):
    elapsed = max(time.time() - stats.start, 0.001)
    out = []
    out.append("=" * 78)
    out.append("SAKSHAM UDP listener  port %d  %s  running %.0f s" % (port, time.strftime("%Y-%m-%d %H:%M:%S"), elapsed))
    if not stats.datagrams:
        out.append("Nothing received yet. Check: forwarding enabled on the GCS, this computer's IP address")
        out.append("and this port entered there, cable connected, firewall allows UDP port %d." % port)
        return "\n".join(out)
    out.append("Sender(s)        " + ", ".join("%s:%d" % s for s in stats.senders))
    out.append("MAVLink packets  %d valid (%.1f per second)   MAVLink 1.0: %d   MAVLink 2.0: %d%s" % (
        stats.packets, stats.packets / elapsed, stats.versions["v1"], stats.versions["v2"],
        "   signed: %d" % stats.signed if stats.signed else ""))
    out.append("Errors           bad checksum: %d   not MAVLink: %d   lost (sequence gaps): %d = %.2f %%" % (
        stats.bad_crc, stats.not_mavlink, stats.lost, stats.loss_percent()))
    if stats.unknown:
        out.append("                 %d packets with a message id outside the table (checksum not verified)" % stats.unknown)
    out.append("GCS heartbeats   %d" % stats.gcs_heartbeats)
    if not stats.vehicles:
        out.append("No vehicle data yet: the GCS is reachable but is not forwarding a vehicle.")
    for sysid in sorted(stats.vehicles):
        out.append("Vehicle, system id %d" % sysid)
        out.extend(vehicle_lines(sysid, stats.vehicles[sysid]))
    out.append("Messages (system id / message / count / per second)")
    rows = sorted(stats.per_message.items(), key=lambda item: (item[0][0], -item[1]))
    for (sysid, msgid), count in rows if final else rows[:18]:
        name = MESSAGES[msgid][0] if msgid in MESSAGES else "id %d" % msgid
        out.append("  %3d  %-34s %7d  %6.1f" % (sysid, name, count, count / elapsed))
    if not final and len(rows) > 18:
        out.append("  ... and %d more" % (len(rows) - 18))
    return "\n".join(out)


def verdict(stats, args):
    """Returns the list of (ok, text) checks of an acceptance run."""
    checks = []
    checks.append((stats.packets > 0, "MAVLink received over UDP on port %d (%d valid packets)" % (args.port, stats.packets)))
    checks.append((bool(stats.vehicles), "vehicle telemetry present (system id %s)" % (
        ", ".join(str(s) for s in sorted(stats.vehicles)) or "none")))
    checks.append((stats.bad_crc == 0 and stats.not_mavlink == 0,
                   "no corrupt data (bad checksum %d, not MAVLink %d)" % (stats.bad_crc, stats.not_mavlink)))
    checks.append((stats.loss_percent() <= args.max_loss,
                   "packet loss %.2f %% (limit %.1f %%)" % (stats.loss_percent(), args.max_loss)))
    if args.expect:
        other = "v1" if args.expect == "v2" else "v2"
        label = {"v1": "MAVLink 1.0", "v2": "MAVLink 2.0"}
        checks.append((stats.versions[args.expect] > 0 and stats.versions[other] == 0,
                       "all packets are %s (%d %s, %d %s)" % (label[args.expect], stats.versions[args.expect],
                                                              label[args.expect], stats.versions[other], label[other])))
    return checks


def main():
    parser = argparse.ArgumentParser(description="Receives and checks the MAVLink forwarded by SakshamGroundControl over UDP.")
    parser.add_argument("--port", type=int, default=14445, help="UDP port to listen on (default 14445)")
    parser.add_argument("--bind", default="0.0.0.0", help="local IP address to listen on (default: all interfaces)")
    parser.add_argument("--duration", type=float, help="acceptance run: stop after this many seconds and print PASS or FAIL")
    parser.add_argument("--expect", choices=("v1", "v2"), help="acceptance run: require that every packet has this MAVLink version")
    parser.add_argument("--max-loss", type=float, default=1.0, help="acceptance run: highest packet loss in percent (default 1.0)")
    parser.add_argument("--interval", type=float, default=2.0, help="seconds between screen updates (default 2)")
    parser.add_argument("--csv", help="also write every packet to this CSV file (time, sender, version, ids, sequence, length)")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind((args.bind, args.port))
    except OSError as error:
        sys.exit("Cannot listen on %s port %d: %s" % (args.bind, args.port, error))
    sock.settimeout(0.2)

    csv_file = open(args.csv, "w", newline="") if args.csv else None
    writer = csv.writer(csv_file) if csv_file else None
    if writer:
        writer.writerow(["time", "sender_ip", "sender_port", "mavlink_version", "system_id", "component_id",
                         "message_id", "message", "sequence", "payload_length", "checksum_ok"])

    stats = Stats()
    next_report = time.time() + args.interval
    print("Listening on UDP %s:%d. Ctrl+C to stop." % (args.bind, args.port))
    try:
        while args.duration is None or time.time() - stats.start < args.duration:
            try:
                data, sender = sock.recvfrom(65535)
            except socket.timeout:
                data = None
            if data:
                stats.datagrams += 1
                for packet in parse_datagram(data):
                    stats.add(packet, sender)
                    if writer and packet is not None:
                        writer.writerow(["%.3f" % time.time(), sender[0], sender[1], packet.version, packet.sysid, packet.compid,
                                         packet.msgid, MESSAGES[packet.msgid][0] if packet.known else "",
                                         packet.seq, len(packet.payload), {True: 1, False: 0, None: ""}[packet.crc_ok]])
            if time.time() >= next_report:
                print(report(stats, args.port), flush=True)
                next_report = time.time() + args.interval
    except KeyboardInterrupt:
        pass
    finally:
        if csv_file:
            csv_file.close()

    print(report(stats, args.port, final=True))
    if args.duration is None:
        return 0
    print("-" * 78)
    checks = verdict(stats, args)
    for ok, text in checks:
        print("%s  %s" % ("PASS" if ok else "FAIL", text))
    passed = all(ok for ok, _ in checks)
    print("RESULT: %s" % ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
