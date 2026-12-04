/****************************************************************************
 *
 * SAKSHAM external system stand-in.
 *
 * Receives the MAVLink that SakshamGroundControl forwards over UDP, checks
 * every packet (framing and checksum) and shows who is sending, the MAVLink
 * version, the message rates, packet loss and the vehicle's latest
 * heartbeat, position, attitude and battery. It never sends anything back.
 *
 * With --duration it is an acceptance run which ends with PASS or FAIL
 * (exit code 0 or 1).
 *
 * Packet loss is counted from gaps in the MAVLink sequence numbers. The GCS
 * forwards the vehicle's own sequence numbers, so packets lost on the radio
 * link between vehicle and GCS are counted too, not only those lost on the
 * cable.
 *
 ****************************************************************************/

#include <QCommandLineParser>
#include <QCoreApplication>
#include <QDateTime>
#include <QElapsedTimer>
#include <QFile>
#include <QHostAddress>
#include <QMap>
#include <QNetworkDatagram>
#include <QPair>
#include <QStringList>
#include <QTextStream>
#include <QTimer>
#include <QUdpSocket>
#include <QtMath>

#include <algorithm>
#include <csignal>

#define MAVLINK_USE_MESSAGE_INFO
#include <ardupilotmega/mavlink.h>

static volatile std::sig_atomic_t g_interrupted = 0;
static void onInterrupt(int) { g_interrupted = 1; }

/// Latest values of one vehicle
struct VehicleState
{
    bool haveHeartbeat = false, havePosition = false, haveGps = false, haveAttitude = false, haveHud = false, haveSysStatus = false;
    mavlink_heartbeat_t             heartbeat;
    mavlink_global_position_int_t   position;
    mavlink_gps_raw_int_t           gps;
    mavlink_attitude_t              attitude;
    mavlink_vfr_hud_t               hud;
    mavlink_sys_status_t            sysStatus;
};

struct Options
{
    quint16         port        = 14445;
    QHostAddress    bind        = QHostAddress::AnyIPv4;
    double          duration    = 0;        ///< seconds, 0: run until interrupted
    int             expect      = 0;        ///< 0: any, 1: MAVLink 1.0, 2: MAVLink 2.0
    double          maxLoss     = 1.0;      ///< percent
    double          interval    = 2.0;      ///< seconds
    QString         csvFile;
};

class Listener : public QObject
{
    Q_OBJECT

public:
    Listener(const Options& options, QObject* parent = nullptr)
        : QObject(parent)
        , _options(options)
        , _out(stdout)
    {
    }

    bool start(void)
    {
        if (!_socket.bind(_options.bind, _options.port, QUdpSocket::ShareAddress | QUdpSocket::ReuseAddressHint)) {
            QTextStream(stderr) << "Cannot listen on " << _options.bind.toString() << " port " << _options.port
                                << ": " << _socket.errorString() << "\n";
            return false;
        }
        if (!_options.csvFile.isEmpty()) {
            _csvFile.setFileName(_options.csvFile);
            if (!_csvFile.open(QIODevice::WriteOnly | QIODevice::Text)) {
                QTextStream(stderr) << "Cannot write " << _options.csvFile << ": " << _csvFile.errorString() << "\n";
                return false;
            }
            _csv.setDevice(&_csvFile);
            _csv << "time,sender_ip,sender_port,mavlink_version,system_id,component_id,message_id,message,sequence,payload_length,checksum_ok\n";
        }

        connect(&_socket, &QUdpSocket::readyRead, this, &Listener::_readDatagrams);

        _elapsed.start();
        _out << "Listening on UDP " << _options.bind.toString() << ":" << _options.port << ". Ctrl+C to stop.\n";
        _out.flush();

        connect(&_reportTimer, &QTimer::timeout, this, [this]() { _report(false); });
        _reportTimer.start(qMax(100, int(_options.interval * 1000)));

        // Ctrl+C and the end of an acceptance run are both picked up here
        connect(&_pollTimer, &QTimer::timeout, this, &Listener::_poll);
        _pollTimer.start(100);

        return true;
    }

    /// @return Process exit code
    int finish(void)
    {
        _reportTimer.stop();
        _pollTimer.stop();
        _readDatagrams();
        if (_csvFile.isOpen()) {
            _csv.flush();
            _csvFile.close();
        }

        _report(true);
        if (_options.duration <= 0) {
            return 0;
        }

        _out << QString(78, '-') << "\n";
        bool passed = true;
        auto check = [this, &passed](bool ok, const QString& text) {
            _out << (ok ? "PASS  " : "FAIL  ") << text << "\n";
            passed = passed && ok;
        };

        QStringList vehicleIds;
        for (int sysId : _vehicles.keys()) {
            vehicleIds << QString::number(sysId);
        }
        check(_packets > 0,             QString("MAVLink received over UDP on port %1 (%2 valid packets)").arg(_options.port).arg(_packets));
        check(!_vehicles.isEmpty(),     QString("vehicle telemetry present (system id %1)").arg(vehicleIds.isEmpty() ? QString("none") : vehicleIds.join(", ")));
        check(_badCrc == 0 && _notMavlink == 0,
                                        QString("no corrupt data (bad checksum %1, not MAVLink %2)").arg(_badCrc).arg(_notMavlink));
        check(_lossPercent() <= _options.maxLoss,
                                        QString("packet loss %1 % (limit %2 %)").arg(_lossPercent(), 0, 'f', 2).arg(_options.maxLoss, 0, 'f', 1));
        if (_options.expect == 1) {
            check(_v1 > 0 && _v2 == 0,  QString("all packets are MAVLink 1.0 (%1 MAVLink 1.0, %2 MAVLink 2.0)").arg(_v1).arg(_v2));
        } else if (_options.expect == 2) {
            check(_v2 > 0 && _v1 == 0,  QString("all packets are MAVLink 2.0 (%1 MAVLink 2.0, %2 MAVLink 1.0)").arg(_v2).arg(_v1));
        }
        _out << "RESULT: " << (passed ? "PASS" : "FAIL") << "\n";
        _out.flush();

        return passed ? 0 : 1;
    }

private slots:
    void _poll(void)
    {
        if (g_interrupted || (_options.duration > 0 && _elapsed.elapsed() >= qint64(_options.duration * 1000))) {
            QCoreApplication::quit();
        }
    }

    void _readDatagrams(void)
    {
        while (_socket.hasPendingDatagrams()) {
            QNetworkDatagram datagram = _socket.receiveDatagram();
            if (datagram.isValid()) {
                _datagrams++;
                _parseDatagram(datagram.data(), datagram.senderAddress(), datagram.senderPort());
            }
        }
    }

private:
    void _parseDatagram(const QByteArray& data, const QHostAddress& senderAddress, int senderPort)
    {
        const QString sender = QString("%1:%2").arg(QHostAddress(senderAddress.toIPv4Address()).toString()).arg(senderPort);
        _senders[sender]++;

        // A datagram holds whole packets, so every datagram is parsed on its own
        mavlink_message_t   rxMessage, message;
        mavlink_status_t    rxStatus, status;
        memset(&rxMessage, 0, sizeof(rxMessage));
        memset(&rxStatus, 0, sizeof(rxStatus));

        int frames = 0;
        for (int i = 0; i < data.size(); i++) {
            const uint8_t framing = mavlink_frame_char_buffer(&rxMessage, &rxStatus, static_cast<uint8_t>(data[i]), &message, &status);

            if (framing == MAVLINK_FRAMING_INCOMPLETE) {
                continue;
            }
            frames++;

            // The parser cannot verify a message it has no definition for and reports it as a bad checksum
            const bool known        = mavlink_get_msg_entry(message.msgid) != nullptr;
            const bool checksumOk   = framing == MAVLINK_FRAMING_OK;
            if (_csv.device()) {
                _csv << QString::number(QDateTime::currentMSecsSinceEpoch() / 1000.0, 'f', 3) << ","
                     << QHostAddress(senderAddress.toIPv4Address()).toString() << "," << senderPort << ","
                     << (message.magic == MAVLINK_STX_MAVLINK1 ? "v1" : "v2") << ","
                     << message.sysid << "," << message.compid << "," << message.msgid << ","
                     << _messageName(message.msgid, false) << "," << message.seq << "," << message.len << ","
                     << (known ? (checksumOk ? "1" : "0") : "") << "\n";
            }
            if (known && !checksumOk) {
                _badCrc++;
                continue;
            }
            _addPacket(message, known);
        }
        if (frames == 0 || rxStatus.parse_state != MAVLINK_PARSE_STATE_IDLE) {
            _notMavlink++;
        }
    }

    void _addPacket(const mavlink_message_t& message, bool known)
    {
        _packets++;
        if (message.magic == MAVLINK_STX_MAVLINK1) {
            _v1++;
        } else {
            _v2++;
            if (message.incompat_flags & MAVLINK_IFLAG_SIGNED) {
                _signedPackets++;
            }
        }
        if (!known) {
            _unknown++;
        }
        _perMessage[qMakePair(int(message.sysid), quint32(message.msgid))]++;

        const QPair<int, int> source(message.sysid, message.compid);
        if (_lastSeq.contains(source)) {
            _lost += quint8(message.seq - _lastSeq[source] - 1);
        }
        _lastSeq[source] = message.seq;

        if (!known) {
            return;
        }
        if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            mavlink_heartbeat_t heartbeat;
            mavlink_msg_heartbeat_decode(&message, &heartbeat);
            if (heartbeat.type == MAV_TYPE_GCS) {
                _gcsHeartbeats++;
            } else {
                VehicleState& vehicle = _vehicles[message.sysid];
                vehicle.heartbeat = heartbeat;
                vehicle.haveHeartbeat = true;
            }
            return;
        }
        if (!_vehicles.contains(message.sysid)) {
            // Only a system which has shown a vehicle heartbeat is a vehicle
            return;
        }
        VehicleState& vehicle = _vehicles[message.sysid];
        switch (message.msgid) {
        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
            mavlink_msg_global_position_int_decode(&message, &vehicle.position);
            vehicle.havePosition = true;
            break;
        case MAVLINK_MSG_ID_GPS_RAW_INT:
            mavlink_msg_gps_raw_int_decode(&message, &vehicle.gps);
            vehicle.haveGps = true;
            break;
        case MAVLINK_MSG_ID_ATTITUDE:
            mavlink_msg_attitude_decode(&message, &vehicle.attitude);
            vehicle.haveAttitude = true;
            break;
        case MAVLINK_MSG_ID_VFR_HUD:
            mavlink_msg_vfr_hud_decode(&message, &vehicle.hud);
            vehicle.haveHud = true;
            break;
        case MAVLINK_MSG_ID_SYS_STATUS:
            mavlink_msg_sys_status_decode(&message, &vehicle.sysStatus);
            vehicle.haveSysStatus = true;
            break;
        }
    }

    static QString _messageName(quint32 msgId, bool fallbackToId)
    {
        const mavlink_message_info_t* info = mavlink_get_message_info_by_id(msgId);
        if (info) {
            return QString::fromLatin1(info->name);
        }
        return fallbackToId ? QString("id %1").arg(msgId) : QString();
    }

    double _lossPercent(void) const
    {
        const quint64 total = _packets + _lost;
        return total ? 100.0 * _lost / total : 0.0;
    }

    void _report(bool final)
    {
        const double seconds = qMax(_elapsed.elapsed() / 1000.0, 0.001);

        _out << QString(78, '=') << "\n";
        _out << "SAKSHAM UDP listener  port " << _options.port << "  "
             << QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss") << "  running " << QString::number(seconds, 'f', 0) << " s\n";
        if (_datagrams == 0) {
            _out << "Nothing received yet. Check: forwarding enabled on the GCS, this computer's IP address\n"
                 << "and this port entered there, cable connected, firewall allows UDP port " << _options.port << ".\n";
            _out.flush();
            return;
        }

        _out << "Sender(s)        " << QStringList(_senders.keys()).join(", ") << "\n";
        _out << "MAVLink packets  " << _packets << " valid (" << QString::number(_packets / seconds, 'f', 1) << " per second)"
             << "   MAVLink 1.0: " << _v1 << "   MAVLink 2.0: " << _v2;
        if (_signedPackets) {
            _out << "   signed: " << _signedPackets;
        }
        _out << "\n";
        _out << "Errors           bad checksum: " << _badCrc << "   not MAVLink: " << _notMavlink
             << "   lost (sequence gaps): " << _lost << " = " << QString::number(_lossPercent(), 'f', 2) << " %\n";
        if (_unknown) {
            _out << "                 " << _unknown << " packets with a message id outside the MAVLink dialect (checksum not verified)\n";
        }
        _out << "GCS heartbeats   " << _gcsHeartbeats << "\n";

        if (_vehicles.isEmpty()) {
            _out << "No vehicle data yet: the GCS is reachable but is not forwarding a vehicle.\n";
        }
        for (auto it = _vehicles.constBegin(); it != _vehicles.constEnd(); ++it) {
            const VehicleState& v = it.value();
            _out << "Vehicle, system id " << it.key() << "\n";
            if (v.haveHeartbeat) {
                _out << QString("  heartbeat   type %1, autopilot %2, %3, custom mode %4\n")
                        .arg(v.heartbeat.type).arg(v.heartbeat.autopilot)
                        .arg(v.heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED ? "ARMED" : "disarmed").arg(v.heartbeat.custom_mode);
            }
            if (v.havePosition) {
                _out << QString("  position    lat %1  lon %2  alt %3 m (AMSL)  %4 m (above home)  heading %5\n")
                        .arg(v.position.lat / 1e7, 0, 'f', 7).arg(v.position.lon / 1e7, 0, 'f', 7)
                        .arg(v.position.alt / 1000.0, 0, 'f', 1).arg(v.position.relative_alt / 1000.0, 0, 'f', 1)
                        .arg(v.position.hdg == UINT16_MAX ? QString("-") : QString("%1 deg").arg(v.position.hdg / 100.0, 0, 'f', 0));
            }
            if (v.haveGps) {
                _out << QString("  gps         fix type %1, %2 satellites\n").arg(v.gps.fix_type).arg(v.gps.satellites_visible);
            }
            if (v.haveAttitude) {
                _out << QString("  attitude    roll %1  pitch %2  yaw %3 deg\n")
                        .arg(qRadiansToDegrees(v.attitude.roll), 0, 'f', 1).arg(qRadiansToDegrees(v.attitude.pitch), 0, 'f', 1)
                        .arg(qRadiansToDegrees(v.attitude.yaw), 0, 'f', 1);
            }
            if (v.haveHud) {
                _out << QString("  speed       ground %1 m/s  climb %2 m/s  throttle %3 %\n")
                        .arg(v.hud.groundspeed, 0, 'f', 1).arg(v.hud.climb, 0, 'f', 1).arg(v.hud.throttle);
            }
            if (v.haveSysStatus) {
                _out << QString("  battery     %1 V  %2\n").arg(v.sysStatus.voltage_battery / 1000.0, 0, 'f', 2)
                        .arg(v.sysStatus.battery_remaining < 0 ? QString() : QString("%1 %").arg(v.sysStatus.battery_remaining));
            }
        }

        _out << "Messages (system id / message / count / per second)\n";
        typedef QPair<QPair<int, quint32>, quint64> Row;
        QList<Row> rows;
        for (auto it = _perMessage.constBegin(); it != _perMessage.constEnd(); ++it) {
            rows.append(qMakePair(it.key(), it.value()));
        }
        std::stable_sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) {
            return a.first.first != b.first.first ? a.first.first < b.first.first : a.second > b.second;
        });
        const int maxRows = final ? rows.count() : qMin(18, int(rows.count()));
        for (int i = 0; i < maxRows; i++) {
            _out << QString("  %1  %2 %3  %4\n")
                    .arg(rows[i].first.first, 3).arg(_messageName(rows[i].first.second, true), -34)
                    .arg(rows[i].second, 7).arg(rows[i].second / seconds, 6, 'f', 1);
        }
        if (maxRows < rows.count()) {
            _out << "  ... and " << rows.count() - maxRows << " more\n";
        }
        _out.flush();
    }

    Options         _options;
    QUdpSocket      _socket;
    QTextStream     _out;
    QFile           _csvFile;
    QTextStream     _csv;
    QElapsedTimer   _elapsed;
    QTimer          _reportTimer;
    QTimer          _pollTimer;

    quint64 _datagrams      = 0;
    quint64 _packets        = 0;
    quint64 _badCrc         = 0;
    quint64 _notMavlink     = 0;
    quint64 _unknown        = 0;
    quint64 _signedPackets  = 0;
    quint64 _v1             = 0;
    quint64 _v2             = 0;
    quint64 _lost           = 0;
    quint64 _gcsHeartbeats  = 0;

    QMap<QString, quint64>                  _senders;
    QMap<QPair<int, quint32>, quint64>      _perMessage;    ///< key: system id, message id
    QMap<QPair<int, int>, quint8>           _lastSeq;       ///< key: system id, component id
    QMap<int, VehicleState>                 _vehicles;      ///< key: system id
};

int main(int argc, char* argv[])
{
    QCoreApplication app(argc, argv);
    QCoreApplication::setApplicationName("saksham_udp_listener");

    QCommandLineParser parser;
    parser.setApplicationDescription("Receives and checks the MAVLink forwarded by SakshamGroundControl over UDP.");
    parser.addHelpOption();
    parser.addOptions({
        { "port",       "UDP port to listen on (default 14445).",                                               "port",     "14445" },
        { "bind",       "Local IP address to listen on (default: all interfaces).",                             "address" },
        { "duration",   "Acceptance run: stop after this many seconds and print PASS or FAIL.",                 "seconds" },
        { "expect",     "Acceptance run: require that every packet has this MAVLink version, v1 or v2.",        "version" },
        { "max-loss",   "Acceptance run: highest packet loss in percent (default 1.0).",                        "percent",  "1.0" },
        { "interval",   "Seconds between screen updates (default 2).",                                          "seconds",  "2" },
        { "csv",        "Also write every packet to this CSV file.",                                            "file" },
    });
    parser.process(app);

    QTextStream err(stderr);
    Options options;
    bool ok = true;

    const uint port = parser.value("port").toUInt(&ok);
    if (!ok || port < 1 || port > 65535) {
        err << "--port must be 1 to 65535\n";
        return 2;
    }
    options.port = quint16(port);
    if (parser.isSet("bind") && !options.bind.setAddress(parser.value("bind"))) {
        err << "--bind must be an IP address\n";
        return 2;
    }
    if (parser.isSet("duration")) {
        options.duration = parser.value("duration").toDouble(&ok);
        if (!ok || options.duration <= 0) {
            err << "--duration must be a number of seconds above 0\n";
            return 2;
        }
    }
    if (parser.isSet("expect")) {
        const QString expect = parser.value("expect").toLower();
        options.expect = expect == "v1" ? 1 : (expect == "v2" ? 2 : 0);
        if (!options.expect) {
            err << "--expect must be v1 or v2\n";
            return 2;
        }
    }
    options.maxLoss = parser.value("max-loss").toDouble(&ok);
    if (!ok || options.maxLoss < 0) {
        err << "--max-loss must be a percentage\n";
        return 2;
    }
    options.interval = parser.value("interval").toDouble(&ok);
    if (!ok || options.interval <= 0) {
        err << "--interval must be a number of seconds above 0\n";
        return 2;
    }
    options.csvFile = parser.value("csv");

    std::signal(SIGINT, onInterrupt);
    std::signal(SIGTERM, onInterrupt);

    Listener listener(options);
    if (!listener.start()) {
        return 2;
    }
    app.exec();

    return listener.finish();
}

#include "main.moc"
