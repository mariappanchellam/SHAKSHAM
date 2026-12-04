# SAKSHAM external system stand-in: receives and checks the MAVLink forwarded by SakshamGroundControl.
# Console application, Qt 5.9 or newer (also builds with Qt 6). Open this file in Qt Creator, or:
#   qmake saksham_udp_listener.pro && make        (nmake / mingw32-make on Windows)

QT          = core network
CONFIG     += console c++11
CONFIG     -= app_bundle
TEMPLATE    = app
TARGET      = saksham_udp_listener

# The MAVLink headers of this repository (git submodule libs/mavlink/include/mavlink/v2.0)
MAVLINK_DIR = $$PWD/../../../libs/mavlink/include/mavlink/v2.0
!exists($$MAVLINK_DIR/ardupilotmega/mavlink.h) {
    error("MAVLink headers not found. Run: git submodule update --init libs/mavlink/include/mavlink/v2.0")
}
INCLUDEPATH += $$MAVLINK_DIR

gcc|clang: QMAKE_CXXFLAGS += -Wno-address-of-packed-member

SOURCES    += main.cpp
