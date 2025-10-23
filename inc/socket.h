#ifndef SOCKET_H_
#define SOCKET_H_

#include <cstdint>

// Cross-platform communication packet structure
struct HostSetpointPacket {
    uint32_t sequence;
    uint32_t reserved;
    uint64_t timestamp_ns;
    double coords[7];        // x,y,z,qx,qy,qz,qw
    double wrench[6];       // fx,fy,fz,tx,ty,tz
    double velocity[6];     // vx,vy,vz,wx,wy,wz
    double acceleration[6]; // ax,ay,az,ax_ang,ay_ang,az_ang
    uint32_t command;       // 0=normal, 1=stop
};

// Cross-platform communication constants
constexpr uint16_t DEFAULT_PORT = 5005;
constexpr const char* DEFAULT_TARGET_IP = "192.168.56.101";
constexpr const char* DEFAULT_BIND_IP = "0.0.0.0";

// Command constants
constexpr uint32_t CMD_NORMAL = 0;
constexpr uint32_t CMD_STOP = 1;

#endif // SOCKET_H_



