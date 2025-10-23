#ifndef COMMUNICATION_HPP_
#define COMMUNICATION_HPP_

#include <atomic>
#include <cstdint>
#include <thread>
#include <mutex>
#include <string>
#include "socket.h"

#ifdef _WIN32
    #include <winsock2.h>
    #include <ws2tcpip.h>
    #pragma comment(lib, "ws2_32.lib")
    typedef SOCKET socket_t;
    typedef int socklen_t;
#else
    #include <netinet/in.h>
    #include <sys/socket.h>
    #include <unistd.h>
    #include <fcntl.h>
    #include <arpa/inet.h>
    typedef int socket_t;
    #define INVALID_SOCKET -1
    #define SOCKET_ERROR -1
#endif

// Cross-platform UDP receiver
class CommsReceiver {
public:
    CommsReceiver();
    ~CommsReceiver();

    bool start(uint16_t port = DEFAULT_PORT);
    bool getLatest(HostSetpointPacket& out);
    void stop();

private:
    void recvLoop();

    socket_t sockfd_;
    sockaddr_in addr_;
    std::thread thread_;
    std::atomic<bool> running_;

    std::mutex latestMutex_;
    HostSetpointPacket latest_{};
    uint32_t latestSeq_ = 0;
};

// Cross-platform UDP publisher
class CommsPublisher {
public:
    CommsPublisher();
    ~CommsPublisher();

    bool initialize(const std::string& target_ip = DEFAULT_TARGET_IP, uint16_t port = DEFAULT_PORT);
    bool start();
    void stop();
    bool isRunning() const { return running_; }

    // Test data setters
    void setTestVelocity(const double velocity[6]);
    void setTestCoords(const double coords[7]);
    void setTestWrench(const double wrench[6]);

private:
    void publishLoop();
    void inputLoop();
    void sendStopCommand();

    socket_t sock_;
    sockaddr_in target_addr_;
    std::atomic<bool> running_;
    std::atomic<uint32_t> sequence_;
    std::thread publisher_thread_;
    std::thread input_thread_;

    // Test data
    double test_velocity_[6] = {0.01, 0.0, 0.0, 0.0, 0.0, 0.0};  // 1cm/s forward
    double test_coords_[7] = {0.5, 0.0, 0.3, 1.0, 0.0, 0.0, 0.0}; // Default position
    double test_wrench_[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};     // Zero forces
};

#endif // COMMUNICATION_HPP_



