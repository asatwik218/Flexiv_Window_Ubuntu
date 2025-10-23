#include "communication.hpp"
#include <cstring>
#include <iostream>

#ifdef _WIN32
    #include <windows.h>
#else
    #include <chrono>
#endif

// CommsReceiver Implementation
CommsReceiver::CommsReceiver() : sockfd_(INVALID_SOCKET), running_(false) {
    std::memset(&addr_, 0, sizeof(addr_));
}

CommsReceiver::~CommsReceiver() {
    stop();
}

bool CommsReceiver::start(uint16_t port) {
    if (running_) return true;
    
#ifdef _WIN32
    WSADATA wsaData;
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
        std::cerr << "WSAStartup failed" << std::endl;
        return false;
    }
#endif

    sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd_ == INVALID_SOCKET) {
#ifdef _WIN32
        std::cerr << "Socket creation failed: " << WSAGetLastError() << std::endl;
        WSACleanup();
#else
        std::cerr << "Socket creation failed" << std::endl;
#endif
        return false;
    }

#ifdef _WIN32
    u_long mode = 1;
    ioctlsocket(sockfd_, FIONBIO, &mode);
#else
    int flags = fcntl(sockfd_, F_GETFL, 0);
    fcntl(sockfd_, F_SETFL, flags | O_NONBLOCK);
#endif

    int rcvbuf = 512 * 1024;
    setsockopt(sockfd_, SOL_SOCKET, SO_RCVBUF, (char*)&rcvbuf, sizeof(rcvbuf));

    addr_.sin_family = AF_INET;
    addr_.sin_addr.s_addr = htonl(INADDR_ANY);
    addr_.sin_port = htons(port);
    if (bind(sockfd_, (sockaddr*)&addr_, sizeof(addr_)) < 0) {
#ifdef _WIN32
        std::cerr << "Bind failed: " << WSAGetLastError() << std::endl;
        closesocket(sockfd_);
        WSACleanup();
#else
        std::cerr << "Bind failed" << std::endl;
        close(sockfd_);
#endif
        return false;
    }

    running_ = true;
    thread_ = std::thread(&CommsReceiver::recvLoop, this);
    return true;
}

void CommsReceiver::stop() {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    if (sockfd_ != INVALID_SOCKET) {
#ifdef _WIN32
        closesocket(sockfd_);
        WSACleanup();
#else
        close(sockfd_);
#endif
        sockfd_ = INVALID_SOCKET;
    }
}

bool CommsReceiver::getLatest(HostSetpointPacket& out) {
    std::lock_guard<std::mutex> lk(latestMutex_);
    out = latest_;
    return latestSeq_ != 0;
}

void CommsReceiver::recvLoop() {
    while (running_) {
        HostSetpointPacket pkt{};
        int n = recv(sockfd_, (char*)&pkt, sizeof(pkt), 0);
        if (n == sizeof(pkt)) {
            std::lock_guard<std::mutex> lk(latestMutex_);
            latest_ = pkt;
            latestSeq_ = pkt.sequence;
        } else {
#ifdef _WIN32
            Sleep(1);
#else
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
#endif
        }
    }
}

// CommsPublisher Implementation
CommsPublisher::CommsPublisher() : sock_(INVALID_SOCKET), running_(false), sequence_(0) {
    std::memset(&target_addr_, 0, sizeof(target_addr_));
}

CommsPublisher::~CommsPublisher() {
    stop();
}

bool CommsPublisher::initialize(const std::string& target_ip, uint16_t port) {
#ifdef _WIN32
    WSADATA wsaData;
    if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
        std::cerr << "WSAStartup failed" << std::endl;
        return false;
    }
#endif

    sock_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock_ == INVALID_SOCKET) {
#ifdef _WIN32
        std::cerr << "Socket creation failed: " << WSAGetLastError() << std::endl;
        WSACleanup();
#else
        std::cerr << "Socket creation failed" << std::endl;
#endif
        return false;
    }

    // Set socket options for low latency
    int sndbuf = 16 * 1024;  // 16KB send buffer
    setsockopt(sock_, SOL_SOCKET, SO_SNDBUF, (char*)&sndbuf, sizeof(sndbuf));

#ifdef _WIN32
    // Disable UDP connection reset
    DWORD bytesReturned = 0;
    BOOL bNewBehavior = FALSE;
    WSAIoctl(sock_, SIO_UDP_CONNRESET, &bNewBehavior, sizeof(bNewBehavior), 
            NULL, 0, &bytesReturned, NULL, NULL);
#endif

    // Setup target address
    target_addr_.sin_family = AF_INET;
    target_addr_.sin_port = htons(port);
    inet_pton(AF_INET, target_ip.c_str(), &target_addr_.sin_addr);

    std::cout << "UDP Publisher initialized. Target: " << target_ip << ":" << port << std::endl;
    return true;
}

bool CommsPublisher::start() {
    if (running_) return true;
    
    running_ = true;
    publisher_thread_ = std::thread(&CommsPublisher::publishLoop, this);
    input_thread_ = std::thread(&CommsPublisher::inputLoop, this);
    
    std::cout << "Publisher started. Press ESC to stop..." << std::endl;
    return true;
}

void CommsPublisher::stop() {
    if (running_) {
        running_ = false;
        
        // Send stop command
        sendStopCommand();
        
        if (publisher_thread_.joinable()) {
            publisher_thread_.join();
        }
        if (input_thread_.joinable()) {
            input_thread_.join();
        }
        
        if (sock_ != INVALID_SOCKET) {
#ifdef _WIN32
            closesocket(sock_);
            WSACleanup();
#else
            close(sock_);
#endif
            sock_ = INVALID_SOCKET;
        }
        
        std::cout << "Publisher stopped." << std::endl;
    }
}

void CommsPublisher::setTestVelocity(const double velocity[6]) {
    std::memcpy(test_velocity_, velocity, sizeof(test_velocity_));
}

void CommsPublisher::setTestCoords(const double coords[7]) {
    std::memcpy(test_coords_, coords, sizeof(test_coords_));
}

void CommsPublisher::setTestWrench(const double wrench[6]) {
    std::memcpy(test_wrench_, wrench, sizeof(test_wrench_));
}

void CommsPublisher::publishLoop() {
#ifdef _WIN32
    LARGE_INTEGER frequency;
    QueryPerformanceFrequency(&frequency);
    
    LARGE_INTEGER next_time, current_time;
    QueryPerformanceCounter(&next_time);
    
    // Calculate 1ms interval in performance counter units
    LONGLONG interval = frequency.QuadPart / 1000;
#else
    auto next_time = std::chrono::high_resolution_clock::now();
    auto interval = std::chrono::microseconds(1000); // 1ms
#endif

    HostSetpointPacket packet;
    
    while (running_) {
#ifdef _WIN32
        QueryPerformanceCounter(&current_time);
        
        if (current_time.QuadPart >= next_time.QuadPart) {
            packet.timestamp_ns = (current_time.QuadPart * 1000000000LL) / frequency.QuadPart;
            next_time.QuadPart += interval;
#else
        auto current_time = std::chrono::high_resolution_clock::now();
        
        if (current_time >= next_time) {
            packet.timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                current_time.time_since_epoch()).count();
            next_time += interval;
#endif
            
            // Fill packet with test data
            packet.sequence = sequence_++;
            packet.reserved = 0;
            
            // Copy test data
            std::memcpy(packet.coords, test_coords_, sizeof(test_coords_));
            std::memcpy(packet.wrench, test_wrench_, sizeof(test_wrench_));
            std::memcpy(packet.velocity, test_velocity_, sizeof(test_velocity_));
            
            // Zero acceleration
            std::memset(packet.acceleration, 0, sizeof(packet.acceleration));
            
            packet.command = CMD_NORMAL;
            
            // Send packet
            int result = sendto(sock_, (char*)&packet, sizeof(packet), 0,
                               (sockaddr*)&target_addr_, sizeof(target_addr_));
            
            if (result == SOCKET_ERROR) {
#ifdef _WIN32
                std::cerr << "Send failed: " << WSAGetLastError() << std::endl;
#else
                std::cerr << "Send failed" << std::endl;
#endif
            }
        }
        
#ifdef _WIN32
        Sleep(0);
#else
        std::this_thread::sleep_for(std::chrono::microseconds(10));
#endif
    }
}

void CommsPublisher::inputLoop() {
    while (running_) {
#ifdef _WIN32
        if (GetAsyncKeyState(VK_ESCAPE) & 0x8000) {
            std::cout << "ESC pressed. Stopping..." << std::endl;
            running_ = false;
            break;
        }
        Sleep(10);  // Check every 10ms
#else
        // For Linux, we'll use a simple approach - check for 'q' key
        // In a real implementation, you might want to use ncurses or similar
        std::cout << "Press 'q' and Enter to stop..." << std::endl;
        char c;
        std::cin >> c;
        if (c == 'q') {
            std::cout << "Stopping..." << std::endl;
            running_ = false;
            break;
        }
#endif
    }
}

void CommsPublisher::sendStopCommand() {
    HostSetpointPacket stop_packet;
    std::memset(&stop_packet, 0, sizeof(stop_packet));
    stop_packet.sequence = sequence_++;
    stop_packet.command = CMD_STOP;
    
#ifdef _WIN32
    LARGE_INTEGER frequency, current_time;
    QueryPerformanceFrequency(&frequency);
    QueryPerformanceCounter(&current_time);
    stop_packet.timestamp_ns = (current_time.QuadPart * 1000000000LL) / frequency.QuadPart;
#else
    stop_packet.timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::high_resolution_clock::now().time_since_epoch()).count();
#endif
    
    // Send stop command multiple times to ensure delivery
    for (int i = 0; i < 10; i++) {
        sendto(sock_, (char*)&stop_packet, sizeof(stop_packet), 0,
               (sockaddr*)&target_addr_, sizeof(target_addr_));
#ifdef _WIN32
        Sleep(1);
#else
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
#endif
    }
    
    std::cout << "Stop command sent." << std::endl;
}



