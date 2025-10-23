// Windows Publisher using cross-platform communication library
#include "communication.hpp"
#include <iostream>
#include <string>

int main() {
    std::cout << "=== Windows UDP Publisher ===" << std::endl;
    std::cout << "Target: " << DEFAULT_TARGET_IP << ":" << DEFAULT_PORT << std::endl;
    
    CommsPublisher publisher;
    
    if (!publisher.initialize()) {
        std::cerr << "Failed to initialize publisher" << std::endl;
        return 1;
    }
    
    // Set custom test data (optional)
    double custom_velocity[6] = {0.02, 0.0, 0.0, 0.0, 0.0, 0.0};  // 2cm/s forward
    publisher.setTestVelocity(custom_velocity);
    
    double custom_coords[7] = {0.6, 0.1, 0.4, 1.0, 0.0, 0.0, 0.0}; // Custom position
    publisher.setTestCoords(custom_coords);
    
    if (!publisher.start()) {
        std::cerr << "Failed to start publisher" << std::endl;
        return 1;
    }
    
    // Wait for publisher to finish
    while (publisher.isRunning()) {
#ifdef _WIN32
        Sleep(100);
#else
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
#endif
    }
    
    std::cout << "Publisher finished." << std::endl;
    return 0;
}
