// Minimal integration entry: start UDP receiver, run robot controller
#include "communication.hpp"
#include "robot_control.hpp"
#include <spdlog/spdlog.h>

int main(int argc, char* argv[]){
    try {
        const char* sn = (argc > 1) ? argv[1] : "Rizon10s-062287";
        bool useTcp = false;
        bool polish = false;
        bool useSpeedL = false;
        
        // Parse command line arguments
        for (int i = 1; i < argc; i++) {
            std::string arg = argv[i];
            if (arg == "--TCP") useTcp = true;
            else if (arg == "--polish") polish = true;
            else if (arg == "--speedL") useSpeedL = true;
        }

        CommsReceiver receiver;
        if (!receiver.start(5005)) {
            spdlog::error("Failed to start UDP receiver on port 5005");
            return 1;
        }

        RobotController controller;
        if (!controller.initialize(sn, useTcp, polish)) {
            spdlog::error("Failed to initialize RobotController");
            return 1;
        }

        controller.runRealtime(receiver, useSpeedL);
    } catch (const std::exception& e) {
        spdlog::error(e.what());
        return 1;
    }
}