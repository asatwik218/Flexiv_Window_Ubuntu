#ifndef ROBOT_CONTROL_HPP_
#define ROBOT_CONTROL_HPP_

#include <array>
#include <string>
#include <flexiv/rdk/robot.hpp>
#include <flexiv/rdk/scheduler.hpp>
#include <flexiv/rdk/utility.hpp>
#include <spdlog/spdlog.h>
#include "communication.hpp"

class RobotController {
public:
    RobotController();
    ~RobotController();
    bool initialize(const std::string& robotSn, bool useTcpFrame, bool enablePolish);
    void runRealtime(CommsReceiver& receiver, bool useSpeedL = false);

private:
    static void PeriodicTask(flexiv::rdk::Robot& robot,
                             std::array<double, flexiv::rdk::kPoseSize>& init_pose,
                             flexiv::rdk::CoordType& force_ctrl_frame,
                             bool enable_polish,
                             CommsReceiver* receiver,
                             std::atomic<bool>* stopFlag);

    static void SpeedLTask(flexiv::rdk::Robot& robot,
                          CommsReceiver* receiver,
                          std::atomic<bool>* stopFlag);

    flexiv::rdk::Robot robot_;
    bool inited_ = false;
    flexiv::rdk::CoordType forceFrame_ = flexiv::rdk::CoordType::WORLD;
    bool enablePolish_ = false;
};

#endif // ROBOT_CONTROL_HPP_



