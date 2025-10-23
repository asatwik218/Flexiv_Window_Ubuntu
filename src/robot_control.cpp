#include "robot_control.hpp"
#include <atomic>
#include <cmath>

using namespace flexiv;

namespace {
constexpr double kLoopPeriod = 0.001;
constexpr double kSwingAmp = 0.1;
constexpr double kSwingFreq = 0.3;
constexpr double kPressingForce = 5.0;
const std::array<double, rdk::kCartDoF> kMaxWrenchForContactSearch = {10.0,10.0,10.0,3.0,3.0,3.0};
std::atomic<bool> g_stop_sched = {false};
}

RobotController::RobotController() : robot_("Rizon10s-000000") {}

RobotController::~RobotController() {
    if (inited_) {
        robot_.~Robot();
    }
}

bool RobotController::initialize(const std::string& robotSn, bool useTcpFrame, bool enablePolish) {
    // Destroy existing robot if any
    if (inited_) {
        robot_.~Robot();
    }
    
    // Construct new robot in place
    new (&robot_) rdk::Robot(robotSn);

    if (robot_.fault()) {
        spdlog::warn("Fault occurred on the connected robot, trying to clear ...");
        if (!robot_.ClearFault()) {
            spdlog::error("Fault cannot be cleared, exiting ...");
            return false;
        }
        spdlog::info("Fault on the connected robot is cleared");
    }

    spdlog::info("Enabling robot ...");
    robot_.Enable();
    while (!robot_.operational()) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    forceFrame_ = useTcpFrame ? rdk::CoordType::TCP : rdk::CoordType::WORLD;
    enablePolish_ = enablePolish;
    inited_ = true;
    return true;
}

void RobotController::PeriodicTask(rdk::Robot& robot,
                                   std::array<double, rdk::kPoseSize>& init_pose,
                                   rdk::CoordType& force_ctrl_frame,
                                   bool enable_polish,
                                   CommsReceiver* receiver,
                                   std::atomic<bool>* stopFlag) {
    static uint64_t loop_counter = 0;
    try {
        if (robot.fault()) {
            throw std::runtime_error("PeriodicTask: Fault occurred on robot");
        }

        auto target_pose = init_pose;

        HostSetpointPacket pkt;
        std::array<double, rdk::kCartDoF> target_wrench = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        
        if (receiver && receiver->getLatest(pkt)) {
            // Check for stop command
            if (pkt.command == CMD_STOP) {
                spdlog::info("Stop command received, stopping scheduler...");
                if (stopFlag) *stopFlag = true;
                return;
            }
            
            // Map coords: x,y,z,qx,qy,qz,qw
            target_pose[0] = pkt.coords[0];
            target_pose[1] = pkt.coords[1];
            target_pose[2] = pkt.coords[2];
            target_pose[3] = pkt.coords[3];
            target_pose[4] = pkt.coords[4];
            target_pose[5] = pkt.coords[5];
            target_pose[6] = pkt.coords[6];
            
            // Map wrench: fx,fy,fz,tx,ty,tz
            target_wrench[0] = pkt.wrench[0];
            target_wrench[1] = pkt.wrench[1];
            target_wrench[2] = pkt.wrench[2];
            target_wrench[3] = pkt.wrench[3];
            target_wrench[4] = pkt.wrench[4];
            target_wrench[5] = pkt.wrench[5];
        } else {
            // Fallback: apply default force along Z axis
            double Fz = (force_ctrl_frame == rdk::CoordType::WORLD) ? kPressingForce : -kPressingForce;
            target_wrench[2] = Fz;
        }

        if (enable_polish) {
            target_pose[1] += kSwingAmp * sin(2 * M_PI * kSwingFreq * loop_counter * kLoopPeriod);
            robot.StreamCartesianMotionForce(target_pose, target_wrench);
        } else {
            robot.StreamCartesianMotionForce(target_pose, target_wrench);
        }

        loop_counter++;
    } catch (const std::exception& e) {
        spdlog::error(e.what());
        if (stopFlag) *stopFlag = true;
    }
}

void RobotController::SpeedLTask(rdk::Robot& robot,
                                 CommsReceiver* receiver,
                                 std::atomic<bool>* stopFlag) {
    try {
        if (robot.fault()) {
            throw std::runtime_error("SpeedLTask: Fault occurred on robot");
        }

        HostSetpointPacket pkt;
        if (receiver && receiver->getLatest(pkt)) {
            // Check for stop command
            if (pkt.command == CMD_STOP) {
                spdlog::info("Stop command received in SpeedL, stopping scheduler...");
                if (stopFlag) *stopFlag = true;
                return;
            }

            // Get current TCP pose
            auto current_pose = robot.states().tcp_pose;
            
            // Map velocity from packet: vx,vy,vz,wx,wy,wz
            std::array<double, rdk::kCartDoF> target_velocity;
            target_velocity[0] = pkt.velocity[0]; // vx
            target_velocity[1] = pkt.velocity[1]; // vy
            target_velocity[2] = pkt.velocity[2]; // vz
            target_velocity[3] = pkt.velocity[3]; // wx
            target_velocity[4] = pkt.velocity[4]; // wy
            target_velocity[5] = pkt.velocity[5]; // wz

            std::array<double, rdk::kCartDoF> target_wrench = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            std::array<double, rdk::kCartDoF> target_acceleration = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

            // Stream Cartesian motion with velocity control
            robot.StreamCartesianMotionForce(current_pose, target_wrench , target_velocity, target_acceleration);
        }
    } catch (const std::exception& e) {
        spdlog::error(e.what());
        if (stopFlag) *stopFlag = true;
    }
}

void RobotController::runRealtime(CommsReceiver& receiver, bool useSpeedL) {
    if (!inited_) return;

    robot_.SwitchMode(rdk::Mode::NRT_PRIMITIVE_EXECUTION);
    robot_.ExecutePrimitive("ZeroFTSensor", std::map<std::string, rdk::FlexivDataTypes>{});
    while (robot_.busy()) { std::this_thread::sleep_for(std::chrono::seconds(1)); }

    robot_.Stop();
    robot_.SetForceControlFrame(forceFrame_);
    robot_.SetForceControlAxis(std::array<bool, rdk::kCartDoF>{false,false,false,false,false,false});

    robot_.SwitchMode(rdk::Mode::RT_CARTESIAN_MOTION_FORCE);
    // std::array<double, rdk::kCartDoF> inf; inf.fill(std::numeric_limits<double>::infinity());
    // robot_.SetMaxContactWrench(inf);

    auto init_pose = robot_.states().tcp_pose;

    rdk::Scheduler scheduler;
    std::atomic<bool> stopFlag{false};
    
    if (useSpeedL) {
        spdlog::info("Starting SpeedL task for velocity control");
        scheduler.AddTask(std::bind(SpeedLTask, std::ref(robot_), &receiver, &stopFlag),
                          "SpeedL", 1, scheduler.max_priority());
    } else {
        spdlog::info("Starting PeriodicTask for position/force control");
        scheduler.AddTask(std::bind(PeriodicTask, std::ref(robot_), std::ref(init_pose), std::ref(forceFrame_), enablePolish_, &receiver, &stopFlag),
                          "HP periodic", 1, scheduler.max_priority());
    }
    
    scheduler.Start();
    while (!stopFlag) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    scheduler.Stop();
    spdlog::info("Scheduler stopped, program exiting");
}



