/**
 * @example transparent_cartesian_teleop_lan.cpp
 * @brief Example usage of Transparent Cartesian teleoperation under Local Area Network for
 * controlling a follower robot using a leader robot with transparent force feedback. Supports both
 * keyboard and digital input engage/disengage signal reading, with various axes lock modes, force
 * scaling, max contact wrench setting, and teleop status query, etc. Works with single-arm robots
 * and with dual-arm / multi-arm robots such as Enlight-LL and MICO by applying each command to
 * every single-arm joint group.
 * @note This program is provided only as an example. Users must adapt it to their own application
 * requirements, safety procedures, and software architecture before deployment.
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 * @author Flexiv
 */

#include <flexiv/tdk/data.hpp>
#include <flexiv/tdk/transparent_cartesian_teleop_lan.hpp>

#include <getopt.h>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
/** Nullspace to a preferred posture */
const std::vector<double> kPreferredJntPos = {60 * M_PI / 180.0, -60 * M_PI / 180.0,
    -85 * M_PI / 180.0, 115 * M_PI / 180.0, 70 * M_PI / 180.0, 0 * M_PI / 180.0, 0 * M_PI / 180.0};

/** Nullspace to Home posture */
const std::vector<double> kHomeJntPos = {0 * M_PI / 180.0, -40 * M_PI / 180.0, 0 * M_PI / 180.0,
    90 * M_PI / 180.0, 0 * M_PI / 180.0, 40 * M_PI / 180.0, 0 * M_PI / 180.0};

/** Maximum contact wrench for soft contact */
const std::array<double, flexiv::tdk::kCartDoF> kDefaultMaxContactWrench
    = {50.0, 50.0, 50.0, 40.0, 40.0, 40.0};

/** Robot pair index used by this example */
constexpr unsigned int kIdx = 0;

/** Single-arm joint groups discovered from the connected robots */
std::vector<flexiv::rdk::JointGroup> g_joint_groups;

/** Atomic signal to stop console and DI reading tasks */
std::atomic<bool> g_running {true};

void LogInfo(const std::string& msg)
{
    std::cout << "[info] " << msg << std::endl;
}

void LogWarn(const std::string& msg)
{
    std::cerr << "[warn] " << msg << std::endl;
}

void LogError(const std::string& msg)
{
    std::cerr << "[error] " << msg << std::endl;
}

std::string JointGroupName(flexiv::rdk::JointGroup group)
{
    return flexiv::rdk::JointGroupNames().at(group);
}

void DiscoverJointGroups(const flexiv::rdk::Robot& robot)
{
    g_joint_groups.clear();
    const auto info = robot.info();
    if (info.single_arm_groups.empty()) {
        throw std::runtime_error("No single-arm joint group found on the connected robot");
    }
    for (const auto& group_entry : info.single_arm_groups) {
        g_joint_groups.push_back(group_entry.first);
        LogInfo("Joint group [" + group_entry.second + "] will be used for teleoperation");
    }
}

void PrintTeleopStatus(flexiv::rdk::JointGroup group, const flexiv::tdk::TeleopStatus& status)
{
    LogInfo("[" + JointGroupName(group) + "] Teleop status: initialized="
            + std::to_string(status.initialized) + " started=" + std::to_string(status.started)
            + " engaged=" + std::to_string(status.engaged) + " stopped="
            + std::to_string(status.stopped) + " fault=" + std::to_string(status.fault)
            + " motion_restricted=" + std::to_string(status.motion_restricted));
    if (status.primary.code == flexiv::tdk::TeleopIssueCode::NONE) {
        LogInfo("[" + JointGroupName(group) + "] No teleop restriction. Safe to continue.");
        return;
    }
    const auto& issue = status.primary;
    LogWarn(std::string("[") + JointGroupName(group) + "] ["
            + flexiv::tdk::TeleopIssueLevelNames().at(issue.level) + "] " + issue.title + " | "
            + issue.description + " | " + issue.suggestion);
    for (const auto& extra : status.issues) {
        if (extra.code == issue.code && extra.side == issue.side
            && extra.joint_index == issue.joint_index) {
            continue;
        }
        LogWarn(std::string("  also: [") + flexiv::tdk::TeleopIssueCodeNames().at(extra.code) + "] "
                + extra.title);
    }
}

} // namespace

void PrintHelp()
{
    // clang-format off
    std::cout<<"Invalid program arguments!"<<std::endl;
    std::cout<<"     -l     [necessary] serial number of leader robot."<<std::endl;
    std::cout<<"     -f     [necessary] serial number of follower robot."<<std::endl;
    std::cout<<"     -D     [optional] Enable Digital Input reading task." << std::endl;
    std::cout<<"Usage: sudo ./transparent_cartesian_teleop_lan [-l leader_robot_sn] [-f follower_robot_sn] [-D]"<<std::endl;
    // clang-format on
}

const struct option kLongOptions[] = {
    // clang-format off
    {"leader SN",                                       required_argument,  0, 'l'},
    {"follower SN",                                     required_argument,  0, 'f'},
    {"enable digital input",                            no_argument,        0, 'D'},
    {0,                                                                 0,  0,  0 }
    // clang-format on
};

/**
 * @brief Task for monitoring DI signals and engaging teleop.
 */
void ReadDigitalInputTask(flexiv::tdk::TransparentCartesianTeleopLAN& teleop)
{
    while (g_running.load() && !teleop.any_fault()) {
        try {
            // Engage() requires Start(). After Stop() (keyboard 'b'), skip until Start() again.
            if (!teleop.stopped(kIdx)) {
                const bool engaged = teleop.digital_inputs(kIdx).first[0];
                for (const auto group : g_joint_groups) {
                    teleop.Engage(kIdx, group, engaged);
                }
            }
        } catch (const std::exception& e) {
            LogError(std::string("Exception in ReadDigitalInputTask: ") + e.what());
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    LogInfo("ReadDigitalInputTask exiting.");
    return;
}
/**
 * @brief Task for calling TransparentCartesianTeleopLAN functions from console.
 */
void ConsoleTask(flexiv::tdk::TransparentCartesianTeleopLAN& teleop)
{
    auto PrintCommandMenu = []() {
        std::cout << R"(
  --- Axis Lock ---
    x/y/z    : Toggle translation lock in WORLD coord (X/Y/Z)
    q/w/e    : Toggle orientation lock in WORLD coord (Rx/Ry/Rz)
    X/Y/Z    : Toggle translation lock in TCP coord (X/Y/Z)
    Q/W/E    : Toggle orientation lock in TCP coord (Rx/Ry/Rz)

  --- Teleop Engagement ---
    r        : Engage teleop
    R        : Disengage teleop

  --- Wrench Feedback Scaling ---
    t        : Set wrench feedback scaling to 0.5
    T        : Set wrench feedback scaling to 2.0
    c        : Reset wrench feedback scaling to 1.0 default value

  --- Axis Lock Presets ---
    u        : Unlock all axes (TCP coord)
    U        : Lock all axes (TCP coord)

  --- Null Space Posture ---
    i/I      : Set local nullspace to Preferred/Home posture
    o/O      : Set remote nullspace to Preferred/Home posture

  --- Max Contact Wrench ---
    p        : Set default remote max contact wrench

  --- Repulsive Force ---
    a        : Set repulsive force to {5, 0, 0}
    A        : Set repulsive force to {-5, 0, 0}
    C        : Clear force 

  --- Start/Stop ---
    b        : Stop teleop
    B        : Start teleop


  --- Is teleop stopped or not ---
    s        : Query if teleop stopped or not

  --- Teleop status ---
    h        : Print why teleop is restricted / paused and what to do next

  --- Help ---
    Any other key to show this help menu
        )" << std::endl;
    };

    std::map<flexiv::rdk::JointGroup, flexiv::tdk::AxisLock> cmds;
    for (const auto group : g_joint_groups) {
        teleop.GetAxisLockState(kIdx, group, cmds[group]);
    }

    auto ApplyAxisLock = [&](flexiv::tdk::AxisLockFrame coord) {
        for (auto& cmd_entry : cmds) {
            cmd_entry.second.coord = coord;
            teleop.SetAxisLockCmd(kIdx, cmd_entry.first, cmd_entry.second);
        }
    };

    while (g_running.load() && !teleop.any_fault()) {

        std::string userInput {};

        // Get user input
        std::getline(std::cin, userInput);

        if (userInput.empty()) {
            LogWarn("Empty command!");
            PrintCommandMenu();
            continue;
        }

        try {
            switch (userInput[0]) {
                case 'x':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_trans_axis[0] = !cmd_entry.second.lock_trans_axis[0];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_WORLD);
                    break;
                case 'y':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_trans_axis[1] = !cmd_entry.second.lock_trans_axis[1];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_WORLD);
                    break;
                case 'z':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_trans_axis[2] = !cmd_entry.second.lock_trans_axis[2];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_WORLD);
                    break;
                case 'q':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_ori_axis[0] = !cmd_entry.second.lock_ori_axis[0];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_WORLD);
                    break;
                case 'w':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_ori_axis[1] = !cmd_entry.second.lock_ori_axis[1];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_WORLD);
                    break;
                case 'e':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_ori_axis[2] = !cmd_entry.second.lock_ori_axis[2];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_WORLD);
                    break;

                case 'X':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_trans_axis[0] = !cmd_entry.second.lock_trans_axis[0];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_TCP);
                    break;
                case 'Y':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_trans_axis[1] = !cmd_entry.second.lock_trans_axis[1];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_TCP);
                    break;
                case 'Z':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_trans_axis[2] = !cmd_entry.second.lock_trans_axis[2];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_TCP);
                    break;
                case 'Q':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_ori_axis[0] = !cmd_entry.second.lock_ori_axis[0];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_TCP);
                    break;
                case 'W':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_ori_axis[1] = !cmd_entry.second.lock_ori_axis[1];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_TCP);
                    break;
                case 'E':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_ori_axis[2] = !cmd_entry.second.lock_ori_axis[2];
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_TCP);
                    break;

                case 'r':
                    for (const auto group : g_joint_groups) {
                        teleop.Engage(kIdx, group, true);
                    }
                    break;
                case 'R':
                    for (const auto group : g_joint_groups) {
                        teleop.Engage(kIdx, group, false);
                    }
                    break;

                case 't':
                    for (const auto group : g_joint_groups) {
                        teleop.SetWrenchFeedbackScalingFactor(kIdx, group, 0.5);
                    }
                    break;
                case 'T':
                    for (const auto group : g_joint_groups) {
                        teleop.SetWrenchFeedbackScalingFactor(kIdx, group, 2);
                    }
                    break;

                case 'u':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_ori_axis = {false, false, false};
                        cmd_entry.second.lock_trans_axis = {false, false, false};
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_TCP);
                    break;
                case 'U':
                    for (auto& cmd_entry : cmds) {
                        cmd_entry.second.lock_ori_axis = {true, true, true};
                        cmd_entry.second.lock_trans_axis = {true, true, true};
                    }
                    ApplyAxisLock(flexiv::tdk::AxisLockFrame::COORD_TCP);
                    break;
                case 'i':
                    for (const auto group : g_joint_groups) {
                        teleop.SetLeaderNullSpacePosture(kIdx, group, kPreferredJntPos);
                    }
                    break;
                case 'I':
                    for (const auto group : g_joint_groups) {
                        teleop.SetLeaderNullSpacePosture(kIdx, group, kHomeJntPos);
                    }
                    break;
                case 'o':
                    for (const auto group : g_joint_groups) {
                        teleop.SetFollowerNullSpacePosture(kIdx, group, kPreferredJntPos);
                    }
                    break;
                case 'O':
                    for (const auto group : g_joint_groups) {
                        teleop.SetFollowerNullSpacePosture(kIdx, group, kHomeJntPos);
                    }
                    break;
                case 'p':
                    for (const auto group : g_joint_groups) {
                        teleop.SetFollowerMaxContactWrench(kIdx, group, kDefaultMaxContactWrench);
                    }
                    break;

                case 'a':
                    for (const auto group : g_joint_groups) {
                        teleop.SetRepulsiveForce(kIdx, group, {5, 0, 0});
                    }
                    break;
                case 'A':
                    for (const auto group : g_joint_groups) {
                        teleop.SetRepulsiveForce(kIdx, group, {-5, 0, 0});
                    }
                    break;
                case 'b':
                    teleop.Stop();
                    break;
                case 'B':
                    teleop.Init();
                    teleop.Start();
                    break;
                case 'c':
                    for (const auto group : g_joint_groups) {
                        teleop.SetWrenchFeedbackScalingFactor(kIdx, group, 1);
                    }
                    break;
                case 'C':
                    for (const auto group : g_joint_groups) {
                        teleop.SetRepulsiveForce(kIdx, group, {0, 0, 0});
                    }
                    break;
                case 's':
                    LogInfo(
                        teleop.stopped(kIdx) ? "Teleop pair 0 stopped" : "Teleop pair 0 started");
                    break;
                case 'h':
                    for (const auto group : g_joint_groups) {
                        PrintTeleopStatus(group, teleop.GetTeleopStatus(kIdx, group));
                    }
                    break;
                default:
                    LogWarn("Invalid command!");
                    PrintCommandMenu();
                    break;
            }
        } catch (const std::exception& e) {
            LogError(std::string("Exception in ConsoleTask: ") + e.what());
            g_running.store(false);
            return;
        }
    }
    LogInfo("Console thread exiting.");
    return;
}

int main(int argc, char* argv[])
{
    std::string follower_sn {};
    std::string leader_sn {};
    int opt = 0;
    int longIndex = 0;
    bool enable_digital_input = false;

    while ((opt = getopt_long_only(argc, argv, "f:l:D", kLongOptions, &longIndex)) != -1) {
        switch (opt) {
            case 'f':
                follower_sn = std::string(optarg);
                break;
            case 'l':
                leader_sn = std::string(optarg);
                break;
            case 'D':
                enable_digital_input = true;
                break;
            default:
                PrintHelp();
                return 1;
        }
    }
    if (leader_sn.empty() || follower_sn.empty()) {
        PrintHelp();
        return 1;
    }
    try {

        // Create teleop control interface
        flexiv::tdk::TransparentCartesianTeleopLAN tctl({{leader_sn, follower_sn}});

        // Discover every single-arm joint group. Dual-arm robots such as Enlight-LL and MICO
        // expose ARM_1 and ARM_2; a single-arm robot exposes ARM_1 only.
        DiscoverJointGroups(*tctl.instances(kIdx).first);

        // Run initialization sequence
        tctl.Init();

        // Start control loop
        tctl.Start();

        // Start console and pedal input threads
        std::thread console_thread(std::bind(ConsoleTask, std::ref(tctl)));

        // Start pedal_thread based on the new flag or the role
        std::optional<std::thread> pedal_thread;

        if (enable_digital_input) {
            LogInfo("Starting ReadDigitalInputTask thread.");
            pedal_thread.emplace(ReadDigitalInputTask, std::ref(tctl));
        } else {
            LogInfo("ReadDigitalInputTask thread NOT started (-D flag not provided).");
        }

        // Wait for threads to finish
        console_thread.join();

        // Stop all threads, notify other threads exit
        g_running.store(false);

        // Wait for digital reading task exit
        if (pedal_thread && pedal_thread->joinable()) {
            pedal_thread->join();
        }

        // Exit high transparency teleop
        tctl.Stop();

    } catch (const std::exception& e) {
        LogError(e.what());
        return 1;
    }

    return 0;
}
