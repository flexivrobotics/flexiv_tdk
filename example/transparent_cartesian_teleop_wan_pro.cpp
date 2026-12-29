/**
 * @example transparent_cartesian_teleop_wan_pro.cpp
 * @brief Example usage of Transparent Cartesian teleoperation over WAN (TDK Professional Edition,
 * TDK Server credential). Controls a follower robot from a leader robot with transparent force
 * feedback. Supports keyboard and digital input engage/disengage, message latency query, nullspace
 * posture tuning, max contact wrench setting, and teleop status query. Optionally enables
 * GripperRemoteControl when a follower gripper device name is provided. Works with single-arm
 * robots and with dual-arm / multi-arm robots such as Enlight-LL and MICO by applying each command
 * to every single-arm joint group.
 * @note This program is provided only as an example. Users must adapt it to their own application
 * requirements, safety procedures, and software architecture before deployment.
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 * @author Flexiv
 */

#include <flexiv/tdk/data.hpp>
#include <flexiv/tdk/gripper_remote_control.hpp>
#include <flexiv/tdk/transparent_cartesian_teleop_wan.hpp>

#include <getopt.h>
#include <algorithm>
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
#include <utility>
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

/** Single-arm joint groups discovered from the connected robot */
std::vector<flexiv::rdk::JointGroup> g_joint_groups;

/** Atomic signal to stop console and DI reading tasks */
std::atomic<bool> g_running {true};

/** Teleop role, assigned from [-r] */
flexiv::tdk::Role g_role = flexiv::tdk::Role::UNKNOWN;

/** Gripper device names from [-n], mapped onto the discovered joint groups */
std::vector<std::string> g_gripper_names;

/** Joint group -> gripper device name after mapping */
std::map<flexiv::rdk::JointGroup, std::string> g_gripper_by_group;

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

void MapGripperNames()
{
    g_gripper_by_group.clear();
    if (g_gripper_names.empty()) {
        return;
    }
    if (g_gripper_names.size() == 1) {
        for (const auto group : g_joint_groups) {
            g_gripper_by_group.emplace(group, g_gripper_names.front());
        }
        return;
    }
    if (g_gripper_names.size() != g_joint_groups.size()) {
        throw std::invalid_argument(
            "Provide either one [-n gripper_name] for every joint group, or one name per group");
    }
    for (size_t i = 0; i < g_joint_groups.size(); ++i) {
        g_gripper_by_group.emplace(g_joint_groups[i], g_gripper_names[i]);
    }
}

void PrintTeleopStatus(flexiv::rdk::JointGroup group, const flexiv::tdk::TeleopStatus& status)
{
    LogInfo("[" + JointGroupName(group) + "] Teleop status: initialized="
            + std::to_string(status.initialized) + " started=" + std::to_string(status.started)
            + " engaged=" + std::to_string(status.engaged) + " stopped="
            + std::to_string(status.stopped) + " fault=" + std::to_string(status.fault)
            + " motion_restricted=" + std::to_string(status.motion_restricted)
            + " latency=" + std::to_string(status.latency_ms) + "/"
            + std::to_string(status.latency_threshold_ms) + " ms");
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

void PrintGripperStates(flexiv::tdk::GripperRemoteControl& gripper)
{
    for (const auto& gripper_entry : g_gripper_by_group) {
        try {
            auto states = gripper.states(kIdx, gripper_entry.first);
            LogInfo("[" + JointGroupName(gripper_entry.first) + "] Gripper states: width = "
                    + std::to_string(states.width) + " m, force = " + std::to_string(states.force)
                    + " N, is_moving = " + std::string(states.is_moving ? "true" : "false"));
        } catch (const std::exception& e) {
            LogWarn("[" + JointGroupName(gripper_entry.first)
                    + "] Gripper states not available yet: " + e.what());
        }
    }
}

} // namespace

void PrintHelp()
{
    // clang-format off
    std::cout<<"Invalid program arguments!"<<std::endl;
    std::cout<<"     -l     [necessary] serial number of leader robot."<<std::endl;
    std::cout<<"     -f     [necessary] serial number of follower robot."<<std::endl;
    std::cout<<"     -r     [necessary] Role of participants in teleop. can be [follower] or [leader]"<<std::endl;
    std::cout<<"     -c     [necessary] Path to client.conf from the TDK Server credential package."<<std::endl;
    std::cout<<"     -n     [optional]  Follower gripper device name configured in Elements -> Device." << std::endl;
    std::cout<<"                       Repeat [-n] once per joint group on a dual-arm robot, or provide one name for every group." << std::endl;
    std::cout<<"                       To enable GripperRemoteControl, both leader and follower sides must provide the same gripper name(s)." << std::endl;
    std::cout<<"     -D     [optional] Enable Digital Input reading task." << std::endl;
    std::cout<<"                       Leader DI0 engages arm teleop; with [-n], DI1 toggles the follower gripper(s)." << std::endl;
    std::cout<<"Usage: sudo ./transparent_cartesian_teleop_wan_pro [-l leader_robot_serial_number] [-f follower_robot_serial_number] [-r leader/follower] [-c client.conf] [-n gripper_name] [-D]"<<std::endl;
    // clang-format on
}

const struct option kLongOptions[] = {
    // clang-format off
    {"leader SN",                   required_argument,  0, 'l'},
    {"follower SN",                 required_argument,  0, 'f'},
    {"role",                        required_argument,  0, 'r'},
    {"client config",               required_argument,  0, 'c'},
    {"gripper name",                required_argument,  0, 'n'},
    {"enable digital input",        no_argument,        0, 'D'},
    {0,                             0,                  0,  0 }
    // clang-format on
};

/**
 * @brief Task for reading digital input and engaging teleop.
 * Leader DI0 follows the deadman switch. With [-n], a rising edge on DI1 toggles the follower
 * gripper open/closed.
 */
void ReadDigitalInputTask(flexiv::tdk::TransparentCartesianTeleopWAN& teleop,
    std::optional<flexiv::tdk::GripperRemoteControl>& gripper)
{
    bool di1_stable = false;
    int di1_counter = 0;
    bool gripper_opened = false;

    while (g_running.load() && !teleop.fault(kIdx)) {
        try {
            const auto digital_inputs = teleop.digital_inputs(kIdx);
            // Engage() requires Start(). After Stop() (keyboard 'U'), skip until Start() again.
            if (!teleop.stopped(kIdx)) {
                const bool engaged = digital_inputs[0];
                for (const auto group : g_joint_groups) {
                    teleop.Engage(kIdx, group, engaged);
                }
            }

            if (gripper.has_value() && digital_inputs.size() > 1) {
                const bool di1_raw = digital_inputs[1];
                if (di1_raw != di1_stable) {
                    if (++di1_counter >= 3) {
                        di1_stable = di1_raw;
                        di1_counter = 0;
                        if (di1_stable) {
                            for (const auto& gripper_entry : g_gripper_by_group) {
                                try {
                                    auto params = gripper->params(kIdx, gripper_entry.first);
                                    if (!gripper_opened) {
                                        double width = std::clamp(0.5 * params.max_width,
                                            params.min_width, params.max_width);
                                        double velocity = std::clamp(
                                            0.5 * params.max_vel, params.min_vel, params.max_vel);
                                        double force_limit = std::clamp(0.5 * params.max_force,
                                            params.min_force, params.max_force);
                                        gripper->Move(kIdx, gripper_entry.first, width, velocity,
                                            force_limit);
                                        LogInfo("[" + JointGroupName(gripper_entry.first)
                                                + "] DI1 pressed: opening gripper to width = "
                                                + std::to_string(width) + " m");
                                    } else {
                                        double force
                                            = std::clamp(40.0, params.min_force, params.max_force);
                                        gripper->Grasp(kIdx, gripper_entry.first, force);
                                        LogInfo("[" + JointGroupName(gripper_entry.first)
                                                + "] DI1 pressed: closing gripper with force = "
                                                + std::to_string(force) + " N");
                                    }
                                } catch (const std::exception& e) {
                                    LogWarn("[" + JointGroupName(gripper_entry.first)
                                            + "] DI1 gripper action failed: " + e.what());
                                }
                            }
                            gripper_opened = !gripper_opened;
                        }
                    }
                } else {
                    di1_counter = 0;
                }
            }
        } catch (const std::exception& e) {
            LogError(std::string("Exception in ReadDigitalInputTask: ") + e.what());
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    LogInfo("ReadDigitalInputTask exiting.");
}

/**
 * @brief Task for calling TransparentCartesianTeleopWAN and optional GripperRemoteControl
 * functions from console.
 */
void ConsoleTask(flexiv::tdk::TransparentCartesianTeleopWAN& teleop,
    std::optional<flexiv::tdk::GripperRemoteControl>& gripper)
{
    auto PrintCommandMenu = [has_gripper = gripper.has_value()]() {
        std::cout << R"(
  --- Teleop Engagement ---
    r        : Engage teleop
    R        : Disengage teleop

  --- Null Space Posture ---
    i/I      : Set local nullspace to Preferred/Home posture

  --- Max Contact Wrench ---
    p        : Set default max contact wrench

  --- Reinit and start ---
    u        : Recall Init and Start
    U        : Stop teleop

  --- Tcp message latency ---
    l        : print current message latency in milliseconds

  --- Teleop status ---
    h        : print why teleop is restricted / paused and what to do next
        )" << std::endl;

        if (has_gripper) {
            std::cout << R"(
  --- Gripper Lifecycle (Leader only, via RPC) ---
    G        : Enable gripper on follower robot
    D        : Disable gripper on follower robot
    N        : Trigger initialization of the enabled gripper

  --- Gripper Motion (Leader only, via reliable topic) ---
    o        : Open gripper (Move to max width)
    c        : Close gripper (Grasp with moderate force)
    s        : Stop and hold gripper

  --- Gripper States ---
    t        : Print latest gripper states
    P        : Print gripper params (valid command ranges)
        )" << std::endl;
        }

        std::cout << R"(
  --- Help ---
    Any other key to show this help menu
        )" << std::endl;
    };

    while (g_running.load() && !teleop.fault(kIdx)) {

        std::string user_input {};
        std::getline(std::cin, user_input);

        if (user_input.empty()) {
            LogWarn("Empty command!");
            PrintCommandMenu();
            continue;
        }

        try {
            const char command = user_input[0];
            if (std::string("GDNocstP").find(command) != std::string::npos
                && !gripper.has_value()) {
                LogWarn("Gripper commands require [-n gripper_name].");
                continue;
            }
            if (gripper.has_value() && g_role != flexiv::tdk::Role::WAN_TELEOP_LEADER
                && std::string("GDNocs").find(command) != std::string::npos) {
                LogWarn(std::string("Command '") + command + "' is only available on the leader");
                continue;
            }

            switch (command) {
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
                case 'i':
                    for (const auto group : g_joint_groups) {
                        teleop.SetNullSpacePosture(kIdx, group, kPreferredJntPos);
                    }
                    break;
                case 'I':
                    for (const auto group : g_joint_groups) {
                        teleop.SetNullSpacePosture(kIdx, group, kHomeJntPos);
                    }
                    break;
                case 'p':
                    for (const auto group : g_joint_groups) {
                        teleop.SetMaxContactWrench(kIdx, group, kDefaultMaxContactWrench);
                    }
                    break;
                case 'u':
                    teleop.Init();
                    teleop.Start();
                    break;
                case 'U':
                    teleop.Stop();
                    break;
                case 'l': {
                    double latency_ms {};
                    if (teleop.CheckTeleopConnectionLatency(kIdx, latency_ms)) {
                        LogInfo("Current message latency is: " + std::to_string(latency_ms) + "ms");
                    } else {
                        LogWarn("WAN teleop is disconnected.");
                    }
                    break;
                }
                case 'h':
                    for (const auto group : g_joint_groups) {
                        PrintTeleopStatus(group, teleop.GetTeleopStatus(kIdx, group));
                    }
                    break;
                case 'G':
                    for (const auto& gripper_entry : g_gripper_by_group) {
                        gripper->Enable(kIdx, gripper_entry.first, gripper_entry.second);
                        LogInfo("[" + JointGroupName(gripper_entry.first) + "] Follower gripper ["
                                + gripper_entry.second + "] enabled");
                    }
                    break;
                case 'D':
                    for (const auto& gripper_entry : g_gripper_by_group) {
                        gripper->Disable(kIdx, gripper_entry.first);
                        LogInfo("[" + JointGroupName(gripper_entry.first)
                                + "] Follower gripper disabled");
                    }
                    break;
                case 'N':
                    for (const auto& gripper_entry : g_gripper_by_group) {
                        gripper->Init(kIdx, gripper_entry.first);
                        LogInfo("[" + JointGroupName(gripper_entry.first)
                                + "] Follower gripper initialization triggered");
                    }
                    break;
                case 'o': {
                    for (const auto& gripper_entry : g_gripper_by_group) {
                        auto params = gripper->params(kIdx, gripper_entry.first);
                        double velocity
                            = std::clamp(0.5 * params.max_vel, params.min_vel, params.max_vel);
                        double force_limit = std::clamp(
                            0.5 * params.max_force, params.min_force, params.max_force);
                        gripper->Move(
                            kIdx, gripper_entry.first, params.max_width, velocity, force_limit);
                        LogInfo("[" + JointGroupName(gripper_entry.first)
                                + "] Open command sent: width = " + std::to_string(params.max_width)
                                + " m, velocity = " + std::to_string(velocity)
                                + " m/s, force_limit = " + std::to_string(force_limit) + " N");
                    }
                    break;
                }
                case 'c': {
                    for (const auto& gripper_entry : g_gripper_by_group) {
                        auto params = gripper->params(kIdx, gripper_entry.first);
                        double force = std::clamp(
                            0.5 * params.max_force, params.min_force, params.max_force);
                        gripper->Grasp(kIdx, gripper_entry.first, force);
                        LogInfo("[" + JointGroupName(gripper_entry.first)
                                + "] Grasp command sent: force = " + std::to_string(force) + " N");
                    }
                    break;
                }
                case 's':
                    for (const auto& gripper_entry : g_gripper_by_group) {
                        gripper->Stop(kIdx, gripper_entry.first);
                        LogInfo("[" + JointGroupName(gripper_entry.first) + "] Stop command sent");
                    }
                    break;
                case 't':
                    PrintGripperStates(*gripper);
                    break;
                case 'P': {
                    for (const auto& gripper_entry : g_gripper_by_group) {
                        try {
                            auto params = gripper->params(kIdx, gripper_entry.first);
                            LogInfo("[" + JointGroupName(gripper_entry.first)
                                    + "] Gripper params: width = ["
                                    + std::to_string(params.min_width) + ", "
                                    + std::to_string(params.max_width) + "] m, velocity = ["
                                    + std::to_string(params.min_vel) + ", "
                                    + std::to_string(params.max_vel) + "] m/s, force = ["
                                    + std::to_string(params.min_force) + ", "
                                    + std::to_string(params.max_force) + "] N");
                        } catch (const std::exception& e) {
                            LogWarn("[" + JointGroupName(gripper_entry.first)
                                    + "] Gripper params not available yet: " + e.what());
                        }
                    }
                    break;
                }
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
}

int main(int argc, char* argv[])
{
    std::string follower_sn, leader_sn, teleop_role, client_config_file;
    bool enable_digital_input = false;

    int opt = 0;
    while ((opt = getopt_long_only(argc, argv, "l:f:r:c:n:D", kLongOptions, nullptr)) != -1) {
        switch (opt) {
            case 'f':
                follower_sn = std::string(optarg);
                break;
            case 'l':
                leader_sn = std::string(optarg);
                break;
            case 'r':
                teleop_role = std::string(optarg);
                break;
            case 'c':
                client_config_file = std::string(optarg);
                break;
            case 'n':
                g_gripper_names.emplace_back(optarg);
                break;
            case 'D':
                enable_digital_input = true;
                break;
            default:
                PrintHelp();
                return 1;
        }
    }
    if (follower_sn.empty() || leader_sn.empty() || teleop_role.empty()
        || client_config_file.empty()) {
        PrintHelp();
        return 1;
    }

    if (teleop_role == "follower") {
        g_role = flexiv::tdk::Role::WAN_TELEOP_FOLLOWER;
    } else if (teleop_role == "leader") {
        g_role = flexiv::tdk::Role::WAN_TELEOP_LEADER;
    } else {
        LogError("Valid inputs for [-r] are: follower, leader");
        return 1;
    }

    flexiv::tdk::NetworkCfgPro network_cfg;
    network_cfg.client_config_file = client_config_file;

    std::vector<std::pair<std::string, std::string>> robot_sn_pairs {};
    robot_sn_pairs.push_back({leader_sn, follower_sn});
    try {
        flexiv::tdk::TransparentCartesianTeleopWAN tctw(robot_sn_pairs, g_role, network_cfg);

        const auto pair_sn = tctw.robot_pair_sn(kIdx);
        LogInfo(std::string("role=") + flexiv::tdk::RoleNames().at(tctw.role()) + " robot_pair_sn=("
                + pair_sn.first + ", " + pair_sn.second + ")");

        // Discover every single-arm joint group. Dual-arm robots such as Enlight-LL and MICO
        // expose ARM_1 and ARM_2; a single-arm robot exposes ARM_1 only.
        DiscoverJointGroups(*tctw.instance(kIdx));
        MapGripperNames();

        // Allocate the gripper remote control object on top of the arm teleop object only if
        // [-n] is provided. It reuses the role, robot serial number pairs and rdk::Robot
        // connection of the arm teleop. Without [-n] the program runs as basic arm teleop only.
        std::optional<flexiv::tdk::GripperRemoteControl> gripper;
        if (!g_gripper_by_group.empty()) {
            gripper.emplace(tctw, network_cfg);
            for (const auto& gripper_entry : g_gripper_by_group) {
                LogInfo("Gripper remote control is ENABLED for ["
                        + JointGroupName(gripper_entry.first) + "], target gripper device: ["
                        + gripper_entry.second + "]");
            }
        } else {
            LogInfo("Gripper remote control is DISABLED (no [-n gripper_name] provided).");
        }

        tctw.Init();
        tctw.Start();
        for (const auto group : g_joint_groups) {
            tctw.SetMaxContactWrench(kIdx, group, kDefaultMaxContactWrench);
        }

        // Follower side: enable the configured gripper locally so the leader can see states and
        // send commands without waiting for the Enable RPC.
        if (g_role == flexiv::tdk::Role::WAN_TELEOP_FOLLOWER && gripper.has_value()) {
            for (const auto& gripper_entry : g_gripper_by_group) {
                try {
                    gripper->EnableLocal(kIdx, gripper_entry.first, gripper_entry.second);
                } catch (const std::exception& e) {
                    LogError(std::string("Failed to auto-enable gripper [") + gripper_entry.second
                             + "] on follower group [" + JointGroupName(gripper_entry.first)
                             + "]: " + e.what()
                             + ". The leader can still retry via the 'G' console command.");
                }
            }
        }

        std::thread console_thread(std::bind(ConsoleTask, std::ref(tctw), std::ref(gripper)));

        std::optional<std::thread> pedal_thread;
        if (g_role == flexiv::tdk::Role::WAN_TELEOP_LEADER && enable_digital_input) {
            LogInfo(
                "Starting ReadDigitalInputTask thread as role is 'leader' and requested by -D "
                "flag. DI0: arm teleop engagement; DI1: "
                + std::string(gripper.has_value() ? "toggles follower gripper open/close"
                                                  : "unused (gripper feature disabled, no -n)")
                + ".");
            pedal_thread.emplace(ReadDigitalInputTask, std::ref(tctw), std::ref(gripper));
        } else {
            LogInfo(
                "ReadDigitalInputTask thread NOT started (role is not 'leader' or -D flag not "
                "provided).");
        }

        console_thread.join();
        g_running.store(false);

        if (pedal_thread && pedal_thread->joinable()) {
            pedal_thread->join();
        }

        tctw.Stop();

    } catch (const std::exception& e) {
        LogError(e.what());
        return 1;
    }

    return 0;
}
