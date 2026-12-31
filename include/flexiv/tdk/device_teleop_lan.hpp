/**
 * @file device_teleop_lan.hpp
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 */
#pragma once

#include "data.hpp"
#include <string>
#include <memory>

#include <flexiv/rdk/robot.hpp>
#include <map>
namespace flexiv {
namespace tdk {

/**
 * @brief Teleoperation control interface to use device to teleop one or more robots connected to
 * the same LAN.
 * @note Calls to Init(), Start(), Stop(), and destruction must be serialized by the caller.
 */
class TDK_API DeviceTeleopLAN
{
public:
    /**
     * @brief [Blocking] Create an instance of the control interface. More than one pair of
     * [device-robot] can be controlled at the same time, see parameter [robot_sn_vec].
     * @param[in] robot_sn_vec Serial number of all robots to run teleoperation on. Each
     * robot can be bind to an external device. For example, provide 2 robot serial numbers to start
     * a dual-arm teleoperation that involves 2 robots and 2 devices. The accepted format is:
     * "Enlight-L-123456".
     * @throw std::invalid_argument if the format of any element in [robot_sn_vec] is invalid.
     * @throw std::runtime_error if error occurred during construction.
     * @throw std::logic_error if one of the connected robots does not have a valid TDK license.
     * @warning This constructor blocks until the initialization sequence is successfully finished
     * and connection with all robots is established.
     */
    DeviceTeleopLAN(const std::vector<std::string>& robot_sn_vec);

    /**
     * @brief Stop the control loop, if it is running, and request every initialized robot to hold.
     * @note Exceptions from that request are logged and do not escape destruction.
     */
    virtual ~DeviceTeleopLAN();

    /**
     * @brief [Blocking] Get all robots ready for teleoperation. The following actions will
     * happen in sequence: a) enable robot, b) clear fault if any, c) optionally zero force/torque
     * sensors, d) enter real-time Cartesian motion-force mode with a WORLD force-control frame.
     * @param [in] zero_ft_sensor Whether to calibrate force/torque sensor.
     * @throw std::runtime_error if the initialization sequence failed.
     * @throw std::logic_error if the control loop is already started; call Stop() first.
     * @note This function blocks until the initialization sequence is finished. The waits for
     * E-stop release and operational state each fail after 10 seconds. Force/torque sensor
     * zeroing fails after 1 second. Any of these waits fails sooner if the robot faults.
     * @warning This process involves sensor zeroing, please make sure the robot is not in contact
     * with anything during the process.
     */
    void Init(ZeroFTSensor zero_ft_sensor = ZeroFTSensor::Enable);

    /**
     * @brief [Blocking] Start the teleoperation control loop.
     * @param [in] cmds Motion control commands, one map per robot in [robot_sn_vec]. Each map is
     * keyed by that robot's single-arm joint group, and each arm keeps its own pose. Both arms of
     * an Enlight-LL therefore do not track one shared pose.
     * @throw std::invalid_argument if any command is null, or a map's keys are not exactly that
     * robot's single-arm joint groups.
     * @throw std::runtime_error if failed to start the teleoperation control loop.
     * @throw std::logic_error if initialization sequence hasn't been triggered yet using Init().
     * @throw std::logic_error if size of cmds failed to match with the [robot_sn_vec].
     * @throw std::logic_error if the control loop is already started.
     * @note Shared pointers are copied internally. The vector can be temporary; update the shared
     * command objects with MotionControlCmds::write(). Seed their first pose from the current TCP
     * pose before calling Start(). Start() does not change control mode or impedance gains.
     * @note Stream errors are logged once per robot per start, without terminating its task or
     * stopping other robots. Transient errors are retried. Reduced-state and RT timeliness-limit
     * errors require Stop(), Init(), and Start() after resolving the condition.
     * @note If scheduler setup fails, callbacks are joined and every robot is requested to hold.
     * Call Init() before retrying Start().
     * @note This function blocks until the control loop has started running. The user might need to
     * implement further blocking after this function returns.
     */
    void Start(const std::vector<std::map<rdk::JointGroup, std::shared_ptr<MotionControlCmds>>>& cmds);

    /**
     * @brief [Blocking] Stop the teleoperation control loop and make all robots hold their pose.
     * @note Idempotent. Stops and joins all scheduler callbacks before requesting every robot to
     * hold. A failed hold request is logged without skipping the remaining robots; this does not
     * guarantee that a disconnected robot has stopped. Call Init() before starting again.
     */
    void Stop();

    /**
     * @brief [Blocking] Set maximum contact wrench for the specified robot. The controller
     * will regulate its output to maintain contact wrench (force and moment) with the environment
     * under the set values.
     * @param[in] idx Index of the robot to configure. This index is the same as the index
     * of the constructor parameter [robot_sn_vec].
     * @param[in] group Joint group of the robot to set maximum contact wrench for.
     * @param[in] max_wrench Maximum contact wrench (force and moment): \f$ F_max \in \mathbb{R}^{6
     * \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ maximum force and \f$
     * \mathbb{R}^{3 \times 1} \f$ maximum moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit:
     * \f$ [N]~[Nm] \f$.
     * @throw std::invalid_argument if [idx] or [group] is invalid, or [max_wrench] contains any
     * negative value.
     * @throw std::logic_error if teleop is not initialized.
     * @throw std::runtime_error if failed to deliver the request.
     * @note Call after Init(). The robot must already be in a Cartesian motion-force mode, which
     * Init() enters; the call itself blocks until the robot accepts the limit. Start() preserves
     * these limits. Stop() leaves the robots uninitialized, so set the limits again after the next
     * Init().
     */
    void SetRobotMaxContactWrench(
        unsigned int idx, rdk::JointGroup group, const std::array<double, kCartDoF>& max_wrench);

    /**
     * @brief [Blocking] Set Cartesian impedance for one robot arm after Start().
     * @param[in] idx Robot index in the constructor parameter [robot_sn_vec].
     * @param[in] group Existing single-arm joint group to configure.
     * @param[in] K_x Cartesian stiffness [X, Y, Z, Rx, Ry, Rz] along the force-control frame
     * axes (WORLD after Init()). Unit: [N/m]:[Nm/rad]. Range: [0, RobotInfo::K_x_nom].
     * @param[in] Z_x Cartesian motion damping ratio, dimensionless, in the same axis order.
     * Range: [0.3, 0.8]. This is not a viscous damping in N/(m/s) or Nm/(rad/s).
     * @throw std::invalid_argument if [idx], [group], or a gain is outside its valid range.
     * @throw std::logic_error if the control loop is not started or the control mode is incorrect.
     * @throw std::runtime_error if failed to deliver the request.
     * @note Start() no longer applies reduced stiffness automatically. Set gains explicitly when
     * compliant tracking is required. The default damping ratio is 0.7 on all axes.
     */
    void SetCartesianImpedance(unsigned int idx, rdk::JointGroup group,
        const std::array<double, kCartDoF>& K_x,
        const std::array<double, kCartDoF>& Z_x = {0.7, 0.7, 0.7, 0.7, 0.7, 0.7});

    /**
     * @brief [Blocking] Set reference joint positions used in the robot's null-space posture
     * control module for the specified robot. Call this only after Start() is triggered.
     * @param[in] idx Index of the robot to set null-space posture for. This index is the same
     * as the index of the constructor parameter [robot_sn_vec].
     * @param[in] group Joint group of the robot to set null-space posture for.
     * @param[in] ref_positions Reference joint positions for the null-space posture control of
     * robot: \f$ q_{ns} \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad] \f$.
     * @throw std::invalid_argument if [idx] exceeds total number of robots.
     * @throw std::invalid_argument if [ref_positions] contains any value outside joint limits or
     * size of input vector does not match robot DoF.
     * @throw std::logic_error if the teleoperation control loop is not started.
     * @throw std::runtime_error if failed to deliver the request to the connected robots.
     * @note This function blocks until the request is successfully delivered.
     * @par Null-space posture control
     * Similar to human arm, a robotic arm with redundant joint-space degree(s) of freedom (DoF > 6)
     * can change its overall posture without affecting the ongoing primary task. This is achieved
     * through a technique called "null-space control". After the reference joint positions of a
     * desired robot posture are set using this function, the robot's null-space control module will
     * try to pull the arm as close to this posture as possible without affecting the primary
     * Cartesian motion-force control task.
     */
    void SetNullSpacePostures(
        unsigned int idx, rdk::JointGroup group, const std::vector<double>& ref_positions);

    /**
     * @brief [Non-blocking] Fault state of the specified robot.
     * @param[in] idx Index of the robot to get fault state for. This index is the same as the
     * index of the constructor parameter [robot_sn_vec].
     * @return Fault state of the robot respectively in the robot vector. True: has
     * fault; false: no fault.
     * @throw std::invalid_argument if [idx] exceeds total number of robots.
     */
    bool fault(unsigned int idx) const;

    /**
     * @brief [Non-blocking] Whether any of the connected robots is in fault state.
     * @return True: at least one robot has fault; false: none has fault.
     */
    bool any_fault(void) const;

    /**
     * @brief [Blocking] Try to clear minor or critical fault of the robot without a power cycle.
     * @param[in] timeout_sec Maximum time in seconds to wait for the fault to be successfully
     * cleared. Normally, a minor fault should take no more than 3 seconds to clear, and a critical
     * fault should take no more than 30 seconds to clear.
     * @return For each element in the robot vector, true: successfully cleared fault or no fault
     * for this robot, false: failed to clear fault for this robot. The order of the robot vector is
     * the same as the constructor parameter [robot_sn_vec].
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note This function blocks until the fault is successfully cleared or [timeout_sec] has
     * elapsed.
     * @warning Clearing a critical fault through this function without a power cycle requires a
     * dedicated device, which may not be installed in older robot models.
     */
    std::vector<bool> ClearFault(unsigned int timeout_sec = 30);

    /**
     * @brief [Non-blocking] Current reading from all kIOPorts digital input ports of the robot.
     * Ports are ordered as: 16 on the control box, then the M8 connector of each wrist (2 ports *
     * maximum 2 wrists), then the pogo pin connector of each wrist (2 ports * maximum 2 wrists).
     * @param[in] idx Index of the robot to read from. This index is the same as the index
     * of the constructor parameter [robot_sn_vec].
     * @return Boolean array indexed by digital input port. True: port high; false: port low.
     * @throw std::invalid_argument if [idx] exceeds total number of robots.
     */
    const std::array<bool, kIOPorts> digital_inputs(unsigned int idx) const;

    /**
     * @brief [Non-blocking] Shared pointer to the underlying rdk::Robot instance.
     * @param[in] idx Index of the robot. This index is the same as the
     * index of the constructor parameter [robot_sn_vec].
     * @return Shared pointer to rdk::Robot.
     * @throw std::invalid_argument if [idx] exceeds total number of robots.
     */
    std::shared_ptr<rdk::Robot> instance(unsigned int idx) const;

private:
    class TDK_HIDDEN Impl;
    std::unique_ptr<Impl> pimpl_;
};

/** @deprecated Use DeviceTeleopLAN. */
using DeviceTeleopLan [[deprecated("Use DeviceTeleopLAN")]] = DeviceTeleopLAN;

} // namespace tdk
} // namespace flexiv
