/**
 * @file transparent_cartesian_teleop_lan.hpp
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 */
#pragma once

#include "data.hpp"
#include <string>
#include <memory>

#include <flexiv/rdk/robot.hpp>
namespace flexiv {
namespace tdk {

/**
 * @brief Teleoperation control interface to run Cartesian-space teleoperation for one or more pairs
 * of robots connected to the same LAN.  It performs synchronized, force guided real-time motions
 * and provides the operator with high-fidelity haptic feedback.
 * @note In the documentation of this class, "leader robot" refers to the robot that is operated by
 * a human during teleoperation; "follower robot" refers to the robot that interacts with
 * workpieces.
 */
class TDK_API TransparentCartesianTeleopLAN
{
public:
    /**
     * @brief [Blocking] Create an instance of the control interface. More than one pair of
     * teleoperated robots can be controlled at the same time, see parameter [robot_pairs_sn].
     * @param[in] robot_pairs_sn Serial number of all robot pairs to run teleoperation on. Each pair
     * in the vector represents a pair of bilaterally teleoperated robots. For example, provide 2
     * pairs of robot serial numbers to start a dual-arm teleoperation that involves 2 pairs of
     * robots. The accepted format is "Enlight-L-123456". In each pair, the first robot is referred
     * to as the "leader robot" that is operated by a human during teleoperation. The second robot
     * is referred to as the "follower robot" that interacts with the workpiece.
     * @throw std::invalid_argument if the format of any element in [robot_pairs_sn] is invalid; or
     * the size of [robot_pairs_sn] exceeds the allowed number.
     * @throw std::runtime_error if error occurred during construction.
     * @throw std::logic_error if one of the connected robots does not have a valid TDK license.
     * @warning This constructor blocks until the initialization sequence is successfully finished
     * and connection with all robots is established.
     */
    TransparentCartesianTeleopLAN(
        const std::vector<std::pair<std::string, std::string>>& robot_pairs_sn);
    virtual ~TransparentCartesianTeleopLAN();

    //========================================= ACCESSORS ==========================================

    /**
     * @brief [Non-blocking] Current reading from all kIOPorts digital input ports of the specified
     * robot pair. Ports are ordered as: 16 on the control box, then the M8 connector of each wrist
     * (2 ports * maximum 2 wrists), then the pogo pin connector of each wrist (2 ports * maximum 2
     * wrists).
     * @param[in] idx Index of the robot pair to read from. This index is the same as the index
     * of the constructor parameter [robot_pairs_sn].
     * @return A pair of boolean arrays whose index corresponds to that of the digital input ports
     * of the corresponding robot in the pair. True: port high; false: port low.
     * @throw std::invalid_argument if [idx] exceeds total number of robot pairs.
     */
    const std::pair<std::array<bool, kIOPorts>, std::array<bool, kIOPorts>> digital_inputs(
        unsigned int idx) const;

    /**
     * @brief [Non-blocking] Fault state of the specified robot pair.
     * @param[in] idx Index of the robot pair to get fault state for. This index is the same as the
     * index of the constructor parameter [robot_pairs_sn].
     * @return Fault state of the first and second robot respectively in the robot pair. True: has
     * fault; false: no fault.
     * @throw std::invalid_argument if [idx] exceeds total number of robot pairs.
     */
    const std::pair<bool, bool> fault(unsigned int idx) const;

    /**
     * @brief [Non-blocking] Whether any of the connected robots is in fault state.
     * @return True: at least one robot has fault; false: none has fault.
     */
    bool any_fault(void) const;

    /**
     * @brief [Non-blocking] Whether teleop process has stopped. After teleop is started, the teleop
     * process may stop for certain reasons. If it stops, the user needs to check the reason, then
     * call Init() again and then call Start(). Possible reasons include: a) the user actively
     * called Stop(); b) the robot became not operational for certain reasons; c) the control mode
     * did not match; d) the network connection between the user's computer and the control box was
     * unstable; e) other possible reasons
     * @param[in] idx Index of the robot pair to check. This index is the same as the index
     * of the constructor parameter [robot_pairs_sn].
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @return True: stopped; false: started.
     */
    bool stopped(unsigned int idx) const;

    //==================================== TELEOP LIFECYCLE ====================================
    /**
     * @brief [Blocking] Get all robots ready for teleoperation. The following actions will
     * happen in sequence: a) enable robot if it's servo off, b) zero force/torque sensors if flag
     * zero_ft_sensor is enabled, c) stop the robot and initialize teleop control params.
     * @param[in] limit_wrist_singular Whether to limit wrist singularity. If twisted in the wrist
     * singularity zone, it may cause the robot to report error.
     * @param [in] zero_ft_sensor Whether to calibrate force/torque sensor.
     * @throw std::runtime_error if the initialization sequence failed.
     * @throw std::logic_error if the teleoperation control loop is still started. Call Stop()
     * first.
     * @note This function blocks until the initialization sequence is finished.
     * @warning This process involves sensor zeroing, please make sure the robot is not in contact
     * with anything during the process.
     */
    void Init(bool limit_wrist_singular = true, ZeroFTSensor zero_ft_sensor = ZeroFTSensor::Enable);

    /**
     * @brief [Non-Blocking] Start the teleoperation control loop for all robot pairs.
     * @throw std::logic_error if initialization sequence hasn't been triggered yet using Init(),
     * or if the teleoperation control loop is already started.
     * @note Follower robot will only keep following the relative motion of leader robot when
     * teleoperation is started and engaged.
     */
    void Start();

    /**
     * @brief [Blocking] Stop the teleoperation control loop and make all robots hold their pose.
     * @throw std::runtime_error if failed to stop the robots.
     * @note If users want to control a robot individually, first need to call Stop() to stop
     * the teleop process. Whenever users want to restart teleop, the restart process should be call
     * Init() first and then call Start().
     * @note This function blocks until all robots stopped in hold. If users do NOT want to stop the
     * teleop process but temporarily pause teleop, users can lock/unlock all the axes, which is
     * non-blocking. See SetAxisLockCmd.
     */
    void Stop();

    /**
     * @brief [Blocking] Get connected robot in specified pair ready for teleoperation. The
     * following actions will happen in sequence: a) enable robot if it's servo off, b) zero
     * force/torque sensors if flag zero_ft_sensor is enabled, c) stop the robot and initialize
     * teleop control params.
     * @param[in] idx Index of the robot pair to init. This index is the same as the index
     * of the constructor parameter [robot_pairs_sn].
     * @param[in] limit_wrist_singular Whether to limit wrist singularity. If twisted in the wrist
     * singularity zone, it may cause the robot to report error.
     * @param [in] zero_ft_sensor Whether to calibrate force/torque sensor.
     * @throw std::runtime_error if the initialization sequence failed.
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @throw std::logic_error if the teleoperation control loop is still started. Call Stop()
     * first.
     * @note This function blocks until the initialization sequence is finished.
     * @warning This process involves sensor zeroing, please make sure the robot is not in contact
     * with anything during the process.
     * @see Role
     */
    void InitWithIdx(unsigned int idx, bool limit_wrist_singular = true,
        ZeroFTSensor zero_ft_sensor = ZeroFTSensor::Enable);

    /**
     * @brief [Non-Blocking] Start the teleoperation control loop for the specified robot pair.
     * @param[in] idx Index of the robot pair to start. This index is the same as the index
     * of the constructor parameter [robot_pairs_sn].
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @throw std::logic_error if initialization sequence hasn't been triggered yet using Init()
     * or InitWithIdx(), or if the teleoperation control loop is already started.
     * @note Follower robot will only keep following the relative motion of leader robot when
     * teleoperation is started and engaged.
     */
    void StartWithIdx(unsigned int idx);

    /**
     * @brief [Blocking] Stop the teleoperation control loop and make robot hold their pose for
     * specified robot pair.
     * @param[in] idx Index of the robot pair to stop. This index is the same as the index
     * of the constructor parameter [robot_pairs_sn].
     * @throw std::runtime_error if failed to stop the robots.
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @note If users want to control a robot individually, first need to call Stop() to stop
     * the teleop process. Whenever users want to restart teleop, the restart process should be call
     * Init() first and then call Start().
     * @note This function blocks until all robots stopped in hold. If users do NOT want to stop the
     * teleop process but temporarily pause teleop, users can lock/unlock all the axes, which is
     * non-blocking. See SetAxisLockCmd.
     */
    void StopWithIdx(unsigned int idx);

    //==================================== TELEOP CONTROL ====================================
    /**
     * @brief [Non-blocking] Engage/disengage the leader and follower robot.
     * TransparentCartesianTeleopLAN supports tele-operate leader and follower robots in different
     * configurations. When disengaged, the operators can move the leader robot to the center of the
     * workspace or re-orientated for better ergonomics. Meanwhile, the follower robot will remain
     * stationary. When engaged again, the follower robot will only mimics the leader's relative
     * motion instead of simply mirroring the joint or Cartesian pose.
     * @param[in] idx Index of the robot pair to set flag for. This index is the same as the index
     * of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to engage/disengage arm-arm teleoperation.
     * @param[in] engaged True to engage the teleop, false to disengage.
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @throw std::logic_error if the teleoperation control loop is not started.
     * @note The teleop will keep disengaged by default.
     */
    void Engage(unsigned int idx, rdk::JointGroup group, bool engaged);

    /**
     * @brief [Non-blocking] Set the repulsive force in World or Tcp frame of the follower robot.
     * @param[in] idx Index of the robot pair to set for. This index is the same as the
     * index of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to set the repulsive force for.
     * @param[in] repulsive_force The virtual repulsive force that will applied on the follower
     * robot in the specified robot pair [idx].: \f$ repulsiveF \in \mathbb{R}^{3 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ repulsive force : \f$ [f_x, f_y, f_z]^T \f$.
     * Unit: \f$ [N] \f$.
     *  @param[in] in_world Flag to indicate that the repulsive force is in World frame or Tcp
     * frame. true in World frame, false in Tcp frame.
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @note This virtual repulsive wrench will only work on those unlocked axis, and will be
     * ignored if the manipulability is not good enough.
     * @warning Overlarge or discontinuous force can cause the robot to report errors. Please use
     * this interface carefully. To use this API, users should possess robot programming
     * capabilities.
     * @see SetAxisLockCmd
     * @see GetAxisLockState
     */
    void SetRepulsiveForce(unsigned int idx, rdk::JointGroup group,
        const std::array<double, 3>& repulsive_force, bool in_world = true);

    /**
     * @brief[Non-blocking] Set the wrench feedback scaling factor.
     * @param[in] idx Index of the robot pair to set for. This index is the same as the
     * index of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to set the wrench feedback scaling factor for.
     * @param[in] factor This coefficient will scale the feedback wrench of the follower robot.
     * Scale factor greater than 1 means that the external force received by the follower robot is
     * amplified, otherwise it will be reduce. Setting scale to zero means no wrench feedback
     * and 1 means 100% transparency. Valid range: [0, kMaxWrenchFeedbackScale]
     * @throw std::invalid_argument if [idx] is outside the valid range, or if input scale is
     * outside the valid range.
     * @warning Only when the user ensures that the interaction force between the follower robot
     * and workpiece is very small, such as when operating a very soft object, do they need to
     * set the factor to be greater than 1. Or to use [SetFollowerMaxContactWrench] to limit the
     * maximum contact wrench. If the object in contact with the follower robot has high stiffness,
     * please set the factor very carefully. The higher the scale, the greater the force feedback to
     * the leader robot will be. Using a scaling factor of 1 is recommended.
     * @see SetFollowerMaxContactWrench
     * @see kMaxWrenchFeedbackScale
     */
    void SetWrenchFeedbackScalingFactor(unsigned int idx, rdk::JointGroup group, double factor = 1.0);

    /**
     * @brief [Non-blocking] Set the leader robot axis locking command.
     * @param[in] idx Index of the robot pair to set commands for. This index is the same as the
     * index of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to set the axis lock command for.
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @param[in] cmd User input command to lock the motion of the specified axis in the reference
     * coordinate.
     */
    void SetAxisLockCmd(unsigned int idx, rdk::JointGroup group, const AxisLock& cmd);

    /**
     * @brief [Non-blocking] Get the leader robot axis locking status
     * @param[in] idx Index of the robot pair to get state for. This index is the same as the
     * index of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to get the axis lock state for.
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @param[out] data Current axis locking state of leader robot.
     */
    void GetAxisLockState(unsigned int idx, rdk::JointGroup group, AxisLock& data);

    /**
     * @brief [Non-blocking] Get the leader robot axis locking status
     * @param[in] idx Index of the robot pair to get states for. This index is the same as the
     * index of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to get the axis lock state for.
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @warning This fuction is less efficient than the other overloaded one as additional runtime
     * memory allocation and data copying are performed.
     * @return AxisLock
     */
    AxisLock GetAxisLockState(unsigned int idx, rdk::JointGroup group);

    /**
     * @brief [Non-blocking] Query why teleoperation is restricted, paused, or stopped, and
     * what the operator should do next.
     *
     * Covers joint limits, singularities, high joint velocity,
     * robot fault, and control-mode mismatch on both the leader and the follower.
     * [status.primary] is the issue the host should show first; [status.issues] lists
     * every condition that is active right now.
     *
     * @param[in] idx Index of the robot pair. This index is the same as the index of the
     * constructor parameter [robot_pairs_sn].
     * @param[in] group Joint group of the robot pair to query.
     * @param[out] status Snapshot of teleoperation health and operator-facing advice.
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @see TeleopStatus
     * @see TeleopIssue
     */
    void GetTeleopStatus(unsigned int idx, rdk::JointGroup group, TeleopStatus& status) const;

    /**
     * @brief [Non-blocking] Query why teleoperation is restricted, paused, or stopped.
     * @param[in] idx Index of the robot pair. This index is the same as the index of the
     * constructor parameter [robot_pairs_sn].
     * @param[in] group Joint group of the robot pair to query.
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @warning This overload is less efficient than the other one as additional runtime
     * memory allocation and data copying are performed.
     * @return TeleopStatus
     * @see GetTeleopStatus(unsigned int, rdk::JointGroup, TeleopStatus&)
     */
    TeleopStatus GetTeleopStatus(unsigned int idx, rdk::JointGroup group) const;

    /**
     * @brief [Blocking] Set reference joint positions used in the robot's null-space posture
     * control module for the specified leader robot. By "leader robot" we mean the first robot in
     * [robot_pairs_sn], which interacts with human hands. Call this only after Start() is
     * triggered.
     * @param[in] idx Index of the robot pair to set null-space posture for. This index is the same
     * as the index of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to set the null-space posture for.
     * @param[in] ref_joint_positions Reference joint positions for the null-space posture control
     * of the specified leader robot: \f$ q_{ns} \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad]
     * \f$.
     * @throw std::invalid_argument if [idx] exceeds total number of robot pairs.
     * @throw std::invalid_argument if [ref_joint_positions] contains any value outside joint limits
     * or size of input vector does not match robot DoF.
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
    void SetLeaderNullSpacePosture(
        unsigned int idx, rdk::JointGroup group, const std::vector<double>& ref_joint_positions);

    /**
     * @brief [Blocking] Set reference joint positions used in the robot's null-space posture
     * control module for the specified follower robot. By "follower robot" we mean the second robot
     * in [robot_pairs_sn], which interacts with workpiece. Call this only after Start() is
     * triggered.
     * @param[in] idx Index of the robot pair to set null-space posture for. This index is the same
     * as the index of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to set the null-space posture for.
     * @param[in] ref_joint_positions Reference joint positions for the null-space posture control
     * of the specified follower robot: \f$ q_{ns} \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad]
     * \f$.
     * @throw std::invalid_argument if [idx] exceeds total number of robot pairs.
     * @throw std::invalid_argument if [ref_joint_positions] contains any value outside joint limits
     * or size of input vector does not match robot DoF.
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
    void SetFollowerNullSpacePosture(
        unsigned int idx, rdk::JointGroup group, const std::vector<double>& ref_joint_positions);

    /**
     * @brief [Blocking] Set maximum contact wrench for the follower robot of specified robot
     * pair. The controller will regulate its output to maintain contact wrench (force and moment)
     * with the environment under the set values.
     * @param[in] idx Index of the robot pair to set max contact wrench for. This index is the same
     * as the index of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to set the max contact wrench for.
     * @param[in] max_wrench Maximum contact wrench (force and moment): \f$ F_max \in \mathbb{R}^{6
     * \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ maximum force and \f$
     * \mathbb{R}^{3 \times 1} \f$ maximum moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit:
     * \f$ [N]~[Nm] \f$.
     * @throw std::invalid_argument if [max_wrench] contains any negative value.
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @throw std::logic_error if teleop is not initialized.
     * @note Set the maximum contact wrench again after teleoperation restarts. Restart with
     * Stop() then Init() and Start(), or StopWithIdx() then InitWithIdx() and StartWithIdx().
     */
    void SetFollowerMaxContactWrench(
        unsigned int idx, rdk::JointGroup group, const std::array<double, kCartDoF>& max_wrench);

    /**
     * @brief [Blocking] Set maximum contact wrench for the leader robot of specified robot
     * pair. The controller will regulate its output to maintain contact wrench (force and moment)
     * with the environment under the set values.
     * @param[in] idx Index of the robot pair to set max contact wrench for. This index is the same
     * as the index of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to set the max contact wrench for.
     * @param[in] max_wrench Maximum contact wrench (force and moment): \f$ F_max \in \mathbb{R}^{6
     * \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ maximum force and \f$
     * \mathbb{R}^{3 \times 1} \f$ maximum moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit:
     * \f$ [N]~[Nm] \f$.
     * @throw std::invalid_argument if [max_wrench] contains any negative value.
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @throw std::logic_error if teleop is not initialized.
     * @note Set the maximum contact wrench again after teleoperation restarts. Restart with
     * Stop() then Init() and Start(), or StopWithIdx() then InitWithIdx() and StartWithIdx().
     */
    void SetLeaderMaxContactWrench(
        unsigned int idx, rdk::JointGroup group, const std::array<double, kCartDoF>& max_wrench);

    /**
     * @brief [Blocking] Set stiffness of the Cartesian motion controller of the follower robot in
     * specified robot pair.
     * @param[in] idx Index of the robot pair to set Cartesian stiffness for. This index is the same
     * as the index of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to set the Cartesian stiffness for.
     * @param[in] stiff_scale A scale ratio applied to all 6 axes of the default Cartesian motion
     * stiffness \f$ K_x \in \mathbb{R}^{6 \times 1} \f$. Valid range: [0, 1].
     * @throw std::invalid_argument if outside the valid range.
     * @throw std::logic_error if teleop is not initialized.
     * @note Generally, the user does not need to adjust the stiffness of the follower robot. In
     * particular, when the follower robot is in contact with a workpiece with high stiffness, the
     * stiffness needs to be adjusted to a relatively low level. This depends on the specific
     * application.
     * @note This function blocks until the request is successfully delivered.
     */
    void SetFollowerCartStiff(unsigned int idx, rdk::JointGroup group, double stiff_scale);

    /**
     * @brief [Blocking] Set stiffness of the follower robot's Cartesian motion controller.
     * @param[in] idx Index of the robot pair to set Cartesian stiffness for. This index is the same
     * as the index of the constructor parameter [robot_pairs_sn].
     * @param[in] group The joint group to set the Cartesian stiffness for.
     * @param[in] K_x Cartesian motion stiffness: \f$ K_x \in \mathbb{R}^{6 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear stiffness and \f$
     * \mathbb{R}^{3 \times 1} \f$ angular stiffness: \f$ [k_x, k_y, k_z, k_{Rx}, k_{Ry}, k_{Rz}]^T
     * \f$. Valid range: [0, RobotInfo::K_x_nom]. Unit: \f$ [N/m]:[Nm/rad] \f$.
     * @throw std::invalid_argument if any value outside the valid range.
     * @throw std::logic_error if teleop is not initialized.
     * @note Generally, the user does not need to adjust the stiffness of the follower robot. In
     * particular, when the follower robot is in contact with a workpiece with high stiffness, the
     * stiffness needs to be adjusted to a relatively low level. This depends on the specific
     * application.
     * @note This function blocks until the request is successfully delivered.
     */
    void SetFollowerCartStiff(
        unsigned int idx, rdk::JointGroup group, const std::array<double, kCartDoF>& K_x);

    //======================================= SYSTEM CONTROL =======================================
    /**
     * @brief [Blocking] Try to clear minor or critical fault of the robot without a power cycle.
     * @param[in] timeout_sec Maximum time in seconds to wait for the fault to be successfully
     * cleared. Normally, a minor fault should take no more than 3 seconds to clear, and a critical
     * fault should take no more than 30 seconds to clear.
     * @return For each element in the pair vector, true: successfully cleared fault or no fault for
     * this robot, false: failed to clear fault for this robot. The pattern of the pair vector is
     * the same as the constructor parameter [robot_pairs_sn].
     * @throw std::runtime_error if failed to deliver the request to the connected robot.
     * @note This function blocks until the fault is successfully cleared or [timeout_sec] has
     * elapsed.
     * @warning Clearing a critical fault through this function without a power cycle requires a
     * dedicated device, which may not be installed in older robot models.
     */
    std::vector<std::pair<bool, bool>> ClearFault(unsigned int timeout_sec = 30);

    /**
     * @brief [Non-blocking] Pointers to the underlying rdk::Robot instances of the robot pair.
     * @param[in] idx Index of the robot pair to get rdk instance for. This index is the same as the
     * index of the constructor parameter [robot_pairs_sn].
     * @throw std::invalid_argument if [idx] is outside the valid range.
     * @return Respective pointers to rdk::Robot instances.
     */
    std::pair<std::shared_ptr<rdk::Robot>, std::shared_ptr<rdk::Robot>> instances(unsigned int idx) const;

private:
    class TDK_HIDDEN Impl;
    std::unique_ptr<Impl> pimpl_;
};

} // namespace tdk
} // namespace flexiv
