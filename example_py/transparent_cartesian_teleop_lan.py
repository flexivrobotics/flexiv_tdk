#!/usr/bin/env python

"""
transparent_cartesian_teleop_lan.py

Example usage of Transparent Cartesian teleoperation under Local Area Network,
controlling a follower robot using a leader robot with transparent force feedback.
Supports both keyboard and digital input engage/disengage signal reading,
with various axes lock modes, force scaling, max contact wrench setting,
and teleop status query, etc. Works with single-arm robots and with dual-arm /
multi-arm robots such as Enlight-LL and MICO by applying each command to every
single-arm joint group.

This program is provided only as an example. Users must adapt it to their own application
requirements, safety procedures, and software architecture before deployment.

"""

__copyright__ = "Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved."
__author__ = "Flexiv"

import argparse
import threading
import time
import sys
import math
from typing import List, Optional, Dict, Callable

# pip install flexivtdk (installs the matching flexivrdk dependency)
import flexivtdk


# Helper to convert degree lists to radians
def _deg2rad_list(deg_list):
    return [math.radians(d) for d in deg_list]

# Immutable example parameters
kPreferredJntPos = _deg2rad_list([60, -60, -85, 115, 70, 0, 0])
kHomeJntPos = _deg2rad_list([0, -40, 0, 90, 0, 40, 0])
kDefaultMaxContactWrench = [25.0, 25.0, 25.0, 40.0, 40.0, 40.0]
kIdx = 0

# Single-arm joint groups discovered from the connected robots
g_joint_groups = []
g_joint_group_names = {}

# Mutable process state
g_stop_event = threading.Event()

def log_info(msg):
    print(f"[info] {msg}")


def log_warn(msg):
    print(f"[warn] {msg}", file=sys.stderr)


def log_error(msg):
    print(f"[error] {msg}", file=sys.stderr)


def joint_group_name(group):
    return g_joint_group_names.get(group, str(group))


def discover_joint_groups(robot):
    """Discover every single-arm joint group on the connected robot."""
    global g_joint_groups, g_joint_group_names
    single_arm_groups = robot.info().single_arm_groups
    if not single_arm_groups:
        raise RuntimeError("No single-arm joint group found on the connected robot")
    g_joint_groups = list(single_arm_groups.keys())
    g_joint_group_names = dict(single_arm_groups)
    for name in g_joint_group_names.values():
        log_info("Joint group [{}] will be used for teleoperation".format(name))


def print_teleop_status(group, status):
    """Print a TeleopStatus snapshot from GetTeleopStatus()."""
    name = joint_group_name(group)
    log_info(
        "[{}] Teleop status: initialized={} started={} engaged={} stopped={} fault={} "
        "motion_restricted={}".format(
            name, status.initialized, status.started, status.engaged, status.stopped,
            status.fault, status.motion_restricted))
    if status.primary.code == flexivtdk.TeleopIssueCode.NONE:
        log_info("[{}] No teleop restriction. Safe to continue.".format(name))
        return
    issue = status.primary
    level = flexivtdk.TeleopIssueLevelStr[int(issue.level)]
    log_warn(f"[{name}] [{level}] {issue.title} | {issue.description} | {issue.suggestion}")
    for extra in status.issues:
        if (extra.code == issue.code and extra.side == issue.side
                and extra.joint_index == issue.joint_index):
            continue
        code = flexivtdk.TeleopIssueCodeStr[int(extra.code)]
        log_warn(f"  also: [{code}] {extra.title}")


class TeleoperationController:
    """Encapsulates teleoperation functionality for better organization and maintainability."""
    
    def __init__(self, teleop: flexivtdk.TransparentCartesianTeleopLAN):
        self.teleop = teleop
        self.index = kIdx
        self.cmds = self._get_initial_axis_lock_cmds()
        self._command_map = self._create_command_map()
        self._menu = self._create_menu()
    
    def _default_axis_lock_cmd(self):
        cmd = flexivtdk.AxisLock()
        cmd.lock_trans_axis = [False, False, False]
        cmd.lock_ori_axis = [False, False, False]
        cmd.coord = flexivtdk.AxisLockFrame.TCP
        return cmd

    def _get_initial_axis_lock_cmds(self):
        """Initialize axis lock command objects for every joint group."""
        cmds = {}
        for group in g_joint_groups:
            try:
                cmds[group] = self.teleop.GetAxisLockState(self.index, group)
            except Exception as e:
                # Fallback if GetAxisLockState overload returns differently
                cmds[group] = self._default_axis_lock_cmd()
                log_warn(
                    "Failed to get initial axis lock state for [{}], using default: {}".format(
                        joint_group_name(group), e))
        return cmds
    
    def _create_command_map(self) -> Dict[str, Callable]:
        """Create a mapping of keyboard commands to their corresponding methods."""
        return {
            # Translation locks WORLD coord
            'x': lambda: self._toggle_axis_lock(0, 'trans', flexivtdk.AxisLockFrame.WORLD),
            'y': lambda: self._toggle_axis_lock(1, 'trans', flexivtdk.AxisLockFrame.WORLD),
            'z': lambda: self._toggle_axis_lock(2, 'trans', flexivtdk.AxisLockFrame.WORLD),
            # Orientation locks WORLD coord
            'q': lambda: self._toggle_axis_lock(0, 'ori', flexivtdk.AxisLockFrame.WORLD),
            'w': lambda: self._toggle_axis_lock(1, 'ori', flexivtdk.AxisLockFrame.WORLD),
            'e': lambda: self._toggle_axis_lock(2, 'ori', flexivtdk.AxisLockFrame.WORLD),
            # Translation locks TCP coord
            'X': lambda: self._toggle_axis_lock(0, 'trans', flexivtdk.AxisLockFrame.TCP),
            'Y': lambda: self._toggle_axis_lock(1, 'trans', flexivtdk.AxisLockFrame.TCP),
            'Z': lambda: self._toggle_axis_lock(2, 'trans', flexivtdk.AxisLockFrame.TCP),
            # Orientation locks TCP coord
            'Q': lambda: self._toggle_axis_lock(0, 'ori', flexivtdk.AxisLockFrame.TCP),
            'W': lambda: self._toggle_axis_lock(1, 'ori', flexivtdk.AxisLockFrame.TCP),
            'E': lambda: self._toggle_axis_lock(2, 'ori', flexivtdk.AxisLockFrame.TCP),
            # Teleop engage/disengage
            'r': lambda: self._safe_engage(True),
            'R': lambda: self._safe_engage(False),
            # Wrench feedback scaling
            't': lambda: self._safe_set_wrench_feedback_scaling(0.5),
            'T': lambda: self._safe_set_wrench_feedback_scaling(2.0),
            'c': lambda: self._safe_set_wrench_feedback_scaling(1.0),
            # Presets: unlock/lock all axes in TCP coord
            'u': self._unlock_all_axes,
            'U': self._lock_all_axes,
            # Null-space postures
            'i': lambda: self._safe_set_leader_nullspace(kPreferredJntPos),
            'I': lambda: self._safe_set_leader_nullspace(kHomeJntPos),
            'o': lambda: self._safe_set_follower_nullspace(kPreferredJntPos),
            'O': lambda: self._safe_set_follower_nullspace(kHomeJntPos),
            # Max contact wrench (follower)
            'p': lambda: self._safe_set_follower_max_contact_wrench(kDefaultMaxContactWrench),
            # Repulsive force
            'a': lambda: self._safe_set_repulsive_force([5.0, 0.0, 0.0]),
            'A': lambda: self._safe_set_repulsive_force([-5.0, 0.0, 0.0]),
            'C': lambda: self._safe_set_repulsive_force([0.0, 0.0, 0.0]),
            # Start/stop teleop
            'b': self._stop_teleop,
            'B': self._start_teleop,
            # Check teleop stopped state
            's': self._check_teleop_state,
            # Teleop status snapshot
            'h': self._print_teleop_status,
        }
    
    def _create_menu(self) -> str:
        """Create the command menu string."""
        return """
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
    """
    
    def _toggle_axis_lock(self, axis_index: int, lock_type: str, coord_type: flexivtdk.AxisLockFrame):
        """Toggle axis lock for the specified axis and type."""
        try:
            locked = None
            for group in g_joint_groups:
                cmd = self.cmds[group]
                # Copy the flag list, flip one axis, then assign the whole list back so
                # the change is stored on the AxisLock object.
                if lock_type == 'trans':
                    lock_axis = list(cmd.lock_trans_axis)
                    lock_axis[axis_index] = not lock_axis[axis_index]
                    cmd.lock_trans_axis = lock_axis
                elif lock_type == 'ori':
                    lock_axis = list(cmd.lock_ori_axis)
                    lock_axis[axis_index] = not lock_axis[axis_index]
                    cmd.lock_ori_axis = lock_axis
                else:
                    raise ValueError(f"Unknown axis lock type: {lock_type}")

                locked = lock_axis[axis_index]
                cmd.coord = coord_type
                self.teleop.SetAxisLockCmd(self.index, group, cmd)
            log_info(
                f"Axis lock toggled: {lock_type}[{axis_index}] = {locked}, "
                f"coord = {coord_type}")
        except Exception as e:
            log_error(f"Failed to toggle axis lock: {e}")
    
    def _unlock_all_axes(self):
        """Unlock all axes in TCP coordinate system."""
        try:
            for group in g_joint_groups:
                cmd = self.cmds[group]
                cmd.lock_ori_axis = [False, False, False]
                cmd.lock_trans_axis = [False, False, False]
                cmd.coord = flexivtdk.AxisLockFrame.TCP
                self.teleop.SetAxisLockCmd(self.index, group, cmd)
            log_info("All axes unlocked")
        except Exception as e:
            log_error(f"Failed to unlock all axes: {e}")
    
    def _lock_all_axes(self):
        """Lock all axes in TCP coordinate system."""
        try:
            for group in g_joint_groups:
                cmd = self.cmds[group]
                cmd.lock_ori_axis = [True, True, True]
                cmd.lock_trans_axis = [True, True, True]
                cmd.coord = flexivtdk.AxisLockFrame.TCP
                self.teleop.SetAxisLockCmd(self.index, group, cmd)
            log_info("All axes locked")
        except Exception as e:
            log_error(f"Failed to lock all axes: {e}")
    
    def _start_teleop(self):
        """Initialize and start teleoperation. Restart requires Init() then Start()."""
        try:
            self.teleop.Init()
            self.teleop.Start()
            log_info("Teleop started")
        except Exception as e:
            log_error(f"Failed to start teleop: {e}")
    
    def _stop_teleop(self):
        """Stop teleoperation and set the stop event."""
        try:
            self.teleop.Stop()
            log_info("Teleop stopped")
        except Exception as e:
            log_error(f"Failed to stop teleop: {e}")
            g_stop_event.set()

    def _check_teleop_state(self):
        """Check and log the teleoperation state."""
        try:
            stopped = self.teleop.stopped(self.index)
            log_info("Teleop pair {} {}".format(self.index, "stopped" if stopped else "started"))
        except Exception as e:
            log_error(f"Failed to check teleop state: {e}")

    def _print_teleop_status(self):
        """Print GetTeleopStatus snapshot and the primary issue if any."""
        try:
            for group in g_joint_groups:
                print_teleop_status(group, self.teleop.GetTeleopStatus(self.index, group))
        except Exception as e:
            log_error(f"Failed to get teleop status: {e}")
    
    def _safe_engage(self, engage: bool):
        """Safely engage or disengage teleop with error handling."""
        try:
            for group in g_joint_groups:
                self.teleop.Engage(self.index, group, engage)
            log_info(f"Teleop {'engaged' if engage else 'disengaged'}")
        except Exception as e:
            log_error(f"Failed to {'engage' if engage else 'disengage'} teleop: {e}")
    
    def _safe_set_wrench_feedback_scaling(self, factor: float):
        """Safely set wrench feedback scaling with error handling."""
        try:
            for group in g_joint_groups:
                self.teleop.SetWrenchFeedbackScalingFactor(self.index, group, factor)
            log_info(f"Wrench feedback scaling factor set to {factor}")
        except Exception as e:
            log_error(f"Failed to set wrench feedback scaling: {e}")
    
    def _safe_set_leader_nullspace(self, posture: List[float]):
        """Safely set leader nullspace posture with error handling."""
        try:
            for group in g_joint_groups:
                self.teleop.SetLeaderNullSpacePosture(self.index, group, posture)
            log_info("Leader nullspace posture set")
        except Exception as e:
            log_error(f"Failed to set leader nullspace posture: {e}")
    
    def _safe_set_follower_nullspace(self, posture: List[float]):
        """Safely set follower nullspace posture with error handling."""
        try:
            for group in g_joint_groups:
                self.teleop.SetFollowerNullSpacePosture(self.index, group, posture)
            log_info("Follower nullspace posture set")
        except Exception as e:
            log_error(f"Failed to set follower nullspace posture: {e}")
    
    def _safe_set_follower_max_contact_wrench(self, wrench: List[float]):
        """Safely set follower max contact wrench with error handling."""
        try:
            for group in g_joint_groups:
                self.teleop.SetFollowerMaxContactWrench(self.index, group, wrench)
            log_info("Follower max contact wrench set")
        except Exception as e:
            log_error(f"Failed to set follower max contact wrench: {e}")

    def _safe_set_repulsive_force(self, force: List[float]):
        """Safely set the follower repulsive force in WORLD frame."""
        try:
            for group in g_joint_groups:
                self.teleop.SetRepulsiveForce(self.index, group, force, True)
            log_info(f"Repulsive force set to {force}")
        except Exception as e:
            log_error(f"Failed to set repulsive force: {e}")
    
    def handle_command(self, user_input: str) -> bool:
        """Handle a single user command."""
        if not user_input:
            print(self._menu)
            return True
        
        ch = user_input[0]
        if ch in self._command_map:
            try:
                self._command_map[ch]()
                return True
            except Exception as e:
                log_error(f"Exception executing command '{ch}': {e}")
                return False
        else:
            print(self._menu) 
            return True


# read digital input and engage/disengage teleop accordingly
def read_digital_input_task(teleop: flexivtdk.TransparentCartesianTeleopLAN):
    while not g_stop_event.is_set() and not teleop.any_fault():
        try:
            # digital_inputs for LAN returns tuple (leader_inputs, follower_inputs)
            di_pair = teleop.digital_inputs(kIdx)
            leader_di, follower_di = di_pair
            # use leader's first DI port as engage/disengage signal.
            # Engage() requires Start(). After Stop() (keyboard 'b'), skip until Start() again.
            if not teleop.stopped(kIdx) and leader_di and len(leader_di) > 0:
                engage_state = bool(leader_di[0])
                for group in g_joint_groups:
                    teleop.Engage(kIdx, group, engage_state)
        except Exception as e:
            log_error(f"Exception in ReadDigitalInputTask: {e}")
        time.sleep(0.01)
    log_info("ReadDigitalInputTask exiting.")


# console task to read user inputs and send commands accordingly
def console_task(teleop: flexivtdk.TransparentCartesianTeleopLAN):
    controller = TeleoperationController(teleop)
    print(controller._menu)
    
    while not g_stop_event.is_set() and not teleop.any_fault():
        try:
            user_input = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            log_info("Console exiting by user interrupt.")
            g_stop_event.set()
            break
        
        if not controller.handle_command(user_input):
            g_stop_event.set()
            break

    log_info("Console thread exiting.")
    return


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Transparent Cartesian Teleop LAN example")
    parser.add_argument("-l", "--leader_sn", required=True, help="serial number of leader robot")
    parser.add_argument("-f", "--follower_sn", required=True, help="serial number of follower robot")
    parser.add_argument("-D", "--enable-digital-input", action="store_true", help="enable digital input reading task")
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None):
    # Program Setup
    # ==============================================================================================
    # Parse arguments
    args = parse_args(argv)
    robot_pairs = [(args.leader_sn, args.follower_sn)]
    
    teleop = None
    console_thr = None
    pedal_thread = None
    
    try:
        # TDK Initialization
        # ==========================================================================================
        # Instantiate teleop interface
        teleop = flexivtdk.TransparentCartesianTeleopLAN(robot_pairs)

        # Discover every single-arm joint group. Dual-arm robots such as Enlight-LL and MICO
        # expose ARM_1 and ARM_2; a single-arm robot exposes ARM_1 only.
        leader_robot, _ = teleop.instances(kIdx)
        discover_joint_groups(leader_robot)

        teleop.Init()
        teleop.Start()
        log_info("Teleop started.")

        # Start console task thread
        console_thr = threading.Thread(target=console_task, args=(teleop,), daemon=True)
        console_thr.start()
        log_info("Console task started.")

        # Start digital input reading task thread accordingly
        if args.enable_digital_input:
            pedal_thread = threading.Thread(target=read_digital_input_task, args=(teleop,), daemon=True)
            pedal_thread.start()
            log_info("DI reading task started.")

        console_thr.join()

        # Set the stop event when console thread exits
        g_stop_event.set()  
        
        if pedal_thread:
            pedal_thread.join(timeout=1.0)

        # Stop teleop process 
        if teleop:
            teleop.Stop()
        log_info("Teleop stopped.")
        
    except KeyboardInterrupt:
        log_info("Program interrupted by user")
        g_stop_event.set()
    except Exception as e:
        log_error(f"Exception in main: {e}")
        g_stop_event.set()
        sys.exit(1)
    finally:
        # Ensure threads are joined properly
        if console_thr and console_thr.is_alive():
            console_thr.join(timeout=1.0)
        if pedal_thread and pedal_thread.is_alive():
            pedal_thread.join(timeout=1.0)
        
        # Ensure teleop is stopped
        if teleop:
            try:
                teleop.Stop()
            except:
                pass  # Ignore errors during cleanup


if __name__ == "__main__":
    main()
