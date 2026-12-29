#!/usr/bin/env python

"""
transparent_cartesian_teleop_wan_pro.py

Example usage of Transparent Cartesian teleoperation over WAN (TDK Professional Edition,
TDK Server credential). Controls a follower robot from a leader robot with transparent
force feedback. Supports keyboard and digital input engage/disengage, message latency
query, teleop status query, and optional GripperRemoteControl when a follower gripper
device name is provided. Works with single-arm robots and with dual-arm / multi-arm
robots such as Enlight-LL and MICO by applying each command to every single-arm joint
group.

This program is provided only as an example. Users must adapt it to their own application
requirements, safety procedures, and software architecture before deployment.

"""

from __future__ import annotations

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


def _deg2rad_list(deg_list):
    return [math.radians(d) for d in deg_list]


def _clamp(value, lo, hi):
    return max(lo, min(value, hi))


# Immutable example parameters
kPreferredJntPos = _deg2rad_list([60, -60, -85, 115, 70, 0, 0])
kHomeJntPos = _deg2rad_list([0, -40, 0, 90, 0, 40, 0])
kDefaultMaxContactWrench = [25.0, 25.0, 25.0, 10.0, 10.0, 10.0]
kIdx = 0

# Single-arm joint groups discovered from the connected robot
g_joint_groups = []
g_joint_group_names = {}

# Mutable process state
g_stop_event = threading.Event()
g_gripper_names = []
g_gripper_by_group = {}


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


def map_gripper_names():
    """Map [-n] gripper names onto the discovered joint groups."""
    global g_gripper_by_group
    g_gripper_by_group = {}
    if not g_gripper_names:
        return
    if len(g_gripper_names) == 1:
        for group in g_joint_groups:
            g_gripper_by_group[group] = g_gripper_names[0]
        return
    if len(g_gripper_names) != len(g_joint_groups):
        raise ValueError(
            "Provide either one --gripper-name for every joint group, or one name per group")
    for group, name in zip(g_joint_groups, g_gripper_names):
        g_gripper_by_group[group] = name


def print_teleop_status(group, status):
    """Print a TeleopStatus snapshot from GetTeleopStatus()."""
    name = joint_group_name(group)
    log_info(
        "[{}] Teleop status: initialized={} started={} engaged={} stopped={} fault={} "
        "motion_restricted={} latency={:.1f}/{:.1f} ms".format(
            name, status.initialized, status.started, status.engaged, status.stopped,
            status.fault, status.motion_restricted, status.latency_ms,
            status.latency_threshold_ms))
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


def print_gripper_states(gripper: flexivtdk.GripperRemoteControl):
    for group in g_gripper_by_group:
        try:
            states = gripper.states(kIdx, group)
            log_info(
                "[{}] Gripper states: width = {:.4f} m, force = {:.2f} N, is_moving = {}".format(
                    joint_group_name(group), states.width, states.force, states.is_moving))
        except Exception as e:
            log_warn("[{}] Gripper states not available yet: {}".format(
                joint_group_name(group), e))


class WanTeleoperationController:
    """Encapsulates WAN teleoperation functionality for better organization and maintainability."""

    def __init__(self, teleop: flexivtdk.TransparentCartesianTeleopWAN,
                 gripper: Optional[flexivtdk.GripperRemoteControl] = None):
        self.teleop = teleop
        self.gripper = gripper
        self.index = kIdx
        self._command_map = self._create_command_map()
        self._menu = self._create_menu()

    def _create_command_map(self) -> Dict[str, Callable]:
        command_map = {
            'r': lambda: self._safe_engage(True),
            'R': lambda: self._safe_engage(False),
            'i': lambda: self._safe_set_nullspace(kPreferredJntPos),
            'I': lambda: self._safe_set_nullspace(kHomeJntPos),
            'p': lambda: self._safe_set_max_contact_wrench(kDefaultMaxContactWrench),
            'u': self._start_teleop,
            'U': self._stop_teleop,
            'l': self._print_latency,
            'h': self._print_teleop_status,
        }
        if self.gripper is not None:
            command_map.update({
                'G': self._gripper_enable,
                'D': self._gripper_disable,
                'N': self._gripper_init,
                'o': self._gripper_open,
                'c': self._gripper_close,
                's': self._gripper_stop,
                't': lambda: print_gripper_states(self.gripper),
                'P': self._print_gripper_params,
            })
        return command_map

    def _create_menu(self) -> str:
        menu = """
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

  --- TCP message latency ---
    l        : Print current message latency in milliseconds

  --- Teleop status ---
    h        : Print why teleop is restricted / paused and what to do next
"""
        if self.gripper is not None:
            menu += """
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
"""
        menu += """
  --- Help ---
    Any other key to show this help menu
    """
        return menu

    def _start_teleop(self):
        try:
            self.teleop.Init()
            self.teleop.Start()
            log_info("Teleop started")
        except Exception as e:
            log_error(f"Failed to start teleop: {e}")

    def _stop_teleop(self):
        try:
            self.teleop.Stop()
            log_info("Teleop stopped")
        except Exception as e:
            log_error(f"Failed to stop teleop: {e}")
            g_stop_event.set()

    def _print_latency(self):
        try:
            ok, latency_ms = self.teleop.CheckTeleopConnectionLatency(self.index)
            if ok:
                log_info(f"Current message latency is: {latency_ms}ms")
            else:
                log_warn("WAN teleop is disconnected.")
        except Exception as e:
            log_error(f"Error checking TCP latency: {e}")

    def _print_teleop_status(self):
        try:
            for group in g_joint_groups:
                print_teleop_status(group, self.teleop.GetTeleopStatus(self.index, group))
        except Exception as e:
            log_error(f"Failed to get teleop status: {e}")

    def _safe_engage(self, engage: bool):
        try:
            for group in g_joint_groups:
                self.teleop.Engage(self.index, group, engage)
            log_info(f"Teleop {'engaged' if engage else 'disengaged'}")
        except Exception as e:
            log_error(f"Failed to {'engage' if engage else 'disengage'} teleop: {e}")

    def _safe_set_nullspace(self, posture: List[float]):
        try:
            for group in g_joint_groups:
                self.teleop.SetNullSpacePosture(self.index, group, posture)
            log_info("Nullspace posture set")
        except Exception as e:
            log_error(f"Failed to set nullspace posture: {e}")

    def _safe_set_max_contact_wrench(self, wrench: List[float]):
        try:
            for group in g_joint_groups:
                self.teleop.SetMaxContactWrench(self.index, group, wrench)
            log_info("Max contact wrench set")
        except Exception as e:
            log_error(f"Failed to set max contact wrench: {e}")

    def _require_leader(self, command: str) -> bool:
        if self.teleop.role() != flexivtdk.Role.WAN_TELEOP_LEADER:
            log_warn(f"Command '{command}' is only available on the leader")
            return False
        return True

    def _gripper_enable(self):
        if not self._require_leader('G'):
            return
        for group, name in g_gripper_by_group.items():
            self.gripper.Enable(self.index, group, name)
            log_info("[{}] Follower gripper [{}] enabled".format(joint_group_name(group), name))

    def _gripper_disable(self):
        if not self._require_leader('D'):
            return
        for group in g_gripper_by_group:
            self.gripper.Disable(self.index, group)
            log_info("[{}] Follower gripper disabled".format(joint_group_name(group)))

    def _gripper_init(self):
        if not self._require_leader('N'):
            return
        for group in g_gripper_by_group:
            self.gripper.Init(self.index, group)
            log_info("[{}] Follower gripper initialization triggered".format(
                joint_group_name(group)))

    def _gripper_open(self):
        if not self._require_leader('o'):
            return
        for group in g_gripper_by_group:
            params = self.gripper.params(self.index, group)
            velocity = _clamp(0.5 * params.max_vel, params.min_vel, params.max_vel)
            force_limit = _clamp(0.5 * params.max_force, params.min_force, params.max_force)
            self.gripper.Move(self.index, group, params.max_width, velocity, force_limit)
            log_info(
                "[{}] Open command sent: width = {:.4f} m, velocity = {:.4f} m/s, "
                "force_limit = {:.2f} N".format(
                    joint_group_name(group), params.max_width, velocity, force_limit))

    def _gripper_close(self):
        if not self._require_leader('c'):
            return
        for group in g_gripper_by_group:
            params = self.gripper.params(self.index, group)
            force = _clamp(0.5 * params.max_force, params.min_force, params.max_force)
            self.gripper.Grasp(self.index, group, force)
            log_info("[{}] Grasp command sent: force = {:.2f} N".format(
                joint_group_name(group), force))

    def _gripper_stop(self):
        if not self._require_leader('s'):
            return
        for group in g_gripper_by_group:
            self.gripper.Stop(self.index, group)
            log_info("[{}] Stop command sent".format(joint_group_name(group)))

    def _print_gripper_params(self):
        for group in g_gripper_by_group:
            try:
                params = self.gripper.params(self.index, group)
                log_info(
                    "[{}] Gripper params: width = [{:.4f}, {:.4f}] m, velocity = [{:.4f}, "
                    "{:.4f}] m/s, force = [{:.2f}, {:.2f}] N".format(
                        joint_group_name(group), params.min_width, params.max_width,
                        params.min_vel, params.max_vel, params.min_force, params.max_force))
            except Exception as e:
                log_warn("[{}] Gripper params not available yet: {}".format(
                    joint_group_name(group), e))

    def handle_command(self, user_input: str) -> bool:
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


def read_digital_input_task(teleop: flexivtdk.TransparentCartesianTeleopWAN,
                            gripper: Optional[flexivtdk.GripperRemoteControl] = None):
    di1_stable = False
    di1_counter = 0
    gripper_opened = False
    while not g_stop_event.is_set() and not teleop.fault(kIdx):
        try:
            di_state = teleop.digital_inputs(kIdx)
            # Engage() requires Start(). After Stop() (keyboard 'U'), skip until Start() again.
            if not teleop.stopped(kIdx) and di_state and len(di_state) > 0:
                engage_state = bool(di_state[0])
                for group in g_joint_groups:
                    teleop.Engage(kIdx, group, engage_state)

            if gripper is not None and di_state and len(di_state) > 1:
                di1_raw = bool(di_state[1])
                if di1_raw != di1_stable:
                    di1_counter += 1
                    if di1_counter >= 3:
                        di1_stable = di1_raw
                        di1_counter = 0
                        if di1_stable:
                            for group in g_gripper_by_group:
                                try:
                                    params = gripper.params(kIdx, group)
                                    if not gripper_opened:
                                        width = _clamp(0.5 * params.max_width, params.min_width,
                                                       params.max_width)
                                        velocity = _clamp(0.5 * params.max_vel, params.min_vel,
                                                          params.max_vel)
                                        force_limit = _clamp(0.5 * params.max_force,
                                                             params.min_force, params.max_force)
                                        gripper.Move(kIdx, group, width, velocity, force_limit)
                                        log_info(
                                            "[{}] DI1 pressed: opening gripper to width = "
                                            "{:.4f} m".format(joint_group_name(group), width))
                                    else:
                                        force = _clamp(40.0, params.min_force, params.max_force)
                                        gripper.Grasp(kIdx, group, force)
                                        log_info(
                                            "[{}] DI1 pressed: closing gripper with force = "
                                            "{:.2f} N".format(joint_group_name(group), force))
                                except Exception as e:
                                    log_warn("[{}] DI1 gripper action failed: {}".format(
                                        joint_group_name(group), e))
                            gripper_opened = not gripper_opened
                else:
                    di1_counter = 0
        except Exception as e:
            log_error(f"Exception in ReadDigitalInputTask: {e}")
        time.sleep(0.01)
    log_info("ReadDigitalInputTask exiting.")


def console_task(teleop: flexivtdk.TransparentCartesianTeleopWAN,
                 gripper: Optional[flexivtdk.GripperRemoteControl] = None):
    controller = WanTeleoperationController(teleop, gripper)
    print(controller._menu)

    while not g_stop_event.is_set() and not teleop.fault(kIdx):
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


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Transparent Cartesian Teleop WAN example (Professional Edition)")
    parser.add_argument("-l", "--leader_sn", required=True, help="serial number of leader robot")
    parser.add_argument("-f", "--follower_sn", required=True, help="serial number of follower robot")
    parser.add_argument("-r", "--role", required=True, choices=["leader", "follower"], help="role in teleop")
    parser.add_argument("-c", "--client-config", required=True,
        help="Path to client.conf from the TDK Server credential package")
    parser.add_argument("-n", "--gripper-name", action="append", default=[],
        help="Follower gripper device name. Repeat once per joint group, or provide one name "
             "for every group. Enables GripperRemoteControl")
    parser.add_argument("-D", "--enable-digital-input", action="store_true",
        help="enable digital input reading task")
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None):
    global g_gripper_names
    args = parse_args(argv)
    g_gripper_names = list(args.gripper_name)

    if args.role == 'follower':
        role = flexivtdk.Role.WAN_TELEOP_FOLLOWER
    else:
        role = flexivtdk.Role.WAN_TELEOP_LEADER

    network_cfg = flexivtdk.NetworkCfgPro()
    network_cfg.client_config_file = args.client_config
    robot_pairs = [(args.leader_sn, args.follower_sn)]

    teleop = None
    gripper = None
    console_thr = None
    pedal_thread = None

    try:
        teleop = flexivtdk.TransparentCartesianTeleopWAN(robot_pairs, role, network_cfg)

        pair_sn = teleop.robot_pair_sn(kIdx)
        log_info(
            "role={} robot_pair_sn=({}, {})".format(
                flexivtdk.RoleTypeStr[int(teleop.role())], pair_sn[0], pair_sn[1]))

        # Discover every single-arm joint group. Dual-arm robots such as Enlight-LL and MICO
        # expose ARM_1 and ARM_2; a single-arm robot exposes ARM_1 only.
        discover_joint_groups(teleop.instance(kIdx))
        map_gripper_names()

        if g_gripper_by_group:
            gripper = flexivtdk.GripperRemoteControl(teleop, network_cfg)
            for group, name in g_gripper_by_group.items():
                log_info(
                    "Gripper remote control is ENABLED for [{}], target gripper device: [{}]"
                    .format(joint_group_name(group), name))
        else:
            log_info("Gripper remote control is DISABLED (no --gripper-name provided).")

        teleop.Init()
        teleop.Start()
        for group in g_joint_groups:
            teleop.SetMaxContactWrench(kIdx, group, kDefaultMaxContactWrench)

        if role == flexivtdk.Role.WAN_TELEOP_FOLLOWER and gripper is not None:
            for group, name in g_gripper_by_group.items():
                try:
                    gripper.EnableLocal(kIdx, group, name)
                except Exception as e:
                    log_error(
                        f"Failed to auto-enable gripper [{name}] on follower group "
                        f"[{joint_group_name(group)}]: {e}. "
                        "The leader can still retry via the 'G' console command.")

        log_info("WAN Teleop started.")

        console_thr = threading.Thread(
            target=console_task, args=(teleop, gripper), daemon=True)
        console_thr.start()
        log_info("Console task started.")

        if args.role == 'leader' and args.enable_digital_input:
            di1_note = ("toggles follower gripper open/close"
                        if gripper is not None else "unused (gripper feature disabled)")
            log_info(
                "Starting ReadDigitalInputTask thread as role is 'leader' and requested by "
                f"--enable-digital-input flag. DI0: arm teleop engagement; DI1: {di1_note}.")
            pedal_thread = threading.Thread(
                target=read_digital_input_task, args=(teleop, gripper), daemon=True)
            pedal_thread.start()
        else:
            log_info("ReadDigitalInputTask thread NOT started (role is not 'leader' or "
                     "--enable-digital-input flag not provided).")

        console_thr.join()
        g_stop_event.set()

        if pedal_thread:
            pedal_thread.join(timeout=1.0)

        if teleop:
            teleop.Stop()
        log_info("WAN Teleop stopped.")

    except KeyboardInterrupt:
        log_info("Program interrupted by user")
        g_stop_event.set()
    except Exception as e:
        log_error(f"Exception in main: {e}")
        g_stop_event.set()
        sys.exit(1)
    finally:
        if console_thr and console_thr.is_alive():
            console_thr.join(timeout=1.0)
        if pedal_thread and pedal_thread.is_alive():
            pedal_thread.join(timeout=1.0)
        if teleop:
            try:
                teleop.Stop()
            except Exception:
                pass


if __name__ == "__main__":
    main()
