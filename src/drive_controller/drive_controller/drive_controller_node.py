"""
Production-grade ROS2 drive controller node for 6-motor differential drive.
University of Windsor Mars Rover Team (UWR) - CiRC Competition

This node uses a deterministic fixed-rate control loop (NOT callback-driven)
for all motor control operations.  The ``/cmd_vel`` subscriber only stores
the latest command; all CAN communication, ramping, mixing, and telemetry
happen inside ``_control_loop()`` which runs at a fixed rate (default 50 Hz).

Architecture
------------
- 6 × REV SPARK MAX motor controllers on SocketCAN (``can0``)
- Right side: motor IDs 1, 2, 3
- Left side:  motor IDs 4, 5, 6  (inverted by default)
- Arcade-style differential mixing with proportional normalisation
- Duty-cycle ramping for smooth acceleration
- Deadman timer zeros motors if ``/cmd_vel`` stops arriving
- Emergency stop via ``/e_stop`` topic
- Full telemetry published on ``/drive_state``
"""

from __future__ import annotations

import time
from typing import Dict, List

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, Float32MultiArray, MultiArrayDimension, MultiArrayLayout

from drive_controller.can_interface import CANInterface
from drive_controller.motor import Motor
from drive_controller.utils import apply_deadband, clamp, differential_mix, normalize_mix


class DriveControllerNode(Node):
    """Six-motor differential-drive controller for REV SPARK MAX over CAN.

    All motor control happens in :meth:`_control_loop`, which is called by
    a single ROS 2 timer at the configured loop rate.  Subscriber callbacks
    only store data — they never touch the CAN bus.
    """

    def __init__(self) -> None:
        super().__init__("drive_controller_node")

        # ==================================================================
        # 1. Declare ROS 2 parameters
        # ==================================================================
        self.declare_parameter("can_interface", "can0")
        self.declare_parameter("right_motor_ids", [1, 2, 3])
        self.declare_parameter("left_motor_ids", [4, 5, 6])
        self.declare_parameter("invert_left", True)
        self.declare_parameter("invert_right", False)
        self.declare_parameter("loop_rate_hz", 50.0)
        self.declare_parameter("max_duty", 0.5)
        self.declare_parameter("deadband", 0.05)
        self.declare_parameter("cmd_vel_timeout", 0.5)
        self.declare_parameter("max_linear", 1.0)
        self.declare_parameter("max_angular", 1.0)
        self.declare_parameter("max_ramp_delta", 0.05)
        self.declare_parameter("status_period_ms", 50)
        self.declare_parameter("motor_timeout", 1.0)
        self.declare_parameter("debug_can_tx", False)
        self.declare_parameter("debug_can_rx", False)
        self.declare_parameter("test_mode", "full")

        # ==================================================================
        # 2. Read parameters
        # ==================================================================
        can_channel: str = str(self.get_parameter("can_interface").value)
        right_ids: List[int] = list(self.get_parameter("right_motor_ids").value)
        left_ids: List[int] = list(self.get_parameter("left_motor_ids").value)
        invert_left: bool = bool(self.get_parameter("invert_left").value)
        invert_right: bool = bool(self.get_parameter("invert_right").value)
        loop_rate_hz: float = float(self.get_parameter("loop_rate_hz").value)

        self._max_duty: float = float(self.get_parameter("max_duty").value)
        self._deadband: float = float(self.get_parameter("deadband").value)
        self._cmd_vel_timeout: float = float(self.get_parameter("cmd_vel_timeout").value)
        self._max_linear: float = float(self.get_parameter("max_linear").value)
        self._max_angular: float = float(self.get_parameter("max_angular").value)
        self._max_ramp_delta: float = float(self.get_parameter("max_ramp_delta").value)
        self._status_period_ms: int = int(self.get_parameter("status_period_ms").value)
        self._motor_timeout: float = float(self.get_parameter("motor_timeout").value)
        self._debug_can_tx: bool = bool(self.get_parameter("debug_can_tx").value)
        self._debug_can_rx: bool = bool(self.get_parameter("debug_can_rx").value)
        self._test_mode: str = str(self.get_parameter("test_mode").value)

        # ==================================================================
        # 3. Create Motor objects
        # ==================================================================
        self._motors: Dict[int, Motor] = {}
        self._right_ids: List[int] = right_ids
        self._left_ids: List[int] = left_ids

        for mid in right_ids:
            self._motors[mid] = Motor(mid, inverted=invert_right)
        for mid in left_ids:
            self._motors[mid] = Motor(mid, inverted=invert_left)

        # Ordered list of all motor IDs for iteration
        self._all_ids: List[int] = right_ids + left_ids

        self.get_logger().info(
            f"Motors created: right={right_ids} (inv={invert_right}), "
            f"left={left_ids} (inv={invert_left})"
        )

        # ==================================================================
        # 4. Create CAN interface
        # ==================================================================
        self._can = CANInterface(channel=can_channel, logger=self.get_logger())

        # ==================================================================
        # 5. Open CAN bus
        # ==================================================================
        if not self._can.open():
            self.get_logger().fatal(
                f"FATAL: Cannot open CAN bus on {can_channel}. "
                "Node will continue but no motor control is possible."
            )

        # ==================================================================
        # 6. Clear faults on all motors
        # ==================================================================
        for mid in self._all_ids:
            self._can.send_clear_faults(mid)
            self.get_logger().info(f"Cleared faults on motor {mid}")

        # ==================================================================
        # 7. Set status periods on all motors
        # ==================================================================
        for mid in self._all_ids:
            self._can.send_set_status_period(mid, 0, self._status_period_ms)
            self._can.send_set_status_period(mid, 1, self._status_period_ms)
            self.get_logger().info(
                f"Set status periods to {self._status_period_ms}ms on motor {mid}"
            )

        # ==================================================================
        # 8. Create /cmd_vel subscriber (stores data only)
        # ==================================================================
        self._cmd_vel_sub = self.create_subscription(
            Twist, "/cmd_vel", self._cmd_vel_callback, 10
        )

        # ==================================================================
        # 9. Create /drive_state publisher
        # ==================================================================
        self._drive_state_pub = self.create_publisher(
            Float32MultiArray, "/drive_state", 10
        )

        # ==================================================================
        # 10. Internal state
        # ==================================================================
        self._e_stop: bool = False
        self._last_cmd_vel_time: float = time.monotonic()
        self._last_cmd_linear: float = 0.0
        self._last_cmd_angular: float = 0.0
        self._deadman_warned: bool = False  # Log warning only once

        # ==================================================================
        # E-stop subscriber
        # ==================================================================
        self._e_stop_sub = self.create_subscription(
            Bool, "/e_stop", self._e_stop_callback, 10
        )

        # ==================================================================
        # 11. Create the single deterministic control loop timer
        # ==================================================================
        loop_period = 1.0 / loop_rate_hz
        self._control_timer = self.create_timer(loop_period, self._control_loop)

        # ==================================================================
        # Startup banner
        # ==================================================================
        self.get_logger().info(
            "╔══════════════════════════════════════════════════════════╗"
        )
        self.get_logger().info(
            "║       UWR Drive Controller — 6-Motor Diff Drive        ║"
        )
        self.get_logger().info(
            "╠══════════════════════════════════════════════════════════╣"
        )
        self.get_logger().info(
            f"║  CAN interface : {can_channel:<39}║"
        )
        self.get_logger().info(
            f"║  Right motors  : {str(right_ids):<39}║"
        )
        self.get_logger().info(
            f"║  Left motors   : {str(left_ids):<39}║"
        )
        self.get_logger().info(
            f"║  Loop rate     : {loop_rate_hz:<39.1f}║"
        )
        self.get_logger().info(
            f"║  Max duty      : {self._max_duty:<39.2f}║"
        )
        self.get_logger().info(
            f"║  Ramp delta    : {self._max_ramp_delta:<39.3f}║"
        )
        self.get_logger().info(
            f"║  Test mode     : {self._test_mode:<39}║"
        )
        self.get_logger().info(
            "╚══════════════════════════════════════════════════════════╝"
        )

    # ==================================================================
    # Subscriber callbacks (data storage ONLY — no CAN I/O)
    # ==================================================================

    def _cmd_vel_callback(self, msg: Twist) -> None:
        """Store the latest ``/cmd_vel`` command and timestamp.

        **This callback does NOT send any CAN messages.**  All motor
        control is handled in :meth:`_control_loop`.
        """
        self._last_cmd_linear = msg.linear.x
        self._last_cmd_angular = msg.angular.z
        self._last_cmd_vel_time = time.monotonic()
        self._deadman_warned = False  # Reset warning flag on new command

    def _e_stop_callback(self, msg: Bool) -> None:
        """Handle emergency stop commands from ``/e_stop``.

        When e-stop is activated, all motors are immediately zeroed.
        """
        prev = self._e_stop
        self._e_stop = msg.data
        if self._e_stop and not prev:
            self.get_logger().warn(
                "⚠️  E-STOP ACTIVATED — all motors zeroed"
            )
            # Immediately zero all motor targets
            for motor in self._motors.values():
                motor.reset()
        elif not self._e_stop and prev:
            self.get_logger().info("E-STOP released")

    # ==================================================================
    # Deterministic control loop (ALL motor control happens here)
    # ==================================================================

    def _control_loop(self) -> None:
        """Fixed-rate control loop — runs at ``loop_rate_hz``.

        Execution order:
        1. Check e-stop
        2. Check deadman timer
        3. Compute differential mix
        4. Apply test mode limits
        5. Update motor targets
        6. Apply ramping
        7. Send heartbeats (all 6 motors)
        8. Send duty cycles (all 6 motors)
        9. Read CAN feedback (non-blocking)
        10. Check motor health
        11. Publish drive state
        """
        now = time.monotonic()

        # ----------------------------------------------------------
        # 1. Check e-stop
        # ----------------------------------------------------------
        if self._e_stop:
            left_duty = 0.0
            right_duty = 0.0
        else:
            # ----------------------------------------------------------
            # 2. Check deadman timer
            # ----------------------------------------------------------
            cmd_age = now - self._last_cmd_vel_time
            if cmd_age > self._cmd_vel_timeout:
                if not self._deadman_warned:
                    self.get_logger().warn(
                        f"Deadman timeout: no /cmd_vel for {cmd_age:.2f}s "
                        f"(limit={self._cmd_vel_timeout:.2f}s) — zeroing motors"
                    )
                    self._deadman_warned = True
                linear = 0.0
                angular = 0.0
            else:
                linear = self._last_cmd_linear
                angular = self._last_cmd_angular

            # ----------------------------------------------------------
            # 3. Compute differential mix
            # ----------------------------------------------------------
            # Normalise inputs to [-1.0, 1.0]
            lin = clamp(linear / self._max_linear, -1.0, 1.0) if self._max_linear > 0 else 0.0
            ang = clamp(angular / self._max_angular, -1.0, 1.0) if self._max_angular > 0 else 0.0

            # Apply deadband
            lin = apply_deadband(lin, self._deadband)
            ang = apply_deadband(ang, self._deadband)

            # Arcade-style mix
            left_raw, right_raw = differential_mix(lin, ang)

            # Proportional normalisation
            left_norm, right_norm = normalize_mix(left_raw, right_raw)

            # Scale by max_duty
            left_duty = left_norm * self._max_duty
            right_duty = right_norm * self._max_duty

        # ----------------------------------------------------------
        # 4. Apply test mode limits
        # ----------------------------------------------------------
        if self._test_mode == "single":
            # Only motor ID 1 gets commands; all others get 0
            pass  # Handled below in target assignment
        elif self._test_mode == "low_power":
            left_duty = clamp(left_duty, -0.15, 0.15)
            right_duty = clamp(right_duty, -0.15, 0.15)
        # "full" — no additional limits

        # ----------------------------------------------------------
        # 5. Update motor targets
        # ----------------------------------------------------------
        for mid in self._right_ids:
            if self._test_mode == "single" and mid != 1:
                self._motors[mid].set_target(0.0)
            else:
                self._motors[mid].set_target(right_duty)

        for mid in self._left_ids:
            if self._test_mode == "single":
                self._motors[mid].set_target(0.0)
            else:
                self._motors[mid].set_target(left_duty)

        # ----------------------------------------------------------
        # 6. Apply ramping
        # ----------------------------------------------------------
        for mid in self._all_ids:
            self._motors[mid].apply_ramp(self._max_ramp_delta)

        # ----------------------------------------------------------
        # 7. Send heartbeats (ALL 6 motors, every cycle)
        # ----------------------------------------------------------
        for mid in self._all_ids:
            success = self._can.send_heartbeat(mid)
            if success:
                self._motors[mid].last_heartbeat_time = now
            if self._debug_can_tx and success:
                self.get_logger().debug(
                    f"TX HB  | motor={mid} | arb=0x{CANInterface._arb(CANInterface.BASE_HEARTBEAT, mid):08X}"
                )

        # ----------------------------------------------------------
        # 8. Send duty cycles (ALL 6 motors, every cycle)
        # ----------------------------------------------------------
        for mid in self._all_ids:
            motor = self._motors[mid]
            can_duty = motor.get_can_duty()
            success = self._can.send_duty_cycle(mid, can_duty)
            if self._debug_can_tx and success:
                self.get_logger().debug(
                    f"TX DUTY | motor={mid} | duty={motor.duty_cycle:.4f} | "
                    f"can_duty={can_duty:.4f} | inv={motor.inverted}"
                )

        # ----------------------------------------------------------
        # 9. Read CAN feedback (non-blocking drain)
        # ----------------------------------------------------------
        self._read_can_feedback()

        # ----------------------------------------------------------
        # 10. Check motor health
        # ----------------------------------------------------------
        for mid in self._all_ids:
            motor = self._motors[mid]
            was_online = motor.online
            is_online = motor.check_online(self._motor_timeout)
            if was_online and not is_online:
                self.get_logger().warn(
                    f"Motor {mid} went OFFLINE (no status for "
                    f">{self._motor_timeout:.1f}s)"
                )
            if motor.has_fault:
                self.get_logger().warn(
                    f"Motor {mid} FAULT: active=0x{motor.fault_bits:04X}, "
                    f"sticky=0x{motor.sticky_fault_bits:04X}"
                )

        # ----------------------------------------------------------
        # 11. Publish drive state
        # ----------------------------------------------------------
        self._publish_drive_state()

    # ==================================================================
    # CAN feedback reader
    # ==================================================================

    def _read_can_feedback(self) -> None:
        """Read all available CAN messages (non-blocking) and update motor states."""
        while True:
            msg = self._can.read_message(timeout=0.0)
            if msg is None:
                break

            arb_id = msg.arbitration_id

            # Only process SPARK MAX frames
            if not CANInterface.is_sparkmax_frame(arb_id):
                continue

            device_id = CANInterface.parse_motor_id(arb_id)
            api_id = CANInterface.parse_api_id(arb_id)

            # Only process frames for motors we manage
            if device_id not in self._motors:
                continue

            motor = self._motors[device_id]

            if api_id == CANInterface.BASE_STATUS_0:
                applied_output, faults, sticky_faults = CANInterface.decode_status0(msg.data)
                motor.update_status0(applied_output, faults, sticky_faults)
                if self._debug_can_rx:
                    self.get_logger().debug(
                        f"RX S0  | motor={device_id} | output={applied_output:.3f} | "
                        f"faults=0x{faults:04X} | sticky=0x{sticky_faults:04X}"
                    )

            elif api_id == CANInterface.BASE_STATUS_1:
                velocity, temperature, voltage, current = CANInterface.decode_status1(msg.data)
                motor.update_status1(velocity, temperature, voltage, current)
                if self._debug_can_rx:
                    self.get_logger().debug(
                        f"RX S1  | motor={device_id} | vel={velocity:.1f}RPM | "
                        f"temp={temperature:.0f}°C | V={voltage:.1f}V | "
                        f"I={current:.1f}A"
                    )

    # ==================================================================
    # Drive state publisher
    # ==================================================================

    def _publish_drive_state(self) -> None:
        """Publish telemetry for all 6 motors on ``/drive_state``.

        Layout (Float32MultiArray, 36 elements):
        - data[ 0: 6] = velocities (RPM) for motors 1-6
        - data[ 6:12] = currents (A) for motors 1-6
        - data[12:18] = faults (1.0 or 0.0) for motors 1-6
        - data[18:24] = duty_cycles for motors 1-6
        - data[24:30] = temperatures (°C) for motors 1-6
        - data[30:36] = voltages (V) for motors 1-6
        """
        msg = Float32MultiArray()

        # Build layout descriptor
        msg.layout = MultiArrayLayout()
        msg.layout.dim = [
            MultiArrayDimension(label="velocity_rpm", size=6, stride=36),
            MultiArrayDimension(label="current_a", size=6, stride=30),
            MultiArrayDimension(label="fault_flag", size=6, stride=24),
            MultiArrayDimension(label="duty_cycle", size=6, stride=18),
            MultiArrayDimension(label="temperature_c", size=6, stride=12),
            MultiArrayDimension(label="voltage_v", size=6, stride=6),
        ]
        msg.layout.data_offset = 0

        # Build data array in motor ID order
        data: List[float] = []

        # Velocities [0:6]
        for mid in self._all_ids:
            data.append(float(self._motors[mid].velocity))

        # Currents [6:12]
        for mid in self._all_ids:
            data.append(float(self._motors[mid].current))

        # Faults [12:18]
        for mid in self._all_ids:
            data.append(1.0 if self._motors[mid].has_fault else 0.0)

        # Duty cycles [18:24]
        for mid in self._all_ids:
            data.append(float(self._motors[mid].duty_cycle))

        # Temperatures [24:30]
        for mid in self._all_ids:
            data.append(float(self._motors[mid].temperature))

        # Voltages [30:36]
        for mid in self._all_ids:
            data.append(float(self._motors[mid].voltage))

        msg.data = data
        self._drive_state_pub.publish(msg)

    # ==================================================================
    # Shutdown
    # ==================================================================

    def destroy_node(self) -> None:
        """Clean shutdown: zero all motors, close CAN bus."""
        self.get_logger().info("Shutting down drive controller...")

        # Send zero duty to all motors
        for mid in self._all_ids:
            self._motors[mid].reset()
            self._can.send_duty_cycle(mid, 0.0)
            self.get_logger().info(f"Sent zero duty to motor {mid}")

        # Close CAN bus
        self._can.close()

        self.get_logger().info("Drive controller shutdown complete")
        super().destroy_node()


# ======================================================================
# Entry point
# ======================================================================

def main(args=None):
    """ROS 2 entry point for the drive controller node."""
    rclpy.init(args=args)
    node = DriveControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
