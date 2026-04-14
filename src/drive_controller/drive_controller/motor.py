"""Motor state representation for SPARK MAX motor controllers.

Each Motor instance tracks the commanded duty cycle, telemetry feedback,
fault state, and online status for a single REV SPARK MAX controller.
"""

from __future__ import annotations

import time

from drive_controller.utils import clamp


class Motor:
    """State container for a single SPARK MAX motor controller.

    Parameters
    ----------
    motor_id:
        CAN device ID (1–63).
    inverted:
        If ``True``, the duty cycle sent over CAN is negated to account
        for physical motor mounting direction.
    """

    __slots__ = (
        "id",
        "duty_cycle",
        "target_duty",
        "velocity",
        "current",
        "temperature",
        "voltage",
        "applied_output",
        "fault",
        "fault_bits",
        "sticky_fault_bits",
        "inverted",
        "last_update_time",
        "last_heartbeat_time",
        "online",
    )

    def __init__(self, motor_id: int, inverted: bool = False) -> None:
        self.id: int = motor_id
        self.duty_cycle: float = 0.0
        self.target_duty: float = 0.0
        self.velocity: float = 0.0
        self.current: float = 0.0
        self.temperature: float = 0.0
        self.voltage: float = 0.0
        self.applied_output: float = 0.0
        self.fault: bool = False
        self.fault_bits: int = 0
        self.sticky_fault_bits: int = 0
        self.inverted: bool = inverted
        self.last_update_time: float = 0.0
        self.last_heartbeat_time: float = 0.0
        self.online: bool = False

    # ------------------------------------------------------------------
    # Duty cycle control
    # ------------------------------------------------------------------

    def set_target(self, duty: float) -> None:
        """Set the target duty cycle, clamped to [-1.0, 1.0].

        Parameters
        ----------
        duty:
            Desired duty cycle (-1.0 to 1.0).
        """
        self.target_duty = clamp(duty, -1.0, 1.0)

    def apply_ramp(self, max_delta: float) -> None:
        """Ramp ``duty_cycle`` toward ``target_duty`` by at most *max_delta*.

        This provides smooth acceleration/deceleration by limiting the
        rate of change per control loop cycle.

        Parameters
        ----------
        max_delta:
            Maximum allowed change in duty cycle per call.
        """
        diff = self.target_duty - self.duty_cycle
        if abs(diff) <= max_delta:
            self.duty_cycle = self.target_duty
        elif diff > 0:
            self.duty_cycle += max_delta
        else:
            self.duty_cycle -= max_delta

    def get_can_duty(self) -> float:
        """Return the duty cycle to send over CAN, accounting for inversion.

        Returns
        -------
        float
            Negated duty if motor is inverted, otherwise raw duty.
        """
        return self.duty_cycle * -1.0 if self.inverted else self.duty_cycle

    # ------------------------------------------------------------------
    # Telemetry updates
    # ------------------------------------------------------------------

    def update_status0(
        self,
        applied_output: float,
        faults: int,
        sticky_faults: int,
    ) -> None:
        """Update motor state from a Status 0 CAN frame.

        Parameters
        ----------
        applied_output:
            Applied output as a fraction (-1.0 to 1.0).
        faults:
            Active fault bitfield (uint16).
        sticky_faults:
            Sticky fault bitfield (uint16).
        """
        self.applied_output = applied_output
        self.fault_bits = faults
        self.sticky_fault_bits = sticky_faults
        self.fault = faults != 0
        self.last_update_time = time.monotonic()
        self.online = True

    def update_status1(
        self,
        velocity: float,
        temperature: float,
        voltage: float,
        current: float,
    ) -> None:
        """Update motor state from a Status 1 CAN frame.

        Parameters
        ----------
        velocity:
            Motor velocity in RPM (float32).
        temperature:
            Motor temperature in °C (uint8).
        voltage:
            Bus voltage in volts (uint16 / 256.0).
        current:
            Motor current in amps (uint8 × 0.5).
        """
        self.velocity = velocity
        self.temperature = temperature
        self.voltage = voltage
        self.current = current
        self.last_update_time = time.monotonic()
        self.online = True

    # ------------------------------------------------------------------
    # Health monitoring
    # ------------------------------------------------------------------

    def check_online(self, timeout: float) -> bool:
        """Check whether the motor has reported within *timeout* seconds.

        Parameters
        ----------
        timeout:
            Maximum allowed time since last telemetry update.

        Returns
        -------
        bool
            ``True`` if the motor is considered online.
        """
        if self.last_update_time == 0.0:
            # Never received a status frame yet
            self.online = False
            return False
        self.online = (time.monotonic() - self.last_update_time) <= timeout
        return self.online

    def reset(self) -> None:
        """Zero the duty cycle and target duty (emergency stop helper)."""
        self.duty_cycle = 0.0
        self.target_duty = 0.0

    # ------------------------------------------------------------------
    # Properties
    # ------------------------------------------------------------------

    @property
    def has_fault(self) -> bool:
        """Return ``True`` if any active fault bits are set."""
        return self.fault_bits != 0

    def __repr__(self) -> str:
        return (
            f"Motor(id={self.id}, duty={self.duty_cycle:.3f}, "
            f"target={self.target_duty:.3f}, vel={self.velocity:.1f}RPM, "
            f"online={self.online}, fault=0x{self.fault_bits:04X})"
        )
