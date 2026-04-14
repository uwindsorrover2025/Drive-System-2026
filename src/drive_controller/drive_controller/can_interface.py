"""Centralized CAN bus interface for SPARK MAX motor controllers.

Provides a thread-safe abstraction over ``python-can`` for sending and
receiving CAN frames to/from REV SPARK MAX controllers on a SocketCAN bus.
All CAN protocol constants and frame encoding/decoding are centralised here.
"""

from __future__ import annotations

import struct
import threading
from typing import Optional, Tuple

import can


class CANInterface:
    """Thread-safe CAN bus interface for REV SPARK MAX controllers.

    Parameters
    ----------
    channel:
        SocketCAN interface name (e.g. ``"can0"``).
    logger:
        ROS 2 logger instance for diagnostic output.
    """

    # ------------------------------------------------------------------
    # CAN protocol constants (REV SPARK MAX)
    # ------------------------------------------------------------------
    BASE_HEARTBEAT: int       = 0x02052C80
    BASE_SET_DUTY: int        = 0x02050080
    BASE_CLEAR_FAULTS: int    = 0x02051B80
    BASE_SET_STATUS0_PERIOD: int = 0x02051800
    BASE_SET_STATUS1_PERIOD: int = 0x02051840
    BASE_STATUS_0: int        = 0x02051400
    BASE_STATUS_1: int        = 0x02051440

    HEARTBEAT_DATA: bytes     = b"REVLIB\x00\x00"

    SPARKMAX_PREFIX: int      = 0x02050000
    SPARKMAX_MASK: int        = 0xFFFF0000

    # ------------------------------------------------------------------
    # Construction / lifecycle
    # ------------------------------------------------------------------

    def __init__(self, channel: str = "can0", logger=None) -> None:
        self._channel = channel
        self._logger = logger
        self._bus: Optional[can.BusABC] = None
        self._lock = threading.Lock()

    def open(self) -> bool:
        """Open the CAN bus.

        Returns
        -------
        bool
            ``True`` if the bus was opened successfully.
        """
        try:
            self._bus = can.interface.Bus(
                channel=self._channel,
                bustype="socketcan",
            )
            if self._logger:
                self._logger.info(
                    f"CAN bus opened on {self._channel}"
                )
            return True
        except (can.CanError, OSError) as exc:
            if self._logger:
                self._logger.error(
                    f"Failed to open CAN bus on {self._channel}: {exc}"
                )
            self._bus = None
            return False

    def close(self) -> None:
        """Shut down the CAN bus safely."""
        if self._bus is not None:
            try:
                self._bus.shutdown()
                if self._logger:
                    self._logger.info("CAN bus shut down")
            except (can.CanError, OSError) as exc:
                if self._logger:
                    self._logger.warning(
                        f"Error during CAN bus shutdown: {exc}"
                    )
            finally:
                self._bus = None

    def is_open(self) -> bool:
        """Return ``True`` if the CAN bus is currently open."""
        return self._bus is not None

    # ------------------------------------------------------------------
    # Low-level helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _arb(base_id: int, device_id: int) -> int:
        """Build a 29-bit extended CAN arbitration ID.

        Parameters
        ----------
        base_id:
            Base API arbitration ID.
        device_id:
            6-bit SPARK MAX device ID (1–63).

        Returns
        -------
        int
            Combined arbitration ID.
        """
        return base_id | (device_id & 0x3F)

    def _send(self, arb_id: int, data: bytes) -> bool:
        """Send a single CAN frame with thread-safe bus access.

        Parameters
        ----------
        arb_id:
            29-bit extended CAN arbitration ID.
        data:
            Payload bytes (0–8 bytes).

        Returns
        -------
        bool
            ``True`` if the frame was sent successfully.
        """
        if self._bus is None:
            if self._logger:
                self._logger.error("CAN send failed: bus not open")
            return False

        msg = can.Message(
            arbitration_id=arb_id,
            is_extended_id=True,
            data=data,
        )
        try:
            with self._lock:
                self._bus.send(msg)
            return True
        except can.CanError as exc:
            if self._logger:
                self._logger.error(
                    f"CAN send failed (ID=0x{arb_id:08X}): {exc}"
                )
            return False

    # ------------------------------------------------------------------
    # SPARK MAX command methods
    # ------------------------------------------------------------------

    def send_heartbeat(self, device_id: int) -> bool:
        """Send a heartbeat enable frame to *device_id*.

        Parameters
        ----------
        device_id:
            SPARK MAX device ID.

        Returns
        -------
        bool
            ``True`` if sent successfully.
        """
        arb = self._arb(self.BASE_HEARTBEAT, device_id)
        return self._send(arb, self.HEARTBEAT_DATA)

    def send_duty_cycle(self, device_id: int, duty: float) -> bool:
        """Send a duty-cycle setpoint to *device_id*.

        The payload is a little-endian float32 followed by four zero bytes
        (8 bytes total), matching the REV SPARK MAX CAN protocol.

        Parameters
        ----------
        device_id:
            SPARK MAX device ID.
        duty:
            Duty cycle (-1.0 to 1.0).

        Returns
        -------
        bool
            ``True`` if sent successfully.
        """
        data = struct.pack("<f", float(duty)) + b"\x00\x00\x00\x00"
        arb = self._arb(self.BASE_SET_DUTY, device_id)
        return self._send(arb, data)

    def send_clear_faults(self, device_id: int) -> bool:
        """Send a clear-faults command to *device_id*.

        Parameters
        ----------
        device_id:
            SPARK MAX device ID.

        Returns
        -------
        bool
            ``True`` if sent successfully.
        """
        arb = self._arb(self.BASE_CLEAR_FAULTS, device_id)
        return self._send(arb, b"")

    def send_set_status_period(
        self, device_id: int, status_num: int, period_ms: int
    ) -> bool:
        """Configure a status frame reporting period.

        Parameters
        ----------
        device_id:
            SPARK MAX device ID.
        status_num:
            Status frame number (0 or 1).
        period_ms:
            Reporting period in milliseconds.

        Returns
        -------
        bool
            ``True`` if sent successfully.
        """
        if status_num == 0:
            base = self.BASE_SET_STATUS0_PERIOD
        elif status_num == 1:
            base = self.BASE_SET_STATUS1_PERIOD
        else:
            if self._logger:
                self._logger.warning(
                    f"Unknown status frame number: {status_num}"
                )
            return False

        data = struct.pack("<H", int(period_ms)) + b"\x00\x00\x00\x00\x00\x00"
        arb = self._arb(base, device_id)
        return self._send(arb, data)

    # ------------------------------------------------------------------
    # CAN receive
    # ------------------------------------------------------------------

    def read_message(self, timeout: float = 0.0) -> Optional[can.Message]:
        """Read a single CAN message (non-blocking by default).

        Parameters
        ----------
        timeout:
            Receive timeout in seconds.  ``0.0`` for non-blocking.

        Returns
        -------
        can.Message or None
            The received message, or ``None`` if nothing available.
        """
        if self._bus is None:
            return None
        try:
            return self._bus.recv(timeout=timeout)
        except can.CanError:
            return None

    # ------------------------------------------------------------------
    # Frame parsing helpers
    # ------------------------------------------------------------------

    @staticmethod
    def parse_motor_id(arb_id: int) -> int:
        """Extract the 6-bit device ID from a CAN arbitration ID.

        Parameters
        ----------
        arb_id:
            29-bit CAN arbitration ID.

        Returns
        -------
        int
            Device ID (0–63).
        """
        return arb_id & 0x3F

    @staticmethod
    def parse_api_id(arb_id: int) -> int:
        """Extract the API base ID (upper bits) from a CAN arbitration ID.

        Parameters
        ----------
        arb_id:
            29-bit CAN arbitration ID.

        Returns
        -------
        int
            API base with device ID bits masked out.
        """
        return arb_id & 0xFFFFFFC0

    @staticmethod
    def is_sparkmax_frame(arb_id: int) -> bool:
        """Check whether a CAN frame originates from a SPARK MAX controller.

        Parameters
        ----------
        arb_id:
            29-bit CAN arbitration ID.

        Returns
        -------
        bool
            ``True`` if the frame matches the SPARK MAX prefix.
        """
        return (arb_id & CANInterface.SPARKMAX_MASK) == CANInterface.SPARKMAX_PREFIX

    @staticmethod
    def decode_status0(data: bytes) -> Tuple[float, int, int]:
        """Decode a Status 0 frame payload.

        Status 0 layout:
        - bytes 0-1: applied output (int16 LE, scaled by 32767.0)
        - bytes 2-3: active faults (uint16 LE bitfield)
        - bytes 4-5: sticky faults (uint16 LE bitfield)

        Parameters
        ----------
        data:
            Raw CAN payload (at least 6 bytes).

        Returns
        -------
        tuple[float, int, int]
            ``(applied_output, faults, sticky_faults)``
        """
        if len(data) < 6:
            return 0.0, 0, 0
        applied_raw = struct.unpack_from("<h", data, 0)[0]
        applied_output = applied_raw / 32767.0
        faults = struct.unpack_from("<H", data, 2)[0]
        sticky_faults = struct.unpack_from("<H", data, 4)[0]
        return applied_output, faults, sticky_faults

    @staticmethod
    def decode_status1(data: bytes) -> Tuple[float, float, float, float]:
        """Decode a Status 1 frame payload.

        Status 1 layout:
        - bytes 0-3: velocity (float32 LE, RPM)
        - byte 4:    temperature (uint8, °C)
        - bytes 5-6: voltage (uint16 LE, /256.0 → volts)
        - byte 7:    current (uint8, ×0.5 → amps)

        Parameters
        ----------
        data:
            Raw CAN payload (at least 8 bytes).

        Returns
        -------
        tuple[float, float, float, float]
            ``(velocity, temperature, voltage, current)``
        """
        if len(data) < 8:
            return 0.0, 0.0, 0.0, 0.0
        velocity = struct.unpack_from("<f", data, 0)[0]
        temperature = float(data[4])
        voltage_raw = struct.unpack_from("<H", data, 5)[0]
        voltage = voltage_raw / 256.0
        current = float(data[7]) * 0.5
        return velocity, temperature, voltage, current
