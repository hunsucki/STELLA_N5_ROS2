#!/usr/bin/env python3
"""
Minimal Modbus RTU implementation over pyserial.

Supports FC03 (Read Holding Registers) and FC06 (Write Single Register).
"""

import struct
import time

import serial


def _crc16(data: bytes) -> int:
    """Calculate Modbus CRC16."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def _build_frame(slave_id: int, function_code: int, payload: bytes) -> bytes:
    body = bytes([slave_id, function_code]) + payload
    crc = _crc16(body)
    return body + struct.pack('<H', crc)


def _check_crc(frame: bytes) -> bool:
    if len(frame) < 4:
        return False
    crc_received = struct.unpack('<H', frame[-2:])[0]
    crc_calc = _crc16(frame[:-2])
    return crc_received == crc_calc


class ModbusRTU:
    """
    Simple Modbus RTU master.

    Parameters
    ----------
    port      : serial port path, e.g. '/dev/ttyUSB0'
    baudrate  : baud rate (XY-SK120 default is 9600)
    slave_id  : Modbus slave address (default 1)
    timeout   : serial read timeout in seconds

    """

    # Class-level defaults so instances built without __init__ (tests) still work.
    _inter_frame_delay = 0.02
    _retries = 2
    _last_io = 0.0

    def __init__(self, port: str, baudrate: int = 9600,
                 slave_id: int = 1, timeout: float = 0.25,
                 inter_frame_delay: float = 0.02, retries: int = 2):
        self.slave_id = slave_id
        self._inter_frame_delay = inter_frame_delay
        self._retries = retries
        self._last_io = 0.0
        self._ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
            write_timeout=timeout,
            exclusive=True,
        )
        # Let the line settle
        time.sleep(0.1)

    def _transact(self, frame: bytes, expected: int, validate):
        """
        Send *frame*, read *expected* bytes and return validate(response).

        Enforces a quiet gap between transactions (cheap Modbus modules such as
        the XY-SK120 drop requests sent right after their previous reply) and
        retries a failed exchange.  Only idempotent requests (FC03 reads, FC06
        writes of the same value) go through here, so a retry is safe.
        """
        for attempt in range(self._retries + 1):
            wait = self._inter_frame_delay - (time.monotonic() - self._last_io)
            if attempt:
                wait = max(wait, self._inter_frame_delay)
            if wait > 0:
                time.sleep(wait)
            try:
                # Drop late bytes of an earlier timed-out reply.
                self._ser.reset_input_buffer()
                self._ser.write(frame)
                self._ser.flush()
                response = self._ser.read(expected)
            finally:
                self._last_io = time.monotonic()
            result = validate(response)
            if result is not None:
                return result
        return None

    def close(self):
        if self._ser and self._ser.is_open:
            self._ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    # ------------------------------------------------------------------
    # FC03: Read Holding Registers
    # ------------------------------------------------------------------
    def read_register(self, address: int) -> int | None:
        """Read a single holding register. Returns raw uint16 or None on error."""
        result = self.read_registers(address, 1)
        if result is not None:
            return result[0]
        return None

    def read_registers(self, start_address: int, count: int) -> list[int] | None:
        """
        Read *count* holding registers starting at *start_address*.

        Returns list of uint16 values or None on error.
        """
        payload = struct.pack('>HH', start_address, count)
        frame = _build_frame(self.slave_id, 0x03, payload)
        # Expected response: addr(1) + FC(1) + byte_count(1) + data(count*2) + CRC(2)
        expected = 3 + count * 2 + 2

        def validate(response):
            if len(response) != expected:
                return None
            if not _check_crc(response):
                return None
            if (response[0] != self.slave_id or response[1] != 0x03
                    or response[2] != count * 2):
                return None
            return [(response[3 + i * 2] << 8) | response[4 + i * 2]
                    for i in range(count)]

        return self._transact(frame, expected, validate)

    # ------------------------------------------------------------------
    # FC06: Write Single Register
    # ------------------------------------------------------------------
    def write_register(self, address: int, value: int) -> bool:
        """Write a single holding register. Returns True on success."""
        payload = struct.pack('>HH', address, value)
        frame = _build_frame(self.slave_id, 0x06, payload)

        # Response is an echo of the request (8 bytes)
        def validate(response):
            if len(response) != 8 or not _check_crc(response):
                return None
            return True if response == frame else None

        return bool(self._transact(frame, 8, validate))
