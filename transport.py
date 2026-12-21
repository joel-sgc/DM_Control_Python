"""
Pluggable transports for MotorControl.

MotorControl only ever needs two operations: send a CAN frame (arbitration
ID + up to 8 data bytes), and poll for any frames that have arrived since
the last check. Everything else in DM_CAN.py (Motor/MotorControl API,
control modes, register logic) is transport-agnostic -- this is the only
file that needs to change to switch adapters.

Three transports are provided:
  - SocketCANTransport: talks directly to a native Linux SocketCAN
    interface (e.g. can0 from a Microchip CAN BUS Analyzer / mcba_usb).
  - SerialDongleTransport: replicates the original upstream DM_CAN.py's
    wire protocol for Damiao's own official USB-CAN serial dongle (30-byte
    outgoing frames, 0xAA/0x55-delimited 16-byte incoming packets). Use
    this if/when a real Damiao USB-CAN adapter (or anything else that
    speaks this same serial protocol) is plugged in.
  - SlcanTransport: speaks the ASCII SLCAN/LAWICEL protocol directly over
    a serial port, for adapters like the CANable/CANable2 running slcan
    firmware (shows up as /dev/ttyACM0, not a SocketCAN netdev). Talks to
    the adapter's own serial port directly -- no slcand bridge, kernel
    "slcan" line discipline module, or root privileges required.

Switching adapters later is just constructing a different Transport and
handing it to MotorControl -- nothing else in the SDK or anything built on
top of it needs to change.
"""
import time

import numpy as np


class Transport:
    """Minimal interface MotorControl depends on."""

    def send_frame(self, arbitration_id: int, data: bytes) -> None:
        raise NotImplementedError

    def poll_frames(self):
        """Return a list of (arbitration_id, data, cmd) for frames received
        since the last call. Must not block. `cmd` is the dongle-protocol
        packet-type byte (0x11 = data) on a serial transport; SocketCAN has
        no equivalent concept and always reports 0x11, since every real CAN
        frame is just data."""
        raise NotImplementedError


class SocketCANTransport(Transport):
    """Talks directly to a SocketCAN interface via python-can."""

    def __init__(self, channel="can0", bus=None):
        """
        :param channel: SocketCAN interface name, used if bus is None.
        :param bus: an already-open python-can BusABC; if given, channel
            is ignored and this transport does not own/close it.
        """
        import can
        self._can = can
        self._owns_bus = bus is None
        self.bus = bus if bus is not None else can.interface.Bus(channel=channel, interface="socketcan")

    def send_frame(self, arbitration_id, data):
        msg = self._can.Message(arbitration_id=int(arbitration_id), data=bytes(data), is_extended_id=False)
        self.bus.send(msg)

    def poll_frames(self):
        frames = []
        while True:
            msg = self.bus.recv(timeout=0)
            if msg is None:
                break
            frames.append((msg.arbitration_id, bytes(msg.data), 0x11))
        return frames

    def close(self):
        if self._owns_bus:
            self.bus.shutdown()


class SerialDongleTransport(Transport):
    """
    Replicates the original (upstream) Damiao USB-CAN serial dongle
    protocol -- unchanged from what DM_CAN.py did before the SocketCAN
    patch. Use this with a real Damiao USB-CAN adapter.
    """

    _send_template = np.array(
        [0x55, 0xAA, 0x1e, 0x03, 0x01, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x00, 0, 0, 0, 0, 0x00, 0x08, 0x00,
         0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0x00], np.uint8)

    def __init__(self, port=None, baudrate=921600, serial_device=None):
        """
        :param port: serial port path (e.g. "/dev/ttyUSB0" or "COM8"),
            used if serial_device is None.
        :param baudrate: baud rate, used if serial_device is None.
        :param serial_device: an already-open pyserial Serial instance; if
            given, port/baudrate are ignored and this transport does not
            own/close it.
        """
        self._owns_serial = serial_device is None
        if serial_device is None:
            import serial
            serial_device = serial.Serial(port, baudrate, timeout=0.5)
        if serial_device.is_open:
            serial_device.close()
        serial_device.open()
        self.serial_ = serial_device
        self._buf = bytes()

    def send_frame(self, arbitration_id, data):
        frame = self._send_template.copy()
        frame[13] = arbitration_id & 0xFF
        frame[14] = (arbitration_id >> 8) & 0xFF
        frame[21:29] = list(data)
        self.serial_.write(bytes(frame.T))

    def poll_frames(self):
        self._buf = b"".join([self._buf, self.serial_.read_all()])
        frames = []
        header, tail, frame_length = 0xAA, 0x55, 16
        i = 0
        remainder_pos = 0
        while i <= len(self._buf) - frame_length:
            if self._buf[i] == header and self._buf[i + frame_length - 1] == tail:
                packet = self._buf[i:i + frame_length]
                cmd = packet[1]
                data = packet[7:15]
                can_id = packet[3] | (packet[4] << 8) | (packet[5] << 16) | (packet[6] << 24)
                frames.append((can_id, data, cmd))
                i += frame_length
                remainder_pos = i
            else:
                i += 1
        self._buf = self._buf[remainder_pos:]
        return frames

    def close(self):
        if self._owns_serial:
            self.serial_.close()


class SlcanTransport(Transport):
    """
    Talks to an adapter running SLCAN (LAWICEL) firmware -- e.g. a
    CANable/CANable2 -- directly over its USB-CDC serial port. Unlike
    SocketCANTransport this needs no slcand bridge, "slcan" kernel line
    discipline, or root privileges: it's plain ASCII commands over a
    regular serial port.

    Standard (11-bit) data frames only, since Damiao motor IDs fit in 11
    bits (0x001-0x7FE).
    """

    _BITRATE_CODES = {
        10_000: "S0", 20_000: "S1", 50_000: "S2", 100_000: "S3",
        125_000: "S4", 250_000: "S5", 500_000: "S6", 800_000: "S7",
        1_000_000: "S8",
    }

    def __init__(self, port=None, bitrate=1_000_000, serial_device=None):
        """
        :param port: serial port path (e.g. "/dev/ttyACM0"), used if
            serial_device is None.
        :param bitrate: CAN bus bitrate in bit/s; must be one of the
            standard SLCAN rates (default 1,000,000, the common Damiao
            motor default).
        :param serial_device: an already-open pyserial Serial instance; if
            given, port is ignored and this transport does not own/close
            it.
        """
        if bitrate not in self._BITRATE_CODES:
            raise ValueError(f"Unsupported SLCAN bitrate: {bitrate!r}")
        self._owns_serial = serial_device is None
        if serial_device is None:
            import serial
            # Baud rate is meaningless over USB-CDC, but pyserial wants one.
            serial_device = serial.Serial(port, 115200, timeout=0)
        self.serial_ = serial_device
        self._buf = bytes()

        # Make sure we start from a known state: closed channel, bitrate
        # set, then reopened -- in case the adapter was left configured
        # from a previous run.
        self._write_cmd("C")
        time.sleep(0.05)
        self.serial_.reset_input_buffer()
        self._write_cmd(self._BITRATE_CODES[bitrate])
        self._write_cmd("O")

    def _write_cmd(self, cmd):
        self.serial_.write(cmd.encode("ascii") + b"\r")

    def send_frame(self, arbitration_id, data):
        line = f"t{arbitration_id:03x}{len(data):x}{bytes(data).hex()}"
        self.serial_.write(line.encode("ascii") + b"\r")

    def poll_frames(self):
        self._buf += self.serial_.read_all()
        frames = []
        while b"\r" in self._buf:
            line, self._buf = self._buf.split(b"\r", 1)
            if len(line) < 5 or line[0:1] not in (b"t", b"T"):
                continue  # command acks, bus-status replies, BEL errors, etc.
            try:
                extended = line[0:1] == b"T"
                id_len = 8 if extended else 3
                text = line.decode("ascii")
                can_id = int(text[1:1 + id_len], 16)
                dlc = int(text[1 + id_len], 16)
                data = bytes.fromhex(text[2 + id_len:2 + id_len + dlc * 2])
            except (ValueError, IndexError):
                continue
            frames.append((can_id, data, 0x11))
        return frames

    def close(self):
        try:
            self._write_cmd("C")
        except Exception:
            pass
        if self._owns_serial:
            self.serial_.close()
