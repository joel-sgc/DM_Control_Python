"""
Pluggable transports for MotorControl.

MotorControl only ever needs two operations: send a CAN frame (arbitration
ID + up to 8 data bytes), and poll for any frames that have arrived since
the last check. Everything else in DM_CAN.py (Motor/MotorControl API,
control modes, register logic) is transport-agnostic -- this is the only
file that needs to change to switch adapters.

Two transports are provided:
  - SocketCANTransport: talks directly to a native Linux SocketCAN
    interface (e.g. can0 from a Microchip CAN BUS Analyzer / mcba_usb).
    This is what we actually have.
  - SerialDongleTransport: replicates the original upstream DM_CAN.py's
    wire protocol for Damiao's own official USB-CAN serial dongle (30-byte
    outgoing frames, 0xAA/0x55-delimited 16-byte incoming packets). Use
    this if/when a real Damiao USB-CAN adapter (or anything else that
    speaks this same serial protocol) replaces the Microchip analyzer.

Switching adapters later is just constructing a different Transport and
handing it to MotorControl -- nothing else in the SDK or anything built on
top of it needs to change.
"""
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
