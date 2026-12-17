#!/usr/bin/env -S uv run
"""
Read-only sanity check of the SocketCAN-patched DM_CAN.py against our actual
daisy-chained pair (motor 0x01, motor 0x02, both DM10010L). No enable, no
motion -- just register reads via the SDK's own API.
"""
from DM_CAN import Motor, MotorControl, DM_Motor_Type, DM_variable
from transport import SocketCANTransport

transport = SocketCANTransport(channel="can0")
try:
    mc = MotorControl(transport)

    motor1 = Motor(DM_Motor_Type.DM10010L, 0x01, 0x00)
    motor2 = Motor(DM_Motor_Type.DM10010L, 0x02, 0x00)
    mc.addMotor(motor1)
    mc.addMotor(motor2)

    for label, m in (("motor 0x01", motor1), ("motor 0x02", motor2)):
        print(f"--- {label} ---")
        print("  PMAX:", mc.read_motor_param(m, DM_variable.PMAX))
        print("  VMAX:", mc.read_motor_param(m, DM_variable.VMAX))
        print("  TMAX:", mc.read_motor_param(m, DM_variable.TMAX))
        print("  p_m (position):", mc.read_motor_param(m, DM_variable.p_m))
finally:
    transport.close()
