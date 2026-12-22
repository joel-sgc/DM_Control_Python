"""
WASD jog for two Damiao motors (CAN IDs 1 and 2) over a CANable2/slcan
adapter, using velocity control mode.

Controls (jog mode):
  W / S  -> motor 1 forward / reverse
  A / D  -> motor 2 reverse / forward
  space  -> stop both motors
  q      -> quit (disables both motors)

Calibration mode (--calibrate) walks through motor 1 min, motor 1 max,
motor 2 min, motor 2 max in turn: both motors are disabled (free to move by
hand) for the duration, so you physically move the joint to each limit and
press 'c' to capture it. Captured limits are saved to jog_limits.json next
to this script, and normal jog mode loads them and refuses to command
velocity that would drive a motor further past a captured limit.

Run: python jog_wasd.py [--port /dev/ttyACM0] [--type DMJ10010L-2EC] [--vel 3.0]
Calibrate: python jog_wasd.py --calibrate
"""
import argparse
import json
import os
import select
import sys
import termios
import time
import tty

from DM_CAN import Control_Type, DM_Motor_Type, Motor, MotorControl
from transport import SlcanTransport

KEY_HOLD_TIMEOUT = 0.15  # seconds since the last matching keypress before velocity decays to 0
LIMITS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "jog_limits.json")

# DMJ10010L-2EC is the SDK's DM10010L entry (see test_socketcan_readonly.py).
DEFAULT_MOTOR_TYPE = "DM10010L"


def read_key(timeout):
    if select.select([sys.stdin], [], [], timeout)[0]:
        return sys.stdin.read(1)
    return None


def load_limits():
    if os.path.exists(LIMITS_FILE):
        with open(LIMITS_FILE) as f:
            return json.load(f)
    return {}


def save_limits(limits):
    with open(LIMITS_FILE, "w") as f:
        json.dump(limits, f, indent=2)


def clamp_vel(vel, pos, limits_for_motor):
    if limits_for_motor is None:
        return vel
    lo, hi = limits_for_motor["min"], limits_for_motor["max"]
    if vel > 0 and pos >= hi:
        return 0.0
    if vel < 0 and pos <= lo:
        return 0.0
    return vel


def calibrate(mc, motor1, motor2, limits):
    """Interactive per-motor min/max capture by hand: both motors are
    disabled so the joint moves freely. Press 'c' to capture the position
    for the step in progress, 'q' to abort without saving."""
    mc.disable(motor1)
    mc.disable(motor2)

    steps = [
        ("m1_min", motor1, "Move motor 1 by hand to its MIN limit"),
        ("m1_max", motor1, "Move motor 1 by hand to its MAX limit"),
        ("m2_min", motor2, "Move motor 2 by hand to its MIN limit"),
        ("m2_max", motor2, "Move motor 2 by hand to its MAX limit"),
    ]
    captured = {}
    for key_name, motor, prompt in steps:
        print(f"{prompt}, then press 'c' to capture (q to abort calibration)")
        last_print = 0.0
        while True:
            key = read_key(0.1)
            if key:
                key = key.lower()
                if key == "q":
                    print("Calibration aborted, nothing saved.")
                    return False
                if key == "c":
                    mc.refresh_motor_status(motor)
                    pos = motor.getPosition()
                    captured[key_name] = pos
                    print(f"  captured {prompt.split(' to ')[0]} = {pos:.3f} rad")
                    break
            now = time.time()
            if now - last_print > 0.2:
                mc.refresh_motor_status(motor)
                print(f"  current position: {motor.getPosition():.3f} rad   ", end="\r", flush=True)
                last_print = now

    limits["1"] = {"min": min(captured["m1_min"], captured["m1_max"]),
                    "max": max(captured["m1_min"], captured["m1_max"])}
    limits["2"] = {"min": min(captured["m2_min"], captured["m2_max"]),
                    "max": max(captured["m2_min"], captured["m2_max"])}
    save_limits(limits)
    print(f"Saved limits to {LIMITS_FILE}: {limits}")
    return True


def jog(mc, motor1, motor2, vel, limits):
    print("WASD jog: W/S = motor 1 fwd/rev, A/D = motor 2 rev/fwd, space = stop, q = quit")
    if "1" in limits or "2" in limits:
        print(f"Respecting calibrated limits: {limits}")
    else:
        print("No calibration on file -- run with --calibrate first to set soft limits.")

    mc.refresh_motor_status(motor1)
    mc.refresh_motor_status(motor2)

    last_w = last_s = last_a = last_d = 0.0
    while True:
        key = read_key(0.02)
        now = time.time()
        if key:
            key = key.lower()
            if key == "q":
                break
            elif key == "w":
                last_w = now
            elif key == "s":
                last_s = now
            elif key == "a":
                last_a = now
            elif key == "d":
                last_d = now
            elif key == " ":
                last_w = last_s = last_a = last_d = 0.0

        v1 = vel if now - last_w < KEY_HOLD_TIMEOUT else (-vel if now - last_s < KEY_HOLD_TIMEOUT else 0.0)
        v2 = vel if now - last_d < KEY_HOLD_TIMEOUT else (-vel if now - last_a < KEY_HOLD_TIMEOUT else 0.0)

        v1 = clamp_vel(v1, motor1.getPosition(), limits.get("1"))
        v2 = clamp_vel(v2, motor2.getPosition(), limits.get("2"))

        mc.control_Vel(motor1, v1)
        mc.control_Vel(motor2, v2)


def main():
    parser = argparse.ArgumentParser(description="WASD jog for Damiao motors ID 1 and 2")
    parser.add_argument("--port", default="/dev/ttyACM1", help="SLCAN serial port")
    parser.add_argument("--type", default=DEFAULT_MOTOR_TYPE, choices=[t.name for t in DM_Motor_Type],
                         help="Motor type for both motors")
    parser.add_argument("--vel", type=float, default=3.0, help="Jog velocity, rad/s")
    parser.add_argument("--calibrate", action="store_true",
                         help="Run interactive min/max calibration instead of jogging")
    args = parser.parse_args()

    motor_type = DM_Motor_Type[args.type]
    motor1 = Motor(motor_type, 1, 0)
    motor2 = Motor(motor_type, 2, 0)

    transport = SlcanTransport(port=args.port)
    mc = MotorControl(transport)
    mc.addMotor(motor1)
    mc.addMotor(motor2)

    mc.switchControlMode(motor1, Control_Type.VEL)
    mc.switchControlMode(motor2, Control_Type.VEL)

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        if args.calibrate:
            calibrate(mc, motor1, motor2, load_limits())
        else:
            mc.enable(motor1)
            mc.enable(motor2)
            jog(mc, motor1, motor2, args.vel, load_limits())
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        mc.control_Vel(motor1, 0.0)
        mc.control_Vel(motor2, 0.0)
        mc.disable(motor1)
        mc.disable(motor2)
        transport.close()
        print("\nDisconnected, motors disabled.")


if __name__ == "__main__":
    main()
