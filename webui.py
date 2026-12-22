"""
Viser web UI for calibrating and jogging two Damiao motors (CAN IDs 1 and 2)
over a CANable2/slcan adapter, using position control.

Per motor:
  - "Stall torque" checkbox toggles enable()/disable(). Disable it to move
    the joint by hand, then use the Capture buttons to record the current
    position as a min/max limit.
  - Min/Max limit fields (degrees) are the soft limits jog respects; they
    load from and save to the same jog_limits.json used by jog_wasd.py.
  - Jog +/- buttons move the motor by the shared step-size slider, clamped
    to the calibrated limits -- they will not command a position past a
    captured limit. Disabled while stall torque is off.

A schematic in the 3D scene shows the arm: motor 1 is a fixed point at the
origin, motor 2 sits at the end of a rigid link (arm-length, center to
center) that rotates with motor 1's angle, and a short indicator segment at
motor 2 shows its own angle (no second link length is known, so this is
illustrative, not to scale).

Run: python webui.py [--port /dev/ttyACM1] [--type DM10010L] [--web-port 8080]
"""
import argparse
import json
import math
import os
import threading
import time

import numpy as np
import viser

from DM_CAN import Control_Type, DM_Motor_Type, Motor, MotorControl
from transport import SlcanTransport

LIMITS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "jog_limits.json")
DEFAULT_MOTOR_TYPE = "DM10010L"  # DMJ10010L-2EC
JOG_VEL = 3.0  # rad/s commanded while moving to a jog target
POLL_HZ = 5.0
DEFAULT_ARM_LENGTH_MM = 165.0  # motor 1 to motor 2, center to center
DEFAULT_TIP_INDICATOR_MM = 50.0  # unscaled indicator of motor 2's own angle


def load_limits():
    try:
        with open(LIMITS_FILE) as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return {}


def save_limits(limits):
    with open(LIMITS_FILE, "w") as f:
        json.dump(limits, f, indent=2)


class ArmVisualizer:
    """Point/line schematic of the arm in the viser scene: a fixed point at
    motor 1's axis, a line out to motor 2 (rotating with motor 1's angle),
    and a short indicator segment at motor 2 showing its own angle."""

    def __init__(self, scene, arm_length_m, tip_length_m):
        self.arm_length_m = arm_length_m
        self.tip_length_m = tip_length_m
        self.points = scene.add_point_cloud(
            "/arm/points",
            points=np.zeros((3, 3), dtype=np.float32),
            colors=np.array([[160, 160, 160], [255, 150, 0], [0, 200, 255]], dtype=np.uint8),
            point_size=0.012,
        )
        self.lines = scene.add_line_segments(
            "/arm/lines",
            points=np.zeros((2, 2, 3), dtype=np.float32),
            colors=np.array([[[220, 220, 220]] * 2, [[0, 200, 255]] * 2], dtype=np.uint8),
            thickness=0.006,
        )
        self.update(0.0, 0.0)

    def update(self, q1, q2):
        origin = np.zeros(3, dtype=np.float32)
        motor2 = np.array(
            [self.arm_length_m * math.cos(q1), self.arm_length_m * math.sin(q1), 0.0], dtype=np.float32
        )
        tip_angle = q1 + q2
        tip = motor2 + np.array(
            [self.tip_length_m * math.cos(tip_angle), self.tip_length_m * math.sin(tip_angle), 0.0],
            dtype=np.float32,
        )
        self.points.points = np.stack([origin, motor2, tip])
        self.lines.points = np.array([[origin, motor2], [motor2, tip]], dtype=np.float32)


class MotorPanel:
    def __init__(self, gui, mc, lock, motor, limits, motor_id, step_slider):
        self.mc = mc
        self.lock = lock
        self.motor = motor
        self.limits = limits
        self.key = str(motor_id)
        self.step_slider = step_slider
        self.enabled = False

        saved = limits.get(self.key)
        min_deg = math.degrees(saved["min"]) if saved else -180.0
        max_deg = math.degrees(saved["max"]) if saved else 180.0

        with gui.add_folder(f"Motor {motor_id}"):
            self.pos_text = gui.add_text("Position (deg)", "---", disabled=True)
            self.stall = gui.add_checkbox("Stall torque (enabled)", False)
            self.min_field = gui.add_number("Min limit (deg)", min_deg, step=0.5)
            self.max_field = gui.add_number("Max limit (deg)", max_deg, step=0.5)
            self.cap_min_btn = gui.add_button("Capture MIN at current position")
            self.cap_max_btn = gui.add_button("Capture MAX at current position")
            gui.add_divider()
            self.jog_minus_btn = gui.add_button("- Jog")
            self.jog_plus_btn = gui.add_button("+ Jog")

        self.stall.on_update(self._on_stall_toggle)
        self.min_field.on_update(lambda _: self._save_limit_fields())
        self.max_field.on_update(lambda _: self._save_limit_fields())
        self.cap_min_btn.on_click(lambda _: self._capture(self.min_field))
        self.cap_max_btn.on_click(lambda _: self._capture(self.max_field))
        self.jog_minus_btn.on_click(lambda _: self._jog(-self.step_slider.value))
        self.jog_plus_btn.on_click(lambda _: self._jog(self.step_slider.value))

        self._set_jog_enabled(False)
        self._save_limit_fields()  # normalize jog_limits.json on startup

    def _set_jog_enabled(self, enabled):
        self.jog_minus_btn.disabled = not enabled
        self.jog_plus_btn.disabled = not enabled

    def _on_stall_toggle(self, _):
        with self.lock:
            if self.stall.value:
                self.mc.enable(self.motor)
            else:
                self.mc.disable(self.motor)
        self.enabled = self.stall.value
        self._set_jog_enabled(self.enabled)

    def _save_limit_fields(self):
        self.limits[self.key] = {
            "min": math.radians(self.min_field.value),
            "max": math.radians(self.max_field.value),
        }
        save_limits(self.limits)

    def _capture(self, field):
        with self.lock:
            self.mc.refresh_motor_status(self.motor)
            pos_deg = math.degrees(self.motor.getPosition())
        field.value = pos_deg  # fires on_update -> _save_limit_fields

    def _jog(self, step_deg):
        if not self.enabled:
            return
        with self.lock:
            self.mc.refresh_motor_status(self.motor)
            target = self.motor.getPosition() + math.radians(step_deg)
            lim = self.limits.get(self.key)
            if lim is not None:
                target = min(max(target, lim["min"]), lim["max"])
            self.mc.control_Pos_Vel(self.motor, target, JOG_VEL)

    def refresh_position(self):
        with self.lock:
            self.mc.refresh_motor_status(self.motor)
            pos_deg = math.degrees(self.motor.getPosition())
        self.pos_text.value = f"{pos_deg:.2f}"


def poll_loop(panel1, panel2, arm_vis, stop_event):
    while not stop_event.is_set():
        panel1.refresh_position()
        panel2.refresh_position()
        arm_vis.update(panel1.motor.getPosition(), panel2.motor.getPosition())
        time.sleep(1.0 / POLL_HZ)


def main():
    parser = argparse.ArgumentParser(description="Viser web UI to calibrate/jog Damiao motors ID 1 and 2")
    parser.add_argument("--port", default="/dev/ttyACM1", help="SLCAN serial port")
    parser.add_argument("--type", default=DEFAULT_MOTOR_TYPE, choices=[t.name for t in DM_Motor_Type],
                         help="Motor type for both motors")
    parser.add_argument("--web-port", type=int, default=8080, help="Port for the viser web server")
    parser.add_argument("--arm-length-mm", type=float, default=DEFAULT_ARM_LENGTH_MM,
                         help="Motor 1 to motor 2 center-to-center distance, for the visualizer")
    parser.add_argument("--tip-indicator-mm", type=float, default=DEFAULT_TIP_INDICATOR_MM,
                         help="Length of the unscaled indicator segment showing motor 2's own angle")
    args = parser.parse_args()

    motor_type = DM_Motor_Type[args.type]
    motor1 = Motor(motor_type, 1, 0)
    motor2 = Motor(motor_type, 2, 0)

    transport = SlcanTransport(port=args.port)
    mc = MotorControl(transport)
    mc.addMotor(motor1)
    mc.addMotor(motor2)
    mc.switchControlMode(motor1, Control_Type.POS_VEL)
    mc.switchControlMode(motor2, Control_Type.POS_VEL)

    lock = threading.Lock()
    limits = load_limits()

    server = viser.ViserServer(port=args.web_port, label="Damiao jog / calibration")
    server.gui.add_markdown("# Damiao motor jog / calibration")
    step_slider = server.gui.add_slider("Step size (deg)", min=0.5, max=45.0, step=0.5, initial_value=5.0)

    panel1 = MotorPanel(server.gui, mc, lock, motor1, limits, 1, step_slider)
    panel2 = MotorPanel(server.gui, mc, lock, motor2, limits, 2, step_slider)
    arm_vis = ArmVisualizer(server.scene, args.arm_length_mm / 1000.0, args.tip_indicator_mm / 1000.0)

    stop_event = threading.Event()
    threading.Thread(target=poll_loop, args=(panel1, panel2, arm_vis, stop_event), daemon=True).start()

    print(f"Viser webui running on http://localhost:{args.web_port}")
    try:
        server.sleep_forever()
    finally:
        stop_event.set()
        mc.disable(motor1)
        mc.disable(motor2)
        transport.close()


if __name__ == "__main__":
    main()
