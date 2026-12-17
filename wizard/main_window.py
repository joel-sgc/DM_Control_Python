"""
Damiao Wizard -- a Dynamixel-Wizard-equivalent desktop GUI for Damiao motors,
built on top of the DM_CAN SDK (patched for a pluggable Transport, see
transport.py). Scan/add motors, view and edit the register table, switch
control modes, enable/disable, live-command a motor, and watch position/
velocity/torque telemetry update in real time.

Only ever talks to the SDK through DM_CAN.py's public API -- it doesn't know
or care whether that SDK is using SocketCANTransport or SerialDongleTransport
underneath, so swapping adapters later needs no changes here.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QHBoxLayout, QVBoxLayout, QFormLayout,
    QLabel, QLineEdit, QPushButton, QListWidget, QListWidgetItem, QTabWidget,
    QTableWidget, QTableWidgetItem, QComboBox, QDoubleSpinBox, QSpinBox,
    QMessageBox, QGroupBox, QCheckBox, QStackedWidget, QInputDialog,
)
import pyqtgraph as pg

from DM_CAN import Motor, MotorControl, DM_Motor_Type, DM_variable, Control_Type
from transport import SocketCANTransport

CONTROL_MODE_NAMES = {
    Control_Type.MIT: "MIT",
    Control_Type.POS_VEL: "Position-Velocity",
    Control_Type.VEL: "Velocity",
    Control_Type.Torque_Pos: "Force-Position Hybrid",
}

TELEMETRY_WINDOW_S = 20.0


class MotorEntry:
    """UI-side bookkeeping for one Motor, alongside the SDK's Motor object."""

    def __init__(self, motor: Motor, type_name: str):
        self.motor = motor
        self.type_name = type_name
        self.engaged = False
        self.last_send = 0.0
        self.target_pos = 0.0
        self.target_vel = 0.0
        self.kp = 5.0
        self.kd = 1.0
        self.t_start = time.monotonic()
        self.hist_t, self.hist_pos, self.hist_vel, self.hist_tau = [], [], [], []

    def record(self):
        t = time.monotonic() - self.t_start
        self.hist_t.append(t)
        self.hist_pos.append(self.motor.getPosition())
        self.hist_vel.append(self.motor.getVelocity())
        self.hist_tau.append(self.motor.getTorque())
        cutoff = t - TELEMETRY_WINDOW_S
        while self.hist_t and self.hist_t[0] < cutoff:
            self.hist_t.pop(0)
            self.hist_pos.pop(0)
            self.hist_vel.pop(0)
            self.hist_tau.pop(0)


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Damiao Wizard")
        self.resize(1100, 700)

        self.transport = None
        self.mc = None
        self.entries = {}  # SlaveID -> MotorEntry
        self.selected_id = None
        self.send_interval = 1.2  # seconds; matches our known-flaky dongle's
                                  # cadence -- lower this once on better hardware

        self._build_ui()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(50)

    # ---------------------------------------------------------- UI building
    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        root.addLayout(self._build_connection_bar())

        body = QHBoxLayout()
        root.addLayout(body, 1)
        body.addLayout(self._build_motor_panel(), 0)

        self.tabs = QTabWidget()
        body.addWidget(self.tabs, 1)
        self.tabs.addTab(self._build_control_tab(), "Control")
        self.tabs.addTab(self._build_registers_tab(), "Registers")
        self.tabs.addTab(self._build_telemetry_tab(), "Telemetry")
        self.tabs.setEnabled(False)

        estop = QPushButton("EMERGENCY STOP -- disable all motors")
        estop.setStyleSheet("background-color: #a00; color: white; font-weight: bold; padding: 8px;")
        estop.clicked.connect(self._emergency_stop)
        root.addWidget(estop)

        self.status = QLabel("Not connected.")
        root.addWidget(self.status)

    def _build_connection_bar(self):
        row = QHBoxLayout()
        row.addWidget(QLabel("CAN channel:"))
        self.channel_edit = QLineEdit("can0")
        self.channel_edit.setFixedWidth(120)
        row.addWidget(self.channel_edit)
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self._toggle_connect)
        row.addWidget(self.connect_btn)
        row.addStretch(1)
        return row

    def _build_motor_panel(self):
        col = QVBoxLayout()
        col.addWidget(QLabel("Motors"))
        self.motor_list = QListWidget()
        self.motor_list.setFixedWidth(220)
        self.motor_list.currentItemChanged.connect(self._on_select_motor)
        col.addWidget(self.motor_list)

        scan_row = QHBoxLayout()
        self.scan_from = QSpinBox(); self.scan_from.setRange(0, 0x7FE); self.scan_from.setValue(1)
        self.scan_to = QSpinBox(); self.scan_to.setRange(0, 0x7FE); self.scan_to.setValue(10)
        scan_row.addWidget(QLabel("Scan ID")); scan_row.addWidget(self.scan_from)
        scan_row.addWidget(QLabel("to")); scan_row.addWidget(self.scan_to)
        col.addLayout(scan_row)
        scan_btn = QPushButton("Scan bus")
        scan_btn.clicked.connect(self._scan)
        col.addWidget(scan_btn)

        add_btn = QPushButton("Add motor by ID...")
        add_btn.clicked.connect(self._add_motor_dialog)
        col.addWidget(add_btn)
        col.addStretch(1)
        return col

    def _build_control_tab(self):
        w = QWidget()
        layout = QVBoxLayout(w)

        status_box = QGroupBox("Status")
        sl = QFormLayout(status_box)
        self.pos_label = QLabel("--")
        self.vel_label = QLabel("--")
        self.tau_label = QLabel("--")
        self.enabled_label = QLabel("--")
        sl.addRow("Position (rad):", self.pos_label)
        sl.addRow("Velocity (rad/s):", self.vel_label)
        sl.addRow("Torque (N*m):", self.tau_label)
        sl.addRow("State:", self.enabled_label)
        layout.addWidget(status_box)

        enable_row = QHBoxLayout()
        self.enable_btn = QPushButton("Enable")
        self.enable_btn.clicked.connect(self._enable_selected)
        self.disable_btn = QPushButton("Disable")
        self.disable_btn.clicked.connect(self._disable_selected)
        enable_row.addWidget(self.enable_btn)
        enable_row.addWidget(self.disable_btn)
        layout.addLayout(enable_row)

        mode_box = QGroupBox("Control mode")
        ml = QHBoxLayout(mode_box)
        self.mode_combo = QComboBox()
        for ct in Control_Type:
            self.mode_combo.addItem(CONTROL_MODE_NAMES[ct], ct)
        ml.addWidget(self.mode_combo)
        switch_btn = QPushButton("Switch")
        switch_btn.clicked.connect(self._switch_mode)
        ml.addWidget(switch_btn)
        layout.addWidget(mode_box)

        self.mode_stack = QStackedWidget()
        layout.addWidget(self.mode_stack)
        self.mode_stack.addWidget(self._build_mit_panel())
        self.mode_stack.addWidget(self._build_posvel_panel())
        self.mode_stack.addWidget(self._build_vel_panel())
        self.mode_combo.currentIndexChanged.connect(self.mode_stack.setCurrentIndex)

        engage_row = QHBoxLayout()
        self.engage_check = QCheckBox("Engaged (resend command periodically)")
        self.engage_check.toggled.connect(self._on_engage_toggled)
        engage_row.addWidget(self.engage_check)
        engage_row.addWidget(QLabel("Interval (s):"))
        self.interval_spin = QDoubleSpinBox()
        self.interval_spin.setRange(0.05, 10.0)
        self.interval_spin.setSingleStep(0.1)
        self.interval_spin.setValue(self.send_interval)
        self.interval_spin.valueChanged.connect(self._on_interval_changed)
        engage_row.addWidget(self.interval_spin)
        layout.addLayout(engage_row)

        layout.addStretch(1)
        return w

    def _build_mit_panel(self):
        w = QWidget()
        f = QFormLayout(w)
        self.mit_target = QDoubleSpinBox(); self.mit_target.setRange(-12.5, 12.5); self.mit_target.setDecimals(4)
        self.mit_kp = QDoubleSpinBox(); self.mit_kp.setRange(0, 500); self.mit_kp.setValue(5.0)
        self.mit_kd = QDoubleSpinBox(); self.mit_kd.setRange(0, 5); self.mit_kd.setValue(1.0); self.mit_kd.setSingleStep(0.1)
        f.addRow("Target position (rad):", self.mit_target)
        f.addRow("Kp (low = soft/compliant):", self.mit_kp)
        f.addRow("Kd (damping):", self.mit_kd)
        hold_btn = QPushButton("Set target = current position")
        hold_btn.clicked.connect(self._mit_hold_here)
        f.addRow(hold_btn)
        return w

    def _build_posvel_panel(self):
        w = QWidget()
        f = QFormLayout(w)
        self.pv_target = QDoubleSpinBox(); self.pv_target.setRange(-12.5, 12.5); self.pv_target.setDecimals(4)
        self.pv_maxvel = QDoubleSpinBox(); self.pv_maxvel.setRange(0, 25); self.pv_maxvel.setValue(1.0)
        f.addRow("Target position (rad):", self.pv_target)
        f.addRow("Max velocity (rad/s):", self.pv_maxvel)
        return w

    def _build_vel_panel(self):
        w = QWidget()
        f = QFormLayout(w)
        self.vel_target = QDoubleSpinBox(); self.vel_target.setRange(-25, 25)
        f.addRow("Target velocity (rad/s):", self.vel_target)
        return w

    def _build_registers_tab(self):
        w = QWidget()
        layout = QVBoxLayout(w)
        top = QHBoxLayout()
        read_all_btn = QPushButton("Read all")
        read_all_btn.clicked.connect(self._read_all_registers)
        save_btn = QPushButton("Save to flash")
        save_btn.clicked.connect(self._save_params)
        top.addWidget(read_all_btn)
        top.addWidget(save_btn)
        top.addStretch(1)
        layout.addLayout(top)

        self.reg_table = QTableWidget()
        self.reg_table.setColumnCount(4)
        self.reg_table.setHorizontalHeaderLabels(["Register", "RID", "Value", ""])
        variables = list(DM_variable)
        self.reg_table.setRowCount(len(variables))
        self.reg_row_for = {}
        for row, var in enumerate(variables):
            self.reg_table.setItem(row, 0, QTableWidgetItem(var.name))
            rid_item = QTableWidgetItem(str(int(var)))
            rid_item.setFlags(rid_item.flags() & ~Qt.ItemIsEditable)
            self.reg_table.setItem(row, 1, rid_item)
            self.reg_table.setItem(row, 2, QTableWidgetItem(""))
            write_btn = QPushButton("Write")
            write_btn.clicked.connect(lambda _, v=var, r=row: self._write_register(v, r))
            self.reg_table.setCellWidget(row, 3, write_btn)
            self.reg_row_for[var] = row
        self.reg_table.resizeColumnsToContents()
        layout.addWidget(self.reg_table)
        return w

    def _build_telemetry_tab(self):
        w = QWidget()
        layout = QVBoxLayout(w)
        self.plot = pg.PlotWidget()
        self.plot.addLegend()
        self.plot.setLabel("bottom", "seconds")
        self.pos_curve = self.plot.plot(pen="y", name="Position (rad)")
        self.vel_curve = self.plot.plot(pen="c", name="Velocity (rad/s)")
        self.tau_curve = self.plot.plot(pen="m", name="Torque (N*m)")
        layout.addWidget(self.plot)
        return w

    # ------------------------------------------------------------ actions
    def _toggle_connect(self):
        if self.mc is None:
            try:
                self.transport = SocketCANTransport(channel=self.channel_edit.text().strip())
                self.mc = MotorControl(self.transport)
            except Exception as e:
                QMessageBox.critical(self, "Connect failed", str(e))
                return
            self.connect_btn.setText("Disconnect")
            self.channel_edit.setEnabled(False)
            self.status.setText(f"Connected on {self.channel_edit.text()}.")
        else:
            for entry in self.entries.values():
                try:
                    self.mc.disable(entry.motor)
                except Exception:
                    pass
            self.transport.close()
            self.transport = None
            self.mc = None
            self.entries.clear()
            self.motor_list.clear()
            self.tabs.setEnabled(False)
            self.connect_btn.setText("Connect")
            self.channel_edit.setEnabled(True)
            self.status.setText("Disconnected.")

    def _scan(self):
        if self.mc is None:
            QMessageBox.warning(self, "Not connected", "Connect to a CAN channel first.")
            return
        found = []
        lo, hi = self.scan_from.value(), self.scan_to.value()
        self.status.setText(f"Scanning IDs {lo}-{hi}...")
        QApplication.processEvents()
        for sid in range(lo, hi + 1):
            probe = Motor(DM_Motor_Type.DM4310, sid, 0)
            self.mc.addMotor(probe)
            val = self.mc.read_motor_param(probe, DM_variable.p_m)
            del self.mc.motors_map[sid]
            if val is not None:
                found.append(sid)
        self.status.setText(f"Scan complete: found {found}" if found else "Scan complete: nothing found.")
        for sid in found:
            if sid not in self.entries:
                self._prompt_add(sid)

    def _add_motor_dialog(self):
        sid, ok = QInputDialog.getInt(self, "Add motor", "CAN ID:", 1, 0, 0x7FE)
        if ok:
            self._prompt_add(sid)

    def _prompt_add(self, sid):
        if sid in self.entries:
            return
        names = [t.name for t in DM_Motor_Type]
        name, ok = QInputDialog.getItem(self, "Motor type", f"Type for ID {sid}:", names,
                                         names.index("DM10010L") if "DM10010L" in names else 0, False)
        if not ok:
            return
        motor_type = DM_Motor_Type[name]
        motor = Motor(motor_type, sid, 0)
        self.mc.addMotor(motor)
        self.entries[sid] = MotorEntry(motor, name)
        item = QListWidgetItem(f"0x{sid:02X}  ({name})")
        item.setData(Qt.UserRole, sid)
        self.motor_list.addItem(item)

    def _on_select_motor(self, current, _previous):
        if current is None:
            self.selected_id = None
            self.tabs.setEnabled(False)
            return
        self.selected_id = current.data(Qt.UserRole)
        self.tabs.setEnabled(True)
        entry = self.entries[self.selected_id]
        self.engage_check.blockSignals(True)
        self.engage_check.setChecked(entry.engaged)
        self.engage_check.blockSignals(False)

    def _require_selection(self):
        if self.selected_id is None or self.mc is None:
            QMessageBox.warning(self, "No motor selected", "Select a motor first.")
            return None
        return self.entries[self.selected_id]

    def _enable_selected(self):
        entry = self._require_selection()
        if entry is None:
            return
        if QMessageBox.question(self, "Confirm enable",
                                 f"Energize motor 0x{entry.motor.SlaveID:02X} now?") != QMessageBox.Yes:
            return
        self.mc.enable(entry.motor)

    def _disable_selected(self):
        entry = self._require_selection()
        if entry is None:
            return
        self.mc.disable(entry.motor)
        entry.engaged = False
        self.engage_check.setChecked(False)

    def _emergency_stop(self):
        if self.mc is None:
            return
        for entry in self.entries.values():
            entry.engaged = False
            try:
                self.mc.disable(entry.motor)
            except Exception:
                pass
        self.engage_check.setChecked(False)
        self.status.setText("EMERGENCY STOP: all motors disabled.")

    def _switch_mode(self):
        entry = self._require_selection()
        if entry is None:
            return
        mode = self.mode_combo.currentData()
        ok = self.mc.switchControlMode(entry.motor, mode)
        self.status.setText(f"Switch to {CONTROL_MODE_NAMES[mode]}: {'OK' if ok else 'FAILED'}")

    def _mit_hold_here(self):
        entry = self._require_selection()
        if entry is None:
            return
        self.mit_target.setValue(entry.motor.getPosition())

    def _on_engage_toggled(self, checked):
        entry = self._require_selection()
        if entry is None:
            self.engage_check.blockSignals(True)
            self.engage_check.setChecked(False)
            self.engage_check.blockSignals(False)
            return
        entry.engaged = checked
        entry.last_send = 0.0

    def _on_interval_changed(self, value):
        self.send_interval = value

    def _read_all_registers(self):
        entry = self._require_selection()
        if entry is None:
            return
        for var, row in self.reg_row_for.items():
            val = self.mc.read_motor_param(entry.motor, var)
            self.reg_table.item(row, 2).setText("" if val is None else f"{val}")
            QApplication.processEvents()

    def _write_register(self, var, row):
        entry = self._require_selection()
        if entry is None:
            return
        text = self.reg_table.item(row, 2).text()
        try:
            value = float(text) if "." in text else int(text)
        except ValueError:
            QMessageBox.warning(self, "Invalid value", f"Can't parse '{text}'.")
            return
        ok = self.mc.change_motor_param(entry.motor, var, value)
        self.status.setText(f"Write {var.name}={value}: {'OK' if ok else 'FAILED'}")

    def _save_params(self):
        entry = self._require_selection()
        if entry is None:
            return
        if QMessageBox.question(self, "Confirm save",
                                 "Save all current parameters to flash? This disables the "
                                 "motor first and persists across power cycles.") != QMessageBox.Yes:
            return
        self.mc.save_motor_param(entry.motor)
        self.status.setText("Parameters saved to flash.")

    # ------------------------------------------------------------- timer
    def _tick(self):
        if self.mc is None:
            return
        self.mc.recv()
        now = time.time()
        for sid, entry in self.entries.items():
            entry.record()
            if entry.engaged and (now - entry.last_send) >= self.send_interval:
                self._send_engaged_command(entry)
                entry.last_send = now

        if self.selected_id is not None:
            entry = self.entries[self.selected_id]
            self.pos_label.setText(f"{entry.motor.getPosition():+.4f}")
            self.vel_label.setText(f"{entry.motor.getVelocity():+.4f}")
            self.tau_label.setText(f"{entry.motor.getTorque():+.4f}")
            self.pos_curve.setData(entry.hist_t, entry.hist_pos)
            self.vel_curve.setData(entry.hist_t, entry.hist_vel)
            self.tau_curve.setData(entry.hist_t, entry.hist_tau)

    def _send_engaged_command(self, entry):
        mode = self.mode_combo.currentData()
        if mode == Control_Type.MIT:
            self.mc.controlMIT(entry.motor, self.mit_kp.value(), self.mit_kd.value(),
                                self.mit_target.value(), 0.0, 0.0)
        elif mode == Control_Type.POS_VEL:
            self.mc.control_Pos_Vel(entry.motor, self.pv_target.value(), self.pv_maxvel.value())
        elif mode == Control_Type.VEL:
            self.mc.control_Vel(entry.motor, self.vel_target.value())

    def closeEvent(self, event):
        if self.mc is not None:
            for entry in self.entries.values():
                try:
                    self.mc.disable(entry.motor)
                except Exception:
                    pass
            self.transport.close()
        event.accept()


def main():
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
