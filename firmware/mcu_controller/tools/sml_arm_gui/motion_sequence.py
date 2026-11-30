import json
import math

from pathlib import Path
from time import monotonic

from PySide6.QtWidgets import (
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QLabel,
    QTableWidget,
    QTableWidgetItem,
    QHeaderView,
    QAbstractItemView,
    QSpinBox,
    QCheckBox,
    QMessageBox,
    QFileDialog,
)


JOINT_IDS = tuple(range(1, 7))

MAX_STEPS = 1000
MAX_DELAY_MS = 600000
MOTION_TIMEOUT_S = 300.0


class MotionSequence(QWidget):

    def __init__(self, controller):
        super().__init__(controller)

        self.controller = controller

        # Execution state
        self.active = False
        self.phase = "IDLE"

        self.program = []
        self.step_index = 0
        self.cycle = 1
        self.repeat_count = 1
        self.loop_enabled = False

        self.pause_requested = False

        self.targets = {}
        self.finished_axes = set()
        self.poll_cursor = 0

        self.expected_verb = None
        self.expected_joint = None

        self.deadline = 0.0
        self.delay_until = 0.0

        self._build_ui()

    # ==================================================
    # UI
    # ==================================================

    def _build_ui(self):
        root = QVBoxLayout(self)

        title = QLabel("MOTION SEQUENCE")
        title.setProperty("role", "heading")
        root.addWidget(title)

        hint = QLabel(
            "Enter absolute joint angles in degrees. "
            "Leave a joint empty to keep its current position."
        )
        hint.setWordWrap(True)
        hint.setProperty("role", "muted")
        root.addWidget(hint)

        self.table = QTableWidget(0, 7)

        self.table.setHorizontalHeaderLabels([
            "J1 (°)",
            "J2 (°)",
            "J3 (°)",
            "J4 (°)",
            "J5 (°)",
            "J6 (°)",
            "Delay (ms)",
        ])

        self.table.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeMode.Stretch
        )

        self.table.setSelectionBehavior(
            QAbstractItemView.SelectionBehavior.SelectRows
        )

        self.table.setSelectionMode(
            QAbstractItemView.SelectionMode.SingleSelection
        )

        self.table.setAlternatingRowColors(True)

        root.addWidget(self.table, 1)

        toolbar = QHBoxLayout()

        self.add_btn = self._button("Add Step", self.add_step)
        self.delete_btn = self._button("Delete", self.delete_step)

        self.duplicate_btn = self._button(
            "Duplicate", self.duplicate_step
        )

        self.up_btn = self._button(
            "Move Up", lambda: self.move_step(-1)
        )

        self.down_btn = self._button(
            "Move Down", lambda: self.move_step(1)
        )

        self.editor_buttons = [
            self.add_btn,
            self.delete_btn,
            self.duplicate_btn,
            self.up_btn,
            self.down_btn,
        ]

        for button in self.editor_buttons:
            toolbar.addWidget(button)

        root.addLayout(toolbar)

        source_bar = QHBoxLayout()

        self.capture_btn = self._button(
            "Capture Position", self.capture_position
        )

        self.import_btn = self._button(
            "Add Multi-Joint Targets", self.import_targets
        )

        self.save_btn = self._button("Save", self.save_program)
        self.load_btn = self._button("Load", self.load_program)

        self.editor_buttons.extend([
            self.capture_btn,
            self.import_btn,
            self.save_btn,
            self.load_btn,
        ])

        for button in (
            self.capture_btn,
            self.import_btn,
            self.save_btn,
            self.load_btn,
        ):
            source_bar.addWidget(button)

        root.addLayout(source_bar)

        options = QHBoxLayout()

        options.addWidget(QLabel("Repeat:"))

        self.repeat_box = QSpinBox()
        self.repeat_box.setRange(1, 10000)
        self.repeat_box.setValue(1)

        options.addWidget(self.repeat_box)

        self.loop_box = QCheckBox("Continuous loop")

        self.loop_box.toggled.connect(
            lambda checked: self.repeat_box.setEnabled(
                not checked and not self.active
            )
        )

        options.addWidget(self.loop_box)
        options.addStretch()

        root.addLayout(options)

        controls = QHBoxLayout()

        self.run_step_btn = self._button(
            "Run Step",
            lambda: self.start(single_step=True),
        )

        self.run_btn = self._button(
            "Run Sequence",
            lambda: self.start(single_step=False),
            "#f3d4e6",
        )

        self.pause_btn = self._button(
            "Pause", self.toggle_pause
        )

        self.stop_btn = self._button(
            "Stop Sequence", self.stop_sequence, "#ffe2aa"
        )

        for button in (
            self.run_step_btn,
            self.run_btn,
            self.pause_btn,
            self.stop_btn,
        ):
            controls.addWidget(button)

        root.addLayout(controls)

        self.status_label = QLabel("Idle")
        self.status_label.setWordWrap(True)

        root.addWidget(self.status_label)

        self.pause_btn.setEnabled(False)
        self.stop_btn.setEnabled(False)

    def _button(self, text, action, color=None):
        return self.controller._button(
            text,
            lambda checked=False: action(),
            color,
        )

    def _message(self, message, kind="INFO"):
        self.status_label.setText(message)
        self.controller._log(kind, f"SEQUENCE: {message}")

    def refresh(self):
        m = self.controller

        can_start = (
            m.connected
            and m.ready
            and not m.protocol_fault
            and not m._busy()
            and not m.pending_apply
            and not m.need_config
            and not m.need_status
            and not self.active
        )

        self.table.setEnabled(not self.active)

        for button in self.editor_buttons:
            button.setEnabled(not self.active)

        self.run_btn.setEnabled(
            can_start and self.table.rowCount() > 0
        )

        self.run_step_btn.setEnabled(
            can_start and self.table.rowCount() > 0
        )

        self.repeat_box.setEnabled(
            not self.active and not self.loop_box.isChecked()
        )

        self.loop_box.setEnabled(not self.active)

        self.pause_btn.setEnabled(self.active)
        self.stop_btn.setEnabled(self.active)

        if self.phase == "PAUSED":
            self.pause_btn.setText("Resume")

        elif self.pause_requested:
            self.pause_btn.setText("Cancel Pause")

        else:
            self.pause_btn.setText("Pause")

    # ==================================================
    # SEQUENCE EDITOR
    # ==================================================

    def _cell_text(self, row, column):
        item = self.table.item(row, column)

        return item.text().strip() if item else ""

    def _row_values(self, row):
        return [
            self._cell_text(row, col)
            for col in range(7)
        ]

    def _set_row(self, row, values):
        for col, value in enumerate(values):
            self.table.setItem(
                row,
                col,
                QTableWidgetItem(str(value)),
            )

    def add_step(self, values=None):
        if self.active:
            return

        if self.table.rowCount() >= MAX_STEPS:
            self._message("Maximum step count reached.", "WARN")
            return

        if values is None:
            values = ["", "", "", "", "", "", "0"]

        row = self.table.rowCount()

        self.table.insertRow(row)
        self._set_row(row, values)
        self.table.selectRow(row)

        self.refresh()

    def delete_step(self):
        row = self.table.currentRow()

        if not self.active and row >= 0:
            self.table.removeRow(row)

        self.refresh()

    def duplicate_step(self):
        row = self.table.currentRow()

        if self.active or row < 0:
            return

        if self.table.rowCount() >= MAX_STEPS:
            return

        values = self._row_values(row)

        self.table.insertRow(row + 1)
        self._set_row(row + 1, values)
        self.table.selectRow(row + 1)

        self.refresh()

    def move_step(self, direction):
        if self.active:
            return

        row = self.table.currentRow()
        target = row + direction

        if row < 0:
            return

        if not 0 <= target < self.table.rowCount():
            return

        current_values = self._row_values(row)
        target_values = self._row_values(target)

        self._set_row(row, target_values)
        self._set_row(target, current_values)

        self.table.selectRow(target)

    def capture_position(self):
        if self.active:
            return

        m = self.controller

        selected = m._selected_multi_joints()

        if not selected:
            self._message(
                "Select joints in the Multi-Joint tab first.",
                "WARN",
            )
            return

        values = [""] * 6

        for j in selected:
            if not m._can_move(j):
                self._message(
                    f"J{j} does not have a confirmed idle position.",
                    "WARN",
                )
                return

            angle = m.states[j].angle

            if angle is None or not math.isfinite(angle):
                self._message(
                    f"J{j} position is invalid.",
                    "WARN",
                )
                return

            values[j - 1] = f"{angle:.4f}"

        self.add_step(values + ["0"])

        self._message("Captured selected joint positions.")

    def import_targets(self):
        if self.active:
            return

        m = self.controller

        selected = m._selected_multi_joints()

        if not selected:
            self._message(
                "No joint selected in Multi-Joint.",
                "WARN",
            )
            return

        values = [""] * 6

        for j in selected:
            values[j - 1] = m.multi[j][1].text().strip()

        try:
            self._parse_values(values + ["0"])
        except ValueError as exc:
            self._message(str(exc), "WARN")
            return

        self.add_step(values + ["0"])

    # ==================================================
    # DATA VALIDATION
    # ==================================================

    @staticmethod
    def _parse_values(values):
        if len(values) != 7:
            raise ValueError("A step must contain seven fields.")

        targets = {}

        for j in JOINT_IDS:
            text = str(values[j - 1]).strip()

            if text in ("", "-", "—"):
                continue

            try:
                angle = float(text)
            except ValueError:
                raise ValueError(f"J{j}: invalid angle.")

            if not math.isfinite(angle):
                raise ValueError(f"J{j}: angle must be finite.")

            if abs(angle) > 3.402823e38:
                raise ValueError(f"J{j}: angle is out of range.")

            # Match the decimal text sent to the firmware.
            targets[j] = float(f"{angle:.6f}")

        try:
            delay = int(str(values[6]).strip() or "0")
        except ValueError:
            raise ValueError("Delay must be an integer.")

        if not 0 <= delay <= MAX_DELAY_MS:
            raise ValueError(
                f"Delay must be 0–{MAX_DELAY_MS} ms."
            )

        if not targets and delay == 0:
            raise ValueError("Empty step.")

        return {
            "targets": targets,
            "delay_ms": delay,
        }

    def _read_program(self):
        result = []

        for row in range(self.table.rowCount()):
            try:
                step = self._parse_values(
                    self._row_values(row)
                )

                step["row"] = row
                result.append(step)

            except ValueError as exc:
                raise ValueError(
                    f"Step {row + 1}: {exc}"
                )

        return result

    def _axis_ready(self, joint):
        m = self.controller

        state = m.states[joint]

        return (
            joint in m.status_seen
            and joint in m.configs
            and state.available
            and state.position_valid
            and state.angle is not None
            and math.isfinite(state.angle)
            and not state.running
            and joint not in m.tracking
        )

    def _validate_targets(self, targets):
        m = self.controller

        for j, angle in targets.items():
            if j not in JOINT_IDS:
                raise ValueError(f"Invalid joint: {j}")

            if not self._axis_ready(j):
                raise ValueError(
                    f"J{j}: read status/config and establish "
                    "a valid idle zero reference first."
                )

            cfg = m.configs[j]

            low = float(cfg["MIN"])
            high = float(cfg["MAX"])

            if not (
                math.isfinite(low)
                and math.isfinite(high)
                and low <= angle <= high
            ):
                raise ValueError(
                    f"J{j}: target {angle}° is outside "
                    f"firmware limits [{low}, {high}]."
                )

    def _preflight(self, program):
        m = self.controller

        if not m.connected or not m.ready:
            raise ValueError("Firmware is not connected.")

        if m.protocol_fault:
            raise ValueError("Reconnect before running.")

        if (
            m._busy()
            or m.pending_apply
            or m.need_config
            or m.need_status
        ):
            raise ValueError(
                "Wait for pending commands/calibration."
            )

        if m.tracking or any(
            state.running for state in m.states.values()
        ):
            raise ValueError(
                "Wait for existing motion to finish."
            )

        if not program:
            raise ValueError("The sequence is empty.")

        # Validate every programmed target before starting.
        for step in program:
            self._validate_targets(step["targets"])

    # ==================================================
    # SAVE / LOAD
    # ==================================================

    def save_program(self):
        if self.active:
            return

        try:
            program = self._read_program()

            if not program:
                raise ValueError("The sequence is empty.")

            path, _ = QFileDialog.getSaveFileName(
                self,
                "Save Motion Sequence",
                "motion_sequence.json",
                "JSON files (*.json)",
            )

            if not path:
                return

            payload = {
                "version": 1,
                "repeat": self.repeat_box.value(),
                "loop": self.loop_box.isChecked(),
                "steps": [
                    {
                        "targets": step["targets"],
                        "delay_ms": step["delay_ms"],
                    }
                    for step in program
                ],
            }

            Path(path).write_text(
                json.dumps(payload, indent=2) + "\n",
                encoding="utf-8",
            )

            self._message(f"Saved: {path}", "OK")

        except (ValueError, OSError) as exc:
            self._message(str(exc), "ERROR")

    def load_program(self):
        if self.active:
            return

        path, _ = QFileDialog.getOpenFileName(
            self,
            "Load Motion Sequence",
            "",
            "JSON files (*.json)",
        )

        if not path:
            return

        try:
            data = json.loads(
                Path(path).read_text(encoding="utf-8")
            )

            if data["version"] != 1:
                raise ValueError("Unsupported sequence version.")

            steps = data["steps"]

            if not isinstance(steps, list):
                raise ValueError("Invalid steps field.")

            if not 1 <= len(steps) <= MAX_STEPS:
                raise ValueError("Invalid step count.")

            repeat = data.get("repeat", 1)
            loop = data.get("loop", False)

            if type(repeat) is not int:
                raise ValueError("Invalid repeat value.")

            if not 1 <= repeat <= 10000:
                raise ValueError("Invalid repeat count.")

            if type(loop) is not bool:
                raise ValueError("Invalid loop value.")

            rows = []

            for step in steps:
                values = [""] * 6

                targets = step["targets"]

                if not isinstance(targets, dict):
                    raise ValueError("Invalid targets.")

                for key, angle in targets.items():
                    j = int(key)

                    if j not in JOINT_IDS:
                        raise ValueError("Invalid joint ID.")

                    if values[j - 1] != "":
                        raise ValueError("Duplicate joint ID.")

                    values[j - 1] = str(angle)

                values.append(str(step.get("delay_ms", 0)))

                self._parse_values(values)

                rows.append(values)

            # Only replace the table after validation succeeds.
            self.table.setRowCount(0)

            for values in rows:
                self.add_step(values)

            self.repeat_box.setValue(repeat)
            self.loop_box.setChecked(loop)

            self._message(f"Loaded: {path}", "OK")

        except (
            ValueError,
            TypeError,
            KeyError,
            AttributeError,
            OSError,
        ) as exc:
            self._message(str(exc), "ERROR")

    # ==================================================
    # EXECUTION ENGINE
    # ==================================================

    def start(self, single_step=False):
        if self.active:
            return

        try:
            if single_step:
                row = self.table.currentRow()

                if row < 0:
                    raise ValueError("Select a step first.")

                step = self._parse_values(
                    self._row_values(row)
                )

                step["row"] = row
                program = [step]

            else:
                program = self._read_program()

            self._preflight(program)

            answer = QMessageBox.question(
                self,
                "Start Motion Sequence",
                f"Run {len(program)} step(s)?\n\n"
                "Verify the mechanism, joint limits and "
                "clear the workspace before starting.",
                QMessageBox.StandardButton.Yes
                | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )

            if answer != QMessageBox.StandardButton.Yes:
                return

            # Recheck after the modal confirmation.
            self._preflight(program)

            self.program = program
            self.step_index = 0
            self.cycle = 1

            self.repeat_count = (
                1 if single_step
                else self.repeat_box.value()
            )

            self.loop_enabled = (
                False if single_step
                else self.loop_box.isChecked()
            )

            self.targets = {}
            self.finished_axes.clear()

            self.pause_requested = False
            self.active = True
            self.phase = "SEND"

            self._message("Sequence started.")

            self.controller._render()

        except (ValueError, TypeError, KeyError) as exc:
            self._message(str(exc), "WARN")

    def _send_step(self):
        m = self.controller

        step = self.program[self.step_index]

        self.targets = dict(step["targets"])
        self.finished_axes.clear()
        self.poll_cursor = 0

        self.table.selectRow(step["row"])

        self._message(
            f"Cycle {self.cycle} | "
            f"Step {self.step_index + 1}/{len(self.program)}"
        )

        # Delay-only step.
        if not self.targets:
            self._start_delay()
            return

        self._validate_targets(self.targets)

        args = []

        for j, angle in self.targets.items():
            args.extend([
                str(j),
                f"{angle:.6f}",
            ])

        if len(self.targets) == 1:
            self.expected_verb = "GOTO"
            self.expected_joint = next(iter(self.targets))

            values = (args[1],)

        else:
            self.expected_verb = "GROUP"
            self.expected_joint = None

            values = tuple(args)

        command = " ".join([
            self.expected_verb,
            *args,
        ])

        if len(command.encode("ascii")) >= 256:
            raise ValueError("Motion command is too long.")

        self.phase = "WAIT_ACK"

        accepted = m._request(
            self.expected_verb,
            self.expected_joint,
            *values,
            sequence=True,
        )

        if not accepted:
            raise ValueError("Motion request was not queued.")

    def _angle_tolerance(self, joint):
        cfg = self.controller.configs[joint]

        ppr = float(cfg["PPR"])
        gear = float(cfg["GEAR"])

        if ppr <= 0 or gear <= 0:
            raise ValueError("Invalid joint conversion.")

        step_angle = 360.0 / (ppr * gear)

        return max(
            0.01,
            step_angle * 0.51 + 0.0002,
        )

    def on_reply(self, request, success):
        """
        Called only after MainWindow has processed a complete
        firmware response and updated its joint states.
        """

        if not self.active:
            return

        if not success:
            self.abort(
                f"{request.verb} failed.",
                request_stop=True,
            )
            return

        if self.phase == "WAIT_ACK":

            if (
                request.verb == self.expected_verb
                and request.joint == self.expected_joint
            ):
                self.phase = "WAIT_MOTION"

                self.deadline = (
                    monotonic() + MOTION_TIMEOUT_S
                )

            return

        if self.phase != "WAIT_MOTION":
            return

        if request.verb != "STATUS":
            return

        j = request.joint

        if j not in self.targets:
            return

        m = self.controller
        state = m.states[j]

        if (
            j not in m.status_seen
            or not state.available
            or not state.position_valid
            or state.angle is None
            or not math.isfinite(state.angle)
        ):
            self.abort(
                f"J{j} returned an invalid position.",
                request_stop=True,
            )
            return

        if state.running:
            self.finished_axes.discard(j)
            return

        try:
            error = abs(
                state.angle - self.targets[j]
            )

            if error > self._angle_tolerance(j):
                self.abort(
                    f"J{j} stopped outside target tolerance: "
                    f"actual={state.angle:.4f}°, "
                    f"target={self.targets[j]:.4f}°.",
                    request_stop=True,
                )
                return

        except (ValueError, KeyError, ZeroDivisionError) as exc:
            self.abort(str(exc), request_stop=True)
            return

        self.finished_axes.add(j)

        if self.finished_axes == set(self.targets):
            self._start_delay()

    def _start_delay(self):
        delay_ms = self.program[
            self.step_index
        ]["delay_ms"]

        self.phase = "DELAY"

        self.delay_until = (
            monotonic() + delay_ms / 1000.0
        )

    def _next_step(self):
        self.step_index += 1

        if self.step_index >= len(self.program):

            if (
                not self.loop_enabled
                and self.cycle >= self.repeat_count
            ):
                self.active = False
                self.phase = "COMPLETED"
                self.pause_requested = False

                self._message(
                    "Sequence completed successfully.",
                    "OK",
                )

                self.refresh()
                return

            self.cycle += 1
            self.step_index = 0

        if self.pause_requested:
            self.phase = "PAUSED"
            self.pause_requested = False

            self._message("Paused between steps.")

        else:
            self.phase = "SEND"

    def advance(self):
        """
        Non-blocking execution called by the existing QTimer.
        Never uses sleep() and never queues the whole program.
        """

        if not self.active:
            return

        m = self.controller

        if not m.connected or not m.ready:
            self.abort(
                "Connection lost. Motion state unconfirmed.",
                request_stop=False,
            )
            return

        if m.protocol_fault:
            self.abort(
                "Serial protocol fault.",
                request_stop=True,
            )
            return

        now = monotonic()

        if (
            self.phase == "WAIT_MOTION"
            and now >= self.deadline
        ):
            self.abort(
                "Motion timeout.",
                request_stop=True,
            )
            return

        if self.phase == "PAUSED":
            return

        if m._busy():
            return

        try:
            if self.phase == "SEND":

                if self.pause_requested:
                    self.pause_requested = False
                    self.phase = "PAUSED"
                    self._message("Paused between steps.")
                    return

                if (
                    m.pending_apply
                    or m.need_config
                    or m.need_status
                ):
                    return

                self._send_step()

            elif self.phase == "WAIT_MOTION":

                # Existing MainWindow dispatch handles initial
                # STATUS requests after the motion ACK.
                if m.need_status:
                    return

                remaining = sorted(
                    set(self.targets) - self.finished_axes
                )

                if not remaining:
                    self._start_delay()
                    return

                joint = next(
                    (
                        j for j in remaining
                        if j > self.poll_cursor
                    ),
                    remaining[0],
                )

                self.poll_cursor = joint

                if not m._request(
                    "STATUS", joint, quiet=True
                ):
                    raise ValueError(
                        f"Unable to request STATUS J{joint}."
                    )

            elif self.phase == "DELAY":

                if now >= self.delay_until:
                    self._next_step()

        except (ValueError, KeyError, TypeError) as exc:
            self.abort(str(exc), request_stop=True)

    # ==================================================
    # PAUSE / STOP / ERROR HANDLING
    # ==================================================

    def toggle_pause(self):
        if not self.active:
            return

        if self.phase == "PAUSED":
            self.phase = "SEND"
            self.pause_requested = False

            self._message("Sequence resumed.")

        else:
            self.pause_requested = not self.pause_requested

            if self.pause_requested:
                self._message(
                    "Pause requested. Waiting for step boundary."
                )

            else:
                self._message("Pause cancelled.")

        self.refresh()

    def stop_sequence(self):
        if not self.active:
            return

        self.controller._stop("STOP", "ALL")

    def abort(self, reason, request_stop=False):
        if not self.active:
            return

        self.active = False
        self.phase = "ABORTED"

        self.pause_requested = False

        self.targets.clear()
        self.finished_axes.clear()

        self._message(reason, "WARN")

        m = self.controller

        if request_stop and m.connected:
            if not m._stop("STOP", "ALL"):
                self._message(
                    "STOP could not be queued. "
                    "Check the robot immediately.",
                    "ERROR",
                )

        self.refresh()
