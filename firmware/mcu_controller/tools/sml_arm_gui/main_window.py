from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from time import monotonic

import json
import math
import re

from PySide6.QtCore import (
    Qt,
    QTimer,
    QRectF,
    QPointF,
)

from PySide6.QtGui import (
    QColor,
    QTextCharFormat,
    QTextCursor,
    QPainter,
    QPen,
    QFont,
    QPalette,
)

from PySide6.QtWidgets import (
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QGridLayout,
    QGroupBox,
    QLabel,
    QPushButton,
    QComboBox,
    QLineEdit,
    QCheckBox,
    QPlainTextEdit,
    QTabWidget,
    QSplitter,
    QMessageBox,
    QFileDialog,
    QSizePolicy,
    QFrame,
    QApplication,
)

from serial_manager import SerialManager
from command_client import CommandClient, JointState

from appearance import (
    AppearanceManager,
    ThemeDialog,
    PRESETS,
    LOG_COLORS,
    stylesheet,
    readable,
)

from motion_sequence import MotionSequence


# ============================================================
# CONFIGURATION
# ============================================================

JOINT_NAMES = {
    1: 'Base',
    2: 'Shoulder',
    3: 'Elbow',
    4: 'Wrist 1',
    5: 'Wrist 2',
    6: 'Tool',
}

LINKED_JOINTS = tuple(JOINT_NAMES)

DEFAULTS = {
    'PPR': '1600',
    'GEAR': '100',
    'INVERT': '0',
    'MIN': '-180',
    'MAX': '180',
    'SPEED': '9',
    'ACCEL': '6.75',
    'LINEAR': '0.45',
}

CONFIG_COMMANDS = {
    'PPR',
    'GEAR',
    'INVERT',
    'LIMIT',
    'SPEED',
    'ACCEL',
    'LINEAR',
}

MOTION_COMMANDS = {
    'GOTO',
    'JREL',
}

TIMEOUT = 3.0

CALIBRATION_FILE = Path(__file__).with_name(
    'calibration_profile.json'
)


# ============================================================
# NUMERIC VALIDATION
# ============================================================

def numeric(text, integer=False):

    text = text.strip()

    if integer:

        if not re.fullmatch(r'[0-9]+', text):
            raise ValueError(
                'Enter a positive whole number.'
            )

        value = int(text)

        if not 1 <= value <= 4294967295:
            raise ValueError(
                'PPR must be between 1 and 4294967295.'
            )

        return str(value)

    if not re.fullmatch(
        r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)',
        text,
        re.ASCII,
    ):
        raise ValueError(
            'Enter a number, using a decimal point if needed.'
        )

    value = float(text)

    if (
        not math.isfinite(value)
        or abs(value) > 3.402823e38
    ):
        raise ValueError(
            'Number is outside the supported range.'
        )

    return text


# ============================================================
# SERIAL RESPONSE
# ============================================================

@dataclass
class Reply:

    verb: str
    joint: int | None

    values: tuple = ()

    quiet: bool = False
    reload: bool = False

    deadline: float = field(
        default_factory=lambda: monotonic() + TIMEOUT
    )

    phase: int = 0

    data: dict = field(
        default_factory=dict
    )

    draft_snapshot: dict = field(
        default_factory=dict
    )

    def feed(self, line):

        if self.phase == 0:

            expected = (
                '[OK] PONG'
                if self.verb == 'PING'
                else f'[OK] {self.verb}'
            )

            if self.joint is not None:
                expected += f' J{self.joint}'

            if line.startswith('[ERROR]'):
                return 'error'

            if line != expected and not (
                self.verb == 'ANGLE'
                and line.startswith(expected + ' ')
            ):
                return None

            if self.verb in ('STATUS', 'CONFIG'):

                self.phase = 1

                return 'more'

            if self.verb == 'ANGLE':

                self.data['ANGLE'] = line.rsplit(
                    ' ', 1
                )[-1]

            return 'ok'

        if line.startswith('[ERROR]'):
            return 'error'

        fields = CommandClient.parse_fields(line)

        # STATUS response
        if self.verb == 'STATUS':

            required = {
                'AVAILABLE',
                'RUNNING',
                'POSITION_VALID',
            }

            if (
                self.phase == 1
                and required <= fields.keys()
            ):

                if any(
                    fields[k] not in ('0', '1')
                    for k in required
                ):
                    return 'error'

                self.data.update(fields)

                self.phase = 2

                return 'more'

            if self.phase == 2:

                if (
                    'ANGLE' in fields
                    and self.data['POSITION_VALID'] == '1'
                ):

                    self.data['ANGLE'] = fields['ANGLE']

                    return 'ok'

                if (
                    line == (
                        f'[WARN] POSITION_UNKNOWN '
                        f'J{self.joint}'
                    )
                    and self.data['POSITION_VALID'] == '0'
                ):
                    return 'ok'

            return None

        # CONFIG response
        if self.verb == 'CONFIG':

            keys = (
                {'PPR', 'GEAR', 'INVERT'},
                {'MIN', 'MAX'},
                {'SPEED', 'ACCEL', 'LINEAR'},
            )[self.phase - 1]

            if keys <= fields.keys():

                self.data.update({
                    k: fields[k]
                    for k in keys
                })

                self.phase += 1

                return (
                    'ok'
                    if self.phase == 4
                    else 'more'
                )

        return None


# ============================================================
# ANGLE GAUGE
# ============================================================

class AngleGauge(QWidget):

    def __init__(self, parent=None):

        super().__init__(parent)

        self.setMinimumHeight(104)
        self.setMaximumHeight(175)

        self.setSizePolicy(
            QSizePolicy.Policy.Expanding,
            QSizePolicy.Policy.Expanding,
        )

        self.colors = PRESETS['Graphite Pro']

        self.angle = None
        self.limits = None

    def set_data(self, angle, limits):

        if (angle, limits) != (
            self.angle,
            self.limits,
        ):

            self.angle = angle
            self.limits = limits

            self.update()

    def set_colors(self, colors):

        self.colors = colors

        self.update()

    def paintEvent(self, event):

        p = QPainter(self)

        p.setRenderHint(
            QPainter.RenderHint.Antialiasing
        )

        c = self.colors

        w = self.width()
        h = self.height()

        r = min(
            w * 0.36,
            (h - 34) / 1.65,
        )

        if r < 12:
            return

        cx = w / 2
        cy = r + 9

        arc = QRectF(
            cx - r,
            cy - r,
            2 * r,
            2 * r,
        )

        def pen(color, width):

            result = QPen(
                QColor(color),
                width,
            )

            result.setCapStyle(
                Qt.PenCapStyle.RoundCap
            )

            return result

        # Background arc
        p.setPen(
            pen(c['surface'], 9)
        )

        p.drawArc(
            arc,
            210 * 16,
            -240 * 16,
        )

        # Gauge ticks
        for i in range(13):

            a = math.radians(
                210 - 240 * i / 12
            )

            p.setPen(
                pen(c['muted'], 1.2)
            )

            p.drawLine(
                QPointF(
                    cx + (r - 10) * math.cos(a),
                    cy - (r - 10) * math.sin(a),
                ),
                QPointF(
                    cx + (r - 16) * math.cos(a),
                    cy - (r - 16) * math.sin(a),
                ),
            )

        # Current angle
        if (
            self.limits is not None
            and self.angle is not None
        ):

            low, high = self.limits

            frac = max(
                0.0,
                min(
                    1.0,
                    (self.angle - low) / (high - low),
                ),
            )

            p.setPen(
                pen(c['accent'], 9)
            )

            p.drawArc(
                arc,
                210 * 16,
                round(-240 * 16 * frac),
            )

            a = math.radians(
                210 - 240 * frac
            )

            p.setPen(
                pen(c['accent'], 2.5)
            )

            p.drawLine(
                QPointF(cx, cy),
                QPointF(
                    cx + (r - 23) * math.cos(a),
                    cy - (r - 23) * math.sin(a),
                ),
            )

            p.setBrush(
                QColor(c['accent'])
            )

            p.drawEllipse(
                QPointF(cx, cy),
                4,
                4,
            )

        # Labels
        p.setPen(
            QColor(c['muted'])
        )

        font = QFont('Segoe UI')
        font.setPixelSize(11)

        p.setFont(font)

        if self.limits is not None:

            low, high = self.limits

            p.drawText(
                QRectF(
                    0,
                    h - 18,
                    w / 2 - 5,
                    18,
                ),
                Qt.AlignmentFlag.AlignCenter,
                f'{low:g}°',
            )

            p.drawText(
                QRectF(
                    w / 2 + 5,
                    h - 18,
                    w / 2 - 5,
                    18,
                ),
                Qt.AlignmentFlag.AlignCenter,
                f'{high:g}°',
            )

        else:

            p.drawText(
                QRectF(
                    0,
                    h - 18,
                    w,
                    18,
                ),
                Qt.AlignmentFlag.AlignCenter,
                'Limits not confirmed',
            )


# ============================================================
# MAIN WINDOW
# ============================================================

class MainWindow(QMainWindow):

    def __init__(self):

        super().__init__()

        self.setWindowTitle(
            'SML Arm Studio v0.3.0 | Hardware Control'
        )

        self.appearance = AppearanceManager()

        self.theme_dialog = None

        QApplication.setStyle('Fusion')

        self.setMinimumSize(1100, 730)

        screen = self.screen()

        if screen is not None:

            area = screen.availableGeometry()

            self.resize(
                min(1200, area.width() - 24),
                min(850, area.height() - 45),
            )

        else:

            self.resize(1200, 850)

        # Serial interface
        self.serial = SerialManager(self)

        self.client = CommandClient(
            self.serial
        )

        # Connection state
        self.connected = False
        self.ready = False
        self.protocol_fault = False

        # Joint state
        self.selected_joint = 1

        self.states = {
            j: JointState()
            for j in JOINT_NAMES
        }

        self.status_seen = set()

        self.configs = {}

        self.dirty = {
            j: set()
            for j in JOINT_NAMES
        }

        self.drafts = {
            j: DEFAULTS.copy()
            for j in JOINT_NAMES
        }

        # Command state
        self.pending = None

        self.stops = {}

        self.need_status = set()

        self.need_config = {}

        self.pending_apply = deque()

        self.tracking = set()

        # Polling
        self.next_poll = 0.0

        self.poll_cursor = 0

        # Build interface
        self._build_ui()

        # Theme signals
        QApplication.styleHints().colorSchemeChanged.connect(
            self._system_theme_changed
        )

        # Serial signals
        self.serial.received.connect(
            self._on_received
        )

        self.serial.transmitted.connect(
            self._on_transmitted
        )

        self.serial.connection_changed.connect(
            self._on_connection
        )

        self.serial.failure.connect(
            self._on_failure
        )

        self.serial.finished.connect(
            self._on_thread_finished
        )

        # Main timer
        self.timer = QTimer(self)

        self.timer.setInterval(200)

        self.timer.timeout.connect(
            self._tick
        )

        # Initial configuration
        self.refresh_ports()

        loaded = self._load_calibration_from_file(
            CALIBRATION_FILE,
            apply_to_mcu=False,
            quiet=True,
        )

        self._show_config()

        self._render()

        if loaded:

            self._log(
                'INFO',
                f'Loaded saved calibration from '
                f'{CALIBRATION_FILE.name}; '
                'will auto-apply on connect.',
            )

        else:

            self._log(
                'INFO',
                'Ready. Default values are local only; '
                'connect to read firmware.',
            )

    # ========================================================
    # COMMON UI HELPERS
    # ========================================================

    def _button(self, text, action, color=None):

        button = QPushButton(text)

        button.setMinimumHeight(34)

        button.clicked.connect(action)

        if color:

            role = {
                '#f3d4e6': 'primary',
                '#ffe2aa': 'stop',
                '#ffc2c5': 'estop',
            }.get(color, 'primary')

            button.setProperty(
                'role',
                role,
            )

        return button

    def _number(self, default):

        edit = QLineEdit(str(default))

        edit.setMinimumHeight(34)

        edit.setMaximumWidth(170)

        edit.setMaxLength(32)

        edit.setAlignment(
            Qt.AlignmentFlag.AlignLeft
        )

        edit.setToolTip(
            'Type a number. Apply or Move sends it to firmware.'
        )

        return edit

    # ========================================================
    # APPEARANCE
    # ========================================================

    def _style(self, palette=None):

        self.active_palette = (
            palette
            or self.appearance.palette()
        )

        p = self.active_palette

        palette = QPalette(
            self.palette()
        )

        roles = (
            (
                QPalette.ColorRole.Window,
                p['bg'],
            ),
            (
                QPalette.ColorRole.WindowText,
                p['text'],
            ),
            (
                QPalette.ColorRole.Base,
                p['panel'],
            ),
            (
                QPalette.ColorRole.AlternateBase,
                p['surface'],
            ),
            (
                QPalette.ColorRole.Text,
                p['text'],
            ),
            (
                QPalette.ColorRole.Button,
                p['surface'],
            ),
            (
                QPalette.ColorRole.ButtonText,
                p['text'],
            ),
            (
                QPalette.ColorRole.Highlight,
                p['accent'],
            ),
            (
                QPalette.ColorRole.HighlightedText,
                readable(p['accent']),
            ),
            (
                QPalette.ColorRole.PlaceholderText,
                p['muted'],
            ),
            (
                QPalette.ColorRole.ToolTipBase,
                p['panel'],
            ),
            (
                QPalette.ColorRole.ToolTipText,
                p['text'],
            ),
        )

        for role, color in roles:

            palette.setColor(
                role,
                QColor(color),
            )

        self.setPalette(palette)

        self.setStyleSheet(
            stylesheet(p)
        )

        if hasattr(self, 'gauge'):

            self.gauge.set_colors(
                self.active_palette
            )

    def _system_theme_changed(self, scheme):

        if (
            self.appearance.name == 'System'
            and self.theme_dialog is None
        ):
            self._style()

    def _change_theme(self, name):

        if (
            self.theme_dialog is not None
            and self.theme_dialog.isVisible()
        ):
            self.theme_dialog.reject()

        self.appearance.save(name)

        self._style()

    def _custom_theme(self):

        if (
            self.theme_dialog is not None
            and self.theme_dialog.isVisible()
        ):

            self.theme_dialog.raise_()
            self.theme_dialog.activateWindow()

            return

        dialog = ThemeDialog(
            self.appearance,
            self,
        )

        self.theme_dialog = dialog

        dialog.preview.connect(
            self._style
        )

        dialog.saved.connect(
            self._custom_saved
        )

        self.theme_select.setEnabled(False)

        dialog.finished.connect(
            self._custom_closed
        )

        dialog.show()

    def _custom_saved(self, palette):

        self.theme_select.blockSignals(True)

        self.theme_select.setCurrentText(
            'Custom'
        )

        self.theme_select.blockSignals(False)

        self._style(palette)

    def _custom_closed(self, result):

        self.theme_select.setEnabled(True)

        dialog = self.theme_dialog

        self.theme_dialog = None

        if dialog is not None:

            dialog.deleteLater()

    # ========================================================
    # BUILD MAIN UI
    # ========================================================

    def _build_ui(self):

        central = QWidget()

        central.setObjectName('root')

        self.setCentralWidget(central)

        root = QVBoxLayout(central)

        root.setContentsMargins(
            12, 10, 12, 8
        )

        root.setSpacing(9)

        self._style()

        # Branding
        branding = QHBoxLayout()

        brand = QLabel('SML ARM STUDIO')

        brand.setProperty(
            'role',
            'brand',
        )

        branding.addWidget(brand)

        branding.addStretch()

        subtitle = QLabel(
            'ROBOTICS ENGINEERING WORKSPACE'
        )

        subtitle.setProperty(
            'role',
            'muted',
        )

        branding.addWidget(subtitle)

        self.theme_select = QComboBox()

        self.theme_select.addItems([
            *PRESETS,
            'System',
            'Custom',
        ])

        self.theme_select.setCurrentText(
            self.appearance.name
        )

        self.theme_select.setMinimumWidth(160)

        self.theme_select.currentTextChanged.connect(
            self._change_theme
        )

        branding.addWidget(
            self.theme_select
        )

        branding.addWidget(
            self._button(
                'Appearance…',
                self._custom_theme,
            )
        )

        root.addLayout(branding)

        # Connection header
        header_frame = QFrame()

        header_frame.setProperty(
            'role',
            'panel',
        )

        header = QHBoxLayout(header_frame)

        header.setContentsMargins(
            10, 6, 10, 6
        )

        self.port_box = QComboBox()

        self.port_box.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy
            .AdjustToMinimumContentsLengthWithIcon
        )

        self.port_box.setMinimumContentsLength(12)

        self.port_box.setMaximumWidth(320)

        header.addWidget(QLabel('Serial'))

        header.addWidget(
            self.port_box,
            1,
        )

        self.ports_btn = self._button(
            'Refresh ports',
            self.refresh_ports,
        )

        header.addWidget(self.ports_btn)

        header.addWidget(
            QLabel('921600 baud')
        )

        self.connect_btn = self._button(
            'Connect',
            self._toggle_connection,
            '#f3d4e6',
        )

        header.addWidget(self.connect_btn)

        self.connection_label = QLabel(
            'Disconnected'
        )

        header.addWidget(
            self.connection_label,
            1,
        )

        self.ping_btn = self._button(
            'PING',
            lambda: self._request('PING'),
        )

        self.stop_all_btn = self._button(
            'STOP ALL',
            lambda: self._stop('STOP', 'ALL'),
            '#ffe2aa',
        )

        self.estop_all_btn = self._button(
            'ESTOP ALL',
            lambda: self._stop('ESTOP', 'ALL'),
            '#ffc2c5',
        )

        for button in (
            self.ping_btn,
            self.stop_all_btn,
            self.estop_all_btn,
        ):

            header.addWidget(button)

        root.addWidget(header_frame)

        # Workspace
        self.splitter = QSplitter(
            Qt.Orientation.Vertical
        )

        self.splitter.setChildrenCollapsible(
            False
        )

        root.addWidget(
            self.splitter,
            1,
        )

        workspace = QWidget()

        workspace.setObjectName(
            'workspace'
        )

        upper = QVBoxLayout(workspace)

        upper.setContentsMargins(
            0, 0, 0, 0
        )

        upper.setSpacing(5)

        # Joint selector
        self.selector = QWidget()

        selector = QVBoxLayout(
            self.selector
        )

        selector.setContentsMargins(
            0, 0, 0, 0
        )

        heading = QLabel('SELECT JOINT')

        heading.setProperty(
            'role',
            'heading',
        )

        selector.addWidget(heading)

        self.selector.setFixedWidth(155)

        self.joint_buttons = {}

        for j, name in JOINT_NAMES.items():

            button = self._button(
                f'J{j} {name}',
                lambda checked=False, jid=j:
                    self._select_joint(jid),
            )

            button.setCheckable(True)

            button.setEnabled(
                j in LINKED_JOINTS
            )

            button.setChecked(
                j == self.selected_joint
            )

            button.setMinimumHeight(39)

            selector.addWidget(button)

            self.joint_buttons[j] = button

        selector.addStretch()

        # Tabs
        body = QHBoxLayout()

        body.addWidget(self.selector)

        self.tabs = QTabWidget()

        self.tabs.addTab(
            self._build_control(),
            'Control',
        )

        self.tabs.addTab(
            self._build_multi(),
            'Multi-Joint',
        )

        self.tabs.addTab(
            self._build_config(),
            'Configure',
        )

        self.tabs.addTab(
            self._build_monitor(),
            'Monitor',
        )

        # Motion Sequence
        self.sequence = MotionSequence(self)

        self.tabs.addTab(
            self.sequence,
            'Motion Sequence',
        )

        self.tabs.currentChanged.connect(
            lambda idx:
                self.selector.setVisible(
                    idx in (0, 2)
                )
        )

        body.addWidget(
            self.tabs,
            1,
        )

        upper.addLayout(
            body,
            1,
        )

        self.splitter.addWidget(workspace)

        self.splitter.addWidget(
            self._build_terminal()
        )

        self.splitter.setStretchFactor(
            0, 3
        )

        self.splitter.setStretchFactor(
            1, 2
        )

        self.splitter.setSizes([
            450,
            180,
        ])

        self.statusBar().showMessage(
            '6-joint hardware test | '
            'Software ESTOP is not a physical E-stop'
        )

    # ========================================================
    # SINGLE JOINT CONTROL
    # ========================================================

    def _build_control(self):

        page = QWidget()

        root = QHBoxLayout(page)

        root.setContentsMargins(
            12, 8, 12, 8
        )

        root.setSpacing(12)

        # Position card
        status = QGroupBox(
            'Joint position'
        )

        left = QVBoxLayout(status)

        left.addWidget(
            QLabel(
                'Current angle · firmware estimate'
            )
        )

        self.angle_label = QLabel('— °')

        self.angle_label.setProperty(
            'role',
            'angle',
        )

        self.angle_label.setAlignment(
            Qt.AlignmentFlag.AlignCenter
        )

        left.addWidget(self.angle_label)

        self.state_label = QLabel('Offline')

        self.state_label.setWordWrap(True)

        self.state_label.setAlignment(
            Qt.AlignmentFlag.AlignCenter
        )

        left.addWidget(self.state_label)

        self.gauge = AngleGauge()

        self.gauge.set_colors(
            self.active_palette
        )

        left.addWidget(
            self.gauge,
            1,
        )

        self.zero_btn = self._button(
            'Set software zero',
            lambda:
                self._zero(self.selected_joint),
        )

        self.read_status = self._button(
            'Read status',
            lambda:
                self._request(
                    'STATUS',
                    self.selected_joint,
                ),
        )

        self.read_config = self._button(
            'Read config',
            lambda:
                self._request(
                    'CONFIG',
                    self.selected_joint,
                    reload=True,
                ),
        )

        for button in (
            self.zero_btn,
            self.read_status,
            self.read_config,
        ):

            left.addWidget(button)

        root.addWidget(
            status,
            2,
        )

        # Motion control
        right = QVBoxLayout()

        box = QGroupBox('Motion control')

        grid = QGridLayout(box)

        self.target = self._number('0')

        self.relative = self._number('1')

        self.move_btn = self._button(
            'Move absolute',
            lambda:
                self._move(
                    'GOTO',
                    self.selected_joint,
                    self.target,
                ),
            '#f3d4e6',
        )

        self.relative_btn = self._button(
            'Move relative',
            lambda:
                self._move(
                    'JREL',
                    self.selected_joint,
                    self.relative,
                ),
        )

        rows = (
            (
                'Target angle (°)',
                self.target,
                self.move_btn,
            ),
            (
                'Relative angle (°)',
                self.relative,
                self.relative_btn,
            ),
        )

        for row, (label, edit, button) in enumerate(rows):

            grid.addWidget(
                QLabel(label),
                row,
                0,
            )

            grid.addWidget(
                edit,
                row,
                1,
            )

            grid.addWidget(
                button,
                row,
                2,
            )

        grid.setColumnStretch(
            2, 1
        )

        grid.setHorizontalSpacing(10)

        grid.setVerticalSpacing(8)

        right.addWidget(box)

        # Jog control
        jog = QGroupBox(
            'Jog · one step per click'
        )

        layout = QVBoxLayout(jog)

        row = QHBoxLayout()

        self.jog_step = self._number('1')

        self.jog_step.setMaximumWidth(80)

        row.addWidget(
            QLabel('Step (°)')
        )

        row.addWidget(self.jog_step)

        for value in (
            '0.1',
            '1',
            '5',
            '10',
        ):

            row.addWidget(
                self._button(
                    value,
                    lambda checked=False, n=value:
                        self.jog_step.setText(n),
                ),
                1,
            )

        layout.addLayout(row)

        row = QHBoxLayout()

        self.jog_minus = self._button(
            '← Jog −',
            lambda: self._jog(-1),
        )

        self.jog_plus = self._button(
            'Jog + →',
            lambda: self._jog(1),
        )

        row.addWidget(
            self.jog_minus,
            1,
        )

        row.addWidget(
            self.jog_plus,
            1,
        )

        layout.addLayout(row)

        right.addWidget(jog)

        # Joint stop controls
        row = QHBoxLayout()

        self.stop_btn = self._button(
            'STOP',
            lambda:
                self._stop(
                    'STOP',
                    self.selected_joint,
                ),
            '#ffe2aa',
        )

        self.estop_btn = self._button(
            'ESTOP',
            lambda:
                self._stop(
                    'ESTOP',
                    self.selected_joint,
                ),
            '#ffc2c5',
        )

        row.addWidget(
            self.stop_btn,
            1,
        )

        row.addWidget(
            self.estop_btn,
            1,
        )

        right.addLayout(row)

        right.addStretch()

        root.addLayout(
            right,
            3,
        )

        return page

    # ========================================================
    # MULTI-JOINT CONTROL
    # ========================================================

    def _build_multi(self):

        page = QWidget()

        root = QVBoxLayout(page)

        hint = QLabel(
            'Select one or more joints. '
            'Only selected joints will move. '
            'Group motion uses independent profiles.'
        )

        hint.setWordWrap(True)

        hint.setProperty(
            'role',
            'muted',
        )

        root.addWidget(hint)

        grid = QGridLayout()

        self.multi = {}

        self.multi_selected = {}

        headers = (
            'Select',
            'Joint',
            'Current angle',
            'Target (°)',
            'State',
            'Action',
        )

        for col, text in enumerate(headers):

            heading = QLabel(text)

            heading.setProperty(
                'role',
                'tableHeader',
            )

            grid.addWidget(
                heading,
                0,
                col,
            )

        for j, name in JOINT_NAMES.items():

            check = QCheckBox()

            check.setChecked(False)

            axis = QLabel(
                f'J{j}  {name}'
            )

            axis.setProperty(
                'role',
                'heading',
            )

            angle = QLabel('—')

            target = self._number('0')

            state = QLabel('Offline')

            button = self._button(
                f'Move J{j}',
                lambda checked=False, jid=j:
                    self._move(
                        'GOTO',
                        jid,
                        self.multi[jid][1],
                    ),
            )

            widgets = (
                check,
                axis,
                angle,
                target,
                state,
                button,
            )

            for col, widget in enumerate(widgets):

                grid.addWidget(
                    widget,
                    j,
                    col,
                )

            self.multi[j] = (
                angle,
                target,
                state,
                button,
            )

            self.multi_selected[j] = check

            check.toggled.connect(
                lambda checked:
                    self._render()
            )

            target.textChanged.connect(
                lambda text:
                    self._update_group_preview()
            )

        grid.setColumnStretch(0, 0)
        grid.setColumnStretch(1, 2)
        grid.setColumnStretch(2, 2)
        grid.setColumnStretch(3, 1)
        grid.setColumnStretch(4, 2)
        grid.setColumnStretch(5, 2)

        grid.setVerticalSpacing(6)

        root.addLayout(grid)

        # Joint selection actions
        row = QHBoxLayout()

        self.select_all_btn = self._button(
            'Select All',
            lambda:
                self._select_multi_all(True),
        )

        self.clear_selection_btn = self._button(
            'Clear Selection',
            lambda:
                self._select_multi_all(False),
        )

        row.addWidget(
            self.select_all_btn
        )

        row.addWidget(
            self.clear_selection_btn
        )

        row.addStretch()

        self.multi_refresh = self._button(
            'Refresh linked joints',
            self._refresh_all,
        )

        row.addWidget(
            self.multi_refresh
        )

        root.addLayout(row)

        # Serial command preview
        preview = QGroupBox(
            'Serial command preview'
        )

        preview_layout = QVBoxLayout(
            preview
        )

        self.group_preview = QLabel(
            'No joint selected'
        )

        self.group_preview.setWordWrap(True)

        self.group_preview.setTextInteractionFlags(
            Qt.TextInteractionFlag.TextSelectableByMouse
        )

        preview_layout.addWidget(
            self.group_preview
        )

        root.addWidget(preview)

        # Group movement
        row = QHBoxLayout()

        self.add_sequence_btn = self._button(
            'Add to Sequence',
            self._add_multi_to_sequence,
        )

        self.group_btn = self._button(
            'Move Selected (0)',
            self._move_selected,
            '#f3d4e6',
        )

        row.addWidget(
            self.add_sequence_btn,
            1,
        )

        row.addWidget(
            self.group_btn,
            2,
        )

        root.addLayout(row)

        root.addStretch(1)

        return page

    # ========================================================
    # CONFIGURATION PAGE
    # ========================================================

    def _build_config(self):

        page = QWidget()

        root = QVBoxLayout(page)

        self.config_note = QLabel(
            'Local defaults — not yet read from firmware'
        )

        self.config_note.setWordWrap(True)

        root.addWidget(self.config_note)

        columns = QHBoxLayout()

        self.config_fields = {}

        self.config_buttons = {}

        groups = (
            (
                'Mechanical',
                [
                    (
                        'PPR',
                        'Pulses / motor revolution',
                    ),
                    (
                        'GEAR',
                        'Gear ratio (:1)',
                    ),
                ],
            ),
            (
                'Motion',
                [
                    (
                        'SPEED',
                        'Speed (°/s)',
                    ),
                    (
                        'ACCEL',
                        'Acceleration (°/s²)',
                    ),
                    (
                        'LINEAR',
                        'Linear acceleration (°)',
                    ),
                ],
            ),
            (
                'Software limits',
                [
                    (
                        'MIN',
                        'Minimum angle (°)',
                    ),
                    (
                        'MAX',
                        'Maximum angle (°)',
                    ),
                ],
            ),
        )

        for title, rows in groups:

            group = QGroupBox(title)

            layout = QVBoxLayout(group)

            layout.setSpacing(5)

            for key, label in rows:

                layout.addWidget(
                    QLabel(label)
                )

                row = QHBoxLayout()

                edit = self._number(
                    DEFAULTS[key]
                )

                edit.textEdited.connect(
                    lambda text, k=key:
                        self._edit_config(k, text)
                )

                self.config_fields[key] = edit

                row.addWidget(
                    edit,
                    1,
                )

                if key not in ('MIN', 'MAX'):

                    button = self._button(
                        'Apply',
                        lambda checked=False, k=key:
                            self._apply(k),
                    )

                    self.config_buttons[key] = button

                    row.addWidget(button)

                layout.addLayout(row)

            if title == 'Mechanical':

                self.invert = QCheckBox(
                    'Invert direction'
                )

                self.invert.clicked.connect(
                    lambda checked:
                        self._edit_config(
                            'INVERT',
                            '1' if checked else '0',
                        )
                )

                row = QHBoxLayout()

                row.addWidget(
                    self.invert,
                    1,
                )

                button = self._button(
                    'Apply',
                    lambda:
                        self._apply('INVERT'),
                )

                self.config_buttons['INVERT'] = button

                row.addWidget(button)

                layout.addLayout(row)

            if title == 'Software limits':

                self.config_buttons['LIMIT'] = (
                    self._button(
                        'Apply limits',
                        lambda:
                            self._apply('LIMIT'),
                        '#f3d4e6',
                    )
                )

                layout.addWidget(
                    self.config_buttons['LIMIT']
                )

            layout.addStretch()

            columns.addWidget(
                group,
                1,
            )

        root.addLayout(
            columns,
            1,
        )

        row = QHBoxLayout()

        note = QLabel(
            'Changes are sent only when you press Apply.'
        )

        note.setWordWrap(True)

        row.addWidget(
            note,
            1,
        )

        self.reload_btn = self._button(
            'Reload from firmware',
            lambda:
                self._request(
                    'CONFIG',
                    self.selected_joint,
                    reload=True,
                ),
        )

        row.addWidget(
            self.reload_btn
        )

        root.addLayout(row)

        # Calibration controls
        cal_row = QHBoxLayout()

        self.auto_apply_cal = QCheckBox(
            'Auto-apply saved file on connect'
        )

        self.auto_apply_cal.setChecked(True)

        cal_row.addWidget(
            self.auto_apply_cal,
            1,
        )

        self.save_cal_btn = self._button(
            'Save calibration',
            self._save_calibration,
            '#d6eadf',
        )

        self.save_cal_as_btn = self._button(
            'Save as…',
            self._save_calibration_as,
        )

        self.load_cal_btn = self._button(
            'Load & apply…',
            self._load_calibration_dialog,
        )

        for button in (
            self.save_cal_btn,
            self.save_cal_as_btn,
            self.load_cal_btn,
        ):

            cal_row.addWidget(button)

        root.addLayout(cal_row)

        return page

    # ========================================================
    # MONITOR PAGE
    # ========================================================

    def _build_monitor(self):

        page = QWidget()

        root = QVBoxLayout(page)

        grid = QGridLayout()

        self.monitor = {}

        for j, name in JOINT_NAMES.items():

            card = QGroupBox(
                f'J{j} · {name}'
            )

            layout = QVBoxLayout(card)

            angle = QLabel('—')

            angle.setProperty(
                'role',
                'monitorAngle',
            )

            label = QLabel('Offline')

            label.setWordWrap(True)

            label.setProperty(
                'role',
                'muted',
            )

            layout.addWidget(angle)

            layout.addWidget(label)

            self.monitor[j] = (
                angle,
                label,
            )

            grid.addWidget(
                card,
                (j - 1) // 3,
                (j - 1) % 3,
            )

        root.addLayout(
            grid,
            1,
        )

        self.monitor_refresh = self._button(
            'Refresh linked joints',
            self._refresh_all,
        )

        root.addWidget(
            self.monitor_refresh
        )

        return page

    # ========================================================
    # SERIAL TERMINAL
    # ========================================================

    def _build_terminal(self):

        box = QWidget()

        box.setMinimumHeight(150)

        layout = QVBoxLayout(box)

        layout.setContentsMargins(
            0, 2, 0, 0
        )

        layout.setSpacing(4)

        row = QHBoxLayout()

        heading = QLabel(
            'SERIAL TERMINAL'
        )

        heading.setProperty(
            'role',
            'terminalTitle',
        )

        row.addWidget(heading)

        row.addStretch()

        self.auto_refresh = QCheckBox(
            'Auto refresh'
        )

        self.auto_refresh.setChecked(False)

        self.interval = QComboBox()

        for ms in (
            500,
            1000,
            1500,
            2000,
            3000,
        ):

            self.interval.addItem(
                f'{ms} ms',
                ms,
            )

        self.interval.setCurrentIndex(2)

        self.hide_polling = QCheckBox(
            'Hide polling logs'
        )

        self.hide_polling.setChecked(True)

        self.auto_scroll = QCheckBox(
            'Auto scroll'
        )

        self.auto_scroll.setChecked(True)

        for widget in (
            self.auto_refresh,
            self.interval,
            self.hide_polling,
            self.auto_scroll,
        ):

            row.addWidget(widget)

        row.addWidget(
            self._button(
                'Clear',
                lambda:
                    self.terminal.clear(),
            )
        )

        row.addWidget(
            self._button(
                'Export',
                self._export,
            )
        )

        layout.addLayout(row)

        self.terminal = QPlainTextEdit()

        self.terminal.setReadOnly(True)

        self.terminal.setMinimumHeight(65)

        self.terminal.document().setMaximumBlockCount(
            4000
        )

        layout.addWidget(
            self.terminal,
            1,
        )

        row = QHBoxLayout()

        self.manual = QLineEdit()

        self.manual.setMaxLength(255)

        self.manual.setPlaceholderText(
            'Manual command, e.g. STATUS 1'
        )

        self.manual.returnPressed.connect(
            self._manual_send
        )

        row.addWidget(
            self.manual,
            1,
        )

        self.send_btn = self._button(
            'Send',
            self._manual_send,
        )

        row.addWidget(self.send_btn)

        layout.addLayout(row)

        return box

    # ========================================================
    # SERIAL CONNECTION
    # ========================================================

    def refresh_ports(self):

        selected = self.port_box.currentData()

        self.port_box.clear()

        try:

            for port, description in self.serial.ports():

                self.port_box.addItem(
                    f'{port} — {description}',
                    port,
                )

        except OSError as exc:

            self._log(
                'ERROR',
                str(exc),
            )

        index = self.port_box.findData(
            selected
        )

        if index >= 0:

            self.port_box.setCurrentIndex(
                index
            )

    def _toggle_connection(self):

        if self.connected:

            if not self._confirm_disconnect():
                return

            if self.sequence.active:

                self.sequence.abort(
                    'Disconnected by user. '
                    'Motion state unconfirmed.',
                    request_stop=False,
                )

            self.connect_btn.setEnabled(False)

            self.serial.disconnect_port()

            return

        port = self.port_box.currentData()

        if not port:

            self._log(
                'WARN',
                'No serial port selected.',
            )

            return

        if self.serial.connect_port(
            port,
            921600,
        ):

            self.connect_btn.setEnabled(False)

            self.connection_label.setText(
                'Opening port…'
            )

        else:

            self._log(
                'WARN',
                'Serial worker is busy.',
            )

    def _reset_session(self):

        if self.sequence.active:

            self.sequence.abort(
                'Session reset. Sequence cancelled.',
                request_stop=False,
            )

        self.ready = False

        self.protocol_fault = False

        self.pending = None

        self.stops.clear()

        self.need_status.clear()

        self.need_config.clear()

        self.pending_apply.clear()

        self.tracking.clear()

        self.status_seen.clear()

        self.configs.clear()

        self.states = {
            j: JointState()
            for j in JOINT_NAMES
        }

        self.next_poll = 0.0

        self.poll_cursor = 0

    def _on_connection(self, connected, port):

        self.connected = connected

        self._reset_session()

        self.connect_btn.setText(
            'Disconnect'
            if connected
            else 'Connect'
        )

        self.connect_btn.setEnabled(
            connected
            or not self.serial.isRunning()
        )

        self._log(
            'INFO',
            f'Port opened: {port}'
            if connected
            else f'Port closed: {port}',
        )

        if connected:

            self.timer.start()

            self._request('PING')

        else:

            self.timer.stop()

        self._render()

    def _on_thread_finished(self):

        if not self.connected:

            self.connect_btn.setEnabled(True)

    def _on_failure(self, message):

        if self.sequence.active:

            self.sequence.abort(
                'Serial connection failed. '
                'Motion state unconfirmed.',
                request_stop=False,
            )

        self._log(
            'ERROR',
            message,
        )

        self.ready = False

        self.status_seen.clear()

        self._render()

    # ========================================================
    # COMMAND REQUEST
    # ========================================================

    def _busy(self):

        return (
            self.pending is not None
            or bool(self.stops)
        )

    def _request(
        self,
        verb,
        joint=None,
        *values,
        quiet=False,
        reload=False,
        sequence=False,
    ):

        # Only sequence engine owns motion commands
        # while an automatic sequence is active.
        if self.sequence.active:

            if not sequence and verb != 'STATUS':
                return False

        if sequence and not self.sequence.active:
            return False

        # One normal request at a time.
        if (
            not self.connected
            or self.protocol_fault
            or self._busy()
        ):
            return False

        if (
            verb not in ('PING', 'HELP')
            and not self.ready
        ):
            return False

        if (
            joint is not None
            and joint not in LINKED_JOINTS
        ):

            self._log(
                'WARN',
                f'J{joint} is not linked.',
            )

            return False

        # Validate command length against MCU buffer.
        parts = [verb]

        if joint is not None:

            parts.append(str(joint))

        parts.extend(
            str(value)
            for value in values
        )

        command = ' '.join(parts)

        if len(command.encode('utf-8')) >= 256:

            self._log(
                'ERROR',
                'Command exceeds firmware buffer size.',
            )

            return False

        # Send command
        if verb == 'PING':

            sent = self.client.ping()

        elif verb == 'HELP':

            sent = self.serial.send(
                'HELP'
            )

        elif verb == 'GROUP':

            sent = self.serial.send(
                'GROUP '
                + ' '.join(
                    str(v)
                    for v in values
                )
            )

        else:

            sent = self.client.send(
                verb,
                joint,
                *values,
            )

        if not sent:

            self._log(
                'ERROR',
                'Command was not queued: '
                'serial unavailable.',
            )

            return False

        self.pending = Reply(
            verb=verb,
            joint=joint,
            values=tuple(
                str(v)
                for v in values
            ),
            quiet=quiet,
            reload=reload,
        )

        if verb == 'CONFIG' and reload:

            self.pending.draft_snapshot = dict(
                self.drafts[joint]
            )

        if verb == 'GROUP':

            for j in map(
                int,
                values[::2],
            ):

                self.status_seen.discard(j)

                self.tracking.add(j)

        elif verb in (
            MOTION_COMMANDS
            | CONFIG_COMMANDS
            | {'ZERO'}
        ):

            self.status_seen.discard(
                joint
            )

        if verb in CONFIG_COMMANDS:

            self.configs.pop(
                joint,
                None,
            )

        self._render()

        return True

    # ========================================================
    # STOP / ESTOP
    # ========================================================

    def _stop(self, verb, target):

        # Cancel automatic execution before issuing stop.
        if self.sequence.active:

            self.sequence.abort(
                f'Sequence cancelled by {verb}.',
                request_stop=False,
            )

            target = 'ALL'

        if not self.connected:

            self._log(
                'ERROR',
                'Cannot send STOP: disconnected.',
            )

            return False

        key = (
            verb,
            target,
        )

        if key in self.stops:
            return False

        if target == 'ALL':

            sent = self.client.stop_all(
                verb == 'ESTOP'
            )

        else:

            sent = self.client.send(
                verb,
                target,
            )

        if not sent:

            self._log(
                'ERROR',
                f'{verb} was not queued. '
                'Check the robot immediately.',
            )

            return False

        self.stops[key] = (
            monotonic() + TIMEOUT
        )

        affected = (
            LINKED_JOINTS
            if target == 'ALL'
            else (target,)
        )

        for j in affected:

            self.status_seen.discard(j)

            if verb == 'ESTOP':

                self.states[j].position_valid = False

                self.states[j].angle = None

            self.need_status.add(j)

        self._render()

        return True

    # ========================================================
    # SERIAL TRANSMIT / RECEIVE
    # ========================================================

    def _on_transmitted(self, command):

        pending = self.pending

        if (
            pending
            and pending.quiet
            and self.hide_polling.isChecked()
            and command == f'STATUS {pending.joint}'
        ):
            return

        self._log(
            'TX',
            command,
        )

    def _on_received(self, line):

        line = line.strip()

        if not line:
            return

        if line.startswith('[ERROR]'):

            kind = 'ERROR'

        elif line.startswith('[WARN]'):

            kind = 'WARN'

        elif line.startswith('[OK]'):

            kind = 'OK'

        else:

            kind = 'RX'

        # STOP / ESTOP have independent responses.
        stop = re.match(
            r'^\[(OK|ERROR)\] '
            r'(STOP|ESTOP) '
            r'(ALL|J[1-6])(?:\s|$)',
            line,
        )

        if stop:

            self._log(
                kind,
                line,
            )

            target = (
                'ALL'
                if stop[3] == 'ALL'
                else int(stop[3][1:])
            )

            self.stops.pop(
                (stop[2], target),
                None,
            )

            affected = (
                LINKED_JOINTS
                if target == 'ALL'
                else (target,)
            )

            for j in affected:

                self.status_seen.discard(j)

                self.need_status.add(j)

                self.tracking.add(j)

            self._dispatch()

            self._render()

            return

        # Firmware reset
        if (
            line.startswith('[OK] SML_ARM_READY')
            or line.startswith('[READY]')
        ):

            self._log(
                'INFO',
                line,
            )

            self._reset_session()

            self._request('PING')

            self._render()

            return

        pending = self.pending

        result = (
            pending.feed(line)
            if pending
            else None
        )

        hidden = bool(
            pending
            and pending.quiet
            and result is not None
            and self.hide_polling.isChecked()
        )

        if not hidden or kind == 'ERROR':

            self._log(
                kind,
                line,
            )

        # Position invalidation
        if line.startswith(
            '[WARN] POSITION_UNKNOWN J'
        ):

            try:

                j = int(
                    line.rsplit('J', 1)[1]
                )

                self.states[j].position_valid = False

                self.states[j].angle = None

            except (ValueError, KeyError):

                pass

        # Complete current normal request.
        if result in ('ok', 'error'):

            self.pending = None

            success = (
                result == 'ok'
            )

            self._complete(
                pending,
                success,
            )

            # Inform motion sequence after updating
            # the firmware state.
            self.sequence.on_reply(
                pending,
                success,
            )

            self._dispatch()

        self._render()

    # ========================================================
    # COMPLETE SERIAL REQUEST
    # ========================================================

    def _complete(self, request, success):

        j = request.joint

        # GROUP response
        if request.verb == 'GROUP':

            for axis in map(
                int,
                request.values[::2],
            ):

                self.status_seen.discard(axis)

                self.need_status.add(axis)

                self.tracking.add(axis)

            return

        # Failed command
        if not success:

            if j is not None:

                self.status_seen.discard(j)

                self.tracking.discard(j)

                if request.verb in (
                    MOTION_COMMANDS
                    | CONFIG_COMMANDS
                    | {'ZERO'}
                ):

                    self.need_status.add(j)

                if request.verb in CONFIG_COMMANDS:

                    self.need_config[j] = False

                if request.verb == 'CONFIG':

                    self.configs.pop(
                        j,
                        None,
                    )

            return

        try:

            # PING
            if request.verb == 'PING':

                if not self.ready:

                    self.ready = True

                    self.need_status.update(
                        LINKED_JOINTS
                    )

                    self.need_config.update({
                        i: True
                        for i in LINKED_JOINTS
                    })

                    if (
                        self.auto_apply_cal.isChecked()
                        and CALIBRATION_FILE.exists()
                    ):

                        loaded = (
                            self._load_calibration_from_file(
                                CALIBRATION_FILE,
                                apply_to_mcu=True,
                                quiet=False,
                            )
                        )

                        if loaded:

                            self._log(
                                'INFO',
                                'Auto-applying saved calibration '
                                f'from {CALIBRATION_FILE.name}...',
                            )

            # STATUS
            elif request.verb == 'STATUS':

                data = request.data

                state = self.states[j]

                angle = (
                    float(data['ANGLE'])
                    if data['POSITION_VALID'] == '1'
                    else None
                )

                if (
                    angle is not None
                    and not math.isfinite(angle)
                ):

                    raise ValueError(
                        'Invalid reported angle.'
                    )

                state.available = (
                    data['AVAILABLE'] == '1'
                )

                if not state.available:

                    self.need_config.pop(
                        j,
                        None,
                    )

                    self.configs.pop(
                        j,
                        None,
                    )

                state.running = (
                    data['RUNNING'] == '1'
                )

                state.position_valid = (
                    data['POSITION_VALID'] == '1'
                )

                state.angle = angle

                # Ignore stale status after STOP.
                if (
                    not self.stops
                    and j not in self.need_status
                ):

                    self.status_seen.add(j)

                    if state.running:

                        self.tracking.add(j)

                    else:

                        self.tracking.discard(j)

            # CONFIG
            elif request.verb == 'CONFIG':

                data = request.data

                for key in DEFAULTS:

                    if key == 'INVERT':

                        if data[key] not in ('0', '1'):

                            raise ValueError(
                                'Invalid invert.'
                            )

                    elif key == 'PPR':

                        numeric(
                            data[key],
                            True,
                        )

                    elif not math.isfinite(
                        float(data[key])
                    ):

                        raise ValueError(
                            'Invalid config value.'
                        )

                self.configs[j] = dict(data)

                if request.reload:

                    for key in tuple(
                        self.dirty[j]
                    ):

                        if (
                            self.drafts[j][key]
                            == request.draft_snapshot.get(key)
                        ):

                            self.dirty[j].discard(key)

                for key, value in data.items():

                    if key not in self.dirty[j]:

                        self.drafts[j][key] = value

                if j == self.selected_joint:

                    self._show_config()

            # ANGLE
            elif request.verb == 'ANGLE':

                angle = float(
                    request.data['ANGLE']
                )

                if not math.isfinite(angle):

                    raise ValueError(
                        'Invalid angle.'
                    )

                if (
                    j in self.status_seen
                    and self.states[j].position_valid
                ):

                    self.states[j].angle = angle

            # GOTO / JREL
            elif request.verb in MOTION_COMMANDS:

                self.tracking.add(j)

                self.need_status.add(j)

            # ZERO
            elif request.verb == 'ZERO':

                self.need_status.add(j)

            # Configuration update
            elif request.verb in CONFIG_COMMANDS:

                keys = (
                    ('MIN', 'MAX')
                    if request.verb == 'LIMIT'
                    else (request.verb,)
                )

                for key, value in zip(
                    keys,
                    request.values,
                ):

                    try:

                        same = (
                            float(self.drafts[j][key])
                            == float(value)
                        )

                    except ValueError:

                        same = False

                    if same:

                        self.dirty[j].discard(key)

                self.need_status.add(j)

                self.need_config[j] = False

        except (ValueError, KeyError, TypeError) as exc:

            self.status_seen.discard(j)

            self.configs.pop(
                j,
                None,
            )

            self.tracking.discard(j)

            self._log(
                'ERROR',
                f'Invalid {request.verb} response: {exc}',
            )

            if self.sequence.active:

                self.sequence.abort(
                    f'Invalid {request.verb} response.',
                    request_stop=True,
                )

    # ========================================================
    # COMMAND DISPATCH
    # ========================================================

    def _dispatch(self):

        if (
            not self.connected
            or not self.ready
            or self.protocol_fault
            or self._busy()
        ):
            return

        # STATUS readback has priority.
        if self.need_status:

            j = min(self.need_status)

            self.need_status.remove(j)

            if not self._request(
                'STATUS',
                j,
            ):

                self.need_status.add(j)

            return

        # Do not apply configuration during a sequence.
        if self.sequence.active:
            return

        # Calibration queue
        if self.pending_apply:

            while self.pending_apply:

                verb, j, args = (
                    self.pending_apply.popleft()
                )

                if (
                    j in LINKED_JOINTS
                    and self.states[j].available
                    and not self.states[j].running
                ):

                    sent = self._request(
                        verb,
                        j,
                        *args,
                    )

                    if not sent:

                        self.pending_apply.appendleft(
                            (verb, j, args)
                        )

                    return

                self._log(
                    'WARN',
                    f'Skipped {verb} for J{j}: '
                    'joint unavailable or busy.',
                )

        # Configuration readback
        if self.need_config:

            j = min(self.need_config)

            force = self.need_config.pop(j)

            if not self._request(
                'CONFIG',
                j,
                reload=force,
            ):

                self.need_config[j] = force

    # ========================================================
    # MAIN TIMER
    # ========================================================

    def _tick(self):

        now = monotonic()

        # Normal request timeout
        if (
            self.pending
            and now >= self.pending.deadline
        ):

            request = self.pending

            self.pending = None

            self.protocol_fault = True

            self.status_seen.clear()

            self.tracking.clear()

            self._log(
                'ERROR',
                f'{request.verb} response timed out. '
                'Reconnect before normal commands.',
            )

        # STOP timeout
        for key, deadline in list(
            self.stops.items()
        ):

            if now >= deadline:

                del self.stops[key]

                self.protocol_fault = True

                self.status_seen.clear()

                self._log(
                    'ERROR',
                    f'{key[0]} response timed out. '
                    'Motor state unconfirmed.',
                )

        # Process pending readbacks.
        self._dispatch()

        # Motion Sequence controls its own execution.
        if self.sequence.active:

            self.sequence.advance()

            self._render()

            return

        # Background status polling
        if (
            not self._busy()
            and self.connected
            and self.ready
            and not self.protocol_fault
            and now >= self.next_poll
        ):

            joints = sorted(
                self.tracking
                or (
                    set(LINKED_JOINTS)
                    if self.auto_refresh.isChecked()
                    else set()
                )
            )

            if joints:

                j = next(
                    (
                        axis
                        for axis in joints
                        if axis > self.poll_cursor
                    ),
                    joints[0],
                )

                self.poll_cursor = j

                self.next_poll = now + (
                    0.5
                    if self.tracking
                    else (
                        self.interval.currentData()
                        / 1000
                    )
                )

                self._request(
                    'STATUS',
                    j,
                    quiet=True,
                )

        self._render()

    # ========================================================
    # JOINT SELECTION
    # ========================================================

    def _select_joint(self, joint):

        if joint not in LINKED_JOINTS:
            return

        self.selected_joint = joint

        for j, button in self.joint_buttons.items():

            button.setChecked(
                j == joint
            )

        self._show_config()

        self._render()

    def _selected_multi_joints(self):

        return [
            j
            for j in LINKED_JOINTS
            if self.multi_selected[j].isChecked()
        ]

    def _select_multi_all(self, selected):

        if self.sequence.active:
            return

        for checkbox in self.multi_selected.values():

            checkbox.blockSignals(True)

            checkbox.setChecked(selected)

            checkbox.blockSignals(False)

        self._render()

    def _update_group_preview(self):

        if not hasattr(
            self,
            'group_preview',
        ):
            return

        selected = self._selected_multi_joints()

        if not selected:

            self.group_preview.setText(
                'No joint selected'
            )

            return

        args = []

        for j in selected:

            target = self.multi[j][1].text().strip()

            try:

                target = numeric(target)

            except ValueError:

                self.group_preview.setText(
                    f'J{j}: invalid target angle'
                )

                return

            args.extend([
                str(j),
                target,
            ])

        verb = (
            'GOTO'
            if len(selected) == 1
            else 'GROUP'
        )

        command = (
            verb
            + ' '
            + ' '.join(args)
        )

        self.group_preview.setText(
            command
        )

    def _add_multi_to_sequence(self):

        if self.sequence.active:
            return

        if not self._selected_multi_joints():

            self._log(
                'WARN',
                'Select at least one joint.',
            )

            return

        before = self.sequence.table.rowCount()

        self.sequence.import_targets()

        after = self.sequence.table.rowCount()

        if after > before:

            self.tabs.setCurrentWidget(
                self.sequence
            )

    # ========================================================
    # CONFIGURATION EDITOR
    # ========================================================

    def _edit_config(self, key, text):

        j = self.selected_joint

        self.drafts[j][key] = text

        self.dirty[j].add(key)

        self._render()

    def _show_config(self):

        data = self.drafts[
            self.selected_joint
        ]

        for key, edit in self.config_fields.items():

            if edit.text() != data[key]:

                edit.setText(
                    data[key]
                )

        self.invert.setChecked(
            data['INVERT'] == '1'
        )

    # ========================================================
    # MOTION VALIDATION
    # ========================================================

    def _can_operate(self, j):

        return (
            self.connected
            and self.ready
            and not self.protocol_fault
            and not self._busy()
            and not self.sequence.active
            and not self.pending_apply
            and j in LINKED_JOINTS
            and j in self.status_seen
            and self.states[j].available
            and not self.states[j].running
            and j not in self.tracking
        )

    def _can_move(self, j):

        return (
            self._can_operate(j)
            and self.states[j].position_valid
            and self.states[j].angle is not None
            and j in self.configs
        )

    def _validate_args(self, verb, values):

        count = (
            2
            if verb == 'LIMIT'
            else 1
        )

        if len(values) != count:

            raise ValueError(
                f'{verb} needs {count} value(s).'
            )

        if verb == 'INVERT':

            if values[0] not in ('0', '1'):

                raise ValueError(
                    'Invert must be 0 or 1.'
                )

            return tuple(values)

        args = tuple(
            numeric(
                str(value),
                verb == 'PPR',
            )
            for value in values
        )

        x = float(args[0])

        if (
            verb in ('GEAR', 'SPEED', 'ACCEL')
            and x <= 0
        ):

            raise ValueError(
                f'{verb} must be greater than zero.'
            )

        if verb == 'LINEAR' and x < 0:

            raise ValueError(
                'Linear acceleration cannot be negative.'
            )

        if verb == 'LIMIT':

            high = float(args[1])

            if not (
                x <= 0 <= high
                and x < high
            ):

                raise ValueError(
                    'Limits must be ordered and contain zero.'
                )

        return args

    # ========================================================
    # SINGLE-JOINT COMMANDS
    # ========================================================

    def _issue_values(self, verb, j, values):

        try:

            args = self._validate_args(
                verb,
                values,
            )

            if verb in MOTION_COMMANDS:

                if not self._can_move(j):

                    raise ValueError(
                        f'J{j}: read status/config and '
                        'establish a valid, idle joint first.'
                    )

                data = self.configs[j]

                target = float(args[0])

                if verb == 'JREL':

                    target += self.states[j].angle

                low = float(data['MIN'])

                high = float(data['MAX'])

                if not low <= target <= high:

                    raise ValueError(
                        f'J{j}: target is outside '
                        'the firmware angle limits.'
                    )

            elif not self._can_operate(j):

                raise ValueError(
                    'Read status and wait for '
                    'the joint to be idle first.'
                )

            return self._request(
                verb,
                j,
                *args,
            )

        except (
            ValueError,
            TypeError,
            KeyError,
        ) as exc:

            self._log(
                'WARN',
                str(exc),
            )

            return False

    def _move(self, verb, j, edit):

        return self._issue_values(
            verb,
            j,
            (edit.text(),),
        )

    # ========================================================
    # MULTI-JOINT COMMANDS
    # ========================================================

    def _validate_group(self, pairs):

        if not 2 <= len(pairs) <= 6:

            raise ValueError(
                'GROUP requires 2–6 joints.'
            )

        if len({
            j for j, _ in pairs
        }) != len(pairs):

            raise ValueError(
                'GROUP requires distinct joints.'
            )

        args = []

        for j, text in pairs:

            if (
                j not in LINKED_JOINTS
                or not self._can_move(j)
            ):

                raise ValueError(
                    f'J{j} must be available, idle '
                    'and have valid zero/config.'
                )

            value = numeric(text)

            data = self.configs[j]

            low = float(data['MIN'])

            high = float(data['MAX'])

            if not low <= float(value) <= high:

                raise ValueError(
                    f'J{j} target is outside '
                    'the firmware limits.'
                )

            args.extend([
                str(j),
                value,
            ])

        return args

    def _issue_group(self, pairs):

        try:

            args = self._validate_group(
                pairs
            )

            summary = ', '.join(
                f'J{j}: {value}°'
                for j, value in zip(
                    args[::2],
                    args[1::2],
                )
            )

            answer = QMessageBox.question(
                self,
                'Start group motion',
                summary
                + '\n\nIndependent profiles; verify '
                'the mechanism and clear the workspace.',
                QMessageBox.StandardButton.Yes
                | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )

            if answer != QMessageBox.StandardButton.Yes:
                return False

            # Revalidate after confirmation dialog.
            args = self._validate_group(
                pairs
            )

            return self._request(
                'GROUP',
                None,
                *args,
            )

        except (
            ValueError,
            TypeError,
            KeyError,
        ) as exc:

            self._log(
                'WARN',
                str(exc),
            )

            return False

    def _move_selected(self):

        if self.sequence.active:
            return False

        selected = self._selected_multi_joints()

        if not selected:

            self._log(
                'WARN',
                'Select at least one joint.',
            )

            return False

        # One joint: use GOTO.
        if len(selected) == 1:

            j = selected[0]

            return self._issue_values(
                'GOTO',
                j,
                (
                    self.multi[j][1].text(),
                ),
            )

        # Multiple joints: use GROUP.
        pairs = [
            (
                j,
                self.multi[j][1].text(),
            )
            for j in selected
        ]

        return self._issue_group(
            pairs
        )

    # ========================================================
    # JOG / ZERO / APPLY
    # ========================================================

    def _jog(self, sign):

        try:

            step = numeric(
                self.jog_step.text()
            )

            if float(step) <= 0:

                raise ValueError(
                    'Jog step must be positive.'
                )

            delta = (
                '-' if sign < 0 else ''
            ) + step.lstrip('+-')

            self._issue_values(
                'JREL',
                self.selected_joint,
                (delta,),
            )

        except ValueError as exc:

            self._log(
                'WARN',
                str(exc),
            )

    def _zero(self, j):

        if not self._can_operate(j):
            return False

        answer = QMessageBox.question(
            self,
            'Set software zero',
            f'Is J{j} at the known mechanical zero?\n\n'
            'This sets a coordinate only; '
            'it does not home the robot.',
            QMessageBox.StandardButton.Yes
            | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )

        if (
            answer == QMessageBox.StandardButton.Yes
            and self._can_operate(j)
        ):

            return self._request(
                'ZERO',
                j,
            )

        return False

    def _apply(self, verb):

        j = self.selected_joint

        if verb == 'INVERT':

            args = (
                '1'
                if self.invert.isChecked()
                else '0',
            )

        elif verb == 'LIMIT':

            args = (
                self.config_fields['MIN'].text(),
                self.config_fields['MAX'].text(),
            )

        else:

            args = (
                self.config_fields[verb].text(),
            )

        self._issue_values(
            verb,
            j,
            args,
        )

    # ========================================================
    # CALIBRATION MANAGEMENT
    # ========================================================

    def _validate_joint_draft(self, data):

        validated = {}

        for verb in (
            'PPR',
            'GEAR',
            'INVERT',
            'SPEED',
            'ACCEL',
            'LINEAR',
        ):

            validated[verb] = (
                self._validate_args(
                    verb,
                    (str(data[verb]),),
                )[0]
            )

        low, high = self._validate_args(
            'LIMIT',
            (
                str(data['MIN']),
                str(data['MAX']),
            ),
        )

        validated['MIN'] = low

        validated['MAX'] = high

        return validated

    def _save_calibration_to_path(self, path):

        if self.sequence.active:

            self._log(
                'WARN',
                'Cannot save calibration during a sequence.',
            )

            return False

        try:

            joints_data = {}

            for j in LINKED_JOINTS:

                joints_data[str(j)] = (
                    self._validate_joint_draft(
                        self.drafts[j]
                    )
                )

            payload = {
                'version': 1,
                'saved_at': (
                    datetime.now().isoformat(
                        timespec='seconds'
                    )
                ),
                'joints': joints_data,
            }

            Path(path).write_text(
                json.dumps(
                    payload,
                    indent=2,
                ) + '\n',
                encoding='utf-8',
            )

            self._log(
                'OK',
                f'Saved calibration for J1–J6 to {path}',
            )

            return True

        except (
            ValueError,
            KeyError,
            OSError,
        ) as exc:

            self._log(
                'ERROR',
                f'Failed to save calibration: {exc}',
            )

            return False

    def _save_calibration(self):

        self._save_calibration_to_path(
            CALIBRATION_FILE
        )

    def _save_calibration_as(self):

        if self.sequence.active:
            return

        path, _ = QFileDialog.getSaveFileName(
            self,
            'Save calibration profile',
            str(CALIBRATION_FILE),
            'JSON files (*.json)',
        )

        if path:

            self._save_calibration_to_path(
                path
            )

    def _load_calibration_from_file(
        self,
        path,
        apply_to_mcu=True,
        quiet=False,
    ):

        if (
            apply_to_mcu
            and self.sequence.active
        ):

            self._log(
                'WARN',
                'Cannot apply calibration during a sequence.',
            )

            return False

        file_path = Path(path)

        if not file_path.exists():

            if not quiet:

                self._log(
                    'WARN',
                    f'Calibration file not found: {file_path}',
                )

            return False

        try:

            payload = json.loads(
                file_path.read_text(
                    encoding='utf-8'
                )
            )

            joints = payload.get(
                'joints',
                {},
            )

            loaded = {}

            for j in LINKED_JOINTS:

                if str(j) not in joints:

                    raise ValueError(
                        f'Missing J{j} in calibration file.'
                    )

                loaded[j] = (
                    self._validate_joint_draft(
                        joints[str(j)]
                    )
                )

        except (
            OSError,
            ValueError,
            TypeError,
            KeyError,
            AttributeError,
        ) as exc:

            if not quiet:

                self._log(
                    'ERROR',
                    f'Invalid calibration file: {exc}',
                )

            return False

        for j, data in loaded.items():

            self.drafts[j] = data

            self.dirty[j].clear()

        self._show_config()

        if (
            apply_to_mcu
            and self.connected
            and self.ready
            and not self.protocol_fault
        ):

            self.pending_apply.clear()

            for j, data in loaded.items():

                for verb in (
                    'PPR',
                    'GEAR',
                    'INVERT',
                    'SPEED',
                    'ACCEL',
                    'LINEAR',
                ):

                    self.pending_apply.append(
                        (
                            verb,
                            j,
                            (data[verb],),
                        )
                    )

                self.pending_apply.append(
                    (
                        'LIMIT',
                        j,
                        (
                            data['MIN'],
                            data['MAX'],
                        ),
                    )
                )

                self.need_config[j] = True

            self._dispatch()

        self._render()

        return True

    def _load_calibration_dialog(self):

        if self.sequence.active:
            return

        path, _ = QFileDialog.getOpenFileName(
            self,
            'Load calibration profile',
            str(CALIBRATION_FILE),
            'JSON files (*.json)',
        )

        if path:

            loaded = self._load_calibration_from_file(
                path,
                apply_to_mcu=True,
                quiet=False,
            )

            if loaded:

                self._log(
                    'INFO',
                    f'Loaded calibration from {path}.',
                )

    # ========================================================
    # STATUS REFRESH
    # ========================================================

    def _refresh_all(self):

        if self.sequence.active:
            return

        self.need_status.update(
            LINKED_JOINTS
        )

        self._dispatch()

    # ========================================================
    # MANUAL SERIAL COMMAND
    # ========================================================

    def _manual_send(self):

        parts = self.manual.text().strip().split()

        if not parts:
            return

        verb = parts[0].upper()

        if (
            self.sequence.active
            and verb not in ('STOP', 'ESTOP')
        ):

            self._log(
                'WARN',
                'Manual commands are locked during a sequence.',
            )

            return

        sent = False

        if (
            verb in ('PING', 'HELP')
            and len(parts) == 1
        ):

            sent = self._request(
                verb
            )

        elif verb == 'GROUP':

            valid = (
                5 <= len(parts) <= 13
                and len(parts) % 2 == 1
                and all(
                    x.isdigit()
                    for x in parts[1::2]
                )
            )

            if valid:

                pairs = [
                    (
                        int(j),
                        value,
                    )
                    for j, value in zip(
                        parts[1::2],
                        parts[2::2],
                    )
                ]

                sent = self._issue_group(
                    pairs
                )

            else:

                self._log(
                    'WARN',
                    'Use GROUP <id> <angle> '
                    '<id> <angle> ...',
                )

        elif (
            verb in ('STOP', 'ESTOP')
            and len(parts) == 2
            and parts[1].upper() == 'ALL'
        ):

            sent = self._stop(
                verb,
                'ALL',
            )

        elif (
            len(parts) >= 2
            and parts[1].isdigit()
            and int(parts[1]) in LINKED_JOINTS
        ):

            j = int(parts[1])

            if (
                verb in (
                    'STATUS',
                    'CONFIG',
                    'ANGLE',
                )
                and len(parts) == 2
            ):

                sent = self._request(
                    verb,
                    j,
                    reload=(verb == 'CONFIG'),
                )

            elif (
                verb == 'ZERO'
                and len(parts) == 2
            ):

                sent = self._zero(j)

            elif (
                verb in ('STOP', 'ESTOP')
                and len(parts) == 2
            ):

                sent = self._stop(
                    verb,
                    j,
                )

            elif verb in (
                MOTION_COMMANDS
                | CONFIG_COMMANDS
            ):

                sent = self._issue_values(
                    verb,
                    j,
                    tuple(parts[2:]),
                )

            else:

                self._log(
                    'WARN',
                    'Unsupported command or invalid syntax. '
                    'Use HELP.',
                )

        else:

            self._log(
                'WARN',
                'Invalid syntax or joint not linked. '
                'Use HELP.',
            )

        if sent:

            self.manual.clear()

    # ========================================================
    # JOINT STATUS DESCRIPTION
    # ========================================================

    def _describe(self, j):

        if j not in LINKED_JOINTS:

            return (
                'Not linked',
                '—',
            )

        if not self.connected:

            return (
                'Offline',
                '—',
            )

        if j not in self.status_seen:

            return (
                'Motion / status pending'
                if j in self.tracking
                else 'Status not confirmed',
                '—',
            )

        state = self.states[j]

        if not state.available:

            return (
                'Not available',
                '—',
            )

        description = (
            'Running'
            if state.running
            else 'Idle'
        )

        description += (
            ' · VALID'
            if state.position_valid
            else ' · UNKNOWN'
        )

        angle = (
            f'{state.angle:.4f}°'
            if (
                state.position_valid
                and state.angle is not None
            )
            else '—'
        )

        return description, angle

    @staticmethod
    def _tone(widget, tone):

        if widget.property('tone') != tone:

            widget.setProperty(
                'tone',
                tone,
            )

            widget.style().unpolish(
                widget
            )

            widget.style().polish(
                widget
            )

            widget.update()

    # ========================================================
    # RENDER UI STATE
    # ========================================================

    def _render(self):

        j = self.selected_joint

        sequence_active = self.sequence.active

        normal = (
            self.connected
            and self.ready
            and not self.protocol_fault
            and not self._busy()
            and not sequence_active
        )

        # Connection label
        if self.protocol_fault:

            connection_text = (
                'Reconnect required'
            )

        elif self.connected and self.ready:

            if sequence_active:

                connection_text = (
                    'Sequence running'
                )

            elif self.pending_apply:

                connection_text = (
                    'Applying calibration'
                )

            else:

                connection_text = (
                    'Firmware ready'
                )

        elif self.connected:

            connection_text = (
                'Port open / waiting for PONG'
            )

        else:

            connection_text = (
                'Disconnected'
            )

        self.connection_label.setText(
            connection_text
        )

        self._tone(
            self.connection_label,

            'error'
            if self.protocol_fault

            else 'good'
            if self.connected and self.ready

            else 'warn'
            if self.connected

            else '',
        )

        self.ping_btn.setEnabled(
            self.connected
            and not self.protocol_fault
            and not self._busy()
            and not sequence_active
        )

        self.ports_btn.setEnabled(
            not self.connected
        )

        self.port_box.setEnabled(
            not self.connected
        )

        # STOP / ESTOP
        for button in (
            self.stop_all_btn,
            self.estop_all_btn,
            self.stop_btn,
            self.estop_btn,
        ):

            button.setEnabled(
                self.connected
            )

        # Single-joint control
        for button in (
            self.move_btn,
            self.relative_btn,
            self.jog_minus,
            self.jog_plus,
        ):

            button.setEnabled(
                self._can_move(j)
            )

        self.zero_btn.setEnabled(
            self._can_operate(j)
        )

        # Configuration controls
        for button in self.config_buttons.values():

            button.setEnabled(
                self._can_operate(j)
            )

        for edit in self.config_fields.values():

            edit.setEnabled(
                not sequence_active
            )

        self.invert.setEnabled(
            not sequence_active
        )

        for button in (
            self.load_cal_btn,
            self.save_cal_btn,
            self.save_cal_as_btn,
        ):

            button.setEnabled(
                not sequence_active
            )

        self.auto_apply_cal.setEnabled(
            not sequence_active
        )

        for button in (
            self.read_status,
            self.read_config,
            self.reload_btn,
            self.multi_refresh,
            self.monitor_refresh,
        ):

            button.setEnabled(normal)

        # Manual terminal
        self.send_btn.setEnabled(
            self.connected
            and not sequence_active
        )

        self.manual.setEnabled(
            self.connected
            and not sequence_active
        )

        # Current joint
        state, angle = self._describe(j)

        self.state_label.setText(
            f'J{j} · {state}'
        )

        self._tone(
            self.state_label,

            'good'
            if state == 'Idle · VALID'

            else 'warn'
            if self.connected

            else '',
        )

        self.angle_label.setText(angle)

        # Gauge
        limits = None

        if j in self.configs:

            try:

                low = float(
                    self.configs[j]['MIN']
                )

                high = float(
                    self.configs[j]['MAX']
                )

                if (
                    math.isfinite(low)
                    and math.isfinite(high)
                    and low < high
                ):

                    limits = (
                        low,
                        high,
                    )

            except (KeyError, ValueError):

                pass

        estimate = (
            self.states[j].angle
            if angle != '—'
            else None
        )

        self.gauge.set_data(
            estimate,
            limits,
        )

        self.config_note.setText(
            f'J{j} · '
            + (
                'Firmware config read'
                if j in self.configs
                else 'Local values — not confirmed by firmware'
            )
            + (
                ' · Unapplied edits'
                if self.dirty[j]
                else ''
            )
        )

        # Multi-joint control
        selected = self._selected_multi_joints()

        can_move_group = (
            bool(selected)
            and not sequence_active
            and all(
                self._can_move(i)
                for i in selected
            )
        )

        self.group_btn.setEnabled(
            can_move_group
        )

        self.group_btn.setText(
            f'Move Selected ({len(selected)})'
        )

        self.select_all_btn.setEnabled(
            not sequence_active
        )

        self.clear_selection_btn.setEnabled(
            not sequence_active
        )

        self.add_sequence_btn.setEnabled(
            bool(selected)
            and not sequence_active
        )

        # Explain why group movement is blocked.
        blocked = [
            i
            for i in selected
            if not self._can_move(i)
        ]

        if blocked:

            self.group_btn.setToolTip(
                'Not ready: '
                + ', '.join(
                    f'J{i}'
                    for i in blocked
                )
            )

        else:

            self.group_btn.setToolTip(
                'Move selected joints using '
                'absolute target angles.'
            )

        for i, (
            angle_label,
            target,
            state_label,
            move_button,
        ) in self.multi.items():

            description, value = (
                self._describe(i)
            )

            angle_label.setText(value)

            state_label.setText(
                description
            )

            target.setEnabled(
                i in LINKED_JOINTS
                and not sequence_active
            )

            self.multi_selected[i].setEnabled(
                not sequence_active
            )

            move_button.setEnabled(
                self._can_move(i)
            )

            self._tone(
                state_label,

                'good'
                if description == 'Idle · VALID'

                else 'warn'
                if self.connected

                else '',
            )

            # Monitor
            self.monitor[i][0].setText(
                value
            )

            self.monitor[i][1].setText(
                description
            )

            self._tone(
                self.monitor[i][1],

                'good'
                if description == 'Idle · VALID'

                else 'warn'
                if (
                    i in LINKED_JOINTS
                    and self.connected
                )

                else '',
            )

        self._update_group_preview()

        # Motion Sequence
        self.sequence.refresh()

    # ========================================================
    # SERIAL LOG
    # ========================================================

    def _log(self, kind, message):

        colors = LOG_COLORS

        stamp = datetime.now().strftime(
            '%H:%M:%S.%f'
        )[:-3]

        scrollbar = (
            self.terminal.verticalScrollBar()
        )

        previous = scrollbar.value()

        cursor = QTextCursor(
            self.terminal.document()
        )

        cursor.movePosition(
            QTextCursor.MoveOperation.End
        )

        fmt = QTextCharFormat()

        fmt.setForeground(
            QColor(
                colors.get(
                    kind,
                    LOG_COLORS['RX'],
                )
            )
        )

        cursor.insertText(
            f'[{stamp}] {kind:<5} {message}\n',
            fmt,
        )

        if self.auto_scroll.isChecked():

            self.terminal.setTextCursor(
                cursor
            )

            self.terminal.ensureCursorVisible()

        else:

            scrollbar.setValue(
                previous
            )

    def _export(self):

        path, _ = QFileDialog.getSaveFileName(
            self,
            'Export terminal log',
            'sml_arm_log.txt',
            'Text files (*.txt)',
        )

        if not path:
            return

        try:

            Path(path).write_text(
                self.terminal.toPlainText(),
                encoding='utf-8',
            )

        except OSError as exc:

            self._log(
                'ERROR',
                str(exc),
            )

    # ========================================================
    # APPLICATION CLOSE
    # ========================================================

    def _confirm_disconnect(self):

        motion_active = (
            self.sequence.active
            or self.protocol_fault
            or self.tracking
            or self.stops
            or any(
                state.running
                for state in self.states.values()
            )
            or (
                self.pending
                and self.pending.verb
                in MOTION_COMMANDS | {'GROUP'}
            )
        )

        if (
            self.connected
            and motion_active
        ):

            answer = QMessageBox.question(
                self,
                'Motion may be active',
                'Disconnecting does not stop the robot.\n\n'
                'Verify that the mechanism is safe '
                'before disconnecting.',
                QMessageBox.StandardButton.Yes
                | QMessageBox.StandardButton.No,
                QMessageBox.StandardButton.No,
            )

            return (
                answer
                == QMessageBox.StandardButton.Yes
            )

        return True

    def closeEvent(self, event):

        if not self._confirm_disconnect():

            event.ignore()

            return

        if self.sequence.active:

            self.sequence.abort(
                'Application closed. Sequence cancelled.',
                request_stop=False,
            )

        self.timer.stop()

        self.serial.disconnect_port()

        if (
            self.serial.isRunning()
            and not self.serial.wait(2000)
        ):
            self._log(
                'ERROR',
                'Serial worker did not close yet.',
            )
            event.ignore()
            return
        event.accept()
