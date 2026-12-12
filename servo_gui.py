# -*- coding: utf-8 -*-
"""
宇树 J288 / S288 无刷数字舵机上位机
====================================
两个独立页面：
  【操舵装置】手动阻尼操舵 / 自动舵角复现 / 外力碰撞释放 / 一键置零
  【车钟装置】虚拟弹性势阱挡位力觉模拟（挡位表可配置、刚度/阻尼/速度可调）、
             挡位指令自动复现、外力碰撞释放
连接设置（串口/波特率/地址）为两页共享。
默认参数：COM15 / 6000000 / 电机地址 1
运行：python servo_gui.py
"""

import math
import sys

from PyQt5.QtCore import Qt, QObject, pyqtSignal, QRectF
from PyQt5.QtGui import QColor, QFont, QPen, QBrush, QPainter
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QGroupBox, QLabel, QPushButton, QSlider, QLineEdit, QComboBox, QSpinBox,
    QDoubleSpinBox, QCheckBox, QButtonGroup, QMessageBox, QStatusBar,
    QTabWidget,
)
from serial.tools import list_ports

from servo_protocol import (
    ServoWorker, MODE_MANUAL, MODE_AUTO, MODE_TELEGRAPH,
)
from experiment_tab import ExperimentTab

STYLE = """
QMainWindow, QWidget { background: #f4f6fa; font-size: 13px; color:#1f2937; }
QGroupBox {
    background:#ffffff; border:1px solid #d9dee8; border-radius:10px;
    margin-top:14px; padding:10px; font-weight:bold;
}
QGroupBox::title { subcontrol-origin: margin; left:12px; padding:0 4px; color:#2563eb; }
QPushButton {
    background:#e8eefc; border:1px solid #c3d2f2; border-radius:8px;
    padding:7px 12px; font-weight:bold;
}
QPushButton:hover { background:#d6e2fb; }
QPushButton:checked { background:#2563eb; color:white; border-color:#1d4ed8; }
QPushButton#estop { background:#fee2e2; border-color:#fca5a5; color:#b91c1c; }
QPushButton#estop:hover { background:#fecaca; }
QPushButton#go { background:#16a34a; color:white; border-color:#15803d; }
QPushButton#go:hover { background:#22c55e; }
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox {
    background:white; border:1px solid #c9d2e0; border-radius:6px; padding:5px;
}
QTabBar::tab {
    background:#e8eefc; border:1px solid #c3d2f2; border-bottom:none;
    padding:8px 26px; margin-right:4px; border-top-left-radius:8px;
    border-top-right-radius:8px; font-weight:bold;
}
QTabBar::tab:selected { background:#2563eb; color:white; }
QSlider::groove:horizontal { height:6px; background:#dbe3f0; border-radius:3px; }
QSlider::sub-page:horizontal { background:#2563eb; border-radius:3px; }
QSlider::handle:horizontal {
    background:white; border:2px solid #2563eb; width:14px;
    margin:-7px 0; border-radius:9px;
}
QSlider:disabled::sub-page:horizontal { background:#b9c3d4; }
QSlider:disabled::handle:horizontal { border-color:#9aa7bd; }
"""


# ----------------------------------------------------------------------------
# 舵角表盘
# ----------------------------------------------------------------------------
class AngleDial(QWidget):
    def __init__(self):
        super().__init__()
        self._angle = 0.0
        self.setMinimumSize(240, 240)

    def set_angle(self, deg: float):
        self._angle = deg
        self.update()

    def paintEvent(self, _ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        side = min(w, h) - 16
        rect = QRectF((w - side) / 2, (h - side) / 2, side, side)

        p.setPen(QPen(QColor('#d9dee8'), 2))
        p.setBrush(QBrush(QColor('#ffffff')))
        p.drawEllipse(rect)

        cx, cy, r = rect.center().x(), rect.center().y(), side / 2 - 6

        # 刻度
        for i in range(72):
            a = math.radians(i * 5 - 90)
            major = (i % 18 == 0)
            mid = (i % 6 == 0)
            r1 = r - (14 if major else 8 if mid else 5)
            p.setPen(QPen(QColor('#1f2937' if major else '#9aa7bd'),
                          2 if major else 1))
            p.drawLine(int(cx + r1 * math.cos(a)), int(cy + r1 * math.sin(a)),
                       int(cx + r * math.cos(a)), int(cy + r * math.sin(a)))

        # 数字 0/90/180/270
        p.setPen(QColor('#374151'))
        f = QFont()
        f.setPointSize(10)
        f.setBold(True)
        p.setFont(f)
        for txt, deg in (('0', 0), ('90', 90), ('180', 180), ('270', 270)):
            a = math.radians(deg - 90)
            rr = r - 30
            p.drawText(int(cx + rr * math.cos(a)) - 14,
                       int(cy + rr * math.sin(a)) - 8, 28, 16,
                       Qt.AlignCenter, txt)

        # 指针
        a = math.radians(self._angle - 90)
        p.setPen(QPen(QColor('#2563eb'), 4, Qt.SolidLine, Qt.RoundCap))
        p.drawLine(int(cx), int(cy),
                   int(cx + (r - 26) * math.cos(a)),
                   int(cy + (r - 26) * math.sin(a)))
        p.setBrush(QBrush(QColor('#2563eb')))
        p.setPen(Qt.NoPen)
        p.drawEllipse(QRectF(cx - 7, cy - 7, 14, 14))

        # 中心数字
        p.setPen(QColor('#111827'))
        f.setPointSize(20)
        p.setFont(f)
        p.drawText(QRectF(cx - 70, cy + 28, 140, 34),
                   Qt.AlignCenter, '%.1f°' % self._angle)


# ----------------------------------------------------------------------------
# 车钟挡位手柄指示条（竖直滑槽 + 挡位刻度）
# ----------------------------------------------------------------------------
class TelegraphLever(QWidget):
    def __init__(self):
        super().__init__()
        self._angle = 0.0
        self._gears = [-60.0, -40.0, -20.0, 0.0, 20.0, 40.0, 60.0]
        self._held = None
        self.setMinimumSize(250, 430)

    def set_state(self, angle_deg, gears_deg, held_idx):
        self._angle = float(angle_deg)
        if gears_deg:
            self._gears = list(gears_deg)
        self._held = held_idx
        self.update()

    def _y_of(self, deg, top, bottom):
        gmin, gmax = self._gears[0], self._gears[-1]
        if gmax == gmin:
            return (top + bottom) / 2
        # 角度越大（前进）越靠上
        k = (deg - gmin) / (gmax - gmin)
        k = min(1.0, max(0.0, k))
        return bottom - k * (bottom - top)

    def paintEvent(self, _ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        cx = w / 2 - 30
        top, bottom = 34.0, h - 34.0
        slot_w = 26.0

        # 滑槽
        p.setPen(QPen(QColor('#c9d2e0'), 1))
        p.setBrush(QBrush(QColor('#eef2f8')))
        p.drawRoundedRect(QRectF(cx - slot_w / 2, top, slot_w, bottom - top),
                          8, 8)

        f = QFont()
        f.setPointSize(9)
        p.setFont(f)

        # 挡位刻度与名称
        for i, g in enumerate(self._gears):
            y = self._y_of(g, top, bottom)
            held = (i == self._held)
            color = QColor('#2563eb') if held else QColor('#6b7280')
            p.setPen(QPen(color, 3 if held else 2))
            p.drawLine(int(cx - slot_w / 2 - 8), int(y),
                       int(cx - slot_w / 2), int(y))
            # 挡名
            p.setPen(color)
            f2 = QFont()
            f2.setPointSize(10 if held else 9)
            f2.setBold(held)
            p.setFont(f2)
            p.drawText(int(cx + slot_w / 2 + 8), int(y) - 9, 110, 18,
                       Qt.AlignLeft, gear_display_name(i, len(self._gears)))
            # 角度
            p.setPen(QColor('#9aa7bd'))
            f3 = QFont()
            f3.setPointSize(8)
            p.setFont(f3)
            p.drawText(int(cx - slot_w / 2 - 52), int(y) - 8, 40, 16,
                       Qt.AlignRight, '%+.0f°' % g if g else '0°')

        # 前进 / 倒车 标注
        p.setPen(QColor('#15803d'))
        f4 = QFont()
        f4.setPointSize(9)
        f4.setBold(True)
        p.setFont(f4)
        p.drawText(int(cx - 70), int(top) - 22, 60, 16, Qt.AlignCenter, '前进')
        p.setPen(QColor('#b91c1c'))
        p.drawText(int(cx - 70), int(bottom) + 8, 60, 16, Qt.AlignCenter, '倒车')

        # 手柄（当前角度位置）
        y = self._y_of(self._angle, top, bottom)
        p.setPen(Qt.NoPen)
        p.setBrush(QBrush(QColor('#dc2626')))
        p.drawRoundedRect(QRectF(cx - slot_w / 2 - 14, y - 7,
                                 slot_w + 28, 14), 5, 5)
        p.setBrush(QBrush(QColor('#ffffff')))
        p.drawEllipse(QRectF(cx - 4, y - 4, 8, 8))


def gear_display_name(i: int, n: int) -> str:
    """由对称挡位索引生成挡名：中心为停车，向两侧依次 慢速/半速/全速。"""
    c = (n - 1) // 2
    d = i - c
    if d == 0:
        return '停车'
    rank_word = {1: '慢速', 2: '半速', 3: '全速'}
    word = rank_word.get(abs(d), '%d挡' % abs(d))
    return ('前进' if d > 0 else '倒车') + word


def parse_gear_text(text: str, n: int):
    """
    解析用户输入的挡位，返回挡位索引(0~n-1)，无法识别返回 None。
    支持：
      * 级别数字：0=停车，正数=前进第N挡，负数=倒车第N挡（如 -1 倒车慢速、2 前进半速）
      * 序号数字：1~n 直接表示第几个挡
      * 中文挡名：停车 / 前进慢速 / 倒车半速 / 前进全速 等（含"停/前/进/倒/慢/半/全"）
    """
    s = str(text).strip().lower().replace(' ', '')
    if not s:
        return None
    c = (n - 1) // 2
    max_rank = c

    # 数字输入
    try:
        x = int(float(s))
    except ValueError:
        x = None
    if x is not None:
        # 级别（-max_rank ~ +max_rank）
        if -max_rank <= x <= max_rank:
            return c + x
        # 序号（1~n）
        if 1 <= x <= n:
            return x - 1
        return None

    # 中文挡名
    if '停' in s or s in ('stop', '0'):
        return c
    direction = 0
    if '倒' in s or '后' in s or 'astern' in s or 'back' in s:
        direction = -1
    elif '前' in s or '进' in s or 'ahead' in s:
        direction = 1
    rank = 0
    if '慢' in s or 'slow' in s:
        rank = 1
    elif '半' in s or 'half' in s:
        rank = 2
    elif '全' in s or '快' in s or 'full' in s or 'fast' in s:
        rank = 3
    if rank == 0:
        return None
    if direction == 0:
        direction = 1   # 只写"半速"时默认前进
    if rank > max_rank:
        return None
    return c + direction * rank


# ----------------------------------------------------------------------------
# 跨线程信号桥
# ----------------------------------------------------------------------------
class Bridge(QObject):
    telemetry = pyqtSignal(dict)
    error = pyqtSignal(str)


# ----------------------------------------------------------------------------
# 主窗口
# ----------------------------------------------------------------------------
class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('宇树 J288 / S288 舵/车钟上位机')
        self.resize(960, 720)
        self.worker = None
        self.bridge = Bridge()
        self.bridge.telemetry.connect(self.on_telemetry)
        self.bridge.error.connect(self.show_error)

        self._ui_busy = False
        # 车钟挡位表（度，相对零点）
        self.tg_gears = [-60.0, -40.0, -20.0, 0.0, 20.0, 40.0, 60.0]
        self.tg_gear_buttons = []

        self._build_ui()
        self.set_connected_ui(False)

    # ---------------- UI 构建 ----------------
    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        # ===== 连接区（两页共享） =====
        gb_conn = QGroupBox('连接设置')
        g = QGridLayout(gb_conn)
        g.addWidget(QLabel('串口'), 0, 0)
        self.cb_port = QComboBox()
        self.cb_port.setEditable(True)
        self.cb_port.setCurrentText('COM15')
        g.addWidget(self.cb_port, 0, 1)
        btn_refresh = QPushButton('刷新')
        btn_refresh.clicked.connect(self.refresh_ports)
        g.addWidget(btn_refresh, 0, 2)

        g.addWidget(QLabel('波特率'), 0, 3)
        self.cb_baud = QComboBox()
        self.cb_baud.setEditable(True)
        self.cb_baud.addItems(['6000000', '4000000', '2000000', '115200'])
        g.addWidget(self.cb_baud, 0, 4)

        g.addWidget(QLabel('电机地址'), 0, 5)
        self.sp_id = QSpinBox()
        self.sp_id.setRange(0, 14)
        self.sp_id.setValue(1)
        g.addWidget(self.sp_id, 0, 6)

        self.btn_conn = QPushButton('连接')
        self.btn_conn.setObjectName('go')
        self.btn_conn.clicked.connect(self.toggle_connection)
        g.addWidget(self.btn_conn, 0, 7)

        self.lbl_conn = QLabel('● 未连接')
        self.lbl_conn.setStyleSheet('color:#dc2626; font-weight:bold;')
        g.addWidget(self.lbl_conn, 0, 8)
        root.addWidget(gb_conn)

        # ===== 两个独立页面 =====
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_rudder_tab(), '操舵装置')
        self.tabs.addTab(self._build_telegraph_tab(), '车钟装置')
        self.exp_tab = ExperimentTab(self)
        self.tabs.addTab(self.exp_tab, '实验采集')
        root.addWidget(self.tabs, 1)

        # 状态栏
        sb = QStatusBar()
        self.setStatusBar(sb)
        self.lbl_error = QLabel('就绪：连接后默认手动模式，可用手转动齿轮并读取角度')
        sb.addWidget(self.lbl_error, 1)

        self.refresh_ports()

    # ---------------- 操舵装置页面 ----------------
    def _build_rudder_tab(self):
        page = QWidget()
        mid = QHBoxLayout(page)

        # 左侧：表盘 + 遥测
        left = QVBoxLayout()
        gb_dial = QGroupBox('输出轴角度（度，上电默认手动模式，用手转动齿轮即可读数）')
        dv = QVBoxLayout(gb_dial)
        self.dial = AngleDial()
        dv.addWidget(self.dial, 0, Qt.AlignCenter)
        left.addWidget(gb_dial)

        gb_tel = QGroupBox('实时遥测')
        tg = QGridLayout(gb_tel)
        self.tel = {}
        items = [
            ('single', '单圈角度', '-- °'),
            ('total', '累计角度', '-- °'),
            ('speed', '输出转速', '-- °/s'),
            ('torque', '实际力矩', '-- N·m'),
            ('temp', '温度', '-- °C'),
            ('volt', '电压', '-- V'),
        ]
        for row, (key, name, val) in enumerate(items):
            tg.addWidget(QLabel(name), row, 0)
            lab = QLabel(val)
            lab.setStyleSheet('font-weight:bold;')
            tg.addWidget(lab, row, 1)
            self.tel[key] = lab
        left.addWidget(gb_tel)
        mid.addLayout(left, 1)

        # 右侧：控制
        right = QVBoxLayout()

        # 模式
        gb_mode = QGroupBox('工作模式')
        mh = QHBoxLayout(gb_mode)
        self.mode_group = QButtonGroup(self)
        self.mode_group.setExclusive(True)
        self.btn_manual = QPushButton('手动模式\n（用手转动齿轮）')
        self.btn_auto = QPushButton('自动模式\n（转到指定角度）')
        for b in (self.btn_manual, self.btn_auto):
            b.setCheckable(True)
            self.mode_group.addButton(b)
            mh.addWidget(b)
        self.btn_manual.setChecked(True)
        self.btn_manual.clicked.connect(lambda: self.switch_mode(MODE_MANUAL))
        self.btn_auto.clicked.connect(lambda: self.switch_mode(MODE_AUTO))
        self.btn_estop = QPushButton('急停')
        self.btn_estop.setObjectName('estop')
        self.btn_estop.clicked.connect(self.estop)
        mh.addWidget(self.btn_estop)
        right.addWidget(gb_mode)

        # 速度滑块
        gb_spd = QGroupBox('旋转速度')
        sl = QGridLayout(gb_spd)
        self.sld_spd = QSlider(Qt.Horizontal)
        self.sld_spd.setRange(0, 50)
        self.sld_spd.setSingleStep(5)
        self.sld_spd.setPageStep(5)
        self.sld_spd.setTickPosition(QSlider.TicksBelow)
        self.sld_spd.setTickInterval(5)
        self.sld_spd.setValue(10)
        self.sld_spd.valueChanged.connect(self._on_speed_changed)
        sl.addWidget(self.sld_spd, 0, 0)
        self.lbl_spd_val = QLabel('10 °/s')
        self.lbl_spd_val.setMinimumWidth(92)
        self.lbl_spd_val.setStyleSheet('font-weight:bold; color:#2563eb;')
        sl.addWidget(self.lbl_spd_val, 0, 1)
        sl.addWidget(QLabel('0'), 1, 0, Qt.AlignLeft)
        sl.addWidget(QLabel('50 °/s'), 1, 0, Qt.AlignRight)
        right.addWidget(gb_spd)

        # 外力/碰撞检测
        gb_col = QGroupBox('外力触发手动（自动模式下生效）')
        cl = QGridLayout(gb_col)
        self.chk_col = QCheckBox('开启')
        self.chk_col.setChecked(False)
        self.chk_col.toggled.connect(self._sync_collision)
        self.sp_col = QDoubleSpinBox()
        self.sp_col.setRange(0.05, 5.0)
        self.sp_col.setValue(0.5)
        self.sp_col.setSingleStep(0.05)
        self.sp_col.setSuffix(' N·m')
        self.sp_col.valueChanged.connect(self._sync_collision)
        cl.addWidget(self.chk_col, 0, 0)
        cl.addWidget(QLabel('力矩阈值'), 0, 1)
        cl.addWidget(self.sp_col, 0, 2)
        cl.addWidget(QLabel('自动模式中，若实际力矩超过阈值，立即释放为手动模式'),
                     1, 0, 1, 3)
        right.addWidget(gb_col)

        # 手动阻尼
        gb_dmp = QGroupBox('手动阻尼（手动模式下生效）')
        dl = QGridLayout(gb_dmp)
        self.sld_dmp = QSlider(Qt.Horizontal)
        self.sld_dmp.setRange(0, 100)   # 0 ~ 2.00 N·m/(rad/s)
        self.sld_dmp.setValue(0)
        self.sld_dmp.valueChanged.connect(self._on_damping_changed)
        dl.addWidget(self.sld_dmp, 0, 0)
        self.lbl_dmp_val = QLabel('0.00')
        self.lbl_dmp_val.setMinimumWidth(60)
        self.lbl_dmp_val.setStyleSheet('font-weight:bold; color:#2563eb;')
        dl.addWidget(self.lbl_dmp_val, 0, 1)
        dl.addWidget(QLabel('轻（自由）'), 1, 0, Qt.AlignLeft)
        dl.addWidget(QLabel('重（阻尼大）'), 1, 0, Qt.AlignRight)
        right.addWidget(gb_dmp)

        # 角度输入
        gb_ang = QGroupBox('目标角度（自动模式）')
        ag = QGridLayout(gb_ang)
        self.ed_angle = QLineEdit()
        self.ed_angle.setPlaceholderText('输入度数，如 90；+45 / -90 为相对转动')
        self.ed_angle.returnPressed.connect(self.go_angle)
        ag.addWidget(self.ed_angle, 0, 0, 1, 3)
        self.btn_go = QPushButton('转到该角度')
        self.btn_go.setObjectName('go')
        self.btn_go.clicked.connect(self.go_angle)
        ag.addWidget(self.btn_go, 0, 3)
        for i, deg in enumerate((-180, -90, 0, 90, 180)):
            b = QPushButton(('%+d°' % deg) if deg else '0°')
            b.clicked.connect(lambda _c, d=deg: self.goto_target(d, True))
            ag.addWidget(b, 1, i)
        self.btn_zero = QPushButton('一键置零（当前位置=0°）')
        self.btn_zero.setObjectName('go')
        self.btn_zero.clicked.connect(self.set_zero)
        ag.addWidget(self.btn_zero, 2, 0, 1, 4)
        self.lbl_goal = QLabel('目标：--')
        ag.addWidget(self.lbl_goal, 3, 0, 1, 4)
        right.addWidget(gb_ang)

        self.btn_reset = QPushButton('电机复位')
        self.btn_reset.setObjectName('estop')
        self.btn_reset.clicked.connect(self.reset_motor)
        right.addWidget(self.btn_reset)
        right.addStretch(1)
        mid.addLayout(right, 2)
        return page

    # ---------------- 车钟装置页面 ----------------
    def _build_telegraph_tab(self):
        page = QWidget()
        lay = QHBoxLayout(page)

        # 左侧：手柄指示 + 当前挡位 + 遥测
        left = QVBoxLayout()
        gb_lev = QGroupBox('车钟手柄位置（红色手柄=实际角度，蓝色=吸附挡位）')
        lv = QVBoxLayout(gb_lev)
        self.tg_lever = TelegraphLever()
        lv.addWidget(self.tg_lever, 0, Qt.AlignCenter)
        left.addWidget(gb_lev)

        self.lbl_tg_gear = QLabel('当前挡位：--')
        self.lbl_tg_gear.setStyleSheet(
            'font-size:18px; font-weight:bold; color:#2563eb;')
        self.lbl_tg_gear.setAlignment(Qt.AlignCenter)
        left.addWidget(self.lbl_tg_gear)

        gb_tgtel = QGroupBox('实时遥测')
        tg2 = QGridLayout(gb_tgtel)
        self.tg_tel = {}
        for row, (key, name, val) in enumerate([
            ('angle', '手柄角度', '-- °'),
            ('speed', '转动速度', '-- °/s'),
            ('torque', '实际力矩', '-- N·m'),
        ]):
            tg2.addWidget(QLabel(name), row, 0)
            lab = QLabel(val)
            lab.setStyleSheet('font-weight:bold;')
            tg2.addWidget(lab, row, 1)
            self.tg_tel[key] = lab
        left.addWidget(gb_tgtel)
        lay.addLayout(left, 1)

        # 右侧：车钟控制
        right = QVBoxLayout()

        gb_tmode = QGroupBox('车钟模式')
        tm = QHBoxLayout(gb_tmode)
        self.btn_tg_enter = QPushButton('进入车钟模式\n（挡位力觉生效）')
        self.btn_tg_enter.setCheckable(True)
        self.btn_tg_enter.toggled.connect(self._on_tg_enter_toggled)
        tm.addWidget(self.btn_tg_enter)
        self.btn_tg_release = QPushButton('释放为手动\n（自由转动）')
        self.btn_tg_release.clicked.connect(self.tg_release)
        tm.addWidget(self.btn_tg_release)
        right.addWidget(gb_tmode)

        # 挡位配置
        gb_cfg = QGroupBox('挡位配置（更换车钟机构后重新配置并置零）')
        cf = QGridLayout(gb_cfg)
        cf.addWidget(QLabel('挡位数'), 0, 0)
        self.sp_tgn = QSpinBox()
        self.sp_tgn.setRange(3, 11)
        self.sp_tgn.setSingleStep(2)   # 对称奇数挡
        self.sp_tgn.setValue(7)
        cf.addWidget(self.sp_tgn, 0, 1)
        cf.addWidget(QLabel('每挡角度'), 0, 2)
        self.sp_tgs = QDoubleSpinBox()
        self.sp_tgs.setRange(5.0, 90.0)
        self.sp_tgs.setSingleStep(5.0)
        self.sp_tgs.setValue(20.0)
        self.sp_tgs.setSuffix(' °')
        cf.addWidget(self.sp_tgs, 0, 3)
        self.btn_tg_apply = QPushButton('应用挡位表')
        self.btn_tg_apply.clicked.connect(self.tg_apply_config)
        cf.addWidget(self.btn_tg_apply, 0, 4)
        right.addWidget(gb_cfg)

        # 挡位指令按钮
        gb_gears = QGroupBox('车钟挡位（点击自动复现到该挡位；进入车钟模式后也可用手推动，越挡自动吸附）')
        gl = QVBoxLayout(gb_gears)
        self.gear_btn_host = QWidget()
        self.gear_btn_layout = QHBoxLayout(self.gear_btn_host)
        self.gear_btn_layout.setContentsMargins(0, 0, 0, 0)
        gl.addWidget(self.gear_btn_host)
        right.addWidget(gb_gears)
        self._rebuild_gear_buttons()

        # 输入挡位自动转挡
        gb_tgin = QGroupBox('自动转挡（输入挡位名称或级别，自动转到该挡位）')
        gi = QGridLayout(gb_tgin)
        self.ed_tg_gear = QLineEdit()
        self.ed_tg_gear.setPlaceholderText(
            '如：前进半速 / 倒车全速 / 停车；或级别 0、1、2、3、-1、-2、-3')
        self.ed_tg_gear.returnPressed.connect(self.tg_goto_gear)
        gi.addWidget(self.ed_tg_gear, 0, 0, 1, 3)
        self.btn_tg_goto = QPushButton('转到该挡位')
        self.btn_tg_goto.setObjectName('go')
        self.btn_tg_goto.clicked.connect(self.tg_goto_gear)
        gi.addWidget(self.btn_tg_goto, 0, 3)
        gi.addWidget(QLabel('级别：0=停车，正数=前进，负数=倒车（1慢速 2半速 3全速）'),
                     1, 0, 1, 4)
        right.addWidget(gb_tgin)

        # 挡位刚度
        gb_ke = QGroupBox('挡位刚度 K_e（越大挡位越"硬"，越挡越费力）')
        ke = QGridLayout(gb_ke)
        self.sld_tg_ke = QSlider(Qt.Horizontal)
        self.sld_tg_ke.setRange(0, 100)   # 0 ~ 10.0 N·m/rad
        self.sld_tg_ke.setValue(40)       # 默认 4.0
        self.sld_tg_ke.valueChanged.connect(self._on_tg_ke_changed)
        ke.addWidget(self.sld_tg_ke, 0, 0)
        self.lbl_tg_ke = QLabel('4.00')
        self.lbl_tg_ke.setMinimumWidth(60)
        self.lbl_tg_ke.setStyleSheet('font-weight:bold; color:#2563eb;')
        ke.addWidget(self.lbl_tg_ke, 0, 1)
        ke.addWidget(QLabel('软'), 1, 0, Qt.AlignLeft)
        ke.addWidget(QLabel('硬'), 1, 0, Qt.AlignRight)
        right.addWidget(gb_ke)

        # 挡位阻尼
        gb_kd = QGroupBox('挡位阻尼 K_d（抑制手柄在挡位附近振荡）')
        kd2 = QGridLayout(gb_kd)
        self.sld_tg_kd = QSlider(Qt.Horizontal)
        self.sld_tg_kd.setRange(0, 100)   # 0 ~ 2.00 N·m/(rad/s)
        self.sld_tg_kd.setValue(5)        # 默认 0.10
        self.sld_tg_kd.valueChanged.connect(self._on_tg_kd_changed)
        kd2.addWidget(self.sld_tg_kd, 0, 0)
        self.lbl_tg_kd = QLabel('0.10')
        self.lbl_tg_kd.setMinimumWidth(60)
        self.lbl_tg_kd.setStyleSheet('font-weight:bold; color:#2563eb;')
        kd2.addWidget(self.lbl_tg_kd, 0, 1)
        right.addWidget(gb_kd)

        # 复现速度（与操舵页共用同一速度参数，双向同步）
        gb_tspd = QGroupBox('挡位复现速度')
        ts = QGridLayout(gb_tspd)
        self.sld_tg_spd = QSlider(Qt.Horizontal)
        self.sld_tg_spd.setRange(0, 50)
        self.sld_tg_spd.setSingleStep(5)
        self.sld_tg_spd.setPageStep(5)
        self.sld_tg_spd.setTickPosition(QSlider.TicksBelow)
        self.sld_tg_spd.setTickInterval(5)
        self.sld_tg_spd.setValue(10)
        self.sld_tg_spd.valueChanged.connect(self._on_speed_changed)
        ts.addWidget(self.sld_tg_spd, 0, 0)
        self.lbl_tg_spd = QLabel('10 °/s')
        self.lbl_tg_spd.setMinimumWidth(92)
        self.lbl_tg_spd.setStyleSheet('font-weight:bold; color:#2563eb;')
        ts.addWidget(self.lbl_tg_spd, 0, 1)
        ts.addWidget(QLabel('0'), 1, 0, Qt.AlignLeft)
        ts.addWidget(QLabel('50 °/s'), 1, 0, Qt.AlignRight)
        right.addWidget(gb_tspd)

        # 碰撞检测（与操舵页共用同一阈值参数）
        gb_tcol = QGroupBox('外力触发释放（车钟模式下生效）')
        tc = QGridLayout(gb_tcol)
        self.chk_tg_col = QCheckBox('开启')
        self.chk_tg_col.toggled.connect(self._on_tg_collision_ui)
        tc.addWidget(self.chk_tg_col, 0, 0)
        tc.addWidget(QLabel('力矩阈值'), 0, 1)
        self.sp_tg_col = QDoubleSpinBox()
        self.sp_tg_col.setRange(0.05, 5.0)
        self.sp_tg_col.setValue(0.5)
        self.sp_tg_col.setSingleStep(0.05)
        self.sp_tg_col.setSuffix(' N·m')
        self.sp_tg_col.valueChanged.connect(self._on_tg_collision_ui)
        tc.addWidget(self.sp_tg_col, 0, 2)
        tc.addWidget(QLabel('强推手柄超过阈值时，立即释放为手动模式'),
                     1, 0, 1, 3)
        right.addWidget(gb_tcol)

        self.btn_tg_zero = QPushButton('一键置零（车钟中位=0°）')
        self.btn_tg_zero.setObjectName('go')
        self.btn_tg_zero.clicked.connect(self.set_zero)
        right.addWidget(self.btn_tg_zero)
        right.addStretch(1)

        lay.addLayout(right, 2)
        return page

    def _rebuild_gear_buttons(self):
        # 清空旧按钮
        while self.gear_btn_layout.count():
            item = self.gear_btn_layout.takeAt(0)
            w = item.widget()
            if w is not None:
                w.deleteLater()
        self.tg_gear_buttons = []
        self.gear_btn_group = QButtonGroup(self)
        self.gear_btn_group.setExclusive(True)
        for i in range(len(self.tg_gears)):
            b = QPushButton(gear_display_name(i, len(self.tg_gears)))
            b.setCheckable(True)
            b.clicked.connect(lambda _c, idx=i: self.tg_command_gear(idx))
            self.gear_btn_group.addButton(b, i)
            self.gear_btn_layout.addWidget(b)
            self.tg_gear_buttons.append(b)

    # ---------------- 连接 ----------------
    def refresh_ports(self):
        cur = self.cb_port.currentText()
        self.cb_port.clear()
        ports = [p.device for p in list_ports.comports()]
        self.cb_port.addItems(ports)
        if cur:
            self.cb_port.setCurrentText(cur)

    def toggle_connection(self):
        if self.worker is not None:
            self.worker.shutdown()
            self.worker = None
            self.set_connected_ui(False)
            self.lbl_conn.setText('● 未连接')
            self.lbl_conn.setStyleSheet('color:#dc2626; font-weight:bold;')
            self.btn_conn.setText('连接')
            return

        port = self.cb_port.currentText().strip()
        try:
            baud = int(self.cb_baud.currentText().strip())
        except ValueError:
            QMessageBox.warning(self, '参数错误', '波特率必须是数字')
            return
        if not port:
            QMessageBox.warning(self, '参数错误', '请选择或输入串口号')
            return

        worker = ServoWorker()
        worker.on_telemetry = self.bridge.telemetry.emit
        worker.on_error = self.bridge.error.emit
        worker.set_timeout_en(True)
        worker.set_torque(0.0)
        worker.set_manual_kd(0.0)   # 手动模式固定完全自由（Kd=0）
        if not worker.open(port, baud, self.sp_id.value()):
            return
        self.worker = worker
        worker.set_speed_dps(self.sld_spd.value())
        worker.set_manual_kd(self.sld_dmp.value() / 100.0 * 2.0)
        # 车钟参数下发
        worker.set_telegraph_gears(self.tg_gears)
        worker.set_telegraph_stiffness(self.sld_tg_ke.value() / 100.0 * 10.0)
        worker.set_telegraph_damping(self.sld_tg_kd.value() / 100.0 * 2.0)
        self._sync_collision()
        self.set_connected_ui(True)
        self.lbl_conn.setText('● 已连接 %s @ %d' % (port, baud))
        self.lbl_conn.setStyleSheet('color:#16a34a; font-weight:bold;')
        self.btn_conn.setText('断开')
        self.switch_mode(MODE_MANUAL)

    def set_connected_ui(self, connected: bool):
        for w in (self.cb_port, self.cb_baud, self.sp_id):
            w.setEnabled(not connected)
        for w in (self.btn_manual, self.btn_auto,
                  self.sld_spd, self.ed_angle, self.btn_go, self.btn_zero,
                  self.chk_col, self.sp_col, self.sld_dmp,
                  self.btn_reset, self.btn_estop,
                  self.btn_tg_enter, self.btn_tg_release,
                  self.sld_tg_ke, self.sld_tg_kd, self.sld_tg_spd,
                  self.chk_tg_col, self.sp_tg_col, self.btn_tg_zero,
                  self.ed_tg_gear, self.btn_tg_goto):
            w.setEnabled(connected)
        for b in self.tg_gear_buttons:
            b.setEnabled(connected)

    # ---------------- 操舵模式 ----------------
    def switch_mode(self, mode: str):
        self._ui_busy = True
        self.btn_manual.setChecked(mode == MODE_MANUAL)
        self.btn_auto.setChecked(mode == MODE_AUTO)
        self.btn_tg_enter.blockSignals(True)
        self.btn_tg_enter.setChecked(mode == MODE_TELEGRAPH)
        self.btn_tg_enter.blockSignals(False)
        self._ui_busy = False
        if self.worker:
            self.worker.set_mode(mode)
        self.sld_dmp.setEnabled(self.worker is not None and mode == MODE_MANUAL)

    def estop(self):
        if self.worker:
            self.worker.set_torque(0.0)
            self.worker.set_mode(MODE_MANUAL)
        self.switch_mode(MODE_MANUAL)
        self.lbl_goal.setText('目标：--（已急停，进入手动模式）')

    def reset_motor(self):
        if not self.worker:
            return
        r = QMessageBox.question(
            self, '电机复位',
            '将发送复位命令，电机会重新初始化。确定继续？')
        if r == QMessageBox.Yes:
            self.worker.send_reset_motor()
            self.switch_mode(MODE_MANUAL)

    def set_zero(self):
        """一键置零：把当前位置设为角度零点（舵中位/车钟中位共用）。"""
        if not self.worker:
            return
        self.worker.set_zero()
        self.lbl_goal.setText('已置零：当前位置 = 0°')

    # ---------------- 滑块 / 阈值 ----------------
    def _on_speed_changed(self, v: int):
        # 两个页面的速度滑块互为镜像
        for sld, lab in ((self.sld_spd, self.lbl_spd_val),
                         (self.sld_tg_spd, self.lbl_tg_spd)):
            sld.blockSignals(True)
            sld.setValue(v)
            sld.blockSignals(False)
            lab.setText('%d °/s' % v)
        if self.worker:
            self.worker.set_speed_dps(v)

    def _on_damping_changed(self, v: int):
        kd = v / 100.0 * 2.0   # 0~100 -> 0.00~2.00 N·m/(rad/s)
        self.lbl_dmp_val.setText('%.2f' % kd)
        if self.worker:
            self.worker.set_manual_kd(kd)

    def _on_tg_ke_changed(self, v: int):
        ke = v / 100.0 * 10.0   # 0~100 -> 0.0~10.0 N·m/rad
        self.lbl_tg_ke.setText('%.2f' % ke)
        if self.worker:
            self.worker.set_telegraph_stiffness(ke)

    def _on_tg_kd_changed(self, v: int):
        kd = v / 100.0 * 2.0
        self.lbl_tg_kd.setText('%.2f' % kd)
        if self.worker:
            self.worker.set_telegraph_damping(kd)

    def _on_tg_collision_ui(self):
        # 车钟页碰撞控件 → 同步到操舵页（主控件）→ 统一写入 worker
        self.chk_col.blockSignals(True)
        self.sp_col.blockSignals(True)
        self.chk_col.setChecked(self.chk_tg_col.isChecked())
        self.sp_col.setValue(self.sp_tg_col.value())
        self.chk_col.blockSignals(False)
        self.sp_col.blockSignals(False)
        self._sync_collision()

    def _sync_collision(self):
        # 操舵页为主，镜像到车钟页，再写入 worker
        on = self.chk_col.isChecked()
        val = self.sp_col.value()
        self.chk_tg_col.blockSignals(True)
        self.sp_tg_col.blockSignals(True)
        self.chk_tg_col.setChecked(on)
        self.sp_tg_col.setValue(val)
        self.chk_tg_col.blockSignals(False)
        self.sp_tg_col.blockSignals(False)
        if self.worker:
            self.worker.set_collision_torque(val if on else 0.0)

    # ---------------- 舵角指令 ----------------
    def goto_target(self, deg: float, relative: bool):
        if not self.worker:
            return
        goal = self.worker.set_target_deg(deg, relative)
        self.switch_mode(MODE_AUTO)
        self.lbl_goal.setText('目标：%.1f°（按最短路径，速度 %d °/s）'
                              % (goal, self.sld_spd.value()))

    def go_angle(self):
        text = self.ed_angle.text().strip()
        if not text:
            return
        try:
            relative = text[0] in '+-'
            deg = float(text)
        except ValueError:
            QMessageBox.warning(self, '输入错误', '请输入角度数值（度），如 90 或 -45')
            return
        self.goto_target(deg, relative)

    # ---------------- 车钟 ----------------
    def tg_apply_config(self):
        n = self.sp_tgn.value()
        spacing = self.sp_tgs.value()
        c = (n - 1) / 2.0
        self.tg_gears = [(i - c) * spacing for i in range(n)]
        self._rebuild_gear_buttons()
        if self.worker:
            self.worker.set_telegraph_gears(self.tg_gears)
            for b in self.tg_gear_buttons:
                b.setEnabled(True)
        self.lbl_tg_gear.setText('当前挡位：--（挡位表已更新，共%d挡）' % n)

    def tg_command_gear(self, idx: int):
        if not self.worker:
            return
        self.worker.command_gear(idx)
        self.switch_mode(MODE_TELEGRAPH)

    def tg_goto_gear(self):
        """解析输入框中的挡位（名称或级别），自动转到该挡位。"""
        if not self.worker:
            return
        idx = parse_gear_text(self.ed_tg_gear.text(), len(self.tg_gears))
        if idx is None:
            QMessageBox.warning(
                self, '挡位无法识别',
                '请输入有效的挡位，如：停车、前进半速、倒车全速\n'
                '或级别数字：0（停车）、1/2/3（前进慢/半/全速）、'
                '-1/-2/-3（倒车慢/半/全速）')
            return
        self.worker.command_gear(idx)
        self.switch_mode(MODE_TELEGRAPH)
        self.lbl_tg_gear.setText('正在转挡：%s …'
                                 % gear_display_name(idx, len(self.tg_gears)))

    def _on_tg_enter_toggled(self, on: bool):
        if self._ui_busy or self.worker is None:
            return
        self.worker.set_mode(MODE_TELEGRAPH if on else MODE_MANUAL)

    def tg_release(self):
        if self.worker:
            self.worker.set_mode(MODE_MANUAL)
        self.switch_mode(MODE_MANUAL)

    # ---------------- 遥测 ----------------
    def on_telemetry(self, d: dict):
        m = d['mode']

        # 操舵页
        self.dial.set_angle(d['angle_360_deg'])
        self.tel['single'].setText('%.2f °' % d['angle_360_deg'])
        self.tel['total'].setText('%.2f °' % d['angle_total_deg'])
        self.tel['speed'].setText('%.1f °/s' % d['speed_dps'])
        self.tel['torque'].setText('%+.3f N·m' % d['torque_nm'])
        self.tel['temp'].setText('%d / %d °C' % (d['temp_c'], d['winding_c']))
        self.tel['volt'].setText('%.1f V' % d['voltage'])

        # 车钟页
        self.tg_tel['angle'].setText('%.2f °' % d['angle_total_deg'])
        self.tg_tel['speed'].setText('%.1f °/s' % d['speed_dps'])
        self.tg_tel['torque'].setText('%+.3f N·m' % d['torque_nm'])
        held = d.get('tg_held')
        gears = d.get('tg_gears') or self.tg_gears
        self.tg_lever.set_state(d['angle_total_deg'], gears, held)
        if held is not None and 0 <= held < len(gears):
            gear_name = gear_display_name(held, len(gears))
            self.lbl_tg_gear.setText('当前挡位：%s（%.0f°）'
                                     % (gear_name, gears[held]))
            if m == MODE_TELEGRAPH:
                if 0 <= held < len(self.tg_gear_buttons):
                    self.tg_gear_buttons[held].setChecked(True)
        else:
            self.lbl_tg_gear.setText('当前挡位：--')

        # 三模式按钮状态以 worker 为准（worker 可能因碰撞自行切手动）
        self._ui_busy = True
        self.btn_manual.setChecked(m == MODE_MANUAL)
        self.btn_auto.setChecked(m == MODE_AUTO)
        self.btn_tg_enter.blockSignals(True)
        self.btn_tg_enter.setChecked(m == MODE_TELEGRAPH)
        self.btn_tg_enter.blockSignals(False)
        self.sld_dmp.setEnabled(m == MODE_MANUAL)
        self._ui_busy = False

        # 碰撞触发提示
        if d.get('collision'):
            self.lbl_goal.setText('目标：--（外力触发，已释放为手动模式）')

        if d['error'] != 0:
            self.lbl_error.setText(
                '⚠ 电机故障码 MError=0x%08X，警告 ExFlag=%d；'
                '可尝试断电检查后使用「电机复位」'
                % (d['error'], d['warn']))
            self.lbl_error.setStyleSheet('color:#b91c1c; font-weight:bold;')
        elif d.get('collision'):
            self.lbl_error.setText(
                '外力触发：实际力矩 %.3f N·m 超过阈值，已释放为手动模式'
                % d['torque_nm'])
            self.lbl_error.setStyleSheet('color:#b45309; font-weight:bold;')
        elif d['timeout_flag']:
            self.lbl_error.setText('通信正常 · 模式:%s（正在清除超时保护…）' % m)
            self.lbl_error.setStyleSheet('color:#b45309;')
        else:
            mode_cn = {MODE_MANUAL: '手动', MODE_AUTO: '自动',
                       MODE_TELEGRAPH: '车钟'}.get(m, m)
            self.lbl_error.setText('通信正常 · 模式:%s' % mode_cn)
            self.lbl_error.setStyleSheet('color:#15803d;')

    def show_error(self, msg: str):
        self.lbl_error.setText(msg)
        self.lbl_error.setStyleSheet('color:#b91c1c; font-weight:bold;')

    def closeEvent(self, ev):
        if self.worker:
            self.worker.shutdown()
        ev.accept()


def main():
    app = QApplication(sys.argv)
    app.setStyleSheet(STYLE)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
