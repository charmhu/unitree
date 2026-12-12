# -*- coding: utf-8 -*-
"""
上位机「实验采集」标签页
========================
对应论文第4章舵工况四项实验：
  4.1 力矩反馈静态标定（力臂+标准砝码）
  4.2 舵角阶跃响应（自动激励）
  4.3 手动阻尼特性（分组 Kd）
  4.4 碰撞检测（多阈值多次）
所有产物写入 科研/实验数据/<实验名>_<时间戳>/：
  原始数据_100Hz.csv、事件打点.csv、指标表、300dpi PNG、指标汇总.txt
"""

import os
import math

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox, QLabel,
    QPushButton, QLineEdit, QSpinBox, QDoubleSpinBox, QCheckBox,
    QMessageBox, QScrollArea,
)

from servo_protocol import MODE_MANUAL, MODE_AUTO
import experiment_tools as et


def parse_float_list(text: str):
    out = []
    for part in str(text).replace('，', ',').split(','):
        part = part.strip()
        if part:
            out.append(float(part))
    return out


class ExperimentTab(QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win                 # 主窗口（提供 worker）
        self.busy = False
        self.abort_flag = False
        self._tmr = None

        # 标定向导状态
        self._cal_plan = []
        self._cal_idx = 0
        self._cal_pts = []
        self._cal_folder = None
        self._cal_L = 0.1

        outer = QVBoxLayout(self)
        top = QHBoxLayout()
        title = QLabel('论文实验采集（舵工况，4项）')
        title.setStyleSheet('font-size:15px; font-weight:bold; color:#2563eb;')
        top.addWidget(title)
        top.addStretch(1)
        self.lbl_run = QLabel('')
        self.lbl_run.setStyleSheet('color:#6b7280;')
        top.addWidget(self.lbl_run)
        btn_open = QPushButton('打开数据文件夹')
        btn_open.clicked.connect(self.open_folder)
        top.addWidget(btn_open)
        outer.addLayout(top)

        body = QWidget()
        grid = QGridLayout(body)
        grid.addWidget(self._build_cal(), 0, 0)
        grid.addWidget(self._build_step(), 0, 1)
        grid.addWidget(self._build_damping(), 1, 0)
        grid.addWidget(self._build_collision(), 1, 1)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(body)
        outer.addWidget(scroll, 1)

        self.lbl_global = QLabel('请先在顶部连接电机，再选择实验。每项实验自动建立独立数据文件夹。')
        self.lbl_global.setStyleSheet('color:#b45309; font-weight:bold;')
        outer.addWidget(self.lbl_global)

    # ------------------------------------------------------------------ UI
    def _build_cal(self):
        gb = QGroupBox('实验1 · 力矩反馈静态标定（预计20分钟，需力臂+砝码）')
        g = QGridLayout(gb)
        g.addWidget(QLabel('力臂长度(m)'), 0, 0)
        self.sp_cal_L = QDoubleSpinBox()
        self.sp_cal_L.setRange(0.01, 1.0)
        self.sp_cal_L.setDecimals(3)
        self.sp_cal_L.setSingleStep(0.01)
        self.sp_cal_L.setValue(0.10)
        g.addWidget(self.sp_cal_L, 0, 1)
        g.addWidget(QLabel('砝码质量(kg，逗号分隔)'), 1, 0)
        self.ed_cal_m = QLineEdit('0.05,0.10,0.20,0.30,0.50')
        g.addWidget(self.ed_cal_m, 1, 1)
        self.chk_cal_2d = QCheckBox('正反两个方向各做一遍')
        self.chk_cal_2d.setChecked(True)
        g.addWidget(self.chk_cal_2d, 2, 0, 1, 2)

        self.btn_cal_start = QPushButton('开始标定')
        self.btn_cal_start.setObjectName('go')
        self.btn_cal_start.clicked.connect(self.cal_start)
        g.addWidget(self.btn_cal_start, 2, 0)
        self.btn_cal_rec = QPushButton('记录该点')
        self.btn_cal_rec.setEnabled(False)
        self.btn_cal_rec.clicked.connect(self.cal_record)
        g.addWidget(self.btn_cal_rec, 2, 1)
        self.btn_cal_stop = QPushButton('终止')
        self.btn_cal_stop.setEnabled(False)
        self.btn_cal_stop.clicked.connect(self.abort_all)
        g.addWidget(self.btn_cal_stop, 2, 2)

        self.lbl_cal = QLabel(
            '步骤：① 输出轴水平安装力臂；② 开始后按提示悬挂砝码并静止；'
            '③ 点「记录该点」。标准力矩 τ=mgL。')
        self.lbl_cal.setWordWrap(True)
        self.lbl_cal.setStyleSheet('color:#374151;')
        g.addWidget(self.lbl_cal, 3, 0, 1, 3)
        return gb

    def _build_step(self):
        gb = QGroupBox('实验2 · 舵角阶跃响应（自动执行，约3分钟）')
        g = QGridLayout(gb)
        g.addWidget(QLabel('目标角(°)'), 0, 0)
        self.ed_step_t = QLineEdit('5,-5,10,-10,20,-20,35,-35')
        g.addWidget(self.ed_step_t, 0, 1)
        g.addWidget(QLabel('每个角度重复'), 1, 0)
        self.sp_step_n = QSpinBox()
        self.sp_step_n.setRange(1, 10)
        self.sp_step_n.setValue(3)
        g.addWidget(self.sp_step_n, 1, 1)
        g.addWidget(QLabel('每点保持(s)'), 2, 0)
        self.sp_step_d = QDoubleSpinBox()
        self.sp_step_d.setRange(1.0, 10.0)
        self.sp_step_d.setSingleStep(0.5)
        self.sp_step_d.setValue(3.0)
        g.addWidget(self.sp_step_d, 2, 1)
        g.addWidget(QLabel('归零等待(s)'), 3, 0)
        self.sp_step_r = QDoubleSpinBox()
        self.sp_step_r.setRange(0.5, 10.0)
        self.sp_step_r.setSingleStep(0.5)
        self.sp_step_r.setValue(2.0)
        g.addWidget(self.sp_step_r, 3, 1)
        self.btn_step = QPushButton('开始阶跃实验（自动）')
        self.btn_step.setObjectName('go')
        self.btn_step.clicked.connect(self.step_start)
        g.addWidget(self.btn_step, 4, 0, 1, 2)
        self.lbl_step = QLabel('自动依次：归零→等待→阶跃到目标→保持→归零。\n'
                               '输出：稳态误差、超调量、调节时间。')
        self.lbl_step.setWordWrap(True)
        g.addWidget(self.lbl_step, 5, 0, 1, 2)
        return gb

    def _build_damping(self):
        gb = QGroupBox('实验3 · 手动阻尼特性（需按提示用手转舵，约2分钟）')
        g = QGridLayout(gb)
        g.addWidget(QLabel('Kd 分组'), 0, 0)
        self.ed_dmp_kd = QLineEdit('0,0.25,0.50,1.00,1.50,2.00')
        g.addWidget(self.ed_dmp_kd, 0, 1)
        g.addWidget(QLabel('每组采集(s)'), 1, 0)
        self.sp_dmp_d = QDoubleSpinBox()
        self.sp_dmp_d.setRange(2.0, 20.0)
        self.sp_dmp_d.setValue(6.0)
        g.addWidget(self.sp_dmp_d, 1, 1)
        self.btn_dmp = QPushButton('开始阻尼实验')
        self.btn_dmp.setObjectName('go')
        self.btn_dmp.clicked.connect(self.damping_start)
        g.addWidget(self.btn_dmp, 2, 0, 1, 2)
        self.lbl_dmp = QLabel('提示后用尽量均匀的速度来回转动舵轮；\n'
                              '间隔期松开舵轮。输出 τ-ω 拟合斜率与 R²。')
        self.lbl_dmp.setWordWrap(True)
        g.addWidget(self.lbl_dmp, 3, 0, 1, 2)
        return gb

    def _build_collision(self):
        gb = QGroupBox('实验4 · 碰撞检测（需按提示施加外力）')
        g = QGridLayout(gb)
        g.addWidget(QLabel('阈值(N·m)'), 0, 0)
        self.ed_col_t = QLineEdit('0.2,0.3,0.5,0.8')
        g.addWidget(self.ed_col_t, 0, 1)
        g.addWidget(QLabel('每阈值次数'), 1, 0)
        self.sp_col_n = QSpinBox()
        self.sp_col_n.setRange(1, 50)
        self.sp_col_n.setValue(10)
        g.addWidget(self.sp_col_n, 1, 1)
        g.addWidget(QLabel('保持角度(°)'), 2, 0)
        self.sp_col_a = QDoubleSpinBox()
        self.sp_col_a.setRange(-180.0, 180.0)
        self.sp_col_a.setValue(20.0)
        g.addWidget(self.sp_col_a, 2, 1)
        self.btn_col = QPushButton('开始碰撞实验')
        self.btn_col.setObjectName('go')
        self.btn_col.clicked.connect(self.collision_start)
        g.addWidget(self.btn_col, 3, 0, 1, 2)
        self.lbl_col = QLabel('每次提示后施加超过阈值的力矩，释放后松开手；\n'
                              '8s 内未释放记为失败。输出响应时间、成功率。')
        self.lbl_col.setWordWrap(True)
        g.addWidget(self.lbl_col, 4, 0, 1, 2)
        return gb

    # -------------------------------------------------------------- 公共
    def open_folder(self):
        os.makedirs(et.BASE_DIR, exist_ok=True)
        os.startfile(et.BASE_DIR)

    def _w(self):
        """返回已连接的 worker，否则 None。"""
        worker = self.win.worker
        return worker

    def _set_busy(self, busy: bool):
        self.busy = busy
        for b in (self.btn_cal_start, self.btn_step,
                  self.btn_dmp, self.btn_col):
            b.setEnabled(not busy)
        self.win.tabs.setTabEnabled(0, not busy)
        self.win.tabs.setTabEnabled(1, not busy)
        if not busy:
            self.btn_cal_rec.setEnabled(False)
            self.btn_cal_stop.setEnabled(False)

    def _later(self, ms, fn):
        """可被 abort_all 取消的单次定时器。"""
        if self._tmr is not None:
            self._tmr.stop()
        t = QTimer(self)
        t.setSingleShot(True)
        t.timeout.connect(fn)
        self._tmr = t
        t.start(int(ms))

    def abort_all(self):
        self.abort_flag = True
        if self._tmr is not None:
            self._tmr.stop()
        if hasattr(self, '_poll'):
            self._poll.stop()
        if self._w():
            self.win.worker.rec_stop()
        self.lbl_global.setText('实验已终止（已停止录制）。')
        self.lbl_global.setStyleSheet('color:#b91c1c; font-weight:bold;')
        self._set_busy(False)

    def _alive(self):
        if self.abort_flag or self._w() is None:
            self.abort_all()
            return False
        return True

    # ------------------------------------------------------- 实验1 标定
    def cal_start(self):
        worker = self._w()
        if worker is None:
            QMessageBox.warning(self, '未连接', '请先连接电机')
            return
        try:
            masses = parse_float_list(self.ed_cal_m.text())
            assert masses and all(m > 0 for m in masses)
        except (ValueError, AssertionError):
            QMessageBox.warning(self, '参数错误', '请输入正确的砝码质量列表')
            return
        L = self.sp_cal_L.value()
        plan = []
        for m in masses:
            plan.append((m, L, +1))
        if self.chk_cal_2d.isChecked():
            for m in masses:
                plan.append((m, L, -1))
        self._cal_plan = plan
        self._cal_idx = 0
        self._cal_pts = []
        self._cal_L = L
        self._cal_folder = et.new_run_dir('01力矩标定')
        worker.set_mode(MODE_MANUAL)
        worker.set_manual_kd(0.0)
        self.win.sld_dmp.blockSignals(True)
        self.win.sld_dmp.setValue(0)
        self.win.sld_dmp.blockSignals(False)
        self.win.lbl_dmp_val.setText('0.00')
        worker.rec_start()
        self.abort_flag = False
        self._set_busy(True)
        self.btn_cal_rec.setEnabled(True)
        self.btn_cal_stop.setEnabled(True)
        self.lbl_run.setText('目录：%s' % os.path.basename(self._cal_folder))
        self._cal_prompt()

    def _cal_prompt(self):
        i, n = self._cal_idx, len(self._cal_plan)
        if i >= n:
            self._cal_finish()
            return
        m, L, d = self._cal_plan[i]
        side = '正向' if d > 0 else '反向'
        self.lbl_cal.setText(
            '【%d/%d】%s悬挂 m=%.2f kg 砝码（L=%.3f m，标准力矩 %+.3f N·m）。\n'
            '待砝码静止、读数稳定后点「记录该点」。'
            % (i + 1, n, side, m, L, d * m * et.G * L))

    def cal_record(self):
        worker = self._w()
        if worker is None or not self._cal_plan:
            return
        win_rows = worker.rec_window(0.6)
        if len(win_rows) < 30:
            QMessageBox.information(self, '采样不足', '请保持静止1秒后再记录')
            return
        avg_tor = float(sum(r[4] for r in win_rows) / len(win_rows))
        m, L, d = self._cal_plan[self._cal_idx]
        self._cal_pts.append((d * m * et.G * L, avg_tor, m, L,
                              '正向' if d > 0 else '反向'))
        self._cal_idx += 1
        self._cal_prompt()

    def _cal_finish(self):
        worker = self._w()
        rows, events = worker.rec_stop() if worker else ([], [])
        try:
            k, b, r2, fs = et.finish_calibration(self._cal_folder, self._cal_pts)
            et.save_raw(self._cal_folder, rows, events)
            self.lbl_cal.setText(
                '标定完成：k=%.3f, b=%+.3f N·m, R²=%.4f, 引用误差%.2f%%\n'
                '结果与图已保存到：%s' % (k, b, r2, fs, self._cal_folder))
            self.lbl_global.setText('实验1完成：R²=%.4f，引用误差%.2f%%' % (r2, fs))
            self.lbl_global.setStyleSheet('color:#15803d; font-weight:bold;')
        except Exception as e:
            QMessageBox.critical(self, '处理失败', str(e))
        self._set_busy(False)

    # ------------------------------------------------------- 实验2 阶跃
    def step_start(self):
        worker = self._w()
        if worker is None:
            QMessageBox.warning(self, '未连接', '请先连接电机')
            return
        try:
            targets = parse_float_list(self.ed_step_t.text())
            assert targets
        except (ValueError, AssertionError):
            QMessageBox.warning(self, '参数错误', '请输入正确的目标角列表')
            return
        reps = self.sp_step_n.value()
        self._step_dwell = self.sp_step_d.value()
        rest = self.sp_step_r.value()
        self._step_plan = [(r, t) for r in range(1, reps + 1) for t in targets]
        self._step_rest = rest
        self._step_folder = et.new_run_dir('02舵角阶跃')
        self._step_speed0 = self.win.sld_spd.value()

        worker.set_speed_dps(0.0)      # 真阶跃：目标直接跳转
        self.win._on_speed_changed(0)
        worker.set_collision_torque(0.0)   # 阶跃期间关闭碰撞释放
        worker.rec_start()
        self.abort_flag = False
        self._set_busy(True)
        self.lbl_run.setText('目录：%s' % os.path.basename(self._step_folder))
        self._step_i = 0
        self._step_next()

    def _step_next(self):
        if not self._alive():
            return
        if self._step_i >= len(self._step_plan):
            self._step_finish()
            return
        rep, tgt = self._step_plan[self._step_i]
        worker = self._w()
        self.lbl_step.setText('进度 %d/%d：归零等待 %.1fs …'
                              % (self._step_i + 1, len(self._step_plan),
                                 self._step_rest))
        worker.set_target_deg(0.0, False)
        self.win.switch_mode(MODE_AUTO)
        self._later(int(self._step_rest * 1000),
                    lambda: self._step_fire(rep, tgt))

    def _step_fire(self, rep, tgt):
        if not self._alive():
            return
        worker = self._w()
        worker.rec_mark('step:%d:%g' % (rep, tgt))
        worker.set_target_deg(tgt, False)
        self.win.switch_mode(MODE_AUTO)
        self.lbl_step.setText('进度 %d/%d：阶跃到 %+.1f°，保持 %.1fs …'
                              % (self._step_i + 1, len(self._step_plan),
                                 tgt, self._step_dwell))
        self._later(int(self._step_dwell * 1000), self._step_advance)

    def _step_advance(self):
        self._step_i += 1
        self._step_next()

    def _step_finish(self):
        worker = self._w()
        rows, events = worker.rec_stop()
        # 恢复速度与碰撞设置
        self.win._on_speed_changed(self._step_speed0)
        self.win._sync_collision()
        try:
            summ = et.analyze_step(self._step_folder, rows, events,
                                   self._step_dwell)
            et.save_raw(self._step_folder, rows, events)
            self.lbl_step.setText('阶跃实验完成，共 %d 个目标角分组。\n已保存：%s'
                                  % (len(summ), self._step_folder))
            self.lbl_global.setText('实验2完成：阶跃指标与图已保存')
            self.lbl_global.setStyleSheet('color:#15803d; font-weight:bold;')
        except Exception as e:
            QMessageBox.critical(self, '处理失败', str(e))
        self._set_busy(False)

    # ------------------------------------------------------- 实验3 阻尼
    def damping_start(self):
        worker = self._w()
        if worker is None:
            QMessageBox.warning(self, '未连接', '请先连接电机')
            return
        try:
            kds = parse_float_list(self.ed_dmp_kd.text())
            assert all(0.0 <= k <= 2.0 for k in kds)
        except (ValueError, AssertionError):
            QMessageBox.warning(self, '参数错误', 'Kd 列表不正确（范围0~2）')
            return
        self._dmp_list = kds
        self._dmp_dur = self.sp_dmp_d.value()
        self._dmp_folder = et.new_run_dir('03手动阻尼')
        worker.set_collision_torque(0.0)
        worker.rec_start()
        self.abort_flag = False
        self._set_busy(True)
        self.lbl_run.setText('目录：%s' % os.path.basename(self._dmp_folder))
        self._dmp_i = 0
        self._dmp_record_phase()

    def _dmp_record_phase(self):
        if not self._alive():
            return
        if self._dmp_i >= len(self._dmp_list):
            self._dmp_finish()
            return
        kd = self._dmp_list[self._dmp_i]
        worker = self._w()
        worker.set_mode(MODE_MANUAL)
        worker.set_manual_kd(kd)
        self.win.sld_dmp.blockSignals(True)
        self.win.sld_dmp.setValue(int(kd / 2.0 * 100))
        self.win.sld_dmp.blockSignals(False)
        self.win.lbl_dmp_val.setText('%.2f' % kd)
        worker.rec_mark('kd:%g' % kd)
        self.lbl_dmp.setText('【%d/%d】Kd=%.2f：请用尽量均匀的速度来回转动舵轮（%g s）'
                             % (self._dmp_i + 1, len(self._dmp_list),
                                kd, self._dmp_dur))
        self._later(int(self._dmp_dur * 1000), self._dmp_gap)

    def _dmp_gap(self):
        if not self._alive():
            return
        worker = self._w()
        worker.set_manual_kd(0.0)
        self.win.sld_dmp.blockSignals(True)
        self.win.sld_dmp.setValue(0)
        self.win.sld_dmp.blockSignals(False)
        self.win.lbl_dmp_val.setText('0.00')
        self.lbl_dmp.setText('间隔 2 s：请松开舵轮 …')
        self._dmp_i += 1
        self._later(2000, self._dmp_record_phase)

    def _dmp_finish(self):
        worker = self._w()
        rows, events = worker.rec_stop()
        self.win._on_damping_changed(self.win.sld_dmp.value())
        self.win._sync_collision()
        try:
            res = et.analyze_damping(self._dmp_folder, rows, events,
                                     self._dmp_dur)
            et.save_raw(self._dmp_folder, rows, events)
            self.lbl_dmp.setText('阻尼实验完成，%d 组 Kd。\n已保存：%s'
                                 % (len(res), self._dmp_folder))
            self.lbl_global.setText('实验3完成：τ-ω 拟合与图已保存')
            self.lbl_global.setStyleSheet('color:#15803d; font-weight:bold;')
        except Exception as e:
            QMessageBox.critical(self, '处理失败', str(e))
        self._set_busy(False)

    # ------------------------------------------------------- 实验4 碰撞
    def collision_start(self):
        worker = self._w()
        if worker is None:
            QMessageBox.warning(self, '未连接', '请先连接电机')
            return
        try:
            thrs = parse_float_list(self.ed_col_t.text())
            assert all(t > 0 for t in thrs)
        except (ValueError, AssertionError):
            QMessageBox.warning(self, '参数错误', '请输入正确的阈值列表')
            return
        n = self.sp_col_n.value()
        self._col_plan = [(t, k) for t in thrs for k in range(1, n + 1)]
        self._col_hold = self.sp_col_a.value()
        self._col_folder = et.new_run_dir('04碰撞检测')
        worker.set_speed_dps(0.0)
        self.win._on_speed_changed(0)
        worker.rec_start()
        self.abort_flag = False
        self._set_busy(True)
        self.lbl_run.setText('目录：%s' % os.path.basename(self._col_folder))
        self._col_i = 0
        self._col_state = 'settle'
        self._col_deadline = 0.0
        self._poll = QTimer(self)
        self._poll.setInterval(25)
        self._poll.timeout.connect(self._col_tick)
        self._col_arm()

    def _col_arm(self):
        if not self._alive():
            return
        if self._col_i >= len(self._col_plan):
            self._col_finish()
            return
        thr, k = self._col_plan[self._col_i]
        worker = self._w()
        worker.set_collision_torque(thr)
        worker.set_target_deg(self._col_hold, False)
        self.win.switch_mode(MODE_AUTO)
        worker.rec_mark('trial:%g:%d' % (thr, k))
        self._col_thr = thr
        self._col_state = 'settle'
        self._col_t0 = 0.0
        self.lbl_col.setText('【%d/%d】阈值 %.2f N·m：到位保持中（请松开手）…'
                             % (self._col_i + 1, len(self._col_plan), thr))
        self._poll.start()

    def _col_tick(self):
        if not self._alive():
            self._poll.stop()
            return
        import time
        now = time.monotonic()
        if self._col_state == 'settle':
            if self._col_t0 == 0.0:
                self._col_t0 = now
            if now - self._col_t0 >= 0.8:
                self._col_state = 'wait_force'
                self._col_deadline = now + 8.0
                self.lbl_col.setText(
                    '【%d/%d】阈值 %.2f N·m：请对舵轮施加外力！'
                    % (self._col_i + 1, len(self._col_plan), self._col_thr))
        elif self._col_state == 'wait_force':
            worker = self._w()
            _, events = worker.rec_stop_peek()

            released = any(n == 'col_release' for t, n in events
                           if t >= self._col_t0)
            if released:
                self._col_state = 'gap'
                self._col_deadline = now + 1.5
                self.lbl_col.setText('检测到释放！请立即松开手，1.5s 后进行下一次 …')
                worker.set_mode(MODE_MANUAL)
            elif now > self._col_deadline:
                # 8s 未触发，记失败（事件中无 release，分析时自动计失败）
                self._col_state = 'gap'
                self._col_deadline = now + 1.0
                self.lbl_col.setText('本次 8s 内未触发（记为失败），1s 后继续 …')
                worker.set_mode(MODE_MANUAL)
        elif self._col_state == 'gap':
            if now >= self._col_deadline:
                self._poll.stop()
                self._col_i += 1
                self._col_arm()

    def _col_finish(self):
        self._poll.stop()
        worker = self._w()
        rows, events = worker.rec_stop()
        self.win._sync_collision()
        self.win._on_speed_changed(self.win.sld_spd.value())
        self.win.switch_mode(MODE_MANUAL)
        try:
            summ = et.analyze_collision(self._col_folder, events)
            et.save_raw(self._col_folder, rows, events)
            self.lbl_col.setText('碰撞实验完成，%d 个阈值分组。\n已保存：%s'
                                 % (len(summ), self._col_folder))
            self.lbl_global.setText('实验4完成：响应时间/成功率与图已保存')
            self.lbl_global.setStyleSheet('color:#15803d; font-weight:bold;')
        except Exception as e:
            QMessageBox.critical(self, '处理失败', str(e))
        self._set_busy(False)
