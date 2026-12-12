# -*- coding: utf-8 -*-
"""
宇树科技 J288 / S288 无刷数字舵机 通信协议层
================================================
严格按照官方《电机协议》文档与官方 Python 通讯例程 (digital_servo v1.0.1) 实现：

* 主机发送 20 字节控制帧 (帧头 0xFE 0xEE)，电机返回 26 字节状态帧 (帧头 0xFC 0xEE)
* 6.0 Mbps, 8N1, 半双工单总线
* 所有控制/反馈物理量均使用【输出端】单位：
      力矩 N·m / 速度 rad·s^-1 / 位置 rad / Kp N·m·rad^-1 / Kd N·m·(rad/s)^-1
  打包时内部自动完成输出端 -> 转子端换算（减速比 RATIO = 70070/243 ≈ 288.35）
"""

import math
import struct
import threading
import time

import serial

# 减速比（转子圈数 / 输出圈数）
RATIO = 70070.0 / 243.0
M_PI = math.pi

# 输出端物理量限幅（官方例程取值，协议字段 int16/int32 决定）
LIMIT_KP = 2128.523254          # N·m/rad  (输出端)
LIMIT_KD = 21.285233            # N·m/(rad/s)
LIMIT_TOR = 36.908              # N·m      (协议上限；实际硬件 J288≈1.5 / S288≈0.6)
LIMIT_SPD = 278.90143           # rad/s    (输出端)
LIMIT_POS = 1428.018898         # rad      (输出端多圈)

FRAME_TX_LEN = 20
FRAME_RX_LEN = 26


# ----------------------------------------------------------------------------
# CRC32（宇树自定义：poly=0x04C11DB7, init=0xFFFFFFFF, 不翻转, 不异或输出）
# 与官方例程 crc32_lookup 完全等价，表在模块加载时生成
# ----------------------------------------------------------------------------
def _build_crc32_table():
    table = []
    for i in range(256):
        crc = i << 24
        for _ in range(8):
            if crc & 0x80000000:
                crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF
            else:
                crc = (crc << 1) & 0xFFFFFFFF
        table.append(crc)
    return table


CRC32_TABLE = _build_crc32_table()
# 与官方例程中的常量逐一核对
assert CRC32_TABLE[1] == 0x04C11DB7 and CRC32_TABLE[255] == 0xB1F740B4


def crc32_lookup(data: bytes) -> int:
    """按 32bit 小端字计算 CRC32，data 长度必须是 4 的倍数。"""
    crc = 0xFFFFFFFF
    n = len(data)
    i = 0
    while i + 3 < n:
        b0 = data[i + 3]
        b1 = data[i + 2]
        b2 = data[i + 1]
        b3 = data[i]
        crc = CRC32_TABLE[(crc >> 24) ^ b0] ^ ((crc << 8) & 0xFFFFFFFF)
        crc = CRC32_TABLE[(crc >> 24) ^ b1] ^ ((crc << 8) & 0xFFFFFFFF)
        crc = CRC32_TABLE[(crc >> 24) ^ b2] ^ ((crc << 8) & 0xFFFFFFFF)
        crc = CRC32_TABLE[(crc >> 24) ^ b3] ^ ((crc << 8) & 0xFFFFFFFF)
        i += 4
    return crc


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


# ----------------------------------------------------------------------------
# 打包 / 解析（输入输出均为【输出端】物理量）
# ----------------------------------------------------------------------------
def build_control_packet(motor_id: int, mode: int, timeout: int,
                         output_tor: float, output_spd: float,
                         output_pos: float, kp: float, kd: float) -> bytes:
    """
    构造 20 字节控制帧。
    :param motor_id: 电机 ID 0-14（15=广播，无返回）
    :param mode:     0=停机(自由) 1=FOC闭环 6=清故障 7=电机复位
    :param timeout:  1=使能约1s超时保护（建议持续发帧），0=关闭
    """
    motor_id = _clamp(int(motor_id), 0, 15)
    mode = _clamp(int(mode), 0, 7)
    timeout = 1 if timeout else 0
    kp = _clamp(float(kp), 0.0, LIMIT_KP)
    kd = _clamp(float(kd), 0.0, LIMIT_KD)
    output_tor = _clamp(float(output_tor), -LIMIT_TOR, LIMIT_TOR)
    output_spd = _clamp(float(output_spd), -LIMIT_SPD, LIMIT_SPD)
    output_pos = _clamp(float(output_pos), -LIMIT_POS, LIMIT_POS)

    mode_byte = ((motor_id & 0x0F)
                 | ((mode & 0x07) << 4)
                 | ((timeout & 0x01) << 7))

    # 输出端 -> 转子端换算（与官方例程一致）
    k_pos_val = int(round(kp / (RATIO * RATIO) * 1280000.0))
    k_spd_val = int(round(kd / (RATIO * RATIO) * 128000000.0))
    pos_des_val = int(round(output_pos * RATIO * 32768.0 / M_PI / 2.0))
    spd_des_val = int(round(output_spd * RATIO * 2.560 / M_PI / 2.0))
    tor_des_val = int(round(output_tor / RATIO * 256000.0))

    k_pos_val = _clamp(k_pos_val, -32768, 32767)
    k_spd_val = _clamp(k_spd_val, -32768, 32767)
    spd_des_val = _clamp(spd_des_val, -32768, 32767)
    tor_des_val = _clamp(tor_des_val, -32768, 32767)
    pos_des_val = _clamp(pos_des_val, -2147483648, 2147483647)

    payload = struct.pack('<hhihh',
                          tor_des_val, spd_des_val, pos_des_val,
                          k_pos_val, k_spd_val)
    packet_no_crc = b'\xFE\xEE' + bytes([mode_byte, 0x00]) + payload
    full = packet_no_crc + struct.pack('<I', crc32_lookup(packet_no_crc))
    assert len(full) == FRAME_TX_LEN
    return full


def parse_feedback_packet(data: bytes):
    """解析 26 字节状态帧，CRC 失败返回 None。"""
    if len(data) != FRAME_RX_LEN or data[0] != 0xFC or data[1] != 0xEE:
        return None

    mode_byte = data[2]
    motor_id = mode_byte & 0x0F
    mode = (mode_byte >> 4) & 0x07
    timeout_flag = (mode_byte >> 7) & 0x01

    fbk = data[3:22]
    try:
        (temp, sensor, vol, torque_raw, speed_raw, pos_raw,
         m_error, outpos_exflag, _ex2, _ex3) = struct.unpack('<bBB hh i I H BB', fbk)
    except struct.error:
        return None

    crc_received = struct.unpack('<I', data[22:26])[0]
    if crc_received != crc32_lookup(data[2:22]):
        return None

    out_pos_13 = outpos_exflag & 0x1FFF
    ex_flag = (outpos_exflag >> 13) & 0x07

    return {
        'motor_id': motor_id,
        'mode': mode,
        'timeout': timeout_flag,
        'temp_c': int(temp),                         # 壳体温度 °C
        'winding_c': int(sensor),                    # 绕组温度 °C
        'voltage': vol / 2.0,                        # V
        'torque_nm': (torque_raw / 256000.0) * RATIO,
        'speed_rps': (speed_raw / 2.56) * 2.0 * M_PI / RATIO,
        'pos_rad': 2.0 * M_PI * pos_raw / 32768.0 / RATIO,   # 输出端多圈位置
        'pos_single_rad': 2.0 * M_PI * out_pos_13 / 8192.0,  # 输出端单圈 0~2π
        'error': m_error,
        'warn': ex_flag,
    }


# ----------------------------------------------------------------------------
# 后台串口控制线程：100Hz 请求-响应 + 自动模式速度斜坡轨迹
# ----------------------------------------------------------------------------
MODE_MANUAL = 'manual'   # 阻尼模式，可手动转动齿轮，Kd 可调轻重
MODE_TORQUE = 'torque'   # 纯输出力矩
MODE_AUTO = 'auto'       # 位置闭环（输入度数自动转到目标角度）
MODE_DISABLE = 'disable'  # 失能：停发控制帧，约1s后驱动器关断，最自由（无角度反馈）
MODE_TELEGRAPH = 'telegraph'  # 车钟：虚拟弹性势阱挡位力觉模拟


class ServoWorker(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self._ser = None
        self._lock = threading.Lock()
        self._running = threading.Event()

        # —— GUI 可写参数（加锁）——
        self.motor_id = 1
        self.timeout_en = True
        self.mode = MODE_MANUAL
        self.torque_nm = 0.0          # 力矩模式：直接输出；自动模式：前馈 τ_ff
        self.manual_kd = 0.0          # 手动(阻尼)模式 Kd，0=完全自由，越大越沉
        self.goal_rad = 0.0           # 自动模式目标（输出端多圈 rad，绝对坐标）
        self._zero_offset = 0.0       # 一键置零的偏移量（rad，绝对坐标）
        self.max_speed_rps = math.radians(90.0)
        self.kp = 4.0                 # 输出端 N·m/rad
        self.kd = 0.2                 # 输出端 N·m/(rad/s)

        # —— 线程内部轨迹状态 ——
        self._cmd_pos_rad = None      # 斜坡当前指令位置
        self._need_ref = True         # 进入自动模式先对齐当前角度
        self._fb = None               # 最近一帧反馈

        # —— 失能模式状态 ——
        self.disable_poll_interval = 0.0   # 失能中唤醒读角度的周期(s)，0=永不唤醒
        self._dis_arm_until = 0.0          # 进入失能时短暂布防窗口
        self._dis_next_wake = 0.0          # 下次唤醒时刻
        self._need_clear = False           # 退出失能后首帧清除超时标志
        self._last_tx = 0.0                # 最近一次发帧时刻

        # —— 超时保护自动清除 ——
        self._clear_to_until = 0.0         # 在此时刻前发 timeout=0 清保护
        self.collision_torque_nm = 0.0    # 外力触发手动的力矩阈值(N·m)，0=关闭
        self._collision_flag = False      # 触发后给 GUI 的一次性标志
        self._col_cnt = 0                 # 超阈值连续帧计数（N=3 防抖）
        self.COLLISION_FRAMES = 3         # 连续 N 帧超阈值才释放

        # —— 实验数据录制（100Hz 原始采样 + 事件打点）——
        self._recording = False
        self._rec_rows = []               # (t, mode, pos_rel_deg, speed_dps, torque_nm)
        self._rec_events = []             # (t, name)

        # —— 车钟（虚拟弹性势阱挡位）——
        # 挡位角度表（度，相对零点，从小到大对称配置），默认7挡×20°
        self.telegraph_gears_deg = [-60.0, -40.0, -20.0, 0.0, 20.0, 40.0, 60.0]
        self.telegraph_ke = 4.0           # 挡位位置刚度 K_e，N·m/rad
        self.telegraph_kd = 0.1           # 挡位阻尼，N·m/(rad/s)
        self._tg_held = None              # 当前吸附挡位索引
        self._tg_cmd = None               # UI 指令挡位索引（到位后自动清除）

        # —— 统计 ——
        self.ok_count = 0
        self.lost_count = 0
        self._rate_ts = time.monotonic()
        self._rate_frames = 0
        self.rx_rate = 0.0

        # GUI 回调（由主线程注入）
        self.on_telemetry = None      # callback(dict)
        self.on_error = None          # callback(str)

    # ---------------- 生命周期 ----------------
    def open(self, port: str, baudrate: int, motor_id: int) -> bool:
        try:
            self._ser = serial.Serial(port, baudrate,
                                      bytesize=8, parity='N', stopbits=1,
                                      timeout=0.05, write_timeout=0.1)
            # 半双工适配器：发送前清空接收缓冲，保证严格请求-应答同步
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()
        except serial.SerialException as e:
            self._ser = None
            if self.on_error:
                self.on_error('串口打开失败：%s' % e)
            return False
        with self._lock:
            self.motor_id = motor_id
            self.mode = MODE_MANUAL
            self.torque_nm = 0.0
            self._need_ref = True
            self._cmd_pos_rad = None
            self._need_clear = False
            self._dis_arm_until = 0.0
            self._dis_next_wake = 0.0
            self._last_tx = 0.0
            self._tg_held = None
            self._tg_cmd = None
            # 连接后先发 0.2s 的 timeout=0 帧，清除上电后残留的超时保护
            self._clear_to_until = time.monotonic() + 0.2
            self._zero_offset = 0.0
        self.ok_count = self.lost_count = 0
        self._running.set()
        self.start()
        return True

    def shutdown(self):
        """断开时连续发几帧停机命令，再关串口。"""
        self._running.clear()
        ser = self._ser
        if ser is not None:
            try:
                with self._lock:
                    mid = self.motor_id
                stop = build_control_packet(mid, 0, 0, 0, 0, 0, 0, 0)
                for _ in range(5):
                    ser.write(stop)
                    time.sleep(0.005)
                ser.close()
            except serial.SerialException:
                pass
        self._ser = None

    # ---------------- GUI 调用的参数接口 ----------------
    def set_mode(self, mode: str):
        with self._lock:
            if mode not in (MODE_MANUAL, MODE_TORQUE, MODE_AUTO,
                            MODE_DISABLE, MODE_TELEGRAPH):
                return
            prev = self.mode
            if mode == MODE_AUTO and prev != MODE_AUTO:
                self._need_ref = True          # 进入自动先对齐当前角度
            if mode == MODE_TELEGRAPH and prev != MODE_TELEGRAPH:
                self._need_ref = True          # 进入车钟先对齐当前角度
                self._tg_held = None
                self._tg_cmd = None
            if mode not in (MODE_AUTO, MODE_TELEGRAPH):
                self._cmd_pos_rad = None
            if mode == MODE_DISABLE:
                # 先发若干帧 timeout=1 布防，随后静默 -> 约1s后保护关断
                self._dis_arm_until = time.monotonic() + 0.05
                self._dis_next_wake = time.monotonic() + max(1.2, self.disable_poll_interval)
            elif prev == MODE_DISABLE:
                # 退出失能：首帧 timeout=0 清除保护标志，再重新使能
                self._need_clear = True
            self.mode = mode

    def set_disable_poll_interval(self, seconds: float):
        """失能模式下周期唤醒读角度(0=关闭)。唤醒后约1s内驱动器处于使能态。"""
        with self._lock:
            self.disable_poll_interval = max(0.0, float(seconds))
            if self.disable_poll_interval > 0:
                self._dis_next_wake = min(self._dis_next_wake,
                                          time.monotonic() + 0.1)

    def disable_wake_once(self):
        """失能模式下立即唤醒一次读取角度，随后重新布防静默。"""
        with self._lock:
            if self.mode == MODE_DISABLE:
                self._dis_next_wake = time.monotonic()

    def set_torque(self, nm: float):
        with self._lock:
            self.torque_nm = float(nm)

    def set_manual_kd(self, kd: float):
        with self._lock:
            self.manual_kd = max(0.0, min(LIMIT_KD, float(kd)))

    def set_collision_torque(self, nm: float):
        """外力触发手动的力矩阈值(N·m)，0=关闭。自动/车钟模式下超阈值则切手动。"""
        with self._lock:
            self.collision_torque_nm = max(0.0, float(nm))

    # ---------------- 实验数据录制 ----------------
    def rec_start(self):
        """开始 100Hz 录制（清空旧数据）。"""
        with self._lock:
            self._rec_rows = []
            self._rec_events = []
            self._col_cnt = 0
            self._recording = True

    def rec_stop(self):
        """停止录制，返回 (rows, events)。
        rows: (t, mode, pos_rel_deg, speed_dps, torque_nm)；events: (t, name)。"""
        with self._lock:
            self._recording = False
            return list(self._rec_rows), list(self._rec_events)

    def rec_stop_peek(self):
        """不停止录制，仅取当前数据副本（供实验过程中轮询事件）。"""
        with self._lock:
            return list(self._rec_rows), list(self._rec_events)

    def rec_mark(self, name: str):
        """打一个事件点（如阶跃时刻、碰撞开始/释放）。"""
        with self._lock:
            if self._recording:
                self._rec_events.append((time.monotonic(), str(name)))

    def rec_window(self, sec: float):
        """取最近 sec 秒的采样行（供静态标定取均值）。"""
        with self._lock:
            if not self._rec_rows:
                return []
            t_end = self._rec_rows[-1][0]
            return [r for r in self._rec_rows if r[0] >= t_end - sec]

    # ---------------- 车钟（挡位）接口 ----------------
    def set_telegraph_gears(self, gears_deg):
        """配置车钟挡位角度表（度，相对零点）。自动排序并进入最近挡位。"""
        gears = sorted(float(x) for x in gears_deg)
        with self._lock:
            self.telegraph_gears_deg = gears
            self._tg_held = None
            self._tg_cmd = None

    def set_telegraph_stiffness(self, ke: float):
        """挡位势阱刚度 K_e (N·m/rad)。"""
        with self._lock:
            self.telegraph_ke = max(0.0, min(LIMIT_KP, float(ke)))

    def set_telegraph_damping(self, kd: float):
        """挡位阻尼 K_d (N·m/(rad/s))。"""
        with self._lock:
            self.telegraph_kd = max(0.0, min(LIMIT_KD, float(kd)))

    def command_gear(self, index: int):
        """下发车钟挡位指令（自动复现到该挡位），并进入车钟模式。"""
        with self._lock:
            gears = self.telegraph_gears_deg
            if not (0 <= int(index) < len(gears)):
                return
            if self.mode != MODE_TELEGRAPH:
                self._need_ref = True
            self.mode = MODE_TELEGRAPH
            self._tg_cmd = int(index)
            self._tg_held = int(index)

    def set_speed_dps(self, deg_per_sec: float):
        with self._lock:
            self.max_speed_rps = math.radians(max(0.0, float(deg_per_sec)))

    def set_kp_kd(self, kp: float, kd: float):
        with self._lock:
            self.kp = float(kp)
            self.kd = float(kd)

    def set_timeout_en(self, en: bool):
        with self._lock:
            self.timeout_en = bool(en)

    def set_target_deg(self, target_deg: float, relative: bool = False):
        """
        设定自动模式目标角度（度，相对于零点）。
        绝对角度按最短路径到达（0~360 循环）；relative=True 时按相对量转动。
        """
        fb = self._fb
        cur_rad = fb['pos_rad'] if fb else 0.0
        with self._lock:
            offset = self._zero_offset
        cur_deg = math.degrees(cur_rad - offset)   # 相对零点的当前角度
        if relative:
            goal_deg_rel = cur_deg + float(target_deg)
        else:
            cur_mod = cur_deg % 360.0
            delta = ((float(target_deg) - cur_mod + 540.0) % 360.0) - 180.0
            goal_deg_rel = cur_deg + delta
        goal_abs = math.radians(goal_deg_rel) + offset
        with self._lock:
            self.goal_rad = goal_abs
            if self.mode != MODE_AUTO:
                self._need_ref = True
            self.mode = MODE_AUTO
        return goal_deg_rel

    def set_zero(self):
        """一键置零：把当前位置设为角度零点。"""
        fb = self._fb
        if fb is None:
            return
        with self._lock:
            self._zero_offset = fb['pos_rad']
            # 同步把目标也归零，避免自动模式目标跳变
            self.goal_rad = fb['pos_rad']

    def send_reset_motor(self):
        """发送一帧 mode=7 电机复位命令，随后进入手动模式。"""
        with self._lock:
            mid, mode = self.motor_id, MODE_MANUAL
            self.mode = MODE_MANUAL
            self._need_ref = True
        self._write_once(build_control_packet(mid, 7, 0, 0, 0, 0, 0, 0))

    def send_clear_timeout(self):
        """超时保护触发后，用 timeout=0 的控制帧清除状态。"""
        fb = self._fb
        pos = fb['pos_rad'] if fb else 0.0
        with self._lock:
            mid = self.motor_id
        self._write_once(build_control_packet(mid, 1, 0, 0, 0, pos, self.kp, self.kd))

    def _write_once(self, packet: bytes):
        ser = self._ser
        if ser is None:
            return
        try:
            ser.reset_input_buffer()
            ser.write(packet)
            ser.read(FRAME_RX_LEN)
        except serial.SerialException:
            pass

    # ---------------- 主循环 ----------------
    def run(self):
        last_emit = 0.0
        last_t = time.monotonic()
        while self._running.is_set():
            now = time.monotonic()
            dt = min(0.1, max(1e-4, now - last_t))
            last_t = now

            with self._lock:
                clearing = now < self._clear_to_until
                # 若用户勾选了超时保护，正常时 timeout=1；清超时窗口内强制 timeout=0
                timeout_bit = 0 if clearing else (1 if self.timeout_en else 0)
                p = dict(mid=self.motor_id, timeout=timeout_bit,
                         mode=self.mode, tor=self.torque_nm, goal=self.goal_rad,
                         vmax=self.max_speed_rps, kp=self.kp, kd=self.kd,
                         mkd=self.manual_kd, need_ref=self._need_ref,
                         poll=self.disable_poll_interval,
                         arm_until=self._dis_arm_until,
                         next_wake=self._dis_next_wake,
                         tg_gears=list(self.telegraph_gears_deg),
                         tg_offset=self._zero_offset,
                         tg_ke=self.telegraph_ke, tg_kd=self.telegraph_kd,
                         tg_held=self._tg_held, tg_cmd=self._tg_cmd)
                clear_first = self._need_clear
                self._need_clear = False

            fb = self._fb
            cur_pos = fb['pos_rad'] if fb else 0.0
            packet = None

            # —— 根据模式组帧 ——
            if p['mode'] == MODE_MANUAL:
                # 自由阻尼：mode=1, Kp=0, 力矩=0, Kd=mkd
                # 关键：pos_des 设为「当前角度」而非 0 —— 从自动模式(Kp>0)
                # 切回时，电调若有 Kp 瞬态残留，位置误差=0 就不会产生保持力矩。
                packet = build_control_packet(p['mid'], 1, p['timeout'],
                                              0, 0, cur_pos, 0, p['mkd'])
            elif p['mode'] == MODE_TORQUE:
                packet = build_control_packet(p['mid'], 1, p['timeout'],
                                              p['tor'], 0, cur_pos, 0, 0)
            elif p['mode'] == MODE_AUTO:
                if p['need_ref'] or self._cmd_pos_rad is None:
                    self._cmd_pos_rad = cur_pos
                    self._need_ref = False
                step = p['vmax'] * dt
                if step <= 0:
                    self._cmd_pos_rad = p['goal']
                    spd_ff = 0.0
                else:
                    diff = p['goal'] - self._cmd_pos_rad
                    if abs(diff) <= step:
                        self._cmd_pos_rad = p['goal']
                        spd_ff = 0.0
                    else:
                        direction = 1.0 if diff > 0 else -1.0
                        self._cmd_pos_rad += direction * step
                        spd_ff = direction * p['vmax']
                packet = build_control_packet(p['mid'], 1, p['timeout'],
                                              p['tor'], spd_ff,
                                              self._cmd_pos_rad,
                                              p['kp'], p['kd'])
            elif p['mode'] == MODE_TELEGRAPH:
                # 车钟虚拟弹性势阱：在当前挡位处施加位置刚度 K_e，
                # 手柄越过相邻两挡中点后自动吸附到下一挡位。
                gears = p['tg_gears']
                if gears:
                    if self._cmd_pos_rad is None:
                        self._cmd_pos_rad = cur_pos
                    cur_rel_deg = math.degrees(cur_pos - p['tg_offset'])
                    nearest = min(range(len(gears)),
                                  key=lambda i: abs(gears[i] - cur_rel_deg))
                    if p['tg_held'] is None:
                        target = nearest
                    elif p['tg_cmd'] is not None:
                        # UI 指令挡位：到位（进入挡间距30%以内）后释放控制权
                        target = p['tg_cmd']
                        spacing = (max(gears) - min(gears)) / max(1, len(gears) - 1)
                        if abs(cur_rel_deg - gears[target]) <= max(1.0, 0.3 * spacing):
                            with self._lock:
                                self._tg_cmd = None
                    else:
                        # 人工越挡：越过中点（最近挡变化）即切换吸附挡位
                        target = nearest
                    if target != p['tg_held']:
                        with self._lock:
                            self._tg_held = target
                    goal_abs = math.radians(gears[target]) + p['tg_offset']
                    step = p['vmax'] * dt
                    if step <= 0:
                        self._cmd_pos_rad = goal_abs
                        spd_ff = 0.0
                    else:
                        diff = goal_abs - self._cmd_pos_rad
                        if abs(diff) <= step:
                            self._cmd_pos_rad = goal_abs
                            spd_ff = 0.0
                        else:
                            direction = 1.0 if diff > 0 else -1.0
                            self._cmd_pos_rad += direction * step
                            spd_ff = direction * p['vmax']
                    packet = build_control_packet(p['mid'], 1, p['timeout'],
                                                  0, spd_ff,
                                                  self._cmd_pos_rad,
                                                  p['tg_ke'], p['tg_kd'])
            else:  # MODE_DISABLE —— 失能：静默让驱动器关断，可选周期唤醒读角度
                if now < p['arm_until']:
                    # 布防：timeout=1 零力矩帧，随后进入静默
                    packet = build_control_packet(p['mid'], 1, 1, 0, 0, cur_pos, 0, 0)
                elif p['poll'] > 0 and now >= p['next_wake']:
                    # 先 timeout=0 清除保护并读一帧角度，再 timeout=1 重新布防
                    wake = build_control_packet(p['mid'], 1, 0, 0, 0, cur_pos, 0, 0)
                    rx = self._transaction(wake)
                    if rx is not None:
                        self._fb = rx
                        self.ok_count += 1
                    else:
                        self.lost_count += 1
                    packet = build_control_packet(p['mid'], 1, 1, 0, 0, cur_pos, 0, 0)
                    with self._lock:
                        self._dis_next_wake = time.monotonic() + p['poll']

            if packet is not None:
                # 从失能恢复时首帧用 timeout=0 清除保护标志
                if clear_first:
                    packet = packet[:2] + bytes([packet[2] & 0x7F]) + packet[3:]
                rx = self._transaction(packet)
                if rx is not None:
                    self._fb = rx
                    self.ok_count += 1
                    # 反馈显示已触发超时保护 → 自动开一个清超时窗口
                    if rx.get('timeout') and not clearing:
                        with self._lock:
                            self._clear_to_until = time.monotonic() + 0.15
                    # 外力/碰撞检测：自动/车钟模式下连续 N 帧力矩超阈值 → 释放到手动模式
                    with self._lock:
                        thr = self.collision_torque_nm
                        rec_on = self._recording
                        offset = self._zero_offset
                    over = (self.mode in (MODE_AUTO, MODE_TELEGRAPH)
                            and thr > 0.0
                            and abs(rx['torque_nm']) >= thr)
                    if over:
                        if self._col_cnt == 0 and rec_on:
                            self.rec_mark('col_cross')
                        self._col_cnt += 1
                        if self._col_cnt >= self.COLLISION_FRAMES:
                            self.mode = MODE_MANUAL
                            self._collision_flag = True
                            self._col_cnt = 0
                            if rec_on:
                                self.rec_mark('col_release')
                    else:
                        self._col_cnt = 0
                    # 100Hz 原始采样录制
                    if rec_on:
                        with self._lock:
                            self._rec_rows.append((
                                time.monotonic(), self.mode,
                                math.degrees(rx['pos_rad'] - offset),
                                math.degrees(rx['speed_rps']),
                                rx['torque_nm']))
                else:
                    self.lost_count += 1

                # —— 通信速率统计（1s 滑窗，仅统计实际发帧）——
                self._rate_frames += 1
                if now - self._rate_ts >= 1.0:
                    self.rx_rate = self._rate_frames / (now - self._rate_ts)
                    self._rate_frames = 0
                    self._rate_ts = now

            # —— 30Hz 上发遥测 ——
            if self.on_telemetry and now - last_emit >= 0.033:
                last_emit = now
                self._emit_telemetry(now)

            # 10ms 周期
            elapsed = time.monotonic() - now
            if elapsed < 0.01:
                time.sleep(0.01 - elapsed)

    def _transaction(self, packet: bytes):
        """写一帧、读一帧，返回解析后的反馈 dict 或 None。"""
        ser = self._ser
        if ser is None:
            return None
        self._last_tx = time.monotonic()
        try:
            ser.reset_input_buffer()
            ser.write(packet)
            raw = ser.read(FRAME_RX_LEN)
            return parse_feedback_packet(raw)
        except serial.SerialException as e:
            if self.on_error:
                self.on_error('串口通信异常：%s' % e)
            return None

    def _emit_telemetry(self, now):
        fb = self._fb
        if fb is None:
            return
        with self._lock:
            mode = self.mode
            tor_cmd = self.torque_nm
            offset = self._zero_offset
            goal_deg = math.degrees(self.goal_rad - offset)
            cmd_pos_deg = math.degrees(self._cmd_pos_rad - offset) if self._cmd_pos_rad is not None else None
            tg_held = self._tg_held
            tg_gears = list(self.telegraph_gears_deg)
        # 失能静默期间不发帧，角度为冻结的旧值
        stale = (mode == MODE_DISABLE and now - self._last_tx > 1.2)
        pos_rel = fb['pos_rad'] - offset
        pos_single_rel = math.atan2(math.sin(pos_rel), math.cos(pos_rel))
        self.on_telemetry({
            'ts': now,
            'mode': mode,
            'stale': stale,
            'angle_360_deg': math.degrees(pos_single_rel),
            'angle_total_deg': math.degrees(pos_rel),
            'speed_dps': math.degrees(fb['speed_rps']),
            'torque_nm': fb['torque_nm'],
            'temp_c': fb['temp_c'],
            'winding_c': fb['winding_c'],
            'voltage': fb['voltage'],
            'error': fb['error'],
            'warn': fb['warn'],
            'timeout_flag': bool(fb.get('timeout')),
            'rx_rate': self.rx_rate,
            'lost': self.lost_count,
            'ok': self.ok_count,
            'goal_deg': goal_deg,
            'cmd_pos_deg': cmd_pos_deg,
            'torque_cmd_nm': tor_cmd,
            'collision': self._collision_flag,
            'tg_held': tg_held,
            'tg_gears': tg_gears,
        })
        self._collision_flag = False
