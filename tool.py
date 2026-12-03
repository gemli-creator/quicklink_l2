#!/usr/bin/env python
# coding=utf-8
"""末端工具驱动：Tool 基类 + AG95 夹爪 + Suction 吸盘。
End-effector tool drivers: the Tool base class, the AG95 gripper, and the
Suction vacuum module.

═══════════════════════════════════════════════════════════════════════════
  为什么工具能和快换共用一个驱动 / Why a tool can share the changer's driver
═══════════════════════════════════════════════════════════════════════════
QuickLink L2 会把机器人侧（或 USB 侧）的 485 信号「**透明转发**」到工具侧，
所以夹爪 / 吸盘与快换本身在**同一条物理总线**上，各自有独立的 Modbus 站号。
The QuickLink transparently forwards RS-485 to the tool side, so the tools live
on the SAME physical bus as the changer, each with its own Modbus slave address.

「工具使能」= 快换**已锁定**（物理连接到位）+ 工具侧 **24V 已上电**。
⚠ 两者缺一不可 —— 少了任何一个，工具在总线上就等于**不存在**：
   发什么都是超时，不是它坏了。
"Enable" requires BOTH the mechanical lock and tool-side power. Miss either one
and the tool is simply not on the bus: every request times out. That does not
mean the tool is broken.

⚠⚠ 一条总线只能有一个主人 / ONE BUS, ONE MASTER ⚠⚠
本模块所有工具对象都**复用快换那一条已经建立的链路**（tool.bus）。绝不要在
自己的代码里再 open 一个串口、或再连一条 TCP 到 54321 —— 两个 master 会互相
吃掉对方的字节，在 UR 法兰链路上还会触发转发器的瞬时静默态。
Every tool object here reuses the ONE link the changer already opened (tool.bus).
Never open another serial port or a second TCP connection to 54321.
"""

import time

from . import protocol as P
from .bus import ModbusBusError
from .driver import QuickLinkError

__all__ = ["Tool", "AG95", "AG95Error", "Suction"]


class AG95Error(Exception):
    """AG-95 夹爪特有的错误（例如「未初始化就发位置指令」）。
    AG-95 specific error (for example a position command sent before the gripper
    was initialised)."""


class Tool:
    """末端工具基类：拿到「已连接的快换 + 自己的站号」就能读写寄存器/线圈。
    Base class for end-effector tools: given a connected QuickLink and its own
    slave address, it gives you register / coil access for free.

        ql = QuickLink.find_ur("192.168.56.101")
        ql.ready()  （或直接 rig.ready()）
        t  = Tool(ql, slave=1)
        t.read_holding(0x0202)          # 读一个寄存器 / read one register

    slave —— 工具自己的 Modbus 站号（**必须与快换站号不同**）。
             The tool's own Modbus slave address (must differ from the changer's).
    """

    def __init__(self, quicklink, slave, name="tool"):
        self.ql = quicklink
        self.slave = slave
        self.name = name

    # ------------------------------------------------------------------ #
    # 总线 / the bus
    # ------------------------------------------------------------------ #
    @property
    def bus(self):
        """同一条 485 总线上的 Modbus 客户端（与快换共享连接）。
        The Modbus client on the very same 485 bus (shares the changer's link).

        ⚠ 不要自建串口/TCP，用这个。 / Do not build your own port or socket.
        """
        return self.ql.bus

    def _timeout(self, timeout):
        """临时改总线超时的上下文管理器（扫空站号时调小可以快很多）。
        Context manager that temporarily shortens the bus timeout -- scanning
        empty addresses is much cheaper with a short one.

        ⚠ 单线程使用是本模块的前提，所以临时改 timeout 是安全的。
        ⚠ Single-threaded use is a precondition here, which makes temporarily
          changing the timeout safe.
        """
        return _TimeoutScope(self.bus, timeout)

    # ------------------------------------------------------------------ #
    # 使能 / 失能 · enable / disable
    # ------------------------------------------------------------------ #
    def enable(self, lock_timeout=8.0, power_timeout=5.0):
        """工具使能：先确保快换锁定（物理连接到位），再给工具侧上电。
        Enable the tool: make sure the changer is locked first, then power the
        tool side.

        返回 True = 锁定且已上电（此时工具才可能在总线上应答）。
        Returns True when locked and powered -- only then can the tool answer.
        """
        if not self.ql.get_lock_status():
            self.ql.lock(lock_timeout)
        if not self.ql.get_power_status():
            self.ql.power_on(power_timeout)
        return self.ql.get_lock_status() and self.ql.get_power_status()

    def disable(self):
        """工具失能：工具侧断电（保留锁定；要卸下工具请再调 ql.unlock()）。
        Disable the tool: cut tool-side power but keep it locked. Call
        ql.unlock() separately if you want to release the tool."""
        return self.ql.power_off()

    # ------------------------------------------------------------------ #
    # 透传 / raw passthrough
    # ------------------------------------------------------------------ #
    def forward(self, frame: bytes, timeout: float = 1.0) -> bytes:
        """原样转发一条**已含 CRC** 的 Modbus 帧，返回完整响应。
        Forward a complete frame (CRC already appended) and return the response.

        timeout —— 等待从站应答的秒数（扫描空站号时调小可加快跳过）。
                   Seconds to wait for a reply; shorten it while scanning.
        """
        return self.ql.transaction(frame, status_timeout=timeout)

    # ------------------------------------------------------------------ #
    # Modbus 读写 / Modbus access（自动按工具站号组帧）/ slave filled in for you
    # ------------------------------------------------------------------ #
    def read_holding(self, reg: int, count: int = 1, timeout: float = None) -> list:
        """读保持寄存器（FC03）-> [int, ...]。
        Read holding registers (FC03) -> [int, ...]."""
        with self._timeout(timeout):
            return self.bus.read_registers(reg, count, slave=self.slave)

    def read_input(self, reg: int, count: int = 1, timeout: float = None) -> list:
        """读输入寄存器（FC04）-> [int, ...]。
        Read input registers (FC04) -> [int, ...]."""
        with self._timeout(timeout):
            return self.bus.read_input_registers(reg, count, slave=self.slave)

    def write_holding(self, reg: int, value: int, timeout: float = None) -> bool:
        """写单个保持寄存器（FC06）。从站回显一致即成功。
        Write one holding register (FC06); success means the echo matches."""
        with self._timeout(timeout):
            return self.bus.write_register(reg, value, slave=self.slave)

    def write_holdings(self, reg: int, values, timeout: float = None) -> bool:
        """写多个保持寄存器（FC16）。/ Write several holding registers (FC16)."""
        with self._timeout(timeout):
            return self.bus.write_registers(reg, values, slave=self.slave)

    def read_coil(self, reg: int, timeout: float = None) -> bool:
        """读单个线圈（FC01）-> bool。⚠ 部分工具不支持 FC01，会超时。
        Read one coil (FC01) -> bool. Some tools do not support FC01."""
        with self._timeout(timeout):
            return self.bus.read_coil(reg, slave=self.slave)

    def write_coil(self, reg: int, on: bool, timeout: float = None) -> bool:
        """写单个线圈（FC05）。/ Write one coil (FC05)."""
        with self._timeout(timeout):
            return self.bus.write_coil(reg, on, slave=self.slave)

    def __repr__(self):
        return f"<{type(self).__name__} {self.name} slave={self.slave}>"


class _TimeoutScope:
    """临时修改 bus.timeout 的轻量上下文管理器（供 Tool 内部使用）。
    Tiny context manager that temporarily overrides `bus.timeout` (internal)."""

    __slots__ = ("bus", "new", "_old")

    def __init__(self, bus, new):
        self.bus = bus
        self.new = new
        self._old = None

    def __enter__(self):
        if self.new is not None and self.bus is not None:
            self._old = self.bus.timeout
            self.bus.timeout = self.new
        return self

    def __exit__(self, *exc):
        if self._old is not None:
            self.bus.timeout = self._old
        return False


# ══════════════════════════════════════════════════════════════════════════
#  AG-95 电动夹爪 / AG-95 electric gripper
# ══════════════════════════════════════════════════════════════════════════
class AG95(Tool):
    """DH-Robotics AG-95 电动夹爪（Modbus RTU / RS-485）。
    DH-Robotics AG-95 electric gripper (Modbus RTU / RS-485).

    依据《AG-95 Gripper Short Manual (Modbus-RTU) v2.1》，生成的帧已用手册
    12 条示例帧逐字节验证。
    Based on the AG-95 Modbus-RTU manual v2.1; the frames were verified byte by
    byte against all 12 example frames in the manual.

    位置量纲为**千分比(‰)**：0 = 完全闭合，1000 = 完全张开。
    力为百分比：20–100 %。
    Position is in PERMILLE: 0 = fully closed, 1000 = fully open.
    Force is a percentage: 20-100 %.

    通信默认参数 / defaults：站号 1 / 115200 / 8N1，
    支持功能码 FC03 / FC04 / FC06 / FC16。

    接线（AG-95 出线 8 芯，纯 Modbus 控制只需 4 根）/ wiring (8-core cable,
    only 4 wires needed for Modbus control)：
        1 白/white 485_A  -> 快换工具侧 485A
        2 棕/brown 485_B  -> 快换工具侧 485B
        5 灰/gray  24V    -> 快换工具侧 24V+
        8 红/red   GND    -> 快换工具侧 24V-
        （3 绿/4 黄 = OUTPUT、6 粉/7 蓝 = INPUT 是 IO 模式用的，纯 Modbus 可不接）
        (green/yellow = OUTPUT, pink/blue = INPUT are for IO mode; leave them off)

    ⚠ 两件必做的事 / two things you must do：
      1) **站号冲突**：AG-95 出厂站号 = 1，与 QuickLink 快换默认站号 1 冲突。
         本项目约定**把快换改成 2、夹爪保持出厂 1**。
         The AG-95 ships as slave 1, same as the QuickLink default. Convention
         here: changer = 2, gripper stays at factory 1.
      2) **关掉 IO 模式**：纯 Modbus 控制要确保 IO 模式是关的
         （写 0x0402=0 并保存），否则 IO 优先。
         Turn IO mode off (write 0x0402=0 and save) or IO wins over Modbus.

    ★ 使用前提 / precondition：夹爪**必须先初始化**（上电后指示灯红闪 = 未初始化）。
      每次工具侧重新上电都会回到未初始化，未初始化发位置指令会被异常 0x04 拒绝。
      The gripper must be INITIALISED first (red blinking LED = not initialised).
      Every tool-side power cycle resets it, and position commands are then
      rejected with exception 0x04.
    """

    # ---- 基本控制寄存器 / primary control registers ----
    REG_INIT = 0x0100        # 写 1=初始化 0xA5=完全初始化；读 1=正在初始化
    REG_FORCE = 0x0101       # 夹持力 20-100 (%) / grip force
    # 0x0102 保留 / reserved
    REG_POSITION = 0x0103    # 目标位置 0-1000 (‰)，写入后立即运动
    REG_INIT_STATE = 0x0200  # 只读：0=未初始化 1=已初始化
    REG_STATE = 0x0201       # 只读：0=运动中 1=到位 2=抓到物体 3=物体掉落
    REG_CUR_POS = 0x0202     # 只读：当前实际位置 / current actual position

    # ---- 配置寄存器 / configuration registers ----
    REG_SAVE = 0x0300        # 写 1 = 保存全部参数到 Flash（1-2s 期间不应答）
    REG_INIT_DIR = 0x0301    # 0=初始化时张开找最大位（默认）1=闭合找最小位
    REG_SLAVE = 0x0302       # 站号 0-255（默认 1）/ slave address
    REG_BAUD = 0x0303        # 0-5: 115200/57600/38400/19200/9600/4800（默认 0）
    REG_STOP_BITS = 0x0304   # 0=1 位 1=2 位（默认 0）
    REG_PARITY = 0x0305      # 0=无 1=奇 2=偶（默认 0）
    REG_IO_TEST = 0x0400     # 写 1-4 测试第 N 组 IO 参数
    REG_IO_SWITCH = 0x0402   # 0=关闭 IO 模式 1=开启（纯 Modbus 必须为 0）

    # ---- 常量 / constants ----
    INIT_NORMAL = 0x01       # 普通初始化 / normal initialisation
    INIT_FULL = 0xA5         # 完全初始化（找最大和最小位）/ full

    FORCE_MIN, FORCE_MAX = 20, 100
    POS_MIN, POS_MAX = 0, 1000     # 0 = 全闭 closed, 1000 = 全开 open

    BAUD_CODES = [115200, 57600, 38400, 19200, 9600, 4800]

    STATE_TEXT = {
        0: "运动中 / moving",
        1: "已到达目标位置 / in position",
        2: "已抓取到物体 / object gripped",
        3: "物体掉落 / object dropped",
    }

    def __init__(self, quicklink, slave=1, name="gripper"):
        super().__init__(quicklink, slave, name=name)

    # ------------------------------------------------------------------ #
    # 初始化 / initialisation（控制前必做 / required before any control）
    # ------------------------------------------------------------------ #
    def initialize(self, full=False, timeout=15.0):
        """初始化夹爪（标定零点）。控制前必须先做一次。
        Initialise the gripper (zero calibration). Required before control.

        full=False -> 写 0x01，按初始化方向找一端 / write 0x01, calibrate one end
        full=True  -> 写 0xA5，完全初始化（找最大和最小两个端点）/ both ends

        轮询直到「初始化态=1」且「初始化寄存器=0（不在初始化中）」，成功返回 True。
        注：夹爪刚上电那零点几秒可能还不应答，首次写入带短暂重试。
        Polls until init_state==1 and the init register is back to 0. The first
        write is retried briefly because the gripper may not be ready yet right
        after power-up.
        """
        value = self.INIT_FULL if full else self.INIT_NORMAL
        for attempt in range(3):          # 刚上电时夹爪可能尚未启动完 / may not be up yet
            try:
                self.write_holding(self.REG_INIT, value)
                break
            except (QuickLinkError, ModbusBusError):
                if attempt == 2:
                    raise
                time.sleep(0.3)
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                if self.is_initialized() and self.read_holding(self.REG_INIT)[0] == 0:
                    return True
            except Exception:
                pass
            time.sleep(0.2)
        return False

    def is_initialized(self) -> bool:
        """True = 已初始化（可以接受控制指令）。/ Ready to accept commands."""
        return self.read_holding(self.REG_INIT_STATE)[0] == 1

    def set_init_direction(self, close: bool):
        """初始化方向：False = 张开找最大位（默认），True = 闭合找最小位。改完要 save()。
        Init direction: False = open to find the max (default), True = close to
        find the min. Call save() afterwards."""
        self.write_holding(self.REG_INIT_DIR, 1 if close else 0)

    # ------------------------------------------------------------------ #
    # 位置 / position —— ★ 最常用 / the everyday calls
    # ------------------------------------------------------------------ #
    def set_position(self, permille: int):
        """设定目标开度（0 = 全闭，1000 = 全开）。**写入即动**。
        Set the target opening (0 = fully closed, 1000 = fully open). It moves as
        soon as you write.

        未初始化时会被从站以异常 0x04 拒绝，这里会转成可读的 AG95Error。
        An uninitialised gripper rejects this with exception 0x04, which is turned
        into a readable AG95Error here.
        """
        if not (self.POS_MIN <= permille <= self.POS_MAX):
            raise ValueError(
                "位置需在 %d-%d 之间 / position must be %d..%d"
                % (self.POS_MIN, self.POS_MAX, self.POS_MIN, self.POS_MAX))
        try:
            return self.write_holding(self.REG_POSITION, int(permille))
        except (QuickLinkError, ModbusBusError) as e:
            if getattr(e, "code", None) == 0x04:
                raise AG95Error(
                    "夹爪拒绝了位置指令（异常 0x04）：几乎都是「未初始化」——"
                    "工具侧每次重新上电后夹爪都会回到未初始化状态，必须先 "
                    "initialize() 标定零点（rig.ready() 默认已自动初始化）。"
                    " / The gripper rejected the position command (exception "
                    "0x04): it is almost always 'not initialised' -- every "
                    "tool-side power cycle resets it. Call initialize() first "
                    "(rig.ready() does it for you by default).") from e
            raise

    def move_to(self, permille: int, wait=True, timeout=10.0):
        """开到指定开度并**反馈实际到达的位置**（= 「设目标 + 等它停 + 读回实际」）。
        Move to the given opening and report the ACTUAL position reached (set the
        target, wait for it to settle, then read the real position back).

        返回实际位置 ‰；wait=False 时返回 None（只发指令不等）。
        Returns the actual position in permille; returns None when wait=False.

            g.move_to(500)   # 开到一半，返回例如 498（夹爪实际停在哪里）
        """
        self.set_position(permille)
        if not wait:
            return None
        self.wait_idle(timeout)
        return self.get_position()

    def get_target_position(self) -> int:
        """当前的目标开度 ‰。/ The commanded target opening."""
        return self.read_holding(self.REG_POSITION)[0]

    def get_position(self) -> int:
        """当前**实际**开度 ‰（0-1000）。/ The actual opening in permille."""
        return self.read_holding(self.REG_CUR_POS)[0]

    # ------------------------------------------------------------------ #
    # 力 / force
    # ------------------------------------------------------------------ #
    def set_force(self, percent: int):
        """设定夹持力百分比（20-100）。/ Set the grip force percentage."""
        if not (self.FORCE_MIN <= percent <= self.FORCE_MAX):
            raise ValueError(
                "夹持力需在 %d-%d 之间 / force must be %d..%d"
                % (self.FORCE_MIN, self.FORCE_MAX,
                   self.FORCE_MIN, self.FORCE_MAX))
        return self.write_holding(self.REG_FORCE, int(percent))

    def get_force(self) -> int:
        """当前夹持力设定值 %。/ The current grip-force setting."""
        return self.read_holding(self.REG_FORCE)[0]

    # ------------------------------------------------------------------ #
    # 状态反馈 / state feedback
    # ------------------------------------------------------------------ #
    def get_state(self) -> int:
        """夹爪状态：0 运动中 / 1 到位 / 2 抓到物体 / 3 物体掉落。
        State: 0 moving, 1 in position, 2 object gripped, 3 object dropped."""
        return self.read_holding(self.REG_STATE)[0]

    def get_state_text(self) -> str:
        """状态的文字描述（中英双语）。/ Human-readable state, bilingual."""
        return self.STATE_TEXT.get(self.get_state(), "未知 / unknown")

    def is_moving(self) -> bool:
        """手指是否还在动。/ Is the gripper still moving?"""
        return self.get_state() == 0

    def wait_idle(self, timeout=10.0, poll=0.1):
        """等手指停下来。返回最终状态值；超时返回 None。
        Wait until the fingers stop. Returns the final state, or None on timeout."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            st = self.get_state()
            if st != 0:
                return st
            time.sleep(poll)
        return None

    def status(self) -> dict:
        """一次读回三个只读状态（初始化 / 状态 / 当前位置）——做反馈检测用。
        Read the three read-only status registers in one shot (initialised,
        state, actual position) -- this is your feedback check.

            g.status()
            {'initialized': True, 'state': 1, 'state_text': '已到达目标位置...',
             'position': 500, 'target': 500, 'moving': False}
        """
        regs = self.read_holding(self.REG_INIT_STATE, 3)
        st = regs[1] if len(regs) > 1 else None
        pos = regs[2] if len(regs) > 2 else None
        return {
            "initialized": regs[0] == 1 if len(regs) > 0 else None,
            "state": st,
            "state_text": self.STATE_TEXT.get(st, "未知 / unknown"),
            "moving": st == 0,
            "position": pos,
            "target": self.get_target_position(),
        }

    # ------------------------------------------------------------------ #
    # 常用动作 / convenience actions
    # ------------------------------------------------------------------ #
    def open(self, wait=True):
        """完全张开（1000‰）。/ Open fully (1000 permille)."""
        r = self.set_position(self.POS_MAX)
        if wait:
            self.wait_idle()
        return r

    def close(self, wait=True):
        """完全闭合（0‰）。/ Close fully (0 permille)."""
        r = self.set_position(self.POS_MIN)
        if wait:
            self.wait_idle()
        return r

    def grab(self, force=None, timeout=10.0):
        """夹紧（同时可选设定夹持力）。返回 True = 抓到了物体（状态=2）。
        Close and grip, optionally setting the force first. Returns True when an
        object was actually caught (state == 2).

        ⚠ 返回 False 只表示「没抓到东西」，不代表指令失败（空夹也会正常闭合到底）。
        ⚠ False just means nothing was caught -- the command itself can still
          have succeeded (an empty gripper closes all the way).
        """
        if force is not None:
            self.set_force(force)
        self.set_position(self.POS_MIN)
        st = self.wait_idle(timeout)
        return st == 2

    def release(self, timeout=10.0):
        """松开（张开）。返回 True = 已到位（状态 1 或 3）。
        Release (open up). Returns True when it reached position (state 1 or 3)."""
        self.set_position(self.POS_MAX)
        st = self.wait_idle(timeout)
        return st in (1, 3)

    # ------------------------------------------------------------------ #
    # 配置（改完记得 save）/ configuration (call save() afterwards)
    # ------------------------------------------------------------------ #
    def save(self):
        """保存全部参数到 Flash。耗时 1-2 秒，**期间夹爪不响应**。
        Persist all parameters to flash. Takes 1-2 s and the gripper does NOT
        answer during that time."""
        r = self.write_holding(self.REG_SAVE, 1)
        time.sleep(2.0)      # 手册明确 / manual: takes 1-2 s, no replies meanwhile
        return r

    def set_slave_address(self, addr: int, save=True):
        """改夹爪站号（0-255）。⚠ 出厂 1 会和快换冲突，务必确认站号唯一。
        Change the gripper's slave address. The factory value 1 collides with a
        default QuickLink, so make sure every device on the bus is unique."""
        if not (0 <= addr <= 255):
            raise ValueError("站号需在 0-255 之间 / address must be 0..255")
        self.write_holding(self.REG_SLAVE, addr)
        if save:
            self.save()
        self.slave = addr

    def set_baudrate(self, baud: int, save=True):
        """改夹爪波特率。⚠ 改完快换侧也要同步才能通信。
        Change the gripper baudrate. The changer side must match or nothing will
        get through."""
        if baud not in self.BAUD_CODES:
            raise ValueError(
                "不支持的波特率 / unsupported baudrate: %s，可选 / options %s"
                % (baud, self.BAUD_CODES))
        self.write_holding(self.REG_BAUD, self.BAUD_CODES.index(baud))
        if save:
            self.save()

    def io_mode_off(self, save=True):
        """关闭 IO 控制模式（纯 Modbus RTU 控制**必须**关，否则 IO 优先）。
        Turn IO mode OFF. Plain Modbus control requires this, otherwise IO mode
        takes priority and the gripper ignores your commands."""
        self.write_holding(self.REG_IO_SWITCH, 0)
        if save:
            self.save()

    def __repr__(self):
        return "<AG95 slave=%d>" % self.slave


# ══════════════════════════════════════════════════════════════════════════
#  吸盘 / 真空工作站 · Suction / vacuum station
# ══════════════════════════════════════════════════════════════════════════
class Suction(Tool):
    """电动吸盘 / 负压工作站（东莞迪吉艾牧 DGM 模块，《485 控制手册 V1.0》）。
    Electric suction / vacuum station (DGM module, "485 control manual V1.0").

    该模块本质是「4 路数字输出（继电器/晶体管）的 Modbus-RTU 从站」，
    用 FC05（写单个线圈）/ FC15（写多个线圈）把 O1~O4 置 ON/OFF。
    It is essentially a Modbus-RTU slave with 4 digital outputs, driven with
    FC05 / FC15 to switch O1..O4.

    它**不是**带位置/力控的智能夹爪，所以控制就是「打开 / 关闭某路输出」。
    It is NOT a position/force controlled gripper: control means switching a
    channel on or off.

    线圈映射（手册第 6/9 页）/ coil map:
        O1 启停1 -> 线圈 0x00        O2 控制1 -> 线圈 0x01
        O3 启停2 -> 线圈 0x02        O4 控制2 -> 线圈 0x03

    典型时序 / typical sequence（O1=启停、O2=控制 这一组）：
        吸住    suction.vacuum_on()     => O2 OFF, 然后 O1 ON
        松开    suction.release()       => O1 OFF, 然后 O2 ON
        只断真空 suction.vacuum_off()    => O1 OFF（O2 不动）
    两个动作各自「一步到位」，不用自己拼顺序。
    Each action is self-contained; you do not have to sequence the writes by hand.

    例：让 O1 输出 ON 的帧（从站 1）——
        Tx: 01 05 00 00 FF 00 8C 3A

    ⚠ 出厂示例全部用从站地址 0x01，而 QuickLink L2 也默认 0x01。
      两者在同一总线上时必须改吸盘拨码 SW1（表 3）为其他地址，否则地址冲突、
      **两条设备都不响应**。改拨码后需重新上电才生效。
    ⚠ The factory examples all use slave 1, the same as a default QuickLink. Two
      devices sharing an address means NEITHER answers. Change the suction
      module's DIP switch (SW1) and power-cycle it.
    """

    # 线圈地址（O1~O4）/ coil addresses
    O1 = 0x00   # 启停1 / start-stop 1
    O2 = 0x01   # 控制1 / control 1
    O3 = 0x02   # 启停2 / start-stop 2
    O4 = 0x03   # 控制2 / control 2

    # 语义化别名（按你真空站的实际接线对应到 O?；下面是常见约定）
    # Semantic aliases: map them to your actual wiring.
    VACUUM_CH = "O1"   # 真空启停（吸气）/ vacuum on
    RELEASE_CH = "O2"  # 破真空 / 释放 · vacuum release

    _OUTPUT_CHS = {  # 通道名 / 编号 -> 线圈地址 · channel name / number -> coil
        "O1": 0x00, "O2": 0x01, "O3": 0x02, "O4": 0x03,
        1: 0x00, 2: 0x01, 3: 0x02, 4: 0x03,
    }

    def _coil_of(self, ch):
        """通道 -> 线圈地址。接受 1..4（通道号）或 'O1'..'O4'。

        Channel to coil address. Accepts 1..4 (channel number) or 'O1'..'O4'.

        ⚠ 数字是**通道号**（1 = O1 = 线圈 0x00），不是线圈地址。
          别把 0x00 当通道传 —— 0 不是合法通道，会直接报错，避免「错一位」
          的静默事故（本库曾有过这个 bug：`output_on(1)` 实际动了 O2）。
        ⚠ The number is a CHANNEL (1 = O1 = coil 0x00), NOT a coil address. 0 is
          not a valid channel, so a silent off-by-one cannot happen. This library
          actually had that bug: output_on(1) used to move O2 instead of O1.
        """
        if ch in self._OUTPUT_CHS:
            return self._OUTPUT_CHS[ch]
        raise ValueError(
            "未知输出通道 / unknown output channel: %r，应为 1..4 或 'O1'..'O4'"
            "（数字是通道号，不是线圈地址）/ use 1..4 or 'O1'..'O4' (the number is "
            "a channel, not a coil address)" % (ch,))

    def output_on(self, ch):
        """打开某路输出（ch 取 1..4 或 'O1'..'O4'）。/ Turn one output on."""
        return self.write_coil(self._coil_of(ch), True)

    def output_off(self, ch):
        """关闭某路输出。/ Turn one output off."""
        return self.write_coil(self._coil_of(ch), False)

    def vacuum_on(self, close_release=True):
        """吸气：**先关破真空阀，再启动真空**，一次调用完成。

        Vacuum on: close the release valve first, then start the vacuum.

        为什么要先关破真空阀：上一轮 `release()` 会把 RELEASE_CH 置 ON，
        如果它一直开着，真空抽不起来（吸不住工件）。所以默认顺序是
        「RELEASE_CH -> OFF，然后 VACUUM_CH -> ON」，让 `vacuum_on()` 可反复调用。
        Why: the previous release left the release valve energised; with it still
        open the vacuum cannot build up. So we close it first, which makes
        `vacuum_on()` repeatable.

        :param close_release: 置 False 则只开真空、不动破真空阀
                              (pass False to leave the release valve untouched)
        """
        if close_release:
            self.output_off(self.RELEASE_CH)
        return self.output_on(self.VACUUM_CH)

    def vacuum_off(self):
        """只停真空，**不**破真空（工件仍靠残余负压/密封保持）。

        Stop the vacuum only — no blow-off. Use it when you want to let go of the
        vacuum generator without actively releasing the part.

        默认作用于 O1（VACUUM_CH），按实际接线改。
        """
        return self.output_off(self.VACUUM_CH)

    def release(self, stop_vacuum=True):
        """破真空 / 松开：**先停真空，再开破真空阀**，一次调用完成。

        Release: stop the vacuum FIRST, then open the release valve. One call.

        ⚠ 只写 O2 是「只开破真空阀」，真空还在抽 —— 多数真空站这样松不开工件。
          所以 `release()` 默认会先把 VACUUM_CH(O1) 置 OFF，再置 RELEASE_CH(O2) ON。
        ⚠ Writing O2 alone leaves the vacuum running, which on most vacuum stations
          means the part will NOT drop. So `release()` turns VACUUM_CH (O1) off
          first, then turns RELEASE_CH (O2) on.

        :param stop_vacuum: 置 False 则恢复旧行为（只写 O2，不动真空）
                            (pass False for the old behaviour: only write O2)
        """
        if stop_vacuum:
            self.output_off(self.VACUUM_CH)
        return self.output_on(self.RELEASE_CH)

    def all_off(self):
        """关闭全部 4 路输出（FC15 一次写 4 个线圈）。/ Turn all 4 outputs off."""
        return self.bus.write_coils(0x00, [False] * 4, slave=self.slave)

    def get_outputs(self) -> list:
        """读回 4 路输出的当前状态 -> [bool, ...]（O1..O4）。
        Read back the 4 outputs -> [bool, ...].

        ⚠ 有的模块不支持 FC01，读不回来会超时；这只是反馈，不影响写入。
        ⚠ Some modules do not implement FC01, in which case this times out. It is
          feedback only and does not affect writing.
        """
        return self.bus.read_coils(0x00, 4, slave=self.slave)
