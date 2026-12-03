#!/usr/bin/env python
# coding=utf-8
"""Rig —— 傻瓜式总控：「快换 + 末端工具」一行连好，随手就调。
Rig -- the one-liner front door: connect the changer and its end-effector tool,
then just use it.

设计目标 / design goal：不用记站号、不用写「找串口 / connect / 挂工具」的样板。
你平时只需要记住**两个名字**：
You should never have to remember slave addresses or write connection
boilerplate. For day-to-day work you only need TWO names:

    rig.ready()       锁定快换 + 工具侧上电 + 夹爪自动初始化（三步幂等）
    rig.unlock()      解锁快换，卸下工具

要看状态 / to look at things:
    rig.status()      快换 + 工具的完整状态
    rig.link          「走的是哪条链路」的一句话描述

工具句柄 / tool handles（日常用不到，调试时有用）：
    rig.gripper       AG-95 夹爪（总线上没探测到则为 None）
    rig.tool          「主力工具」= gripper（有夹爪时），否则 suction
    rig.suction       吸盘（仅在显式指定时挂载）

── 最简用法（走 UR 机械臂工具法兰的 485，推荐，不用往末端拉线）────────
── Minimal usage over the UR tool-flange 485 (recommended: no extra cable) ──

    from quicklink_l2 import Rig

    rig = Rig(ur="192.168.56.101")
    rig.ready()                 # 锁定 + 上电 + 夹爪初始化（幂等，重复调没事）

    rig.gripper.open()          # 张开到 1000‰
    rig.gripper.grab(force=60)  # 夹紧；抓到了返回 True
    rig.gripper.move_to(500)    # 开到一半，返回实际停住的位置（反馈检测）
    rig.gripper.release()       # 松开

    rig.unlock()                # 解锁（工具会脱开，先托住！）

── USB 转 485 接在电脑上（开发调试）/ USB-to-485 on your PC (development) ──

    rig = Rig()                 # 自动找串口、自动认快换站号
    rig = Rig(port="COM4")      # 指定串口（站号仍自动探测）
    rig = Rig(port="COM4", quickchange_slave=2, tool_slave=1)   # 全部精确指定

── 显式指定工具（自动探测不到时）/ explicit tool (when auto-detect fails) ──

    rig = Rig(tool="suction", tool_slave=2)     # 吸盘不做自动探测
    rig = Rig(tool=None)                        # 不挂任何工具

Also available / 另外还有：rig.bus / rig.scan_tools() / rig.wait_tool(5)，
给「用你们自己的工具驱动」的场合。

────────────────────────────────────────────────────────────────────────
  ★ 顺序很重要 / Order matters
────────────────────────────────────────────────────────────────────────
工具能被通信，必须**同时**满足「快换已锁定」+「工具侧 24V 已上电」。
缺一条，工具在总线上就是不存在的：发什么都是超时，**不是它坏了**。
A tool is reachable only when the changer is locked AND the tool side is
powered. Miss either one and the tool simply is not on the bus -- every request
times out. It does not mean the tool is broken.

而且夹爪**每次工具侧重新上电都会回到「未初始化」**（红灯闪），此时发位置
指令会被异常 0x04 拒绝。`rig.ready()` 默认帮你把初始化也做了。
A gripper also resets to "uninitialised" (red blinking LED) on EVERY tool-side
power cycle, and then rejects position commands with exception 0x04. rig.ready()
does that initialisation for you by default.

所以顺序永远是 / so the order is always:

    rig.ready()   →   然后再发开合/位置指令

────────────────────────────────────────────────────────────────────────
  ⚠ 安全边界（务必分清）/ Safety boundary
────────────────────────────────────────────────────────────────────────
本库**从不**发送机械臂运动指令。`lock()`/`unlock()`/夹爪开合动的是**末端
机构**，机械臂本体不会动；UR 侧只做「开工具通信 / 读状态」。
This library NEVER sends robot motion commands. lock()/unlock() and gripper
actuation move the END-EFFECTOR only; the UR side only enables tool
communication and reads status.

即便有人往 ur_utils 里塞 movel，也会被 safety 模块默认拦下（见
quicklink_l2.safety）。但末端机构动作同样可能夹到人或撞到工装 ——
执行前确认人手已离开。
Even so, end-effector motion can pinch fingers or hit fixtures: make sure hands
are clear before actuating.
"""

import os
import time

from . import protocol as P
from . import ur as ur_utils
from .bus import ModbusBus
from .driver import QuickLink, QuickLinkError
from .tool import AG95, Suction

__all__ = ["Rig", "set_verbose", "is_verbose"]

# 过程信息开关：默认**关**（成功路径不打印，失败照常打印）。
# Routine-message switch: OFF by default -- success is quiet, failure is loud.
# QUICKLINK_VERBOSE=1 可打开 / set QUICKLINK_VERBOSE=1 to turn it on.
_VERBOSE = os.environ.get("QUICKLINK_VERBOSE", "").strip().lower() not in (
    "", "0", "false", "no", "off")


class Rig:
    """一套「快换 + 末端工具」系统的总控对象。
    Front door for one QuickLink plus its end-effector tool.

    quickchange —— 已连接的快换（QuickLink 实例）。它的方法在 Rig 上**直接可用**：
                   rig.lock() / rig.unlock() / rig.power_on() / rig.power_off() /
                   rig.ensure_locked() / rig.status() 都是显式提供的（IDE 补全能
                   看到）；其余方法（get_error_code / get_temperature 等）也能
                   直接调 —— 由 __getattr__ 自动转发给快换。
                   The connected QuickLink. Its methods are usable right here:
                   lock / unlock / power_on / power_off / ensure_locked / status are
                   explicit (visible to IDEs); the rest (get_error_code,
                   get_temperature, ...) still work via automatic forwarding.
    gripper    —— 挂载的 AG-95 夹爪（AG95 实例）；总线上没有就是 None。
                   The attached AG-95 gripper; None when none was detected.
    suction    —— 吸盘（Suction 实例）；仅在显式指定 tool='suction' 时挂载。
                   The suction module, only mounted when explicitly requested.
    tool       —— 「主力工具」= gripper（有夹爪时），否则 suction。
                   The "primary tool": gripper when present, otherwise suction.

    判空用 `rig.gripper is None`，或者读起来顺口一点用 has_gripper / has_tool
    / has_suction：

        if rig.gripper:              # 或 if rig.has_gripper:
            rig.gripper.open()

    bus        —— 同一根总线的通用 Modbus 客户端（给**你们自己的**工具驱动用）。
                   Generic Modbus client for YOUR OWN tool driver.
    """

    def __init__(self, port=None, quickchange_slave=None, tool="auto",
                 tool_slave=None, baudrate=P.DEFAULT_BAUDRATE, timeout=1.0,
                 connect=True, ur=None, ur_port=None):
        """ur —— UR 机械臂 IP（如 "192.168.56.101"）。给了它就优先走工具法兰
        485 的 TCP 转发口，忽略 port。
        ur -- UR robot IP. When given, the tool-flange 485 TCP port is used and
        `port` is ignored.

        tool —— "auto"（默认，只自动探测夹爪）/ "gripper" / "suction" / None。
        tool_slave —— 显式指定工具站号，跳过自动探测。
        """
        self.port = port
        self.ur_host = ur
        self.ur_port = ur_port or P.DEFAULT_UR_TOOL_PORT
        self.baudrate = baudrate
        self.timeout = timeout
        self.quickchange = None      # QuickLink
        self.gripper = None          # AG95
        self.suction = None          # Suction
        self.tool = None             # 主力工具句柄 / primary tool handle
        self._tool_intent = tool     # 记住工具意图，ready() 重扫时用 / for rescans
        if connect:
            self.connect(port=port, quickchange_slave=quickchange_slave,
                         tool=tool, tool_slave=tool_slave)

    # ------------------------------------------------------------------ #
    # 连接 / 关闭 · Connect & close
    # ------------------------------------------------------------------ #
    def connect(self, port=None, quickchange_slave=None, tool="auto",
                tool_slave=None):
        """（重新）连接：找快换 -> 找挂载的工具。失败抛 QuickLinkError。
        (Re)connect: find the changer, then find the attached tool. Raises
        QuickLinkError on failure.
        """
        self._tool_intent = tool
        if self.quickchange is not None:
            self.close()

        # 1) 快换：站号未知则全盘探测（自动遍历串口 + 站号 1..8）
        #    Unknown address -> full probe (serial ports, then addresses 1..8)
        if self.ur_host:
            # 先尝试开启 TCI + 法兰 24V（PolyScope X 上这是**运行时**设置，
            # 只有示教器程序在跑时才真正生效；这里发一次作无害兜底——失败不
            # 阻断，由随后的探测给出准确报错。官方 URCapX README 的稳妥做法
            # 仍是在示教器程序里放 Script 节点并保持运行）。
            # Best-effort TCI + 24 V enable first. On PolyScope X this is a
            # RUNTIME setting that only sticks while a pendant program runs;
            # failures here are swallowed -- the probe gives the real error.
            try:
                ur_utils.enable_tool_communication(self.ur_host)
            except Exception:
                pass
            if quickchange_slave is None:
                ql = QuickLink.find_ur(self.ur_host, self.ur_port,
                                       timeout=self.timeout)
            else:
                ql = QuickLink(ur_host=self.ur_host, ur_port=self.ur_port,
                               slave=quickchange_slave,
                               timeout=self.timeout).connect()
        elif port is None and quickchange_slave is None:
            ql = QuickLink.find(baudrate=self.baudrate)
        elif quickchange_slave is None:
            ql = QuickLink(port=port, baudrate=self.baudrate,
                           timeout=self.timeout).connect()
        else:
            ql = QuickLink(port=port, slave=quickchange_slave,
                           baudrate=self.baudrate, timeout=self.timeout).connect()
        self.quickchange = ql
        self.port = ql.port

        # 2) 工具：默认 auto 自动找 AG-95；tool=None 表示不挂工具
        #    Tools: "auto" scans for an AG-95; tool=None mounts nothing.
        if tool is None:
            return self
        if tool_slave is not None:
            self._attach(tool, tool_slave)
        elif tool in ("auto", "gripper"):
            self.gripper = self._scan_gripper()
            self.tool = self.gripper
        elif tool == "suction":
            self.suction = self._scan_suction()
            self.tool = self.suction
        else:
            raise ValueError(
                "tool 应为 'auto' / 'gripper' / 'suction' / None，"
                "收到 %r / tool must be 'auto'|'gripper'|'suction'|None, got %r"
                % (tool, tool))
        return self

    def _attach(self, tool, slave):
        """按名字显式挂载工具（不探测）。tool: 'gripper' | 'suction'。
        Mount a tool by name without probing."""
        if tool in ("gripper", "auto"):
            self.gripper = AG95(self.quickchange, slave=slave)
            self.tool = self.gripper
        elif tool == "suction":
            self.suction = Suction(self.quickchange, slave=slave, name="suction")
            self.tool = self.suction
        else:
            raise ValueError(
                "tool 应为 'gripper' / 'suction' / 'auto' / None，收到 %r / "
                "tool must be 'gripper'|'suction'|'auto'|None, got %r"
                % (tool, tool))

    # ------------------------------------------------------------------ #
    # 工具识别 / tool identification（★ 全部只读 / all read-only）
    # ------------------------------------------------------------------ #
    def _tool_signatures(self, timeout=0.3, slaves=range(1, 9)):
        """只读探测总线上「除快换以外」所有会应答的站号。

        Read-only probe of every slave on the bus other than the changer.

        返回 {站号: 状态寄存器列表}。**只发 FC03 读命令，绝不会让工具有动作。**
        Returns {slave: status registers}. Only FC03 reads are sent, so nothing
        can ever actuate.

        ⚠ 工具必须「已锁定 + 工具侧已上电」才会应答 —— 先 rig.ready()。
        ⚠ A tool only answers once the changer is locked and the tool side is
          powered, so call rig.ready() first.
        """
        own = self.quickchange.slave if self.quickchange else None
        found = {}
        for addr in slaves:
            if addr == own:                  # 跳过快换自己 / skip the changer
                continue
            g = AG95(self.quickchange, slave=addr)
            try:
                regs = g.read_holding(AG95.REG_INIT_STATE, 3, timeout=timeout)
            except Exception:
                continue                     # 无应答 / 非该类型工具
            if len(regs) >= 3:
                found[addr] = regs
        return found

    @staticmethod
    def _looks_like_ag95(regs) -> bool:
        """特征校验：初始化态 0/1、运动态 0..3、位置 0..1000。
        Signature check: init state 0/1, motion state 0..3, position 0..1000."""
        return (len(regs) >= 3 and regs[0] in (0, 1)
                and regs[1] in (0, 1, 2, 3) and 0 <= regs[2] <= 1000)

    def _scan_gripper(self, timeout=0.3):
        """在快换透传的总线上找 AG-95 夹爪。

        Find an AG-95 gripper on the bus the changer forwards to.

        ⚠ 工具侧没锁定/没上电时夹爪不通信（扫了也白扫），此时直接跳过，
        由 ready() 完成「锁定+上电」后再自动重扫。
        ⚠ While unlocked/unpowered the gripper cannot talk, so the scan is
        skipped and ready() re-scans after locking and powering up.
        """
        try:
            tool_live = (self.quickchange.get_lock_status()
                         and self.quickchange.get_power_status())
        except QuickLinkError:
            tool_live = True            # 状态读不到时不阻塞，照常扫 / do not block
        if not tool_live:
            _log("[Rig] 快换未锁定/工具侧未上电，暂不扫描夹爪"
                 "（rig.ready() 锁定+上电后会自动重扫）/ "
                 "changer not locked or tool side not powered -- skipping the "
                 "scan; rig.ready() will rescan afterwards")
            return None

        sigs = self._tool_signatures(timeout=timeout)
        for addr, regs in sorted(sigs.items()):
            if self._looks_like_ag95(regs):
                _log(f"[Rig] 总线上发现夹爪 AG-95 @ 站号 {addr} / "
                     f"found AG-95 gripper at slave {addr}")
                return AG95(self.quickchange, slave=addr)

        # 没认出来：把现象说清楚，别让人以为工具坏了
        # Nothing recognised: explain what we saw instead of looking broken.
        if sigs:
            others = ", ".join(str(a) for a in sorted(sigs))
            _log(f"[Rig] 站号 {others} 有应答，但特征不像 AG-95 夹爪 —— "
                 f"可能是吸盘/其他工具。要挂上它请显式指定："
                 f"Rig(tool='suction', tool_slave=<站号>) / "
                 f"slave(s) {others} answered but do not look like an AG-95; "
                 f"mount it explicitly with Rig(tool='suction', tool_slave=...)")
        else:
            _log("[Rig] 总线上没发现夹爪（gripper=None）—— 也可能是还没锁紧/"
                 "工具侧没上电，或确实没装工具；可用 tool_slave= 显式指定 / "
                 "no gripper found (gripper=None); it may also be unlocked or "
                 "unpowered, or no tool fitted. Use tool_slave= to force one")
        return None

    def _scan_suction(self):
        """吸盘（DGM 等）无法安全自动识别，必须显式给 tool_slave。
        A suction module cannot be identified safely on its own, so its slave
        address must be given explicitly."""
        raise QuickLinkError(
            "吸盘不做自动探测（写错站号会误动作）。请用 "
            "Rig(..., tool='suction', tool_slave=<站号>) 显式指定。 / "
            "No auto-detection for suction modules (a wrong address could "
            "actuate something). Pass tool='suction', tool_slave=<addr>.")

    # ------------------------------------------------------------------ #
    # 末端工具句柄 / end-effector handles
    # ------------------------------------------------------------------ #
    # gripper / tool / suction 就是**普通属性**：有工具时是对象，没有时是 None，
    # 所以 `rig.gripper is None` 这种判空写法一直有效。
    # 下面三个布尔量只是给「有没有」提供个读起来顺口的写法。
    # gripper / tool / suction are plain attributes: the object, or None, so
    # `rig.gripper is None` always works. The three flags below are just a
    # friendlier spelling of that same check.
    @property
    def has_gripper(self) -> bool:
        """总线上有夹爪吗？/ is a gripper mounted?"""
        return self.gripper is not None

    @property
    def has_suction(self) -> bool:
        """总线上有吸盘吗？/ is a suction module mounted?"""
        return self.suction is not None

    @property
    def has_tool(self) -> bool:
        """有末端工具吗？/ is any end-effector mounted?"""
        return self.tool is not None

    def close(self):
        """关闭链路。工具与总线对象共享同一条链路，无需单独关。
        Close the link. Tools and the bus share it, so nothing else to close."""
        if self.quickchange is not None:
            self.quickchange.close()

    def __enter__(self):
        if self.quickchange is None or not self.quickchange.ser \
                or not self.quickchange.ser.is_open:
            self.connect()
        return self

    def __exit__(self, *a):
        self.close()

    # ------------------------------------------------------------------ #
    # 快换动作 —— 显式列出，方便 IDE 补全 / help() / 类型检查
    # Changer actions, listed explicitly so IDEs and help() can see them
    # ------------------------------------------------------------------ #
    # 这些方法以前只靠 __getattr__ 转发：调用**完全正常**，但 IDE 补全里看不到，
    # dir(rig) 也没有，类型检查器还会报错。现在显式写出来，行为与转发版一字不差。
    # __getattr__ 仍然保留作兜底 —— 快换的其余方法照样能直接调。
    # These used to exist only through __getattr__ forwarding: they always worked,
    # but were invisible to IDEs and type checkers. Behaviour is unchanged, and
    # __getattr__ still forwards everything else.

    def _ql(self):
        """取已连接的快换对象；没连上就给一句人话，而不是 None.unlock() 那种报错。
        Return the connected changer, or raise a readable error instead of letting
        the caller hit a bare ``NoneType has no attribute``."""
        if self.quickchange is None:
            raise QuickLinkError(
                "快换还没连上 / the changer is not connected —— 先 rig.connect()"
                "（或用 Rig(ur='<IP>') / Rig() 直接连上）/ call rig.connect() first")
        return self.quickchange

    def lock(self, timeout=8.0):
        """锁定快换。★ 锁上之后**工具侧会自动上电**（实测联动）。
        Lock the changer. On success the tool side powers up automatically.

        ⚠ 锁定机构里是钢珠，机械动作约 0.7 s 才回帧，timeout 别设太小。
        ⚠ 日常不需要单独调它 —— rig.ready() 已经把「锁定 + 上电 + 夹爪初始化」
          串成一步（幂等）。
        """
        return self._ql().lock(timeout=timeout)

    def unlock(self, timeout=8.0):
        """★ 解锁快换（工具侧会自动断电）。
        Unlock the changer; the tool side is powered down automatically.

            rig.unlock()          # ⚠ 工具会脱开，先托住！

        ⚠⚠ 解锁后工具会**物理脱开**，请先用手托住再调它。
        ⚠ 解锁后工具侧断电，夹爪**零点丢失**（回到未初始化）。要再控制工具，
          必须重新 rig.ready() —— 它会自动重新初始化夹爪。
        """
        return self._ql().unlock(timeout=timeout)

    def ensure_locked(self, timeout=8.0):
        """已经锁着就直接返回 True，没锁才锁一次（幂等）。
        Return True when already locked; otherwise lock once (idempotent)."""
        return self._ql().ensure_locked(timeout=timeout)

    def power_on(self, timeout=5.0):
        """只给工具侧 24V 上电（**不**碰快换锁）。日常请用 rig.ready()。
        Power the tool side only (does not touch the lock); prefer rig.ready().

        ⚠ 快换没锁上时工具根本不在总线上，单独上电通常没用。
        """
        return self._ql().power_on(timeout=timeout)

    def power_off(self, timeout=5.0):
        """只给工具侧断电（**不**解锁快换）。
        Power the tool side down (does not unlock the changer)."""
        return self._ql().power_off(timeout=timeout)

    # ------------------------------------------------------------------ #
    # 总线（给**你们自己的**工具驱动用）
    # Bus (for YOUR OWN tool driver)
    # ------------------------------------------------------------------ #
    @property
    def bus(self) -> ModbusBus:
        """同一根 485 总线上的 Modbus 客户端 —— 共享快换已建立的那条连接。
        The Modbus client on the very same 485 bus, sharing the connection the
        changer already opened.

            bus = rig.bus
            bus.slave = 1                    # 你们工具的站号 / your tool's slave
            bus.write_register(0x0103, 500)  # 目标位置 / target position
            pos = bus.read_registers(0x0202, 1)[0]

        ⚠ 一条总线只能有一个主人：不要在你们的代码里再 open 一个串口，
          也不要再连一条到 54321 的 TCP（会互相吃字节，并触发转发器静默态）。
        ⚠ One bus, one master. Do not open another serial port or a second TCP
          connection to 54321: they steal each other's bytes and trigger the
          forwarder's silent window.
        """
        return self.quickchange.bus

    def scan_tools(self, slaves=range(1, 9), timeout=0.25):
        """扫描总线上除快换之外的所有从站 —— 确认「工具上线了没有」。
        Scan for every slave other than the changer, to confirm your tool has
        come online.

        返回 {站号: {...}}；快换自己的站号会被跳过。
        Returns {slave: {...}}; the changer's own address is skipped.

        ⚠ 只做**只读** FC03 探测，绝不会让工具有任何动作。
        ⚠ Read-only FC03 probing; it can never actuate anything.
        """
        own = self.quickchange.slave if self.quickchange else None
        found = {}
        for addr in slaves:
            if addr == own:
                continue                     # 快换自己，不算工具
            if self.bus.probe(addr, timeout=timeout):
                found[addr] = {"slave": addr, "fc03": True, "type": "unknown"}
        return found

    def wait_tool(self, timeout=5.0, poll=0.3, slaves=range(1, 9)):
        """等末端工具上线（上电后通常要零点几秒启动）。返回发现的站号列表。
        Wait for an end-effector to appear (it needs a moment to boot after
        power-up). Returns the list of addresses found.

        返回空列表 = 超时也没等到 —— 多半是「没装工具 / 没锁紧 / 工具侧没上电」。
        An empty list means nothing appeared: no tool fitted, not locked, or the
        tool side is not powered.
        """
        deadline = time.time() + timeout
        while True:
            found = sorted(self.scan_tools(slaves=slaves))
            if found or time.time() >= deadline:
                return found
            time.sleep(poll)

    # ------------------------------------------------------------------ #
    # ★ 常用动作（rig.xxx 直接转发给快换）
    # ★ Everyday actions (forwarded straight to the QuickLink)
    # ------------------------------------------------------------------ #
    def ready(self, lock_timeout=8.0, auto_init=True, rescan_delays=(0.25, 0.5),
              wait_tool=0.0):
        """把系统弄到「可干活」状态：锁定快换 + 工具侧 24V 上电 + 夹爪初始化。
        Bring the system to a working state: lock the changer, power the tool
        side, and initialise the gripper.

        三步**全部幂等** —— 装好新工具后、或每个工作循环开始前调一次都行。
        All three steps are IDEMPOTENT: call it once after fitting a tool, or at
        the start of every cycle, whichever you prefer.

          1) 锁定快换（未锁才锁）/ lock the changer if not already locked;
          2) 工具侧 24V 上电（没电才上）/ power the tool side if not already on;
          3) 夹爪未初始化则自动 initialize()（auto_init=False 关闭）
             / auto-initialise the gripper if needed (disable: auto_init=False).

        构造 Rig() 时若因未锁定/未上电没找到夹爪，这里会**自动重扫**
        （工具上电后需要零点几秒启动，rescan_delays 控制重扫节奏；不想等待传 ()）。
        If the gripper was not found at construction time (because the changer
        was unlocked/unpowered), it is re-scanned here automatically. The tool
        needs a moment to boot after power-up; rescan_delays controls the retry
        rhythm. Pass () to skip waiting.

        wait_tool —— >0 时，再等这么多秒直到总线上出现末端工具，并打印站号。
                      When > 0, also wait that long for an end-effector to appear
                      and print its address.

        返回 True = 就绪；False = 锁定或上电未完成（工具装好了吗？）。
        Returns True when ready; False when locking or power-up did not complete
        (is the tool actually fitted?).
        """
        ql = self.quickchange
        if ql is None or ql.ser is None or not ql.ser.is_open:
            self.connect()
            ql = self.quickchange
        if not ql.get_lock_status():
            if not ql.lock(lock_timeout):
                _warn("[Rig] ⚠ 锁定未完成 —— 工具侧板装好了吗？"
                     "（无工具时硬件互锁不允许完全锁定）/ "
                     "lock did not complete -- is the tool fitted? Without a "
                     "tool the hardware interlock prevents full locking")
                return False
        if not ql.get_power_status():
            if not ql.power_on():
                _warn("[Rig] ⚠ 工具侧上电未成功 / tool-side power-up failed")
                return False

        # 上电后夹爪要一小段启动时间；构造时没扫到的，现在重扫
        # The gripper needs a moment to boot; rescan if the constructor missed it
        if self.gripper is None and self._tool_intent in ("auto", "gripper"):
            for delay in rescan_delays:
                time.sleep(delay)
                g = self._scan_gripper()
                if g is not None:
                    self.gripper = g
                    self.tool = g
                    break

        # 夹爪每次重新上电后都回到「未初始化」（零点丢失），必须先标定，
        # 否则位置指令会被异常 0x04 拒绝。默认自动初始化（约 1-2 秒）。
        # A gripper resets to uninitialised on every power cycle, so it must be
        # calibrated before any position command (exception 0x04 otherwise).
        if self.gripper is not None and auto_init:
            try:
                if not self.gripper.is_initialized():
                    _log("[Rig] 夹爪未初始化，自动初始化中…（约 1-2 秒）/ "
                         "gripper not initialised, initialising (about 1-2 s)")
                    if self.gripper.initialize():
                        _log("[Rig] 夹爪初始化完成 / gripper initialised")
                    else:
                        _warn("[Rig] ⚠ 夹爪初始化超时，位置指令可能被拒绝"
                             "（可手动 rig.gripper.initialize() 重试）/ "
                             "gripper initialisation timed out; position "
                             "commands may be rejected. Retry with "
                             "rig.gripper.initialize()")
            except Exception as e:
                _warn(f"[Rig] ⚠ 夹爪初始化失败 / gripper init failed：{e}")

        # ★ 扫不到工具必须**说出来**：快换锁定+上电都成功了，但工具不在总线上，
        #   这仍然会让后面的 rig.gripper.open() 撞上 None.open()。不要静默返回。
        # ★ Say it out loud when no tool shows up: the changer may have locked and
        #   powered fine, yet the tool is absent -- and that is exactly what turns
        #   a later rig.gripper.open() into None.open(). Never return silently.
        if self.tool is None and self._tool_intent is not None:
            _warn("[Rig] ⚠ 已锁定+已上电，但总线上没扫到末端工具。"
                 "rig.gripper / rig.tool 现在是 None —— 检查工具是否真的装好/"
                 "对位到位，或用 tool_slave=<站号> 显式指定。 / "
                 "Locked and powered, but no end-effector was found on the bus, "
                 "so rig.gripper / rig.tool are None. Check the tool is really "
                 "fitted, or pass tool_slave=<addr>.")

        if wait_tool:
            found = self.wait_tool(timeout=wait_tool)
            if found:
                _log("[Rig] 总线上发现末端工具 / tool(s) on the bus: "
                     + ", ".join(str(a) for a in found)
                     + "  → 用 rig.bus.slave 指定站号 / set rig.bus.slave")
            else:
                _warn("[Rig] ⚠ 总线上没发现末端工具（%ss 超时）/ "
                     "no tool appeared within %ss" % (wait_tool, wait_tool))
        return True

    def status(self) -> dict:
        """综合状态：快换（锁定/供电/温度/固件/错误…）+ 工具。
        Combined status: the changer (lock, power, temperature, firmware, error
        code ...) plus the tool.

        实测提醒 / field note：错误码 1 是**可自行恢复的状态性故障**，
        看到它先复测一次再判断，报错时快换往往仍能正常锁紧并供电。
        Error code 1 is a SELF-RECOVERABLE state fault: re-read before acting on
        it. The changer often still locks and powers the tool correctly.
        """
        st = self.quickchange.status()
        if self.gripper is not None:
            try:
                st["tool"] = {"type": "gripper", "slave": self.gripper.slave,
                              **self.gripper.status()}
            except Exception as e:
                st["tool"] = {"type": "gripper", "slave": self.gripper.slave,
                              "error": str(e)}
        elif self.suction is not None:
            st["tool"] = {"type": "suction", "slave": self.suction.slave}
        else:
            st["tool"] = None
        return st

    def __getattr__(self, name):
        # rig.lock() / rig.unlock() / rig.power_on() … 直接转发给快换
        # Forward lock/unlock/power_on/... straight to the QuickLink
        ql = self.__dict__.get("quickchange")
        if ql is not None and hasattr(ql, name):
            return getattr(ql, name)
        if ql is None:
            # 还没连上：几乎所有属性（含 rig.bus）都是这个原因失败。
            # 直接说清楚，别让用户看到「Rig 没有 bus 属性」这种误导信息。
            # Not connected yet -- that is why almost any attribute (including
            # rig.bus) is missing. Say so instead of the misleading
            # "Rig has no attribute".
            raise AttributeError(
                f"还没连上快换，{name!r} 现在不可用 / not connected yet, so {name!r} "
                f"is unavailable —— 先 rig.connect()（或用 Rig(ur='<IP>') / Rig() "
                f"直接连）/ call rig.connect() first.")
        raise AttributeError(
            f"{type(self).__name__!r} 没有 {name!r} / has no attribute {name!r}"
            f"（快换方法可用 rig.lock() 等 / QuickLink methods are forwarded, "
            f"e.g. rig.lock()）")

    def __repr__(self):
        parts = ["<Rig"]
        if self.quickchange:
            link = f"UR {self.quickchange.port}" if self.ur_host \
                else self.quickchange.port
            parts.append(f"快换/QuickLink@{link} 站号/slave {self.quickchange.slave}")
        if self.gripper:
            parts.append(f"夹爪/gripper@站号/slave {self.gripper.slave}")
        elif self.suction:
            parts.append(f"吸盘/suction@站号/slave {self.suction.slave}")
        else:
            parts.append("无工具/no tool")
        parts.append(">")
        return " ".join(parts)

    @property
    def link(self):
        """当前链路的一句话描述（串口 / UR 法兰 TCP）。
        One-line description of the current link (serial / UR flange TCP)."""
        return self.quickchange.ser.description if self.quickchange \
            else "未连接 / not connected"


def _log(msg):
    """库内成功类信息的统一输出点 —— **默认静默**。

    The single place the library prints routine success messages from. It is
    QUIET by default: a normal run should not narrate every step.

    ⚠ 失败/异常信息不走这里，走 `_warn()` —— 那些**必须**打印出来。
    ⚠ Failures do NOT go through here; they use `_warn()` and are always shown.

    需要看细节时（排障、demo）：
    To see the details (troubleshooting, demos):
        quicklink_l2.set_verbose(True)
    """
    if _VERBOSE:
        print(msg)


def _warn(msg):
    """库内失败/异常信息的统一输出点 —— **始终打印**。

    The single place the library prints failures from -- ALWAYS shown. Success
    is silent, failure is loud: that is the whole point of a quiet default.
    """
    print(msg)


def set_verbose(flag=True):
    """打开/关闭库内的过程信息（成功路径）。

    Turn the library's routine progress messages on or off. Off by default, so
    a normal run prints nothing unless something goes wrong.

        from quicklink_l2 import set_verbose
        set_verbose(True)        # 排障时看全过程 / see every step

    也可用环境变量 / or via environment variable:
        QUICKLINK_VERBOSE=1
    """
    global _VERBOSE
    _VERBOSE = bool(flag)
    return _VERBOSE


def is_verbose():
    """当前是否打印过程信息 / whether routine messages are on."""
    return _VERBOSE
