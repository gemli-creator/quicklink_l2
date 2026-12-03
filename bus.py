#!/usr/bin/env python
# coding=utf-8
"""通用 Modbus RTU 总线客户端 —— 给「末端工具」用，复用快换那一条 485 链路。
Generic Modbus RTU bus client -- for END-EFFECTOR tools, sharing the QuickLink's
one and only RS-485 link.

═══════════════════════════════════════════════════════════════════════════
  为什么需要这个文件 / Why this file exists
═══════════════════════════════════════════════════════════════════════════
快换（QuickLink L2）和末端工具（AG-95 夹爪、吸盘…）挂在**同一条 485 总线**上，
各自有独立的 Modbus 站号（快换默认 2，工具常见 1）。
The QuickLink and the end-effector tools live on the SAME RS-485 bus, each with
its own Modbus slave address (QuickLink usually 2, tools usually 1).

★★★ 一条总线只能有一个「主人」/ ONE BUS, ONE MASTER ★★★
  无论这条总线是 USB-485 适配器还是 UR 法兰的 TCP 54321 转发，都**只能有一
  个连接对象**。如果你们自己的夹爪驱动也去开一个串口 / 再连一条 TCP：
    * 串口：两个 Serial 对象抢同一个 COM 口，字节会被对方吃掉；
    * UR 法兰：实测并发两条 TCP 到 54321 会互相干扰（URCapX 文档也写明
      ttyTool 是共享资源）；更糟的是「连上不发数据就关掉」会触发转发器的
      **瞬时静默态**（约 0.6 秒一个字节都不回）。
  ⇒ 正确做法：**让你们的工具代码用这个对象**，不要再自己开链路。
  Whether the bus is a USB-485 adapter or the UR flange TCP forwarder, there may
  be exactly ONE connection object. Opening a second serial handle or a second
  TCP connection steals bytes from the first and, on the UR forwarder, triggers a
  ~0.6 s silent window. Let your tool code use this object instead.

═══════════════════════════════════════════════════════════════════════════
  怎么用 / How to use
═══════════════════════════════════════════════════════════════════════════
    from quicklink_l2 import Rig

    rig = Rig(ur="192.168.56.101")   # 或 Rig(port="COM4")
    rig.ready()                      # ★ 必须先做：锁定 + 工具侧 24V 上电
    bus = rig.bus                    # 同一根总线，站号 1（你们的夹爪）

    bus.write_register(0x0100, 0x01, slave=1)   # 例如 AG-95 初始化
    bus.write_register(0x0101, 60,   slave=1)   # 夹持力
    bus.write_register(0x0103, 500,  slave=1)   # 目标位置（千分比）
    pos = bus.read_registers(0x0202, 1, slave=1)[0]

需要更细的控制（自己攒帧）？直接用事务接口，帧里自带 CRC：
Need finer control (hand-built frames)? Use the transaction call; frames carry
their own CRC:

    from quicklink_l2 import append_crc
    frame = append_crc(bytes([1, 0x10, 0x01, 0x00, 0x00, 0x02, 0x04,
                              0x00, 0x3C, 0x01, 0xF4]))
    resp = bus.transaction(frame)

═══════════════════════════════════════════════════════════════════════════
  ★ 时序上必须先 ready() / Ordering: ready() comes FIRST
═══════════════════════════════════════════════════════════════════════════
工具要能被通信，必须**同时**满足两条：① 快换已锁定（物理接通）② 工具侧 24V
已上电。缺一条，工具在总线上就是不存在的 —— 发什么都是超时，不是它坏了。
A tool is reachable only when the QuickLink is locked AND the tool side is
powered. Miss either one and the tool simply is not on the bus: every request
times out, no matter how correct your frame is.

另外：AG-95 这类夹爪**每次工具侧重新上电都会回到「未初始化」**，未初始化时发
位置指令会被从站以异常 0x04 拒绝。所以顺序永远是：
Also, grippers like the AG-95 return to the "uninitialised" state on every tool-
side power cycle, and reject position commands with exception 0x04 until they are
initialised again. So the order is always:

    rig.ready()                 # 锁定 + 上电
    → 你们的驱动做 initialize()  # 标定零点
    → 然后再发位置/力指令

═══════════════════════════════════════════════════════════════════════════
  ⚠ 两个常踩的协议坑 / Two protocol traps
═══════════════════════════════════════════════════════════════════════════
1. **CRC 字节序**：Modbus RTU 标准是**低字节在前**，但不少第三方库默认高字节
   在前。本库用低字节在前（`append_crc`）。帧对不上时先查这里。
   Modbus RTU transmits the CRC low byte first. Some libraries default to the
   opposite. Everything here uses low byte first -- check this first if frames
   never match.
2. **别用 FC01 判断从站在不在**：AG-95 只支持 03/04/06/0x10，**不支持读线圈
   FC01**，用 FC01 探测会把好好的夹爪判成「不存在」。用本模块的 `probe()`
   （默认 FC03）。
   Do not probe with FC01: the AG-95 supports 03/04/06/0x10 only, so an FC01
   probe reports a perfectly healthy gripper as missing. Use probe(), which
   defaults to FC03.
"""

import time

from . import protocol as P
from .transport import TransportError

__all__ = ["ModbusBus", "ModbusBusError"]


class ModbusBusError(IOError):
    """总线层错误（无应答 / CRC 错 / 从站异常）。
    Bus-layer error: no reply, CRC mismatch, or a Modbus exception response.

    kind —— 供上层分支处理 / lets callers branch without string matching:
        "no_reply"      零字节返回（站号不存在 / 没上电 / 总线不通）
                        zero bytes came back
        "crc"           CRC 校验失败 / CRC mismatch
        "slave_mismatch"响应站号与请求不符 / reply from the wrong slave
        "exception"     从站回了 Modbus 异常帧（此时 func/code 有意义）
                        the slave returned a Modbus exception frame
    """

    # 从站异常时附带 func/code，便于上层按异常码分支处理。
    # func/code are attached on exception responses so callers can branch.
    def __init__(self, message, func=None, code=None, kind=None):
        super().__init__(message)
        self.func = func
        self.code = code
        self.kind = kind


class ModbusBus:
    """一条 485 总线上的通用 Modbus RTU 主站。
    A generic Modbus RTU master on one RS-485 bus.

    线程安全 / Thread safety：**不保证**。整条总线是共享资源，同一时刻只能有
    一个请求在飞 —— 多线程调用请自行加锁。
    NOT thread-safe. The bus is a shared resource and only one request may be in
    flight at a time; guard concurrent use with your own lock.

    slave  —— 默认从站号（很可能是 1）。调用时也可以用 slave= 逐个覆盖。
              Default slave address; per-call overrides via the slave= argument.

    WIRING —— 接线定义（与 protocol.WIRING 同一份数据），现场查线时不用翻文档。
              Wiring reference (same data as protocol.WIRING), handy on site.
    """

    # 接线定义（等同 protocol.WIRING）。/ Wiring reference (== protocol.WIRING).
    WIRING = P.WIRING

    def __init__(self, link, slave=1, timeout=1.0):
        self.link = link            # SerialTransport / TcpTransport
        self.slave = slave
        self.timeout = timeout

    # ------------------------------------------------------------------ #
    # 底层收发 / Low-level I/O
    # ------------------------------------------------------------------ #
    @property
    def is_open(self):
        return bool(self.link) and self.link.is_open

    def _raw_send(self, data: bytes):
        if not self.is_open:
            raise ModbusBusError(
                "链路未打开 / link is not open -- 请先 connect() 或 Rig()")
        self.link.reset_input_buffer()
        self.link.write(data)

    def _read_until_idle(self, idle=0.05, max_wait=None) -> bytes:
        """读到总线静默为止（Modbus 响应长度不固定，靠空闲间隔断帧）。
        Read until the bus goes quiet; Modbus replies vary in length, so frame
        boundaries are detected by the idle gap."""
        buf = bytearray()
        t0 = time.time()
        limit = max_wait if max_wait is not None else max(self.timeout, 0.5)
        while time.time() - t0 < limit:
            n = self.link.in_waiting
            if n:
                buf += self.link.read(n)
                t0 = time.time()
            elif buf and (time.time() - t0) >= idle:
                break
            else:
                time.sleep(0.01)
        return bytes(buf)

    def transaction(self, req: bytes, timeout=None) -> bytes:
        """发送一条**已含 CRC** 的完整帧，返回校验通过的完整响应。

        Send one complete frame that ALREADY carries its CRC, and return the
        verified full response. Raises ModbusBusError on timeout / CRC failure /
        slave mismatch / Modbus exception response.
        """
        # 下限 0.15s：既保证能靠空闲间隔断帧，又让「扫空站号」不至于慢得离谱。
        # 0.15 s is the floor: enough to detect the frame-ending idle gap, yet
        # fast enough that scanning empty addresses stays cheap.
        self._raw_send(req)
        resp = self._read_until_idle(max_wait=max(timeout or self.timeout, 0.15))
        if not resp:
            raise ModbusBusError(
                "无应答 / no reply（站号 %d）：检查 485 接线、共地、站号，"
                "以及快换是否已锁定+工具侧已上电" % req[0], kind="no_reply")
        if not P.check_crc(resp):
            raise ModbusBusError(
                "CRC 校验失败 / CRC mismatch，可能波特率/站号不匹配或总线干扰："
                + resp.hex(" "), kind="crc")
        if resp[0] != req[0]:
            raise ModbusBusError(
                f"响应站号不符 / wrong slave in reply：收到 {resp[0]}，期望 {req[0]}",
                kind="slave_mismatch")
        if resp[1] & 0x80:
            code = resp[2] if len(resp) > 2 else 0
            text = P.EXCEPTION_TEXT.get(code, "未知异常 / unknown exception")
            raise ModbusBusError(
                f"从站异常 / slave exception func=0x{resp[1]:02X} code=0x{code:02X}（{text}）",
                func=resp[1] & 0x7F, code=code, kind="exception")
        return resp

    # ------------------------------------------------------------------ #
    # 读操作 / Read operations
    # ------------------------------------------------------------------ #
    def _slave(self, slave):
        return self.slave if slave is None else slave

    def read_coils(self, addr: int, count: int = 1, slave=None) -> list:
        """读线圈（FC01）-> [bool, ...]。
        ⚠ 不少末端工具**不支持** FC01，会直接超时；别用它探测设备存在。
        ⚠ Many end-effector tools do NOT support FC01; do not use it to probe."""
        req = P.append_crc(bytes([self._slave(slave), P.FC_READ_COILS,
                                  addr >> 8, addr & 0xFF,
                                  count >> 8, count & 0xFF]))
        resp = self.transaction(req)
        out = []
        for i in range(count):
            byte = resp[3 + (i // 8)] if len(resp) > 3 + (i // 8) else 0
            out.append(bool((byte >> (i % 8)) & 1))
        return out

    def read_coil(self, addr: int, slave=None) -> bool:
        """读单个线圈（FC01）-> bool。与 write_coil() 对称。

        Read a single coil (FC01) -> bool. Symmetric with write_coil().

        ⚠ 与 read_coils 同样的注意：不少末端工具**不支持 FC01**，会直接超时。
        ⚠ Same caveat as read_coils: many tools do NOT support FC01.
        """
        return self.read_coils(addr, 1, slave=slave)[0]

    def read_discrete_inputs(self, addr: int, count: int = 1, slave=None) -> list:
        """读离散输入（FC02）-> [bool, ...]。/ Read discrete inputs (FC02)."""
        req = P.append_crc(bytes([self._slave(slave), P.FC_READ_DISCRETE,
                                  addr >> 8, addr & 0xFF,
                                  count >> 8, count & 0xFF]))
        resp = self.transaction(req)
        out = []
        for i in range(count):
            byte = resp[3 + (i // 8)] if len(resp) > 3 + (i // 8) else 0
            out.append(bool((byte >> (i % 8)) & 1))
        return out

    def read_registers(self, addr: int, count: int = 1, slave=None) -> list:
        """读保持寄存器（FC03）-> [int, ...]。/ Read holding registers (FC03)."""
        req = P.append_crc(bytes([self._slave(slave), P.FC_READ_HOLDING,
                                  addr >> 8, addr & 0xFF,
                                  count >> 8, count & 0xFF]))
        resp = self.transaction(req)
        bc = resp[2]
        raw = resp[3:3 + bc]
        return [(raw[i] << 8) | raw[i + 1] for i in range(0, len(raw) - 1, 2)]

    def read_input_registers(self, addr: int, count: int = 1, slave=None) -> list:
        """读输入寄存器（FC04）-> [int, ...]。/ Read input registers (FC04)."""
        req = P.append_crc(bytes([self._slave(slave), P.FC_READ_INPUT,
                                  addr >> 8, addr & 0xFF,
                                  count >> 8, count & 0xFF]))
        resp = self.transaction(req)
        bc = resp[2]
        raw = resp[3:3 + bc]
        return [(raw[i] << 8) | raw[i + 1] for i in range(0, len(raw) - 1, 2)]

    # ------------------------------------------------------------------ #
    # 写操作 / Write operations
    # ------------------------------------------------------------------ #
    def write_coil(self, addr: int, on: bool, slave=None) -> bool:
        """写单个线圈（FC05）。从站回显一致即成功。
        Write a single coil (FC05); success means the echo matches."""
        s = self._slave(slave)
        frame = P.append_crc(bytes([s, P.FC_WRITE_COIL,
                                    addr >> 8, addr & 0xFF,
                                    0xFF if on else 0x00, 0x00]))
        return self.transaction(frame) == frame

    def write_register(self, addr: int, value: int, slave=None) -> bool:
        """写单个保持寄存器（FC06）。从站回显一致即成功。
        Write a single holding register (FC06); success means the echo matches."""
        s = self._slave(slave)
        frame = P.append_crc(bytes([s, P.FC_WRITE_HOLDING,
                                    addr >> 8, addr & 0xFF,
                                    (value >> 8) & 0xFF, value & 0xFF]))
        return self.transaction(frame) == frame

    def write_coils(self, addr: int, values, slave=None) -> bool:
        """写多个线圈（FC15）。values 为 bool 序列。
        Write multiple coils (FC15); `values` is a sequence of bools."""
        s = self._slave(slave)
        values = list(values)
        n = len(values)
        bits = bytearray((n + 7) // 8)
        for i, v in enumerate(values):
            if v:
                bits[i // 8] |= 1 << (i % 8)
        frame = P.append_crc(bytes([s, P.FC_WRITE_COILS,
                                    addr >> 8, addr & 0xFF,
                                    n >> 8, n & 0xFF, len(bits)]) + bytes(bits))
        resp = self.transaction(frame)
        return resp[:2] == bytes([s, P.FC_WRITE_COILS])

    def write_registers(self, addr: int, values, slave=None) -> bool:
        """写多个保持寄存器（FC16）。values 为 int 序列。
        Write multiple holding registers (FC16); `values` is a sequence of ints."""
        s = self._slave(slave)
        values = list(values)
        n = len(values)
        payload = bytearray()
        for v in values:
            payload += bytes([(v >> 8) & 0xFF, v & 0xFF])
        frame = P.append_crc(bytes([s, P.FC_WRITE_REGISTERS,
                                    addr >> 8, addr & 0xFF,
                                    n >> 8, n & 0xFF, len(payload)]) + bytes(payload))
        resp = self.transaction(frame)
        return resp[:2] == bytes([s, P.FC_WRITE_REGISTERS])

    # ------------------------------------------------------------------ #
    # 探测 / Probing and scanning
    # ------------------------------------------------------------------ #
    def probe(self, addr: int, timeout=0.2, func=P.FC_READ_HOLDING,
              reg=0x0000, count=1) -> bool:
        """addr 上有没有从站应答？**只读取，不写入**（不会误动作）。

        Is there a slave answering at `addr`? Read-only, so it can never trigger
        a motion.

        ★ 默认用 FC03 而不是 FC01 —— 很多工具不支持 FC01（见模块文档坑 2）。
        ★ Defaults to FC03 rather than FC01 (see trap 2 in the module docstring).

        ⚠ 无法区分「该站号真的不存在」与「总线不通」：Modbus 从站只在被点名时
          才应答，两种情况都是零字节。想知道链路本身活不活，用 `bus_alive()`。
        ⚠ This cannot tell "no such slave" from "dead bus": a Modbus slave only
          answers when addressed, so both look like zero bytes. Use bus_alive()
          to test the link itself.
        """
        try:
            req = P.append_crc(bytes([addr, func, reg >> 8, reg & 0xFF,
                                      count >> 8, count & 0xFF]))
            resp = self.transaction(req, timeout=timeout)
            return bool(resp)
        except (ModbusBusError, TransportError):
            return False

    def bus_alive(self, addr=1, timeout=0.2):
        """链路本身有没有字节在跑？返回 (是否有字节回来, 原始字节)。

        Does ANY byte come back on this link? Returns (saw_bytes, raw).

        用途：区分「总线是死的（接反 / 没接线 / 转发器静默窗口）」与
        「总线活着，只是这个站号不存在」。
        Use it to separate a dead bus (swapped A/B, unplugged, silent forwarder
        window) from a live bus that simply has no device at that address.
        """
        try:
            req = P.append_crc(bytes([addr, P.FC_READ_HOLDING, 0x00, 0x00, 0x00, 0x01]))
            self._raw_send(req)
            resp = self._read_until_idle(max_wait=timeout)
            return bool(resp), resp
        except (ModbusBusError, TransportError):
            return False, b""

    def scan(self, slaves=range(1, 9), timeout=0.2, probe_all=False):
        """扫一遍站号，报告谁在线。返回 {站号: 信息字典}。

        Scan a range of slave addresses. Returns {addr: info_dict}.

        默认只做「FC03 有应答」这一项判定（安全、快）。
        probe_all=True 时额外试 FC01/FC06 支持情况 —— ⚠ 会**写寄存器**
        （写的是寄存器 0x0000，多数工具该地址只读或无效，但仍属写入），
        只在你清楚后果时打开。
        By default only FC03 responsiveness is checked (safe and quick). With
        probe_all=True the extra FC01/FC06 checks are attempted; note FC06 is a
        WRITE, so only enable it when you know what address 0 is on your tool.
        """
        found = {}
        for addr in slaves:
            if not self.probe(addr, timeout=timeout):
                continue
            info = {"slave": addr, "fc03": True}
            if probe_all:
                info["fc01"] = self.probe(addr, timeout=timeout,
                                          func=P.FC_READ_COILS)
            found[addr] = info
        return found

    def __repr__(self):
        link = self.link.description if self.link else "未连接 / not connected"
        return f"<ModbusBus slave={self.slave} {link}>"
