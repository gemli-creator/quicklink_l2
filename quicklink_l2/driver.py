#!/usr/bin/env python
# coding=utf-8
"""QuickLink L2 电动快换模组 —— Python 驱动（Modbus RTU / RS-485）。
QuickLink L2 electric quick-change module -- Python driver (Modbus RTU / RS-485).

═══════════════════════════════════════════════════════════════════════════
  本库负责什么 / What this library does
═══════════════════════════════════════════════════════════════════════════
只负责**快换**这一块 / It only covers the QUICK-CHANGE itself:

  * 连接控制 / connection control:   lock() / unlock()      （线圈 0x0000 / coil 0x0000）
  * 工具使能 / tool power:            power_on() / power_off()（线圈 0x0001 / coil 0x0001）
  * 状态/错误/配置查询 / status, error and config queries
  * 固件自适配 / firmware auto-detection (V1.0 / V1.1)
  * 链路管理 + 裸总线访问 / link management + raw bus access
      · `ql.bus` 返回一个 ModbusBus —— 末端工具（夹爪/吸盘）用它复用**同一条**
        485 总线，不要另外开串口或再连一条 TCP。
      · `ql.bus` exposes a ModbusBus so end-effector tools share the SAME 485
        bus instead of opening their own serial port or TCP connection.

末端工具（夹爪 / 吸盘）的**业务逻辑不在这里** —— 你们 stack 里已有自己的夹爪
驱动，直接用 `ql.bus`（或 `rig.bus`）即可，见 bus.py 的使用说明。
End-effector business logic is deliberately NOT here: your stack already has its
own gripper driver, so just point it at `ql.bus` / `rig.bus`. See bus.py.

═══════════════════════════════════════════════════════════════════════════
  两种链路（协议帧完全相同，只是承载方式不同）
  Two links -- identical frames, different carrier
═══════════════════════════════════════════════════════════════════════════
  * USB 转 485 / USB-to-485:  QuickLink(port="COM4")
  * UR 机械臂工具法兰 485 / UR tool-flange 485:  QuickLink(ur_host="192.168.56.101")
    （需机器人已装 Tool Comm Forwarder URCap 并开启转发）
    (requires the Tool Comm Forwarder URCap installed and started on the robot)

依赖 / Dependency：pyserial —— 仅串口链路需要；UR TCP 链路只用标准库。
pyserial is needed for the serial link only; the UR TCP link is stdlib-only.
"""

import time

from . import protocol as P
from .bus import ModbusBus, ModbusBusError
from .transport import SerialTransport, TcpTransport, TransportError
from .transport import list_port_names as _list_port_names
from .transport import permission_hint

__all__ = [
    "QuickLink", "QuickLinkError", "QuickLinkTimeout",
    "find_quicklink", "find_quicklink_over_ur", "probe_slave",
]


class QuickLinkError(Exception):
    """快换驱动错误（找不到设备 / 从站异常 / 链路错误）。
    QuickLink driver error: device not found, slave exception, or link error."""


class QuickLinkTimeout(QuickLinkError):
    """从站一个字节都没回。/ The slave did not answer at all."""


def _list_ports(usb_only=False):
    """返回可用串口名列表（跨平台，USB 类优先）。
    Available serial-port names, cross-platform, USB-class first.

    Ubuntu 上主板自带的 ttyS0..ttyS31 会被排到最后；usb_only=True 时
    直接滤掉它们，探测更快（见 transport.list_ports 的说明）。
    On Ubuntu the on-board ttyS0..ttyS31 sort last; usb_only=True drops them
    entirely for faster probing (see transport.list_ports).
    """
    return _list_port_names(usb_only=usb_only)


def _read_exact(link, n, timeout=0.3):
    """在已打开的链路（串口/TCP）上等够 n 字节（用于探测阶段的简单读）。
    Wait for exactly n bytes on an already-open link (used while probing)."""
    buf = bytearray()
    deadline = time.time() + timeout
    while len(buf) < n and time.time() < deadline:
        buf += link.read(n - len(buf))
    return bytes(buf)


def _exception_error(resp: bytes) -> QuickLinkError:
    """把 Modbus 异常响应帧转成带释义的异常对象（挂 func/code 属性备用）。
    Turn a Modbus exception frame into an exception carrying func/code."""
    code = resp[2] if len(resp) > 2 else 0
    text = P.EXCEPTION_TEXT.get(code, "未知异常 / unknown exception")
    err = QuickLinkError(
        f"从站异常 / slave exception func=0x{resp[1]:02X} code=0x{code:02X}（{text}）")
    err.func = resp[1] & 0x7F   # 供上层按功能码/异常码分别处理
    err.code = code
    return err


def _probe_slave_ex(link, addr):
    """探测 addr 是否快换，并额外报告「总线上到底有没有任何字节回来」。
    Probe whether `addr` is a QuickLink, and report whether ANY byte came back.

    返回 / returns: (matched, saw_bytes)

    区分这两种「没匹配」很关键（2026-09-15 实测教训）：
    Telling these two kinds of "no match" apart matters a lot:

      * saw_bytes=False —— 整条链路**完全静默**。可能是转发器瞬时态、没接线、
        A/B 接反。**值得退避重试**。
        The whole link was silent: forwarder silent window, unplugged cable, or
        swapped A/B. Worth an exponential-backoff retry.
      * saw_bytes=True  —— 链路是活的，只是这个站号不是快换。
        **再重试也不会变**，应立刻返回，不要浪费时间。
        The link is alive, this address simply is not a QuickLink. Retrying will
        not change anything, so return immediately.
    """
    req = P.append_crc(bytes([addr, P.FC_READ_HOLDING, 0x00, P.REG_FIRMWARE, 0x00, 0x01]))
    link.reset_input_buffer()
    link.write(req)
    resp = _read_exact(link, 7)
    saw = bool(resp)
    if len(resp) != 7 or not P.check_crc(resp) or resp[0] != addr \
            or resp[1] != P.FC_READ_HOLDING:
        return False, saw
    ver = (resp[3] << 8) | resp[4]
    if ((ver >> 8) & 0xFF) == 0:          # 固件高字节恒非 0，否则不是快换
        return False, saw                 # firmware high byte is never 0
    req = P.append_crc(bytes([addr, P.FC_READ_COILS, 0x00, 0x00, 0x00, 0x01]))
    link.reset_input_buffer()
    link.write(req)
    resp = _read_exact(link, 6)
    saw = saw or bool(resp)
    return (len(resp) == 6 and P.check_crc(resp) and resp[0] == addr
            and resp[1] == P.FC_READ_COILS), saw


def probe_slave(link, addr):
    """在已打开的链路 link 上确认 addr 是不是快换（而非夹爪等其它从站）。
    Confirm on an open link that `addr` is a QuickLink and not another slave.

    快换的两个鉴别特征（与 QuickLink._looks_like_quicklink 同一套）：
    The two identifying features of a QuickLink:
      ① 固件寄存器 0x0001 高字节非 0（v1.0=0x0100 / v1.1=0x0101）
         firmware register 0x0001 has a non-zero high byte
      ② 支持读线圈 FC01 —— AG-95 只支持 03/04/06/0x10，不会应答
         it answers FC01 (read coils); the AG-95 only supports 03/04/06/0x10
         and will stay silent
    """
    return _probe_slave_ex(link, addr)[0]


def find_quicklink(port=None, baudrate=P.DEFAULT_BAUDRATE, slaves=range(1, 9),
                   usb_only=False):
    """全盘探测 USB-485 上的快换，返回 (串口, 站号)；找不到返回 (None, None)。
    Scan USB-485 for a QuickLink. Returns (port, slave) or (None, None).

    - 不指定 port：遍历本机所有串口（USB 类优先），每个口再扫 slaves 各站号；
      Without port: walk every serial port (USB-class first), probing each slave.
    - 每个候选都用「固件高字节非0 + 支持 FC01」双重特征确认，避免把同总线的
      夹爪/吸盘误认成快换（曾踩过的坑）。
      Every candidate must pass both checks, otherwise a gripper sharing the bus
      would be mistaken for the QuickLink (a bug we actually hit).
    """
    devices = [port] if port else _list_ports(usb_only=usb_only)
    for dev in devices:
        try:
            link = SerialTransport(dev, baudrate, timeout=0.25).open()
        except TransportError:
            continue
        try:
            for addr in slaves:
                if probe_slave(link, addr):
                    return dev, addr
        finally:
            link.close()
    return None, None


def find_quicklink_over_ur(host, ur_port=P.DEFAULT_UR_TOOL_PORT,
                           slaves=range(1, 9), attempts=3, settle=0.15,
                           retry_delay=0.7, backoff_cap=2.0, wait_budget=5.0,
                           probe_timeout=0.15, keep_open=False):
    """在 UR 工具法兰 485 上探测快换；找不到返回 (None, None)。
    Probe for a QuickLink on the UR tool-flange 485. Returns (None, None) if none.

    返回 (链路描述, 站号)；**keep_open=True 时返回 (链路描述, 站号, link)**，
    link 保持打开、由调用方负责 close（找不到时 link 为 None）。
    之所以要能「交出连接」，见下面第 2 条。
    Returns (description, slave); with keep_open=True it returns
    (description, slave, link), where link stays open and the caller must close
    it. Why handing over the connection matters: see point 2 below.

    注意：只在一条 TCP 连接上依次扫站号（转发器通常一次只服务一个连接）。
    Note: addresses are scanned over ONE TCP connection (the forwarder usually
    serves a single connection at a time).

    两个实测教训（2026-09-15）/ Two field lessons learned on 2026-09-15:

    1. ⚠ 转发器有**瞬时静默态** —— 在**开/关过一次连接之后**，新建的 TCP
       连接**连得上（三次握手成功）但一个字节都不通**。
       实测恢复时间 **约 0.6 秒**（4 轮复测 0.63 / 0.66 / 0.65 / 0.64 s），
       触发方式：连上 54321 后**不发数据就关闭**（`ur_utils.check_ports`
       就是这么干的）。不重试就会误判成「没装快换」。
       ⇒ 退避设成 0.7s / 1.05s，刚好覆盖这个窗口且几乎不拖慢。
       ⚠ 别把它当成「要等好几秒」：早先用「t=0 和 t=5 各测一次」的粗取样，
       得到过「约 5 秒」的错误结论，据此设的 5.6s 退避是过度设计。
       The forwarder has a TRANSIENT SILENT WINDOW: after a connection has been
       opened and closed once, a new TCP connection completes the handshake but
       carries zero bytes. Measured recovery: ~0.6 s (0.63/0.66/0.65/0.64).
       Trigger: connect to 54321 and close without sending anything -- exactly
       what ur_utils.check_ports does. Without a retry this is misread as
       "no QuickLink installed". The 0.7 s / 1.05 s backoff covers the window.
       Do NOT inflate it to seconds: an early coarse sample (t=0 and t=5 only)
       wrongly suggested ~5 s, and the 5.6 s backoff built on that was
       over-engineering. Always sample continuously.

    2. ★ **最有效的办法是根本别开第二次连接。**「探测时开一条、用的时候再开
       一条」这个「关了立刻重开」的模式**本身就踩中上面的触发条件**。
       ⇒ `QuickLink.find_ur()` 现在用 keep_open=True 把探测用的那条连接
       **直接交给 connect() 复用**，从源头避开瞬时态（探测+使用只占 1 条连接）。
       只在探测与使用之间隔了别的连接操作（如 ur_utils.check_ports）时，
       才需要靠退避重试兜底。
       The most effective fix is to never open a second connection at all. The
       "open for probing, close, reopen for real use" pattern is itself the
       trigger. QuickLink.find_ur() therefore probes with keep_open=True and
       hands that very connection to connect() for reuse. Backoff retries only
       matter when something else touched the port in between (e.g.
       ur_utils.check_ports).

    重试策略：**按站号追踪「谁没应答」，下一轮只重探这些站号。**
    Retry strategy: track which ADDRESSES stayed silent and re-probe only those.

      * 某站号回了确定答复（是快换 → 返回；不是快换 → 记下，不再重探）
        An address gave a definite answer: return, or record and stop probing it.
      * 某站号**一个字节都没回** → 可能是被静默窗口吃掉了，进 `pending`
        下一轮重探（用更短的读超时，因为多半是真不存在的站号）。
        Zero bytes back: possibly eaten by the silent window -> keep it in
        `pending` for the next round, using a shorter read timeout.
      * `pending` 空了 ⇒ 每个站号都拿到过确定答复，没有可怀疑的，提前收工。
        `pending` empty means every address has been resolved definitively.

    ⚠ 曾经的错误做法：用「本轮有没有收到过任何字节」来判断要不要重试。
      这是**不成立的** —— 静默窗口内探过的站号会被漏掉，而窗口过后别的站号
      照常应答；「收到过字节」只说明链路活着，**不等于没有设备被漏掉**。
      该 bug 会把在场的快换误报成「未发现快换」，已被
      `archive/scripts/test_ur_offline.py::test_transient_silence` 抓住。
      WRONG (and previously shipped): deciding whether to retry from "did we
      receive any byte this round". That is unsound: addresses probed inside the
      window are skipped while others answer after it. "The bus is alive" is NOT
      the same claim as "no device was missed". The bug reported a connected
      QuickLink as missing; test_transient_silence now guards it.

    ⚠ 已知局限：Modbus 从站只在被点名时才应答，所以「链路活着但该站号真的
      不存在」与「链路不通」都表现为零字节，无法区分，这类站号每轮都会重探
      （短超时，代价可控）。默认扫 1..8 且快换在线时不会遇到。
      Known limitation: a Modbus slave only answers when addressed, so "no such
      device" and "dead link" both look like zero bytes and cannot be told
      apart. Such addresses get re-probed every round (short timeout, cheap).
    """
    def _miss():
        return (None, None, None) if keep_open else (None, None)

    last_err = None
    connected = False
    pending = list(slaves)                      # 本轮要探的站号（逐轮缩小）
    started = None
    for i in range(max(1, int(attempts))):
        if i:
            if not pending:
                break       # 所有站号都已明确答复过，没有「被静默吃掉」的了
            if started is None:
                # ⚠ 预算计时**从第一轮全量扫描之后**开始算，不能把首轮扫描的
                # 耗时算进去 —— 8 个站号在静默总线上要花约 2.6s，若算进去会把
                # 预算吃光，导致退避重试**一次都没执行**就被 break 掉。
                # Start the time budget AFTER the first full scan: 8 addresses on
                # a silent bus take ~2.6 s, and counting that would exhaust the
                # budget so no retry would ever run.
                started = time.time()
            delay = min(retry_delay * (2 ** (i - 1)), backoff_cap)
            if time.time() - started + delay > wait_budget:
                break                           # 等待超预算了，别再等
            time.sleep(delay)                   # 退避：0.7s / 1.05s …
        try:
            # 重试轮用更短的读超时：反正只重探「上轮没应答」的站号，
            # 其中多半是真不存在的，短超时可让失败路径快一大截。
            # Retry rounds use a shorter read timeout: they only re-probe silent
            # addresses, most of which genuinely do not exist.
            link = TcpTransport(host, ur_port,
                                timeout=0.4 if i == 0 else probe_timeout,
                                connect_timeout=3.0).open()
        except TransportError as e:
            last_err = e
            continue                            # 连都连不上，退避后再试
        connected = True
        matched_addr = None
        silent = []                             # 本轮「一个字节都没回」的站号
        try:
            if settle:
                time.sleep(settle)              # 给转发器一点时间挂载串口
            for addr in pending:
                matched, saw = _probe_slave_ex(link, addr)
                if matched:
                    matched_addr = addr
                    break
                if not saw:
                    silent.append(addr)
        finally:
            if not (keep_open and matched_addr is not None):
                link.close()                    # 命中且要复用时不关，交给调用方
        if matched_addr is not None:
            desc = f"{host}:{ur_port}"
            return (desc, matched_addr, link) if keep_open else (desc, matched_addr)
        # ★ 只重探「没应答」的站号。
        # 早期用过「本轮只要收到过任何字节就判定链路健康、不再重试」的启发式，
        # 它是**错的**：瞬时静默窗口内探过的站号会被漏掉，而窗口过后别的站号
        # 照常应答 —— 于是「收到过字节」并不等于「没有漏掉任何设备」，
        # 会把在场的快换误报成「没装快换」。按站号追踪才可靠。
        # Only re-probe the silent addresses (see the WRONG note above).
        pending = silent
    # 一次都没连上 ⇒ 才是真的连不通，把底层错误抛出去
    if not connected and last_err is not None:
        raise last_err
    return _miss()


class QuickLink:
    """快换模组句柄：一个实例 = 一条链路 + 一个站号。
    Handle for one QuickLink: one instance = one link + one slave address.

    常用 / Typical use:
        ql = QuickLink.find()                 # USB-485，自动找口和站号
        ql = QuickLink(ur_host="192.168.56.101").connect()   # 走 UR 工具法兰 485
        ql.lock(); ql.status(); ql.unlock()

    工具侧 / end-effector tools: 用 `ql.bus`（ModbusBus），**不要**另开链路。
    Use ql.bus (a ModbusBus) instead of opening a second link.
    """

    def __init__(self, port=None, slave=P.DEFAULT_SLAVE, baudrate=P.DEFAULT_BAUDRATE,
                 timeout=1.0, fw_version=None, ur_host=None,
                 ur_port=P.DEFAULT_UR_TOOL_PORT):
        """建实例（不自动连）/ construct without connecting.

        port     —— USB-485 串口号，如 "COM4" / serial port, e.g. "COM4"
        ur_host  —— UR 机械臂 IP，如 "192.168.56.101"（走工具法兰 485 转发）
                    UR robot IP; uses the tool-flange 485 forwarder
        两者给其一即可，同时给时 ur_host 优先。/ Give one; ur_host wins if both.
        """
        self.port = port
        self.slave = slave
        self.baudrate = baudrate
        self.timeout = timeout
        self.fw = fw_version  # 'v1.0' / 'v1.1' / None(自动探测 / auto-detect)
        self.ur_host = ur_host
        self.ur_port = ur_port
        self.ser = None       # 传输层对象 / transport object
                              # (SerialTransport / TcpTransport)
        self._bus = None      # 总线访问对象 / ModbusBus (see the bus property)

    # ------------------------------------------------------------------ #
    # 连接管理 / Connection management
    # ------------------------------------------------------------------ #
    @classmethod
    def find(cls, port=None, baudrate=P.DEFAULT_BAUDRATE, slaves=range(1, 9),
             timeout=1.0):
        """傻瓜式连接（USB-485）：探测并直接连上快换，返回已连接的实例。
        One-liner connect over USB-485: probe and return a connected instance.

        - port 省略：自动遍历本机串口；站号自动识别（无需知道是 1 还是 2）。
          Without port: walk local serial ports; the slave address is auto-detected.
        - 找不到时抛 QuickLinkError。/ Raises QuickLinkError when nothing is found.
        """
        dev, addr = find_quicklink(port, baudrate, slaves)
        if dev is None:
            raise QuickLinkError(
                "未发现快换 / no QuickLink found. 请检查 / check:\n"
                "  ① USB-485 接的是 A/B，不是 RXD/TXD\n"
                "     the adapter is wired to A/B, not RXD/TXD\n"
                "  ② 已上 24V / 24 V supply is present\n"
                "  ③ GND 与 24V- 共地 / GND is common with 24V-\n"
                "  ④ ★ A/B 接反的典型特征就是「一个字节都不回」，且接反不烧收发器，"
                "先对调 A/B 试一次\n"
                "     swapped A/B produces zero bytes and does not damage the "
                "transceiver -- try swapping them first")
        ql = cls(port=dev, slave=addr, baudrate=baudrate, timeout=timeout)
        return ql.connect()

    @classmethod
    def find_ur(cls, ur_host, ur_port=P.DEFAULT_UR_TOOL_PORT, slaves=range(1, 9),
                timeout=1.0, attempts=3):
        """傻瓜式连接（UR 工具法兰 485）：探测站号并连上快换。
        One-liner connect over the UR tool-flange 485.

        ur_host 例 / e.g.: "192.168.56.101"。找不到时抛 QuickLinkError。

        attempts —— 探测重试次数（默认 3）。转发器有「连得上但暂时不通」的
        瞬时静默态（实测约 0.6 秒自愈），退避重试能显著降低偶发误判
        （详见 find_quicklink_over_ur 的说明）。
        Probe retry count (default 3); see find_quicklink_over_ur.

        ★ 实现上会把**探测用的那条 TCP 连接直接交给 connect() 复用**，
        不再「关了再开」—— 这正是触发转发器瞬时态的模式。
        The probing TCP connection is handed to connect() for reuse instead of
        being closed and reopened, which is exactly what triggers the silent
        window.
        """
        try:
            dev, addr, link = find_quicklink_over_ur(
                ur_host, ur_port, slaves, attempts=attempts, keep_open=True)
        except TransportError as e:
            # 统一成库的异常类型，方便调用方只 catch QuickLinkError
            # Normalise to the library's exception type so callers only need one.
            raise QuickLinkError(str(e)) from e
        if dev is None:
            if link is not None:
                link.close()
            raise QuickLinkError(
                f"UR({ur_host}) 工具法兰 485 上未发现快换 / "
                f"no QuickLink found on the UR tool-flange 485. 请检查 / check:\n"
                "  ① Tool Comm Forwarder URCap 已在 Application 界面 Start\n"
                "     the URCap is installed and Started from the Application screen\n"
                "  ② 已执行 URScript: set_tool_voltage(24) 与 "
                "set_tool_communication(True,115200,0,1,1.5,3.5)\n"
                "     that URScript has been executed\n"
                "  ③ 机器人程序正在运行 / the robot program is running\n"
                "  ④ 法兰 8 芯接头 485+/485-/POWER/GND 已接（POWER 设为 24V）\n"
                "     the 8-pin flange connector is wired (POWER set to 24 V)")
        ql = cls(ur_host=ur_host, ur_port=ur_port, slave=addr, timeout=timeout)
        try:
            return ql.connect(adopt_link=link)
        except Exception:
            if link is not None:
                try:
                    link.close()
                except Exception:
                    pass
            raise

    def connect(self, port=None, auto_detect=True, adopt_link=None):
        """打开链路。未指定 port 且 auto_detect=True 时，遍历串口寻找首个应答设备。
        Open the link; without a port it walks the serial ports for a responder.

        adopt_link —— 已打开的传输层对象，直接接管（不再新建连接）。
        用途：find_ur() 探测完站号后，把那条连接交过来复用，避免
        「关了立刻重开」触发 UR 工具法兰转发器的瞬时静默态。
        An already-open transport to adopt instead of creating a new connection;
        used by find_ur() to avoid the forwarder's silent window.
        """
        port = port or self.port
        # ---- UR 工具法兰 485（TCP 转发）/ UR tool-flange 485 (TCP) ----
        if self.ur_host:
            if adopt_link is not None:
                self.ser = adopt_link
            else:
                try:
                    self.ser = TcpTransport(self.ur_host, self.ur_port,
                                            timeout=self.timeout).open()
                except TransportError as e:
                    raise QuickLinkError(str(e)) from e
            self.port = f"{self.ur_host}:{self.ur_port}"
        # ---- USB-485 串口 / USB-485 serial ----
        else:
            if port is None and auto_detect:
                port = self.discover_port()
            if port is None:
                raise QuickLinkError(
                    "未指定串口，且自动探测未发现设备 / no serial port given and "
                    "auto-detection found nothing")
            self.port = port
            try:
                self.ser = SerialTransport(port, self.baudrate,
                                           timeout=self.timeout).open()
            except TransportError as e:
                raise QuickLinkError(str(e)) from e

        self._bus = ModbusBus(self.ser, slave=self.slave, timeout=self.timeout)

        # 探测固件版本（决定波特率码映射）
        # Detect the firmware version; it selects the baud-code map.
        # 注意：必须先确认 self.slave 上真的是快换 —— 同总线的末端工具也会应答
        # 读寄存器，否则会把夹爪误当快换（曾踩过这个坑）。
        # The address must first be confirmed as a QuickLink: an end-effector on
        # the same bus also answers register reads, and was once mistaken for one.
        if self.fw is None:
            ok = False
            try:
                if self._looks_like_quicklink(self.slave):
                    self.detect_firmware()
                    ok = True
            except QuickLinkError:
                ok = False
            if not ok:
                found = self.detect_slave()
                if found:
                    self.slave = found
                    self._bus.slave = found
                    try:
                        self.detect_firmware()
                    except QuickLinkError:
                        self.fw = "v1.1"
                else:
                    self.fw = "v1.1"  # 默认按较新的 V1.1 处理 / default to V1.1
        return self

    def detect_slave(self, candidates=range(1, 9)):
        """在当前链路上探测快换的实际站号（逐个问「固件版本多少」，谁应答就是谁）。
        Detect the QuickLink's actual slave address on the current link.

        用途：快换站号可能被改过（例如为避免与末端工具出厂站号 1 冲突而改成 2），
        本方法可自动找回来，代码里就不必硬编码站号。
        The address may have been changed (e.g. to 2, to avoid clashing with a
        tool's factory address 1), so this finds it back instead of hard-coding it.
        返回找到的站号，找不到返回 None。/ Returns the address, or None.
        """
        body = bytes([P.FC_READ_HOLDING,
                      P.REG_FIRMWARE >> 8, P.REG_FIRMWARE & 0xFF, 0x00, 0x01])
        for addr in candidates:
            frame = P.append_crc(bytes([addr]) + body)
            try:
                self._raw_send(frame)
                resp = self._read_full(max_wait=0.35)
            except QuickLinkError:
                continue
            if (resp and P.check_crc(resp) and resp[0] == addr
                    and resp[1] == P.FC_READ_HOLDING
                    and self._looks_like_quicklink(addr)):
                return addr
        return None

    def _looks_like_quicklink(self, addr):
        """确认真是快换，而不是同总线上别的 Modbus 设备。
        Confirm this really is a QuickLink and not another Modbus device.

        踩过的坑：末端工具（AG-95 等）同样会应答 FC03 读寄存器，
        只凭「有回应」会把夹爪误认成快换。快换的两个鉴别特征：
        An end-effector also answers FC03, so "it replied" is not enough. The two
        identifying features:
          ① 固件寄存器 0x0001 高字节非 0（v1.0=0x0100 / v1.1=0x0101）
          ② 支持读线圈 FC01 —— AG-95 只支持 03/04/06/0x10，不会应答
        """
        try:
            v = self._read_holding(P.REG_FIRMWARE, 1, slave=addr)[0]
            if (v >> 8) & 0xFF == 0:
                return False
        except (QuickLinkError, IndexError):
            return False
        try:
            req = P.append_crc(bytes([addr, P.FC_READ_COILS, 0x00, 0x00, 0x00, 0x01]))
            self._raw_send(req)
            resp = self._read_full(max_wait=0.3)
        except QuickLinkError:
            return False
        return bool(resp) and P.check_crc(resp) and resp[0] == addr \
            and resp[1] == P.FC_READ_COILS

    def discover_port(self, baudrates=None, usb_only=None):
        """遍历串口，向默认站号读固件版本，返回首个应答的串口号。
        Walk the serial ports and return the first one that answers.

        Ubuntu 上会**先只扫 USB 类串口**（快得多，主板 ttyS* 全跳过），
        没找到再全量扫一遍兜底。usb_only=False 可强制直接全量扫。
        On Ubuntu it scans USB-class ports first (much faster), then falls back
        to a full scan. usb_only=False forces the full scan immediately.
        """
        baudrates = baudrates or [P.DEFAULT_BAUDRATE, 9600, 115200, 57600, 38400]
        req = P.append_crc(bytes([self.slave, P.FC_READ_HOLDING,
                                  P.REG_FIRMWARE >> 8, P.REG_FIRMWARE & 0xFF, 0x00, 0x01]))
        import serial

        rounds = [True, False] if usb_only is None else [bool(usb_only)]
        denied = []
        for only_usb in rounds:
            for dev in _list_ports(usb_only=only_usb):
                for br in baudrates:
                    try:
                        s = serial.Serial(dev, br, bytesize=8, parity="N",
                                          stopbits=1, timeout=0.3)
                    except Exception as e:
                        # 权限问题单独记下来，最后给人话提示（Linux 常见坑）
                        # Record permission problems and hint at the end.
                        if isinstance(e, PermissionError) \
                                or "permission" in str(e).lower() \
                                or "拒绝访问" in str(e) or "Access is denied" in str(e):
                            denied.append(dev)
                        break          # 这个口打不开，换下一个波特率也没意义
                    try:
                        s.reset_input_buffer()
                        s.write(req)
                        time.sleep(0.05)
                        buf = s.read(7)
                    finally:
                        try:
                            s.close()
                        except Exception:
                            pass
                    if len(buf) == 7 and P.check_crc(buf) and buf[0] == self.slave \
                            and buf[1] == P.FC_READ_HOLDING:
                        return dev
        if denied:
            import sys
            if sys.stderr:
                sys.stderr.write(
                    "[QuickLink] 有串口打不开（权限不足）/ some ports could not be "
                    "opened (permission denied)：%s\n%s\n"
                    % (", ".join(sorted(set(denied))),
                       permission_hint(denied[0])))
        return None

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def __enter__(self):
        if not self.ser or not self.ser.is_open:
            self.connect()
        return self

    def __exit__(self, *a):
        self.close()

    # ------------------------------------------------------------------ #
    # 总线访问（给末端工具用）/ Bus access (for end-effector tools)
    # ------------------------------------------------------------------ #
    @property
    def bus(self) -> ModbusBus:
        """同一根 485 总线的通用 Modbus 客户端 —— 你们的夹爪/吸盘驱动用这个。
        Generic Modbus client on the SAME 485 bus: point your gripper driver here.

            bus = ql.bus            # 或 rig.bus
            bus.slave = 1           # 工具站号（快换是别的站号）
            bus.write_register(0x0103, 500)

        ⚠ 不要另外开串口或再连一条 TCP（见 bus.py 开头的说明）。
        ⚠ Do NOT open a second serial port or TCP connection (see bus.py).
        """
        if self._bus is None:
            if self.ser is None:
                raise QuickLinkError(
                    "链路未打开，请先 connect() / link is not open, connect() first")
            self._bus = ModbusBus(self.ser, slave=self.slave, timeout=self.timeout)
        return self._bus

    # ------------------------------------------------------------------ #
    # 底层收发 / Low-level I/O
    # ------------------------------------------------------------------ #
    def _raw_send(self, data: bytes):
        """原样发一帧（不含 CRC 校验逻辑）。/ Send raw bytes as-is."""
        self.bus._raw_send(data)

    def _read_full(self, idle=0.05, max_wait=2.0) -> bytes:
        """读取直到总线静默（用于变长帧）。/ Read until the bus goes quiet."""
        return self.bus._read_until_idle(idle=idle, max_wait=max_wait)

    def transaction(self, req: bytes, status_timeout=1.0) -> bytes:
        """发送任意 Modbus 帧并返回完整响应（供工具侧转发 / 自定义帧）。
        Send any Modbus frame and return the full response.

        req 需为「已含 CRC 的完整帧」。本方法只负责收发、CRC 校验与异常帧识别，
        不改写 req。失败抛 QuickLinkTimeout（无应答）或 QuickLinkError。
        `req` must already carry its CRC; the frame is never rewritten. Raises
        QuickLinkTimeout when nothing comes back, QuickLinkError otherwise.
        """
        try:
            return self.bus.transaction(req, timeout=status_timeout)
        except ModbusBusError as e:
            raise self._xlate(e) from e

    @staticmethod
    def _xlate(e: ModbusBusError) -> QuickLinkError:
        """把总线层异常翻译成 QuickLink 的异常类型（保留 func/code）。
        Translate a bus-layer error into the QuickLink exception type, keeping
        func/code so callers can branch on the Modbus exception code."""
        err = QuickLinkTimeout(str(e)) if e.kind == "no_reply" \
            else QuickLinkError(str(e))
        err.func = e.func
        err.code = e.code
        return err

    # ------------------------------------------------------------------ #
    # 读操作 / Read operations
    # ------------------------------------------------------------------ #
    def _read_coil(self, addr: int) -> bool:
        req = P.append_crc(bytes([self.slave, P.FC_READ_COILS,
                                  addr >> 8, addr & 0xFF, 0x00, 0x01]))
        resp = self.transaction(req)
        # 响应：站号 功能码 字节数 数据 CRC  -> 状态在 data 最低位
        return bool(resp[3] & 0x01)

    def _read_holding(self, addr: int, count: int = 1, slave: int = None) -> list:
        """读保持寄存器。slave 可临时指定站号（探测阶段 self.slave 还未知）。
        Read holding registers; `slave` overrides the address while probing."""
        try:
            return self.bus.read_registers(addr, count, slave=slave)
        except ModbusBusError as e:
            raise self._xlate(e) from e

    def get_lock_status(self) -> bool:
        """True=已锁定。/ True when locked."""
        return self._read_coil(P.COIL_LOCK)

    def get_power_status(self) -> bool:
        """True=工具侧已上电。/ True when the tool side is powered."""
        return self._read_coil(P.COIL_TOOL_POWER)

    def get_temperature(self) -> int:
        """快换本体温度（℃）。/ QuickLink body temperature in °C."""
        return self._read_holding(P.REG_TEMP)[0]

    def get_firmware_version(self):
        """返回 (主版本, 副版本)。/ Returns (major, minor)."""
        v = self._read_holding(P.REG_FIRMWARE)[0]
        return (v >> 8) & 0xFF, v & 0xFF

    def detect_firmware(self):
        major, minor = self.get_firmware_version()
        self.fw = f"v{major}.{minor}"
        return self.fw

    def get_slave_address(self) -> int:
        return self._read_holding(P.REG_SLAVE_ADDR)[0]

    def get_baudrate_code(self) -> int:
        return self._read_holding(P.REG_BAUDRATE_CODE)[0]

    def get_baudrate(self) -> int:
        code = self.get_baudrate_code()
        table = P.CODE_BAUDRATE_V11 if self._is_v11() else P.CODE_BAUDRATE_V10
        return table.get(code, code)

    def get_error_code(self) -> int:
        """仅 V1.1 支持；V1.0 调用返回 None。/ V1.1 only; None on V1.0."""
        if not self._is_v11():
            return None
        return self._read_holding(P.REG_ERROR_CODE)[0]

    def get_lock_detail(self) -> int:
        """仅 V1.1 支持：0 未锁紧/已解锁 1 完全锁紧 2 仅机构 3 仅工具侧。
        V1.1 only: 0 unlocked, 1 fully locked, 2 mechanism only, 3 tool side only."""
        if not self._is_v11():
            return None
        return self._read_holding(P.REG_LOCK_DETAIL)[0]

    # ---- 块读取（实测：一次拿全部状态，比逐个读快 6 倍）----
    # ---- Block read (measured: ~6x faster than one register at a time) ----
    def read_status_block(self) -> dict:
        """一次读回全部状态（功能码 03，从 0x0000 起读 6 个保持寄存器）。
        Read the whole status block in one FC03 request (6 registers from 0x0000).

        实测 V1.1 固件响应 12 字节数据 / measured V1.1 reply, 12 data bytes:
          [0]=温度  [1]=固件版本  [2]=站号  [3]=波特率码  [4]=错误码  [5]=锁定细化
        例 / e.g.：00 24 01 01 00 01 00 05 00 00 00 01
            -> 36℃ / v1.1 / 站号 1 / 码 5 (115200) / 无错误 / 完全锁紧
        """
        regs = self._read_holding(0x0000, 6)

        def g(i):
            return regs[i] if i < len(regs) else None

        temp = g(0)
        if temp is not None and temp > 32767:   # int16 可能为负 / may be negative
            temp -= 65536
        fwv = g(1)
        code = g(3)
        table = P.CODE_BAUDRATE_V11 if self._is_v11() else P.CODE_BAUDRATE_V10
        err = g(4)
        det = g(5)
        return {
            "temperature": temp,
            "firmware": None if fwv is None else "%d.%d" % ((fwv >> 8) & 0xFF, fwv & 0xFF),
            "slave_addr": g(2),
            "baudrate_code": code,
            "baudrate": table.get(code, code) if code is not None else None,
            "error_code": err,
            "error_text": P.ERROR_CODES.get(err, "未知 / unknown") if err is not None else None,
            "lock_detail": det,
            "lock_detail_text": P.LOCK_DETAIL.get(det, "未知 / unknown")
            if det is not None else None,
        }

    def read_coil_block(self, count=2) -> list:
        """一次读回线圈状态（功能码 01），默认读 2 个 -> [锁定, 供电]。
        Read the coil block (FC01); 2 coils by default -> [locked, powered].

        实测：锁定后返回 0x03（bit0 锁定 + bit1 供电），印证「锁定自动联动上电」。
        Measured: after locking it returns 0x03, confirming that locking also
        powers the tool side automatically.
        """
        req = P.append_crc(bytes([self.slave, P.FC_READ_COILS, 0x00, 0x00,
                                  count >> 8, count & 0xFF]))
        resp = self.transaction(req)
        data = resp[3]
        return [bool((data >> i) & 1) for i in range(count)]

    def status(self) -> dict:
        """综合状态：一次线圈读 + 一次寄存器块读（共 2 次交互）。
        Combined status: one coil read plus one register block read (2 round trips).
        """
        coils = self.read_coil_block(2)
        st = self.read_status_block()
        st["locked"] = coils[0]
        st["powered"] = coils[1]
        return st

    def _is_v11(self) -> bool:
        return (self.fw or "v1.1").startswith("v1.1")

    # ------------------------------------------------------------------ #
    # 写操作（锁定 / 解锁 / 工具供电）/ Write ops (lock / unlock / tool power)
    # ------------------------------------------------------------------ #
    def _write_coil_cmd(self, addr: int, on: bool, target: bool,
                        status_fn, timeout=8.0, resp_wait=0.6) -> bool:
        """发送写线圈指令，并轮询状态直到达到 target（电机动作有耗时）。
        Send a write-coil command, then poll the status until it reaches `target`
        (the mechanism takes time to move).

        resp_wait：等待从站回显的时间。实测锁定/解锁机械动作约需 0.65~0.7s
        才回帧，故锁定类指令要放宽到 1.5s；上下电约 0.03s，0.6s 足够。
        Measured: locking/unlocking takes ~0.65-0.7 s to echo, so those calls pass
        resp_wait=1.5; power on/off echoes in ~0.03 s, so 0.6 s is plenty.
        """
        frame = P.append_crc(bytes([self.slave, P.FC_WRITE_COIL,
                                    addr >> 8, addr & 0xFF,
                                    0xFF if on else 0x00, 0x00]))
        self._raw_send(frame)
        # 快速捕获即时异常帧（如 0x85 电源故障 / 0x86 非法值）
        resp = self._read_full(max_wait=resp_wait)
        if resp and len(resp) >= 2 and resp[0] == self.slave and (resp[1] & 0x80):
            raise _exception_error(resp)
        # 轮询状态确认动作完成 / poll until the action completes
        deadline = time.time() + timeout
        last = None
        while time.time() < deadline:
            try:
                last = status_fn()
                if last == target:
                    return True
            except QuickLinkError:
                pass
            time.sleep(0.1)
        return last == target

    def lock(self, timeout=8.0) -> bool:
        """锁定快换（连接工具）。成功后工具侧自动上电。
        Lock the QuickLink (couple the tool). The tool side powers up automatically.

        实测机械动作约 0.68s 后回帧，故等待放宽到 1.5s。
        Measured: the mechanism echoes after ~0.68 s, so the wait is 1.5 s.
        """
        return self._write_coil_cmd(P.COIL_LOCK, True, True,
                                    self.get_lock_status, timeout, resp_wait=1.5)

    def unlock(self, timeout=8.0) -> bool:
        """解锁快换（释放工具）。解锁前工具侧自动断电。
        Unlock the QuickLink (release the tool); the tool side powers down first.

        实测机械动作约 0.65s 后回帧。
        Measured: the mechanism echoes after ~0.65 s.
        """
        return self._write_coil_cmd(P.COIL_LOCK, False, False,
                                    self.get_lock_status, timeout, resp_wait=1.5)

    def power_on(self, timeout=5.0) -> bool:
        """工具侧 24V 上电（工具使能）。/ Power the tool side at 24 V."""
        return self._write_coil_cmd(P.COIL_TOOL_POWER, True, True,
                                    self.get_power_status, timeout)

    def power_off(self, timeout=5.0) -> bool:
        """工具侧 24V 断电。/ Cut the tool-side 24 V."""
        return self._write_coil_cmd(P.COIL_TOOL_POWER, False, False,
                                    self.get_power_status, timeout)

    def ensure_locked(self, timeout=8.0) -> bool:
        """已锁定就直接返回 True，否则锁一次（幂等）。
        Return True if already locked, otherwise lock once (idempotent)."""
        if self.get_lock_status():
            return True
        return self.lock(timeout)

    # ------------------------------------------------------------------ #
    # 参数配置 / Configuration
    # ------------------------------------------------------------------ #
    def _write_holding_echo(self, addr: int, value: int):
        frame = P.append_crc(bytes([self.slave, P.FC_WRITE_HOLDING,
                                    addr >> 8, addr & 0xFF,
                                    (value >> 8) & 0xFF, value & 0xFF]))
        resp = self.transaction(frame)
        if resp != frame:
            raise QuickLinkError(
                "写保持寄存器未收到一致回显 / write did not echo back identically")
        return True

    def set_slave_address(self, addr: int):
        """改快换站号（1~247）。⚠ 改完记得同步更新你的代码里的站号。
        Change the QuickLink slave address (1..247); update your code accordingly."""
        if not (1 <= addr <= 247):
            raise ValueError("站号必须在 1~247 之间 / slave must be within 1..247")
        self._write_holding_echo(P.REG_SLAVE_ADDR, addr)
        self.slave = addr
        self._bus.slave = addr

    def set_baudrate_code(self, code: int):
        table = P.CODE_BAUDRATE_V11 if self._is_v11() else P.CODE_BAUDRATE_V10
        if code not in table:
            raise ValueError(
                f"波特率码 {code} 不在当前固件允许范围 / code {code} not allowed "
                f"by the current firmware")
        self._write_holding_echo(P.REG_BAUDRATE_CODE, code)
        self.baudrate = table[code]
        # 波特率修改后需重设链路速率 / the link speed must follow
        if self.ser:
            self.ser.baudrate = self.baudrate

    def set_baudrate(self, baud: int):
        table = P.BAUDRATE_CODE_V11 if self._is_v11() else P.BAUDRATE_CODE_V10
        if baud not in table:
            raise ValueError(
                f"波特率 {baud} 不支持（当前固件）/ baud {baud} unsupported by this firmware")
        self.set_baudrate_code(table[baud])

    def reset(self):
        """发送复位指令（非 Modbus 帧）：恢复站号=1、波特率码=5(115200)。
        Send the reset frame (not a Modbus frame): slave back to 1, baud code to 5.

        ⚠ 不保证清除故障码 —— 手册未定义清除方法；错误码 1 这类状态性故障
        通常**复测一次就自己好了**。
        ⚠ It does NOT guarantee clearing the fault code; the manual defines no
        method for that, and state faults like code 1 usually clear on a re-read.
        """
        self._raw_send(P.RESET_FRAME)
        self.slave = P.DEFAULT_SLAVE
        self.baudrate = P.DEFAULT_BAUDRATE
        self._bus.slave = P.DEFAULT_SLAVE
        if self.ser:
            self.ser.baudrate = P.DEFAULT_BAUDRATE

    def __repr__(self):
        link = self.ser.description if self.ser else "未连接 / not connected"
        return f"<QuickLink slave={self.slave} fw={self.fw} {link}>"
