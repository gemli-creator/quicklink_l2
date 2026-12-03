#!/usr/bin/env python
# coding=utf-8
"""传输层：把同一套 Modbus RTU 帧跑到两种物理链路上 + 跨平台串口枚举。
Transport layer: run the very same Modbus RTU frames over two physical links,
plus cross-platform serial-port enumeration.

协议帧完全不变，变的只是「字节怎么送出去」。
The protocol frames never change -- only the way bytes leave the machine changes.

    SerialTransport —— USB 转 485 模块（本机 COM 口 / /dev/ttyUSB0），
                       485 适配器接在快换的「机器人侧」航插上。
                       USB-to-485 adapter (COMx / /dev/ttyUSB0) wired to the
                       robot-side connector of the QuickLink.

    TcpTransport    —— UR 机械臂工具法兰的 RS-485。
                       UR 的 Tool Comm Forwarder (URCap/URCapX) 把工具法兰的
                       ttyTool 原样转发到控制器的 TCP 54321 端口，本机直接连
                       这个 socket 就等于接在法兰的 485 线上，不用再沿机械臂
                       拉一根线。
                       UR's Tool Comm Forwarder forwards the tool-flange ttyTool
                       to TCP 54321 on the controller. Connecting to that socket
                       is electrically the same as tapping the flange 485 line,
                       so no extra cable must be routed along the arm.

两者对外接口一致 / Both expose the same interface:
    open / close / is_open / write / read / reset_input_buffer / in_waiting /
    baudrate / description
所以上层驱动（bus.py / driver.py）无需关心底层用的是哪种链路。
So the upper layers (bus.py / driver.py) never need to know which link is used.

⚠ 两条链路物理独立，故障不可互相推断 —— 排查时必须说清在讲哪一条。
⚠ The two links are physically independent; a fault on one proves nothing about
  the other. Always state which link you are debugging.
"""

import glob
import os
import socket
import sys
import time

from .protocol import DEFAULT_UR_TOOL_PORT

__all__ = [
    "TransportError", "SerialTransport", "TcpTransport", "make_transport",
    "PortInfo", "list_ports", "list_port_names", "usb_ports",
    "permission_hint", "platform_setup_help", "IS_WINDOWS", "IS_LINUX", "IS_MAC",
]


class TransportError(IOError):
    """链路层错误（打开失败 / 连接断开）。
    Link-layer error (failed to open, or connection dropped)."""


# --------------------------------------------------------------------------- #
# 串口（USB-485）/ Serial port (USB-485)
# --------------------------------------------------------------------------- #
class SerialTransport:
    """pyserial 的薄封装，接口与 TcpTransport 对齐。
    A thin wrapper over pyserial; interface mirrors TcpTransport."""

    def __init__(self, port, baudrate=115200, timeout=1.0, **kw):
        self.port = port
        self.timeout = timeout
        self._baudrate = baudrate
        self._ser = None

    def open(self):
        try:
            import serial
        except ImportError as e:
            # 只有串口链路需要 pyserial；走 UR TCP 只用标准库。
            # Only the serial link needs pyserial; the UR TCP link is stdlib-only.
            raise TransportError(
                "缺少 pyserial / pyserial is missing -- 请 pip install pyserial"
                "（只有串口链路需要它 / only the serial link needs it）") from e
        try:
            self._ser = serial.Serial(self.port, self._baudrate, bytesize=8,
                                      parity="N", stopbits=1, timeout=self.timeout)
        except Exception as e:
            raise TransportError(
                f"打开串口失败 / cannot open serial port {self.port}: {e}\n"
                + permission_hint(self.port)) from e
        return self

    def close(self):
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None

    @property
    def is_open(self):
        return self._ser is not None and self._ser.is_open

    def write(self, data: bytes):
        if not self.is_open:
            raise TransportError("串口未打开 / serial port is not open")
        self._ser.write(data)

    def read(self, n: int = 1) -> bytes:
        if not self.is_open:
            return b""
        return self._ser.read(n)

    def reset_input_buffer(self):
        if self.is_open:
            self._ser.reset_input_buffer()

    @property
    def in_waiting(self) -> int:
        return self._ser.in_waiting if self.is_open else 0

    # 波特率可在运行中修改（改快换波特率码后需要跟着改）。
    # Baud rate is mutable at runtime: it must follow the QuickLink baud code.
    @property
    def baudrate(self):
        return self._baudrate

    @baudrate.setter
    def baudrate(self, value):
        self._baudrate = value
        if self.is_open:
            self._ser.baudrate = value

    @property
    def description(self):
        return f"串口 / serial {self.port} @ {self._baudrate}"

    def __repr__(self):
        return f"<SerialTransport {self.port} {self._baudrate}8N1>"


# --------------------------------------------------------------------------- #
# TCP（UR 工具法兰 485 转发）/ TCP (UR tool-flange 485 forwarder)
# --------------------------------------------------------------------------- #
class TcpTransport:
    """UR ToolComm Forwarder 的 TCP 客户端。/ TCP client for the UR forwarder.

    对端（机器人控制器）把工具法兰的串口字节流原样转发过来，所以这里只需当成
    一条「不区分帧边界」的字节管道即可。
    The peer streams the flange serial port verbatim, so we only need a byte pipe
    that does not care about frame boundaries.

    实现要点 / Implementation notes:
      * 非阻塞收包 + 本地缓冲，模拟 pyserial 的 in_waiting/read 语义。
        Non-blocking receive plus a local buffer, emulating pyserial semantics.
      * 打开 TCP_NODELAY —— Modbus RTU 一帧必须连续发出，不能让 Nagle 算法
        把帧拆成两段（会在帧中插入 >1.5 字符的空闲，从站会误判帧结束）。
        Enable TCP_NODELAY: a Modbus RTU frame must leave in one piece. If Nagle
        splits it, the >1.5-character idle gap in the middle makes the slave
        think the frame ended.
      * write() 用 sendall 一次发完整帧，绝不拆包。
        write() uses sendall so a frame is never chunked.
    """

    def __init__(self, host, port=DEFAULT_UR_TOOL_PORT, timeout=1.0,
                 connect_timeout=3.0, rx_poll=0.05):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.connect_timeout = connect_timeout
        self.rx_poll = rx_poll          # read() 空缓冲时的等待粒度 / poll granularity
        self._sock = None
        self._buf = bytearray()

    def open(self):
        try:
            s = socket.create_connection((self.host, self.port),
                                         timeout=self.connect_timeout)
        except OSError as e:
            raise TransportError(
                f"连接失败 / cannot connect {self.host}:{self.port}: {e}\n"
                "请检查 / please check:\n"
                "  ① 机器人上已装 Tool Comm Forwarder URCapX，并且在 "
                "Application 界面点过 Start\n"
                "     Tool Comm Forwarder URCapX is installed on the robot and "
                "has been Started from the Application screen\n"
                "  ② 已执行 URScript: set_tool_voltage(24) 与 "
                "set_tool_communication(True,115200,0,1,1.5,3.5)\n"
                "     the URScript above has been executed\n"
                "  ③ 机器人程序处于运行状态（这两条是运行时设置）\n"
                "     the robot program is running (both settings are runtime)\n"
                "  ④ 网线插好了、IP 能 ping 通（ipconfig 里网卡别是 "
                "Media disconnected）\n"
                "     the network cable is plugged in and the IP pings"
            ) from e
        try:
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        s.setblocking(False)            # 非阻塞：由 in_waiting/read 控制节奏
        self._sock = s
        self._buf.clear()
        return self

    def close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    @property
    def is_open(self):
        return self._sock is not None

    def write(self, data: bytes):
        if not self.is_open:
            raise TransportError("TCP 链路未打开 / TCP link is not open")
        try:
            self._sock.sendall(data)    # 整帧一次发出，不做拆分 / one shot, no split
        except OSError as e:
            raise TransportError(
                f"发送失败（连接可能已断开）/ send failed, link probably dropped: {e}") from e

    def _pump(self):
        """把内核缓冲里现有的数据全部收进本地缓冲。
        Drain everything the kernel currently holds into the local buffer."""
        if not self.is_open:
            return
        while True:
            try:
                chunk = self._sock.recv(4096)
            except BlockingIOError:
                return
            except (socket.timeout, InterruptedError):
                return
            except OSError as e:
                raise TransportError(
                    f"接收失败（连接可能已断开）/ recv failed, link probably dropped: {e}") from e
            if not chunk:
                raise TransportError(
                    "UR 侧已关闭连接（Tool Comm Forwarder 停止了吗？）/ "
                    "the UR side closed the connection (did the forwarder stop?)")
            self._buf.extend(chunk)
            if len(chunk) < 4096:
                return

    def read(self, n: int = 1) -> bytes:
        """返回至多 n 字节；缓冲为空时最多等 rx_poll 秒（类似 pyserial 超时语义）。
        Return at most n bytes; when empty, wait up to rx_poll seconds."""
        if not self._buf:
            deadline = time.time() + self.rx_poll
            while not self._buf and time.time() < deadline:
                self._pump()
                if not self._buf:
                    time.sleep(0.002)
        out = bytes(self._buf[:n])
        del self._buf[:n]
        return out

    def reset_input_buffer(self):
        self._pump()
        self._buf.clear()

    @property
    def in_waiting(self) -> int:
        self._pump()
        return len(self._buf)

    # TCP 链路上波特率由机器人端决定（set_tool_communication），这里保持兼容。
    # On the TCP link the baud rate is decided by the robot; kept for compatibility.
    @property
    def baudrate(self):
        return None

    @baudrate.setter
    def baudrate(self, value):
        pass                            # 改不了，也不该改：以机器人为准 / robot wins

    @property
    def description(self):
        return f"UR 工具法兰 485 / UR tool-flange 485（TCP {self.host}:{self.port}）"

    def __repr__(self):
        return f"<TcpTransport {self.host}:{self.port}>"


# --------------------------------------------------------------------------- #
# 工厂 / Factory
# --------------------------------------------------------------------------- #
def make_transport(port=None, ur_host=None, baudrate=115200, timeout=1.0,
                   ur_port=DEFAULT_UR_TOOL_PORT):
    """按参数选链路：给了 ur_host 走 TCP（UR 法兰），否则走串口。
    Pick the link: ur_host -> TCP (UR flange), otherwise -> serial port."""
    if ur_host:
        return TcpTransport(ur_host, ur_port, timeout=timeout).open()
    if port:
        return SerialTransport(port, baudrate, timeout=timeout).open()
    raise TransportError(
        "未指定链路 / no link specified：需要 port=（串口）或 ur_host=（UR 机器人 IP）")


# =========================================================================== #
#  跨平台串口枚举 / Cross-platform serial-port enumeration
#  Windows(COM*) / Linux(/dev/ttyUSB* …) / macOS
# =========================================================================== #
#
# 为什么不能直接用 pyserial 的 comports()
# Why not just call pyserial's comports()
# ─────────────────────────────────────────────────────────────────────────────
# 在 Ubuntu 上 `serial.tools.list_ports.comports()` 会把一堆**主板自带、永远
# 连不上设备**的口也列出来（ttyS0..ttyS31）。按顺序逐个试会让探测又慢又容易被
# 无关口拖住，而真正插的 USB-RS485 适配器往往排在后面。
# On Ubuntu, comports() also lists the on-board UARTs (ttyS0..ttyS31) that can
# never reach a device. Probing them in order is slow and easily derailed, while
# the USB-485 adapter you actually plugged in often sits at the end of the list.
#
# 本段做三件事 / This section does three things:
#   1. 优先列出「USB 类」串口（有 VID:PID 或 /dev/ttyUSB*、/dev/ttyACM*），
#      主板口放最后；调用方可只取 USB 类，探测速度立竿见影。
#      List USB-class ports first; the caller may take USB-only for a big speedup.
#   2. Linux 上额外列出 /dev/serial/by-id/* —— udev 生成的**稳定符号链接**
#      （名字里带芯片序列号），换 USB 口后路径不变，比 /dev/ttyUSB0 这种
#      「按插拔顺序编号」的名字靠谱得多，生产环境建议用它。
#      Also list /dev/serial/by-id/*: stable udev symlinks that survive replugging,
#      far more reliable than insertion-order names like /dev/ttyUSB0.
#   3. 打开失败时给人话提示：Linux 上 99% 是当前用户不在 dialout 组。
#      On failure, print a human hint: on Linux it is almost always dialout.
# --------------------------------------------------------------------------- #

IS_WINDOWS = sys.platform.startswith("win")
IS_LINUX = sys.platform.startswith("linux")
IS_MAC = sys.platform == "darwin"

# Linux 上「真·USB 串口」的设备名模式（按优先顺序）
# Linux globs for genuine USB serial ports, in priority order
_LINUX_USB_GLOBS = (
    "/dev/serial/by-id/*",      # 稳定名，最推荐 / stable name, most recommended
    "/dev/ttyUSB*",             # CH340 / CP210x / FTDI 等
    "/dev/ttyACM*",             # CDC-ACM（Arduino、部分 485 模块）
    "/dev/ttyAMA*",             # 树莓派 UART / Raspberry Pi UART
    "/dev/rfcomm*",             # 蓝牙串口 / Bluetooth serial
)
# 主板自带、一般连不上外设的口（放最后）/ on-board ports, listed last
_LINUX_BOARD_GLOBS = ("/dev/ttyS*",)


class PortInfo(object):
    """一个串口的信息。/ Information about one serial port."""

    __slots__ = ("device", "description", "hwid", "vid", "pid", "is_usb",
                 "by_id")

    def __init__(self, device, description="", hwid="", vid=None, pid=None,
                 is_usb=False, by_id=False):
        self.device = device
        self.description = description
        self.hwid = hwid
        self.vid = vid
        self.pid = pid
        self.is_usb = is_usb
        self.by_id = by_id

    @property
    def short(self):
        extra = []
        if self.vid is not None and self.pid is not None:
            extra.append("%04X:%04X" % (self.vid, self.pid))
        if self.is_usb:
            extra.append("USB")
        if self.by_id:
            extra.append("稳定名/stable")
        tag = (" (" + ", ".join(extra) + ")") if extra else ""
        return "%s%s" % (self.device, tag)

    def __repr__(self):
        return "<PortInfo %s>" % self.short


def _linux_scan():
    """Linux 下用 glob 扫设备节点，返回（usb 类, 主板类）两组路径。
    Glob the Linux device nodes; return (usb-class, board-class) path lists."""
    usb, board = [], []
    seen = set()
    for pat in _LINUX_USB_GLOBS:
        for path in sorted(glob.glob(pat)):
            real = os.path.realpath(path)
            key = (path, real)
            if key in seen:
                continue
            seen.add(key)
            # by-id 目录下的都是符号链接 -> 标记为稳定名
            # everything under by-id is a symlink -> flag it as a stable name
            usb.append((path, pat.startswith("/dev/serial/by-id")))
    for pat in _LINUX_BOARD_GLOBS:
        for path in sorted(glob.glob(pat)):
            board.append(path)
    return usb, board


def list_ports(include_board=True, by_id_first=True):
    """列出串口，USB 类在前。返回 PortInfo 列表。
    List serial ports, USB-class first. Returns a list of PortInfo.

    include_board=False 可滤掉 Linux 主板 ttyS*（调试时更快）。
    include_board=False drops the on-board ttyS* ports (faster while debugging).
    """
    out = []
    got = set()

    # ---- 1) pyserial 的信息（描述 / VID:PID 最准）----
    # pyserial's data -- the most accurate description / VID:PID source
    try:
        from serial.tools import list_ports as _lp
        for p in _lp.comports():
            dev = p.device
            vid = getattr(p, "vid", None)
            pid = getattr(p, "pid", None)
            desc = getattr(p, "description", "") or ""
            hwid = getattr(p, "hwid", "") or ""
            is_usb = bool(vid is not None) or "USB" in desc.upper() \
                or "USB" in hwid.upper()
            if IS_LINUX and not is_usb:
                # Linux 上 vid 为空的通常是主板口 / empty vid usually means on-board
                is_usb = not dev.startswith("/dev/ttyS")
            info = PortInfo(dev, desc, hwid, vid, pid, is_usb)
            out.append(info)
            got.add(dev)
    except Exception:
        pass

    # ---- 2) Linux 补充 glob 扫描（by-id / 未装 pyserial 时的兜底）----
    # Extra glob pass for Linux (by-id, and a fallback when pyserial is missing)
    if IS_LINUX:
        usb_paths, board_paths = _linux_scan()
        for path, is_by_id in usb_paths:
            if path in got:
                continue
            real = os.path.realpath(path)
            if real in {i.device for i in out} and not is_by_id:
                continue
            out.append(PortInfo(path, "udev 稳定名 / udev stable name" if is_by_id else "",
                                is_usb=True, by_id=is_by_id))
            got.add(path)
        if include_board:
            for path in board_paths:
                if path not in got:
                    out.append(PortInfo(path, "主板串口 / on-board UART", is_usb=False))
                    got.add(path)

    # ---- 3) 排序：USB > 主板；by-id 优先于 ttyUSB0 ----
    # Sorting: USB before on-board; by-id before ttyUSB0
    def key(i):
        return (0 if i.is_usb else 1,
                0 if (i.by_id and by_id_first) else 1,
                i.device)

    out.sort(key=key)
    return out


def list_port_names(usb_only=False, include_board=True):
    """只要设备路径列表。usb_only=True 时只给 USB 类串口。
    Just the device paths; usb_only=True keeps USB-class ports only."""
    ports = list_ports(include_board=include_board)
    if usb_only:
        ports = [p for p in ports if p.is_usb]
    return [p.device for p in ports]


def usb_ports():
    """只返回 USB 类串口的 PortInfo 列表。/ USB-class PortInfo list only."""
    return [p for p in list_ports() if p.is_usb]


def permission_hint(device):
    """打不开某个串口时，给出针对当前平台的人话排查提示。
    Human-readable troubleshooting hint for the current platform."""
    if IS_LINUX:
        user = os.environ.get("USER") or os.environ.get("LOGNAME") or "$USER"
        return ("\n".join([
            "Linux 下打不开串口，按顺序排查 / cannot open the port on Linux, in order:",
            "  1) 权限 / permissions: 把当前用户加入 dialout 组（改完必须重新登录）",
            "       sudo usermod -aG dialout %s" % user,
            "    临时验证 / quick test:  sudo chmod a+rw %s" % device,
            "    确认当前组 / confirm:   groups            # 应含 dialout",
            "  2) 设备是否真的在 / does it exist:  ls -l %s" % device,
            "  3) 是否被占用 / busy:     sudo lsof %s" % device,
            "  4) 内核是否识别 / kernel: dmesg | tail -20   # 看 ch341/cp210x",
            "  5) BRLTTY 会抢串口 / BRLTTY grabs serial ports:",
            "       sudo systemctl stop brltty-udev.service",
        ]))
    if IS_MAC:
        return ("\n".join([
            "macOS 下打不开串口 / cannot open the port on macOS:",
            "  1) 设备名一般是 /dev/tty.usbserial-XXXX 或 /dev/tty.usbmodemXXXX",
            "  2) 用 ls /dev/tty.* 确认；装驱动：CH340 / CP210x / FTDI",
            "  3) 是否有别的程序（串口助手、Arduino IDE）占着 / busy?",
        ]))
    return ("\n".join([
        "Windows 下打不开串口 / cannot open the port on Windows:",
        "  1) 设备管理器看端口号（COMx），是否与代码里一致",
        "     device manager: check the COMx number matches your code",
        "  2) 是否被串口助手/其他程序占用（占用会报 PermissionError）",
        "     occupied by another program (raises PermissionError)",
        "  3) 驱动是否装好：CH340 / CP210x / FTDI / driver installed?",
    ]))


def platform_setup_help():
    """给一份「这台机器上要用串口/UR，该做什么」的清单。
    A checklist of what this machine needs for serial / UR work."""
    lines = ["当前平台 / platform：%s   Python %s"
             % (sys.platform, sys.version.split()[0])]
    if IS_LINUX:
        lines += [
            "串口（USB-485）准备 / serial (USB-485) setup:",
            "  sudo usermod -aG dialout $USER     # 然后注销重登 / then re-login",
            "  python3 -m pip install pyserial",
            "  ls /dev/serial/by-id/              # 推荐用这里的稳定名 / preferred",
            "⚠ Ubuntu 22.04+ 用系统 Python 直接 pip install 会被 PEP 668 拦住，",
            "  必须建 venv： python3 -m venv .venv && source .venv/bin/activate",
            "  System pip is blocked by PEP 668 on Ubuntu 22.04+ -> use a venv.",
            "UR 工具法兰 485（TCP）/ UR tool-flange 485 (TCP):",
            "  直接连 54321，不需要 socat / connect 54321 directly, no socat needed",
            "  （若某工具只吃串口设备名 / if a tool insists on a device path:",
            "     socat pty,link=/tmp/ttyUR,raw,echo=0 tcp:<机器人IP>:54321 ）",
        ]
    elif IS_WINDOWS:
        lines += [
            "串口（USB-485）准备 / serial (USB-485) setup:",
            "  .venv\\Scripts\\python.exe -m pip install pyserial",
            "  设备管理器 → 端口(COM 和 LPT) 查 COM 号 / check the COM number",
            "  走 UR TCP 链路时**不需要** pyserial / pyserial is NOT needed for TCP",
        ]
    else:
        lines += ["  安装 pyserial / install pyserial: python3 -m pip install pyserial"]
    lines += [
        "Python 版本要求 / required Python: >= 3.8（Ubuntu 22.04 自带的 3.10 够用）",
        "唯一第三方依赖 / only third-party dep：pyserial（只有走串口才需要）",
        "  pyserial is needed for the serial link only; the UR TCP link is stdlib-only",
    ]
    return "\n".join(lines)
