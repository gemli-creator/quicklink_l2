#!/usr/bin/env python
# coding=utf-8
"""朝闻道 QuickLink L2 电动快换 + 末端工具 控制库（Modbus RTU / RS-485）。
Chaowendao QuickLink L2 electric quick-change + end-effector control library
(Modbus RTU / RS-485).

控制快换本体，也控制**挂在快换上**的末端工具（AG-95 夹爪 / DGM 吸盘）——
它们在同一条 485 总线上，各有独立站号。
Drives the changer itself AND the end-effector tools mounted on it (AG-95
gripper / DGM suction module). They share one 485 bus, each with its own slave
address.

═══════════════════════════════════════════════════════════════════════════
  日常只有两个动作 / two calls for day-to-day work
═══════════════════════════════════════════════════════════════════════════
    rig.ready()     锁定快换 + 工具侧 24V 上电 + 夹爪自动初始化（三步幂等）
    rig.unlock()    解锁快换，卸下工具

═══════════════════════════════════════════════════════════════════════════
  快速上手 / Quick start
═══════════════════════════════════════════════════════════════════════════
走 UR 机械臂工具法兰的 485（推荐，不用往末端再拉一根线）：
Over the UR tool-flange 485 (recommended: no extra cable to the end effector):

    from quicklink_l2 import Rig

    rig = Rig(ur="192.168.56.101")   # 自动连 UR 工具法兰 485 + 认站号 + 找夹爪
    rig.ready()                      # 锁定 + 上电 + 夹爪初始化（重复调没事）

    rig.gripper.open()               # 张开
    rig.gripper.grab(force=60)       # 夹紧（抓到物体返回 True）
    rig.gripper.move_to(500)         # 开到一半，返回实际停住的位置
    rig.gripper.status()             # 反馈检测：是否初始化/状态/实际位置
    rig.gripper.release()            # 松开

    rig.unlock()                     # 解锁（工具会脱开，先托住！）

USB 转 485 接电脑（开发调试用）/ USB-to-485 on your PC (for development):

    rig = Rig()                      # 自动找串口、自动认快换站号
    rig = Rig(port="COM4", quickchange_slave=2, tool_slave=1)   # 精确指定

更细的控制 / finer control:

    ql = QuickLink.find_ur("192.168.56.101")   # 或 QuickLink.find() 走 USB
    ql.lock(); ql.status(); ql.power_on(); ql.unlock()
    g  = AG95(ql, slave=1)                     # 夹爪对象（ql 是已连接的快换）
    g.initialize(); g.set_force(60); g.set_position(500)

★ 想用**你们自己的**工具驱动？把总线交给它，别再自己开连接：
★ Want to use YOUR OWN tool driver? Hand it this bus; do not open your own:

    bus = rig.bus                    # 同一条 485 的 Modbus 客户端
    bus.slave = 1
    bus.write_register(0x0103, 500)

UR 侧配置（开工具通信 / 链路体检）/ UR-side setup (enable TCI, link check):

    from quicklink_l2 import ur_utils
    print(ur_utils.diagnose("192.168.56.101"))
    ur_utils.enable_tool_communication("192.168.56.101")   # 发 URScript 开 TCI
    st = ur_utils.read_joint_state("192.168.56.101")       # 纯只读，看机器人动没动

═══════════════════════════════════════════════════════════════════════════
  ★ 顺序很重要 / Order matters
═══════════════════════════════════════════════════════════════════════════
工具能被通信，必须**同时**满足「快换已锁定」+「工具侧 24V 已上电」。
缺一条，工具在总线上就是不存在的：发什么都是超时，**不是它坏了**。
A tool is reachable only when the changer is locked AND the tool side is
powered. Miss either one and the tool is simply not on the bus -- every request
times out. It does not mean the tool is broken.

而且夹爪**每次工具侧重新上电都会回到「未初始化」**（指示灯红闪），此时发位置
指令会被异常 0x04 拒绝 —— rig.ready() 默认已帮你初始化。
A gripper also resets to "uninitialised" (red blinking LED) on EVERY tool-side
power cycle and then rejects position commands with exception 0x04; rig.ready()
initialises it for you.

═══════════════════════════════════════════════════════════════════════════
  ★★★ 一条总线只能有一个主人 / ONE BUS, ONE MASTER ★★★
═══════════════════════════════════════════════════════════════════════════
快换和末端工具在**同一条 485 总线**上（无论是 USB-485 适配器还是 UR 法兰的
TCP 54321 转发），各自有独立站号（本项目约定：快换 = 2，工具保持出厂 1）。
**站号不同只解决「谁来回话」，不解决「谁有权说话」** —— 一条 RS-485 同一时刻
只能有一个 master 在发。所以：

**不要在你们的代码里再 open 一个串口、也不要再连一条 TCP 到 54321。**
两个连接会互相吃掉对方的字节；在 UR 法兰链路上还会触发转发器的瞬时静默态
（连得上但约 0.6 秒一个字节都不回）。要复用链路就用 `rig.bus`。
The changer and the tools share ONE 485 bus, each with its own slave address
(changer = 2, tools keep the factory 1). Distinct addresses solve WHICH DEVICE
answers, not WHO MAY TALK: RS-485 allows only one master at a time. So do NOT
open another serial port or a second TCP connection to 54321 -- the two
connections steal each other's bytes and, on the UR flange link, trigger the
forwarder's silent window (~0.6 s with zero bytes). Reuse it through rig.bus.

═══════════════════════════════════════════════════════════════════════════
  ⚠ 运动安全（重要）/ Motion safety (important)
═══════════════════════════════════════════════════════════════════════════
本库**默认拦截一切机械臂运动指令**（movel/movej/speedl/servoj…），
URScript 里带了也不会发出去，会抛 safety.MotionBlocked。
This library BLOCKS every robot motion command by default (movel/movej/speedl/
servoj ...). Such a script never leaves the machine and raises
safety.MotionBlocked.

确认人机安全后放行 / once the area is verified clear:
    from quicklink_l2 import safety
    safety.set_motion_allowed(True)     # 或 / or: with safety.motion_allowed():

另见 / see also：ur_utils.read_joint_state() / check_program_state() —— 这两个可以
在不动机器人的前提下判断「机械臂是否静止」「脚本通道是否被坏程序堵住」。
These two let you judge "is the arm static" and "is the script channel blocked"
without moving anything. Test your motion counters with `is_static`, not by eye.

═══════════════════════════════════════════════════════════════════════════
  模块结构（从下往上 5 层 + 2 个辅助）/ Module layout (5 layers + 2 helpers)
═══════════════════════════════════════════════════════════════════════════
    protocol.py   CRC16 + 功能码 + 寄存器/错误码常量   （无 I/O / no I/O）
    transport.py  串口 / TCP 两种链路 + 跨平台串口枚举
    bus.py        通用 Modbus RTU 客户端（工具驱动的基础）
    driver.py     QuickLink 快换驱动 + 站号/固件探测
    tool.py       末端工具：Tool 基类 / AG95 夹爪 / Suction 吸盘
    rig.py        Rig 傻瓜总控（一行连好，推荐入口）
    safety.py     运动安全闸（辅助）/ motion safety gate (helper)
    ur.py         UR 机械臂侧：开 TCI / 体检 / 只读状态（辅助）

跨平台 / Cross-platform：Windows / Ubuntu 22.04 (ROS 2 Humble) / macOS 均可。
唯一第三方依赖 pyserial，且**只有走串口链路才需要**；走 UR TCP 只用标准库。
Works on Windows / Ubuntu 22.04 (ROS 2 Humble) / macOS. The only third-party
dependency is pyserial, needed for the SERIAL link only; the UR TCP link is
standard-library only.

★ Ubuntu 22.04+ 注意 / note：系统 Python 直接被 PEP 668（externally-managed
environment）拦住，`pip install` 会拒绝执行，必须建 venv；
Windows 上则不是必须的。也可以完全不装 —— 走法兰 TCP 链路零依赖，
直接把 quicklink_l2/ 目录放到你脚本旁边即可。
On Ubuntu 22.04+ system pip is blocked by PEP 668 (externally-managed
environment) and refuses to install: use a venv. On Windows a venv is optional.
You can also skip installation entirely: the flange TCP link needs no
third-party package, so copying the quicklink_l2/ folder next to your script is
enough.
"""

# 版本号。⚠ 改这里时同步改 pyproject.toml 的 version（两处都写着）。
# Version. ⚠ Keep this in sync with `version` in pyproject.toml (both places).
__version__ = "1.3.0"

# ---- 协议层 / protocol layer ----
from .protocol import (
    crc16, append_crc, check_crc,
    FC_READ_COILS, FC_READ_DISCRETE, FC_READ_HOLDING, FC_READ_INPUT,
    FC_WRITE_COIL, FC_WRITE_HOLDING, FC_WRITE_COILS, FC_WRITE_REGISTERS,
    COIL_LOCK, COIL_TOOL_POWER,
    REG_TEMP, REG_FIRMWARE, REG_SLAVE_ADDR, REG_BAUDRATE_CODE,
    REG_ERROR_CODE, REG_LOCK_DETAIL,
    BAUDRATE_CODE_V10, BAUDRATE_CODE_V11, CODE_BAUDRATE_V10, CODE_BAUDRATE_V11,
    RESET_FRAME, UR_SCRIPT_ENABLE_TCI,
    EXCEPTION_TEXT, ERROR_CODES, LOCK_DETAIL, WIRING,
    DEFAULT_SLAVE, DEFAULT_BAUDRATE, DEFAULT_UR_TOOL_PORT, UR_TOOL_BAUDRATE,
)

# ---- 链路层 / transport layer ----
from .transport import (
    SerialTransport, TcpTransport, TransportError, make_transport,
    PortInfo, list_ports, list_port_names, usb_ports,
    permission_hint, platform_setup_help,
    IS_WINDOWS, IS_LINUX, IS_MAC,
)

# ---- 总线层 / bus layer（末端工具驱动的基础）/ basis for tool drivers ----
from .bus import ModbusBus, ModbusBusError

# ---- 快换驱动 / QuickLink driver ----
from .driver import (
    QuickLink, QuickLinkError, QuickLinkTimeout,
    find_quicklink, find_quicklink_over_ur, probe_slave,
)

# ---- 末端工具 / end-effector tools ----
from .tool import Tool, AG95, AG95Error, Suction

# ---- 傻瓜总控 / one-liner front door ----
from .rig import Rig, is_verbose, set_verbose

# ---- 辅助 / helpers ----
from . import safety
from . import ur as ur_utils

__all__ = [
    # 傻瓜总控 / front door
    "Rig",
    "set_verbose",
    "is_verbose",
    # 快换 / QuickLink
    "QuickLink", "QuickLinkError", "QuickLinkTimeout",
    "find_quicklink", "find_quicklink_over_ur", "probe_slave",
    # 末端工具 / end-effector tools
    "Tool", "AG95", "AG95Error", "Suction",
    # 总线（给自研驱动）/ bus for your own driver
    "ModbusBus", "ModbusBusError",
    # 链路 / links
    "SerialTransport", "TcpTransport", "TransportError", "make_transport",
    # 串口枚举 / serial enumeration
    "PortInfo", "list_ports", "list_port_names", "usb_ports",
    "permission_hint", "platform_setup_help",
    "IS_WINDOWS", "IS_LINUX", "IS_MAC",
    # UR 机械臂侧 / UR robot side
    "ur_utils", "DEFAULT_UR_TOOL_PORT", "UR_TOOL_BAUDRATE",
    # 运动安全闸 / motion safety gate
    "safety",
    # CRC / 协议常量 / protocol constants
    "crc16", "append_crc", "check_crc",
    "FC_READ_COILS", "FC_READ_DISCRETE", "FC_READ_HOLDING", "FC_READ_INPUT",
    "FC_WRITE_COIL", "FC_WRITE_HOLDING", "FC_WRITE_COILS", "FC_WRITE_REGISTERS",
    "COIL_LOCK", "COIL_TOOL_POWER",
    "REG_TEMP", "REG_FIRMWARE", "REG_SLAVE_ADDR", "REG_BAUDRATE_CODE",
    "REG_ERROR_CODE", "REG_LOCK_DETAIL",
    "BAUDRATE_CODE_V10", "BAUDRATE_CODE_V11", "CODE_BAUDRATE_V10", "CODE_BAUDRATE_V11",
    "RESET_FRAME", "UR_SCRIPT_ENABLE_TCI",
    "EXCEPTION_TEXT", "ERROR_CODES", "LOCK_DETAIL", "WIRING",
    "DEFAULT_SLAVE", "DEFAULT_BAUDRATE",
]
