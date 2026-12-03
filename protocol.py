#!/usr/bin/env python
# coding=utf-8
"""Modbus RTU 协议层：CRC16 + 功能码 + 快换寄存器/错误码常量。
Protocol layer: CRC16 + function codes + QuickLink register / error-code tables.

本文件是整库的「最底层」——不含任何 I/O，只有字节与数值的换算。
This module is the lowest layer of the library: no I/O at all, only bytes and numbers.

依据 / References:
  * 《QuickLink L2 用户手册 V1.0》第 9 章「Modbus RTU 通讯协议」
    QuickLink L2 User Manual V1.0, chapter 9 "Modbus RTU communication protocol"
  * Modbus Application Protocol Specification V1.1b3

通信参数 / Link parameters:
  Modbus RTU, 8N1 (8 data bits / no parity / 1 stop bit),
  CRC16 低字节在前 (CRC16, low byte transmitted first),
  寄存器数值高字节在前 (register values are big-endian / high byte first).

固件差异 / Firmware differences:
  V1.0 与 V1.1 的「波特率码」映射不同，且 V1.1 额外提供
  0x0004（错误码）、0x0005（锁定细化）。
  V1.0 and V1.1 use different baud-rate-code maps; V1.1 adds
  0x0004 (error code) and 0x0005 (lock detail).
"""

# --------------------------------------------------------------------------- #
# CRC-16/MODBUS
# 多项式 0x8005，初始值 0xFFFF，低位在前（反射），最终异或 0x0000。
# Polynomial 0x8005, init 0xFFFF, reflected (LSB first), final XOR 0x0000.
# 结果与《QuickLink L2 用户手册》示例帧逐字节吻合。
# Output matches the example frames in the QuickLink L2 manual byte for byte.
# --------------------------------------------------------------------------- #
def crc16(data: bytes) -> int:
    """返回 16 位 CRC（未拆分字节）。/ Return the 16-bit CRC as an int."""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def append_crc(data: bytes) -> bytes:
    """在 data 末尾追加 2 字节 CRC（低字节在前）。
    Append the 2-byte CRC to `data`, low byte first (Modbus RTU order)."""
    c = crc16(data)
    return data + bytes([c & 0xFF, (c >> 8) & 0xFF])


def check_crc(frame: bytes) -> bool:
    """校验整帧（含末尾 2 字节 CRC）是否正确。
    Verify a whole frame, CRC bytes included."""
    if len(frame) < 3:
        return False
    body, rx_crc = frame[:-2], frame[-2:]
    calc = crc16(body)
    return rx_crc[0] == (calc & 0xFF) and rx_crc[1] == ((calc >> 8) & 0xFF)


# --------------------------------------------------------------------------- #
# 功能码 / Function codes
# --------------------------------------------------------------------------- #
FC_READ_COILS = 0x01        # 读线圈 / read coils
FC_READ_DISCRETE = 0x02     # 读离散输入 / read discrete inputs
FC_READ_HOLDING = 0x03      # 读保持寄存器 / read holding registers
FC_READ_INPUT = 0x04        # 读输入寄存器 / read input registers
FC_WRITE_COIL = 0x05        # 写单个线圈 / write single coil
FC_WRITE_HOLDING = 0x06     # 写单个保持寄存器 / write single register
FC_WRITE_COILS = 0x0F       # 写多个线圈 / write multiple coils
FC_WRITE_REGISTERS = 0x10   # 写多个保持寄存器 / write multiple registers

# --------------------------------------------------------------------------- #
# 快换线圈地址 / QuickLink coil addresses
# --------------------------------------------------------------------------- #
COIL_LOCK = 0x0000          # 0=未锁定 / 1=已锁定；写 0xFF00 锁定、写 0x0000 解锁
                            # 0=unlocked / 1=locked; write 0xFF00 to lock, 0x0000 to unlock
COIL_TOOL_POWER = 0x0001    # 0=工具侧断电 / 1=工具侧上电；写 0xFF00 上电、0x0000 断电
                            # 0=tool side unpowered / 1=powered; write 0xFF00 / 0x0000

# --------------------------------------------------------------------------- #
# 快换保持寄存器地址 / QuickLink holding-register addresses
# --------------------------------------------------------------------------- #
REG_TEMP = 0x0000           # 温度 (℃)，有符号 int16 / temperature, signed int16
REG_FIRMWARE = 0x0001       # 固件版本，高字节=主版本，低字节=副版本
                            # firmware version, high byte = major, low byte = minor
REG_SLAVE_ADDR = 0x0002     # 从站地址 (1~247) / slave address (1..247)
REG_BAUDRATE_CODE = 0x0003  # 波特率码 / baud-rate code (map depends on firmware)
REG_ERROR_CODE = 0x0004     # V1.1 错误码 / error code (V1.1 only)
REG_LOCK_DETAIL = 0x0005    # V1.1 锁定状态细化 / lock detail (V1.1 only)

# --------------------------------------------------------------------------- #
# 波特率码映射 / Baud-rate code maps
# --------------------------------------------------------------------------- #
# V1.0 固件 / firmware V1.0
BAUDRATE_CODE_V10 = {
    38400: 1, 57600: 2, 115200: 3, 500000: 4, 1000000: 5,
}
CODE_BAUDRATE_V10 = {v: k for k, v in BAUDRATE_CODE_V10.items()}
# V1.1 固件 / firmware V1.1
BAUDRATE_CODE_V11 = {
    9600: 1, 19200: 2, 38400: 3, 57600: 4, 115200: 5,
    230400: 6, 460800: 7, 921600: 8,
}
CODE_BAUDRATE_V11 = {v: k for k, v in BAUDRATE_CODE_V11.items()}

# --------------------------------------------------------------------------- #
# 复位指令 —— 不是 Modbus 帧，原样发送即可
# Reset frame -- NOT a Modbus frame, just send these raw bytes.
# ⚠ 副作用：会把站号恢复成 1、波特率码恢复成 5(115200)，且不保证清除故障码。
# ⚠ Side effect: resets slave address to 1 and baud code to 5 (115200);
#   it does NOT guarantee clearing the fault code.
# --------------------------------------------------------------------------- #
RESET_FRAME = bytes([0xAA, 0x55, 0x5A, 0xA5, 0xCB, 0x37])

# --------------------------------------------------------------------------- #
# UR 机械臂侧参数 / UR robot-side parameters
# --------------------------------------------------------------------------- #
# UR 的 Tool Comm Forwarder (URCap/URCapX) 把工具法兰的 485 转发到该 TCP 端口。
# UR's Tool Comm Forwarder forwards the tool-flange RS-485 to this TCP port.
DEFAULT_UR_TOOL_PORT = 54321
UR_TOOL_BAUDRATE = 115200   # 必须与快换波特率码一致 / must match the QuickLink baud code

# TCI (Tool Communication Interface) 配置脚本 / script that enables the TCI
# PolyScope X 用 set_tool_communication / set_tool_voltage；
# ⚠ 这是**运行时**设置：稳妥做法是把它放进示教器程序里并让程序保持运行。
# On PolyScope X these are RUNTIME settings: the robust approach is to put this
# into a program on the teach pendant and keep that program running.
UR_SCRIPT_ENABLE_TCI = (
    "set_tool_voltage(24)\n"
    "set_tool_communication(True, 115200, 0, 1, 1.5, 3.5)\n"
)

# --------------------------------------------------------------------------- #
# Modbus 异常码 / Modbus exception codes
# 从站应答 func|0x80 + 异常码 / the slave replies func|0x80 followed by the code
# --------------------------------------------------------------------------- #
EXCEPTION_TEXT = {
    0x01: "非法功能码 / illegal function",
    0x02: "非法数据地址 / illegal data address",
    0x03: "非法数据值 / illegal data value",
    0x04: "从站设备故障 / slave device failure",
    0x05: "确认（长操作进行中）/ acknowledge (long operation in progress)",
    0x06: "从站忙 / slave device busy",
}

# --------------------------------------------------------------------------- #
# V1.1 错误码含义 / V1.1 error-code meanings  (寄存器 0x0004 / register 0x0004)
# ★ 实测教训：错误码 1 是**可自行恢复的状态性故障**（2026-09-14 读到 1，
#   09-15 复测回 0，期间快换仍能正常锁紧并给工具侧供电）。
#   不要一看到就判返修，**先复测一次**。
# ★ Field lesson: code 1 is a *self-recoverable* state fault. Don't declare the
#   hardware dead on sight -- re-read it once before drawing conclusions.
# --------------------------------------------------------------------------- #
ERROR_CODES = {
    0: "无错误 / no error",
    1: "锁紧机构通信类故障 / locking-mechanism communication fault",
    2: "过热 / over-temperature",
    3: "过载 / overload",
    4: "锁紧机构位置异常 / locking-mechanism position error",
    5: "电源/上电自检不符 / power-on self-test mismatch",
    6: "MODE IO 故障 / MODE IO fault",
    7: "CONTROL IO 故障 / CONTROL IO fault",
}

# --------------------------------------------------------------------------- #
# V1.1 锁定细化含义 / V1.1 lock-detail meanings  (寄存器 0x0005 / register 0x0005)
# --------------------------------------------------------------------------- #
LOCK_DETAIL = {
    0: "未完全锁紧 / 已解锁 (not fully locked / unlocked)",
    1: "双条件满足（完全锁紧）/ both conditions met (fully locked)",
    2: "仅锁紧机构检测满足 / mechanism-side detection only",
    3: "仅工具侧检测满足 / tool-side detection only",
}

# --------------------------------------------------------------------------- #
# 485 盒子（2EDGKPMA-5.08 6pin）线序 / 485 box pinout (2EDGKPMA-5.08, 6-pin)
# ⚠ 按线色认线，不要按端子序号 —— 手册里「黑线」没有独立 pin 号。
# ⚠ Identify wires by COLOUR, not by terminal number: in the manual the black
#   wire has no pin number of its own.
# --------------------------------------------------------------------------- #
WIRING = {
    "pin1_white": "Mode IO（485 控制时不接）/ Mode IO (leave open in 485 mode)",
    "pin2_yellow": "Ctrl IO（485 控制时不接）/ Ctrl IO (leave open in 485 mode)",
    "pin3_brown": "GND（Mode/Ctrl IO 的地，485 控制时不接）/ "
                  "GND for Mode/Ctrl IO (leave open in 485 mode)",
    "black": "24V- 供电地 —— 必须与 485 模块 GND 共地！ / "
             "24V- supply ground -- MUST be common-ground with the 485 adapter!",
    "pin4_red": "24V+",
    "pin5_green": "485B",
    "pin6_blue": "485A",
}

DEFAULT_SLAVE = 1
DEFAULT_BAUDRATE = 115200


__all__ = [
    "crc16", "append_crc", "check_crc",
    "FC_READ_COILS", "FC_READ_DISCRETE", "FC_READ_HOLDING", "FC_READ_INPUT",
    "FC_WRITE_COIL", "FC_WRITE_HOLDING", "FC_WRITE_COILS", "FC_WRITE_REGISTERS",
    "COIL_LOCK", "COIL_TOOL_POWER",
    "REG_TEMP", "REG_FIRMWARE", "REG_SLAVE_ADDR", "REG_BAUDRATE_CODE",
    "REG_ERROR_CODE", "REG_LOCK_DETAIL",
    "BAUDRATE_CODE_V10", "CODE_BAUDRATE_V10",
    "BAUDRATE_CODE_V11", "CODE_BAUDRATE_V11",
    "RESET_FRAME", "UR_SCRIPT_ENABLE_TCI",
    "EXCEPTION_TEXT", "ERROR_CODES", "LOCK_DETAIL", "WIRING",
    "DEFAULT_SLAVE", "DEFAULT_BAUDRATE",
    "DEFAULT_UR_TOOL_PORT", "UR_TOOL_BAUDRATE",
]
