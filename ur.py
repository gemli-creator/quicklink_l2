#!/usr/bin/env python
# coding=utf-8
"""UR 机械臂侧辅助 —— 打开工具法兰 485（TCI）与链路体检。
UR robot-side helpers -- enable the tool-flange 485 (TCI) and inspect the link.

═══════════════════════════════════════════════════════════════════════
PolyScope X（UR7e 等）实操要点 —— 全部在真机上验证过
PolyScope X (UR7e & friends) field notes -- all verified on real hardware
═══════════════════════════════════════════════════════════════════════

① 通过 socket 下发 URScript 有两条**硬性**格式要求，违反则脚本被
   **静默丢弃**（socket 只回状态流，看不出任何报错）：
   Sending URScript over a socket has TWO hard formatting rules. Violate either
   and the script is SILENTLY DISCARDED -- the socket only returns a status
   stream, so nothing looks wrong:

     - 脚本必须以函数定义开头、各行缩进、最后一行 `end` 顶格：
       The script must start with a function definition, indent every line, and
       end with `end` at column 1:
           def x():
             set_tool_voltage(24)
           end
     - 发完必须**读走 >=79 字节**再关闭 socket，否则数据在脚本执行前
       就被 TCP 丢弃。
       Read at least 79 bytes back before closing the socket, otherwise the data
       is dropped by TCP before the script runs.

   实测 / measured：裸语句（`set_tool_voltage(24)` 直接发）或发完立刻 close，
   控制器完全不执行，且不给任何提示 —— 这是最容易踩的坑。
   A bare statement, or an immediate close, executes nothing and reports nothing.
   This is the easiest trap to fall into.

② 语法错误**会**回显在 socket 上，格式如：
   Syntax errors ARE echoed on the socket, e.g.:
       compile_error_name_not_found:xxx:
       compile_error_stand_alone_expression_is_not_allowed:
   所以「没收到 error」可以当作「编译通过」的证据。
   So "no error received" is evidence that compilation succeeded.

③ `set_tool_voltage()` / `set_tool_communication()` 是**运行时**设置
   （官方原文：activate or deactivate the TCI）。PolyScope X 目前没有
   Installation 里的 TCI 开关，所以官方 Tool Comm Forwarder URCapX 的
   README 就是这么写的：在机器人的**程序**里加一个 Script 节点放这两行。
   ⇒ 稳妥做法是让该程序**保持运行**（循环 / Wait 节点）。
   Both calls are RUNTIME settings ("activate or deactivate the TCI"). PolyScope X
   has no TCI switch under Installation, which is why the official URCapX README
   says to put these two lines in a Script node of the robot PROGRAM. So keep
   that program RUNNING (a loop or a Wait node).

④ `set_tool_communication` 参数（官方 Script Directory 18.50）：
   Parameters (official Script Directory 18.50):
       set_tool_communication(enabled, baud_rate, parity, stop_bits,
                              rx_idle_chars, tx_idle_chars)
       baud_rate 合法值 / allowed: 9600/19200/38400/57600/115200/1000000/2000000/5000000
       parity: 0=无/none 1=奇/odd 2=偶/even   stop_bits: 1/2
       rx_idle_chars: 1.0~40.0               tx_idle_chars: 0.0~40.0
   QuickLink L2 / AG-95 都是 115200 8N1 → (True,115200,0,1,1.5,3.5)

⑤ 工具法兰 485 要能跨网访问，还需要机器人上装官方
   **Tool Comm Forwarder URCapX**，并在 Application 界面 → URCaps →
   选中它 → 按 **Start**（默认是 inactive，未 Start 时连 54321 会被拒）。
   Cross-network access to the flange 485 additionally requires the official
   Tool Comm Forwarder URCapX, started from Application -> URCaps -> Start
   (it is inactive by default; connecting to 54321 is refused until started).

端口速查（UR7e / PolyScope X 实测开放）/ Port map (measured on UR7e / PolyScope X):
    80     Web（nginx）
    30001  Primary client（状态流；脚本能否执行见 ①）
    30002  Secondary client（状态流；官方 CLI 推荐的下发端口）
    30003  实时状态流（125Hz，4 字节长度 + 152×8 字节）
    30004  RTDE
    30011  厂商新端口（状态流，行为同 30001）
    30012  厂商新端口（状态流，行为同 30002）
    30013  实时状态流（同 30003）
    30020  **PolyScope X 新文本控制接口**（可用来查程序状态，见下）
    54321  工具法兰 485 转发口（URCapX）

30020 的用法 / how 30020 works：**它是逐行接收的文本接口**，对每一行都回一行
处理结果，把它不认识的行以 `discard: <原因>: <你发的那一行>` 的形式顶回来。
It is a line-oriented text interface: every line gets a reply line, and unknown
lines come back as `discard: <reason>: <your line>`.

⚠⚠ **2026-09-14 重要更正（推翻一条曾经的错误结论）**
⚠⚠ IMPORTANT CORRECTION (2026-09-14) -- it overturns an earlier wrong conclusion
曾经看到 30020 回 `discard: Program is in an invalid state`，就判断「控制器里挂着
无效程序，所有外部脚本下发都被拒绝，必须去示教器按 Stop」—— **这个判断是错的**。
Seeing `discard: Program is in an invalid state` on 30020 was once read as "the
controller holds an invalid program, all external scripts are rejected, press
Stop on the pendant". That is WRONG.

用「机器人反向回连本机」做了自证实验后确认 / Proved with a call-back experiment:
    * 发一个含 socket_open 的 def 脚本到 30002 → **收到回连数据**，脚本确实执行了；
      a def script with socket_open on 30002 -> the call-back data arrived;
    * 发一个带 `while` + `sleep(1.0)` 的 25 秒循环脚本 → 收到 27 次心跳 + `DONE`，
      完整跑完；
      a 25 s loop with while + sleep(1.0) -> 27 heartbeats plus DONE;
    * 而这两个实验**自始至终 30020 都在回 `Program is in an invalid state`**。
      and 30020 said "invalid state" throughout both experiments.

⇒ 结论 / conclusion：**30020 这句回显与脚本通道能不能用无关**，它只是把不认识的
行 discard 掉。**不要把它当判据，更不要因为这句话就要求用户去示教器按 Stop。**
That echo says NOTHING about whether the script channel works -- it just discards
unrecognised lines. Never use it as a criterion, and never ask the user to press
Stop because of it.

**判断远程脚本到底有没有执行，唯一可靠的办法是让脚本产生一个我们能观测到的
副作用**（反向回连本机、定时发心跳）。参考实现见
`archive/scripts/ur_bringup.py`（回连自证）与 `archive/scripts/ur_tci_hold.py`
（心跳自证）。
The ONLY reliable way to know whether a remote script ran is to make it produce an
observable side effect (call back to this machine, or send heartbeats). See
archive/scripts/ur_bringup.py and ur_tci_hold.py.

另 / also：曾经以为「带 sleep/循环的脚本从远端下发不执行」，也是错的 ——
实测 `while` + `sleep` 完全可用。当时的失败其实是 socket 关得太早（见 ①）导致的
假象。
An earlier "scripts with sleep/loops do not run remotely" belief was also wrong:
the real cause was closing the socket too early (see ①).

⚠ 仍需保持警惕 / still be careful：控制器里若有**残留的运动指令**，在程序状态被
放过的瞬间可能被执行，机械臂会毫无预兆地动（已发生过一次）。因此本库默认拦截
一切运动指令（见 safety 模块）。
A LEFTOVER motion command in the controller can execute the moment the program
state allows it, moving the arm with no warning (this happened once). The library
therefore blocks all motion commands by default -- see the safety module.

──── 30003 实时报文结构（PolyScope X / UR7e 实测，2026-09-14）────
──── 30003 real-time packet layout (measured on UR7e, 2026-09-14) ────
以 4 字节大端长度头开头，实测值 **1220（0x000004C4）**，即整包 1224 字节、
负载 1216 字节 = **152 个 double（大端）**。按「负载内 double 下标」记：
Starts with a 4-byte big-endian length header, measured **1220 (0x000004C4)**,
so 1224 bytes total and a 1216-byte payload = 152 big-endian doubles. Indices are
into that payload:

    0        控制器运行时间（秒，非 Unix 时间戳）/ controller uptime, seconds
    1..6     q_actual        关节角 (rad) / joint angles
    7..12    qd_actual       关节角速度 (rad/s) ← 判「是否静止」看这个
                              ← use this to decide whether the arm is static
    13..18   I_actual        关节电流 (A) / joint currents
    19..24   actual_TCP_force  六维力 / TCP force
    31..36   q_target        关节目标角 (rad) / commanded joint angles
    67..72   TCP 位姿 / TCP pose [x,y,z(mm), rx,ry,rz(rad)]
    86..91   关节温度 (℃) / joint temperatures
"""

import socket
import time

from . import protocol as P
from . import safety

__all__ = [
    "wrap_script", "build_tci_script", "extract_errors", "send_script",
    "enable_tool_communication", "probe_tcp", "check_ports",
    "check_program_state", "read_joint_state", "diagnose",
    "PORT_DASHBOARD", "PORT_PRIMARY", "PORT_SECONDARY", "PORT_REALTIME",
    "PORT_RTDE", "PORT_PSX_STATE_A", "PORT_PSX_STATE_B", "PORT_PSX_REALTIME",
    "PORT_PSX_CONTROL", "PORT_TOOL_COMM", "PORT_HTTP", "MIN_READ_BYTES",
]

# ---- UR 控制器端口 / UR controller ports ----
PORT_DASHBOARD = 29999      # Dashboard（PolyScope X 上实测关闭）/ closed on PSX
PORT_PRIMARY = 30001        # 主客户端接口（状态流）/ primary client (status stream)
PORT_SECONDARY = 30002      # 次客户端接口（官方推荐的下发端口）/ recommended for scripts
PORT_REALTIME = 30003       # 实时状态流（125 Hz）/ real-time stream
PORT_RTDE = 30004           # RTDE
PORT_PSX_STATE_A = 30011    # PolyScope X 新端口（状态流）
PORT_PSX_STATE_B = 30012    # PolyScope X 新端口（状态流）
PORT_PSX_REALTIME = 30013   # PolyScope X 实时状态流
PORT_PSX_CONTROL = 30020    # PolyScope X 文本控制接口（程序状态查询）
PORT_TOOL_COMM = P.DEFAULT_UR_TOOL_PORT   # 54321 工具法兰 485 转发口
PORT_HTTP = 80              # Web 界面 / web UI

MIN_READ_BYTES = 79         # 官方要求：关 socket 前至少读走这么多字节
                            # official minimum to read back before closing
RT_PKT_HEADER = b"\x00\x00\x04\xc4"   # 30003 长度头：1220 = 152×8 字节负载
RT_PKT_PAYLOAD = 1216
RT_PKT_DOUBLES = 152


# ------------------------------------------------------------------ #
# URScript 组帧 / 下发 / Framing and sending URScript
# ------------------------------------------------------------------ #
def wrap_script(lines, name="ur_script", secondary=False):
    """把若干语句包装成 PolyScope X 能识别的 URScript 程序。
    Wrap statements into a URScript program PolyScope X accepts.

    PolyScope X 要求：`def`/`sec` 开头（第 1 列）、其余行至少缩进一个
    空格、最后一行 `end` 顶格。secondary=True 用 `sec`（次要程序，不会
    打断示教器上的主程序，但**不允许使用物理时间**：sleep/move 等）。
    Requirements: `def`/`sec` at column 1, every other line indented by at least
    one space, final `end` at column 1. secondary=True emits `sec`, a secondary
    program that does not interrupt the pendant program but may NOT use physical
    time (no sleep, no move).
    """
    if isinstance(lines, str):
        lines = [l for l in lines.splitlines() if l.strip()]
    kw = "sec" if secondary else "def"
    out = [f"{kw} {name}():"]
    out += ["  " + l.strip() for l in lines]
    out.append("end")
    return "\n".join(out) + "\n"


def build_tci_script(voltage=24, baudrate=P.UR_TOOL_BAUDRATE, parity=0,
                     stop_bits=1, rx_idle_chars=1.5, tx_idle_chars=3.5,
                     name="ql_tci_setup", secondary=False):
    """生成开启工具通信(TCI) + 设置法兰电压的 URScript（已按官方格式包装）。
    Build the URScript that enables the TCI and sets the flange voltage, already
    wrapped in the required format."""
    lines = [
        f"set_tool_voltage({int(voltage)})",
        f"set_tool_communication(True, {int(baudrate)}, {int(parity)}, "
        f"{int(stop_bits)}, {rx_idle_chars}, {tx_idle_chars})",
    ]
    return wrap_script(lines, name=name, secondary=secondary)


def extract_errors(text):
    """从 socket 回显里挑出编译/运行错误（UR 会回显 compile_error_* 等）。
    Pick compile/run errors out of the socket echo (UR sends compile_error_*)."""
    out = []
    for raw in text.splitlines():
        low = raw.lower()
        if "error" in low or "not_allowed" in low or "not found" in low:
            out.append(raw.strip())
    return out


def send_script(host, script, port=PORT_SECONDARY, timeout=5.0,
                drain=2.0, min_read=MIN_READ_BYTES, allow_motion=None):
    """下发 URScript 并返回控制器回显文本。
    Send URScript and return the controller's echo text.

    关键 / critical：发完必须读走 >=min_read 字节再关闭，否则脚本会被丢弃
    （见模块文档 ①）。回显里若含 `compile_error_*` 说明脚本没通过编译。
    Read at least min_read bytes before closing, or the script is discarded (see
    module doc ①). An echo containing compile_error_* means compilation failed.

    ⚠ **运动安全闸（默认开启）**：脚本里一旦出现 movel/movej/speedl/
    servoj 等运动函数，会在**发出任何字节之前**抛 safety.MotionBlocked。
    确认人机安全后，用 allow_motion=True（单次）或
    safety.set_motion_allowed(True)（全局）放行。
    ⚠ MOTION SAFETY GATE (on by default): any script containing movel/movej/
    speedl/servoj raises safety.MotionBlocked BEFORE a single byte is sent. Once
    the area is verified clear, pass allow_motion=True (one call) or call
    safety.set_motion_allowed(True) (global).
    """
    # 先过安全闸：含运动指令且未授权 → 一个字都不发
    # Gate first: unauthorised motion means not a single byte leaves
    safety.assert_no_motion(script, allow=allow_motion, where="send_script()")

    s = socket.create_connection((host, port), timeout=timeout)
    try:
        s.settimeout(0.5)
        s.sendall(script.encode("ascii"))
        got = bytearray()
        t0 = time.time()
        while len(got) < min_read and time.time() - t0 < drain:
            try:
                d = s.recv(8192)
            except socket.timeout:
                continue
            if not d:
                break
            got += d
        # 再收一小段，把可能紧随其后的编译报错也抓回来
        # One more short read to catch a compile error that arrives right after
        t1 = time.time()
        while time.time() - t1 < 0.4:
            try:
                d = s.recv(8192)
            except socket.timeout:
                break
            if not d:
                break
            got += d
    finally:
        s.close()
    return got.decode("latin-1", "ignore")


def enable_tool_communication(host, voltage=24, baudrate=P.UR_TOOL_BAUDRATE,
                              parity=0, stop_bits=1, rx_idle_chars=1.5,
                              tx_idle_chars=3.5, port=PORT_SECONDARY,
                              timeout=5.0, secondary=False):
    """让机器人打开工具法兰 485（TCI）并把法兰供电设为 24V。
    Make the robot enable the tool-flange 485 (TCI) and set the flange supply to 24 V.

    ⚠ PolyScope X 上这是**运行时**设置：更稳的做法见模块文档 ③ ——
    在示教器程序里放一个 Script 节点并让程序保持运行。
    ⚠ This is a RUNTIME setting on PolyScope X. The robust approach is module doc
    ③: put a Script node in a pendant program and keep it running.

    返回 (脚本文本, 控制器回显, 错误列表)。
    Returns (script_text, controller_echo, error_list).
    """
    script = build_tci_script(voltage, baudrate, parity, stop_bits,
                              rx_idle_chars, tx_idle_chars,
                              secondary=secondary)
    echo = send_script(host, script, port=port, timeout=timeout)
    return script, echo, extract_errors(echo)


# ------------------------------------------------------------------ #
# 体检 / Diagnostics
# ------------------------------------------------------------------ #
def probe_tcp(host, port, timeout=1.5):
    """端口是否可连（True/False）。/ Whether the port accepts a connection."""
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def check_ports(host, timeout=1.5, probe_tool_port=True):
    """体检 UR 侧各端口，返回 {端口名: (端口号, 是否可连)}。
    Probe the UR-side ports. Returns {name: (port, reachable)}.

    ⚠⚠ **副作用警告**：探测 54321（工具法兰 485 转发口）时，我们是「连上不发
    数据就关掉」—— 这正是触发 UR 转发器**瞬时静默态**的动作：接下来约 **0.6
    秒**内新建的连接连得上但一个字节都不回。所以：
      * 不要在 find_ur() 之前刚跑过 check_ports()（会让探测偶发失败）；
      * 真需要连着做，请给 find_ur() 留出重试（默认 attempts=3 已覆盖）。
    传 probe_tool_port=False 可以跳过这一项，避免踩到静默态。
    ⚠⚠ SIDE EFFECT: probing 54321 connects and closes without sending anything,
    which is exactly what puts the UR forwarder into its TRANSIENT SILENT WINDOW:
    for the next ~0.6 s new connections complete the handshake but carry zero
    bytes. Therefore do not run check_ports() immediately before find_ur(), and
    if you must, rely on find_ur()'s retries (attempts=3 covers it). Pass
    probe_tool_port=False to skip that probe entirely.
    """
    tests = {
        "Dashboard(29999)": PORT_DASHBOARD,
        "URScript主/primary(30001)": PORT_PRIMARY,
        "URScript次/secondary(30002)": PORT_SECONDARY,
        "实时状态/realtime(30003)": PORT_REALTIME,
        "RTDE(30004)": PORT_RTDE,
        "PSX状态A/state A(30011)": PORT_PSX_STATE_A,
        "PSX状态B/state B(30012)": PORT_PSX_STATE_B,
        "PSX实时/realtime(30013)": PORT_PSX_REALTIME,
        "PSX控制/control(30020)": PORT_PSX_CONTROL,
        "工具法兰485转发/tool-flange 485(54321)": PORT_TOOL_COMM,
        "Web(80)": PORT_HTTP,
    }
    out = {}
    for name, port in tests.items():
        if port == PORT_TOOL_COMM and not probe_tool_port:
            out[name] = (port, None)      # None = 未探测 / not probed
            continue
        out[name] = (port, probe_tcp(host, port, timeout))
    return out


def check_program_state(host, timeout=2.0, query=b"ping\n"):
    """查询控制器里的程序状态（**仅供参考，不可作为脚本通道的判据**）。
    Query the controller's program state. FOR REFERENCE ONLY -- it is NOT a valid
    criterion for whether the script channel works.

    PolyScope X 的 30020 端口逐行收文本、逐行回结果。实测：
    Port 30020 reads text line by line and replies line by line. Measured:
      * 回 `discard: Program is in an invalid state: <行>` —— 曾经以为这意味着
        「脚本通道被堵死」，**已被实验推翻**：该回显存在时脚本照样能执行
        （见模块文档的更正说明）。所以它**不能**用来判断能否下发脚本。
        The `discard: Program is in an invalid state` reply does NOT mean the
        script channel is blocked: scripts ran fine while it was being returned.
        It cannot be used to judge script sending.
      * 想知道脚本到底有没有执行，请让脚本产生可观测副作用（回连本机 / 心跳），
        参考 `archive/scripts/ur_bringup.py`。
        To find out whether a script ran, make it produce an observable side
        effect (call back, heartbeats) -- see archive/scripts/ur_bringup.py.

    这是本模块里**唯一会往机器人发字节**的查询函数，发的只是 `ping`（实测
    被控制器直接 discard，不会触发任何动作）。传 query=None 可完全不发。
    This is the ONLY query function here that sends bytes to the robot, and it only
    sends `ping`, which the controller discards without acting. Pass query=None to
    send nothing at all.

    返回 (是否正常, 原文/原因)。/ Returns (ok, text_or_reason).
    """
    try:
        s = socket.create_connection((host, PORT_PSX_CONTROL), timeout=timeout)
    except OSError as e:
        return None, f"30020 连不上 / cannot connect to 30020：{e}"
    try:
        s.settimeout(timeout)
        if query:
            s.sendall(query)
        buf = bytearray()
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                d = s.recv(1024)
            except socket.timeout:
                break
            if not d:
                break
            buf += d
    finally:
        s.close()
    text = buf.decode("latin-1", "ignore").strip()
    if "invalid state" in text.lower():
        return False, text
    return True, text or "(无回显 / no echo)"


def read_joint_state(host, timeout=3.0, seconds=2.0):
    """从 30003 实时流读一帧机器人状态（**纯只读**，不发任何字节）。
    Read one robot state frame from the 30003 stream. READ-ONLY: it sends nothing.

    返回 dict / returns a dict：joints_deg / joints_rad / joint_speeds / tcp_pose /
    joint_temps / is_static / payload_len。失败抛 OSError/ValueError。

    `is_static` 由 qd_actual（关节角速度）是否全 0 判定 —— 这是判断
    「机械臂到底有没有在动」最可靠的依据。
    `is_static` comes from qd_actual being all zeros -- the most reliable way to
    tell whether the arm is moving.

    ★ 实用习惯 / useful habit：每次操作前后各读一次 joints_deg 并比对，Δmax 为
    0 就是「机械臂全程没动」的实证（真机 32 步读写测试就是用这个方法自证的）。
    Read joints_deg before and after an operation: a zero delta proves the arm never
    moved (this is how the 32-step on-hardware test was validated).
    """
    import struct
    s = socket.create_connection((host, PORT_REALTIME), timeout=timeout)
    buf = bytearray()
    payload = None
    t0 = time.time()
    try:
        s.settimeout(1.0)
        while time.time() - t0 < seconds:
            try:
                d = s.recv(16384)
            except socket.timeout:
                continue
            if not d:
                break
            buf += d
            idx = buf.find(RT_PKT_HEADER)
            if idx >= 0 and len(buf) - idx >= len(RT_PKT_HEADER) + RT_PKT_PAYLOAD:
                start = idx + len(RT_PKT_HEADER)
                payload = bytes(buf[start:start + RT_PKT_PAYLOAD])
                break
    finally:
        s.close()
    if payload is None:
        raise ValueError(
            "30003 未对齐到完整报文 / no complete packet aligned "
            "（长度头 / length header 0x000004C4 未出现）")

    vals = struct.unpack(">%dd" % RT_PKT_DOUBLES, payload)
    q = list(vals[1:7])
    qd = list(vals[7:13])
    return {
        "joints_rad": q,
        "joints_deg": [v * 57.29577951308232 for v in q],
        "joint_speeds": qd,
        "tcp_pose": list(vals[67:73]),
        "joint_temps": list(vals[86:92]),
        "is_static": all(abs(v) < 1e-9 for v in qd),
        "payload_len": len(payload),
    }


def diagnose(host, ur_port=P.DEFAULT_UR_TOOL_PORT, check_state=True,
             probe_tool_port=True):
    """给出一段人话诊断：UR 链路是否具备控制快换的条件。
    Human-readable diagnosis: does this UR link have what it takes to drive a
    QuickLink?

    ⚠ 注意 check_ports 会探测 54321，从而触发转发器约 0.6 秒的瞬时静默态；
    想紧接着 connect 就别在这里探测工具口（probe_tool_port=False）。
    ⚠ Note that check_ports probes 54321, which triggers the ~0.6 s silent window
    on the forwarder. If you intend to connect right after, skip that probe with
    probe_tool_port=False.
    """
    lines = [f"UR 机器人 / robot {host} 链路体检 / link check："]
    ports = check_ports(host, probe_tool_port=probe_tool_port)
    for name, (port, ok) in ports.items():
        tag = "-- " if ok is None else ("OK " if ok else "-- ")
        lines.append(f"  [{tag}] {name}")
    tool_ok = ports.get("工具法兰485转发/tool-flange 485(54321)", (0, None))[1]
    if tool_ok is None:
        lines.append("  ⇒ 54321 本次未探测（避免触发转发器瞬时静默态）/ "
                     "54321 not probed this time (avoids the silent window)")
    elif not tool_ok:
        lines.append("  ⇒ 54321 不通：机器人上没装 Tool Comm Forwarder URCapX，"
                     "或装了但没在 Application 界面按 Start。\n"
                     "    54321 unreachable: the URCapX is missing, or installed "
                     "but not Started from the Application screen.")
    else:
        lines.append("  ⇒ 54321 已监听：转发器在工作。若仍无 Modbus 应答，"
                     "接着查「TCI 是否已开 + 程序是否在运行 + 法兰接线/供电」。\n"
                     "    54321 is listening. If Modbus still gets no reply, check "
                     "TCI enabled / program running / flange wiring & supply.")
    if not ports.get("URScript次/secondary(30002)", (0, False))[1] \
            and not ports.get("URScript主/primary(30001)", (0, False))[1]:
        lines.append("  ⇒ URScript 端口都不通：无法远程发脚本，请在示教器上手动配置。\n"
                     "    No URScript port reachable: configure the TCI manually "
                     "on the pendant.")

    # 程序状态（PolyScope X 专有端口）—— **仅供参考，不是脚本通道的判据**
    # Program state (PSX-only port) -- reference only, NOT a script-channel criterion
    if ports.get("PSX控制/control(30020)", (0, False))[1]:
        ok, text = check_program_state(host)
        if ok is False:
            lines.append(f"  30020 回显 / echo：{text}")
            lines.append("     （⚠ 该回显**不代表**脚本发不出去，实测脚本照样能执行；"
                         "想确认脚本是否执行，请看有没有可观测副作用）\n"
                         "     (⚠ this echo does NOT mean scripts cannot be sent; "
                         "look for an observable side effect instead)")
        elif ok:
            lines.append(f"  ⇒ 30020 回显 / echo：{text}")

    # 机器人实时状态（纯只读）/ real-time robot state (read-only)
    if check_state and ports.get("实时状态/realtime(30003)", (0, False))[1]:
        try:
            st = read_joint_state(host)
            lines.append("  ⇒ 机器人当前状态（30003 只读）/ current state (read-only)：")
            lines.append("       关节角/joints (deg) = " + ", ".join(
                f"{v:8.3f}" for v in st["joints_deg"]))
            lines.append("       关节温度/temps (℃)= " + ", ".join(
                f"{v:6.1f}" for v in st["joint_temps"]))
            lines.append("       " + ("静止 / static（qd 全 0 / all zeros）✓"
                                     if st["is_static"]
                                     else "⚠ 正在运动 / MOVING!"))
        except (OSError, ValueError) as e:
            lines.append(f"  ⇒ 30003 状态读取失败 / state read failed：{e}")
    return "\n".join(lines)
