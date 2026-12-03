#!/usr/bin/env python
# coding=utf-8
"""运动指令安全闸 —— 默认禁止任何会让机械臂运动的 URScript。
Motion safety gate -- blocks by default every URScript that would move the robot.

背景（血的教训）/ Background (a hard-won lesson)
════════════════════════════════════════════════════════════════════════
调试 UR 通信时，只要往 30001/30002 发了带 `movel`/`movej` 的脚本，
机械臂**立刻就会动**，不受「本机只是发个字符串」这种心理预期控制。
而 PolyScope X 里一旦留下异常程序，恢复时还可能把残留运动指令放行。
2026-09-14 曾发生一次**无预兆的机械臂移动**，原因未确认 —— 从此维持「默认拦截」。
While debugging UR comms, sending a script containing movel/movej to port
30001/30002 makes the arm move IMMEDIATELY, regardless of the mental model
"this machine is only sending a string". On 2026-09-14 the arm moved once with no
warning and the cause was never confirmed, so "block by default" stays.

所以本库采取「默认拒绝」策略 / Hence the default-deny policy:
  * 任何包含运动函数的脚本，在 `ur_utils.send_script()` 里会被拦下，
    抛 `MotionBlocked`，**字节根本不会发出去**；
    Any script containing motion functions is stopped inside
    ur_utils.send_script() and raises MotionBlocked -- not a single byte leaves.
  * 只有显式开启才放行，四种方式（任一）/ Only an explicit unlock lets it pass:
      1) 代码里  safety.set_motion_allowed(True)
      2) 上下文  with safety.motion_allowed(): ...
      3) 环境变量 QUICKLINK_ALLOW_MOTION=1
      4) 单次调用加参数 allow_motion=True

被拦截的指令清单见 MOTION_CALLS。匹配规则是「关键字紧跟左括号」——
所以注释里写成 `movel(...)` 也会被拦（保守，宁误伤不漏放），
但纯文字出现的 `movel` 不会。
See MOTION_CALLS for the list. The rule matches "name immediately followed by an
opening parenthesis", so even `movel(...)` inside a comment is blocked
(conservative: better a false positive than a missed move).

注意 / Note：本闸只管**机械臂运动**。快换的 lock/unlock/power_on、工具开合
属于末端机构动作，不在拦截范围（但同样建议先确认人安全）。
This gate only covers ROBOT motion. QuickLink lock/unlock/power and tool
actuation are end-effector actions and are not blocked here -- but verify the
area is clear before running them anyway.
"""

import contextlib
import os
import re

__all__ = [
    "MotionBlocked", "MOTION_CALLS", "find_motion_calls", "assert_no_motion",
    "set_motion_allowed", "is_motion_allowed", "motion_allowed",
]

# URScript 里所有会引起机械臂运动的函数（正则里按函数调用匹配）
# Every URScript function that moves the robot (matched as a call)
MOTION_CALLS = (
    # 点到点 / 直线 / 圆弧 / 过程
    # point-to-point / linear / circular / process moves
    "movej", "movel", "movep", "movec",
    # 速度控制 / velocity control
    "speedj", "speedl", "speedf",
    # 伺服（每周期给定目标，属实时控制）/ servo control at cycle rate
    "servoj", "servol",
    # 力控 / force control
    "force_mode", "end_force_mode", "force_mode_set_damping",
    "force_mode_set_gain_scaling",
    # 拖动示教 / freedrive & teach mode
    "freedrive_mode", "end_freedrive_mode", "teach_mode", "end_teach_mode",
    # 旧式 / 直给关节角 / legacy direct joint commands
    "set_pos", "set_servo_angle", "set_joint_positions",
    # 回零 / 恢复 / home & recovery
    "move_home", "move_home_relative",
)

# 预编译：匹配 `movel(` 这种函数调用（词边界，避免命中注释外的标识符）
# Precompiled to match `movel(` (word boundary, so plain words do not match)
_PATTERN = re.compile(
    r"\b(" + "|".join(re.escape(k) for k in MOTION_CALLS) + r")\s*\(")

_ENV_FLAG = "QUICKLINK_ALLOW_MOTION"
_ALLOWED = [False]          # 全局开关（用列表实现可变闭包状态）
                            # global switch; a list gives mutable closure state


class MotionBlocked(RuntimeError):
    """脚本里含运动指令，且当前未开启运动许可 —— 已阻止发送。
    The script contains motion calls and motion is not permitted -- send blocked."""


def _env_allow():
    return os.environ.get(_ENV_FLAG, "").strip().lower() in ("1", "true", "yes", "on")


def is_motion_allowed():
    """当前是否允许下发运动指令。/ Whether motion commands are currently allowed."""
    return _ALLOWED[0] or _env_allow()


def set_motion_allowed(flag=True):
    """全局开关：True 才允许下发含运动指令的脚本。
    Global switch: only True lets scripts with motion calls through.

    ⚠ 打开后请确保机械臂周围没有人/无障碍物，并手放到急停上。
    ⚠ Before enabling, make sure the area is clear and your hand is on the e-stop.
    """
    _ALLOWED[0] = bool(flag)
    return _ALLOWED[0]


@contextlib.contextmanager
def motion_allowed():
    """临时放行运动指令（退出后恢复原状态）。
    Temporarily allow motion; restores the previous state on exit."""
    old = _ALLOWED[0]
    _ALLOWED[0] = True
    try:
        yield
    finally:
        _ALLOWED[0] = old


def find_motion_calls(script):
    """返回脚本里出现的运动函数名（去重、保序）。
    Motion function names found in the script, de-duplicated, order preserved."""
    if not script:
        return []
    seen, out = set(), []
    for m in _PATTERN.finditer(script):
        name = m.group(1)
        if name not in seen:
            seen.add(name)
            out.append(name)
    return out


def assert_no_motion(script, allow=None, where="URScript"):
    """检查脚本；含运动指令且未授权时抛 MotionBlocked。
    Check the script; raise MotionBlocked when it moves the robot unauthorised.

    allow=None → 看全局开关；allow=True → 本次放行；allow=False → 强制拦。
    allow=None follows the global switch, True allows this call, False forces a block.
    返回被发现的运动函数列表（放行时非空，便于调用方提示）。
    Returns the list of motion calls found (non-empty when allowed, so callers
    can warn).
    """
    hits = find_motion_calls(script)
    if not hits:
        return []
    allowed = is_motion_allowed() if allow is None else bool(allow)
    if allowed:
        return hits
    raise MotionBlocked(
        f"已阻止发送 / send blocked：{where} 里含有运动指令 / contains motion "
        f"calls {hits}，但当前未开启运动许可 / but motion is not permitted.\n"
        f"  这是本库的默认保护，避免代码一跑机械臂就动。\n"
        f"  This is the library's default protection against the arm moving the\n"
        f"  moment some code runs.\n"
        f"  确认人/物安全后再放行，四选一 / verify the area is clear, then pick one:\n"
        f"    · 单次放行 / per call : send_script(..., allow_motion=True)\n"
        f"    · 代码开启 / in code  : quicklink_l2.safety.set_motion_allowed(True)\n"
        f"    · 上下文 / context    : with quicklink_l2.safety.motion_allowed():\n"
        f"    · 环境变量 / env var  : {_ENV_FLAG}=1")
