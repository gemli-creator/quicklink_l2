# # coding=utf-8
# """最小可用示例：连上 → ready() → 夹爪开合 / 定开度 → unlock()。
# Minimal working reference: connect -> ready() -> gripper open/close/position ->
# unlock().


#  rig.ready() and rig.unlock(). For the quickchange



# 替换 IP 后直接跑 / replace the IP and run:
#     python test.py
# """
# from quicklink_l2 import Rig
# import time
# # 走 UR 机械臂工具法兰 485（推荐，不用往末端拉线）；
# # 走 USB-485 改成 Rig(port="COM4")，其余代码完全一样。
# # UR tool-flange 485 (recommended). For USB-485 use Rig(port="COM4") -- the rest
# # of the code is identical.
# RIG_ARGS = {"ur": "192.168.56.101"}


# def main():
#     # ── 1) 连上：自动认快换站号 + 自动找夹爪 ──────────────────────────
#     # 1) Connect: auto-detect the changer's slave and find the gripper
#     rig = Rig(**RIG_ARGS)
#     # print("链路 / link:", rig.link)
#     # print("对象 / object:", rig)

#     # ── 2) 就绪：锁定 + 工具侧上电 + 夹爪初始化（三步幂等，重复调没事）──
#     # 2) Ready: lock + tool-side power + gripper init (all idempotent)
#     #
#     # 这三步必须一起做对，否则夹爪在总线上"不存在"，发什么都是超时：
#     #   · 锁定   —— 物理连接到位，工具才通得上电
#     #   · 上电   —— 工具侧 24V，没电就不通信
#     #   · 初始化 —— 夹爪每次重新上电都回到"未初始化"，不标定零点就发位置
#     #               指令会被异常 0x04 拒绝
#     # All three must be right, otherwise the gripper simply is not on the bus and
#     # every request times out. The gripper also resets to "uninitialised" on
#     # every power cycle, and then rejects position commands with exception 0x04.
#     # rig.ready()

#     if not rig.ready():
#         print("✗ 未就绪：工具侧板装好了吗？（无工具时硬件互锁不允许完全锁定）")
#         print("✗ not ready: is the tool fitted? Without a tool the interlock")
#         print("  prevents full locking.")
#         rig.close()
#         return
#     print("✓ 已就绪 / ready",)

#     # # # ── 3) 反馈检测：夹爪现在是什么状态 ──────────────────────────────
#     # # # 3) Feedback: what state is the gripper in right now
#     # g = rig.gripper
#     # print(g)
#     # # if g is None:
#     # #     print("✗ 没挂载夹爪（锁定+上电后仍没扫到）/ no gripper mounted")
#     # #     print("  提示：可用 tool_slave= 显式指定站号，例如")
#     # #     print("  Rig(ur=..., tool_slave=1)")
#     # #     rig.close()
#     # #     return
#     # # print("夹爪状态 / gripper status:", g.status())

#     # # ── 4) 日常动作：开 / 关 / 定开度 ────────────────────────────────
#     # # 4) actions: open / close / move to an opening
#     # g.open()                                     # 张开到 1000‰ / open fully
#     # # print("张开后实际开度 / after open  :", g.get_position(), "‰")
#     # print(g.open)
#     # time.sleep(3)
#     # g.grab(force=60)                             # 夹紧，力 60%
#     # # print("夹紧后实际开度 / after grab  :", g.get_position(), "‰",
#     # #       "| 状态 / state:", g.get_state_text())
#     # print(g.grab(force=60))
#     # # time.sleep(3)
#     # if g.release()  :   
#     #  print("RRRRRRRRRRRRRRRRRRR")
    
#     #                                  # 松开 / release
#     # # print("松开后实际开度 / after release:", g.get_position(), "‰")
#     # # time.sleep(3)


#     # # g.close() 


#     # # # 开到任意开度，并**读回实际停住的位置**（不是只发指令就完事）
#     # # # Move to any opening and read the ACTUAL position back.
#     # # actual = g.move_to(500)
#     # # print("目标 500‰ → 实际 / actual:", actual, "‰")

#     # # ── 5) 收尾 ─────────────────────────────────────────────────────
#     # # 5) Wrap up
#     rig.unlock()
#     time.sleep(3)
#     rig.close()

#     # 要卸工具时才解锁（会让工具从法兰脱开，必须先托住或放到支架上）：
#     # Unlock only when you want to remove the tool (it detaches -- support it!):
#     #
#     #     rig.ready()     # 装上新工具后：锁定 + 上电 + 夹爪初始化，一次搞定
#     #     rig.unlock()    # 卸下工具前：解锁（会自动给工具侧断电）


# if __name__ == "__main__":
#     main()


from quicklink_l2 import Rig
import time

# 走 UR 机械臂工具法兰 485（推荐，不用往末端拉线）。
# 走 USB-485 改成 {"port": "COM4"}，其余代码完全一样。
# ★ 注意这里**没有任何工具参数** —— 装夹爪还是装吸盘都由 ready() 自己认。
# UR tool-flange 485 (recommended). For USB-485 use {"port": "COM4"}.
# ★ Note there is NO tool parameter: ready() works out what is fitted.
RIG_ARGS = {"ur": "192.168.56.101"}


def main():
    # ── 1) 连上：自动认快换站号 + 自动认工具（只读探测，不会让工具有动作）──
    # 1) Connect: auto-detect the changer's slave and identify the tool
    #    (read-only probing -- it can never actuate anything)
    rig = Rig(**RIG_ARGS)
    # print("链路 / link:", rig.link)
    # print("对象 / object:", rig)

    # ── 2) 就绪：锁定 + 上电 + 认工具 + 等它真应答（四步幂等，重复调没事）──
    # 2) Ready: lock + power + identify the tool + wait until it really answers
    #    (all four steps are idempotent)
    #
    # 缺了前面几步，工具在总线上就"不存在"，发什么都是超时：
    #   · 锁定   —— 物理连接到位，工具才通得上电
    #   · 上电   —— 工具侧 24V，没电就不通信
    #   · 认工具 —— 只读探测认出装的是夹爪还是吸盘
    #   · 等就绪 —— 工具侧刚上电时模块要启动，探到应答才返回
    #   · 初始化 —— 夹爪每次重新上电都回到"未初始化"，不标定零点就发位置
    #               指令会被异常 0x04 拒绝（ready() 已自动做）
    # if not rig.ready():
    #     print("✗ 未就绪：认不到工具 —— 检查工具装好没 / 锁紧没 / 站号对不对")
    #     print("✗ not ready: no tool identified -- check it is fitted, locked,")
    #     print("  and that its slave address matches")
    #     rig.close()
    #     return
    # print("✓ 已就绪 / ready —— 当前工具 / current tool:", rig.tool)
 
    # # ── 3) 装的是哪个就演示哪个（这就是「换工具不用改代码」）──────────────
    # # 3) Demo whatever is actually fitted -- swapping tools needs no code change
    # if rig.has_gripper:
    #     g = rig.gripper
    #     print("夹爪状态 / gripper status:", g.status())

    #     g.open()                                    # 张开到 1000‰
    #     time.sleep(3)
    #     print("张开后实际开度 / after open:", g.get_position(), "‰")

    #     g.grab(force=60)                            # 夹紧，力 60%
    #     time.sleep(3)
    #     print("夹紧后实际开度 / after grab:", g.get_position(), "‰",
    #           "| 状态 / state:", g.get_state_text())

    #     time.sleep(3)
    #     g.release()                                 # 松开
    #     print("松开后实际开度 / after release:", g.get_position(), "‰")

    # elif rig.has_suction:
    #     s = rig.suction
    #     # # ⚠ 这个吸盘模块的 FC01 读回是**假的**（恒为 0），不能拿它判断动作生效。
    #     # # ⚠ On this suction module the FC01 read-back is dummy (always 0).
    #     # print("输出回读（恒为 0，仅供参考）/ outputs (dummy):", s.get_outputs())

    #     s.vacuum_on()                               # 吸真空
    #     print("吸真空 7 秒… / vacuum on for 7 s")
    #     time.sleep(7)

    #     s.release()                                 # 停真空 → 吹 1 s → 自动关阀
    #     print("已破真空（阀已自动关闭，不会常通）/ released, blow-off auto-closed")

    # else:
    #     print("✗ 总线上没有可用的末端工具 / no end-effector online")
  







    # # # ── 4) 收尾 ───────────────────────────────────────────────────────────
    # # # 4) Wrap up

    if rig.unlock():
        print("unlock ok")
    time.sleep(3)
    rig.close()

    # 要卸工具时才解锁（会让工具从法兰脱开，必须先托住或放到支架上）：
    # Unlock only when you want to remove the tool (it detaches -- support it!):
    #
    #     rig.ready()     # 装上新工具后：锁定 + 上电 + 认工具，一次搞定
    #     rig.unlock()    # 卸下工具前：解锁（会自动给工具侧断电）


if __name__ == "__main__":
    main()

