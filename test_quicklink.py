from quicklink_l2 import Rig

rig = Rig(ur="192.168.56.101")   # 快换站号、工具站号全自动认

rig.ready()                      # 就绪：锁定 + 工具侧 24V + 夹爪初始化（幂等）

# ── 快换 ──────────────────────────────────────
# rig.unlock()                 # 解锁（工具脱开，先托住！之后要用夹爪得再 ready）
# rig.lock()                   # 锁定

# ── 夹爪 ──────────────────────────────────────
# rig.gripper.open()           # 张开
# rig.gripper.close()          # 闭合
# rig.gripper.grab()           # 夹紧（夹到东西返回 True）
# rig.gripper.move_to(500)     # 开到一半（0~1000‰）
# rig.gripper.release()        # 松开

# ── 吸盘（装的是吸盘时用）────────────────────
# rig.suction.vacuum_on()      # 吸真空
# rig.suction.release()        # 破真空（吹 1s 后自动关阀）

print(rig)
rig.close()
