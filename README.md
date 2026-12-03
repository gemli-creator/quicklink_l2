# quicklink_l2 —— QuickLink L2 电动快换控制库

朝闻道 QuickLink L2 电动快换 + 末端工具（AG-95 夹爪 / DGM 吸盘）的纯 Modbus RTU
（RS-485）控制库。快换与末端工具在**同一条 485 总线**上，各有独立站号。

> 这是**老快换**的库。新快换（KH-V2 / CRG）见 [CRG](https://github.com/gemli-creator/CRG)。

## 安装

clone 下来就能用，不需要 `pip install`：

```bash
git clone https://github.com/gemli-creator/quicklink_l2.git
cd quicklink_l2
python test_quicklink.py        # 改好里面的 IP，连真机跑
```

仓库结构：

```
quicklink_l2/                ← 仓库根（clone 下来的目录）
├── README.md
├── test_quicklink.py        # 精简示例：改 IP 直接跑
└── quicklink_l2/            # 包本体，整个目录拷进你的工程就能用
    ├── __init__.py          # 门面 + 完整使用文档
    ├── rig.py
    ├── driver.py
    ├── tool.py
    ├── bus.py
    ├── protocol.py
    ├── transport.py
    ├── ur.py
    └── safety.py
```

在自己的工程里用：

```
你的工程/
├── quicklink_l2/    ← 从仓库里拷出来
└── your_app.py
```

只有走 USB-485 直连时需要 `pip install pyserial`；走机器人工具法兰 485 则零依赖。

## 快速上手

```python
from quicklink_l2 import Rig

rig = Rig(ur="192.168.56.101")   # 自动连工具法兰 485 + 认站号 + 找夹爪
rig.ready()                      # 锁定 + 工具侧 24V + 夹爪初始化（三步幂等）

rig.gripper.open()               # 张开
rig.gripper.grab(force=60)       # 夹紧（抓到物体返回 True）
rig.gripper.move_to(500)         # 开到一半，返回实际停住的位置
rig.gripper.status()             # 是否初始化 / 状态 / 实际位置
rig.gripper.release()            # 松开

rig.unlock()                     # 解锁（工具会脱开，先托住！）
rig.close()
```

USB 转 485 接电脑（调试用）：

```python
rig = Rig()                                        # 自动找串口 + 自动认站号
rig = Rig(port="COM4", quickchange_slave=2, tool_slave=1)
```

更细的控制：

```python
ql = QuickLink.find_ur("192.168.56.101")   # 或 QuickLink.find() 走 USB
ql.lock(); ql.status(); ql.power_on(); ql.unlock()
g = AG95(ql, slave=1)                      # 夹爪对象
g.initialize(); g.set_force(60); g.set_position(500)
```

UR 侧配置（开工具通信 / 链路体检）：

```python
from quicklink_l2 import ur_utils
print(ur_utils.diagnose("192.168.56.101"))
ur_utils.enable_tool_communication("192.168.56.101")   # 发 URScript 开 TCI
```

## 最重要的一条

工具能在总线上被访问，必须**同时**满足「快换已锁定」+「工具侧 24V 已上电」。
缺一条，工具在总线上就是不存在的：发什么都超时，**不是它坏了**。

## 结构

```
quicklink_l2/            # 包本体
├── __init__.py          # 门面 + 完整使用文档（Rig / QuickLink / AG95 / ur_utils）
├── rig.py               # 高层 API：ready / lock / unlock / 夹爪
├── driver.py            # 设备驱动层
├── tool.py              # AG-95 夹爪 / DGM 吸盘
├── bus.py               # Modbus 事务层（定帧、重同步、重试）
├── protocol.py          # 寄存器、CRC16、帧构造与解析
├── transport.py         # 串口 / TCP 链路
├── ur.py                # UR 工具法兰 485 + URScript
└── safety.py            # 互锁与安全检查
test_quicklink.py        # 精简示例
```
