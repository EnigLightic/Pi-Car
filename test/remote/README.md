# remote/ 红外遥控

通过 LIRC 接收红外遥控信号。`ir_car` 是当前使用版本。

| 文件 | 说明 |
|---|---|
| `ir_car.c` | **现用**。遥控器名 `cherry5_car`；`KEY_STOP` 停车，`KEY_UP/DOWN/LEFT/RIGHT` 短按后 250 ms 自动停，`KEY_2/4/6/8` 为持续动作；只在动作**切换**时写引脚 |
| `ir_car1.c` | 变体：方向键单击即持续、忽略重复码，再按同方向才停 |
| `ircontrol.c` | 只打印收到的键名（`KEY_CHANNEL`/`KEY_PLAYPAUSE` 等），调试用 |
| `cherry5-car.lircd.conf` | 遥控器键表 |
| `setup_ir_car.sh` | LIRC 安装脚本 |

## 编译与运行

```bash
gcc -O2 -o ir_car  ir_car.c  -lwiringPi -llirc_client
gcc -O2 -o ir_car1 ir_car1.c -lwiringPi -llirc_client
./ir_car            # 只显示动作名，不驱动
./ir_car --drive    # 真正驱动车轮
```

## 前置条件

`lircd` 必须在跑，套接字 `/run/lirc/lircd` 必须存在；键表放在
`/etc/lirc/lircd.conf.d/cherry5-car.lircd.conf`，改完 `systemctl restart lircd`。

## 与网页集成

`web/final.sh` 通过 `--ir-program $code/remote/ir_car` 把它交给网页后台托管：

- 网页空闲（没人连 / 只开着首页）→ 红外遥控**独立工作**，可不开浏览器直接开车；
- 网页一开始驱动车轮（方向键或启动自动模式）→ 后台发 `SIGTERM`，`ir_car` 自行停车退出；
- 停车 / 断连 / 关页 → 会话结束时后台自动重新拉起它。

实测：`ir_car1 --drive` 收到 `KEY_UP` → `执行动作: FORWARD`，停止键 → `STOP`。
`ircontrol` 已编译通过，需按键才能验证。
