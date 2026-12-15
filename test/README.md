# cherry5 Pi-Car 代码索引

## 启动

```bash
sudo sh web/final.sh                 # 电机后台 + 网页 + 红外遥控
sudo sh web/final.sh --with-camera   # 再加开机推流（也可在 /manual/ 页面里开关）
```

端口：`2001` 电机（仅回环）· `8200` 网页与 WebSocket · `8080` MJPEG 视频（页面内开关）

## 目录

| 目录 | 内容 |
|---|---|
| `web/` | 网页集成：`drive_web.py`（后台）、`index.html`（手动页）、`home.html`（首页）、`gimbal.py`（云台）、`start.sh` / `final.sh`（启动脚本）、`.venv`（运行环境）；另含旧的 `web.py` + `car_server*` + `wifi_task24` 网络方案 |
| `motor/` | 车轮执行机构：`task26_motor.c`（现用，唯一写轮子引脚者）+ `drive` / `motor_test` / `motor_channels` / `motor_gpio_check` 底层测试 |
| `trace/` | 循迹三代：`xj.c` → `wxj.c` → `xj1.c`（现用） |
| `avoid/` | 避障：`bz.c`（红外，现用）、`csbbz.c`（超声，现用）、`csbbz_music.c`、`csbcj.c`（测距） |
| `remote/` | 红外遥控：`ir_car.c`（现用）、`ir_car1.c`、`ircontrol.c`（读键名）；另含 LIRC 键表与安装脚本 |
| `servo/` | 舵机/PCA9685 测试：`servo_test.c` |
| `sound/` | 蜂鸣器四代：`fmq1`/`fmq2` → `fmq` → `alarm_music`（现用） |
| `basic/` | 入门：`hello` / `led` / `button` |
| `common/` | 共享驱动：`pca9685.c` / `pca9685.h` |
| `tmp/` | 编译不过的遗留码：`csb.c`、`wifi.c` |

## 当前运行链路

```
浏览器 ──WS──▶ web/drive_web.py ──TCP 2001──▶ motor/task26_motor ──▶ 车轮引脚
                    │ ONZ/ONY 让位
                    ├──▶ trace/xj1 | avoid/bz | avoid/csbbz（自动模式）
                    ├──▶ remote/ir_car（页面空闲时由它接管车轮）
                    └──▶ sound/alarm_music（蜂鸣器子进程）
                    浏览器 ──HTTP──▶ mjpg-streamer :8080（独立）
```

## 引脚速查（wiringPi 编号）

| 用途 | 引脚 |
|---|---|
| 电机 | `PWMA=1  AIN2=2  AIN1=3  PWMB=4  BIN2=5  BIN1=6` |
| 蜂鸣器 | `0`（BCM17，物理针脚 11） |
| 循迹三探头 | 左/中/右 = `23 / 24 / 25` |
| 双侧红外避障 | 左/右 = `26 / 27` |
| 超声波 | `Trig=28  Echo=29` |
| PCA9685（I2C 0x40，50 Hz） | `CH12` 超声舵机 · `CH13` 云台水平 · `CH14` 云台俯仰 |
| 红外接收器 | BCM4；LIRC 遥控器名 `cherry5_car`，键表 `remote/cherry5-car.lircd.conf` |

## 测试结果（2026-12-11 实机）

| 程序 | 结果 | 说明 |
|---|---|---|
| `hello` / `led` / `button` | ✅ | 打印、红绿交替、按钮有反应 |
| `fmq1` / `fmq` | ✅ | 蜂鸣器可播音乐与报警 |
| `fmq2` | ⚠️ | 运行无输出（只适合看源码） |
| `drive` / `motor_test` / `motor_channels` | ✅ | 轮子转、方向正确 |
| `motor_gpio_check` | ✅ | 打印引脚与 PWM 实测值 |
| `xj` / `wxj` / `xj1` | ✅ | 启动、找线、超时停车 |
| `bz` / `csbbz` | ✅ | 红外让位、超声 115–163 cm |
| `csbbz_music` | ✅ | 测距 29–36 cm + 音乐报警 |
| `csbcj` | ✅ | 测距打印 |
| `servo_test` | ✅ | 芯片在线、PRESCALE 0x79、CH13 全角度回读 OK |
| `ir_car` / `ir_car1` | ✅ | `KEY_UP` → FORWARD → STOP |
| `ircontrol` | ⚠️ | 可编译，需按键验证 |
| `wifi_task24` / `car_server` | ✅ | dry-run 协议与 `task26_motor` 同源 |
| `car_server1` | ✅ | 电机 + 云台（ONL/ONI/ONK/ONJ 打印 pan/tilt） |
| `web.py` | ✅ | 7000 端口，`/`、`/state`、`POST /cmd` 均 200 |
| `tmp/csb.c` | ❌ | 旧 `pca9685` API，编译不过 |
| `tmp/wifi.c` | ❌ | 缺 `t_left/t_right`、`client[i].fd` 类型错误，编译不过 |

## 改目录时要同步的路径

`web/drive_web.py`：
- `CODE = Path(__file__).resolve().parent.parent`（即 `code/`）
- `MODES` 三条 → `CODE/"trace"/"xj1"`、`CODE/"avoid"/"bz"`、`CODE/"avoid"/"csbbz"`
- `PLAYER` → `CODE/"sound"/"alarm_music"`

`web/final.sh`：`ir_source=$code/remote/ir_car.c`、电机 `$code/motor/task26_motor`
`web/start.sh`：电机 `$code/motor/task26_motor`

## 注意

- 服务以 `root` 运行（仓库在 `/root/Pi-Car`，`pi` 无法穿行 `/root`）。
- 重启后不会自启，需再执行 `web/final.sh`。
- 跑过超声波模式后 PCA9685 会被重置，云台需按「回中」。
