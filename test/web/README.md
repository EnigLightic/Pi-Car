# web/ 网页集成

整个系统的入口：HTTP + WebSocket 后台、两个页面、启动脚本，以及更早的网络方案。

## 当前在用的文件

| 文件 | 说明 |
|---|---|
| `drive_web.py` | 后台。路由 `/`（首页）、`/manual/`（手动页）、`/state`（云台回读）、`WS /control`；单控制者；模式监管；摄像头托管；红外让位 |
| `index.html` | 手动遥控页（车轮、云台、嘲讽、警报、滴滴、画面 + 摄像头服务卡片） |
| `home.html` | 首页（手动页入口 + 循迹/红外避障/超声波避障三张模式卡片 + 停车） |
| `gimbal.py` | PCA9685 云台：CH13 水平、CH14 俯仰，读写回校 |
| `requirements.txt` | `websockets==15.0.1`、`smbus2==0.5.0` |
| `final.sh` | **推荐入口**：电机 + 网页 + 红外遥控（可选摄像头） |
| `start.sh` | 旧入口：只起电机 + 网页（不启用红外遥控） |
| `.venv/` | 运行环境（未入库，需 `python3 -m venv` 重建） |

## 启动

```bash
sudo sh web/final.sh                 # 电机 + 网页 + 红外
sudo sh web/final.sh --with-camera   # 再加开机推流
```

端口：`2001` 电机（仅回环）· `8200` 网页与 WS · `8080` MJPEG（页面内开关）

## WebSocket 协议

| 方向 | 内容 |
|---|---|
| 客户端 → 服务端 | `ONA`…`ONT`（车轮）、`mode xj1\|bz\|csbbz`、`mode stop`、`camera on\|off\|status`、`alarm on\|off`、`beep`、`gimbal status\|left\|right\|up\|down\|center\|taunt` |
| 服务端 → 客户端 | `ready`、`ack <cmd>`、`pause <n>` / `release <n>`、`mode state <id> <state>`、`mode log <id> <text>`、`camera <state>`、`alarm on\|off`、`beep done`、`gimbal <角度>` |

心跳：页面约 100 ms 续发；450 ms 无控制消息触发暂停互锁，1.5 s 无消息断开。

## 更早的网络方案（历史，不在运行链路）

| 文件 | 说明 |
|---|---|
| `web.py` | 旧网页（默认 7000），把指令 POST 到 `/cmd` 转发给 8888 的电机服务 |
| `car_server1.c` | 配套的电机 + 云台 TCP 服务（8888），协议 `ONA..ONE` + `ONL/ONI/ONK/ONJ` |
| `car_server.c` | 上一版，`--dry-run` / `--gimbal-only` |
| `wifi_task24.c` | 电机后台的前身，ASCII 协议 + `--dry-run` + 看门狗 |
| `wifi_check.py` | `wifi.c` 的测试客户端 |

## 改目录时要同步的路径

```python
# drive_web.py
CODE   = Path(__file__).resolve().parent.parent   # = code/
MODES  = {... str(CODE / "trace" / "xj1"), str(CODE / "avoid" / "bz"), str(CODE / "avoid" / "csbbz")}
PLAYER = CODE / "sound" / "alarm_music"
```
```sh
# final.sh：ir_source=$code/remote/ir_car.c、电机 $code/motor/task26_motor
# start.sh：电机 $code/motor/task26_motor
```

## 注意

- 服务以 **root** 运行（仓库在 `/root/Pi-Car`，`pi` 无法穿行 `/root`）。
- 重启不自启，需再执行 `final.sh`。
- 跑过超声波模式后 PCA9685 会被重置，云台需按「回中」。
