# motor/ 车轮执行机构

`task26_motor` 是**全系统唯一写车轮引脚**的进程，其余程序（循迹/避障/网页/红外）
都通过它或让位给它来驱动车轮。

| 文件 | 说明 |
|---|---|
| `task26_motor.c` | **现用**。TCP 服务，仅绑定回环；固定动作表；500 ms 指令看门狗；支持 `--dry-run` 无 GPIO 测试 |
| `drive.c` | 最早的前进/后退演示 |
| `motor_test.c` / `motor_channels.c` | 菜单式单轮测试（A/B 分别前后） |
| `motor_gpio_check.c` | 打印方向脚与 PWM 实测值，排查接线用 |

## 协议（ASCII，3 字节 `ON` + 字母）

| 字母 | 动作 | 字母 | 动作 |
|---|---|---|---|
| `A` | 前进 | `M` / `N` | 左前 / 右前 |
| `B` | 后退 | `O` / `P` | 左后 / 右后 |
| `C` | 左转 | `Q` | 掉头 |
| `D` | 右转 | `S` / `T` | 原地左 / 原地右 |
| `E` 及 `F`…`L` | 停车 |  |  |

**扩展命令**（供网页后台让位用）：

| 命令 | 含义 |
|---|---|
| `ONZ` | 占位：停车、`softPwmStop` 掉自己的 PWM 线程、忽略后续动作指令 |
| `ONY` | 交还：重建 PWM、写停车 |

`--legacy-binary` 可切回旧的三字节二进制帧（第 3 字节类型、第 4 字节动作）。

## 编译与运行

```bash
gcc -O2 -o task26_motor task26_motor.c -lwiringPi
./task26_motor --local-only 2001     # 正式（仅回环）
./task26_motor --dry-run 12000       # 调试：不碰 GPIO，只打印状态变化
```

## 为什么必须单写者

wiringPi 的 `softPwm` 是**每进程一个线程**轮询写引脚。两个进程同时写同一组引脚时，
两个 10 ms 周期互相覆盖，有效占空比会随相位漂移被压低——所以自动模式必须先 `ONZ`
让守护进程停掉自己的 PWM 线程。

## 网页集成

`web/drive_web.py` 通过 `127.0.0.1:2001` 连接本服务；模式运行期间由 `ONZ` 让位，
模式结束后 `ONY` 交还。`web/final.sh` 以 `--local-only 2001` 启动它。

实测：`--dry-run` 下 `ONA` → `forward`、500 ms 无指令 → `stop (timeout)`；
`ONZ` 后 `ONA` 被忽略，`ONY` 后恢复，PWM 线程重建无报错。
