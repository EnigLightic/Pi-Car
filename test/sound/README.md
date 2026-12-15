# sound/ 蜂鸣器与音乐

四代演进，`alarm_music` 是当前使用版本（由网页后台以子进程调用）。

| 文件 | 说明 |
|---|---|
| `alarm_music.c` | **现用**。循环报警音乐；`--beep` 播放两声短警报；收到 `SIGUSR1` 可在音乐中插播滴滴；退出前负责静音与释放蜂鸣器 |
| `fmq.c` | 报警音乐前身，`BUZZER_PIN=0` |
| `fmq1.c` | 用 `softTone` 播放一段音乐 |
| `fmq2.c` | 只打印一段乐谱编码（无引脚操作） |

## 硬件

蜂鸣器接 wiringPi `0`（BCM17，物理针脚 11）。

## 编译与运行

```bash
gcc -O2 -o alarm_music alarm_music.c -lwiringPi
./alarm_music          # 循环报警音乐，Ctrl+C 停止
./alarm_music --beep   # 两声短警报，播完自行退出
```

## 与网页集成

`web/drive_web.py` 的 `PLAYER = CODE / "sound" / "alarm_music"`，以子进程方式启动：

- 「播放警报音乐」→ `alarm on` → 后台拉起播放器并等它输出 `ready`
- 「滴滴警报」→ `beep` → 一次性 `--beep`，或对正在播放的音乐发 `SIGUSR1`
- 会话结束 / 暂停 / 断连 → 后台 `terminate()` 播放器，保证蜂鸣器不一直响

实测：`fmq`、`fmq1` 均能发声；`fmq2` 运行无输出（只适合读源码）。
