# avoid/ 避障

红外与超声波两套避障，外加一个纯测距工具。`bz` 和 `csbbz` 是当前使用版本。

| 文件 | 传感器 | 说明 |
|---|---|---|
| `bz.c` | 双侧红外 `LEFT=26 RIGHT=27` | **现用**。有障碍=LOW。`ARC_INVERT=1` 为实车校准值：单侧弧形让位（快轮 55 / 慢轮 22，200 ms），双侧后退 500 ms + 转向 450 ms，连续卡住时动作放大 |
| `csbbz.c` | 超声 `Trig=28 Echo=29` | **现用**。阈值 40 cm，回波超时 30 ms；CH12 舵机按 90° / 175° / 5° 扫测后决定转向 |
| `csbbz_music.c` | 超声 | 默认**只测距 + 报警**（`Mode: distance and music alarm only`），加 `--drive` 才驱动车轮 |
| `csbcj.c` | 超声 | 纯测距，只打印 `distance = x cm` |

## 编译

```bash
gcc -O2 -o bz    bz.c    -lwiringPi
gcc -O2 -I../common -o csbbz csbbz.c ../common/pca9685.c -lwiringPi   # 需要 pca9685
gcc -O2 -o csbcj csbcj.c -lwiringPi
```

## 运行

```bash
./bz            # 正式避障
./bz probe      # 只读 26/27 原始电平，查左右探头是否接反
./csbbz                       # 正式避障（会动 CH12 舵机）
./csbbz --servo-test 12       # 只测舵机，不动车轮
./csbbz --servo-position 13 90   # 把 CH13 摆到 90°（云台水平）
./csbcj         # 只打印距离
```

## 注意

1. **`csbbz` 会重置 PCA9685**（`pca9685Setup` 与云台共用 0x40），跑完云台需回中，否则网页 `/state` 返回 503。
2. **`csbbz_music.c` 里硬编码了 `/home/pi/code/fmq`** 去启动报警音乐。目录重构后该路径指向**旧部署目录**，一旦删掉旧目录，它的报警就会失效——需要改成 `../sound/fmq` 或直接复用 `alarm_music`。
3. `csbbz_music` 的 `--drive` 才是避障，不加参数只测距报警。

实测：`bz` 两侧无遮挡时输出 `GO`；`csbbz` 实测 115–163 cm；`csbbz_music` 实测 29–36 cm 且报警音乐响起；`csbcj` 正常。
