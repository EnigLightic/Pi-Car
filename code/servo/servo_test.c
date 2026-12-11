/*
 * servo_test.c —— PCA9685 云台单路标定 / 测试工具（带自检）
 *
 * 用法:
 *   ./servo_test 1 90         把通道 1 转到 90 度
 *   ./servo_test 2 sweep      通道 2 在 0~180 之间来回扫一遍
 *   ./servo_test 1 90 10      转到 90 度后停 10 秒，方便看机械位置
 *
 * 编译（和 pca9685.c / pca9685.h 放同一目录）:
 *   gcc -o servo_test servo_test.c pca9685.c -lwiringPi -lm
 *
 * 权限: 需要访问 /dev/i2c-1，直接 sudo ./servo_test 1 90
 *
 * 如果 i2cdetect -y 1 看到的不是 0x40，改下面的 I2C_ADDR。
 */
#include "pca9685.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wiringPi.h>
#include <wiringPiI2C.h>
#define PIN_BASE 300
#define MAX_PWM  4096
#define HERTZ    50
#define I2C_ADDR 0x40
/* 和 car_server.c 里完全一样的换算，保证标出来的角度能直接用 */
static int calcTicks(float impulseMs, int hertz)
{
    float cycleMs = 1000.0f / hertz;
    return (int)(MAX_PWM * impulseMs / cycleMs + 0.5f);
}
/* 芯片到底答不答话 —— 这一步不做，后面全是猜 */
static int selfCheck(int fd)
{
    int mode1    = wiringPiI2CReadReg8(fd, 0x00) & 0xFF;
    int prescale = wiringPiI2CReadReg8(fd, 0xFE) & 0xFF;
    int ok = 1;
    printf("--- 自检 ---\n");
    printf("MODE1    = 0x%02X   期望 0xA1\n", mode1);
    printf("PRESCALE = 0x%02X   期望 0x79（50Hz）\n", prescale);
    if (mode1 == 0x00 || mode1 == 0xFF) {
        printf("[X] 芯片没有应答：I2C 没通，或者地址不是 0x40\n");
        ok = 0;
    }
    if (prescale != 0x79) {
        printf("[!] 预分频不对：芯片应答了，但频率没设进去\n");
        ok = 0;
    }
    if (ok)
        printf("[OK] 芯片在线\n");
    printf("------------\n");
    return ok;
}
static void setAngle(int fd, int ch, float deg)
{
    float y;
    int   tick, on = 0, off = 0;
    if (deg < 0.0f)   deg = 0.0f;
    if (deg > 180.0f) deg = 180.0f;
    y = deg / 90.0f + 0.5f;          /* 0 度 -> 0.5ms, 90 度 -> 1.5ms, 180 度 -> 2.5ms */
    tick = calcTicks(y, HERTZ);
    pwmWrite(PIN_BASE + ch, tick);
    printf("通道 %-2d -> %5.1f 度  (脉宽 %.3f ms, tick %4d)\n", ch, deg, y, tick);
    /* 把寄存器读回来，确认真的写进去了 */
    pca9685PWMRead(fd, ch, &on, &off);
    printf("            回读 on=0x%04X off=0x%04X  -> 实际 PWM=%d",
           on, off, off & 0x0FFF);
    if ((off & 0x0FFF) == tick)
        printf("  [OK]\n");
    else
        printf("  [X] 写进去又丢了，I2C 有问题\n");
    fflush(stdout);
}
int main(int argc, char *argv[])
{
    int ch, fd, ok;
    float deg;
    if (argc < 3) {
        printf("用法:\n");
        printf("  %s <通道 0~16> <角度 0~180>\n", argv[0]);
        printf("  %s <通道 0~16> sweep\n", argv[0]);
        printf("  %s <通道 0~16> <角度> <停留秒数>\n", argv[0]);
        printf("  通道 16 表示所有通道\n");
        return 1;
    }
    ch = atoi(argv[1]);
    if (ch < 0 || ch > 16) {
        printf("通道只能是 0~16\n");
        return 1;
    }
    wiringPiSetup();
    fd = pca9685Setup(PIN_BASE, I2C_ADDR, HERTZ);
    if (fd < 0) {
        printf("PCA9685 初始化失败 (fd=%d)\n", fd);
        printf("检查: I2C 是否开启、是否用了 sudo\n");
        return 1;
    }
    ok = selfCheck(fd);
    if (!ok) {
        printf("自检没过，先修 I2C，别继续测舵机（白烧舵机）。\n");
        return 2;
    }
    if (strcmp(argv[2], "sweep") == 0) {
        int a;
        printf("扫通道 %d：0 -> 180 -> 90\n", ch);
        for (a = 0; a <= 180; a += 5) { setAngle(fd, ch, (float)a); delay(60); }
        for (a = 180; a >= 0; a -= 5) { setAngle(fd, ch, (float)a); delay(60); }
        setAngle(fd, ch, 90.0f);
        return 0;
    }
    deg = (float)atof(argv[2]);
    setAngle(fd, ch, deg);
    if (argc >= 4)
        delay((unsigned int)atoi(argv[3]) * 1000);
    return 0;
}
