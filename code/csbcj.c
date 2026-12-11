#include <stdio.h>
#include <stdlib.h>
#include <softPwm.h>
#include <unistd.h>
#include <errno.h>
#include <string.h>
#include <sys/types.h>
#include <time.h>
#include <wiringPi.h>
#include <sys/time.h>
#define Trig 28
#define Echo 29

void ultrainit(void)
{
    pinMode(Echo, INPUT);
    pinMode(Trig, OUTPUT);
}

float disMeasure(void)
{
    struct timeval tv1;
    struct timeval tv2;
    long start, stop;
    float dis;

    digitalWrite(Trig, LOW);
    delayMicroseconds(2);
    digitalWrite(Trig, HIGH);
    delayMicroseconds(10);        // 发出超声波脉冲
    digitalWrite(Trig, LOW);

    while (!(digitalRead(Echo) == 1));
    gettimeofday(&tv1, NULL);     // 获取上升沿时间

    while (!(digitalRead(Echo) == 0));
    gettimeofday(&tv2, NULL);     // 获取下降沿时间

    start = tv1.tv_sec * 1000000 + tv1.tv_usec;   // 微秒级时间转换
    stop = tv2.tv_sec * 1000000 + tv2.tv_usec;

    dis = (float)(stop - start) / 1000000 * 34000 / 2;  // 计算距离 (cm)
    return dis;
}

int main(int argc, char *argv[])
{
    float dis;
    wiringPiSetup(); // 初始化wiringPi引脚映射
    ultrainit();     // 初始化超声波引脚

    while (1)
    {
        dis = disMeasure();
        printf("distance = %0.2f cm\n", dis); // 打印距离（保留两位小数）
        delay(500); // 延时500ms，避免输出过于频繁
    }

    return 0;
}