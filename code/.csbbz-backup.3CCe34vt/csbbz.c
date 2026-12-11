#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <errno.h>
#include <string.h>
#include <sys/types.h>
#include <time.h>
#include <wiringPi.h>
#include <softPwm.h>
#include "pca9685.h"

// --- 补全缺失的宏定义 ---
#ifndef MIN
#define MIN(a,b) ((a)<(b)?(a):(b))
#endif
#ifndef MAX
#define MAX(a,b) ((a)>(b)?(a):(b))
#endif

#define PIN_BASE 300     // PCA9685 引脚基础地址
#define HERTZ 50         // 频率 50Hz (周期 20ms)
#define SERVO_MIN 10     // PWM 脉宽 最小值 (对应0度)
#define SERVO_MAX 50     // PWM 脉宽 最大值 (对应180度)
#define BUFSIZE 512
#define MAX_FREQ 1000
#define MIN_FREQ 40
#define Trig 28          // 超声波发射引脚 (wiringPi编号)
#define Echo 29          // 超声波接收引脚 (wiringPi编号)

int PWM_A = 1;  // 电机A PWM引脚
int AIN2 = 2;   // 电机A方向控制2
int AIN1 = 3;   // 电机A方向控制1
int PWM_B = 4;  // 电机B PWM引脚
int BIN2 = 5;   // 电机B方向控制2
int BIN1 = 6;   // 电机B方向控制1

int myservo1 = 0; // 超声波模块舵机 (0号)

// 函数声明
void PWM_init(int servoPin, float initServo);
void ultraInit(void);
float disMeasure(void);
float front_detection();
float right_detection();
float left_detection();
int calcTicks(float impulse, int hertz);

/**
 * 电机前进函数
 */
void t_up(unsigned int speed, unsigned int t_time)
{
    digitalWrite(AIN2, 0);
    digitalWrite(AIN1, 1);
    softPwmWrite(PWM_A, speed);

    digitalWrite(BIN2, 0);
    digitalWrite(BIN1, 1);
    softPwmWrite(PWM_B, speed);
    delay(t_time);
}

/**
 * 电机停止函数
 */
void t_stop(unsigned int t_time)
{
    digitalWrite(AIN2, 0);
    digitalWrite(AIN1, 0);
    softPwmWrite(PWM_A, 0);

    digitalWrite(BIN2, 0);
    digitalWrite(BIN1, 0);
    softPwmWrite(PWM_B, 0);
    delay(t_time);
}

/**
 * 电机左转函数
 */
void t_left(unsigned int speed, unsigned int t_time)
{
    digitalWrite(AIN2, 1);
    digitalWrite(AIN1, 0);
    softPwmWrite(PWM_A, speed);

    digitalWrite(BIN2, 0);
    digitalWrite(BIN1, 1);
    softPwmWrite(PWM_B, speed);
    delay(t_time);
}

/**
 * 电机后退函数 (原图缺失，已补全)
 */
void t_down(unsigned int speed, unsigned int t_time)
{
    digitalWrite(AIN2, 1);
    digitalWrite(AIN1, 0);
    softPwmWrite(PWM_A, speed);

    digitalWrite(BIN2, 1);
    digitalWrite(BIN1, 0);
    softPwmWrite(PWM_B, speed);
    delay(t_time);
}

/**
 * 电机右转函数 (原图缺失，已补全)
 */
void t_right(unsigned int speed, unsigned int t_time)
{
    digitalWrite(AIN2, 0);
    digitalWrite(AIN1, 1);
    softPwmWrite(PWM_A, speed);

    digitalWrite(BIN2, 1);
    digitalWrite(BIN1, 0);
    softPwmWrite(PWM_B, speed);
    delay(t_time);
}

/**
 * 超声波模块初始化
 */
void ultraInit(void)
{
    pinMode(Echo, INPUT);
    pinMode(Trig, OUTPUT);
}

/**
 * 超声波测距函数
 */
float disMeasure(void)
{
    struct timeval tv1;
    struct timeval tv2;
    long start, stop;
    float dis;

    digitalWrite(Trig, LOW);
    delayMicroseconds(2);
    digitalWrite(Trig, HIGH);
    delayMicroseconds(10);
    digitalWrite(Trig, LOW);

    while(!(digitalRead(Echo) == 1));
    gettimeofday(&tv1, NULL);
    while(!(digitalRead(Echo) == 0));
    gettimeofday(&tv2, NULL);

    start = tv1.tv_sec * 1000000 + tv1.tv_usec;
    stop = tv2.tv_sec * 1000000 + tv2.tv_usec;

    dis = (float)(stop - start) / 1000000 * 34900 / 2;
    return dis;
}

/**
 * 正前方测距
 */
float front_detection()
{
    float dis_f;
    PWM_init(myservo1, 90); // 舵机转至90° (正前方)
    delay(500);
    dis_f = disMeasure();
    return dis_f;
}

/**
 * 右方测距
 */
float right_detection()
{
    float dis_r;
    PWM_init(myservo1, 5); // 舵机转至5° (右方)
    delay(500);
    dis_r = disMeasure();
    return dis_r;
}

/**
 * 左方测距
 */
float left_detection()
{
    float dis_l;
    PWM_init(myservo1, 175); // 舵机转至175° (左方)
    delay(500);
    dis_l = disMeasure();
    return dis_l;
}

/**
 * 主函数
 */
int main(int argc, char *argv[])
{
    float dis_f, dis_l, dis_r;

    /* 初始化树莓派引脚 */
    wiringPiSetup();

    /* 配置电机控制引脚 */
    pinMode(1, OUTPUT); // PWM_A
    pinMode(2, OUTPUT); // AIN2
    pinMode(3, OUTPUT); // AIN1
    pinMode(4, OUTPUT); // PWM_B
    pinMode(5, OUTPUT); // BIN2
    pinMode(6, OUTPUT); // BIN1

    ultraInit();

    /* 初始化电机PWM */
    softPwmCreate(PWM_A, 0, 100);
    softPwmCreate(PWM_B, 0, 100);

    /* 初始化PCA9685 */
    int fd = pca9685Setup(PIN_BASE, 0x40, HERTZ);
    if (fd < 0)
    {
        printf("Error in setup\n");
        return fd;
    }

    pca9685PWMReset(fd);
    printf("ok\n");

    /* 主循环 */
    while(1)
    {
        dis_f = front_detection(); // 测量前方距离

        if(dis_f < 40)             // 前方距离小于40cm (遇障)
        {
            t_stop(200);           // 停止200毫秒
            t_down(50, 500);       // 后退
            t_stop(200);           // 停止200毫秒
            
            dis_l = left_detection();  // 测量左方距离
            dis_r = right_detection(); // 测量右方距离

            if(dis_r > 40 && dis_l > 40) // 左右方均无障碍，左转100毫秒
            {
                t_left(50, 100);
            }
            else if (dis_l > dis_r)      // 左方距离大于右方，左转300毫秒
            {
                t_left(50, 300);
                t_stop(100);
            }
            else                         // 右方距离更大或相等，右转300毫秒
            {
                t_right(50, 300);
                t_stop(100);
            }
        }
        else // 前方无障碍，直行
        {
            t_up(60, 0); // 速度60，持续前进 (注意：t_up 内部有 delay(t_time)，若 t_time 为 0，则相当于死循环驱动，需留意)
            // 建议此处加一个极短的延时避免单片机/树莓派 CPU 占用过高
            // delay(10); 
        }
    }

    return 0;
}

/**
 * 计算舵机PWM电平 ticks 数
 */
int calcTicks(float impulse, int hertz)
{
    float cycleMs = 1000.0f / hertz;
    return (int)(MAX_FREQ * impulse / cycleMs + 0.5f);
}

/**
 * 舵机角度控制
 */
void PWM_init(int servoNum, float x)
{
    float y;
    int tick;

    y = x / 90 + 0.5; // 角度转高电平时间 (0.5ms - 2.5ms)
    y = MIN(y, 2.5);  // 限制最大
    y = MAX(y, 0.5);  // 限制最小

    tick = calcTicks(y, HERTZ);
    pca9685PWMWrite(PIN_BASE + servoNum, tick);
}