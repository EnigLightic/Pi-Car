#include <stdio.h>
#include <signal.h>
#include <unistd.h>
#include <wiringPi.h>
#include <softPwm.h>
#include "pca9685.h"

#define PIN_BASE 300     // PCA9685 引脚基础地址
#define HERTZ 50         // 频率 50Hz (周期 20ms)
#define PCA9685_STEPS 4096
#define SERVO_CHANNEL 0
#define ECHO_TIMEOUT_US 30000U
#define OBSTACLE_CM 40.0f
#define Trig 28          // 超声波发射引脚 (wiringPi编号)
#define Echo 29          // 超声波接收引脚 (wiringPi编号)

int PWM_A = 1;  // 电机A PWM引脚
int AIN2 = 2;   // 电机A方向控制2
int AIN1 = 3;   // 电机A方向控制1
int PWM_B = 4;  // 电机B PWM引脚
int BIN2 = 5;   // 电机B方向控制2
int BIN1 = 6;   // 电机B方向控制1

static volatile sig_atomic_t stop_requested;

static void request_stop(int signal_number)
{
    (void)signal_number;
    stop_requested = 1;
}

static void wait_ms(unsigned int duration)
{
    unsigned int start = millis();
    while (!stop_requested && millis() - start < duration) {
        delay(5);
    }
}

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
    wait_ms(t_time);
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
    wait_ms(t_time);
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
    wait_ms(t_time);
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
    wait_ms(t_time);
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
    wait_ms(t_time);
}

/**
 * 超声波模块初始化
 */
void ultraInit(void)
{
    pinMode(Echo, INPUT);
    pinMode(Trig, OUTPUT);
    digitalWrite(Trig, LOW);
}

static int wait_for_echo(int level, unsigned int start)
{
    while (!stop_requested && micros() - start < ECHO_TIMEOUT_US) {
        if (digitalRead(Echo) == level) {
            return 1;
        }
    }
    return 0;
}

/**
 * 超声波测距函数
 */
static float disMeasure(void)
{
    if (stop_requested || digitalRead(Echo) != LOW) {
        return -1.0f;
    }

    digitalWrite(Trig, LOW);
    delayMicroseconds(2);
    digitalWrite(Trig, HIGH);
    delayMicroseconds(10);
    digitalWrite(Trig, LOW);

    unsigned int start = micros();
    if (!wait_for_echo(HIGH, start)) {
        return -1.0f;
    }
    unsigned int rise = micros();
    if (!wait_for_echo(LOW, start)) {
        return -1.0f;
    }
    return (micros() - rise) * 0.01745f;
}

/**
 * 将舵机转到指定角度，等其稳定后测距。
 */
static float measure_at(float degrees)
{
    if (stop_requested) {
        return -1.0f;
    }
    float pulse_ms = degrees / 90.0f + 0.5f;
    int ticks = (int)(pulse_ms * HERTZ * PCA9685_STEPS / 1000.0f + 0.5f);
    pwmWrite(PIN_BASE + SERVO_CHANNEL, ticks);
    wait_ms(500);
    return disMeasure();
}

/**
 * 主函数
 */
int main(void)
{
    if (wiringPiSetup() < 0) {
        fputs("WiringPi setup failed\n", stderr);
        return 1;
    }
    signal(SIGINT, request_stop);
    signal(SIGTERM, request_stop);
    signal(SIGHUP, request_stop);

    /* 配置电机控制引脚 */
    pinMode(1, OUTPUT); // PWM_A
    pinMode(2, OUTPUT); // AIN2
    pinMode(3, OUTPUT); // AIN1
    pinMode(4, OUTPUT); // PWM_B
    pinMode(5, OUTPUT); // BIN2
    pinMode(6, OUTPUT); // BIN1
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);

    ultraInit();

    /* 初始化PCA9685 */
    int fd = pca9685Setup(PIN_BASE, 0x40, HERTZ);
    if (fd < 0) {
        fputs("PCA9685 setup failed (I2C address 0x40)\n", stderr);
        return 1;
    }
    pca9685PWMReset(fd);
    if (softPwmCreate(PWM_A, 0, 100) != 0) {
        fputs("Could not initialize motor A PWM\n", stderr);
        close(fd);
        return 1;
    }
    if (softPwmCreate(PWM_B, 0, 100) != 0) {
        fputs("Could not initialize motor B PWM\n", stderr);
        softPwmStop(PWM_A);
        close(fd);
        return 1;
    }
    puts("ok");

    while (!stop_requested) {
        float front = measure_at(90);
        if (stop_requested) {
            break;
        }
        if (front < 0.0f) {
            t_stop(0);
            continue;
        }
        if (front >= OBSTACLE_CM) {
            t_up(60, 0);
            continue;
        }

        t_stop(200);
        if (stop_requested) {
            break;
        }
        t_down(50, 500);
        t_stop(200);

        float left = measure_at(175);
        float right = measure_at(5);
        if (stop_requested || (left < 0.0f && right < 0.0f)) {
            continue;
        }
        if (right > OBSTACLE_CM && left > OBSTACLE_CM) {
            t_left(50, 100);
            t_stop(0);
        } else {
            if (left > right) {
                t_left(50, 300);
            } else {
                t_right(50, 300);
            }
            t_stop(100);
        }
    }

    t_stop(0);
    softPwmStop(PWM_A);
    softPwmStop(PWM_B);
    close(fd);
    return 0;
}
