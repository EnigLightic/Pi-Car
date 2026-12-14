#include <stdio.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <poll.h>
#include <unistd.h>
#include <wiringPi.h>
#include <wiringPiI2C.h>
#include <softPwm.h>
#include "pca9685.h"

#define PIN_BASE 300     // PCA9685 引脚基础地址
#define HERTZ 50         // 频率 50Hz (周期 20ms)
#define PCA9685_ADDRESS 0x40
#define PCA9685_MODE1 0x00
#define PCA9685_PRESCALE 0xFE
#define PCA9685_LED0_OFF_L 0x08
#define PCA9685_STEPS 4096
#define PCA9685_CHANNELS 16
#define SERVO_POSITION_MIN 45
#define SERVO_POSITION_MAX 120
#define SERVO_CHANNEL 12  // 超声波探头左右转动舵机的 PWM 通道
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

/* ---- 运行时速度（网页可改，默认值沿用原来的 60/50/50） ---- */
static int speed_go   = 60;
static int speed_back = 50;
static int speed_turn = 50;

static int clamp_speed(int v)
{
    if (v < 0)   return 0;
    if (v > 100) return 100;
    return v;
}

static void apply_speed_line(char *line)
{
    int changed = 0;
    for (char *token = strtok(line, " \t"); token; token = strtok(NULL, " \t")) {
        char key[16];
        int value;
        if (sscanf(token, "%15[^=]=%d", key, &value) != 2)
            continue;
        value = clamp_speed(value);
        if (strcmp(key, "go") == 0)        { speed_go = value;   changed = 1; }
        else if (strcmp(key, "back") == 0) { speed_back = value; changed = 1; }
        else if (strcmp(key, "turn") == 0) { speed_turn = value; changed = 1; }
    }
    if (changed) {
        printf("speed go=%d back=%d turn=%d\n", speed_go, speed_back, speed_turn);
        fflush(stdout);
    }
}

static void poll_speed(void)
{
    struct pollfd filed = { .fd = STDIN_FILENO, .events = POLLIN };
    if (poll(&filed, 1, 0) <= 0)
        return;
    char line[128];
    if (!fgets(line, sizeof line, stdin))
        return;
    apply_speed_line(line);
}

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

static int set_servo(int channel, int degrees)
{
    float pulse_ms = degrees / 90.0f + 0.5f;
    int ticks = (int)(pulse_ms * HERTZ * PCA9685_STEPS / 1000.0f + 0.5f);
    pwmWrite(PIN_BASE + channel, ticks);
    return ticks;
}

/**
 * 将舵机转到指定角度，等其稳定后测距。
 */
static float measure_at(int degrees)
{
    if (stop_requested) {
        return -1.0f;
    }
    set_servo(SERVO_CHANNEL, degrees);
    wait_ms(500);
    return disMeasure();
}

static int position_servo(int fd, int channel, int angle)
{
    const int off_register = PCA9685_LED0_OFF_L + 4 * channel;
    int ticks = set_servo(channel, angle);
    int readback = wiringPiI2CReadReg16(fd, off_register);
    if (readback < 0) {
        perror("PCA9685 PWM read failed");
        return 1;
    }
    if (readback != ticks) {
        fprintf(stderr, "PCA9685 PWM mismatch: wrote %d, read %d\n", ticks, readback);
        return 1;
    }
    printf("PWM%d: %d deg, PWM readback %d ticks\n", channel, angle, readback);
    return 0;
}

static int test_servo(int fd, int channel)
{
    const int angles[] = {90, 60, 90, 120, 90};
    int prescale = wiringPiI2CReadReg8(fd, PCA9685_PRESCALE);
    if (prescale < 0) {
        perror("PCA9685 prescale read failed");
        return 1;
    }
    printf("PCA9685 at 0x%02X, channel %d, prescale 0x%02X\n",
           PCA9685_ADDRESS, channel, (unsigned int)prescale);

    for (size_t i = 0; i < sizeof(angles) / sizeof(angles[0]) && !stop_requested; ++i) {
        if (position_servo(fd, channel, angles[i]) != 0) {
            return 1;
        }
        wait_ms(750);
    }
    return 0;
}

/**
 * 主函数
 */
int main(int argc, char *argv[])
{
    int servo_test = (argc == 2 || argc == 3) && strcmp(argv[1], "--servo-test") == 0;
    int servo_position = argc == 4 && strcmp(argv[1], "--servo-position") == 0;
    int speed_probe = argc == 2 && strcmp(argv[1], "--speed-probe") == 0;
    if (argc != 1 && !servo_test && !servo_position && !speed_probe) {
        fprintf(stderr, "Usage: %s [--servo-test [0-15] | --servo-position <13|14> <%d-%d>]\n",
                argv[0], SERVO_POSITION_MIN, SERVO_POSITION_MAX);
        return 1;
    }
    int servo_channel = SERVO_CHANNEL;
    if (argc >= 3) {
        char *end;
        long channel = strtol(argv[2], &end, 10);
        if (end == argv[2] || *end != '\0' || channel < 0 || channel >= PCA9685_CHANNELS) {
            fputs("PCA9685 channel must be an integer from 0 to 15\n", stderr);
            return 1;
        }
        servo_channel = (int)channel;
    }
    int servo_angle = 90;
    if (servo_position) {
        char *end;
        long angle = strtol(argv[3], &end, 10);
        if (servo_channel != 13 && servo_channel != 14) {
            fputs("Position mode requires channel 13 or 14\n", stderr);
            return 1;
        }
        if (end == argv[3] || *end != '\0' ||
            angle < SERVO_POSITION_MIN || angle > SERVO_POSITION_MAX) {
            fprintf(stderr, "Angle must be an integer from %d to %d\n",
                    SERVO_POSITION_MIN, SERVO_POSITION_MAX);
            return 1;
        }
        servo_angle = (int)angle;
    }
    setvbuf(stdout, NULL, _IOLBF, 0);
    if (speed_probe) {
        for (int i = 0; i < 500; i++) {
            struct pollfd filed = { .fd = STDIN_FILENO, .events = POLLIN };
            if (poll(&filed, 1, 10) > 0) {
                char line[128];
                if (!fgets(line, sizeof line, stdin))
                    break;
                apply_speed_line(line);
            }
        }
        printf("probe end go=%d back=%d turn=%d\n", speed_go, speed_back, speed_turn);
        return 0;
    }
    if (wiringPiSetup() < 0) {
        fputs("WiringPi setup failed\n", stderr);
        return 1;
    }
    signal(SIGINT, request_stop);
    signal(SIGTERM, request_stop);
    signal(SIGHUP, request_stop);

    int fd = pca9685Setup(PIN_BASE, PCA9685_ADDRESS, HERTZ);
    if (fd < 0) {
        fputs("PCA9685 setup failed; check access to /dev/i2c-1\n", stderr);
        return 1;
    }
    if (wiringPiI2CReadReg8(fd, PCA9685_MODE1) < 0) {
        perror("PCA9685 at 0x40 did not respond");
        close(fd);
        return 1;
    }
    if (servo_test || servo_position) {
        int result = servo_test ? test_servo(fd, servo_channel)
                                : position_servo(fd, servo_channel, servo_angle);
        close(fd);
        return result;
    }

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
    printf("超声波避障启动：GO %d / BACK %d / TURN %d\n",
           speed_go, speed_back, speed_turn);

    while (!stop_requested) {
        poll_speed();
        float front = measure_at(90);
        if (stop_requested) {
            break;
        }
        if (front < 0.0f) {
            t_stop(0);
            puts("Front: no valid ultrasonic echo");
            continue;
        }
        if (front >= OBSTACLE_CM) {
            printf("Front: %.1f cm, servo centered\n", front);
            t_up(speed_go, 0);
            continue;
        }

        printf("Front: %.1f cm, obstacle detected\n", front);
        t_stop(200);
        if (stop_requested) {
            break;
        }
        t_down(speed_back, 500);
        t_stop(200);

        float left = measure_at(175);
        float right = measure_at(5);
        if (stop_requested || (left < 0.0f && right < 0.0f)) {
            continue;
        }
        if (right > OBSTACLE_CM && left > OBSTACLE_CM) {
            t_left(speed_turn, 100);
            t_stop(0);
        } else {
            if (left > right) {
                t_left(speed_turn, 300);
            } else {
                t_right(speed_turn, 300);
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
