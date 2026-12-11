/*
 * xunji3.c —— 三路红外循迹（支持直角拐弯的搜索逻辑）
 *
 * 直角拐弯为什么需要额外逻辑：
 *   直线跟随时，探头永远能看见线；到了直角，线突然拐走，三个探头会同时变白，
 *   这一瞬间的读数和"车被碰歪、彻底脱线"完全一样。光靠 if-else 判断不出
 *   "是该转、还是该停"，所以必须记住线最后是从哪一侧消失的，然后往那一侧搜。
 *
 * 本程序的三个状态：
 *   FOLLOW  正常跟随：中间压线直行，单侧压线修正
 *   SEARCH  三路全白超过 30ms：按记忆的方向原地转，转回线就恢复
 *   STOP    搜索超过 900ms 还找不到：停车，防止乱跑
 *
 * 编译:
 *   gcc -o xunji3 xunji3.c -lwiringPi
 *
 * 运行:
 *   sudo ./xunji3          循迹
 *   sudo ./xunji3 test     只读传感器，不开电机（接线核对用）
 *
 * 注意: 本程序独占 GPIO 1~6，不能和 car_server1 同时运行。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>

#include <wiringPi.h>
#include <softPwm.h>

/* ---- 电机（wiringPi 编号，不是 BCM） ---- */
#define PIN_PWMA 1
#define PIN_AIN1 3
#define PIN_AIN2 2

#define PIN_PWMB 4
#define PIN_BIN1 6
#define PIN_BIN2 5

/* ---- 循迹探头 ---- */
#define SENSOR_L 23
#define SENSOR_C 24
#define SENSOR_R 25

/* ---- 速度 ---- */
#define SPEED_GO     38
#define SPEED_TURN   45
#define SEARCH_SPEED 38
#define TURN_DIFF    15

/* ---- 时序 ---- */
#define WHITE_CONFIRM_MS   30    /* 全白持续多久才认为真的丢线 */
#define SEARCH_TIMEOUT_MS  900   /* 搜索超时，停车 */

#define BLACK  LOW
#define WHITE  HIGH

static volatile int running = 1;

static void on_signal(int sig)
{
    (void)sig;
    running = 0;
}

static int clamp_speed(int v)
{
    if (v < 0)   return 0;
    if (v > 100) return 100;
    return v;
}

static void t_up(int speed)
{
    digitalWrite(PIN_AIN2, 0); digitalWrite(PIN_AIN1, 1);
    softPwmWrite(PIN_PWMA, clamp_speed(speed));
    digitalWrite(PIN_BIN2, 0); digitalWrite(PIN_BIN1, 1);
    softPwmWrite(PIN_PWMB, clamp_speed(speed));
}

static void t_stop(void)
{
    digitalWrite(PIN_AIN2, 0); digitalWrite(PIN_AIN1, 0);
    softPwmWrite(PIN_PWMA, 0);
    digitalWrite(PIN_BIN2, 0); digitalWrite(PIN_BIN1, 0);
    softPwmWrite(PIN_PWMB, 0);
}

/* 左转：左轮后退（慢）+ 右轮前进 —— 原地转，转向半径最小 */
static void t_left(int speed)
{
    digitalWrite(PIN_AIN2, 1); digitalWrite(PIN_AIN1, 0);
    softPwmWrite(PIN_PWMA, clamp_speed(speed - TURN_DIFF));
    digitalWrite(PIN_BIN2, 0); digitalWrite(PIN_BIN1, 1);
    softPwmWrite(PIN_PWMB, clamp_speed(speed));
}

static void t_right(int speed)
{
    digitalWrite(PIN_AIN2, 0); digitalWrite(PIN_AIN1, 1);
    softPwmWrite(PIN_PWMA, clamp_speed(speed));
    digitalWrite(PIN_BIN2, 1); digitalWrite(PIN_BIN1, 0);
    softPwmWrite(PIN_PWMB, clamp_speed(speed - TURN_DIFF));
}

static void sensor_test(void)
{
    printf("传感器自检 —— 把黑胶带/白纸分别移到每个探头下面，看哪一列在变\n");
    printf("黑 = 压线(0)，白 = 脱离(1)\n\n");
    printf("    L    C    R\n");
    while (running) {
        printf("\r    %d    %d    %d    ",
               digitalRead(SENSOR_L),
               digitalRead(SENSOR_C),
               digitalRead(SENSOR_R));
        fflush(stdout);
        delay(200);
    }
    printf("\n");
}

int main(int argc, char *argv[])
{
    int l, c, r;
    int last_side = 1;          /* -1 = 线往左跑了，+1 = 往右跑了 */
    int searching = 0;
    unsigned int lost_at = 0;

    signal(SIGINT,  on_signal);
    signal(SIGTERM, on_signal);

    wiringPiSetup();

    pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_PWMB, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);

    pinMode(SENSOR_L, INPUT);
    pinMode(SENSOR_C, INPUT);
    pinMode(SENSOR_R, INPUT);

    softPwmCreate(PIN_PWMA, 0, 100);
    softPwmCreate(PIN_PWMB, 0, 100);
    t_stop();

    if (argc > 1 && strcmp(argv[1], "test") == 0) {
        sensor_test();
        t_stop();
        return 0;
    }

    printf("三路循迹启动（含直角搜索）\n");
    printf("Ctrl+C 停车退出\n");

    while (running) {
        l = digitalRead(SENSOR_L);
        c = digitalRead(SENSOR_C);
        r = digitalRead(SENSOR_R);

        if (l == BLACK || c == BLACK || r == BLACK) {
            /* 只有单侧压线时才更新方向记忆；三路全黑（十字）不更新 */
            if (!(l == BLACK && r == BLACK)) {
                if (l == BLACK)      last_side = -1;
                else if (r == BLACK) last_side = +1;
            }

            if (searching) {
                searching = 0;
                printf("[SEARCH -> FOLLOW] 线找回来了\n");
            }
            lost_at = 0;

            if (c == BLACK) {
                if (l == BLACK && r == WHITE)       t_left(SPEED_TURN);
                else if (l == WHITE && r == BLACK)  t_right(SPEED_TURN);
                else                                t_up(SPEED_GO);   /* 正中 或 全黑(十字) */
            }
            else if (l == BLACK) t_left(SPEED_TURN);
            else                 t_right(SPEED_TURN);
        }
        else {
            /* 三路全白 */
            if (lost_at == 0) lost_at = millis();

            if (millis() - lost_at < WHITE_CONFIRM_MS) {
                t_up(SPEED_GO);              /* 短暂间隙，先保持直行 */
            }
            else if (millis() - lost_at > SEARCH_TIMEOUT_MS) {
                t_stop();
                printf("[SEARCH -> STOP] 超过 %d ms 没找回来，停车\n", SEARCH_TIMEOUT_MS);
                break;
            }
            else {
                if (!searching) {
                    searching = 1;
                    printf("[FOLLOW -> SEARCH] 全白，往%s找（直角或脱线）\n",
                           last_side < 0 ? "左" : "右");
                }
                if (last_side < 0) t_left(SEARCH_SPEED);
                else               t_right(SEARCH_SPEED);
            }
        }

        delay(5);
    }

    t_stop();
    printf("\n已停车，退出\n");
    return 0;
}
