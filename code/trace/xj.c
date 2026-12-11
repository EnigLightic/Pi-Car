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
#define SPEED_GO     30     /* 直行 */
#define SPEED_TURN   26     /* 原地慢转 */
#define TURN_KICK    46     /* 起步一脚，破静摩擦，不然 26% 电机不转 */
#define TURN_KICK_MS 60
#define TURN_DIFF     0     /* 0 = 两轮等速反向，纯原地转 */

/* ---- 时序 ---- */
#define WHITE_CONFIRM_MS   30    /* 直行中全白持续多久才认为真的丢线 */
#define TURN_CONTINUE_MS  1500   /* 转弯中全白，继续转多久再改成搜索 */
#define SEARCH_FLIP_MS    700    /* 一个方向找这么久还没看到线，就换另一边 */
#define SEARCH_TIMEOUT_MS 3400   /* 两个方向都找过还不行，停车 */
#define TURN_SIDE_MAX_MS  900    /* 找回线后最多等侧边探头这么久 */

/* ---- 补转 ----
 * 探头模块的探测点偏在每个模块的"右侧"（相对车头方向），
 * 侧边探头会比理想位置更早看到新线段，于是转弯在还没转够时就判定完成。
 * 这是"第一次能过、第二次角度明显偏小"的直接原因。
 * 侧边确认后再补转 TURN_EXTRA_MS，把这一小段补回来。
 */
#define TURN_EXTRA_MS      130

/* ---- 最小转角 ----
 * 转向什么时候结束，原来完全由"侧边探头压线"这个事件决定，
 * 而事件时机每次都不一样，常常车才刚够到线、车身还差三四十度就判定完成，
 * 于是冲出去又把线甩掉。
 * 这里给一个硬下限：一旦进入直角转向，至少转这么久，期间看到什么都不算数。
 * 按 26% 转速标定，700ms 大约 60~80 度，可以按实测加减。
 */
#define TURN_MIN_MS        700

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

/* 原地左转：左轮后退 + 右轮前进 */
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

/* ============================================================
 * 原地转的统一入口
 *   1. 换方向的瞬间重新计时，给一脚 TURN_KICK 破静摩擦；
 *   2. 之后稳定在 SPEED_TURN 的慢速。
 * ============================================================ */
static int turn_last_dir = 0;
static unsigned int turn_at = 0;

/* 本次转弯要求"哪一侧的探头压线"才算转过去：
 *   -1 = 左转，等左探头压线
 *   +1 = 右转，等右探头压线
 *    0 = 没有要求
 */
static int turn_side = 0;
static unsigned int turn_side_at = 0;

static void turn(int dir)
{
    unsigned int now = millis();
    int spd;

    if (dir != turn_last_dir) {
        turn_last_dir = dir;
        turn_at = now;
    }

    spd = ((now - turn_at) < TURN_KICK_MS) ? TURN_KICK : SPEED_TURN;

    if (dir < 0) t_left(spd);
    else         t_right(spd);
}

/* 回到直行的瞬间调用，让下一次转弯重新给一脚 */
static void turn_reset(void)
{
    turn_last_dir = 0;
    turn_side = 0;
}

static void sensor_test(void)
{
    printf("传感器自检 —— 把黑胶带/白纸分别移到每个探头下面\n\n");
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
    int white_state = 0;        /* 0 跟随中, 1 全白后继续转, 2 全白后搜索 */
    int extra_dir = 0;          /* 补转方向 */
    unsigned int extra_until = 0;   /* 补转的结束时刻 */
    unsigned int corner_at = 0;     /* 本次直角转向开始的时刻，用于最小转角 */
    unsigned int lost_at = 0;
    unsigned int now;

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

    if (argc > 1) {
        printf("用法: %s [run|test]\n", argv[0]);
        return 0;
    }

    printf("三路循迹启动（含直角搜索）\n");
    printf("直行 %d%%，原地转 %d%%（起步一脚 %d%%）\n", SPEED_GO, SPEED_TURN, TURN_KICK);
    printf("Ctrl+C 停车退出\n");

    while (running) {
        l = digitalRead(SENSOR_L);
        c = digitalRead(SENSOR_C);
        r = digitalRead(SENSOR_R);
        now = millis();

        /* ---- 补转进行中：先转完，期间不做任何判断 ---- */
        if (extra_until != 0) {
            if ((int)(now - extra_until) < 0) {
                turn(extra_dir);
                delay(5);
                continue;
            }
            extra_until = 0;
            extra_dir = 0;
            printf("[TURN] 补转完成\n");
        }

        if (l == BLACK || c == BLACK || r == BLACK) {
            /* 只有单侧压线时才更新方向记忆；三路全黑（十字）不更新 */
            if (!(l == BLACK && r == BLACK)) {
                if (l == BLACK)      last_side = -1;
                else if (r == BLACK) last_side = +1;
            }

            if (white_state != 0) {
                printf("[FOUND] 线找回来了\n");
                white_state = 0;
                /* 从这一刻起重新给一个等待窗口，等侧边探头压线 */
                if (turn_side != 0) turn_side_at = now;
            }
            lost_at = 0;

            /* ---- 转弯必须等到"转弯那一侧"的探头压线 ----
             * 只有中间压上还不够：中间压上时车身往往还差一点角度。
             */
            if (turn_side != 0) {
                int side_ok = (turn_side < 0) ? (l == BLACK) : (r == BLACK);

                if (side_ok) {
                    printf("[TURN] %s探头压线，再补转 %d ms\n",
                           turn_side < 0 ? "左" : "右", TURN_EXTRA_MS);
                    extra_dir = turn_side;
                    extra_until = now + TURN_EXTRA_MS;
                    turn_side = 0;
                    turn(extra_dir);
                    delay(5);
                    continue;
                }
                else if ((now - turn_side_at) > TURN_SIDE_MAX_MS) {
                    turn_side = 0;      /* 等太久了，不再要求 */
                }
                else {
                    turn(turn_side);    /* 还没到，继续往这个方向转 */
                    delay(5);
                    continue;
                }
            }

            /* 三路全黑是十字路口，不是拐角，清掉最小转角要求 */
            if (l == BLACK && r == BLACK) corner_at = 0;

            if (c == BLACK) {
                /* ---- 最小转角没转够：不管中间压没压上，先把这一下转完 ----
                 * 没有这条下限，车才刚够到线、车身还差几十度就直行，
                 * 冲出去又把线甩掉，于是永远拐不过去。
                 */
                if (corner_at != 0 && (now - corner_at) < TURN_MIN_MS) {
                    turn(turn_last_dir != 0 ? turn_last_dir : last_side);
                }
                else if (l == BLACK && r == WHITE)       turn(-1);   /* 线偏左，原地左转 */
                else if (l == WHITE && r == BLACK)       turn(+1);   /* 线偏右，原地右转 */
                else {
                    corner_at = 0;
                    turn_reset();
                    t_up(SPEED_GO);         /* 正中，或三路全黑（十字） */
                }
            }
            else if (l == BLACK) {
                /* 中间脱线、只剩左边看到：说明正在直角拐角上，慢慢原地左转 */
                turn(-1);
            }
            else {
                turn(+1);
            }
        }
        else {
            /* ================= 三路全白 ================= */
            unsigned int el;
            int dir_now;

            if (lost_at == 0) lost_at = now;
            el = now - lost_at;

            /* 记住上一次的信号：
             *   正在转弯（turn_last_dir 有值）-> 用转弯方向
             *   本来在直行          -> 用线最后出现的那一侧 last_side
             */
            dir_now = (turn_last_dir != 0) ? turn_last_dir : last_side;

            if (el < WHITE_CONFIRM_MS && turn_last_dir == 0) {
                /* 本来在直行：先给它 30ms 确认不是瞬时断线 */
                turn_reset();
                t_up(SPEED_GO);
            }
            else if (el < TURN_CONTINUE_MS) {
                /* 正在转弯、或已确认不是瞬时断线：按记忆方向继续转，绝不回直行 */
                if (white_state != 1) {
                    white_state = 1;
                    if (corner_at == 0) corner_at = now;   /* 记下转向起点 */
                    printf("[TURN] 全白，往%s继续转\n", dir_now < 0 ? "左" : "右");
                }
                /* 记下"这一次转弯要等哪一侧的探头压线" */
                if (turn_side == 0) {
                    turn_side = dir_now;
                    turn_side_at = now;
                }
                turn(dir_now);
            }
            else if (el > SEARCH_TIMEOUT_MS) {
                t_stop();
                printf("[SEARCH -> STOP] 超过 %d ms 没找回来，停车\n", SEARCH_TIMEOUT_MS);
                break;
            }
            else {
                int sdir;

                if (white_state != 2) {
                    white_state = 2;
                    /* 注意：这里故意不清 turn_side —— 全白转弯时定下的
                     * "要等哪一侧探头压线"必须一路带到搜索阶段，
                     * 否则一旦落到搜索再找回线，就会立刻直行，只转了一点点。 */
                    printf("[SEARCH] 转了 %d ms 还是全白，往%s找\n",
                           TURN_CONTINUE_MS, last_side < 0 ? "左" : "右");
                }

                /* 先按记忆方向找，SEARCH_FLIP_MS 之后换另一边 */
                sdir = (el > SEARCH_FLIP_MS) ? -last_side : last_side;

                /* 搜索方向一变，侧边要求也跟着换，保持"转到哪边就等哪边" */
                if (turn_side != sdir) {
                    turn_side = sdir;
                    turn_side_at = now;
                }

                turn(sdir);
            }
        }

        delay(5);
    }

    t_stop();
    printf("\n已停车，退出\n");
    return 0;
}
