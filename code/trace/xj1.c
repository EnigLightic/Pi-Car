#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <poll.h>
#include <unistd.h>

#include <wiringPi.h>
#include <softPwm.h>

/* ---- 电机（wiringPi 编号） ---- */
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
#define SPEED_GO    35
#define SPEED_TURN  50
#define SPEED_BACK  35

#define LOOP_MS        10    /* 主循环周期 */
#define RAMP_STEP       8    /* 软启动：每次循环加 4% */
#define DIR_GAP_MS     25    /* 换方向前先断电 */
#define REVERSE_LOCK_MS 200  /* 这么短时间内禁止左右掉头（防抖） */

/* ---- 时序 ----
 * 丢线后按总时长分段：
 *   0 ~ 400     缓弯直行等线（直角丢线跳过这段）
 *   400 ~ 1900  沿记忆方向原地转
 *   1900 ~ 2500 倒退，换个位置
 *   2500 ~ 3500 原方向再转
 *   3500 ~ 4200 换反方向
 *   超过 4200   停车
 */
#define CROSS_HOLD_MS     500    /* 左右同黑：直行闯路口，可续杯 */
#define GENTLE_WAIT_MS    400    /* 缓弯丢线：先直行等这么久 */
#define SEARCH_SEG1_MS   1900    /* 到这时候一直朝找线方向转 */
#define SEARCH_SEG2_MS   2500    /* 到这时候倒退结束 */
#define SEARCH_SEG3_MS   3500    /* 到这时候原方向再转结束 */
#define SEARCH_GIVE_UP_MS 4200   /* 超过就停车 */
#define CORNER_CONFIRM_MS 250    /* 丢线前连续转这么久 -> 判为直角 */

#define BLACK  HIGH              /* 照到黑线输出 HIGH */
#define WHITE  LOW

/* ---- 转弯方向校准 ----
 * 逻辑左转 = 左轮反转 + 右轮正转。
 * 如果实测"黑线偏左"时车却往右拐，说明左右轮接线交叉、或左右探头插反了，
 * 把这里改成 1，两轮角色整体对调。
 * 前进和后退是两个轮子同向，不受这个开关影响。
 */
#define TURN_FLIP  1

static volatile int running = 1;

static void on_signal(int sig)
{
    (void)sig;
    running = 0;                 /* 只置标志，收尾交给主循环 */
}

static int clamp_speed(int v)
{
    if (v < 0)   return 0;
    if (v > 100) return 100;
    return v;
}

/* ---- 运行时速度（网页可改，默认值来自上面的宏） ---- */
static int speed_go   = SPEED_GO;
static int speed_turn = SPEED_TURN;
static int speed_back = SPEED_BACK;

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
        else if (strcmp(key, "turn") == 0) { speed_turn = value; changed = 1; }
        else if (strcmp(key, "back") == 0) { speed_back = value; changed = 1; }
    }
    if (changed) {
        printf("speed go=%d turn=%d back=%d\n", speed_go, speed_turn, speed_back);
        fflush(stdout);
    }
}

/* 非阻塞读一行速度配置；stdin 是 ModeRunner 的管道 */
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

/* ============================================================
 * 底层：方向脚 + 软启动
 * ============================================================ */
static int cur_ldir = 0, cur_rdir = 0;
static int cur_lspd = 0, cur_rspd = 0;

static void motors_off(void)
{
    digitalWrite(PIN_AIN1, 0); digitalWrite(PIN_AIN2, 0);
    digitalWrite(PIN_BIN1, 0); digitalWrite(PIN_BIN2, 0);
    softPwmWrite(PIN_PWMA, 0);
    softPwmWrite(PIN_PWMB, 0);
    cur_ldir = cur_rdir = 0;
    cur_lspd = cur_rspd = 0;
}

static void set_dir(int ldir, int rdir)
{
    digitalWrite(PIN_AIN1, ldir > 0 ? 1 : 0);
    digitalWrite(PIN_AIN2, ldir < 0 ? 1 : 0);
    digitalWrite(PIN_BIN1, rdir > 0 ? 1 : 0);
    digitalWrite(PIN_BIN2, rdir < 0 ? 1 : 0);
}

/* 每 10ms 调一次，速度按 RAMP_STEP 爬上去 */
static void drive(int ldir, int rdir, int lspd, int rspd)
{
    lspd = clamp_speed(lspd);
    rspd = clamp_speed(rspd);

    if (ldir != cur_ldir || rdir != cur_rdir) {
        motors_off();
        delay(DIR_GAP_MS);          /* 先断电，防电流冲击 */
        set_dir(ldir, rdir);
        cur_ldir = ldir;
        cur_rdir = rdir;
    }

    if (cur_lspd < lspd)      cur_lspd = (cur_lspd + RAMP_STEP > lspd) ? lspd : cur_lspd + RAMP_STEP;
    else if (cur_lspd > lspd) cur_lspd = (cur_lspd - RAMP_STEP < lspd) ? lspd : cur_lspd - RAMP_STEP;

    if (cur_rspd < rspd)      cur_rspd = (cur_rspd + RAMP_STEP > rspd) ? rspd : cur_rspd + RAMP_STEP;
    else if (cur_rspd > rspd) cur_rspd = (cur_rspd - RAMP_STEP < rspd) ? rspd : cur_rspd - RAMP_STEP;

    softPwmWrite(PIN_PWMA, cur_lspd);
    softPwmWrite(PIN_PWMB, cur_rspd);
}

static void act_go(void)    { drive(+1, +1, speed_go, speed_go); }
static void act_back(void)  { drive(-1, -1, speed_back, speed_back); }

/* dir = -1 逻辑左转，+1 逻辑右转。
 * 左转 = 左轮反转 + 右轮正转；dir 直接就是左轮的方向。 */
static void act_turn(int dir)
{
    int ld = dir;                /* 左轮方向 */
    int rd = -dir;               /* 右轮方向 */

#if TURN_FLIP
    ld = -ld;
    rd = -rd;
#endif

    drive(ld, rd, speed_turn, speed_turn);
}

static void act_left(void)  { act_turn(-1); }
static void act_right(void) { act_turn(+1); }

/* ============================================================
 * 动作调度：带 200ms 掉头锁
 * ============================================================ */
static int cur_dir = 0;              /* -1 左, +1 右, 0 直行/倒退 */
static unsigned int dir_at = 0;

static void cmd_go(void)
{
    if (cur_dir != 0) { cur_dir = 0; dir_at = millis(); }
    act_go();
}

static void cmd_turn(int dir)
{
    unsigned int now = millis();

    /* 200ms 内不许掉头，防传感器抖动引起的横跳 */
    if (cur_dir != 0 && dir != cur_dir && (now - dir_at) < REVERSE_LOCK_MS)
        dir = cur_dir;

    if (dir != cur_dir) { cur_dir = dir; dir_at = now; }

    if (dir < 0) act_left();
    else         act_right();
}

static void cmd_back(void)
{
    cur_dir = 0;
    dir_at = millis();
    act_back();
}

/* ============================================================
 * test 模式：不看传感器，单独试方向
 * ============================================================ */
static void test_action(const char *what)
{
    printf("测试 %s，1.5 秒后停\n", what);
    printf("  test left = 左轮反转 + 右轮正转（不经过 TURN_FLIP）。\n");
    printf("  如果它让车往右转 -> TURN_FLIP 应为 1；往左转 -> 应为 0。当前 %d。\n", TURN_FLIP);

    if (strcmp(what, "fwd") == 0)        act_go();
    else if (strcmp(what, "left") == 0)  drive(-1, +1, SPEED_TURN, SPEED_TURN);
    else if (strcmp(what, "right") == 0) drive(+1, -1, SPEED_TURN, SPEED_TURN);
    else if (strcmp(what, "back") == 0) act_back();
    else { printf("可选：fwd / left / right / back\n"); return; }

    /* 必须每 10ms 重复调一次，软启动才会爬上去。
     * 这里的 left/right 走原始方向，不经过 TURN_FLIP，方便判断硬件极性。 */
    for (int i = 0; i < 150 && running; i++) {
        if (strcmp(what, "fwd") == 0)        act_go();
        else if (strcmp(what, "left") == 0)  drive(-1, +1, SPEED_TURN, SPEED_TURN);
        else if (strcmp(what, "right") == 0) drive(+1, -1, SPEED_TURN, SPEED_TURN);
        else                                 act_back();
        delay(LOOP_MS);
    }
    motors_off();
    printf("停\n");
}

int main(int argc, char *argv[])
{
    int l, c, r;
    int last_turn = -1;             /* 最近一次单侧修正方向，默认左 */
    int lost_dir = -1;
    int corner_loss = 0;
    unsigned int lost_at = 0;
    unsigned int cross_until = 0;
    unsigned int now;
    unsigned int el;

    signal(SIGINT,  on_signal);
    signal(SIGTERM, on_signal);

    /* 只测速度解析：不开 GPIO、不驱动轮子，方便网页联调。 */
    if (argc > 1 && strcmp(argv[1], "--speed-probe") == 0) {
        for (int i = 0; i < 500; i++) {
            struct pollfd filed = { .fd = STDIN_FILENO, .events = POLLIN };
            if (poll(&filed, 1, 10) > 0) {
                char line[128];
                if (!fgets(line, sizeof line, stdin))
                    break;
                apply_speed_line(line);
            }
        }
        printf("probe end go=%d turn=%d back=%d\n", speed_go, speed_turn, speed_back);
        return 0;
    }

    wiringPiSetup();

    pinMode(PIN_PWMA, OUTPUT); pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_PWMB, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
    pinMode(SENSOR_L, INPUT);  pinMode(SENSOR_C, INPUT);  pinMode(SENSOR_R, INPUT);

    softPwmCreate(PIN_PWMA, 0, 100);
    softPwmCreate(PIN_PWMB, 0, 100);
    motors_off();

    if (argc > 2 && strcmp(argv[1], "test") == 0) {
        test_action(argv[2]);
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "test") == 0) {
        printf("用法: %s test fwd|left|right|back\n", argv[0]);
        return 0;
    }

    printf("循迹启动：GO %d / TURN %d / BACK %d，循环 %d ms，TURN_FLIP=%d\n",
           speed_go, speed_turn, speed_back, LOOP_MS, TURN_FLIP);
    printf("Ctrl+C 停车退出\n");

    while (running) {
        poll_speed();
        l = digitalRead(SENSOR_L);
        c = digitalRead(SENSOR_C);
        r = digitalRead(SENSOR_R);
        now = millis();

        /* ================= 看到线 ================= */
        if (l == BLACK || c == BLACK || r == BLACK) {
            lost_at = 0;                        /* 结束本轮找线 */

            /* 只有单侧压线才更新方向记忆；左右同黑不更新 */
            if (l == BLACK && r == WHITE)      last_turn = -1;
            else if (r == BLACK && l == WHITE) last_turn = +1;

            /* 左右同黑 -> 十字，开/续 500ms 直行窗口 */
            if (l == BLACK && r == BLACK) {
                cross_until = now + CROSS_HOLD_MS;
            }

            /* 窗口内无脑直行，不理左右探头 */
            if (cross_until != 0 && (int)(now - cross_until) < 0) {
                cmd_go();
                delay(LOOP_MS);
                continue;
            }

            if (c == BLACK) {
                if (l == BLACK && r == WHITE)       cmd_turn(-1);   /* 线偏左 */
                else if (l == WHITE && r == BLACK)  cmd_turn(+1);   /* 线偏右 */
                else                                cmd_go();       /* 居中 */
            }
            else if (l == BLACK) cmd_turn(-1);
            else                 cmd_turn(+1);
        }
        /* ================= 三路全白 ================= */
        else {
            if (lost_at == 0) {
                lost_at = now;

                /* 找线方向：刚才在转就接着转，否则用最近的修正方向 */
                lost_dir = (cur_dir != 0) ? cur_dir : last_turn;

                /* 丢线前已经连续转 >=250ms -> 直角；否则按缓弯处理 */
                corner_loss = (cur_dir != 0) &&
                              ((now - dir_at) >= CORNER_CONFIRM_MS);
            }

            el = now - lost_at;

            if (el >= SEARCH_GIVE_UP_MS) {
                printf("[STOP] 找了 %u ms 还没找到线，停车\n", el);
                break;
            }

            if (!corner_loss && el < GENTLE_WAIT_MS) {
                cmd_go();                        /* 缓弯：先直行等等看 */
            }
            else if (el < SEARCH_SEG1_MS) {
                cmd_turn(lost_dir);              /* 沿找线方向原地转 */
            }
            else if (el < SEARCH_SEG2_MS) {
                cmd_back();                      /* 倒退，换个位置 */
            }
            else if (el < SEARCH_SEG3_MS) {
                cmd_turn(lost_dir);              /* 原方向再转一段 */
            }
            else {
                cmd_turn(-lost_dir);             /* 换反方向 */
            }
        }

        delay(LOOP_MS);
    }

    /* ---- 收尾：先断方向脚，再停 PWM，最后显式拉低 ---- */
    digitalWrite(PIN_AIN1, 0); digitalWrite(PIN_AIN2, 0);
    digitalWrite(PIN_BIN1, 0); digitalWrite(PIN_BIN2, 0);
    softPwmWrite(PIN_PWMA, 0);
    softPwmWrite(PIN_PWMB, 0);
    softPwmStop(PIN_PWMA);
    softPwmStop(PIN_PWMB);
    digitalWrite(PIN_PWMA, 0);
    digitalWrite(PIN_PWMB, 0);

    printf("\n已停车，退出\n");
    return 0;
}
