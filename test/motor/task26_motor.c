#define _GNU_SOURCE

#include <arpa/inet.h>
#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#ifdef __linux__
#include <fcntl.h>
#endif

#ifndef WIFI_NO_GPIO
#include <softPwm.h>
#include <wiringPi.h>
#endif

enum {
    PWMA = 1, AIN1 = 3, AIN2 = 2,
    PWMB = 4, BIN1 = 6, BIN2 = 5,
    PWM_RANGE = 100, SPEED = 50,
    COMMAND_TIMEOUT_MS = 500, POLL_INTERVAL_MS = 10
};

/* ---- 传感器引脚（与电机引脚不重叠，可同时使用） ---- */
#define SENSOR_L 23
#define SENSOR_C 24
#define SENSOR_R 25
#define IR_L     26
#define IR_R     27
#define TRIG     28
#define ECHO     29

#define LINE_BLACK  HIGH      /* 循迹探头：压黑线输出 HIGH */
#define LINE_WHITE  LOW
#define IR_BLOCKED  LOW       /* 红外避障：有障碍输出 LOW */

/* ---- 安全层参数 ---- */
#define ULTRA_STOP_CM   25.0f
#define ULTRA_CLEAR_CM  35.0f
#define ULTRA_SAMPLE_MS 100
#define IR_ARC_FAST     55
#define IR_ARC_SLOW     22
#define ULTRA_BACK_MS   400
#define ULTRA_TURN_MS   500
#define IR_BOTH_BACK_MS 500    /* 双侧红外都挡：后退（bz.c 的 BACK_MS） */
#define IR_BOTH_TURN_MS 450    /* 双侧红外都挡：转向（bz.c 的 PIVOT_MS） */
#define HOLD_MS         600    /* 避障结束后的直行缓冲 */

/* ---- 起步助跑 ----
 * 四轮两两并联：静止起步时部分轮子会因为静摩擦/分流而晚点转起来。
 * 每次从静止或换向时，先给 KICK_MS 的满占空比把轮子“顶”转，再回落到设定速度。
 */
#define KICK_MS         80
#define KICK_PWM        100

/* ---- 遥测 ---- */
#define TELEMETRY_MS    100     /* 每 100ms 向已连接的客户端上报一行 */

/* ---- 循迹参数（取自 trace/xj1.c） ---- */
#define XJ_GO           35
#define XJ_TURN         50
#define XJ_BACK         35
#define XJ_REVERSE_LOCK 200
#define XJ_CROSS_HOLD   500
#define XJ_GENTLE_WAIT  400
#define XJ_SEG1        1900
#define XJ_SEG2        2500
#define XJ_SEG3        3500
#define XJ_GIVE_UP     4200
#define XJ_CORNER_CONF  250
#define XJ_TURN_FLIP      1

enum motion {
    STOPPED, FORWARD, BACK, LEFT, RIGHT, FORWARD_LEFT, FORWARD_RIGHT,
    BACK_LEFT, BACK_RIGHT, TURN_ROUND, PIVOT_LEFT, PIVOT_RIGHT, HOLD, RESUME,
    START_XUNJI, SET_SPEED, SET_XJ_GO, SET_XJ_TURN, SET_XJ_BACK,
    AVOID_ON, AVOID_OFF, INVALID
};

/* Signed PWM: A is the left side and B is the right side. */
static const struct { const char *name; int a, b; } drive[] = {
    [STOPPED] = {"stop", 0, 0},
    [FORWARD] = {"forward", SPEED, SPEED}, [BACK] = {"back", -SPEED, -SPEED},
    [LEFT] = {"left", -SPEED, SPEED}, [RIGHT] = {"right", SPEED, -SPEED},
    [FORWARD_LEFT] = {"forward-left", 30, SPEED}, [FORWARD_RIGHT] = {"forward-right", SPEED, 30},
    [BACK_LEFT] = {"back-left", -30, -SPEED}, [BACK_RIGHT] = {"back-right", -SPEED, -30},
    [TURN_ROUND] = {"turn-round", 30, -30},
    [PIVOT_LEFT] = {"pivot-left", 0, SPEED}, [PIVOT_RIGHT] = {"pivot-right", SPEED, 0},
    [HOLD] = {"hold", 0, 0}, [RESUME] = {"resume", 0, 0},
    [START_XUNJI] = {"xunji", 0, 0}, [SET_SPEED] = {"speed", 0, 0},
    [SET_XJ_GO] = {"xj-go", 0, 0}, [SET_XJ_TURN] = {"xj-turn", 0, 0},
    [SET_XJ_BACK] = {"xj-back", 0, 0},
    [AVOID_ON] = {"avoid-on", 0, 0}, [AVOID_OFF] = {"avoid-off", 0, 0}
};

static int top_speed = SPEED;

static int scale_pwm(int base)
{
    int magnitude = (abs(base) * top_speed + SPEED / 2) / SPEED;
    if (magnitude > PWM_RANGE)
        magnitude = PWM_RANGE;
    return base < 0 ? -magnitude : magnitude;
}

struct controller {
    int fd;
    unsigned int frame_bytes;
    int64_t deadline;
    enum motion motion;
    enum motion binary_motion;
    bool dry_run;
    bool legacy_binary;
    bool held;
    bool speed_frame;
    int speed_digits;
    int speed_value;
    unsigned char speed_key;      /* 'V' 全局 / 'g' 't' 'b' 循迹 */
    int64_t kick_until;           /* 起步助跑结束时刻 */
};

static volatile sig_atomic_t exit_requested;
#ifdef __linux__
static int trace_fd = -1;
#endif

static void trace(const char *message)
{
#ifdef __linux__
    if (trace_fd != -1) {
        char line[96];
        int length = snprintf(line, sizeof line, "%s\n", message);
        if (length > 0 && (size_t)length < sizeof line)
            (void)write(trace_fd, line, (size_t)length);
    }
#else
    puts(message);
#endif
}

static void request_exit(int signal_number)
{
    (void)signal_number;
    exit_requested = 1;
}

static int install_exit_handlers(void)
{
    struct sigaction action = {0};
    action.sa_handler = request_exit;
    sigemptyset(&action.sa_mask);
    if (sigaction(SIGINT, &action, NULL) == -1 ||
        sigaction(SIGTERM, &action, NULL) == -1 ||
        sigaction(SIGHUP, &action, NULL) == -1)
        return -1;
#ifdef __linux__
    action.sa_handler = SIG_IGN;
    if (sigaction(SIGPIPE, &action, NULL) == -1)
        return -1;
#endif
    return 0;
}

static int init_motors(bool dry_run)
{
    if (dry_run)
        return 0;
#ifdef WIFI_NO_GPIO
    fprintf(stderr, "This build requires --dry-run\n");
    return -1;
#else
    if (wiringPiSetup() != 0) {
        fprintf(stderr, "wiringPiSetup failed\n");
        return -1;
    }
    const int pins[] = {AIN1, AIN2, BIN1, BIN2, PWMA, PWMB};
    for (size_t index = 0; index < sizeof pins / sizeof pins[0]; ++index) {
        pinMode(pins[index], OUTPUT);
        digitalWrite(pins[index], LOW);
    }
    pinMode(SENSOR_L, INPUT);
    pinMode(SENSOR_C, INPUT);
    pinMode(SENSOR_R, INPUT);
    pinMode(IR_L, INPUT);
    pinMode(IR_R, INPUT);
    pinMode(TRIG, OUTPUT);
    pinMode(ECHO, INPUT);
    digitalWrite(TRIG, LOW);

    if (softPwmCreate(PWMA, 0, PWM_RANGE) != 0) {
        fprintf(stderr, "softPwmCreate failed on PWMA\n");
        return -1;
    }
    if (softPwmCreate(PWMB, 0, PWM_RANGE) != 0) {
        softPwmStop(PWMA);
        fprintf(stderr, "softPwmCreate failed on PWMB\n");
        return -1;
    }
    return 0;
#endif
}

static void set_motors(bool dry_run, enum motion motion)
{
#ifdef WIFI_NO_GPIO
    (void)dry_run;
    (void)motion;
#else
    if (dry_run)
        return;

    softPwmWrite(PWMA, 0);
    softPwmWrite(PWMB, 0);
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    if (motion == STOPPED)
        return;

    int a = scale_pwm(drive[motion].a), b = scale_pwm(drive[motion].b);
    if (a != 0)
        digitalWrite(a > 0 ? AIN1 : AIN2, HIGH);
    if (b != 0)
        digitalWrite(b > 0 ? BIN1 : BIN2, HIGH);
    softPwmWrite(PWMA, abs(a));
    softPwmWrite(PWMB, abs(b));
#endif
}

/* 起步助跑：方向与 set_motors 相同，但非零轮给到 KICK_PWM，顶过静摩擦 */
static void set_motors_kick(bool dry_run, enum motion motion)
{
#ifdef WIFI_NO_GPIO
    (void)dry_run;
    (void)motion;
#else
    if (dry_run)
        return;

    softPwmWrite(PWMA, 0);
    softPwmWrite(PWMB, 0);
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    if (motion == STOPPED)
        return;

    int a = drive[motion].a, b = drive[motion].b;
    if (a != 0)
        digitalWrite(a > 0 ? AIN1 : AIN2, HIGH);
    if (b != 0)
        digitalWrite(b > 0 ? BIN1 : BIN2, HIGH);
    softPwmWrite(PWMA, a != 0 ? KICK_PWM : 0);
    softPwmWrite(PWMB, b != 0 ? KICK_PWM : 0);
#endif
}

/* 只更新占空比：不重写方向脚、不先清零，调速时无顿挫 */
static void apply_speed_pwm(bool dry_run, enum motion motion)
{
#ifdef WIFI_NO_GPIO
    (void)dry_run; (void)motion;
#else
    if (dry_run || motion == STOPPED)
        return;
    int a = scale_pwm(drive[motion].a), b = scale_pwm(drive[motion].b);
    softPwmWrite(PWMA, abs(a));
    softPwmWrite(PWMB, abs(b));
#endif
}

/* 只在真正起步/反向时给助跑；前进↔斜前进等同向切换不助跑 */
static int kick_needed(enum motion old, enum motion new)
{
    if (old == STOPPED)
        return 1;
    if (old == new)
        return 0;
    if (drive[old].a != 0 && drive[new].a != 0 &&
        (drive[old].a > 0) != (drive[new].a > 0))
        return 1;
    if (drive[old].b != 0 && drive[new].b != 0 &&
        (drive[old].b > 0) != (drive[new].b > 0))
        return 1;
    return 0;
}

/* 换方向但不助跑时：直接写新方向脚与占空比，不先清零，避免切换瞬间顿一下 */
static void set_motors_glide(bool dry_run, enum motion motion)
{
#ifdef WIFI_NO_GPIO
    (void)dry_run; (void)motion;
#else
    if (dry_run)
        return;
    int a = scale_pwm(drive[motion].a), b = scale_pwm(drive[motion].b);
    digitalWrite(AIN1, a > 0 ? HIGH : LOW);
    digitalWrite(AIN2, a < 0 ? HIGH : LOW);
    digitalWrite(BIN1, b > 0 ? HIGH : LOW);
    digitalWrite(BIN2, b < 0 ? HIGH : LOW);
    softPwmWrite(PWMA, abs(a));
    softPwmWrite(PWMB, abs(b));
#endif
}

/* 直接按有符号速度驱动两路（安全层 / 循迹用） */
static void set_signed(bool dry_run, int a, int b)
{
#ifdef WIFI_NO_GPIO
    (void)dry_run; (void)a; (void)b;
#else
    if (dry_run)
        return;

    a = scale_pwm(a);
    b = scale_pwm(b);

    softPwmWrite(PWMA, 0);
    softPwmWrite(PWMB, 0);
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);

    if (a != 0)
        digitalWrite(a > 0 ? AIN1 : AIN2, HIGH);
    if (b != 0)
        digitalWrite(b > 0 ? BIN1 : BIN2, HIGH);
    softPwmWrite(PWMA, abs(a));
    softPwmWrite(PWMB, abs(b));
#endif
}

/* 绝对占空比版本：循迹用，速度来自网页按模式卡片，不再乘全局 top_speed 缩放 */
static void set_signed_abs(bool dry_run, int a, int b)
{
#ifdef WIFI_NO_GPIO
    (void)dry_run; (void)a; (void)b;
#else
    if (dry_run)
        return;
    if (a > PWM_RANGE)  a = PWM_RANGE;
    if (a < -PWM_RANGE) a = -PWM_RANGE;
    if (b > PWM_RANGE)  b = PWM_RANGE;
    if (b < -PWM_RANGE) b = -PWM_RANGE;

    softPwmWrite(PWMA, 0);
    softPwmWrite(PWMB, 0);
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);

    if (a != 0)
        digitalWrite(a > 0 ? AIN1 : AIN2, HIGH);
    if (b != 0)
        digitalWrite(b > 0 ? BIN1 : BIN2, HIGH);
    softPwmWrite(PWMA, abs(a));
    softPwmWrite(PWMB, abs(b));
#endif
}

static bool in_xunji;
static void avoid_reset(void);
static void xunji_reset(void);

static void stop_motors(struct controller *control, const char *reason)
{
    set_motors(control->dry_run, STOPPED);
    control->motion = STOPPED;
    control->deadline = 0;
    control->kick_until = 0;
    char message[48];
    snprintf(message, sizeof message, "stop (%s)", reason);
    trace(message);
}

static void disconnect_client(struct controller *control, const char *reason)
{
    control->held = false;
    control->speed_frame = false;
    control->speed_digits = 0;
    control->speed_value = 0;
    stop_motors(control, reason);
    close(control->fd);
    control->fd = -1;
    control->frame_bytes = 0;
    in_xunji = false;
}

static enum motion ascii_command(unsigned char byte)
{
    switch (byte) {
    case 'A': return FORWARD;
    case 'B': return BACK;
    case 'C': return LEFT;
    case 'D': return RIGHT;
    case 'M': return FORWARD_LEFT;
    case 'N': return FORWARD_RIGHT;
    case 'O': return BACK_LEFT;
    case 'P': return BACK_RIGHT;
    case 'Q': return TURN_ROUND;
    case 'S': return PIVOT_LEFT;
    case 'T': return PIVOT_RIGHT;
    case 'X': return START_XUNJI;   /* 进入内建循迹模式 */
    case 'Z': return HOLD;
    case 'Y': return RESUME;
    case 'W': return AVOID_ON;   /* 开启安全层避障 */
    case 'R': return AVOID_OFF;  /* 关闭安全层避障 */
    case 'E':
    case 'F':
    case 'G': case 'H': case 'I': case 'J': case 'K': case 'L':
        return STOPPED;
    default: return INVALID;
    }
}

static enum motion read_command_byte(struct controller *control, unsigned char byte,
                                     bool *complete)
{
    unsigned int offset = control->frame_bytes++;
    *complete = false;
    if (control->legacy_binary) {
        if (offset == 2 && byte != 0)
            return INVALID;
        if (offset == 3) {
            if (byte > RIGHT)
                return INVALID;
            control->binary_motion = (enum motion)byte;
        }
        if (offset < 5)
            return STOPPED;
        *complete = true;
        return control->binary_motion;
    }

    if (control->speed_frame) {
        if (byte < '0' || byte > '9')
            return INVALID;
        control->speed_value = control->speed_value * 10 + (byte - '0');
        if (++control->speed_digits == 3) {
            control->speed_frame = false;
            *complete = true;
            switch (control->speed_key) {
            case 'V': return SET_SPEED;
            case 'g': return SET_XJ_GO;
            case 't': return SET_XJ_TURN;
            case 'b': return SET_XJ_BACK;
            default:  return SET_SPEED;
            }
        }
        return STOPPED;
    }

    static const unsigned char prefix[] = {'O', 'N'};
    if (offset < sizeof prefix)
        return byte == prefix[offset] ? STOPPED : INVALID;
    if (offset == 2 && (byte == 'V' || byte == 'g' || byte == 't' || byte == 'b')) {
        control->speed_frame = true;
        control->speed_digits = 0;
        control->speed_value = 0;
        control->speed_key = byte;
        return STOPPED;
    }
    *complete = true;
    return ascii_command(byte);
}

static void hold_motors(struct controller *control)
{
    set_motors(control->dry_run, STOPPED);
#ifndef WIFI_NO_GPIO
    if (!control->dry_run) {
        softPwmStop(PWMA);
        softPwmStop(PWMB);
    }
#endif
    control->motion = STOPPED;
    control->deadline = 0;
    control->kick_until = 0;
    control->held = true;
    in_xunji = false;        /* 子进程接管：退出内建循迹与避障流程 */
    xunji_reset();
    avoid_reset();
    trace("hold (external mode)");
}

static void release_motors(struct controller *control)
{
    control->held = false;
#ifndef WIFI_NO_GPIO
    if (!control->dry_run) {
        if (softPwmCreate(PWMA, 0, PWM_RANGE) != 0)
            trace("softPwmCreate failed on PWMA");
        if (softPwmCreate(PWMB, 0, PWM_RANGE) != 0)
            trace("softPwmCreate failed on PWMB");
    }
#endif
    stop_motors(control, "resume");
    in_xunji = false;
    xunji_reset();
    avoid_reset();
}

/* ============================================================
 * 安全层：超声波 + 红外，任何运动模式下都生效
 * ============================================================ */

enum {
    AV_NONE = 0,
    AV_STOP1,   /* 停车 100ms */
    AV_BACK,    /* 后退 400ms */
    AV_STOP2,   /* 停车 100ms */
    AV_TURN,    /* 转向 500ms */
    AV_HOLD     /* 直行缓冲 600ms */
};

static int     avoid_phase = AV_NONE;
static int64_t avoid_until = 0;
static int     avoid_turn_dir = 1;
static int     avoid_cause = 0;       /* 1 = 超声波, 2 = 双侧红外 */
static int     ultra_near = 0;
static int64_t last_ultra = 0;
static int     ir_was_blocked = 0;
static bool    safety_override = false;
static bool    safety_enabled = false;  /* 安全层总开关，ONW/ONR：默认关，控制页「避障控制」开启 */

static float measure_cm(void)
{
#ifdef WIFI_NO_GPIO
    return -1.0f;
#else
    unsigned int rise, deadline;

    digitalWrite(TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG, LOW);

    deadline = micros() + 6000u;
    while (digitalRead(ECHO) == LOW) {
        if ((long)(micros() - deadline) > 0) return -1.0f;
    }
    rise = micros();
    deadline = rise + 30000u;
    while (digitalRead(ECHO) == HIGH) {
        if ((long)(micros() - deadline) > 0) return -1.0f;
    }
    return (float)(micros() - rise) * 0.01745f;
#endif
}

static int ir_mask(void)
{
#ifdef WIFI_NO_GPIO
    return 0;
#else
    int mask = 0;
    if (digitalRead(IR_L) == IR_BLOCKED) mask |= 1;
    if (digitalRead(IR_R) == IR_BLOCKED) mask |= 2;
    return mask;
#endif
}

static int64_t last_telemetry = 0;

/* 向已连接的客户端上报一行遥测：
 *   T,<dist_cm>,<ir_mask>,<lcr>,<mode>,<avoid>,<speed>\n
 *     dist_cm : -1 无有效回波（或子进程占用）
 *     ir_mask : bit0 左, bit1 右
 *     lcr     : bit2 左, bit1 中, bit0 右（1=压黑线）
 *     mode    : 0 手动/空闲, 1 循迹, 2 子进程模式(held)
 *     avoid   : 1 安全层正在接管（避障/缓冲）
 *     speed   : 全局速度 top_speed
 *     safe    : 1 避障安全层开启, 0 关闭
 *     phase   : 避障阶段 0 无 1 停车 2 后退 3 停 4 转向 5 直行缓冲
 */
static void telemetry_tick(struct controller *control, int64_t now)
{
    if (control->fd == -1 || control->dry_run)
        return;
    if (now - last_telemetry < TELEMETRY_MS)
        return;
    last_telemetry = now;

    int lcr = 0;
    if (digitalRead(SENSOR_L) == LINE_BLACK) lcr |= 4;
    if (digitalRead(SENSOR_C) == LINE_BLACK) lcr |= 2;
    if (digitalRead(SENSOR_R) == LINE_BLACK) lcr |= 1;

    int ir = ir_mask();
    int dist = -1;
    if (!control->held) {
        float d = measure_cm();
        if (d > 0.0f) dist = (int)(d + 0.5f);
    }
    int mode = in_xunji ? 1 : (control->held ? 2 : 0);
    int avoid = (avoid_phase != AV_NONE || safety_override) ? 1 : 0;

    char line[112];
    int n = snprintf(line, sizeof line, "T,%d,%d,%d,%d,%d,%d,%d,%d\n",
                     dist, ir, lcr, mode, avoid, top_speed, safety_enabled ? 1 : 0,
                     (int)avoid_phase);
    if (n > 0 && n < (int)sizeof line)
        (void)send(control->fd, line, (size_t)n, MSG_DONTWAIT | MSG_NOSIGNAL);
}

static void avoid_reset(void)
{
    avoid_phase = AV_NONE;
    avoid_until = 0;
    avoid_cause = 0;
    ir_was_blocked = 0;
    ultra_near = 0;
    last_ultra = 0;
}

static void avoid_begin(struct controller *control, int64_t now, int cause)
{
    control->deadline = 0;
    control->motion = STOPPED;
    set_signed(control->dry_run, 0, 0);
    avoid_cause = cause;
    avoid_phase = AV_STOP1;
    avoid_until = now + 100;
}

/* 返回 true 表示安全层本拍接管了车轮 */
static bool safety_tick(struct controller *control, int64_t now)
{
    int mask;
    float d;

    if (control->dry_run || control->held)
        return false;
    if (!safety_enabled)
        return false;

    if (!in_xunji && control->deadline == 0 && avoid_phase == AV_NONE && !ir_was_blocked)
        return false;

    if (now - last_ultra >= ULTRA_SAMPLE_MS) {
        d = measure_cm();
        if (d > 0.0f && d < ULTRA_STOP_CM)          ultra_near = 1;
        else if (d < 0.0f || d > ULTRA_CLEAR_CM)    ultra_near = 0;
        last_ultra = now;
    }

    mask = ir_mask();

    if (avoid_phase == AV_NONE) {
        if (ultra_near) {
            avoid_begin(control, now, 1);
            return true;
        }
        /* 两侧红外同时被挡：停车 → 后退 → 转向（等同 bz.c 的 escape_both） */
        if (mask == 3) {
            avoid_begin(control, now, 2);
            return true;
        }
        if (mask) {
            control->deadline = 0;
            control->motion = STOPPED;
            if (mask & 1)      set_signed(control->dry_run, IR_ARC_SLOW, IR_ARC_FAST);
            else if (mask & 2) set_signed(control->dry_run, IR_ARC_FAST, IR_ARC_SLOW);
            ir_was_blocked = 1;
            return true;
        }
        if (ir_was_blocked) {
            ir_was_blocked = 0;
            avoid_phase = AV_HOLD;
            avoid_until = now + HOLD_MS;
            control->deadline = 0;
            set_signed(control->dry_run, IR_ARC_SLOW + 18, IR_ARC_SLOW + 18);
            return true;
        }
        return false;
    }

    if (ultra_near && avoid_phase == AV_HOLD) {
        avoid_begin(control, now, 1);
        return true;
    }
    /* 缓冲期间红外再次被挡：两侧都挡就重新后退转向，单侧就回到弧线让位 */
    if (avoid_phase == AV_HOLD && mask) {
        if (mask == 3) {
            avoid_begin(control, now, 2);
            return true;
        }
        avoid_phase = AV_NONE;
        if (mask & 1)      set_signed(control->dry_run, IR_ARC_SLOW, IR_ARC_FAST);
        else               set_signed(control->dry_run, IR_ARC_FAST, IR_ARC_SLOW);
        ir_was_blocked = 1;
        return true;
    }
    if (now < avoid_until)
        return true;

    switch (avoid_phase) {
    case AV_STOP1:
        set_signed(control->dry_run, -XJ_BACK, -XJ_BACK);
        avoid_phase = AV_BACK;
        avoid_until = now + (avoid_cause == 2 ? IR_BOTH_BACK_MS : ULTRA_BACK_MS);
        break;
    case AV_BACK:
        set_signed(control->dry_run, 0, 0);
        avoid_phase = AV_STOP2;
        avoid_until = now + 100;
        break;
    case AV_STOP2:
        if (mask == 3)      avoid_turn_dir = -avoid_turn_dir;   /* 两侧都挡：交替方向脱困 */
        else if (mask & 1)  avoid_turn_dir = +1;
        else                avoid_turn_dir = -1;
        if (avoid_turn_dir > 0) set_signed(control->dry_run,  XJ_TURN, -XJ_TURN);
        else                    set_signed(control->dry_run, -XJ_TURN,  XJ_TURN);
        avoid_phase = AV_TURN;
        avoid_until = now + (avoid_cause == 2 ? IR_BOTH_TURN_MS : ULTRA_TURN_MS);
        break;
    case AV_TURN:
        set_signed(control->dry_run, IR_ARC_SLOW + 18, IR_ARC_SLOW + 18);
        avoid_phase = AV_HOLD;
        avoid_until = now + HOLD_MS;
        break;
    case AV_HOLD:
        avoid_phase = AV_NONE;
        avoid_until = 0;
        stop_motors(control, "avoid done");
        return false;
    default:
        avoid_phase = AV_NONE;
        break;
    }

    return true;
}

/* ============================================================
 * 内建循迹（逻辑取自 trace/xj1.c）
 * ============================================================ */
static int xj_go_speed = XJ_GO;
static int xj_turn_speed = XJ_TURN;
static int xj_back_speed = XJ_BACK;
static int xj_last_turn = -1;
static int xj_lost_dir = -1;
static int xj_corner_loss = 0;
static unsigned int xj_lost_at = 0;
static unsigned int xj_cross_until = 0;
static int xj_cur_dir = 0;
static unsigned int xj_dir_at = 0;

static void xunji_reset(void)
{
    xj_last_turn = -1;
    xj_lost_dir = -1;
    xj_corner_loss = 0;
    xj_lost_at = 0;
    xj_cross_until = 0;
    xj_cur_dir = 0;
    xj_dir_at = 0;
}

static void xj_go(struct controller *control)
{
    if (xj_cur_dir != 0) { xj_cur_dir = 0; xj_dir_at = millis(); }
    set_signed_abs(control->dry_run, xj_go_speed, xj_go_speed);
}

static void xj_turn(struct controller *control, int dir)
{
    unsigned int now = millis();
    int ld, rd;

    if (xj_cur_dir != 0 && dir != xj_cur_dir && (now - xj_dir_at) < XJ_REVERSE_LOCK)
        dir = xj_cur_dir;

    if (dir != xj_cur_dir) { xj_cur_dir = dir; xj_dir_at = now; }

#if XJ_TURN_FLIP
    ld = -dir;
    rd = dir;
#else
    ld = dir;
    rd = -dir;
#endif
    set_signed_abs(control->dry_run, ld * xj_turn_speed, rd * xj_turn_speed);
}

static void xj_back(struct controller *control)
{
    xj_cur_dir = 0;
    xj_dir_at = millis();
    set_signed_abs(control->dry_run, -xj_back_speed, -xj_back_speed);
}

static bool xunji_tick(struct controller *control, unsigned int now)
{
    int l, c, r;

    if (!in_xunji || control->dry_run || control->held)
        return false;

    l = digitalRead(SENSOR_L);
    c = digitalRead(SENSOR_C);
    r = digitalRead(SENSOR_R);

    if (l == LINE_BLACK || c == LINE_BLACK || r == LINE_BLACK) {
        xj_lost_at = 0;

        if (l == LINE_BLACK && r == LINE_WHITE)      xj_last_turn = -1;
        else if (r == LINE_BLACK && l == LINE_WHITE) xj_last_turn = +1;

        if (l == LINE_BLACK && r == LINE_BLACK)
            xj_cross_until = now + XJ_CROSS_HOLD;

        if (xj_cross_until != 0 && (int)(now - xj_cross_until) < 0) {
            xj_go(control);
            return true;
        }

        if (c == LINE_BLACK) {
            if (l == LINE_BLACK && r == LINE_WHITE)       xj_turn(control, -1);
            else if (l == LINE_WHITE && r == LINE_BLACK)  xj_turn(control, +1);
            else                                          xj_go(control);
        }
        else if (l == LINE_BLACK) xj_turn(control, -1);
        else                      xj_turn(control, +1);

        return true;
    }

    if (xj_lost_at == 0) {
        xj_lost_at = now;
        xj_lost_dir = (xj_cur_dir != 0) ? xj_cur_dir : xj_last_turn;
        xj_corner_loss = (xj_cur_dir != 0) &&
                         ((now - xj_dir_at) >= XJ_CORNER_CONF);
    }

    {
        unsigned int el = now - xj_lost_at;

        if (el >= XJ_GIVE_UP) {
            stop_motors(control, "xunji lost");
            in_xunji = false;
            return true;
        }

        if (!xj_corner_loss && el < XJ_GENTLE_WAIT) xj_go(control);
        else if (el < XJ_SEG1)                      xj_turn(control, xj_lost_dir);
        else if (el < XJ_SEG2)                      xj_back(control);
        else if (el < XJ_SEG3)                      xj_turn(control, xj_lost_dir);
        else                                        xj_turn(control, -xj_lost_dir);
    }
    return true;
}

/* ============================================================
 * 命令处理
 * ============================================================ */

static bool process_bytes(struct controller *control, const unsigned char *data,
                          size_t length, int64_t now)
{
    for (size_t index = 0; index < length && !exit_requested; ++index) {
        bool complete;
        enum motion motion = read_command_byte(control, data[index], &complete);
        if (motion == INVALID)
            return false;
        if (!complete) {
            if (!control->held && control->deadline == 0)
                control->deadline = now + COMMAND_TIMEOUT_MS;
            continue;
        }

        control->frame_bytes = 0;
        if (motion == HOLD) {
            hold_motors(control);
            continue;
        }
        if (motion == RESUME) {
            release_motors(control);
            continue;
        }
        if (motion == START_XUNJI) {
            if (!control->held) {
                avoid_reset();
                xunji_reset();
                in_xunji = true;
                control->deadline = 0;
                control->motion = STOPPED;
                set_signed(control->dry_run, 0, 0);
                trace("mode xunji");
            }
            continue;
        }
        if (motion == SET_SPEED) {
            int value = control->speed_value;
            if (value < 20)
                value = 20;
            if (value > 100)
                value = 100;
            top_speed = value;
            if (!control->held && control->motion != STOPPED)
                apply_speed_pwm(control->dry_run, control->motion);
            char message[32];
            snprintf(message, sizeof message, "speed %d", value);
            trace(message);
            continue;
        }
        if (motion == SET_XJ_GO || motion == SET_XJ_TURN || motion == SET_XJ_BACK) {
            int value = control->speed_value;
            if (value < 0)   value = 0;
            if (value > 100) value = 100;
            if (motion == SET_XJ_GO)        xj_go_speed = value;
            else if (motion == SET_XJ_TURN) xj_turn_speed = value;
            else                            xj_back_speed = value;
            continue;
        }
        if (motion == AVOID_ON || motion == AVOID_OFF) {
            safety_enabled = (motion == AVOID_ON);
            if (!safety_enabled) {
                avoid_reset();
                safety_override = false;
            }
            trace(safety_enabled ? "avoid on" : "avoid off");
            continue;
        }
        if (control->held) {
            control->deadline = 0;
            continue;
        }
        if (motion == STOPPED) {
            in_xunji = false;
            xunji_reset();
            avoid_reset();
            stop_motors(control, "command");
            continue;
        }
        /* 避障接管期间：方向键丢弃（dry-run 不读传感器） */
        if (!control->dry_run && (avoid_phase != AV_NONE || ir_mask() != 0)) {
            control->deadline = 0;
            continue;
        }
        /* 循迹模式下按方向键：立刻退出循迹，进入手动 */
        if (in_xunji) {
            in_xunji = false;
            xunji_reset();
            trace("xunji -> manual");
        }
        if (control->motion != motion) {
            if (kick_needed(control->motion, motion)) {
                /* 起步/反向先给 KICK_MS 的满占空比，顶过静摩擦再回落 */
                set_motors_kick(control->dry_run, motion);
                control->kick_until = now + KICK_MS;
            } else {
                set_motors_glide(control->dry_run, motion);
                control->kick_until = 0;
            }
            control->motion = motion;
            trace(drive[motion].name);
        }
        control->deadline = now + COMMAND_TIMEOUT_MS;
    }
    return true;
}

static int open_listener(unsigned int port, bool local_only)
{
    const struct sockaddr_in address = {
        .sin_family = AF_INET,
        .sin_addr.s_addr = htonl(local_only ? INADDR_LOOPBACK : INADDR_ANY),
        .sin_port = htons(port)
    };
    const int reuse = 1;
    int socket_type = SOCK_STREAM;
#ifdef SOCK_NONBLOCK
    socket_type |= SOCK_NONBLOCK;
#endif
    int fd = socket(AF_INET, socket_type, 0);
    if (fd == -1) {
        perror("socket");
        return -1;
    }
    if (setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof reuse) == -1 ||
        bind(fd, (const struct sockaddr *)&address, sizeof address) == -1 ||
        listen(fd, 8) == -1) {
        perror("setup listener");
        close(fd);
        return -1;
    }
    return fd;
}

static const char *serve(int listener, struct controller *control)
{
    short client_events = POLLIN;
    short disconnect_events = POLLERR | POLLHUP | POLLNVAL;
#ifdef POLLRDHUP
    client_events |= POLLRDHUP;
    disconnect_events |= POLLRDHUP;
#endif

    while (!exit_requested) {
        struct pollfd sockets[] = {
            {.fd = listener, .events = POLLIN},
            {.fd = control->fd, .events = client_events}
        };
        if (poll(sockets, 2, POLL_INTERVAL_MS) == -1) {
            if (errno == EINTR)
                continue;
            return "poll failed";
        }
        if (exit_requested)
            break;

        struct timespec time;
        if (clock_gettime(CLOCK_MONOTONIC, &time) == -1)
            return "clock_gettime failed";
        int64_t now = (int64_t)time.tv_sec * 1000 + time.tv_nsec / 1000000;

        if (control->fd != -1 && (sockets[1].revents & disconnect_events)) {
            disconnect_client(control, "disconnect");
        } else if (control->deadline != 0 && now >= control->deadline) {
            if (control->frame_bytes != 0)
                disconnect_client(control, "timeout");
            else
                stop_motors(control, "timeout");
        }

        /* 起步助跑结束：回落到设定占空比 */
        if (control->kick_until != 0 && now >= control->kick_until) {
            control->kick_until = 0;
            if (!control->held && control->motion != STOPPED)
                set_motors(control->dry_run, control->motion);
        }

        if (control->fd != -1 && (sockets[1].revents & POLLIN)) {
            unsigned char data[512];
            ssize_t length = recv(control->fd, data, sizeof data, MSG_DONTWAIT);
            if (length == 0) {
                disconnect_client(control, "disconnect");
            } else if (length < 0) {
                if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK)
                    disconnect_client(control, "disconnect");
            } else if (!process_bytes(control, data, (size_t)length, now)) {
                disconnect_client(control, "invalid");
            }
        }

        /* 每拍：安全层 → 循迹 */
        safety_override = safety_tick(control, now);
        if (!safety_override)
            xunji_tick(control, (unsigned int)now);
        telemetry_tick(control, now);

        if (sockets[0].revents & (POLLERR | POLLHUP | POLLNVAL))
            return "listener failed";
        if (sockets[0].revents & POLLIN) {
            int client = accept(listener, NULL, NULL);
            if (client == -1) {
                if (errno == EINTR || errno == ECONNABORTED ||
                    errno == EAGAIN || errno == EWOULDBLOCK)
                    continue;
                return "accept failed";
            }
            if (control->fd == -1) {
                control->fd = client;
                last_telemetry = 0;   /* 新客户端：立即发一帧遥测 */
            } else {
                close(client);
                trace("client rejected (controller already connected)");
            }
        }
    }
    return NULL;
}

int main(int argc, char **argv)
{
    struct controller control = {.fd = -1};
    bool local_only = false;
    int index = 1;
    for (; index < argc - 1; ++index) {
        if (strcmp(argv[index], "--dry-run") == 0)
            control.dry_run = true;
        else if (strcmp(argv[index], "--legacy-binary") == 0)
            control.legacy_binary = true;
        else if (strcmp(argv[index], "--local-only") == 0)
            local_only = true;
        else
            break;
    }
    const char *port_arg = index == argc - 1 ? argv[index] : "";
    char *end;
    long port = strtol(port_arg, &end, 10);
    if (*port_arg == '\0' || *end != '\0' || port < 1 || port > 65535) {
        fprintf(stderr, "Usage: %s [--dry-run] [--legacy-binary] [--local-only] PORT\n", argv[0]);
        return EXIT_FAILURE;
    }

    setvbuf(stdout, NULL, _IOLBF, 0);
    if (install_exit_handlers() == -1) {
        perror("sigaction");
        return EXIT_FAILURE;
    }

    int listener = open_listener((unsigned int)port, local_only);
    if (listener == -1)
        return EXIT_FAILURE;
    if (init_motors(control.dry_run) == -1) {
        close(listener);
        return EXIT_FAILURE;
    }

#ifdef __linux__
    trace_fd = open("/proc/self/fd/1", O_WRONLY | O_NONBLOCK | O_APPEND | O_CLOEXEC | O_NOCTTY);
#endif
    stop_motors(&control, "startup");
    char message[80];
    snprintf(message, sizeof message, "listening on %ld/TCP (%s, %s)",
             port, control.dry_run ? "dry-run" : "GPIO",
             control.legacy_binary ? "legacy binary" : "ASCII");
    trace(message);
    const char *error = serve(listener, &control);

    stop_motors(&control, "exit");
#ifndef WIFI_NO_GPIO
    if (!control.dry_run) {
        softPwmStop(PWMA);
        softPwmStop(PWMB);
    }
#endif
    if (control.fd != -1)
        close(control.fd);
    close(listener);
#ifdef __linux__
    if (trace_fd != -1)
        close(trace_fd);
#endif
    if (error != NULL) {
        fprintf(stderr, "%s\n", error);
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
