#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <lirc/lirc_client.h>
#include <softPwm.h>
#include <wiringPi.h>

/* WiringPi numbering, same motor wiring as csbbz_music.c. */
enum { PWM_A = 1, AIN1 = 3, AIN2 = 2, PWM_B = 4, BIN1 = 6, BIN2 = 5 };
enum { PWM_RANGE = 100, MOTOR_SPEED = 50 };

enum motion { STOP, FORWARD, REVERSE, LEFT, RIGHT };

static const char *const motion_names[] = {
    "STOP", "FORWARD", "REVERSE", "LEFT", "RIGHT"
};

static volatile sig_atomic_t stop_requested;

static void request_stop(int signo)
{
    (void)signo;
    stop_requested = 1;
}

static void stop_motors(void)
{
    softPwmWrite(PWM_A, 0);
    softPwmWrite(PWM_B, 0);
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
}

static bool init_motors(void)
{
    if (wiringPiSetup() == -1) {
        return false;
    }

    const int pins[] = { PWM_A, PWM_B, AIN1, AIN2, BIN1, BIN2 };
    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
        pinMode(pins[i], OUTPUT);
        digitalWrite(pins[i], LOW);
    }

    if (softPwmCreate(PWM_A, 0, PWM_RANGE) != 0) {
        return false;
    }
    if (softPwmCreate(PWM_B, 0, PWM_RANGE) != 0) {
        softPwmStop(PWM_A);
        return false;
    }
    return true;
}

static void change_motion(enum motion next, enum motion *current, bool drive)
{
    if (next == *current) {
        return;
    }
    if (drive) {
        stop_motors();
        if (next != STOP && *current != STOP) {
            delay(20);  /* Allow PWM to settle before changing polarity. */
        }
        if (next != STOP && !stop_requested) {
            const bool a_forward = next == FORWARD || next == RIGHT;
            const bool b_forward = next == FORWARD || next == LEFT;
            digitalWrite(AIN1, a_forward ? HIGH : LOW);
            digitalWrite(AIN2, a_forward ? LOW : HIGH);
            digitalWrite(BIN1, b_forward ? HIGH : LOW);
            digitalWrite(BIN2, b_forward ? LOW : HIGH);
            softPwmWrite(PWM_A, MOTOR_SPEED);
            softPwmWrite(PWM_B, MOTOR_SPEED);
        }
    }
    *current = stop_requested ? STOP : next;
    if (!drive) {
        puts(motion_names[*current]);
    } else {
        printf("执行动作: %s\n", motion_names[*current]);
    }
}

static void handle_code(const char *code, enum motion *current, bool drive)
{
    unsigned int repeat;
    char key[64];
    char remote[64];
    
    // 解析 LIRC 数据
    if (sscanf(code, "%*16[0123456789abcdefABCDEF] %x %63s %63s",
               &repeat, key, remote) != 3) {
        return;
    }
    
    // 【关键】只响应单次点击（repeat == 0），忽略长按产生的重复信号
    if (repeat != 0) {
        return;
    }

    if (strcmp(remote, "cherry5_car") != 0) {
        return;
    }

    enum motion next = STOP;

    // 匹配方向键
    if (strstr(key, "KEY_UP") != NULL) next = FORWARD;
    else if (strstr(key, "KEY_DOWN") != NULL) next = REVERSE;
    else if (strstr(key, "KEY_LEFT") != NULL) next = LEFT;
    else if (strstr(key, "KEY_RIGHT") != NULL) next = RIGHT;
    // 备用强制停止键（如果你遥控器有 KEY_STOP 或 = 键）
    else if (strstr(key, "KEY_STOP") != NULL || strstr(key, "KEY_EQUAL") != NULL) {
        next = STOP;
    }

    if (next != STOP) {
        if (*current == next) {
            // 【核心逻辑】按下了与当前相同的方向键 -> 切换为停止
            printf("收到相同指令 [%s]，停止运动。\n", key);
            change_motion(STOP, current, drive);
        } else {
            // 按下了不同的方向键 -> 执行新动作
            printf("收到指令 [%s]，开始执行。\n", key);
            change_motion(next, current, drive);
        }
    } else {
        // 强制停止键
        printf("收到停止键，停止运动。\n");
        change_motion(STOP, current, drive);
    }
}

static int control_loop(int fd, bool drive)
{
    struct pollfd input = { .fd = fd, .events = POLLIN };
    enum motion current = STOP;
    int status = EXIT_SUCCESS;

    while (!stop_requested) {
        char *code = NULL;
        if (lirc_nextcode(&code) == -1) {
            change_motion(STOP, &current, drive);
            if (!stop_requested) {
                fputs("LIRC connection closed or unreadable.\n", stderr);
                status = EXIT_FAILURE;
            }
            break;
        }
        if (code != NULL) {
            if (!stop_requested) {
                handle_code(code, &current, drive);
            }
            free(code);
            continue;
        }

        // 阻塞等待新信号（不再需要超时自动停车机制）
        if (poll(&input, 1, -1) == -1 && errno != EINTR) {
            change_motion(STOP, &current, drive);
            perror("poll LIRC socket");
            status = EXIT_FAILURE;
            break;
        }
    }
    change_motion(STOP, &current, drive);
    return status;
}

int main(int argc, char *argv[])
{
    const bool drive = argc == 2 && strcmp(argv[1], "--drive") == 0;
    if (argc != 1 && !drive) {
        fprintf(stderr, "Usage: %s [--drive]\n", argv[0]);
        return EXIT_FAILURE;
    }

    const struct sigaction action = { .sa_handler = request_stop };
    sigaction(SIGINT, &action, NULL);
    sigaction(SIGTERM, &action, NULL);
    sigaction(SIGHUP, &action, NULL);
    sigaction(SIGPIPE, &action, NULL);

    char program[] = "ir_car";
    const int fd = lirc_init(program, 1);
    if (fd == -1) {
        return EXIT_FAILURE;
    }
    const int flags = fcntl(fd, F_GETFL);
    if (flags == -1 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) == -1) {
        perror("Set nonblocking LIRC input");
        lirc_deinit();
        return EXIT_FAILURE;
    }
    if (drive && !init_motors()) {
        fputs("Motor GPIO initialization failed. Check GPIO privileges.\n", stderr);
        lirc_deinit();
        return EXIT_FAILURE;
    }

    setvbuf(stdout, NULL, _IOLBF, 0);
    puts(drive ? "LIRC ready (motor control)" : "LIRC ready (display only)");
    const int status = control_loop(fd, drive);
    if (drive) {
        stop_motors();
        softPwmStop(PWM_A);
        softPwmStop(PWM_B);
    }
    lirc_deinit();
    return status;
}
