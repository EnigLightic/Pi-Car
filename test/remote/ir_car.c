#define _POSIX_C_SOURCE 200809L
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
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

#include <lirc/lirc_client.h>

/* 红外遥控 -> 电机守护进程（TCP 127.0.0.1:2001）
 *
 * 以前 ir_car --drive 自己写电机引脚；现在改成给 task26_motor 发指令，
 * 这样遥控行驶时超声波/红外避障也能生效（避障期间方向键会被丢弃）。
 *
 * 协议（与网页相同）：ONA 前、ONB 后、ONC 左、OND 右、ONE 停。
 * 守护进程 500ms 看门狗，所以连续移动时每 100ms 重发一次。
 */
enum { MOTOR_PORT = 2001, RELEASE_MS = 250, RESEND_MS = 100 };

enum motion { STOP, FORWARD, REVERSE, LEFT, RIGHT };

static const char *const motion_names[] = {
    "STOP", "FORWARD", "REVERSE", "LEFT", "RIGHT"
};
static const char *const motion_commands[] = {
    "ONE", "ONA", "ONB", "ONC", "OND"
};

static const struct key_binding {
    const char *name;
    enum motion motion;
    bool continuous;
} key_bindings[] = {
    { "KEY_STOP", STOP, false },
    { "KEY_UP", FORWARD, false },
    { "KEY_DOWN", REVERSE, false },
    { "KEY_LEFT", LEFT, false },
    { "KEY_RIGHT", RIGHT, false },
    { "KEY_2", FORWARD, true },
    { "KEY_4", LEFT, true },
    { "KEY_6", RIGHT, true },
    { "KEY_8", REVERSE, true },
};

static volatile sig_atomic_t stop_requested;
static int motor_fd = -1;
static unsigned int motor_port = MOTOR_PORT;

static void request_stop(int signo)
{
    (void)signo;
    stop_requested = 1;
}

static int64_t monotonic_ms(void)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (int64_t)now.tv_sec * 1000 + now.tv_nsec / 1000000;
}

static int connect_motor(void)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd == -1) {
        perror("socket");
        return -1;
    }
    struct sockaddr_in address = {
        .sin_family = AF_INET,
        .sin_port = htons((uint16_t)motor_port),
    };
    if (inet_pton(AF_INET, "127.0.0.1", &address.sin_addr) != 1 ||
        connect(fd, (const struct sockaddr *)&address, sizeof address) == -1) {
        fprintf(stderr, "connect 127.0.0.1:%u failed: %s\n",
                motor_port, strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

static void send_motion(enum motion motion)
{
    if (motor_fd == -1)
        return;
    const char *command = motion_commands[motion];
    ssize_t length = send(motor_fd, command, 3, MSG_NOSIGNAL);
    if (length != 3) {
        fprintf(stderr, "motor command failed: %s\n", strerror(errno));
        close(motor_fd);
        motor_fd = -1;
    }
}

static void change_motion(enum motion next, enum motion *current, bool drive)
{
    if (next == *current) {
        return;
    }
    if (drive) {
        send_motion(next);
    }
    *current = stop_requested ? STOP : next;
    if (!drive) {
        puts(motion_names[*current]);
    }
}

static void handle_code(const char *code, enum motion *current,
                        int64_t *deadline, bool drive)
{
    unsigned int repeat;
    char key[64];
    char remote[64];
    if (sscanf(code, "%*16[0123456789abcdefABCDEF] %x %63s %63s",
               &repeat, key, remote) != 3 || strcmp(remote, "cherry5_car") != 0) {
        return;
    }

    for (size_t i = 0; i < sizeof(key_bindings) / sizeof(key_bindings[0]); ++i) {
        const struct key_binding *binding = &key_bindings[i];
        if (strcmp(key, binding->name) != 0) {
            continue;
        }

        if (binding->motion == STOP) {
            change_motion(STOP, current, drive);
            *deadline = 0;
        } else if (repeat == 0) {
            change_motion(binding->motion, current, drive);
            *deadline = binding->continuous ? 0 : monotonic_ms() + RELEASE_MS;
        } else if (!binding->continuous && *deadline != 0 && binding->motion == *current) {
            /* Only repeats of the active short movement extend its deadline. */
            *deadline = monotonic_ms() + RELEASE_MS;
        }
        return;
    }
}

static int control_loop(int fd, bool drive)
{
    struct pollfd input = { .fd = fd, .events = POLLIN };
    enum motion current = STOP;
    int64_t deadline = 0;
    int64_t last_send = 0;
    int status = EXIT_SUCCESS;

    while (!stop_requested) {
        const int64_t now = monotonic_ms();
        /* A zero deadline marks continuous movement or a stopped car. */
        if (deadline != 0 && now >= deadline) {
            change_motion(STOP, &current, drive);
            deadline = 0;
        }
        /* 守护进程 500ms 看门狗：移动中每 100ms 续一次 */
        if (drive && current != STOP && now - last_send >= RESEND_MS) {
            send_motion(current);
            last_send = now;
        }

        /* Drain already-buffered events before waiting for fresh socket data. */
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
                handle_code(code, &current, &deadline, drive);
            }
            free(code);
            continue;
        }

        const int timeout = deadline == 0 ? RELEASE_MS : (int)(deadline - now);
        if (poll(&input, 1, timeout) == -1 && errno != EINTR) {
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
    static char program[] = "ir_car";
    bool drive = false;
    int index = 1;

    for (; index < argc; ++index) {
        if (strcmp(argv[index], "--drive") == 0) {
            drive = true;
        } else if (strcmp(argv[index], "--port") == 0 && index + 1 < argc) {
            motor_port = (unsigned int)atoi(argv[++index]);
        } else {
            fprintf(stderr, "Usage: %s [--drive] [--port N]\n", argv[0]);
            return EXIT_FAILURE;
        }
    }
    if (motor_port < 1 || motor_port > 65535) {
        fprintf(stderr, "bad port\n");
        return EXIT_FAILURE;
    }

    const struct sigaction action = { .sa_handler = request_stop };
    sigaction(SIGINT, &action, NULL);
    sigaction(SIGTERM, &action, NULL);
    sigaction(SIGHUP, &action, NULL);
    sigaction(SIGPIPE, &action, NULL);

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
    if (drive) {
        motor_fd = connect_motor();
        if (motor_fd == -1) {
            /* 没连上电机服务：仍然跑，但只打印（不驱动）。 */
            fprintf(stderr, "motor service unavailable; running display-only\n");
            drive = false;
        }
    }

    setvbuf(stdout, NULL, _IOLBF, 0);
    puts(drive ? "LIRC ready (motor control via TCP)" : "LIRC ready (display only)");
    const int status = control_loop(fd, drive);
    if (motor_fd != -1) {
        send_motion(STOP);
        close(motor_fd);
    }
    lirc_deinit();
    return status;
}
