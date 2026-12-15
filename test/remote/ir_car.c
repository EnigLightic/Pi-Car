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
enum { PWM_RANGE = 100, MOTOR_SPEED = 50, RELEASE_MS = 250 };

enum motion { STOP, FORWARD, REVERSE, LEFT, RIGHT };

static const char *const motion_names[] = {
    "STOP", "FORWARD", "REVERSE", "LEFT", "RIGHT"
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
    int status = EXIT_SUCCESS;

    while (!stop_requested) {
        const int64_t now = monotonic_ms();
        /* A zero deadline marks continuous movement or a stopped car. */
        if (deadline != 0 && now >= deadline) {
            change_motion(STOP, &current, drive);
            deadline = 0;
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
