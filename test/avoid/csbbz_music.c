#define _POSIX_C_SOURCE 200809L
#include <errno.h>
#include <stdbool.h>
#include <signal.h>
#include <spawn.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <limits.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>

#include <softPwm.h>
#include <wiringPi.h>

/* 引脚使用 wiringPiSetup() 的 WiringPi 编号。 */
#define TRIG 28
#define ECHO 29
#define MUSIC_RELATIVE "../sound/fmq"  /* 相对可执行文件所在目录 */

/* 电机引脚按本次截图的完整接线表。A 路左轮，B 路右轮。 */
#define PWM_A 1
#define AIN1 3
#define AIN2 2
#define PWM_B 4
#define BIN1 6
#define BIN2 5

#define PWM_RANGE 100
#define MOTOR_SPEED 50
#define REVERSE_MS 300U
#define TURN_MS 300U
#define MOTOR_PAUSE_MS 40U

#define AVOID_CM 30.0f
#define WARN_CM 60.0f
#define ECHO_TIMEOUT_US 30000U
#define SAMPLE_PAUSE_MS 70U
#define DISPLAY_INTERVAL_MS 250U

extern char **environ;

static volatile sig_atomic_t stop_requested;
static pid_t music_pid;
static bool music_attempted;
static bool music_stopping;

static void request_stop(int signal_number)
{
    (void)signal_number;
    stop_requested = 1;
}

/* 按可执行文件自身位置解析音乐程序，避免依赖启动时的工作目录。 */
static const char *music_program(void)
{
    static char path[PATH_MAX];
    static bool resolved = false;

    if (!resolved) {
        char exe[PATH_MAX];
        ssize_t length = readlink("/proc/self/exe", exe, sizeof exe - 1);

        if (length > 0) {
            char *slash;

            exe[length] = '\0';
            slash = strrchr(exe, '/');
            if (slash != NULL) {
                *slash = '\0';
            }
            snprintf(path, sizeof path, "%s/%s", exe, MUSIC_RELATIVE);
        } else {
            snprintf(path, sizeof path, "%s", MUSIC_RELATIVE);
        }
        resolved = true;
    }
    return path;
}

static void update_music(bool requested)
{
    if (music_pid > 0) {
        int status;
        pid_t exited = waitpid(music_pid, &status, WNOHANG);
        if (exited == music_pid) {
            if (!music_stopping && requested) {
                fputs("Music player exited during the alarm. Check ./fmq.\n", stderr);
            }
            music_pid = 0;
        }
    }

    if (!requested) {
        music_attempted = false;
        if (music_pid > 0 && !music_stopping) {
            if (kill(music_pid, SIGTERM) == -1 && errno != ESRCH) {
                perror("Could not stop fmq");
            } else {
                music_stopping = true;
            }
        }
        return;
    }

    if (music_pid == 0 && !music_attempted) {
        char *music_args[] = { (char *)music_program(), NULL };
        pid_t child;

        music_attempted = true;
        const int error = posix_spawn(&child, music_program(), NULL, NULL, music_args, environ);
        if (error != 0) {
            fprintf(stderr, "Could not start %s: %s\n", music_program(), strerror(error));
        } else {
            music_pid = child;
            music_stopping = false;
            puts("Alarm music started");
        }
    }
}

static void wait_ms(unsigned int duration_ms)
{
    const unsigned int start = millis();
    while (!stop_requested && millis() - start < duration_ms) {
        delay(5);
    }
}

static bool wait_for_echo(int level, unsigned int *edge_us)
{
    unsigned int start = micros();

    while (!stop_requested) {
        unsigned int now = micros();
        if (now - start >= ECHO_TIMEOUT_US) {
            break;
        }
        if (digitalRead(ECHO) == level) {
            *edge_us = now;
            return true;
        }
    }
    return false;
}

static bool measure_distance(float *distance_cm)
{
    unsigned int rise_us;
    unsigned int fall_us;

    if (stop_requested || digitalRead(ECHO) != LOW) {
        return false;
    }

    digitalWrite(TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG, LOW);

    if (!wait_for_echo(HIGH, &rise_us) || !wait_for_echo(LOW, &fall_us)) {
        return false;
    }

    /* 无符号时间差可跨越 micros() 的回绕点。声速取 343 m/s。 */
    *distance_cm = (fall_us - rise_us) * 0.01715f;
    return true;
}

static bool init_motors(void)
{
    const int direction_pins[] = { AIN1, AIN2, BIN1, BIN2 };

    for (unsigned int i = 0; i < sizeof(direction_pins) / sizeof(direction_pins[0]); ++i) {
        pinMode(direction_pins[i], OUTPUT);
        digitalWrite(direction_pins[i], LOW);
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

static void stop_motors(void)
{
    softPwmWrite(PWM_A, 0);
    softPwmWrite(PWM_B, 0);
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
}

static void drive(bool left_forward, bool right_forward)
{
    digitalWrite(AIN1, left_forward ? HIGH : LOW);
    digitalWrite(AIN2, left_forward ? LOW : HIGH);
    digitalWrite(BIN1, right_forward ? HIGH : LOW);
    digitalWrite(BIN2, right_forward ? LOW : HIGH);
    softPwmWrite(PWM_A, MOTOR_SPEED);
    softPwmWrite(PWM_B, MOTOR_SPEED);
}

static void avoid_obstacle(void)
{
    stop_motors();
    wait_ms(MOTOR_PAUSE_MS);
    if (stop_requested) {
        return;
    }

    drive(false, false);
    wait_ms(REVERSE_MS);
    stop_motors();
    wait_ms(MOTOR_PAUSE_MS);
    if (stop_requested) {
        return;
    }

    /* 左轮后退、右轮前进，原地向左转。 */
    drive(false, true);
    wait_ms(TURN_MS);
    stop_motors();
}

int main(int argc, char *argv[])
{
    const bool drive_enabled = argc == 2 && strcmp(argv[1], "--drive") == 0;
    if (argc != 1 && !drive_enabled) {
        fprintf(stderr, "Usage: %s [--drive]\n", argv[0]);
        return 1;
    }

    if (wiringPiSetup() == -1) {
        fputs("WiringPi setup failed\n", stderr);
        return 1;
    }

    signal(SIGINT, request_stop);
    signal(SIGTERM, request_stop);
#ifdef SIGHUP
    signal(SIGHUP, request_stop);
#endif
#ifdef SIGPIPE
    signal(SIGPIPE, request_stop);
#endif

    pinMode(ECHO, INPUT);
    pinMode(TRIG, OUTPUT);
    digitalWrite(TRIG, LOW);
    if (drive_enabled && !init_motors()) {
        fputs("Could not initialize motors\n", stderr);
        return 1;
    }

    setvbuf(stdout, NULL, _IOLBF, 0);
    puts(drive_enabled ? "Mode: obstacle avoidance and music alarm"
                       : "Mode: distance and music alarm only");

    unsigned int last_display_ms = millis() - DISPLAY_INTERVAL_MS;

    while (!stop_requested) {
        float distance_cm;
        const bool valid = measure_distance(&distance_cm);
        if (stop_requested) {
            break;
        }

        const bool close = valid && distance_cm < AVOID_CM;
        if (drive_enabled && (!valid || close)) {
            stop_motors();
        }
        update_music(valid && distance_cm <= WARN_CM);

        unsigned int now = millis();
        if (now - last_display_ms >= DISPLAY_INTERVAL_MS) {
            last_display_ms = now;
            if (valid) {
                printf("distance = %.2f cm%s\n", distance_cm, close ? " (obstacle)" : "");
            } else {
                puts("No valid echo");
            }
        }

        if (drive_enabled && valid && !stop_requested) {
            if (close) {
                avoid_obstacle();
            } else {
                drive(true, true);
            }
        }
        wait_ms(SAMPLE_PAUSE_MS);
    }

    if (drive_enabled) {
        stop_motors();
        softPwmStop(PWM_A);
        softPwmStop(PWM_B);
    }
    update_music(false);
    if (music_pid > 0) {
        while (waitpid(music_pid, NULL, 0) == -1 && errno == EINTR) {
            /* Wait for fmq to silence its buzzer before exiting. */
        }
    }
    puts("Stopped");
    return 0;
}
