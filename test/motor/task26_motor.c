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
    COMMAND_TIMEOUT_MS = 500, POLL_INTERVAL_MS = 50
};

enum motion {
    STOPPED, FORWARD, BACK, LEFT, RIGHT, FORWARD_LEFT, FORWARD_RIGHT,
    BACK_LEFT, BACK_RIGHT, TURN_ROUND, PIVOT_LEFT, PIVOT_RIGHT, HOLD, RESUME,
    SET_SPEED, INVALID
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
    [HOLD] = {"hold", 0, 0}, [RESUME] = {"resume", 0, 0}
};

/* Runtime top speed, set by ONV### (three decimal digits, 020..100).
 * The 30/50 entries (diagonals and turn-round) follow it proportionally so the
 * handling at the default 50 stays identical to the compiled table. */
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
    /* An external program (course mode) owns the wheel pins while held. */
    bool held;
    /* ONV### frame in progress: collects the three decimal digits. */
    bool speed_frame;
    int speed_digits;
    int speed_value;
};

static volatile sig_atomic_t exit_requested;
#ifdef __linux__
static int trace_fd = -1;
#endif

static void trace(const char *message)
{
#ifdef __linux__
    /* A stalled SSH terminal must not stall the motor watchdog. */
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

static void stop_motors(struct controller *control, const char *reason)
{
    set_motors(control->dry_run, STOPPED);
    control->motion = STOPPED;
    control->deadline = 0;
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
    case 'Z': return HOLD;   /* park: an external mode program drives the pins */
    case 'Y': return RESUME; /* hand the pins back to this daemon */
    case 'E':
    case 'F': /* The shipped desktop and Android clients send ONF. */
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
        /* The course sample specifies only byte 3 (type) and byte 4 (motion). */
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

    /* ONV### carries the new speed in three decimal digits. */
    if (control->speed_frame) {
        if (byte < '0' || byte > '9')
            return INVALID;
        control->speed_value = control->speed_value * 10 + (byte - '0');
        if (++control->speed_digits == 3) {
            control->speed_frame = false;
            *complete = true;
            return SET_SPEED;
        }
        return STOPPED;
    }

    static const unsigned char prefix[] = {'O', 'N'};
    if (offset < sizeof prefix)
        return byte == prefix[offset] ? STOPPED : INVALID;
    if (offset == 2 && byte == 'V') {
        control->speed_frame = true;
        control->speed_digits = 0;
        control->speed_value = 0;
        return STOPPED;
    }
    *complete = true;
    return ascii_command(byte);
}

/*
 * An external mode program (xj1/bz/csbbz) drives the wheel pins itself with
 * its own wiringPi softPwm threads. Leaving ours running would make both
 * threads write the same pins on the same 10 ms period, so park ours.
 */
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
    control->held = true;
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
}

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
            /* Park before an external mode program starts writing the pins. */
            hold_motors(control);
            continue;
        }
        if (motion == RESUME) {
            release_motors(control);
            continue;
        }
        if (motion == SET_SPEED) {
            int value = control->speed_value;
            if (value < 20)
                value = 20;
            if (value > 100)
                value = 100;
            top_speed = value;
            /* Re-apply the current motion so a speed change is felt at once. */
            if (!control->held && control->motion != STOPPED)
                set_motors(control->dry_run, control->motion);
            char message[32];
            snprintf(message, sizeof message, "speed %d", value);
            trace(message);
            continue;
        }
        if (control->held) {
            /* The external program owns the pins; ignore motion commands. */
            control->deadline = 0;
            continue;
        }
        if (motion == STOPPED) {
            stop_motors(control, "command");
            continue;
        }
        if (control->motion != motion) {
            set_motors(control->dry_run, motion);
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
    snprintf(message, sizeof message, "listening on %ld/TCP (%s, %s)", port,
             control.dry_run ? "dry-run" : "GPIO", control.legacy_binary ? "legacy binary" : "ASCII");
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

