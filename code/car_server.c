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
#include <wiringPiI2C.h>
#endif

/* Task 25: ONL/ONI pan left/right and ONK/ONJ tilt up/down. */
enum {
    PWMA = 1, AIN1 = 3, AIN2 = 2,
    PWMB = 4, BIN1 = 6, BIN2 = 5,
    PWM_RANGE = 100, SPEED = 50,
    COMMAND_TIMEOUT_MS = 500, POLL_INTERVAL_MS = 50
};

/* Check channel assignment and direction on the assembled gimbal. */
enum {
    PAN_CHANNEL = 13, PAN_DIRECTION = 1,
    TILT_CHANNEL = 14, TILT_DIRECTION = 1,
    PAN_MIN_US = 1400, PAN_CENTER_US = 1500, PAN_MAX_US = 1600,
    TILT_MIN_US = 1400, TILT_CENTER_US = 1500, TILT_MAX_US = 1600,
    SERVO_STEP_US = 50
};

enum {
    PCA_ADDRESS = 0x40, PCA_MODE1 = 0x00, PCA_LED0_ON_L = 0x06,
    PCA_PRESCALE = 0xfe, PCA_PRESCALE_50HZ = 121, PCA_PERIOD_US = 20000,
    PCA_RESTART = 0x80, PCA_AUTO_INCREMENT = 0x20, PCA_SLEEP = 0x10,
    PCA_FULL_OFF = 0x10
};

enum command {
    STOPPED, FORWARD, BACK, LEFT, RIGHT,
    PAN_LEFT, PAN_RIGHT, TILT_UP, TILT_DOWN, INVALID
};

enum axis { PAN, TILT, AXIS_COUNT };

struct servo_config {
    int channel;
    int direction;
    int minimum_us;
    int maximum_us;
};

static const struct servo_config servos[AXIS_COUNT] = {
    [PAN] = {PAN_CHANNEL, PAN_DIRECTION, PAN_MIN_US, PAN_MAX_US},
    [TILT] = {TILT_CHANNEL, TILT_DIRECTION, TILT_MIN_US, TILT_MAX_US}
};

struct controller {
    int fd;
    int servo_fd;
    int pulse_us[AXIS_COUNT];
    bool servo_used[AXIS_COUNT];
    unsigned int frame_bytes;
    int64_t deadline;
    enum command motion;
    enum command binary_motion;
    bool dry_run;
    bool legacy_binary;
    bool gimbal_only;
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

static void set_motors(bool dry_run, enum command motion)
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

    digitalWrite(motion == FORWARD || motion == RIGHT ? AIN1 : AIN2, HIGH);
    digitalWrite(motion == FORWARD || motion == LEFT ? BIN1 : BIN2, HIGH);
    softPwmWrite(PWMA, SPEED);
    softPwmWrite(PWMB, SPEED);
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

static bool init_gimbal(struct controller *control)
{
    if (control->dry_run || control->legacy_binary)
        return true;
#ifdef WIFI_NO_GPIO
    return false;
#else
    int fd = wiringPiI2CSetup(PCA_ADDRESS);
    if (fd < 0)
        return false;
    control->servo_fd = fd;

    int mode = wiringPiI2CReadReg8(fd, PCA_MODE1);
    int prescale = wiringPiI2CReadReg8(fd, PCA_PRESCALE);
    if (mode < 0 || prescale < 0)
        return false;

    int awake = (mode & ~(PCA_RESTART | PCA_SLEEP)) | PCA_AUTO_INCREMENT;
    if (prescale == PCA_PRESCALE_50HZ && !(mode & PCA_SLEEP)) {
        return (mode & PCA_AUTO_INCREMENT) != 0 ||
               wiringPiI2CWriteReg8(fd, PCA_MODE1, awake) >= 0;
    }

    if (wiringPiI2CWriteReg8(fd, PCA_MODE1, awake | PCA_SLEEP) < 0)
        return false;
    if (wiringPiI2CWriteReg8(fd, PCA_PRESCALE, PCA_PRESCALE_50HZ) < 0) {
        (void)wiringPiI2CWriteReg8(fd, PCA_MODE1, mode & ~PCA_RESTART);
        return false;
    }
    if (wiringPiI2CWriteReg8(fd, PCA_MODE1, awake) < 0)
        return false;
    delay(2);
    return wiringPiI2CWriteReg8(fd, PCA_MODE1, awake | PCA_RESTART) >= 0;
#endif
}

static bool write_servo(struct controller *control, enum axis axis, int pulse_us)
{
    if (control->dry_run)
        return true;
#ifdef WIFI_NO_GPIO
    (void)axis;
    (void)pulse_us;
    return false;
#else
    int fd = control->servo_fd;
    int reg = PCA_LED0_ON_L + 4 * servos[axis].channel;
    if (!control->servo_used[axis]) {
        control->servo_used[axis] = true;
        if (wiringPiI2CWriteReg8(fd, reg + 3, PCA_FULL_OFF) < 0 ||
            wiringPiI2CWriteReg16(fd, reg, 0) < 0)
            return false;
    }
    int ticks = (pulse_us * 4096 + PCA_PERIOD_US / 2) / PCA_PERIOD_US;
    /* SMBus word writes send the low byte first. Auto-increment writes the high byte. */
    return wiringPiI2CWriteReg16(fd, reg + 2, ticks) >= 0;
#endif
}

static bool move_gimbal(struct controller *control, enum command command)
{
    static const char *const directions[] = {"left", "right", "up", "down"};
    enum axis axis = command == PAN_LEFT || command == PAN_RIGHT ? PAN : TILT;
    const struct servo_config *servo = &servos[axis];
    int sign = command == PAN_LEFT || command == TILT_UP ? 1 : -1;
    int target = control->pulse_us[axis] + sign * servo->direction * SERVO_STEP_US;
    if (target < servo->minimum_us)
        target = servo->minimum_us;
    if (target > servo->maximum_us)
        target = servo->maximum_us;

    /* Stop the wheels before I2C so a delayed transfer cannot hold them on. */
    if (control->motion != STOPPED)
        stop_motors(control, "gimbal");
    if (target != control->pulse_us[axis] && !write_servo(control, axis, target))
        return false;

    control->pulse_us[axis] = target;
    char message[72];
    snprintf(message, sizeof message, "gimbal %s (CH%d %d us)",
             directions[command - PAN_LEFT], servo->channel, target);
    trace(message);
    return true;
}

static void close_gimbal(struct controller *control)
{
#ifndef WIFI_NO_GPIO
    if (control->servo_fd < 0)
        return;
    for (int axis = 0; axis < AXIS_COUNT; ++axis) {
        int off_high = PCA_LED0_ON_L + 4 * servos[axis].channel + 3;
        if (control->servo_used[axis] &&
            wiringPiI2CWriteReg8(control->servo_fd, off_high, PCA_FULL_OFF) < 0)
            trace("PCA9685 could not disable servo output");
    }
    close(control->servo_fd);
#else
    (void)control;
#endif
}

static void disconnect_client(struct controller *control, const char *reason)
{
    stop_motors(control, reason);
    close(control->fd);
    control->fd = -1;
    control->frame_bytes = 0;
}

static enum command ascii_command(unsigned char byte)
{
    switch (byte) {
    case 'A': return FORWARD;
    case 'B': return BACK;
    case 'C': return LEFT;
    case 'D': return RIGHT;
    case 'I': return PAN_RIGHT;
    case 'J': return TILT_DOWN;
    case 'K': return TILT_UP;
    case 'L': return PAN_LEFT;
    case 'E':
    case 'F': /* The shipped desktop and Android clients send ONF. */
    case 'G': case 'H':
        return STOPPED;
    default: return INVALID;
    }
}

static enum command read_command_byte(struct controller *control, unsigned char byte,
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
            control->binary_motion = (enum command)byte;
        }
        if (offset < 5)
            return STOPPED;
        *complete = true;
        return control->binary_motion;
    }

    static const unsigned char prefix[] = {'O', 'N'};
    if (offset < sizeof prefix)
        return byte == prefix[offset] ? STOPPED : INVALID;
    *complete = true;
    return ascii_command(byte);
}

enum parse_result { PARSE_OK, PARSE_INVALID, PARSE_I2C_ERROR };

static enum parse_result process_bytes(struct controller *control, const unsigned char *data,
                                      size_t length, int64_t now)
{
    static const char *const motion_names[] = {"stop", "forward", "back", "left", "right"};

    for (size_t index = 0; index < length && !exit_requested; ++index) {
        bool complete;
        enum command motion = read_command_byte(control, data[index], &complete);
        if (motion == INVALID)
            return PARSE_INVALID;
        if (!complete) {
            if (control->deadline == 0)
                control->deadline = now + COMMAND_TIMEOUT_MS;
            continue;
        }

        control->frame_bytes = 0;
        if (motion == STOPPED) {
            stop_motors(control, "command");
            continue;
        }
        if (motion >= PAN_LEFT) {
            if (!move_gimbal(control, motion))
                return PARSE_I2C_ERROR;
            control->deadline = 0;
            continue;
        }
        if (control->gimbal_only) {
            stop_motors(control, "gimbal-only");
            continue;
        }
        if (control->motion != motion) {
            set_motors(control->dry_run, motion);
            control->motion = motion;
            trace(motion_names[motion]);
        }
        control->deadline = now + COMMAND_TIMEOUT_MS;
    }
    return PARSE_OK;
}

static int open_listener(unsigned int port)
{
    const struct sockaddr_in address = {
        .sin_family = AF_INET,
        .sin_addr.s_addr = htonl(INADDR_ANY),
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
            } else {
                enum parse_result result = process_bytes(control, data, (size_t)length, now);
                if (result == PARSE_I2C_ERROR)
                    return "PCA9685 servo write failed";
                if (result == PARSE_INVALID)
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
    struct controller control = {
        .fd = -1, .servo_fd = -1,
        .pulse_us = {[PAN] = PAN_CENTER_US, [TILT] = TILT_CENTER_US}
    };
    int index = 1;
    for (; index < argc - 1; ++index) {
        if (strcmp(argv[index], "--dry-run") == 0)
            control.dry_run = true;
        else if (strcmp(argv[index], "--legacy-binary") == 0)
            control.legacy_binary = true;
        else if (strcmp(argv[index], "--gimbal-only") == 0)
            control.gimbal_only = true;
        else
            break;
    }
    const char *port_arg = index == argc - 1 ? argv[index] : "";
    char *end;
    long port = strtol(port_arg, &end, 10);
    if (*port_arg == '\0' || *end != '\0' || port < 1 || port > 65535 ||
        (control.gimbal_only && control.legacy_binary)) {
        fprintf(stderr, "Usage: %s [--dry-run] [--gimbal-only | --legacy-binary] PORT\n", argv[0]);
        return EXIT_FAILURE;
    }

    setvbuf(stdout, NULL, _IOLBF, 0);
    if (install_exit_handlers() == -1) {
        perror("sigaction");
        return EXIT_FAILURE;
    }

    int listener = open_listener((unsigned int)port);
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
    const char *error = NULL;
    if (init_gimbal(&control)) {
        const char *protocol = control.legacy_binary ? "legacy binary" : "ASCII";
        char message[80];
        snprintf(message, sizeof message, "listening on %ld/TCP (%s, %s%s)", port,
                 control.dry_run ? "dry-run" : "GPIO", protocol,
                 control.gimbal_only ? ", gimbal-only" : "");
        trace(message);
        error = serve(listener, &control);
    } else {
        error = "PCA9685 initialization failed at I2C address 0x40";
    }

    stop_motors(&control, "exit");
#ifndef WIFI_NO_GPIO
    if (!control.dry_run) {
        softPwmStop(PWMA);
        softPwmStop(PWMB);
    }
#endif
    close_gimbal(&control);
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

