#include <signal.h>
#include <stdio.h>
#include <wiringPi.h>
#include <softPwm.h>

/* Numbers are WiringPi pin numbers. */
#define PWMA 1
#define AIN1 5
#define AIN2 4
#define PWMB 6
#define BIN1 3
#define BIN2 2
#define TEST_PWM 50
#define PWM_RANGE 100

static volatile sig_atomic_t stop_requested;

static void request_stop(int signum)
{
    (void)signum;
    stop_requested = 1;
}

static void wait_ms(unsigned int duration_ms)
{
    for (unsigned int elapsed = 0;
         elapsed < duration_ms && !stop_requested; elapsed += 10) {
        delay(10);
    }
}

static void stop_motors(void)
{
    softPwmWrite(PWMA, 0);
    softPwmWrite(PWMB, 0);
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
}

static void test_motor(const char *label, int pwm_pin, int direction_pin)
{
    if (stop_requested) {
        return;
    }

    puts(label);
    fflush(stdout);
    digitalWrite(direction_pin, HIGH);
    softPwmWrite(pwm_pin, TEST_PWM);
    wait_ms(1000);
    stop_motors();
    wait_ms(2000);
}

int main(void)
{
    if (wiringPiSetup() == -1) {
        fputs("WiringPi setup failed\n", stderr);
        return 1;
    }

    signal(SIGINT, request_stop);
    signal(SIGTERM, request_stop);

    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);
    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);

    if (softPwmCreate(PWMA, 0, PWM_RANGE) != 0) {
        fputs("Could not initialize PWM A\n", stderr);
        return 1;
    }

    if (softPwmCreate(PWMB, 0, PWM_RANGE) != 0) {
        fputs("Could not initialize PWM B\n", stderr);
        softPwmStop(PWMA);
        return 1;
    }

    test_motor("1. A only - forward", PWMA, AIN1);
    test_motor("2. B only - forward", PWMB, BIN1);
    test_motor("3. B only - reverse", PWMB, BIN2);

    stop_motors();
    softPwmStop(PWMA);
    softPwmStop(PWMB);
    puts("Stopped");
    return 0;
}

