#include <signal.h>
#include <stdio.h>
#include <wiringPi.h>
#include <softPwm.h>

/* WiringPi numbering. Expected wiring: A = left, B = right. */
#define PWMA 1
#define AIN2 4
#define AIN1 5
#define PWMB 6
#define BIN2 2
#define BIN1 3

#define TEST_PWM 50
#define PWM_RANGE 100

static volatile sig_atomic_t stop_requested;

static void request_stop(int signum)
{
    (void)signum;
    stop_requested = 1;
}

static void run_step(const char *label, int pwm_a, int pwm_b,
                     unsigned int duration_ms)
{
    if (stop_requested) {
        return;
    }

    puts(label);
    fflush(stdout);
    softPwmWrite(PWMA, pwm_a);
    softPwmWrite(PWMB, pwm_b);

    unsigned int samples = 0;
    unsigned int pwm_a_high = 0;
    unsigned int pwm_b_high = 0;
    const unsigned int start = millis();

    while (millis() - start < duration_ms && !stop_requested) {
        pwm_a_high += digitalRead(PWMA) == HIGH;
        pwm_b_high += digitalRead(PWMB) == HIGH;
        ++samples;
        delay(1);
    }

    printf("   AIN1=%d AIN2=%d PWMA high=%u/%u | "
           "BIN1=%d BIN2=%d PWMB high=%u/%u\n",
           digitalRead(AIN1), digitalRead(AIN2), pwm_a_high, samples,
           digitalRead(BIN1), digitalRead(BIN2), pwm_b_high, samples);
    fflush(stdout);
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

    /* Both channels use the direction from the original t_up(). */
    digitalWrite(AIN1, HIGH);
    digitalWrite(BIN1, HIGH);

    run_step("1. Forward: A and B", TEST_PWM, TEST_PWM, 1000);
    run_step("2. Left: B only", 0, TEST_PWM, 800);
    run_step("3. Right: A only", TEST_PWM, 0, 800);

    softPwmWrite(PWMA, 0);
    softPwmWrite(PWMB, 0);
    digitalWrite(AIN1, LOW);
    digitalWrite(BIN1, LOW);
    softPwmStop(PWMA);
    softPwmStop(PWMB);
    puts("Stopped");
    return 0;
}
