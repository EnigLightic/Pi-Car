/*
 * bizhang.c —— 双侧红外避障（参考 任务16/bz.c 改写）
 *
 * 只做红外避障，不涉及循迹和超声波。
 *
 * 行为：
 *   两侧都无障碍  -> 直线行驶
 *   单侧有障碍    -> 两个轮子都向前、速度不同的弧线，边走边往反方向让开
 *   两侧同时有障碍 -> 停车 -> 后退一段 -> 转向 -> 重新判断
 *
 * 保持和 bz.c 一致的部分：
 *   引脚编号、变量命名、t_xxx(speed, t_time) 的函数形态、
 *   红外极性（有障碍 = LOW，无障碍 = HIGH）。
 *
 * 【方向校准】ARC_INVERT
 *   本车实测：0 时障碍在左、车却往左偏；置 1 后方向正确。
 *   成因可能是 26/27 探头左右接反，也可能是 A/B 两组电机左右接反。
 *   sudo ./bizhang probe 可以看清是哪一种。
 *
 * 编译:
 *   gcc -o bizhang bizhang.c -lwiringPi
 * 运行:
 *   sudo ./bizhang          避障
 *   sudo ./bizhang probe    只读 26/27 原始电平（查左右接反用）
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <poll.h>
#include <unistd.h>

#include <wiringPi.h>
#include <softPwm.h>

int PWMA = 1;
int AIN2 = 2;
int AIN1 = 3;

int PWMB = 4;
int BIN2 = 5;
int BIN1 = 6;

#define LEFT	26
#define RIGHT	27

/* ---- 方向校准 ---- */
#define ARC_INVERT	1		/* 1 = 单侧让位方向翻转（本车实测值） */

/* 速度 */
#define SPEED_GO	40
#define SPEED_FAST	55		/* 让位时外侧轮 */
#define SPEED_SLOW	22		/* 让位时内侧轮 */
#define SPEED_TURN	42		/* 双障转向 */
#define SPEED_BACK	35		/* 双障后退 */

/* 时间（毫秒） */
#define SETTLE_MS	50
#define ARC_MS		200		/* 单侧让位，至少让这么久 */
#define BACK_MS		500		/* 双障后退时长；想要 bz.c 那种退 1 秒就改 1000 */
#define PIVOT_MS	450		/* 双障后退之后转向的时长 */

/* ---- 运行时速度（网页可改，默认值来自上面的宏） ---- */
static int speed_go   = SPEED_GO;
static int speed_fast = SPEED_FAST;
static int speed_slow = SPEED_SLOW;
static int speed_turn = SPEED_TURN;
static int speed_back = SPEED_BACK;

static int clamp_speed(int v)
{
	if (v < 0)   return 0;
	if (v > 100) return 100;
	return v;
}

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
		else if (strcmp(key, "fast") == 0) { speed_fast = value; changed = 1; }
		else if (strcmp(key, "slow") == 0) { speed_slow = value; changed = 1; }
		else if (strcmp(key, "turn") == 0) { speed_turn = value; changed = 1; }
		else if (strcmp(key, "back") == 0) { speed_back = value; changed = 1; }
	}
	if (changed) {
		printf("speed go=%d fast=%d slow=%d turn=%d back=%d\n",
		       speed_go, speed_fast, speed_slow, speed_turn, speed_back);
		fflush(stdout);
	}
}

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

static volatile int running = 1;

static void on_signal(int sig) { (void)sig; running = 0; }

void t_up(unsigned int speed, unsigned int t_time)
{
	digitalWrite(AIN2, 0);
	digitalWrite(AIN1, 1);
	softPwmWrite(PWMA, speed);

	digitalWrite(BIN2, 0);
	digitalWrite(BIN1, 1);
	softPwmWrite(PWMB, speed);
	delay(t_time);
}

void t_stop(unsigned int t_time)
{
	digitalWrite(AIN2, 0);
	digitalWrite(AIN1, 0);
	softPwmWrite(PWMA, 0);

	digitalWrite(BIN2, 0);
	digitalWrite(BIN1, 0);
	softPwmWrite(PWMB, 0);
	delay(t_time);
}

void t_down(unsigned int speed, unsigned int t_time)
{
	digitalWrite(AIN2, 1);
	digitalWrite(AIN1, 0);
	softPwmWrite(PWMA, speed);

	digitalWrite(BIN2, 1);
	digitalWrite(BIN1, 0);
	softPwmWrite(PWMB, speed);
	delay(t_time);
}

/* 原地左转：一侧反转一侧正转，车体中心不位移 */
void t_left(unsigned int speed, unsigned int t_time)
{
	digitalWrite(AIN2, 1);
	digitalWrite(AIN1, 0);
	softPwmWrite(PWMA, speed);

	digitalWrite(BIN2, 0);
	digitalWrite(BIN1, 1);
	softPwmWrite(PWMB, speed);
	delay(t_time);
}

void t_right(unsigned int speed, unsigned int t_time)
{
	digitalWrite(AIN2, 0);
	digitalWrite(AIN1, 1);
	softPwmWrite(PWMA, speed);

	digitalWrite(BIN2, 1);
	digitalWrite(BIN1, 0);
	softPwmWrite(PWMB, speed);
	delay(t_time);
}

/* 两个轮子都向前、速度不同 -> 走弧线，边走边让 */
void t_arc(unsigned int l_speed, unsigned int r_speed, unsigned int t_time)
{
	digitalWrite(AIN2, 0);
	digitalWrite(AIN1, 1);
	softPwmWrite(PWMA, l_speed);

	digitalWrite(BIN2, 0);
	digitalWrite(BIN1, 1);
	softPwmWrite(PWMB, r_speed);
	delay(t_time);
}

/* LEFT 引脚报有障碍时怎么让 */
static void escape_left_block(void)
{
	if (ARC_INVERT)
		t_arc(speed_slow, speed_fast, ARC_MS);	/* 右轮快 -> 往右划 */
	else
		t_arc(speed_fast, speed_slow, ARC_MS);
}

/* RIGHT 引脚报有障碍时怎么让 */
static void escape_right_block(void)
{
	if (ARC_INVERT)
		t_arc(speed_fast, speed_slow, ARC_MS);	/* 左轮快 -> 往左划 */
	else
		t_arc(speed_slow, speed_fast, ARC_MS);
}

/* 两侧同时有障碍：退一段 + 转一下。stuck 越大动作越大，用于脱困 */
static void escape_both(int *dir, int stuck)
{
	unsigned int back_ms = BACK_MS;
	unsigned int turn_ms = PIVOT_MS;

	if (stuck >= 3) {			/* 连续卡住，加大幅度 */
		back_ms = BACK_MS * 3 / 2;
		turn_ms = PIVOT_MS * 3 / 2;
	}

	printf("[BOTH] 后退 %u ms -> %s转 %u ms\n",
	       back_ms, *dir > 0 ? "左" : "右", turn_ms);

	t_stop(SETTLE_MS);
	t_down(speed_back, back_ms);		/* 后退 */

	t_stop(SETTLE_MS);
	if (*dir > 0) t_left(speed_turn, turn_ms);
	else          t_right(speed_turn, turn_ms);

	t_stop(SETTLE_MS);
	*dir = -*dir;				/* 下次换一边 */
}

static void probe(void)
{
	printf("原始电平（有障碍 = 0，无障碍 = 1）\n");
	printf("把纸板挡住【物理左侧】的探头，看是 LEFT 还是 RIGHT 变成 0：\n\n");
	while (running) {
		printf("\r  LEFT(%d) = %d    RIGHT(%d) = %d      ",
		       LEFT, digitalRead(LEFT), RIGHT, digitalRead(RIGHT));
		fflush(stdout);
		delay(150);
	}
	printf("\n");
}

int main(int argc, char *argv[])
{
	int SR;
	int SL;
	int last_state = -1;
	int turn_dir = 1;
	int stuck = 0;

	signal(SIGINT, on_signal);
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
		printf("probe end go=%d fast=%d slow=%d turn=%d back=%d\n",
		       speed_go, speed_fast, speed_slow, speed_turn, speed_back);
		return 0;
	}

	/*RPI*/
	wiringPiSetup();
	/*WiringPi GPIO*/
	pinMode(1, OUTPUT);	//PWMA
	pinMode(2, OUTPUT);	//AIN2
	pinMode(3, OUTPUT);	//AIN1

	pinMode(4, OUTPUT);	//PWMB
	pinMode(5, OUTPUT);	//BIN2
	pinMode(6, OUTPUT);	//BIN1

	pinMode(LEFT, INPUT);
	pinMode(RIGHT, INPUT);

	/*PWM output*/
	softPwmCreate(PWMA, 0, 100);
	softPwmCreate(PWMB, 0, 100);

	if (argc > 1 && strcmp(argv[1], "probe") == 0) {
		probe();
		t_stop(0);
		return 0;
	}

	printf("双侧红外避障启动（单侧让位 / 双侧后退转向）\n");
	printf("ARC_INVERT = %d\n", ARC_INVERT);
	printf("速度 GO %d / FAST %d / SLOW %d / TURN %d / BACK %d\n",
	       speed_go, speed_fast, speed_slow, speed_turn, speed_back);
	printf("Ctrl+C 停车退出\n");

	while (running)
	{
		poll_speed();
		/* 有信号为 LOW（有障碍），没信号为 HIGH（无障碍） */
		SL = digitalRead(LEFT);
		SR = digitalRead(RIGHT);

		if (SL == HIGH && SR == HIGH)
		{
			/* 两侧都没有障碍物，直线行驶 */
			stuck = 0;
			if (last_state != 0) { printf("GO\n"); fflush(stdout); last_state = 0; }
			t_up(speed_go, 0);
		}
		else if (SL == LOW && SR == HIGH)
		{
			/* 左侧有障碍：向右划弧让开 */
			stuck = 0;
			if (last_state != 1) { printf("LEFT BLOCK -> 向右让\n"); fflush(stdout); last_state = 1; }
			escape_left_block();
		}
		else if (SL == HIGH && SR == LOW)
		{
			/* 右侧有障碍：向左划弧让开 */
			stuck = 0;
			if (last_state != 2) { printf("RIGHT BLOCK -> 向左让\n"); fflush(stdout); last_state = 2; }
			escape_right_block();
		}
		else
		{
			/* 两侧同时有障碍：后退 + 转向 */
			stuck++;
			if (last_state != 3) { printf("BOTH BLOCK -> 后退\n"); fflush(stdout); last_state = 3; }
			escape_both(&turn_dir, stuck);
		}

		delay(5);
	}

	t_stop(0);
	printf("\n已停车，退出\n");
	return 0;
}
