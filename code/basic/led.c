#include <wiringPi.h>
#include <stdio.h>

// 定义LED对应的GPIO引脚（wiringPi编号）
#define GREEN_LED 21   // 绿色LED连接到wiringPi引脚21
#define RED_LED   22   // 红色LED连接到wiringPi引脚22

// 初始化LED引脚为输出模式
void led_init(void) {
    pinMode(GREEN_LED, OUTPUT);
    pinMode(RED_LED, OUTPUT);
    // 初始状态关闭所有LED
    digitalWrite(GREEN_LED, LOW);
    digitalWrite(RED_LED, LOW);
}

// 点亮所有LED
void led_on(void) {
    digitalWrite(GREEN_LED, HIGH);
    digitalWrite(RED_LED, HIGH);
}

// 关闭所有LED
void led_off(void) {
    digitalWrite(GREEN_LED, LOW);
    digitalWrite(RED_LED, LOW);
}

// 红绿LED交替闪烁（主功能）
void led_blink_alternately(void) {
    // 绿灯亮，红灯灭
    digitalWrite(GREEN_LED, HIGH);
    digitalWrite(RED_LED, LOW);
    delay(500); // 延时500ms

    // 绿灯灭，红灯亮
    digitalWrite(GREEN_LED, LOW);
    digitalWrite(RED_LED, HIGH);
    delay(500); // 延时500ms
}

int main(void) {
    // 初始化wiringPi库（必须在所有GPIO操作前调用）
    if (wiringPiSetup() == -1) {
        printf("wiringPi初始化失败！\n");
        return -1; // 初始化失败则退出程序
    }

    // 初始化LED引脚
    led_init();
    printf("LED控制程序已启动，红绿LED将交替闪烁...\n");

    // 主循环：持续执行LED交替闪烁
    while (1) {
       	//led_blink_alternately(); // 交替闪烁模式
        // 若要切换为同时闪烁模式，可替换为以下两行：
         led_on();
         delay(500);
         led_off();
         delay(500);
    }

    return 0; // 理论上不会执行到这里
}
