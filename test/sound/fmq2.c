#include <stdio.h>
#include <wiringPi.h>

int main(void) {
    // 初始化
    wiringPiSetup();
    int pin = 0, t = 70;
    // 设置引脚为输出状态
    pinMode(pin, OUTPUT);
    // 定义摩尔斯电码示例从A到N
    char *morse_code = "01 1000 1010 100 0 0010 110 0000";
    char *p = morse_code;
    while(*p != '\0') {
        switch(*p) {
            // 滴响1秒钟
            case '0' : {
                digitalWrite(pin, LOW);
                delay(t);
                digitalWrite(pin, HIGH);
                delay(t);
            }; break;
            // 嘀响3秒钟
            case '1' : {
                digitalWrite(pin, LOW);
                delay(t*3);
                digitalWrite(pin, HIGH);
                delay(t);
            }; break;
            // 字符间间隙中断3秒
            case ' ' : {
                delay(t*3);
            }; break;
        }
        p++;
    }
    return 0;
}
