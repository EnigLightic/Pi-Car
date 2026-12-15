#include <stdio.h>
#include <wiringPi.h>
#include <softTone.h>
// 定义蜂鸣器连接的wiringPi引脚
#define BuzPin    0

// 定义音乐音调对应的频率
#define  CL1  131
#define  CL2  147
#define  CL3  165
#define  CL4  175
#define  CL5  196
#define  CL6  221
#define  CL7  248
#define  CM1  262
#define  CM2  294
#define  CM3  330
#define  CM4  350
#define  CM5  393
#define  CM6  441
#define  CM7  495
#define  CH1  525
#define  CH2  589
#define  CH3  661
#define  CH4  700
#define  CH5  786
#define  CH6  882
#define  CH7  990

// 第一首音乐的音调与节拍序列
int song_1[] = {CM3,CM5,CM6,CM3,CM2,CM3,CM5,CM6,CH1,CM6,CM5,CM1,CM3,CM2,
                CM2,CM3,CM5,CM2,CM3,CM3,CL6,CL6,CL6,CM1,CM2,CM3,CM2,CL7,
                CL6,CM1,CL5};
int beat_1[] = {1,1,3,1,1,3,1,1,1,1,1,1,1,1,3,1,1,3,1,1,1,1,1,1,1,2,1,1,
                1,1,1,1,1,1,3};

// 第二首音乐的音调与节拍序列
int song_2[] = {CM1,CM1,CM1,CL5,CM3,CM3,CM3,CM1,CM1,CM3,CM5,CM5,CM4,CM3,CM2,
                CM2,CM3,CM4,CM4,CM3,CM2,CM3,CM1,CM1,CM3,CM2,CL5,CL7,CM2,CM1};
int beat_2[] = {1,1,1,3,1,1,1,3,1,1,1,1,1,1,3,1,1,1,2,1,1,1,3,1,1,1,3,3,2,3};

int main(void)
{
    int i, j; // 未实际使用，保留与原始代码一致的定义

    // 初始化wiringPi库，失败则打印错误信息并退出
    if(wiringPiSetup() == -1)
    {
        printf("setup wiringPi failed !");
        return 1;
    }

    // 初始化蜂鸣器引脚为softTone输出，失败则打印错误信息并退出
    if(softToneCreate(BuzPin) == -1)
    {
        printf("setup softTone failed !");
        return 1;
    }

    // 循环播放两首音乐
    while(1)
    {
        printf("music is being played...\n");

        // 播放第一首音乐
        for(i = 0; i < sizeof(song_1)/4; i++)
        {
            softToneWrite(BuzPin, song_1[i]);
            delay(beat_1[i] * 500);
        }

        // 播放第二首音乐
        for(i = 0; i < sizeof(song_2)/4; i++)
        {
            softToneWrite(BuzPin, song_2[i]);
            delay(beat_2[i] * 500);
        }
    }

    return 0;
}
