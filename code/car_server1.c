/*************************************************************************
 * car_server.c —— 树莓派 WiFi 遥控小车 + 二自由度云台
 *
 * 相对原始版本的改动（只动了云台，电机部分逻辑没变）：
 *   1. 云台接在 PCA9685 的 13、14 通道（板子丝印 PW13 / PW14），
 *      原版写的是 1、2，信号根本没到接舵机的通道，所以一直不动。
 *   2. 通道 13 水平：0 = 最右，90 = 正前，180 = 最左
 *      通道 14 俯仰：0 = 最上，90 = 最下（行程只有 0~90，不是 0~180）
 *   3. 俯仰方向原版是反的：现在 K(上) 角度减小、J(下) 角度增大。
 *   4. 限位按实际行程做，俯仰不会再被推到 90 以上顶死。
 *   5. 每次云台动作打印当前角度，方便和摄像头画面比对。
 *
 * 编译:
 *   gcc car_server.c pca9685.c -o car_server -lwiringPi -lpthread -lm
 * 运行:
 *   sudo ./car_server 8888
 *
 * 指令（每条固定 3 字节）:
 *   ONA 前进   ONB 后退   ONC 左转   OND 右转   ONE 停止
 *   ONL 云台左  ONI 云台右  ONK 云台上  ONJ 云台下
 *************************************************************************/
#include "pca9685.h"
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <errno.h>
#include <string.h>
#include <netdb.h>
#include <sys/types.h>
#include <time.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <wiringPi.h>
#include <softPwm.h>
#define PIN_BASE 300
#define MAX_PWM 4096
#define HERTZ 50
#define BUFSIZE 512
#define max(x,y) ((x)>(y)? (x):(y))
#define min(x,y) ((x)<(y)? (x):(y))
/* ---- 云台：接在 PCA9685 的这两个通道上（板子丝印 PW13 / PW14） ---- */
#define CH_PAN    13      /* 水平：0 = 最右, 90 = 正前, 180 = 最左 */
#define CH_TILT   14      /* 俯仰：0 = 最上, 90 = 最下 */
#define PAN_MIN    0
#define PAN_MAX    180
#define TILT_MIN   0
#define TILT_MAX   90
#define GIMBAL_STEP 10    /* 每按一次转 10 度 */
/* 电机引脚（wiringPi 编号，不是 BCM 编号） */
int PWMA = 1;
int AIN2 = 2;
int AIN1 = 3;
int PWMB = 4;
int BIN2 = 5;
int BIN1 = 6;
/* 云台当前角度 */
float lr_detection = 90;   /* 水平，默认正前方 */
float qh_detection = 45;   /* 俯仰，默认中间位置（0 最上 ~ 90 最下） */
/**
 * Calculate the number of ticks the signal should be high for the required amount of time
 */
int calcTicks(float impulseMs, int hertz)
{
	float cycleMs = 1000.0f / hertz;
	return (int)(MAX_PWM * impulseMs / cycleMs + 0.5f);
}
void PWM_write(int servonum,float x)
{
  float y;
  int tick;
  y=x/90.0+0.5;
  y=max(y,0.5);
  y=min(y,2.5);
  tick = calcTicks(y, HERTZ);
  pwmWrite(PIN_BASE+servonum,tick);
}
/**
 * 把角度夹在机械行程内
 */
static float clampf(float v, float lo, float hi)
{
	if (v < lo) return lo;
	if (v > hi) return hi;
	return v;
}
/**
 * 水平转：delta 为正往左（角度变大），为负往右
 */
static void gimbal_pan(float delta)
{
	lr_detection = clampf(lr_detection + delta, PAN_MIN, PAN_MAX);
	PWM_write(CH_PAN, lr_detection);
	printf("pan  = %3.0f  (0 最右 / 90 正前 / 180 最左)\n", lr_detection);
}
/**
 * 俯仰转：delta 为负往上（角度变小），为正往下
 */
static void gimbal_tilt(float delta)
{
	qh_detection = clampf(qh_detection + delta, TILT_MIN, TILT_MAX);
	PWM_write(CH_TILT, qh_detection);
	printf("tilt = %3.0f  (0 最上 / 90 最下)\n", qh_detection);
}
void  t_up(unsigned int speed,unsigned int t_time)
{
	 digitalWrite(AIN2,0);
	 digitalWrite(AIN1,1);
	 softPwmWrite(PWMA,speed);
	 digitalWrite(BIN2,0);
	 digitalWrite(BIN1,1);
	 softPwmWrite(PWMB,speed);
	 delay(t_time);
}
void t_stop(unsigned int t_time)
{
	 digitalWrite(AIN2,0);
	 digitalWrite(AIN1,0);
	 softPwmWrite(PWMA,0);
	 digitalWrite(BIN2,0);
	 digitalWrite(BIN1,0);
	 softPwmWrite(PWMB,0);
	 delay(t_time);
}
void t_down(unsigned int speed,unsigned int t_time)
{
	 digitalWrite(AIN2,1);
	 digitalWrite(AIN1,0);
	 softPwmWrite(PWMA,speed);
	 digitalWrite(BIN2,1);
	 digitalWrite(BIN1,0);
	 softPwmWrite(PWMB,speed);
	 delay(t_time);
}
void t_left(unsigned int speed,unsigned int t_time)
{
	 digitalWrite(AIN2,1);
	 digitalWrite(AIN1,0);
	 softPwmWrite(PWMA,speed);
	 digitalWrite(BIN2,0);
	 digitalWrite(BIN1,1);
	 softPwmWrite(PWMB,speed);
	 delay(t_time);
}
void t_right(unsigned int speed,unsigned int t_time)
{
	 digitalWrite(AIN2,0);
	 digitalWrite(AIN1,1);
	 softPwmWrite(PWMA,speed);
	 digitalWrite(BIN2,1);
	 digitalWrite(BIN1,0);
	 softPwmWrite(PWMB,speed);
	 delay(t_time);
}
typedef struct CLIENT {
	int fd;
	struct sockaddr_in addr;
}CLIENT;
int main(int argc, char *argv[])
{
    int sockfd;
    int listenfd;
    int connectfd;
    int ret;
    int maxfd=-1;
    struct timeval tv;
    struct sockaddr_in server_addr;
    struct sockaddr_in client_addr;
    socklen_t len;
    int portnumber;
    char buf[BUFSIZE];
    int z,i,maxi = -1;
    int k;
    fd_set rset,allset;
    CLIENT client[FD_SETSIZE];
    /*RPI*/
    wiringPiSetup();
    /*WiringPi GPIO*/
    pinMode (1, OUTPUT);	//PWMA
    pinMode (2, OUTPUT);	//AIN2
    pinMode (3, OUTPUT);	//AIN1
    pinMode (4, OUTPUT);	//PWMB
    pinMode (5, OUTPUT);	//BIN2
	pinMode (6, OUTPUT);    //BIN1
	/*PWM output*/
    softPwmCreate(PWMA,0,100);//
	softPwmCreate(PWMB,0,100);
	// Setup with pinbase 300 and i2c location 0x40
	int fd = pca9685Setup(PIN_BASE, 0x40, HERTZ);
		if (fd < 0)
	{
		printf("Error in setup\n");
		return fd;
	}
	/* 原版这里调 pca9685PWMReset(fd)，它把 ALL_LED 拉成全关。
	 * ALL_LED 和单通道寄存器是叠加关系，在部分板子上会把后面写进去的
	 * 单通道输出一起压住，表现出来就是"寄存器写对了但舵机不动"。
	 * 这里改成把 ALL_LED 清成 0，只让 13、14 两路出 PWM。 */
	pca9685PWMWrite(fd, 16, 0, 0);
	/* 初始化云台 */
	PWM_write(CH_PAN , lr_detection);
	PWM_write(CH_TILT, qh_detection);
	printf("gimbal init: pan=%.0f tilt=%.0f\n", lr_detection, qh_detection);
	/********PWM 控制*********************/
    if(argc != 2)
    {
        printf("Please add portnumber!");
        exit(1);
    }
    if((portnumber = atoi(argv[1]))<0)
    {
        printf("Enter Error!");
        exit(1);
    }
    if((listenfd = socket(PF_INET, SOCK_STREAM, 0)) == -1)
    {
        printf("Socket Error!");
        exit(1);
    }
    memset(&server_addr, 0, sizeof server_addr);
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port = htons(portnumber);
    if((bind(listenfd, (struct sockaddr *)(&server_addr), sizeof server_addr)) == -1)
    {
        printf("Bind Error!");
        exit(1);
    }
    if(listen(listenfd, 128) == -1)
    {
        printf("Listen Error!");
        exit(1);
    }
    for(i=0;i<FD_SETSIZE;i++)
    {
	client[i].fd = -1;
    }
    FD_ZERO(&allset);
    FD_SET(listenfd, &allset);
    maxfd = listenfd;
    printf("waiting for the client's request...\n");
    while (1)
    {
	rset = allset;
	tv.tv_sec = 0;      //wait 1u second
        tv.tv_usec = 1;
        ret = select(maxfd + 1, &rset, NULL, NULL, &tv);
	if(ret == 0)
	    continue;
	else if(ret < 0)
	{
	    printf("select failed!");
       	    break;
	}
	else
	{
	    if(FD_ISSET(listenfd,&rset)) // new connection
	    {
		len = sizeof (struct sockaddr_in);
		if((connectfd = accept(listenfd,(struct sockaddr*)(&client_addr),&len)) == -1)
		{
		    printf("accept() error");
		    continue;
                }
		for(i=0;i<FD_SETSIZE;i++)
		{
		    if(client[i].fd < 0)
		    {
		        client[i].fd = connectfd;
			client[i].addr = client_addr;
			printf("Yout got a connection from %s\n",inet_ntoa(client[i].addr.sin_addr));
			break;
		    }
		}
		if(i == FD_SETSIZE)
		    printf("Overfly connections");
		FD_SET(connectfd,&allset);
		if(connectfd > maxfd)
		    maxfd = connectfd;
		if(i > maxi)
		    maxi = i;
	    }
	    else
	    {
		for(i=0;i<=maxi;i++)
		{
		    if((sockfd = client[i].fd)<0)
		        continue;
                    if(FD_ISSET(sockfd,&rset))
		    {
			bzero(buf,BUFSIZE + 1);
			if((z = read(sockfd,buf,sizeof buf)) >0)
			{
      		  buf[z] = '\0';
            printf("num = %d received data:%s\n",z,buf);
			  if(z == 3 || z == 6)
			    {
				if(buf[0] == 'O' && buf[1] == 'N')
				{
	     		switch(buf[2])
		         	{
					case 'A':t_up(50,0);      printf("forward\n");break;
					case 'B':t_down(50,0);    printf("back\n");break;
					case 'C':t_left(50,0);    printf("left\n");break;
					case 'D':t_right(50,0);   printf("right\n");break;
					case 'E':t_stop(0);       printf("stop\n");break;
					case 'L':gimbal_pan(+GIMBAL_STEP);  break;//左
					case 'I':gimbal_pan(-GIMBAL_STEP);  break;//右
					case 'K':gimbal_tilt(-GIMBAL_STEP); break;//上（角度变小）
					case 'J':gimbal_tilt(+GIMBAL_STEP); break;//下（角度变大）
					default: t_stop(0);       printf("stop\n");break;
				    }
				}
				else
				{
				    t_stop(0);
				}
			    }
			    else if(z == 6)
			    {
				if(buf[2] == 0x00)
				{
				    switch(buf[3])
				    {
					case 0x01:t_up(50,0); printf("forward\n");break;
					case 0x02:t_down(50,0);    printf("back\n");break;
					case 0x03:t_left(50,0);    printf("left\n");break;
					case 0x04:t_right(50,0);   printf("right\n");break;
					case 0x00:t_stop(0);    printf("stop\n");break;
					default: break;
				    }
				    //digitalWrite(3, HIGH);
				}
				else
				{
				    //digitalWrite(3, LOW);
				    t_stop(0);
				}
			    }
			    else
			    {
				//digitalWrite(3, LOW);
				//MOTOR_GO_STOP;
					t_stop(0);
			    }
                        }
		        else
		        {
		            printf("disconnected by client!");
	                    close(sockfd);
	                    FD_CLR(sockfd,&allset);
	                    client[i].fd = -1;
		        }
	            }
	        }
            }
        }
    }
    close(listenfd);
    return 0;
}
