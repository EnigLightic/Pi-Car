#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <errno.h>
#include <string.h>
#include <netdb.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <wiringPi.h>
#include <softPwm.h>
#include <sys/select.h>
#include <sys/time.h>

#define BufSize 512 // 缓冲区大小定义

/* 电机控制引脚定义 */
int PWMA = 1; // PWM A电机的引脚
int AIN1 = 2; // 电机A的方向控制引脚1
int AIN2 = 3; // 电机A的方向控制引脚2
int PWMB = 4; // PWM B电机的引脚
int BIN1 = 5; // 电机B的方向控制引脚1
int BIN2 = 6; // 电机B的方向控制引脚2

/*
 * 电机前进函数
 * @param speed 速度值 (0-100)
 * @param t_time 运行时间 (毫秒)
 */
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

/*
 * 电机停止函数
 * @param t_time 停止持续时间 (毫秒)
 */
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

/*
 * 电机后退函数
 * @param speed 速度值 (0-100)
 * @param t_time 运行时间 (毫秒)
 */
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

/* 客户端连接结构体定义 */
typedef struct client_info{
    int fd;                 // 客户端套接字文件描述符
    struct sockaddr_in addr; // 客户端网络地址信息
} CLIENT;

int main(int argc, char*argv[])
{
    int sockfd,               // 监听套接字
        client_fd,            // 客户端连接套接字
        maxfd = 0,            // 最大文件描述符值
        i, ret,
        maxi = -1;            // 用于记录客户端套接字的临时变量
    int addrlen;              // 最大文件描述符
    char buf[BufSize];        // 客户端网络地址信息长度
    fd_set set;               // 用于监听的文件描述符集合
    struct sockaddr_in server_addr, // 服务器端地址结构体
                    client_addr; // 客户端地址结构体
    struct timeval timeout;   // 超时时间
    int portnumber;           // 端口号
    int yes = 1;              // 用于设置 SO_REUSEADDR 选项
    int len;
    int nread;                // 用于保存 select 调用返回的活跃描述符数量
    int client[FD_SETSIZE];   // 存放连接到服务器的客户端套接字
    CLIENT client_info[FD_SETSIZE]; // 客户端数组，用于管理各个客户端连接
    char *endptr;

    /* 树莓派引脚初始化 */
    wiringPiSetup();

    /* 设置引脚为输出模式 */
    pinMode(1, OUTPUT); // PWMA - 电机A的PWM输出
    pinMode(2, OUTPUT); // AIN2 - 电机A的方向控制
    pinMode(3, OUTPUT); // AIN1 - 电机A的方向控制
    pinMode(4, OUTPUT); // PWMB - 电机B的PWM输出
    pinMode(5, OUTPUT); // BIN2 - 电机B的方向控制
    pinMode(6, OUTPUT); // BIN1 - 电机B的方向控制

    /* 初始化PWM输出 */
    softPwmCreate(PWMA, 0, 100); // 创建控制A的软件PWM，范围0-100
    softPwmCreate(PWMB, 0, 100); // 创建控制B的软件PWM，范围0-100

    /* 检查命令行参数，确保提供了端口号 */
    if (argc < 2) {
        printf("Usage: add portnumber\n");
        exit(1);
    }

    /* 将端口号字符串转换为整数并检查有效性 */
    if ((portnumber = atoi(argv[1])) < 0)
    {
        printf("Error: invalid port\n");
        exit(1);
    }

    /* 创建套接字 (IPv4, TCP, SOCK_STREAM) */
    if ((sockfd = socket(AF_INET, SOCK_STREAM, 0)) == -1)
    {
        printf("Create Error\n");
        exit(1);
    }

    /* 初始化服务器地址结构体 */
    memset(&server_addr, 0, sizeof server_addr);
    server_addr.sin_family = AF_INET; // 使用IPv4地址
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY); // 绑定到所有可用的本地地址
    server_addr.sin_port = htons(portnumber); // 绑定到指定端口(主机字节序转网络字节序)

    /* 绑定套接字到指定的地址和端口 */
    if (bind(sockfd, (struct sockaddr *)(&server_addr), sizeof(server_addr)) == -1)
    {
        printf("bind Error\n");
        exit(1);
    }

    /* 开始监听连接请求，最大连接数设置为10 */
    if (listen(sockfd, 10) == -1)
    {
        printf("listen Error\n");
        exit(1);
    }

    /* 初始化客户端数组，全部设为 -1 (表示未使用) */
    for (i = 0; i < FD_SETSIZE; i++)
    {
        client[i] = -1;
    }

    /* 初始化文件描述符集合 */
    FD_ZERO(&set);           // 清空集合
    FD_SET(sockfd, &set);    // 将监听套接字加入集合
    maxfd = sockfd;          // 更新最大文件描述符

    printf("Waiting for the client's request...\n");

    /* 主循环，处理客户端连接和数据 */
    while (1)
    {
        FD_ZERO(&set);           // 每次循环需要重置集合 (select会改变集合)
        FD_SET(sockfd, &set);    // 添加监听套接字
        maxfd = sockfd;          // 重置最大文件描述符 (因为集合被清空了)

        /* 将现有的客户端套接字加入到监视集合中 */
        for (i = 0; i < FD_SETSIZE; i++)
        {
            if (client[i] != -1) {
                FD_SET(client[i], &set);
                if (client[i] > maxfd) {
                    maxfd = client[i];
                }
            }
        }

        timeout.tv_sec = 1;      // 设置超时时间为1秒
        timeout.tv_usec = 0;

        nread = select(maxfd + 1, &set, NULL, NULL, &timeout); // 等待读写事件

        if (nread == 0) {
            // 超时，无事件发生
            continue;
        }
        else if (nread < 0) {
            // select出错
            printf("select failed!\n");
            break;
        }
        else
        {
            // 有事件发生

            // 检查是否有新的客户端连接请求
            if (FD_ISSET(sockfd, &set))
            {
                // 接受连接
                len = sizeof(struct sockaddr_in);
                if ((client_fd = accept(sockfd, (struct sockaddr *)(&client_addr), &len)) == -1)
                {
                    printf("accept error!\n");
                    continue;
                }

                // 将新连接加入到客户端数组
                for (i = 0; i < FD_SETSIZE; i++)
                {
                    if (client[i] < 0)
                    {
                        client[i] = client_fd;
                        client_info[i].fd = client_fd;
                        client_info[i].addr = client_addr;
                        printf("You got a connection from %s, port=%d\n", inet_ntoa(client_info[i].addr.sin_addr));
                        break;
                    }
                }
                // 检查是否超过最大连接数
                if (i == FD_SETSIZE) {
                    printf("Too many connections!\n");
                }
                FD_SET(client_fd, &set); // 将新连接加入监视集合
                if (client_fd > maxfd) {
                    maxfd = client_fd;   // 更新最大文件描述符
                }
                if (i > maxi) {
                    maxi = i;
                }
            }
            else // 处理已连接客户端的数据
            {
                for (i = 0; i <= maxi; i++)
                {
                    if ((sockfd = client[i].fd) < 0) // 跳过无效客户端
                        continue;

                    // 检查是否有数据可读 (有新数据到达)
                    if (FD_ISSET(sockfd, &set))
                    {
                        memset(buf, 0, BufSize); // 清空缓冲区
                        // 读取客户端数据
                        if ((nread = read(sockfd, buf, sizeof buf)) > 0)
                        {
                            buf[nread] = '\0'; // 添加字符串结束符
                            printf("From %d received data->%s \n", sockfd, buf);

                            // 处理字符串形式的控制命令
                            if (nread == 3)
                            {
                                if (buf[0] == '0' && buf[1] == 'x')
                                {
                                    // 根据第3个字符执行控制命令
                                    switch (buf[2])
                                    {
                                        case '1': t_up(50, 10); printf("Forward\n"); break;
                                        case '2': t_down(50, 10); printf("Back\n"); break;
                                        case '3': t_left(50, 10); printf("Left\n"); break;
                                        case '4': t_right(50, 10); printf("Right\n"); break;
                                        case '5': t_stop(10); printf("Stop\n"); break;
                                        default: printf("Error\n"); break;
                                    }
                                }
                                else
                                {
                                    t_stop(10); // 指令无效，停止电机
                                }
                            }
                            // 处理数字形式的控制命令
                            if (buf[0] == '0')
                            {
                                if (buf[1] == '0')
                                {
                                    // 根据第3个字符执行控制命令
                                    switch (buf[2])
                                    {
                                        case '1': t_up(50, 10); printf("Forward\n"); break;
                                        case '2': t_down(50, 10); printf("Back\n"); break;
                                        case '3': t_left(50, 10); printf("Left\n"); break;
                                        case '4': t_right(50, 10); printf("Right\n"); break;
                                        case '5': t_stop(10); printf("Stop\n"); break;
                                        default: printf("Error\n"); break;
                                    }
                                    // digitalWrite(3, LOW); // 注释：未启用此功能
                                    // digitalWrite(4, LOW); // 注释：未启用此功能
                                }
                                else // 其他无效指令，停止电机
                                {
                                    // digitalWrite(3, LOW); // 注释：未启用此功能
                                    // digitalWrite(4, LOW); // 注释：未启用此功能
                                    t_stop(10);
                                }
                            }
                            else // 处理未定义或错误的指令
                            {
                                printf("Command not recognized!\n");
                            }
                        }
                        else if (nread == 0) // 客户端关闭连接
                        {
                            printf("client is disconnected!\n");
                            FD_CLR(sockfd, &set); // 从集合中移除
                            client[i] = -1;       // 标记为无效
                        }
                    }
                }
            }
        }
    }
    close(client_fd); // 关闭监听套接字
}
