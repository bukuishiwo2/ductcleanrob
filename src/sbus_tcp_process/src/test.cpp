#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <cstring>
#include <cstdio>
#include <deque>
#include <algorithm>


#define SBUS_FRAME_LEN 25
#define SBUS_HEADER 0x0F
#define SBUS_FOOTER 0x00

void print_hex(const uint8_t* data, int len)
{
    for (int i = 0; i < len; i++) {
        printf("%02X ", data[i]);
    }
    printf("\n");
}

int main()
{
    const char* dev = "/dev/ttyUSB0";

    int fd = open(dev, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        perror("打开串口失败");
        return -1;
    }

    struct termios tty;
    memset(&tty, 0, sizeof tty);
    if (tcgetattr(fd, &tty) != 0) {
        perror("tcgetattr失败");
        close(fd);
        return -1;
    }

    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    tty.c_lflag = 0;
    tty.c_iflag = 0;
    tty.c_oflag = 0;

    tty.c_cc[VMIN] = 1;  // 一次读取1字节，方便帧同步
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        perror("tcsetattr失败");
        close(fd);
        return -1;
    }

    std::cout << "开始读取串口数据..." << std::endl;

    std::deque<uint8_t> buffer;

    while (true)
    {
        uint8_t byte;
        ssize_t n = read(fd, &byte, 1);
        if (n < 0) {
            perror("读取错误");
            break;
        }
        else if (n == 0) {
            usleep(1000);
            continue;
        }

        buffer.push_back(byte);

        // 保证buffer最大长度不超过25*2（防止无限增长）
        while (buffer.size() > SBUS_FRAME_LEN * 2) {
            buffer.pop_front();
        }

        // 找帧头，检查是否有完整帧
        while (buffer.size() >= SBUS_FRAME_LEN) {
            // 找到第一个帧头
            auto it = std::find(buffer.begin(), buffer.end(), SBUS_HEADER);
            if (it == buffer.end()) {
                buffer.clear();  // 没找到帧头，丢弃
                break;
            }

            // 删除帧头之前的所有数据
            while (buffer.begin() != it) {
                buffer.pop_front();
            }

            // 判断是否有完整一帧
            if (buffer.size() < SBUS_FRAME_LEN) {
                // 不足一帧，等待更多数据
                break;
            }

            // 检查帧尾
            if (buffer[SBUS_FRAME_LEN - 1] == SBUS_FOOTER) {
                // 完整帧，打印
                uint8_t frame[SBUS_FRAME_LEN];
                for (int i = 0; i < SBUS_FRAME_LEN; i++) {
                    frame[i] = buffer[i];
                }
                std::cout << "检测到完整 SBUS 帧: ";
                print_hex(frame, SBUS_FRAME_LEN);

                // 弹出这帧数据
                for (int i = 0; i < SBUS_FRAME_LEN; i++) {
                    buffer.pop_front();
                }
            }
            else {
                // 不是合法帧尾，丢弃这个帧头，继续找下一个
                buffer.pop_front();
            }
        }
    }

    close(fd);
    return 0;
}
