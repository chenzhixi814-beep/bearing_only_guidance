// 串口底层。上层传入设备路径和波特率，获得可由 poll() 监听的描述符。
// SITL 可传入 PTY 从端路径，板端可传入物理串口路径。

// Linux 串口资源管理：独占打开、设置 8N1/无流控、读回检查、退出恢复。
// 这里只管理设备，不解析 MAVLink，也不执行飞控消息间隔恢复。
#ifndef ONBOARD_SERIAL_H
#define ONBOARD_SERIAL_H
#include <errno.h>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
// fd 为本实例持有的文件描述符；original 保存打开时的串口设置。
typedef struct {
    int fd;
    struct termios original;
} onboard_serial;
// 成功返回 0，失败返回 -1；只有全部检查通过后才把 fd 交给调用方。
// baud 单位为 bit/s；这里只设置本机串口，对端飞控必须事先配置为相同波特率。
static inline int onboard_serial_open(onboard_serial *s, const char *path,
                                      long baud) {
    s->fd = -1;
    if (baud != 57600 && baud != 115200 && baud != 460800 && baud != 921600) {
        errno = EINVAL;
        return -1;
    }
    // 非阻塞打开且不将串口作为本进程控制终端；上层用 poll 等待收发就绪。
    int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0)
        return -1;
    // flock 用于协作式互斥，TIOCEXCL 限制后续打开；不会驱逐已经打开的读者。
    // 因此仍需在启动前检查厂家程序或其他会话是否占用串口。
    if (flock(fd, LOCK_EX | LOCK_NB) || ioctl(fd, TIOCEXCL)) {
        close(fd);
        return -1;
    }
    // 修改前保存原始 termios，供正常退出或后续检查失败时恢复。
    if (tcgetattr(fd, &s->original)) {
        ioctl(fd, TIOCNXCL);
        close(fd);
        return -1;
    }
    // 原始字节模式：不做行缓冲或字符转换；禁用 XON/XOFF 软件流控。
    struct termios t = s->original;
    cfmakeraw(&t);
    t.c_iflag &= ~(IXON | IXOFF | IXANY);
    // 8 数据位、无校验、1 停止位；关闭 RTS/CTS 硬件流控和关闭时挂断。
    // CLOCAL 忽略调制解调器控制线，CREAD 启用接收。
    t.c_cflag = (t.c_cflag & ~(CSIZE | PARENB | CSTOPB | CRTSCTS | HUPCL)) |
                CS8 | CLOCAL | CREAD;
    // 读取不要求凑足最小字节数，也不设置 termios 读取超时；等待策略由上层负责。
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    // 将 CLI 的整数波特率转换成 termios 的 B* 常量。只有入口校验允许的四种速率会到达这里。
    speed_t speed = baud == 57600    ? B57600
                    : baud == 460800 ? B460800
                    : baud == 921600 ? B921600
                                     : B115200;
    if (cfsetispeed(&t, speed) || cfsetospeed(&t, speed)) {
        ioctl(fd, TIOCNXCL);
        close(fd);
        return -1;
    }
    if (tcsetattr(fd, TCSANOW, &t)) {
        ioctl(fd, TIOCNXCL);
        close(fd);
        return -1;
    }
    // 设置成功后重新读取，核对实际波特率、8N1 和流控状态。
    // 若设备未接受目标设置，尝试恢复原配置并关闭，不返回可用描述符。
    struct termios check;
    if (tcgetattr(fd, &check) || cfgetispeed(&check) != speed ||
        cfgetospeed(&check) != speed ||
        (check.c_cflag & (CSIZE | PARENB | CSTOPB | CRTSCTS)) != CS8 ||
        (check.c_iflag & (IXON | IXOFF | IXANY))) {
        int saved = errno ? errno : EIO;
        tcsetattr(fd, TCSANOW, &s->original);
        ioctl(fd, TIOCNXCL);
        close(fd);
        errno = saved;
        return -1;
    }
    s->fd = fd;
    return 0;
}
// 依次尝试恢复原 termios、解除独占并关闭；任一步失败返回 -1。
// fd 置 -1 后可重复调用；该函数不表示飞控消息间隔也已恢复。
static inline int onboard_serial_close(onboard_serial *s) {
    if (s->fd < 0)
        return 0;
    // 依次尝试三项清理；恢复 termios 失败时仍会尝试解除独占并关闭。
    int r = tcsetattr(s->fd, TCSANOW, &s->original);
    if (ioctl(s->fd, TIOCNXCL))
        r = -1;
    if (close(s->fd))
        r = -1;
    s->fd = -1;
    return r;
}
#endif
