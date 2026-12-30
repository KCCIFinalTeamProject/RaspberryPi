#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <poll.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <linux/spi/spidev.h>

#include "ctrl_ioctl.h"

#define DEV_PATH                "/dev/ctrl_dev"
#define SPI_DEV_PATH            "/dev/spidev0.0"
#define SPI_SPEED_HZ            1000000

#define DEFAULT_JETSON_IP       "10.10.16.134"
#define DRIVE_UDP_PORT          9000
#define SERVO_UDP_PORT          5005

#define ADC_CENTER              2048.0
#define ADC_HALF_SPAN           2047.5
#define JOY_DEADZONE            0.08
#define MAX_LINEAR_VEL          0.20
#define MAX_ANGULAR_VEL         1.20

#define DRIVE_PERIOD_MS         50      /* 20 Hz */
#define SERVO_PERIOD_MS         20      /* 50 Hz */
#define FIRE_MIN_HOLD_TICKS     3       /* 짧은 탭 누락 방지 (60 ms) */

static volatile sig_atomic_t g_running = 1;

static void handle_signal(int sig)
{
    (void)sig;
    g_running = 0;
}

static int64_t monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000LL + (int64_t)(ts.tv_nsec / 1000000LL);
}

static const char *fire_mode_to_str(int mode)
{
    switch (mode) {
    case CTRL_FIRE_MODE_BURST:  return "burst";
    case CTRL_FIRE_MODE_AUTO:   return "auto";
    case CTRL_FIRE_MODE_SINGLE:
    default:                    return "single";
    }
}

static double clamp_double(double v, double lo, double hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static double normalize_adc(int raw)
{
    if (raw < 0) raw = 0;
    if (raw > 4095) raw = 4095;
    double norm = clamp_double(((double)raw - ADC_CENTER) / ADC_HALF_SPAN, -1.0, 1.0);
    return (fabs(norm) < JOY_DEADZONE) ? 0.0 : norm;
}

static int ensure_dev_node(void)
{
    if (access(DEV_PATH, F_OK) != 0) {
        dev_t devno = makedev(CTRL_DEV_MAJOR, 0);
        if (mknod(DEV_PATH, S_IRWXU | S_IRWXG | S_IRWXO | S_IFCHR, devno) < 0)
            return -1;
    }
    return 0;
}

static int spi_adc_init(const char *path, uint32_t speed_hz)
{
    uint8_t mode = SPI_MODE_0;
    uint8_t bits = 8;

    int fd = open(path, O_RDWR);
    if (fd < 0)
        return -1;

    if (ioctl(fd, SPI_IOC_WR_MODE, &mode) < 0 ||
        ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
        ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed_hz) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

/* MCP3208 단일 채널(0~7) 12-bit ADC 읽기 (0 ~ 4095) */
static int read_mcp3208_channel(int fd, uint8_t ch, int *out_val)
{
    if (fd < 0 || ch > 7 || !out_val)
        return -1;

    uint8_t tx[3];
    uint8_t rx[3] = {0};

    tx[0] = (uint8_t)(0x06 | ((ch >> 2) & 0x01));
    tx[1] = (uint8_t)((ch & 0x03) << 6);
    tx[2] = 0x00;

    struct spi_ioc_transfer tr;
    memset(&tr, 0, sizeof(tr));
    tr.tx_buf = (unsigned long)tx;
    tr.rx_buf = (unsigned long)rx;
    tr.len = 3;
    tr.speed_hz = SPI_SPEED_HZ;
    tr.bits_per_word = 8;

    if (ioctl(fd, SPI_IOC_MESSAGE(1), &tr) < 1)
        return -1;

    *out_val = ((rx[1] & 0x0F) << 8) | rx[2];
    return 0;
}

static void send_drive_udp(int sock, const struct sockaddr_in *addr, double drive_x, double drive_y, bool estop)
{
    char pkt[128];
    double vx = estop ? 0.0 : (drive_y * MAX_LINEAR_VEL);
    /* ROS2 규격: 좌회전(+wz), 우회전(-wz) */
    double wz = estop ? 0.0 : (-drive_x * MAX_ANGULAR_VEL);
    int len = snprintf(pkt, sizeof(pkt),
                       "{\"vx\":%.4f,\"wz\":%.4f,\"estop\":%s}",
                       vx, wz, estop ? "true" : "false");
    if (len > 0)
        (void)sendto(sock, pkt, (size_t)len, 0, (const struct sockaddr *)addr, sizeof(*addr));
}

static void send_servo_udp(int sock, const struct sockaddr_in *addr, uint32_t *seq,
                           double servo_x, double servo_y, bool center, bool estop,
                           bool fire, int fire_mode)
{
    char pkt[256];
    double sx = estop ? 0.0 : servo_x;
    double sy = estop ? 0.0 : servo_y;
    bool eff_center = estop ? false : center;
    bool eff_fire = estop ? false : fire;
    int len = snprintf(pkt, sizeof(pkt),
                       "{\"seq\":%u,\"x\":%.4f,\"y\":%.4f,\"mode\":\"vel\","
                       "\"center\":%s,\"estop\":%s,\"fire\":%s,\"fire_mode\":\"%s\"}",
                       *seq, sx, sy,
                       eff_center ? "true" : "false",
                       estop ? "true" : "false",
                       eff_fire ? "true" : "false",
                       fire_mode_to_str(fire_mode));
    *seq = (*seq + 1u);
    if (len > 0)
        (void)sendto(sock, pkt, (size_t)len, 0, (const struct sockaddr *)addr, sizeof(*addr));
}

int main(int argc, char *argv[])
{
    const char *jetson_ip = (argc >= 2) ? argv[1] : DEFAULT_JETSON_IP;

    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);

    if (ensure_dev_node() < 0)
        return 1;

    int drv_fd = open(DEV_PATH, O_RDWR | O_NONBLOCK);
    if (drv_fd < 0)
        return 1;

    int spi_fd = spi_adc_init(SPI_DEV_PATH, SPI_SPEED_HZ);

    int udp_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_sock < 0) {
        if (spi_fd >= 0) close(spi_fd);
        close(drv_fd);
        return 1;
    }

    int flags = fcntl(udp_sock, F_GETFL, 0);
    if (flags >= 0)
        fcntl(udp_sock, F_SETFL, flags | O_NONBLOCK);

    struct sockaddr_in drive_addr;
    memset(&drive_addr, 0, sizeof(drive_addr));
    drive_addr.sin_family = AF_INET;
    drive_addr.sin_port = htons(DRIVE_UDP_PORT);
    if (inet_pton(AF_INET, jetson_ip, &drive_addr.sin_addr) != 1) {
        close(udp_sock);
        if (spi_fd >= 0) close(spi_fd);
        close(drv_fd);
        return 1;
    }

    struct sockaddr_in servo_addr = drive_addr;
    servo_addr.sin_port = htons(SERVO_UDP_PORT);

    struct ctrl_state st;
    memset(&st, 0, sizeof(st));
    (void)ioctl(drv_fd, CTRL_IOC_GET_STATE, &st);

    int fire_mode = (st.fire_mode >= 0 && st.fire_mode < CTRL_FIRE_MODE_COUNT)
                        ? st.fire_mode
                        : CTRL_FIRE_MODE_SINGLE;
    bool fire_held = (st.fire_pressed != 0);
    int fire_min_ticks = 0;

    unsigned int last_fire_presses = st.fire_press_count;
    unsigned int last_mode_presses = st.mode_press_count;
    uint32_t servo_seq = 0;

    int64_t next_drive_ms = monotonic_ms();
    int64_t next_servo_ms = next_drive_ms;

    while (g_running) {
        struct pollfd pfd;
        pfd.fd = drv_fd;
        pfd.events = POLLIN;
        int ret = poll(&pfd, 1, 5);
        int64_t now_ms = monotonic_ms();

        if (ret > 0 && (pfd.revents & POLLIN)) {
            if (read(drv_fd, &st, sizeof(st)) == (ssize_t)sizeof(st)) {
                fire_held = (st.fire_pressed != 0);

                if (st.mode_press_count != last_mode_presses ||
                    (st.fire_mode >= 0 && st.fire_mode < CTRL_FIRE_MODE_COUNT && st.fire_mode != fire_mode)) {
                    last_mode_presses = st.mode_press_count;
                    if (st.fire_mode >= 0 && st.fire_mode < CTRL_FIRE_MODE_COUNT)
                        fire_mode = st.fire_mode;
                }

                if (st.fire_press_count != last_fire_presses) {
                    last_fire_presses = st.fire_press_count;
                    fire_min_ticks = FIRE_MIN_HOLD_TICKS;
                }
            }
        }

        int raw_x1 = 2048, raw_y1 = 2048, raw_x2 = 2048, raw_y2 = 2048;
        if (spi_fd >= 0) {
            (void)read_mcp3208_channel(spi_fd, 0, &raw_x1);
            (void)read_mcp3208_channel(spi_fd, 1, &raw_y1);
            (void)read_mcp3208_channel(spi_fd, 2, &raw_x2);
            (void)read_mcp3208_channel(spi_fd, 3, &raw_y2);
        }

        double dx = normalize_adc(raw_x1);
        double dy = normalize_adc(raw_y1);
        double sx = normalize_adc(raw_x2);
        double sy = normalize_adc(raw_y2);

        if (now_ms >= next_drive_ms) {
            send_drive_udp(udp_sock, &drive_addr, dx, dy, false);
            next_drive_ms = now_ms + DRIVE_PERIOD_MS;
        }

        if (now_ms >= next_servo_ms) {
            bool fire_cmd = fire_held || (fire_min_ticks > 0);
            if (fire_min_ticks > 0)
                fire_min_ticks--;
            send_servo_udp(udp_sock, &servo_addr, &servo_seq, sx, sy, false, false, fire_cmd, fire_mode);
            next_servo_ms = now_ms + SERVO_PERIOD_MS;
        }

        /* Drain UDP ACKs and mirror STM32 real sol_on state to BCM17 LED */
        char ack_buf[512];
        struct sockaddr_in rx_addr;
        socklen_t rx_len = sizeof(rx_addr);
        ssize_t rx_n;
        while ((rx_n = recvfrom(udp_sock, ack_buf, sizeof(ack_buf) - 1, 0,
                                (struct sockaddr *)&rx_addr, &rx_len)) > 0) {
            ack_buf[rx_n] = '\0';
            if (ntohs(rx_addr.sin_port) == SERVO_UDP_PORT) {
                int led_val = (strstr(ack_buf, "\"sol_on\":true") != NULL ||
                               strstr(ack_buf, "\"sol_on\": true") != NULL) ? 1 : 0;
                (void)ioctl(drv_fd, CTRL_IOC_SET_LED, &led_val);
            }
            rx_len = sizeof(rx_addr);
        }
    }

    /* Safe stop on exit */
    int led_off = 0;
    (void)ioctl(drv_fd, CTRL_IOC_SET_LED, &led_off);
    send_drive_udp(udp_sock, &drive_addr, 0.0, 0.0, false);
    send_servo_udp(udp_sock, &servo_addr, &servo_seq, 0.0, 0.0, false, false, false, fire_mode);

    close(udp_sock);
    if (spi_fd >= 0) close(spi_fd);
    close(drv_fd);
    return 0;
}
