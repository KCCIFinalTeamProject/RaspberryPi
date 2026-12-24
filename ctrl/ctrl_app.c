#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <linux/spi/spidev.h>

#define DEV_PATH            "/dev/ctrl_dev"
#define SPI_DEV_PATH        "/dev/spidev0.0"
#define SPI_SPEED_HZ        1000000
#define DEV_MAJOR           230
#define DEV_MINOR           0
#define LISTEN_PORT         9000

#define CTRL_IOC_MAGIC      'R'
#define CTRL_IOC_SET_SOL    _IOW(CTRL_IOC_MAGIC, 1, int)
#define CTRL_IOC_GET_IR     _IOR(CTRL_IOC_MAGIC, 2, unsigned int)
#define CTRL_IOC_RST_IR     _IO(CTRL_IOC_MAGIC, 3)
#define CTRL_IOC_READ_DHT   _IOR(CTRL_IOC_MAGIC, 4, struct dht11_data)
#define CTRL_IOC_GET_STATE  _IOR(CTRL_IOC_MAGIC, 5, struct ctrl_state)

struct dht11_data {
    int temp_c;
    int humi_pct;
    int valid;
};

struct ctrl_state {
    int sol_state;
    unsigned int ir_count;
    unsigned int btn_sol_presses;
    unsigned int btn_rst_presses;
};

struct dual_joystick {
    int j1_x;
    int j1_y;
    int j2_x;
    int j2_y;
};

static int drv_fd = -1;
static int spi_fd = -1;
static volatile int client_sock = -1;
static volatile int running = 1;

static struct dual_joystick joy_state = {0, 0, 0, 0};

static pthread_mutex_t drv_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t net_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t spi_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t joy_mutex = PTHREAD_MUTEX_INITIALIZER;

static int ensure_dev_node(void)
{
    if (access(DEV_PATH, F_OK) != 0) {
        dev_t devno = (DEV_MAJOR << 8) | DEV_MINOR;
        if (mknod(DEV_PATH, S_IRWXU | S_IRWXG | S_IRWXO | S_IFCHR, devno) < 0) {
            perror("mknod()");
            return -1;
        }
    }
    return 0;
}

static int spi_adc_init(const char *path, uint32_t speed_hz)
{
    uint8_t mode = SPI_MODE_0;
    uint8_t bits = 8;

    int fd = open(path, O_RDWR);
    if (fd < 0) {
        perror("open spidev");
        return -1;
    }

    if (ioctl(fd, SPI_IOC_WR_MODE, &mode) < 0) {
        perror("SPI_IOC_WR_MODE");
        close(fd);
        return -1;
    }
    if (ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0) {
        perror("SPI_IOC_WR_BITS_PER_WORD");
        close(fd);
        return -1;
    }
    if (ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed_hz) < 0) {
        perror("SPI_IOC_WR_MAX_SPEED_HZ");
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

    /* Start bit(1) + SGL/DIFF(1) + D2..D0 */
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

    pthread_mutex_lock(&spi_mutex);
    int ret = ioctl(fd, SPI_IOC_MESSAGE(1), &tr);
    pthread_mutex_unlock(&spi_mutex);

    if (ret < 1)
        return -1;

    *out_val = ((rx[1] & 0x0F) << 8) | rx[2];
    return 0;
}

static void send_line_to_qt(const char *msg)
{
    pthread_mutex_lock(&net_mutex);
    if (client_sock >= 0) {
        if (send(client_sock, msg, strlen(msg), MSG_NOSIGNAL) <= 0) {
            close(client_sock);
            client_sock = -1;
        }
    }
    pthread_mutex_unlock(&net_mutex);
}

static void *joystick_thread(void *arg)
{
    (void)arg;
    char buf[128];

    while (running) {
        if (spi_fd < 0) {
            sleep(1);
            continue;
        }

        int x1 = 0, y1 = 0, x2 = 0, y2 = 0;
        if (read_mcp3208_channel(spi_fd, 0, &x1) == 0 &&
            read_mcp3208_channel(spi_fd, 1, &y1) == 0 &&
            read_mcp3208_channel(spi_fd, 2, &x2) == 0 &&
            read_mcp3208_channel(spi_fd, 3, &y2) == 0) {

            pthread_mutex_lock(&joy_mutex);
            int changed = (joy_state.j1_x != x1 || joy_state.j1_y != y1 ||
                           joy_state.j2_x != x2 || joy_state.j2_y != y2);
            joy_state.j1_x = x1;
            joy_state.j1_y = y1;
            joy_state.j2_x = x2;
            joy_state.j2_y = y2;
            pthread_mutex_unlock(&joy_mutex);

            if (changed) {
                snprintf(buf, sizeof(buf), "JOY:%d,%d,%d,%d\n", x1, y1, x2, y2);
                send_line_to_qt(buf);
            }
        }

        usleep(50000); /* 50ms(20Hz) 주기로 폴링 */
    }
    return NULL;
}

static void *event_thread(void *arg)
{
    (void)arg;
    struct pollfd pfd;
    struct ctrl_state st;
    unsigned int last_ir = 0;
    int last_sol = -1;
    char buf[64];

    while (running) {
        pfd.fd = drv_fd;
        pfd.events = POLLIN;
        int ret = poll(&pfd, 1, 1000);
        if (ret > 0 && (pfd.revents & POLLIN)) {
            if (read(drv_fd, &st, sizeof(st)) == (ssize_t)sizeof(st)) {
                if (st.ir_count != last_ir) {
                    last_ir = st.ir_count;
                    snprintf(buf, sizeof(buf), "IR:%u\n", st.ir_count);
                    send_line_to_qt(buf);
                }
                if (st.sol_state != last_sol) {
                    last_sol = st.sol_state;
                    snprintf(buf, sizeof(buf), "SOL:%d\n", st.sol_state);
                    send_line_to_qt(buf);
                }
            }
        }
    }
    return NULL;
}

static void *dht_thread(void *arg)
{
    (void)arg;
    struct dht11_data dht;
    char buf[64];

    while (running) {
        memset(&dht, 0, sizeof(dht));
        pthread_mutex_lock(&drv_mutex);
        int ret = ioctl(drv_fd, CTRL_IOC_READ_DHT, &dht);
        pthread_mutex_unlock(&drv_mutex);

        if (ret == 0 && dht.valid) {
            snprintf(buf, sizeof(buf), "DHT:%d,%d\n", dht.temp_c, dht.humi_pct);
            send_line_to_qt(buf);
        }
        sleep(2);
    }
    return NULL;
}

int main(void)
{
    if (ensure_dev_node() < 0)
        return 1;

    drv_fd = open(DEV_PATH, O_RDWR);
    if (drv_fd < 0) {
        perror("open /dev/ctrl_dev");
        return 1;
    }

    spi_fd = spi_adc_init(SPI_DEV_PATH, SPI_SPEED_HZ);
    if (spi_fd < 0) {
        printf("[WARN] MCP3208 SPI open failed (%s), joystick polling disabled\n", SPI_DEV_PATH);
    }

    int srv_fd = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(srv_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(LISTEN_PORT);

    if (bind(srv_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(srv_fd, 4) < 0) {
        perror("bind/listen");
        if (spi_fd >= 0) close(spi_fd);
        close(srv_fd);
        close(drv_fd);
        return 1;
    }

    pthread_t t_evt, t_dht, t_joy;
    pthread_create(&t_evt, NULL, event_thread, NULL);
    pthread_create(&t_dht, NULL, dht_thread, NULL);
    pthread_create(&t_joy, NULL, joystick_thread, NULL);
    pthread_detach(t_evt);
    pthread_detach(t_dht);
    pthread_detach(t_joy);

    printf("ctrl_app listening on port %d (MCP3208 on %s)...\n", LISTEN_PORT, SPI_DEV_PATH);

    while (1) {
        int cfd = accept(srv_fd, NULL, NULL);
        if (cfd < 0) continue;

        pthread_mutex_lock(&net_mutex);
        if (client_sock >= 0) close(client_sock);
        client_sock = cfd;
        pthread_mutex_unlock(&net_mutex);

        /* 접속 직후 최신 조이스틱 2개 값 즉시 전송 */
        struct dual_joystick snap;
        pthread_mutex_lock(&joy_mutex);
        snap = joy_state;
        pthread_mutex_unlock(&joy_mutex);
        char init_joy[128];
        snprintf(init_joy, sizeof(init_joy), "JOY:%d,%d,%d,%d\n",
                 snap.j1_x, snap.j1_y, snap.j2_x, snap.j2_y);
        send_line_to_qt(init_joy);

        char rx[256];
        while (1) {
            ssize_t n = recv(cfd, rx, sizeof(rx), 0);
            if (n <= 0) break;
        }

        pthread_mutex_lock(&net_mutex);
        if (client_sock == cfd) {
            close(cfd);
            client_sock = -1;
        }
        pthread_mutex_unlock(&net_mutex);
    }

    running = 0;
    if (spi_fd >= 0) close(spi_fd);
    close(srv_fd);
    close(drv_fd);
    return 0;
}
