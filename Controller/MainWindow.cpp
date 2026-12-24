#include "MainWindow.h"
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QNetworkRequest>
#include <QPixmap>
#include <QUrl>
#include <QDebug>
#include <algorithm>
#include <cmath>
#include <fcntl.h>
#include <unistd.h>
#include <linux/spi/spidev.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <cstring>

static constexpr const char *DEV_PATH       = "/dev/ctrl_dev";
static constexpr const char *SPI_PATH       = "/dev/spidev0.0";
static constexpr const char *JETSON_IP      = "10.42.0.1";
static constexpr quint16     JETSON_PORT    = 8089;
static constexpr uint32_t    SPI_SPEED_HZ   = 1000000;
static constexpr int         ADC_CENTER     = 2048;
static constexpr int         JOY_DEADZONE   = 180;
static constexpr int         SERVO_DEADZONE = 80;

namespace {
int clampInt(int v, int lo, int hi) {
    return std::max(lo, std::min(hi, v));
}

int adcToMotor100(int val) {
    val = clampInt(val, 0, 4095);
    const int diff = val - ADC_CENTER;
    if (std::abs(diff) <= JOY_DEADZONE) {
        return 0;
    }
    if (diff > 0) {
        const double scaled = static_cast<double>(diff - JOY_DEADZONE) /
                              static_cast<double>(4095 - ADC_CENTER - JOY_DEADZONE);
        return clampInt(static_cast<int>(std::lround(scaled * 100.0)), -100, 100);
    } else {
        const double scaled = static_cast<double>(diff + JOY_DEADZONE) /
                              static_cast<double>(ADC_CENTER - JOY_DEADZONE);
        return clampInt(static_cast<int>(std::lround(scaled * 100.0)), -100, 100);
    }
}

int adcToServoDeg(int val) {
    val = clampInt(val, 0, 4095);
    if (std::abs(val - ADC_CENTER) <= SERVO_DEADZONE) {
        return 90;
    }
    const int deg = static_cast<int>(std::lround((static_cast<double>(val) / 4095.0) * 180.0));
    return clampInt(deg, 0, 180);
}
} // namespace

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , m_jetsonSocket(new QTcpSocket(this))
    , m_netManager(new QNetworkAccessManager(this)) {
    QWidget *central = new QWidget(this);
    QVBoxLayout *root = new QVBoxLayout(central);
    root->setContentsMargins(8, 6, 8, 6);
    root->setSpacing(6);

    /* 1. MJPEG 주소 입력 바 (자동완성 비활성) */
    QHBoxLayout *urlBar = new QHBoxLayout();
    m_urlEdit = new QLineEdit(this);
    m_urlEdit->setPlaceholderText("http://10.42.0.1:8080/?action=stream");
    m_urlEdit->setCompleter(nullptr);
    m_urlEdit->setInputMethodHints(Qt::ImhNoPredictiveText | Qt::ImhNoAutoUppercase);

    m_connectBtn = new QPushButton("접속", this);
    m_connectBtn->setMinimumHeight(34);

    urlBar->addWidget(new QLabel("MJPEG URL:", this));
    urlBar->addWidget(m_urlEdit, 1);
    urlBar->addWidget(m_connectBtn);
    root->addLayout(urlBar);

    /* 2. MJPEG 영상 출력 영역 */
    m_videoLabel = new QLabel("MJPEG Stream", this);
    m_videoLabel->setAlignment(Qt::AlignCenter);
    m_videoLabel->setMinimumHeight(180);
    m_videoLabel->setStyleSheet("background-color: #111111; color: #cccccc;");
    root->addWidget(m_videoLabel, 1);

    /* 3. 센서 및 조이스틱 2개 ADC 값 표시 영역 */
    QGroupBox *sensorBox = new QGroupBox("Telemetry", this);
    QGridLayout *grid = new QGridLayout(sensorBox);
    grid->setContentsMargins(8, 6, 8, 6);
    grid->setVerticalSpacing(4);

    m_dhtLabel     = new QLabel("온습도: -- °C / -- %", this);
    m_irLabel      = new QLabel("IR 카운트: 0", this);
    m_joy1AdcLabel = new QLabel("조이스틱 1 (DC모터): X=0, Y=0", this);
    m_joy2AdcLabel = new QLabel("조이스틱 2 (서보): X=0, Y=0", this);

    QFont infoFont = m_dhtLabel->font();
    infoFont.setPointSize(11);
    infoFont.setBold(true);

    m_dhtLabel->setFont(infoFont);
    m_irLabel->setFont(infoFont);
    m_joy1AdcLabel->setFont(infoFont);
    m_joy2AdcLabel->setFont(infoFont);

    grid->addWidget(m_dhtLabel, 0, 0);
    grid->addWidget(m_irLabel, 0, 1);
    grid->addWidget(m_joy1AdcLabel, 1, 0);
    grid->addWidget(m_joy2AdcLabel, 1, 1);
    root->addWidget(sensorBox);

    /* 4. 장치 상태 표시 */
    m_statusLabel = new QLabel("Initializing...", this);
    root->addWidget(m_statusLabel);

    setCentralWidget(central);
    setWindowTitle("RPi Monitor");

    connect(m_connectBtn, &QPushButton::clicked, this, &MainWindow::onConnectStream);
    connect(m_urlEdit, &QLineEdit::returnPressed, this, &MainWindow::onConnectStream);

    connect(m_jetsonSocket, &QTcpSocket::connected,
            this, &MainWindow::onJetsonConnected);
    connect(m_jetsonSocket, &QTcpSocket::disconnected,
            this, &MainWindow::onJetsonDisconnected);

    m_reconnectTimer.start();
    m_jetsonSocket->connectToHost(QString::fromLatin1(JETSON_IP), JETSON_PORT);

    bool drvOk = initDevice();
    bool spiOk = initSpi(SPI_PATH);

    m_statusLabel->setText(
        QString("DRV(%1): %2 | SPI(%3): %4 | Jetson: Connecting...")
            .arg(DEV_PATH)
            .arg(drvOk ? "OK" : "ERR")
            .arg(SPI_PATH)
            .arg(spiOk ? "OK" : "ERR"));

    if (drvOk && m_drvFd >= 0) {
        refreshInitialState();
        m_drvNotifier = new QSocketNotifier(m_drvFd, QSocketNotifier::Read, this);
        connect(m_drvNotifier, &QSocketNotifier::activated, this, &MainWindow::onDriverEvent);

        m_dhtTimer = new QTimer(this);
        connect(m_dhtTimer, &QTimer::timeout, this, &MainWindow::onReadDhtTimer);
        m_dhtTimer->start(2000);
    }

    if (spiOk && m_spiFd >= 0) {
        m_joyTimer = new QTimer(this);
        connect(m_joyTimer, &QTimer::timeout, this, &MainWindow::onReadJoyTimer);
        m_joyTimer->start(50);
    }
}

MainWindow::~MainWindow() {
    if (m_jetsonSocket) {
        m_jetsonSocket->abort();
    }
    if (m_streamReply) {
        m_streamReply->abort();
        m_streamReply->deleteLater();
        m_streamReply = nullptr;
    }
    if (m_spiFd >= 0) ::close(m_spiFd);
    if (m_drvFd >= 0) ::close(m_drvFd);
}

void MainWindow::onJetsonConnected() {
    qDebug() << "Connected to Jetson" << JETSON_IP << JETSON_PORT;
}

void MainWindow::onJetsonDisconnected() {
    qDebug() << "Disconnected from Jetson";
}

void MainWindow::sendControlToJetson(int x1, int y1, int x2, int y2) {
    if (m_jetsonSocket->state() == QAbstractSocket::ConnectedState) {
        const int pan      = adcToServoDeg(x2);
        const int tilt     = adcToServoDeg(y2);
        const int throttle = adcToMotor100(y1);
        const int steer    = adcToMotor100(x1);
        const int left     = clampInt(throttle + steer, -100, 100);
        const int right    = clampInt(throttle - steer, -100, 100);

        const QByteArray pkt = QString("PAN@%1@TILT@%2@LEFT@%3@RIGHT@%4\n")
                                   .arg(pan).arg(tilt).arg(left).arg(right)
                                   .toLatin1();
        m_jetsonSocket->write(pkt);
        m_jetsonSocket->flush();
    } else if (m_jetsonSocket->state() == QAbstractSocket::UnconnectedState &&
               m_reconnectTimer.elapsed() >= 1000) {
        m_reconnectTimer.restart();
        m_jetsonSocket->connectToHost(QString::fromLatin1(JETSON_IP), JETSON_PORT);
    }
}

void MainWindow::onConnectStream() {
    if (m_streamReply) {
        m_streamReply->abort();
        m_streamReply->deleteLater();
        m_streamReply = nullptr;
        m_connectBtn->setText("접속");
        m_videoLabel->setText("Disconnected");
        return;
    }

    const QString raw = m_urlEdit->text().trimmed();
    if (raw.isEmpty()) {
        m_videoLabel->setText("MJPEG 주소를 입력하세요.");
        return;
    }

    const QUrl url(raw);
    if (!url.isValid() || url.scheme().isEmpty() || url.host().isEmpty()) {
        m_videoLabel->setText("올바르지 않은 URL 형식입니다.");
        return;
    }

    m_mjpegBuf.clear();
    m_hasFrame = false;

    QNetworkRequest req(url);
    req.setAttribute(QNetworkRequest::RedirectPolicyAttribute,
                     QNetworkRequest::NoLessSafeRedirectPolicy);

    m_streamReply = m_netManager->get(req);
    m_connectBtn->setText("해제");
    m_videoLabel->setText("Connecting...");

    connect(m_streamReply, &QNetworkReply::readyRead,
            this, &MainWindow::onStreamReadyRead);
    connect(m_streamReply, &QNetworkReply::finished,
            this, &MainWindow::onStreamFinished);
}

void MainWindow::onStreamReadyRead() {
    if (!m_streamReply) return;
    m_mjpegBuf.append(m_streamReply->readAll());
    extractAndRenderJpegs();
}

void MainWindow::onStreamFinished() {
    if (!m_streamReply) return;

    if (m_streamReply->error() != QNetworkReply::NoError &&
        m_streamReply->error() != QNetworkReply::OperationCanceledError) {
        m_videoLabel->setText("Stream error: " + m_streamReply->errorString());
    } else if (!m_hasFrame) {
        m_videoLabel->setText("Stream closed");
    }

    m_streamReply->deleteLater();
    m_streamReply = nullptr;
    m_connectBtn->setText("접속");
}

void MainWindow::extractAndRenderJpegs() {
    static const char soi[2] = { static_cast<char>(0xFF), static_cast<char>(0xD8) };
    static const char eoi[2] = { static_cast<char>(0xFF), static_cast<char>(0xD9) };

    while (true) {
        const int startIdx = m_mjpegBuf.indexOf(QByteArray(soi, 2));
        if (startIdx < 0) {
            if (m_mjpegBuf.size() > 1024 * 1024) {
                m_mjpegBuf.clear();
            }
            break;
        }

        if (startIdx > 0) {
            m_mjpegBuf.remove(0, startIdx);
        }

        const int endIdx = m_mjpegBuf.indexOf(QByteArray(eoi, 2), 2);
        if (endIdx < 0) {
            if (m_mjpegBuf.size() > 4 * 1024 * 1024) {
                m_mjpegBuf.clear();
            }
            break;
        }

        const int frameLen = endIdx + 2;
        const QByteArray jpgData = m_mjpegBuf.left(frameLen);
        m_mjpegBuf.remove(0, frameLen);

        QPixmap px;
        if (px.loadFromData(jpgData, "JPG")) {
            m_hasFrame = true;
            const QSize targetSize = m_videoLabel->size();
            if (targetSize.width() > 0 && targetSize.height() > 0) {
                m_videoLabel->setPixmap(
                    px.scaled(targetSize, Qt::KeepAspectRatio, Qt::SmoothTransformation));
            } else {
                m_videoLabel->setPixmap(px);
            }
        }
    }
}

bool MainWindow::initDevice() {
    if (::access(DEV_PATH, F_OK) != 0) {
        dev_t devno = ::makedev(230, 0);
        ::mknod(DEV_PATH, S_IRWXU | S_IRWXG | S_IRWXO | S_IFCHR, devno);
    }
    m_drvFd = ::open(DEV_PATH, O_RDWR | O_NONBLOCK);
    return (m_drvFd >= 0);
}

bool MainWindow::initSpi(const char *path) {
    m_spiFd = ::open(path, O_RDWR);
    if (m_spiFd < 0) return false;

    uint8_t mode = SPI_MODE_0;
    uint8_t bits = 8;
    uint32_t speed = SPI_SPEED_HZ;

    if (::ioctl(m_spiFd, SPI_IOC_WR_MODE, &mode) < 0) {
        ::close(m_spiFd); m_spiFd = -1; return false;
    }
    if (::ioctl(m_spiFd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0) {
        ::close(m_spiFd); m_spiFd = -1; return false;
    }
    if (::ioctl(m_spiFd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0) {
        ::close(m_spiFd); m_spiFd = -1; return false;
    }
    return true;
}

int MainWindow::readAdcChannel(int ch) {
    if (m_spiFd < 0 || ch < 0 || ch > 7) return 0;

    uint8_t tx[3] = {
        static_cast<uint8_t>(0x06 | ((ch >> 2) & 0x01)),
        static_cast<uint8_t>((ch & 0x03) << 6),
        0x00
    };
    uint8_t rx[3] = {0, 0, 0};

    struct spi_ioc_transfer tr;
    std::memset(&tr, 0, sizeof(tr));
    tr.tx_buf = static_cast<__u64>(reinterpret_cast<uintptr_t>(tx));
    tr.rx_buf = static_cast<__u64>(reinterpret_cast<uintptr_t>(rx));
    tr.len = 3;
    tr.speed_hz = SPI_SPEED_HZ;
    tr.bits_per_word = 8;

    if (::ioctl(m_spiFd, SPI_IOC_MESSAGE(1), &tr) < 1) {
        return 0;
    }
    return ((rx[1] & 0x0F) << 8) | rx[2];
}

void MainWindow::refreshInitialState() {
    struct ctrl_state st;
    std::memset(&st, 0, sizeof(st));
    if (::ioctl(m_drvFd, CTRL_IOC_GET_STATE, &st) == 0) {
        m_irLabel->setText(QString("IR 카운트: %1").arg(st.ir_count));
    }
}

void MainWindow::onDriverEvent() {
    struct ctrl_state st;
    if (::read(m_drvFd, &st, sizeof(st)) == static_cast<ssize_t>(sizeof(st))) {
        m_irLabel->setText(QString("IR 카운트: %1").arg(st.ir_count));
    }
}

void MainWindow::onReadJoyTimer() {
    const int x1 = readAdcChannel(0);
    const int y1 = readAdcChannel(1);
    const int x2 = readAdcChannel(2);
    const int y2 = readAdcChannel(3);

    m_joy1AdcLabel->setText(QString("조이스틱 1 (DC모터): X=%1, Y=%2").arg(x1).arg(y1));
    m_joy2AdcLabel->setText(QString("조이스틱 2 (서보): X=%1, Y=%2").arg(x2).arg(y2));

    sendControlToJetson(x1, y1, x2, y2);
}

void MainWindow::onReadDhtTimer() {
    struct dht11_data dht;
    std::memset(&dht, 0, sizeof(dht));
    if (::ioctl(m_drvFd, CTRL_IOC_READ_DHT, &dht) == 0 && dht.valid) {
        m_dhtLabel->setText(QString("온습도: %1 °C / %2 %").arg(dht.temp_c).arg(dht.humi_pct));
    }
}