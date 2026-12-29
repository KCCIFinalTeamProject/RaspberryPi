#include "MainWindow.h"

#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QNetworkRequest>
#include <QPixmap>
#include <QUrl>
#include <QJsonDocument>
#include <QJsonObject>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <linux/spi/spidev.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>

static constexpr const char *DEV_PATH          = "/dev/ctrl_dev";
static constexpr const char *SPI_PATH          = "/dev/spidev0.0";
static constexpr const char *DEFAULT_JETSON_IP = "10.10.16.134";
static constexpr quint16     DRIVE_UDP_PORT    = 9000;
static constexpr quint16     SERVO_UDP_PORT    = 5005;
static constexpr uint32_t    SPI_SPEED_HZ      = 1000000;

static constexpr double      ADC_CENTER        = 2048.0;
static constexpr double      ADC_HALF_SPAN     = 2047.5;
static constexpr double      JOY_DEADZONE      = 0.08;
static constexpr double      MAX_LINEAR_VEL    = 0.20;  /* m/s (Jetson max 0.26) */
static constexpr double      MAX_ANGULAR_VEL   = 1.20;  /* rad/s (Jetson max 1.82) */

static constexpr int         SERVO_TICK_MS     = 20;    /* 50 Hz */
static constexpr qint64      DRIVE_PERIOD_MS   = 50;    /* 20 Hz */
static constexpr int         CENTER_PULSE_TICKS = 3;    /* 60 ms 동안 center:true 송신 */
static constexpr qint64      ACK_TIMEOUT_MS    = 1000;

/* 솔레노이드 발사 타이밍 (단발 / 점사 3발 / 연사) */
static constexpr qint64      SOL_PULSE_ON_MS   = 80;
static constexpr qint64      SOL_PULSE_OFF_MS  = 80;
static constexpr int         SOL_BURST_SHOTS   = 3;

namespace {
int clampInt(int v, int lo, int hi) {
    return std::max(lo, std::min(hi, v));
}

double clampDouble(double v, double lo, double hi) {
    return std::max(lo, std::min(hi, v));
}

double round4(double v) {
    return std::round(v * 10000.0) / 10000.0;
}

double adcToNormalized(int raw) {
    raw = clampInt(raw, 0, 4095);
    const double norm = clampDouble((static_cast<double>(raw) - ADC_CENTER) / ADC_HALF_SPAN, -1.0, 1.0);
    return (std::abs(norm) < JOY_DEADZONE) ? 0.0 : norm;
}

QString fireModeToJsonString(int mode) {
    switch (mode) {
    case CTRL_FIRE_MODE_BURST:  return QStringLiteral("burst");
    case CTRL_FIRE_MODE_AUTO:   return QStringLiteral("auto");
    case CTRL_FIRE_MODE_SINGLE:
    default:                    return QStringLiteral("single");
    }
}

QString fireModeToKorean(int mode) {
    switch (mode) {
    case CTRL_FIRE_MODE_BURST:  return QStringLiteral("점사");
    case CTRL_FIRE_MODE_AUTO:   return QStringLiteral("연사");
    case CTRL_FIRE_MODE_SINGLE:
    default:                    return QStringLiteral("단발");
    }
}
} // namespace

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , m_udpSocket(new QUdpSocket(this))
    , m_jetsonAddr(QString::fromLatin1(DEFAULT_JETSON_IP))
    , m_netManager(new QNetworkAccessManager(this)) {
    m_monoTimer.start();

    QWidget *central = new QWidget(this);
    QVBoxLayout *root = new QVBoxLayout(central);
    root->setContentsMargins(8, 6, 8, 6);
    root->setSpacing(6);

    /* 1. MJPEG 주소 입력 바 */
    QHBoxLayout *urlBar = new QHBoxLayout();
    m_urlEdit = new QLineEdit(this);
    m_urlEdit->setPlaceholderText(QString("http://%1:8080/?action=stream").arg(DEFAULT_JETSON_IP));
    m_urlEdit->setCompleter(nullptr);
    m_urlEdit->setInputMethodHints(Qt::ImhNoPredictiveText | Qt::ImhNoAutoUppercase);

    m_connectBtn = new QPushButton("접속", this);
    m_connectBtn->setMinimumHeight(32);

    urlBar->addWidget(new QLabel("MJPEG URL:", this));
    urlBar->addWidget(m_urlEdit, 1);
    urlBar->addWidget(m_connectBtn);
    root->addLayout(urlBar);

    /* 2. Jetson UDP 설정 및 제어 버튼 바 */
    QHBoxLayout *ctrlBar = new QHBoxLayout();
    m_jetsonIpEdit = new QLineEdit(QString::fromLatin1(DEFAULT_JETSON_IP), this);
    m_jetsonIpEdit->setMaximumWidth(130);
    m_jetsonIpEdit->setCompleter(nullptr);
    m_jetsonIpEdit->setInputMethodHints(Qt::ImhNoPredictiveText | Qt::ImhNoAutoUppercase);

    m_applyIpBtn = new QPushButton("적용", this);
    m_applyIpBtn->setMinimumHeight(32);

    m_servoModeBtn = new QPushButton("서보: VEL", this);
    m_servoModeBtn->setMinimumHeight(32);

    m_centerBtn = new QPushButton("중앙 (135°)", this);
    m_centerBtn->setMinimumHeight(32);

    m_fireModeBtn = new QPushButton("모드: 단발", this);
    m_fireModeBtn->setMinimumHeight(32);

    m_estopBtn = new QPushButton("E-STOP", this);
    m_estopBtn->setMinimumHeight(32);

    ctrlBar->addWidget(new QLabel("Jetson IP:", this));
    ctrlBar->addWidget(m_jetsonIpEdit);
    ctrlBar->addWidget(m_applyIpBtn);
    ctrlBar->addSpacing(6);
    ctrlBar->addWidget(m_servoModeBtn);
    ctrlBar->addWidget(m_centerBtn);
    ctrlBar->addWidget(m_fireModeBtn);
    ctrlBar->addStretch(1);
    ctrlBar->addWidget(m_estopBtn);
    root->addLayout(ctrlBar);

    /* 3. MJPEG 영상 출력 영역 */
    m_videoLabel = new QLabel("MJPEG Stream", this);
    m_videoLabel->setAlignment(Qt::AlignCenter);
    m_videoLabel->setMinimumHeight(160);
    m_videoLabel->setStyleSheet("background-color: #111111; color: #cccccc;");
    root->addWidget(m_videoLabel, 1);

    /* 4. 통신 및 제어 상태 표시 영역 */
    QGroupBox *telemetryBox = new QGroupBox("Control & Telemetry", this);
    QGridLayout *grid = new QGridLayout(telemetryBox);
    grid->setContentsMargins(8, 6, 8, 6);
    grid->setVerticalSpacing(4);

    m_driveLabel    = new QLabel("주행 (:9000): vx=0.00, wz=0.00 | ACK: 대기", this);
    m_servoLabel    = new QLabel("서보 270° (:5005): Pan=135.0°, Tilt=135.0° | STM: 대기", this);
    m_joyLabel      = new QLabel("조이스틱: J1(0.00, 0.00) | J2(0.00, 0.00)", this);
    m_solenoidLabel = new QLabel("솔레노이드 (BCM22/23): 모드=단발 | 상태=대기", this);

    QFont infoFont = m_driveLabel->font();
    infoFont.setPointSize(10);
    infoFont.setBold(true);

    m_driveLabel->setFont(infoFont);
    m_servoLabel->setFont(infoFont);
    m_joyLabel->setFont(infoFont);
    m_solenoidLabel->setFont(infoFont);

    grid->addWidget(m_driveLabel, 0, 0);
    grid->addWidget(m_servoLabel, 0, 1);
    grid->addWidget(m_joyLabel, 1, 0);
    grid->addWidget(m_solenoidLabel, 1, 1);
    root->addWidget(telemetryBox);

    /* 5. 장치 상태 표시 */
    m_statusLabel = new QLabel("Initializing...", this);
    root->addWidget(m_statusLabel);

    setCentralWidget(central);
    setWindowTitle("RPi Dual Controller (Drive :9000 / 270° Servo :5005)");

    connect(m_connectBtn, &QPushButton::clicked, this, &MainWindow::onConnectStream);
    connect(m_urlEdit, &QLineEdit::returnPressed, this, &MainWindow::onConnectStream);
    connect(m_applyIpBtn, &QPushButton::clicked, this, &MainWindow::onApplyJetsonIp);
    connect(m_jetsonIpEdit, &QLineEdit::returnPressed, this, &MainWindow::onApplyJetsonIp);
    connect(m_servoModeBtn, &QPushButton::clicked, this, &MainWindow::onToggleServoMode);
    connect(m_centerBtn, &QPushButton::clicked, this, &MainWindow::onCenterServo);
    connect(m_fireModeBtn, &QPushButton::clicked, this, &MainWindow::onCycleFireMode);
    connect(m_estopBtn, &QPushButton::clicked, this, &MainWindow::onToggleEstop);

    m_udpSocket->bind(QHostAddress(QHostAddress::AnyIPv4), 0);
    connect(m_udpSocket, &QUdpSocket::readyRead, this, &MainWindow::onUdpReadyRead);

    m_drvOk = initDevice();
    m_spiOk = initSpi(SPI_PATH);

    if (m_drvOk && m_drvFd >= 0) {
        refreshInitialState();
        m_drvNotifier = new QSocketNotifier(m_drvFd, QSocketNotifier::Read, this);
        connect(m_drvNotifier, &QSocketNotifier::activated, this, &MainWindow::onDriverEvent);
    }

    updateFireUi();
    updateEstopUi();
    updateStatusBar();

    /* 50 Hz 메인 제어 루프 (서보 :5005 50 Hz, 주행 :9000 20 Hz, 하트비트 겸용) */
    m_controlTimer = new QTimer(this);
    connect(m_controlTimer, &QTimer::timeout, this, &MainWindow::onControlTick);
    m_controlTimer->start(SERVO_TICK_MS);
}

MainWindow::~MainWindow() {
    if (m_controlTimer) {
        m_controlTimer->stop();
    }
    if (m_udpSocket) {
        m_solenoidOn = false;
        m_shotsRemaining = 0;
        m_centerTicksLeft = 0;
        sendDrivePacket(0.0, 0.0);
        sendServoPacket(0.0, 0.0);
        m_udpSocket->close();
    }
    if (m_streamReply) {
        m_streamReply->abort();
        m_streamReply->deleteLater();
        m_streamReply = nullptr;
    }
    if (m_spiFd >= 0) ::close(m_spiFd);
    if (m_drvFd >= 0) ::close(m_drvFd);
}

void MainWindow::onApplyJetsonIp() {
    const QString text = m_jetsonIpEdit->text().trimmed();
    QHostAddress addr(text);
    if (addr.isNull()) {
        updateStatusBar("잘못된 Jetson IP 형식입니다.");
        return;
    }
    m_jetsonAddr = addr;
    m_lastDriveAckMs = -1;
    m_lastServoAckMs = -1;
    updateStatusBar(QString("Jetson IP 변경됨: %1").arg(m_jetsonAddr.toString()));
}

void MainWindow::onToggleServoMode() {
    m_servoAbsMode = !m_servoAbsMode;
    m_servoModeBtn->setText(m_servoAbsMode ? "서보: ABS" : "서보: VEL");
}

void MainWindow::onCenterServo() {
    if (m_estop) {
        updateStatusBar("E-STOP 상태에서는 중앙 복귀를 실행할 수 없습니다.");
        return;
    }
    m_centerTicksLeft = CENTER_PULSE_TICKS;
    sendServoPacket(m_lastServoX, m_lastServoY);
}

void MainWindow::onCycleFireMode() {
    const int nextMode = (m_fireMode + 1) % CTRL_FIRE_MODE_COUNT;
    m_fireMode = nextMode;
    m_solenoidOn = false;
    m_shotsRemaining = 0;

    if (m_drvFd >= 0) {
        int val = nextMode;
        ::ioctl(m_drvFd, CTRL_IOC_SET_FIRE_MODE, &val);
    }

    updateFireUi();
    sendServoPacket(m_lastServoX, m_lastServoY);
}

void MainWindow::onToggleEstop() {
    if (!m_estop) {
        m_estop = true;
        m_solenoidOn = false;
        m_shotsRemaining = 0;
        m_centerTicksLeft = 0;
        updateEstopUi();
        updateFireUi();
        /* 두 포트(:9000, :5005)에 즉시 동기 송신 */
        sendDrivePacket(0.0, 0.0);
        sendServoPacket(0.0, 0.0);
        updateStatusBar("E-STOP 활성화됨 (주행/서보/솔레노이드 정지)");
        return;
    }

    /* 해제 전 두 조이스틱 중립 및 발사 버튼 해제 확인 */
    const bool sticksNeutral =
        std::abs(m_lastDriveX) < JOY_DEADZONE &&
        std::abs(m_lastDriveY) < JOY_DEADZONE &&
        std::abs(m_lastServoX) < JOY_DEADZONE &&
        std::abs(m_lastServoY) < JOY_DEADZONE;

    if (!sticksNeutral || m_fireButtonHeld) {
        updateStatusBar("E-STOP 해제 불가: 양쪽 조이스틱 중립 및 발사 버튼 해제를 확인하세요.");
        return;
    }

    m_estop = false;
    updateEstopUi();
    sendDrivePacket(0.0, 0.0);
    sendServoPacket(0.0, 0.0);
    updateStatusBar("E-STOP 해제됨");
}

void MainWindow::triggerSolenoidPress(qint64 nowMs) {
    if (m_estop) {
        return;
    }

    if (m_fireMode == CTRL_FIRE_MODE_SINGLE) {
        if (m_shotsRemaining == 0 && !m_solenoidOn) {
            m_shotsRemaining = 1;
            m_solenoidOn = true;
            m_solNextTransitionMs = nowMs + SOL_PULSE_ON_MS;
        }
    } else if (m_fireMode == CTRL_FIRE_MODE_BURST) {
        if (m_shotsRemaining == 0 && !m_solenoidOn) {
            m_shotsRemaining = SOL_BURST_SHOTS;
            m_solenoidOn = true;
            m_solNextTransitionMs = nowMs + SOL_PULSE_ON_MS;
        }
    } else if (m_fireMode == CTRL_FIRE_MODE_AUTO) {
        m_shotsRemaining = 0;
        if (!m_solenoidOn) {
            m_solenoidOn = true;
            m_solNextTransitionMs = nowMs + SOL_PULSE_ON_MS;
        }
    }
}

void MainWindow::updateSolenoidFsm(qint64 nowMs) {
    if (m_estop) {
        m_solenoidOn = false;
        m_shotsRemaining = 0;
        return;
    }

    if (m_fireMode == CTRL_FIRE_MODE_AUTO) {
        if (!m_fireButtonHeld) {
            m_solenoidOn = false;
            m_shotsRemaining = 0;
            return;
        }
        if (nowMs >= m_solNextTransitionMs) {
            m_solenoidOn = !m_solenoidOn;
            m_solNextTransitionMs = nowMs + (m_solenoidOn ? SOL_PULSE_ON_MS : SOL_PULSE_OFF_MS);
        }
        return;
    }

    if (m_shotsRemaining <= 0 && !m_solenoidOn) {
        return;
    }

    if (nowMs >= m_solNextTransitionMs) {
        if (m_solenoidOn) {
            m_solenoidOn = false;
            if (m_shotsRemaining > 0) {
                m_shotsRemaining--;
            }
            if (m_shotsRemaining > 0) {
                m_solNextTransitionMs = nowMs + SOL_PULSE_OFF_MS;
            }
        } else if (m_shotsRemaining > 0) {
            m_solenoidOn = true;
            m_solNextTransitionMs = nowMs + SOL_PULSE_ON_MS;
        }
    }
}

void MainWindow::sendDrivePacket(double driveX, double driveY) {
    if (!m_udpSocket || m_jetsonAddr.isNull()) {
        return;
    }

    const double vx = m_estop ? 0.0 : round4(driveY * MAX_LINEAR_VEL);
    /* ROS2 오른손 법칙: 좌회전(+wz), 우회전(-wz) */
    const double wz = m_estop ? 0.0 : round4(-driveX * MAX_ANGULAR_VEL);

    QJsonObject obj;
    obj.insert(QStringLiteral("vx"), vx);
    obj.insert(QStringLiteral("wz"), wz);
    obj.insert(QStringLiteral("estop"), m_estop);

    const QByteArray payload = QJsonDocument(obj).toJson(QJsonDocument::Compact);
    m_udpSocket->writeDatagram(payload, m_jetsonAddr, DRIVE_UDP_PORT);

    const qint64 nowMs = m_monoTimer.elapsed();
    QString ackText = QStringLiteral("대기");
    if (m_lastDriveAckMs >= 0 && (nowMs - m_lastDriveAckMs) <= ACK_TIMEOUT_MS) {
        ackText = m_driveAckOk
                      ? (m_driveAckEstop ? QStringLiteral("OK(ESTOP)") : QStringLiteral("OK"))
                      : QStringLiteral("ERR");
    }

    m_driveLabel->setText(
        QString("주행 (:%1): vx=%2, wz=%3 | ACK: %4")
            .arg(DRIVE_UDP_PORT)
            .arg(vx, 0, 'f', 2)
            .arg(wz, 0, 'f', 2)
            .arg(ackText));
}

void MainWindow::sendServoPacket(double servoX, double servoY) {
    if (!m_udpSocket || m_jetsonAddr.isNull()) {
        return;
    }

    const bool effCenter = (!m_estop && m_centerTicksLeft > 0);
    if (m_centerTicksLeft > 0) {
        m_centerTicksLeft--;
    }

    const double sx = m_estop ? 0.0 : round4(servoX);
    const double sy = m_estop ? 0.0 : round4(servoY);
    const bool effFire = (!m_estop && m_solenoidOn);

    QJsonObject obj;
    obj.insert(QStringLiteral("seq"), static_cast<qint64>(m_servoSeq));
    obj.insert(QStringLiteral("x"), sx);
    obj.insert(QStringLiteral("y"), sy);
    obj.insert(QStringLiteral("mode"), m_servoAbsMode ? QStringLiteral("abs") : QStringLiteral("vel"));
    obj.insert(QStringLiteral("center"), effCenter);
    obj.insert(QStringLiteral("estop"), m_estop);
    obj.insert(QStringLiteral("fire"), effFire);
    obj.insert(QStringLiteral("fire_mode"), fireModeToJsonString(m_fireMode));

    m_servoSeq = static_cast<uint32_t>(m_servoSeq + 1u);

    const QByteArray payload = QJsonDocument(obj).toJson(QJsonDocument::Compact);
    m_udpSocket->writeDatagram(payload, m_jetsonAddr, SERVO_UDP_PORT);

    const qint64 nowMs = m_monoTimer.elapsed();
    QString stmText = QStringLiteral("대기");
    if (m_lastServoAckMs >= 0 && (nowMs - m_lastServoAckMs) <= ACK_TIMEOUT_MS) {
        if (m_ackServoEstop) {
            stmText = QStringLiteral("ESTOP");
        } else {
            stmText = m_ackStmOk ? QStringLiteral("OK") : QStringLiteral("ERR");
        }
    }

    m_servoLabel->setText(
        QString("서보 270° (:%1): Pan=%2°, Tilt=%3° | STM: %4")
            .arg(SERVO_UDP_PORT)
            .arg(m_ackPanDeg, 0, 'f', 1)
            .arg(m_ackTiltDeg, 0, 'f', 1)
            .arg(stmText));
}

void MainWindow::onUdpReadyRead() {
    while (m_udpSocket && m_udpSocket->hasPendingDatagrams()) {
        QByteArray datagram;
        datagram.resize(static_cast<int>(m_udpSocket->pendingDatagramSize()));
        QHostAddress sender;
        quint16 senderPort = 0;
        const qint64 n = m_udpSocket->readDatagram(datagram.data(), datagram.size(), &sender, &senderPort);
        if (n <= 0) {
            continue;
        }

        const QJsonDocument doc = QJsonDocument::fromJson(datagram.trimmed());
        if (!doc.isObject()) {
            continue;
        }
        const QJsonObject obj = doc.object();
        const qint64 nowMs = m_monoTimer.elapsed();

        if (senderPort == DRIVE_UDP_PORT) {
            m_driveAckOk = obj.value(QStringLiteral("ok")).toBool(false);
            m_driveAckEstop = obj.value(QStringLiteral("estop")).toBool(false);
            m_lastDriveAckMs = nowMs;
        } else if (senderPort == SERVO_UDP_PORT) {
            if (obj.contains(QStringLiteral("pan_deg"))) {
                m_ackPanDeg = obj.value(QStringLiteral("pan_deg")).toDouble(m_ackPanDeg);
            }
            if (obj.contains(QStringLiteral("tilt_deg"))) {
                m_ackTiltDeg = obj.value(QStringLiteral("tilt_deg")).toDouble(m_ackTiltDeg);
            }
            m_ackStmOk = obj.value(QStringLiteral("stm_ok")).toBool(false);
            m_ackServoEstop = obj.value(QStringLiteral("estop")).toBool(false);
            m_lastServoAckMs = nowMs;
        }
    }
}

void MainWindow::updateFireUi() {
    const QString modeKor = fireModeToKorean(m_fireMode);
    m_fireModeBtn->setText(QString("모드: %1").arg(modeKor));

    QString stateText = QStringLiteral("대기");
    if (m_estop) {
        stateText = QStringLiteral("차단(E-STOP)");
        m_solenoidLabel->setStyleSheet("color: #c62828;");
    } else if (m_solenoidOn) {
        stateText = QStringLiteral("발사 중");
        m_solenoidLabel->setStyleSheet("color: #d84315;");
    } else if (m_fireButtonHeld) {
        stateText = QStringLiteral("트리거 눌림");
        m_solenoidLabel->setStyleSheet("color: #1565c0;");
    } else {
        m_solenoidLabel->setStyleSheet(QString());
    }

    m_solenoidLabel->setText(
        QString("솔레노이드 (BCM22/23): 모드=%1 | 상태=%2")
            .arg(modeKor)
            .arg(stateText));
}

void MainWindow::updateEstopUi() {
    if (m_estop) {
        m_estopBtn->setText("E-STOP 해제");
        m_estopBtn->setStyleSheet(
            "background-color: #d32f2f; color: white; font-weight: bold;");
    } else {
        m_estopBtn->setText("E-STOP");
        m_estopBtn->setStyleSheet(
            "background-color: #eeeeee; color: #b71c1c; font-weight: bold;");
    }
}

void MainWindow::updateStatusBar(const QString &note) {
    QString text = QString("DRV(%1): %2 | SPI(%3): %4 | Jetson: %5 (:%6 / :%7)")
                       .arg(DEV_PATH)
                       .arg(m_drvOk ? "OK" : "ERR")
                       .arg(SPI_PATH)
                       .arg(m_spiOk ? "OK" : "ERR")
                       .arg(m_jetsonAddr.toString())
                       .arg(DRIVE_UDP_PORT)
                       .arg(SERVO_UDP_PORT);
    if (!note.isEmpty()) {
        text += QString(" | %1").arg(note);
    }
    m_statusLabel->setText(text);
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
        dev_t devno = ::makedev(CTRL_DEV_MAJOR, 0);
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
    if (m_spiFd < 0 || ch < 0 || ch > 7) return static_cast<int>(ADC_CENTER);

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
        return static_cast<int>(ADC_CENTER);
    }
    return ((rx[1] & 0x0F) << 8) | rx[2];
}

void MainWindow::refreshInitialState() {
    struct ctrl_state st;
    std::memset(&st, 0, sizeof(st));
    if (::ioctl(m_drvFd, CTRL_IOC_GET_STATE, &st) == 0) {
        m_fireButtonHeld = (st.fire_pressed != 0);
        if (st.fire_mode >= 0 && st.fire_mode < CTRL_FIRE_MODE_COUNT) {
            m_fireMode = st.fire_mode;
        }
        m_lastFirePressCount = st.fire_press_count;
        m_lastModePressCount = st.mode_press_count;
    }
}

void MainWindow::onDriverEvent() {
    struct ctrl_state st;
    if (::read(m_drvFd, &st, sizeof(st)) != static_cast<ssize_t>(sizeof(st))) {
        return;
    }

    const qint64 nowMs = m_monoTimer.elapsed();
    bool immediateSend = false;

    const bool prevHeld = m_fireButtonHeld;
    m_fireButtonHeld = (st.fire_pressed != 0);

    if (st.mode_press_count != m_lastModePressCount ||
        (st.fire_mode >= 0 && st.fire_mode < CTRL_FIRE_MODE_COUNT && st.fire_mode != m_fireMode)) {
        m_lastModePressCount = st.mode_press_count;
        if (st.fire_mode >= 0 && st.fire_mode < CTRL_FIRE_MODE_COUNT) {
            m_fireMode = st.fire_mode;
        }
        m_solenoidOn = false;
        m_shotsRemaining = 0;
        immediateSend = true;
    }

    if (st.fire_press_count != m_lastFirePressCount) {
        m_lastFirePressCount = st.fire_press_count;
        triggerSolenoidPress(nowMs);
        immediateSend = true;
    } else if (prevHeld && !m_fireButtonHeld && m_fireMode == CTRL_FIRE_MODE_AUTO) {
        m_solenoidOn = false;
        m_shotsRemaining = 0;
        immediateSend = true;
    }

    updateFireUi();

    if (immediateSend) {
        sendServoPacket(m_lastServoX, m_lastServoY);
    }
}

void MainWindow::onControlTick() {
    const qint64 nowMs = m_monoTimer.elapsed();

    const int rawX1 = readAdcChannel(0);
    const int rawY1 = readAdcChannel(1);
    const int rawX2 = readAdcChannel(2);
    const int rawY2 = readAdcChannel(3);

    m_lastDriveX = adcToNormalized(rawX1);
    m_lastDriveY = adcToNormalized(rawY1);
    m_lastServoX = adcToNormalized(rawX2);
    m_lastServoY = adcToNormalized(rawY2);

    const bool prevSolOn = m_solenoidOn;
    updateSolenoidFsm(nowMs);
    if (prevSolOn != m_solenoidOn) {
        updateFireUi();
    }

    m_joyLabel->setText(
        QString("조이스틱: J1(%1, %2) | J2(%3, %4)")
            .arg(m_lastDriveX, 0, 'f', 2)
            .arg(m_lastDriveY, 0, 'f', 2)
            .arg(m_lastServoX, 0, 'f', 2)
            .arg(m_lastServoY, 0, 'f', 2));

    /* 서보 + 솔레노이드 채널: 50 Hz (20 ms) */
    sendServoPacket(m_lastServoX, m_lastServoY);

    /* 주행 채널: 20 Hz (50 ms) */
    if (nowMs - m_lastDriveSendMs >= DRIVE_PERIOD_MS) {
        m_lastDriveSendMs = nowMs;
        sendDrivePacket(m_lastDriveX, m_lastDriveY);
    }
}
