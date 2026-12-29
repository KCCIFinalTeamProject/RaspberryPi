#pragma once

#include <QMainWindow>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QElapsedTimer>
#include <QSocketNotifier>
#include <QByteArray>
#include <QUdpSocket>
#include <QHostAddress>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <cstdint>

#include "../ctrl/ctrl_ioctl.h"

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

private slots:
    void onConnectStream();
    void onStreamReadyRead();
    void onStreamFinished();
    void onApplyJetsonIp();
    void onToggleServoMode();
    void onCenterServo();
    void onCycleFireMode();
    void onToggleEstop();
    void onDriverEvent();
    void onControlTick();
    void onUdpReadyRead();

private:
    bool initDevice();
    bool initSpi(const char *path);
    int readAdcChannel(int ch);
    void refreshInitialState();
    void extractAndRenderJpegs();

    void triggerSolenoidPress(qint64 nowMs);
    void updateSolenoidFsm(qint64 nowMs);
    void sendDrivePacket(double driveX, double driveY);
    void sendServoPacket(double servoX, double servoY);
    void updateFireUi();
    void updateEstopUi();
    void updateStatusBar(const QString &note = QString());

    int m_drvFd = -1;
    int m_spiFd = -1;
    bool m_drvOk = false;
    bool m_spiOk = false;
    bool m_hasFrame = false;

    QSocketNotifier *m_drvNotifier = nullptr;
    QTimer *m_controlTimer = nullptr;
    QElapsedTimer m_monoTimer;
    qint64 m_lastDriveSendMs = 0;

    QUdpSocket *m_udpSocket = nullptr;
    QHostAddress m_jetsonAddr;
    uint32_t m_servoSeq = 0;

    bool m_estop = false;
    bool m_servoAbsMode = false;    /* false: "vel" (기본), true: "abs" */
    int m_centerTicksLeft = 0;

    /* 최신 정규화 조이스틱 값 (-1.0 ~ +1.0) */
    double m_lastDriveX = 0.0;
    double m_lastDriveY = 0.0;
    double m_lastServoX = 0.0;
    double m_lastServoY = 0.0;

    /* 솔레노이드 상태 머신 (BCM22: 발사, BCM23: 단발/점사/연사) */
    int m_fireMode = CTRL_FIRE_MODE_SINGLE;
    bool m_fireButtonHeld = false;
    bool m_solenoidOn = false;
    int m_shotsRemaining = 0;
    qint64 m_solNextTransitionMs = 0;
    unsigned int m_lastFirePressCount = 0;
    unsigned int m_lastModePressCount = 0;

    /* ACK 수신 상태 */
    bool m_driveAckOk = false;
    bool m_driveAckEstop = false;
    qint64 m_lastDriveAckMs = -1;

    double m_ackPanDeg = 135.0;
    double m_ackTiltDeg = 135.0;
    bool m_ackStmOk = false;
    bool m_ackServoEstop = false;
    qint64 m_lastServoAckMs = -1;

    /* MJPEG 스트림 */
    QNetworkAccessManager *m_netManager = nullptr;
    QNetworkReply *m_streamReply = nullptr;
    QByteArray m_mjpegBuf;

    /* UI 위젯 */
    QLineEdit *m_urlEdit = nullptr;
    QPushButton *m_connectBtn = nullptr;
    QLineEdit *m_jetsonIpEdit = nullptr;
    QPushButton *m_applyIpBtn = nullptr;
    QPushButton *m_servoModeBtn = nullptr;
    QPushButton *m_centerBtn = nullptr;
    QPushButton *m_fireModeBtn = nullptr;
    QPushButton *m_estopBtn = nullptr;
    QLabel *m_videoLabel = nullptr;

    QLabel *m_driveLabel = nullptr;
    QLabel *m_servoLabel = nullptr;
    QLabel *m_joyLabel = nullptr;
    QLabel *m_solenoidLabel = nullptr;
    QLabel *m_statusLabel = nullptr;
};
