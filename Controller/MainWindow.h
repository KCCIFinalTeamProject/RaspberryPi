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

    void sendDrivePacket(double driveX, double driveY);
    void sendServoPacket(double servoX, double servoY);
    void setFireLed(bool on);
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

    /* 솔레노이드 트리거 및 발사 모드 (BCM22: 발사 트리거, BCM23: 단발/점사/연사, 실제 발사/카운트는 STM32 ACK 기준) */
    int m_fireMode = CTRL_FIRE_MODE_SINGLE;
    bool m_fireButtonHeld = false;
    bool m_ledOn = false;
    int m_fireMinHoldTicks = 0;     /* 짧은 탭 누락 방지용 최소 유지 틱 */
    unsigned int m_lastFirePressCount = 0;
    unsigned int m_lastModePressCount = 0;
    unsigned int m_shotCount = 0;   /* STM32 실제 솔레노이드 누적 발사 횟수 */

    /* ACK 수신 상태 */
    bool m_driveAckOk = false;
    bool m_driveAckEstop = false;
    qint64 m_lastDriveAckMs = -1;

    double m_ackPanDeg = 135.0;
    double m_ackTiltDeg = 135.0;
    bool m_ackStmOk = false;
    bool m_ackServoEstop = false;
    bool m_ackSolOn = false;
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
    QLabel *m_joy1Label = nullptr;
    QLabel *m_joy2Label = nullptr;
    QLabel *m_solenoidLabel = nullptr;
    QLabel *m_statusLabel = nullptr;
};
