#pragma once
#include <QMainWindow>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QElapsedTimer>
#include <QSocketNotifier>
#include <QByteArray>
#include <QTcpSocket>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <sys/ioctl.h>
#include <cstdint>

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

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget *parent = nullptr);
    ~MainWindow() override;

private slots:
    void onConnectStream();
    void onStreamReadyRead();
    void onStreamFinished();
    void onDriverEvent();
    void onReadDhtTimer();
    void onReadJoyTimer();
    void onJetsonConnected();
    void onJetsonDisconnected();

private:
    bool initDevice();
    bool initSpi(const char *path);
    int readAdcChannel(int ch);
    void refreshInitialState();
    void extractAndRenderJpegs();
    void sendControlToJetson(int x1, int y1, int x2, int y2);

    int m_drvFd = -1;
    int m_spiFd = -1;
    bool m_hasFrame = false;

    QSocketNotifier *m_drvNotifier = nullptr;
    QTimer *m_dhtTimer = nullptr;
    QTimer *m_joyTimer = nullptr;

    QTcpSocket *m_jetsonSocket = nullptr;
    QElapsedTimer m_reconnectTimer;

    QNetworkAccessManager *m_netManager = nullptr;
    QNetworkReply *m_streamReply = nullptr;
    QByteArray m_mjpegBuf;

    QLineEdit *m_urlEdit = nullptr;
    QPushButton *m_connectBtn = nullptr;
    QLabel *m_videoLabel = nullptr;

    QLabel *m_dhtLabel = nullptr;
    QLabel *m_joy1AdcLabel = nullptr;
    QLabel *m_joy2AdcLabel = nullptr;
    QLabel *m_irLabel = nullptr;
    QLabel *m_statusLabel = nullptr;
};