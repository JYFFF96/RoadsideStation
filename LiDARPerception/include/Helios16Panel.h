#pragma once

#include "Helios16Protocol.h"
#include <QWidget>
#include <QUdpSocket>
#include <QTimer>
#include <QVector>
#include <QLabel>
#include <QHostAddress>
#include <QString>
#include <QPointF>

class Helios16CloudView final : public QWidget {
public:
    explicit Helios16CloudView(QWidget* parent = nullptr);
    void setCloud(const std::vector<helios16::PointXYZI>& points);
protected:
    void paintEvent(QPaintEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
    void mouseMoveEvent(QMouseEvent*) override;
    void wheelEvent(QWheelEvent*) override;
private:
    struct Vertex { float x, y, z, intensity; };
    QVector<Vertex> points_;
    QPoint lastMouse_;
    float yawDegrees_ = -42.f;
    float tiltDegrees_ = 24.f;
    float zoom_ = 1.0f;
};

class Helios16Panel final : public QWidget {
    Q_OBJECT
public:
    explicit Helios16Panel(QWidget* parent = nullptr,
                           quint16 msopPort = 6699, quint16 difopPort = 7788,
                           const QString& sourceIp = QString());
private:
    void bindPorts();
    void receiveMsop();
    void receiveDifop();
    void refreshDisplay();
    void receiveSample(const helios16::Sample& sample);

    quint16 msopPort_ = 6699;
    quint16 difopPort_ = 7788;
    QHostAddress sourceFilter_;
    QUdpSocket msop_;
    QUdpSocket difop_;
    QTimer renderTimer_;
    Helios16CloudView* view_ = nullptr;
    QLabel* status_ = nullptr;
    QLabel* calibration_ = nullptr;
    std::vector<helios16::PointXYZI> assembling_;
    std::vector<helios16::PointXYZI> latest_;
    helios16::DeviceInfo info_;
    std::uint64_t validPackets_ = 0, invalidPackets_ = 0, frames_ = 0;
    bool haveAzimuth_ = false;
    float previousAzimuth_ = 0.f;
};
