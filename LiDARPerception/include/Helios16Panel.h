#pragma once

#include "Helios16Protocol.h"
#include <QWidget>
#include <QUdpSocket>
#include <QTimer>
#include <QVector>
#include <QLabel>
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
    explicit Helios16Panel(QWidget* parent = nullptr);
private:
    void bindPorts();
    void receiveMsop();
    void receiveDifop();
    void refreshDisplay();
    void receiveSample(const helios16::Sample& sample);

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
