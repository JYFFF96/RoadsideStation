#pragma once

#include <QPoint>
#include <QVector>
#include <QWidget>

// Canonical RoadsideStation frame: +X forward, +Y left, +Z up.
// The decoder of each LiDAR model must map its native axes to this frame.
struct CloudPointXYZI {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float intensity = 0.0f;
};

class PointCloudView final : public QWidget {
public:
    explicit PointCloudView(QWidget* parent = nullptr);
    void setCloud(QVector<CloudPointXYZI> cloud);
    void setModelLabel(const QString& name);
    void setCalibrated(bool calibrated);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    QVector<CloudPointXYZI> points_;
    QString label_;
    bool calibrated_ = false;
    QPoint previousMouse_;
    float yawDegrees_ = -35.0f;
    float tiltDegrees_ = 55.0f;
    float zoom_ = 1.0f;
};
