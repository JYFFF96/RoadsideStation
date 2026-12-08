#include "PointCloudView.h"
#include "PointCloudAxisHud.h"

#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <utility>

namespace {
constexpr double kPi = 3.14159265358979323846;
}

PointCloudView::PointCloudView(QWidget* parent) : QWidget(parent) {
    setMinimumSize(480, 350);
    setMouseTracking(true);
    setCursor(Qt::OpenHandCursor);
}

void PointCloudView::setCloud(QVector<CloudPointXYZI> cloud) {
    points_ = std::move(cloud);
    update();
}
void PointCloudView::setModelLabel(const QString& name) {
    label_ = name;
    update();
}
void PointCloudView::setCalibrated(bool calibrated) {
    calibrated_ = calibrated;
    update();
}

void PointCloudView::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.fillRect(rect(), QColor("#101923"));
    painter.setRenderHint(QPainter::Antialiasing, false);

    const double yaw = yawDegrees_ * kPi / 180.0;
    const double tilt = tiltDegrees_ * kPi / 180.0;
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    const double ct = std::cos(tilt), st = std::sin(tilt);
    const double scale = std::min(width(), height()) * 0.42 / 150.0 * zoom_;
    const QPointF origin(width() * 0.5, height() * 0.52);

    auto project = [&](double x, double y, double z) {
        // Identical rotation for data, ground grid and XYZ mini-axis.
        const double rx = x * cy - y * sy;
        const double ry = x * sy + y * cy;
        return QPointF(origin.x() + rx * scale,
                       origin.y() - (ry * st + z * ct) * scale);
    };
    painter.setPen(QPen(QColor("#344657"), 1));
    // Uniform ground-plane rings (same for 16- and 48-line sensors).
    for (int radius = 25; radius <= 150; radius += 25) {
        QPainterPath ring;
        for (int i = 0; i <= 120; ++i) {
            const double a = 2.0 * kPi * i / 120.0;
            const QPointF pt = project(radius * std::cos(a),
                                       radius * std::sin(a), 0.0);
            if (i == 0) ring.moveTo(pt); else ring.lineTo(pt);
        }
        painter.drawPath(ring);
    }
    painter.setPen(QPen(QColor("#455a70"), 1));
    painter.drawLine(project(-150, 0, 0), project(150, 0, 0));
    painter.drawLine(project(0, -150, 0), project(0, 150, 0));

    // Cap UI painting cost independently of wire protocol or channel count.
    const qsizetype stride = std::max<qsizetype>(1, points_.size() / 35000);
    for (qsizetype i = 0; i < points_.size(); i += stride) {
        const CloudPointXYZI& pt = points_.at(i);
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) ||
            !std::isfinite(pt.z)) continue;
        const QPointF screen = project(pt.x, pt.y, pt.z);
        if (!rect().contains(screen.toPoint())) continue;
        const float t = std::clamp((pt.z + 3.0f) / 8.0f, 0.0f, 1.0f);
        painter.setPen(QColor::fromRgbF(0.2f + 0.8f * t,
                                      0.85f - 0.2f * t,
                                      0.95f - 0.7f * t));
        painter.drawPoint(screen);
    }
    painter.setPen(QColor("#d4e1ed"));
    painter.drawText(12, 22, QString("%1 | X前 Y左 Z上").arg(label_));
    painter.drawText(12, 43, "左键旋转 | 滚轮缩放 | 双击复位");
    painter.drawText(12, height() - 12,
        QString("点数: %1 | %2").arg(points_.size()).arg(
            calibrated_ ? "DIFOP角度已解析，仍需实机验证" :
                          "仅平面/标称角度预览，非已标定三维点云"));

    // HUD shares the same yaw / tilt as the sensor's actual points.
    PointCloudAxisHud::draw(painter, rect(),
                           QPointF(cy, -sy * st),
                           QPointF(-sy, -cy * st),
                           QPointF(0.0, -ct));
}

void PointCloudView::mousePressEvent(QMouseEvent* e) {
    if (e->button() == Qt::LeftButton) {
        previousMouse_ = e->pos();
        setCursor(Qt::ClosedHandCursor);
        e->accept();
    }
}
void PointCloudView::mouseMoveEvent(QMouseEvent* e) {
    if (e->buttons() & Qt::LeftButton) {
        const QPoint delta = e->pos() - previousMouse_;
        yawDegrees_ += delta.x() * 0.6f;
        // Allow the camera to cross the XY horizon to view the cloud from below.
        // Keep 5 degrees away from a straight vertical end-on singularity.
        tiltDegrees_ = std::clamp(tiltDegrees_ + delta.y() * 0.4f, -85.0f, 85.0f);
        update();
        e->accept();
    }
    previousMouse_ = e->pos();
}
void PointCloudView::mouseReleaseEvent(QMouseEvent* e) {
    if (e->button() == Qt::LeftButton) {
        setCursor(Qt::OpenHandCursor);
        e->accept();
    }
}
void PointCloudView::mouseDoubleClickEvent(QMouseEvent* e) {
    yawDegrees_ = -35.0f;
    tiltDegrees_ = 55.0f;
    zoom_ = 1.0f;
    setCursor(Qt::OpenHandCursor);
    update();
    e->accept();
}
void PointCloudView::wheelEvent(QWheelEvent* e) {
    zoom_ = std::clamp(zoom_ * (e->angleDelta().y() > 0 ? 1.15f : 1.0f / 1.15f),
                       0.15f, 12.0f);
    update();
    e->accept();
}
