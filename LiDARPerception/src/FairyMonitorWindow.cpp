#include "FairyMonitorWindow.h"
#include "FairyProtocol.h"
#include "PointCloudAxisHud.h"

#include <QByteArray>
#include <QHostAddress>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QPainter>
#include <QPaintEvent>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QPainterPath>
#include <cmath>
#include <QPen>
#include <QVBoxLayout>
#include <QtMath>

#include <algorithm>
#include <array>
#include <cstdint>
#include <utility>

PointOverview::PointOverview(QWidget* parent) : QWidget(parent) {
    setMinimumSize(480, 350);
    setMouseTracking(true);
    setCursor(Qt::OpenHandCursor);
}

void PointOverview::setPoints(QVector<QPointF> points) {
    points_ = std::move(points);
    update();
}

void PointOverview::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.fillRect(rect(), QColor("#101923"));
    p.setRenderHint(QPainter::Antialiasing, false);

    // Orbit camera for a planar, uncalibrated XY sample preview. All source
    // points remain z=0: rotation changes the VIEW, not the point geometry.
    const double yaw = qDegreesToRadians(static_cast<double>(yawDegrees_));
    const double tilt = qDegreesToRadians(static_cast<double>(tiltDegrees_));
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    const double ct = std::cos(tilt), st = std::sin(tilt);
    const double scale = std::min(width(), height()) * 0.42 / 150.0 * zoom_;
    const QPointF center(width() * 0.5, height() * 0.52);
    auto project = [&](double x, double y, double z = 0.0) -> QPointF {
        const double rx = x * cy - y * sy;
        const double ry = x * sy + y * cy;
        return QPointF(center.x() + rx * scale,
                       center.y() - (ry * st + z * ct) * scale);
    };

    p.setPen(QPen(QColor("#344657"), 1));
    constexpr int circleSegments = 120;
    for (int radius = 25; radius <= 150; radius += 25) {
        QPainterPath ring;
        for (int i = 0; i <= circleSegments; ++i) {
            const double angle = i * 2.0 * 3.14159265358979323846 / circleSegments;
            const QPointF pt = project(radius * std::cos(angle),
                                       radius * std::sin(angle));
            if (i == 0) ring.moveTo(pt);
            else ring.lineTo(pt);
        }
        p.drawPath(ring);
    }
    p.setPen(QPen(QColor("#455a70"), 1));
    p.drawLine(project(-150, 0), project(150, 0));
    p.drawLine(project(0, -150), project(0, 150));

    p.setPen(QPen(QColor("#5bd8ad"), 2));
    for (const auto& xy : points_) {
        const QPointF px = project(xy.x(), xy.y());
        if (rect().contains(px.toPoint())) p.drawPoint(px);
    }
    p.setPen(QColor("#bcd0dc"));
    p.drawText(12, 22, "Fairy 48TX | XY preview (UNCALIBRATED)");
    p.drawText(12, 42, "左键拖动旋转 | 滚轮缩放 | 双击恢复视角");
    p.drawText(12, height() - 12,
               "XY 平面预览；尚未应用垂直角/水平角校准，非真实三维点云");

    // Bottom-left axes share exactly the same camera projection as the grid.
    // Project unit world basis vectors instead of inventing Z measurements.
    PointCloudAxisHud::draw(p, rect(),
        QPointF(cy, -sy * st), QPointF(-sy, -cy * st),
        QPointF(0.0, -ct));
}

void PointOverview::mousePressEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton) {
        lastMousePos_ = event->pos();
        setCursor(Qt::ClosedHandCursor);
        event->accept();
    }
}

void PointOverview::mouseMoveEvent(QMouseEvent* event) {
    if (event->buttons() & Qt::LeftButton) {
        const QPoint delta = event->pos() - lastMousePos_;
        yawDegrees_ += delta.x() * 0.6f;
        tiltDegrees_ = std::clamp(tiltDegrees_ + delta.y() * 0.4f, 10.0f, 85.0f);
        update();
        event->accept();
    }
    lastMousePos_ = event->pos();
    if (!(event->buttons() & Qt::LeftButton))
        setCursor(Qt::OpenHandCursor);
}

void PointOverview::mouseReleaseEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton) {
        setCursor(Qt::OpenHandCursor);
        event->accept();
    }
}

void PointOverview::wheelEvent(QWheelEvent* event) {
    const float factor = event->angleDelta().y() > 0 ? 1.15f : 1.0f / 1.15f;
    zoom_ = std::clamp(zoom_ * factor, 0.15f, 12.0f);
    update();
    event->accept();
}

void PointOverview::mouseDoubleClickEvent(QMouseEvent* event) {
    yawDegrees_ = -35.0f;
    tiltDegrees_ = 55.0f;
    zoom_ = 1.0f;
    update();
    event->accept();
}

FairyMonitorWindow::FairyMonitorWindow(QWidget* parent, quint16 msopPort,
                                       quint16 difopPort, const QString& sourceIp)
    : QWidget(parent), msopPort_(msopPort), difopPort_(difopPort),
      sourceFilter_(sourceIp) {
    auto* layout = new QVBoxLayout(this);
    stateLabel_ = new QLabel("Connecting UDP ...", this);
    statsLabel_ = new QLabel("No data received", this);
    noteLabel_ = new QLabel(
        "Phase 1: UDP protocol monitoring only. XYZ calibration, detection, tracking and RSM are not enabled.",
        this);
    noteLabel_->setWordWrap(true);
    overview_ = new PointOverview(this);
    layout->addWidget(stateLabel_);
    layout->addWidget(statsLabel_);
    layout->addWidget(overview_, 1);
    layout->addWidget(noteLabel_);

    const bool msopBound = msop_.bind(QHostAddress::AnyIPv4, static_cast<quint16>(msopPort_));
    const bool difopBound = difop_.bind(QHostAddress::AnyIPv4, static_cast<quint16>(difopPort_));
    stateLabel_->setText(QString("Fairy MSOP UDP/%1: %2 | DIFOP UDP/%3: %4")
        .arg(msopPort_).arg(msopBound ? "listening" : msop_.errorString())
        .arg(difopPort_).arg(difopBound ? "listening" : difop_.errorString()));
    connect(&msop_, &QUdpSocket::readyRead, this, &FairyMonitorWindow::onMsopReady);
    connect(&difop_, &QUdpSocket::readyRead, this, &FairyMonitorWindow::onDifopReady);
    connect(&statsTimer_, &QTimer::timeout, this, &FairyMonitorWindow::refreshStats);
    statsTimer_.start(1000);
}

void FairyMonitorWindow::onMsopReady() {
    // Display only the most recent packet preview, avoiding UI backlog under high packet rates.
    QVector<QPointF> latest;
    while (msop_.hasPendingDatagrams()) {
        const auto length = msop_.pendingDatagramSize();
        if (length <= 0 || length > 65535) {
            QByteArray discard(static_cast<int>(std::max<qint64>(length, 1)), 0);
            msop_.readDatagram(discard.data(), discard.size());
            ++invalidMsop_;
            continue;
        }
        QByteArray bytes(static_cast<int>(length), 0);
        QHostAddress sender;
        const auto received = msop_.readDatagram(bytes.data(), bytes.size(), &sender);
        if (!sourceFilter_.isNull() && sender != sourceFilter_) continue;
        fairy::MsopPacket packet;
        if (received <= 0 ||
            !fairy::parseMsop(reinterpret_cast<const std::uint8_t*>(bytes.constData()),
                              static_cast<std::size_t>(received), packet)) {
            ++invalidMsop_;
            continue;
        }
        ++validMsop_;
        rawPoints_ += packet.measurements.size();
        latest.clear();
        latest.reserve(static_cast<qsizetype>(packet.measurements.size()));
        for (const auto& m : packet.measurements) {
            const double rad = qDegreesToRadians(static_cast<double>(m.blockAzimuthDegrees));
            latest.append(QPointF(m.distanceMeters * qCos(rad),
                                  m.distanceMeters * qSin(rad)));
        }
    }
    if (!latest.isEmpty()) overview_->setPoints(std::move(latest));
}

void FairyMonitorWindow::onDifopReady() {
    while (difop_.hasPendingDatagrams()) {
        const auto length = difop_.pendingDatagramSize();
        if (length <= 0 || length > 65535) {
            QByteArray discard(static_cast<int>(std::max<qint64>(length, 1)), 0);
            difop_.readDatagram(discard.data(), discard.size());
            ++invalidDifop_;
            continue;
        }
        QByteArray bytes(static_cast<int>(length), 0);
        QHostAddress sender;
        const auto received = difop_.readDatagram(bytes.data(), bytes.size(), &sender);
        if (!sourceFilter_.isNull() && sender != sourceFilter_) continue;
        fairy::DifopPacket packet;
        if (received <= 0 ||
            !fairy::parseDifop(reinterpret_cast<const std::uint8_t*>(bytes.constData()),
                               static_cast<std::size_t>(received), packet)) {
            ++invalidDifop_;
        } else {
            ++validDifop_;
        }
    }
}

void FairyMonitorWindow::refreshStats() {
    const quint64 delta = validMsop_ - previousMsop_;
    previousMsop_ = validMsop_;
    statsLabel_->setText(
        QString("MSOP: %1 valid / %2 invalid | %3 packets/s | decoded returns: %4 | DIFOP: %5 valid / %6 invalid")
            .arg(validMsop_).arg(invalidMsop_).arg(delta).arg(rawPoints_)
            .arg(validDifop_).arg(invalidDifop_));
}
