#include "FairyMonitorWindow.h"
#include "FairyProtocol.h"
#include "PointCloudAxisHud.h"

#include <QByteArray>
#include <QHostAddress>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QPainter>
#include <QPaintEvent>
#include <QPen>
#include <QVBoxLayout>
#include <QtMath>

#include <algorithm>
#include <array>
#include <cstdint>
#include <utility>

PointOverview::PointOverview(QWidget* parent) : QWidget(parent) {
    setMinimumSize(640, 460);
    setAutoFillBackground(true);
}

void PointOverview::setPoints(QVector<QPointF> points) {
    points_ = std::move(points);
    update();
}

void PointOverview::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.fillRect(rect(), QColor("#101923"));
    p.setRenderHint(QPainter::Antialiasing, false);
    const QPointF center(width() * 0.5, height() * 0.5);
    const double scale = std::min(width(), height()) * 0.46 / 150.0;
    p.setPen(QPen(QColor("#334455"), 1));
    for (int r = 25; r <= 150; r += 25)
        p.drawEllipse(center, r * scale, r * scale);
    p.drawLine(QPointF(0, center.y()), QPointF(width(), center.y()));
    p.drawLine(QPointF(center.x(), 0), QPointF(center.x(), height()));
    p.setPen(QPen(QColor("#5bd8ad"), 2));
    for (const auto& xy : points_) {
        const auto px = QPointF(center.x() + xy.x() * scale,
                                center.y() - xy.y() * scale);
        if (rect().contains(px.toPoint())) p.drawPoint(px);
    }
    p.setPen(QColor("#bcd0dc"));
    p.drawText(12, 22, "Fairy 48TX | raw polar XY preview (UNCALIBRATED)");
    p.drawText(12, height() - 12, "Block azimuth only; not a calibrated 3D point cloud");
    // Fairy48 is currently an uncalibrated 2D XY top-down projection.
    // Z is represented by a dot-in-circle (out of the display), not fake 3D.
    PointCloudAxisHud::draw(p, rect(), QPointF(1.0, 0.0),
                            QPointF(0.0, -1.0), QPointF(0.0, 0.0), true);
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
