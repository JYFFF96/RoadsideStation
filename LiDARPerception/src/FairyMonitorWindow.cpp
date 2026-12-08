#include "FairyMonitorWindow.h"
#include "FairyProtocol.h"

#include <QByteArray>
#include <QHostAddress>
#include <cmath>
#include <QVBoxLayout>
#include <QtMath>

#include <algorithm>
#include <array>
#include <cstdint>
#include <utility>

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
    overview_ = new PointCloudView(this);
    overview_->setModelLabel("Fairy 48 | 未标定 XY 预览");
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
    QVector<CloudPointXYZI> latest;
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
            // Diagnostic mapping only: use the azimuth to lay the return on
            // the shared X/Y plane, with Z=0 until Fairy DIFOP calibration
            // and per-channel XYZ are implemented.
            latest.append({
                static_cast<float>(m.distanceMeters * qCos(rad)),
                static_cast<float>(m.distanceMeters * qSin(rad)),
                0.0f, static_cast<float>(m.intensity)
            });
        }
    }
    if (!latest.isEmpty()) overview_->setCloud(std::move(latest));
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
