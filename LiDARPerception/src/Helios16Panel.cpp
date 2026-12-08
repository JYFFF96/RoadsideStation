#include "Helios16Panel.h"

#include <QVBoxLayout>
#include <QHostAddress>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

Helios16Panel::Helios16Panel(QWidget* parent, quint16 msopPort,
                             quint16 difopPort, const QString& sourceIp)
    : QWidget(parent), msopPort_(msopPort), difopPort_(difopPort),
      sourceFilter_(sourceIp) {
    auto* layout=new QVBoxLayout(this);
    auto* header=new QLabel("Helios 16 ｜ 实时激光点云",this);
    header->setStyleSheet("font-size:19px;font-weight:bold;color:#20314a");
    layout->addWidget(header);
    status_=new QLabel(this);
    status_->setWordWrap(true);
    layout->addWidget(status_);
    calibration_=new QLabel("校准：等待 DIFOP（未收到前使用16通道标称垂直角）",this);
    calibration_->setWordWrap(true);
    calibration_->setStyleSheet("color:#b45309");
    layout->addWidget(calibration_);
    view_=new PointCloudView(this);
    view_->setModelLabel("Helios 16");
    layout->addWidget(view_,1);
    auto* tip=new QLabel("监听用户配置的 UDP MSOP/DIFOP 端口。请确保雷达目的 IP 为 Ubuntu 网卡 IP。\n"
                         "当前为 XYZ 透视投影预览，光心半径 R 取 0；尚未实现按点时序去畸变。",this);
    tip->setWordWrap(true);
    tip->setStyleSheet("color:#64748b");
    layout->addWidget(tip);
    connect(&msop_,&QUdpSocket::readyRead,this,&Helios16Panel::receiveMsop);
    connect(&difop_,&QUdpSocket::readyRead,this,&Helios16Panel::receiveDifop);
    connect(&renderTimer_,&QTimer::timeout,this,&Helios16Panel::refreshDisplay);
    bindPorts();
    renderTimer_.start(100); // <=10 UI updates per second
}

void Helios16Panel::bindPorts() {
    const bool msop=msop_.bind(QHostAddress::AnyIPv4,msopPort_,
                              QUdpSocket::DontShareAddress);
    const bool difop=difop_.bind(QHostAddress::AnyIPv4,difopPort_,
                                QUdpSocket::DontShareAddress);
    status_->setText(QString("MSOP %1: %2 ｜ DIFOP %3: %4")
        .arg(msopPort_).arg(msop ? "监听中" : msop_.errorString())
        .arg(difopPort_).arg(difop ? "监听中" : difop_.errorString()));
}

void Helios16Panel::receiveDifop() {
    while (difop_.hasPendingDatagrams()) {
        const qint64 len=difop_.pendingDatagramSize();
        if (len<0 || len>65535) break;
        QByteArray bytes(static_cast<qsizetype>(len),char(0));
        QHostAddress sender;
        const qint64 received=difop_.readDatagram(bytes.data(),bytes.size(),&sender);
        if (!sourceFilter_.isNull() && sender != sourceFilter_) continue;
        helios16::DeviceInfo next;
        if (received==static_cast<qint64>(helios16::kPacketSize) &&
            helios16::parseDifop(
                reinterpret_cast<const std::uint8_t*>(bytes.constData()),
                static_cast<std::size_t>(received),next)) {
            info_=next;
            view_->setCalibrated(true);
            calibration_->setText(QString("DIFOP 已校准 ｜ 回波模式: 0x%1 ｜ 16通道垂直/水平角有效")
                .arg(static_cast<int>(next.mode),2,16,QChar('0')));
            calibration_->setStyleSheet("color:#0f766e");
        }
    }
}

void Helios16Panel::receiveSample(const helios16::Sample& sample) {
    // Split revolutions at azimuth wrap (359.x -> 0.x).
    if (haveAzimuth_ && previousAzimuth_>300.f && sample.azimuthDegrees<60.f) {
        if (!assembling_.empty()) {
            latest_.swap(assembling_);
            assembling_.clear();
            ++frames_;
        }
    }
    haveAzimuth_=true;
    previousAzimuth_=sample.azimuthDegrees;
    if (assembling_.size()<200000) assembling_.push_back(helios16::toXYZ(
        sample,info_.calibration,0.0f));
}

void Helios16Panel::receiveMsop() {
    while (msop_.hasPendingDatagrams()) {
        const qint64 len=msop_.pendingDatagramSize();
        if (len<0 || len>65535) break;
        QByteArray bytes(static_cast<qsizetype>(len),char(0));
        QHostAddress sender;
        const qint64 received=msop_.readDatagram(bytes.data(),bytes.size(),&sender);
        if (!sourceFilter_.isNull() && sender != sourceFilter_) continue;
        helios16::MsopPacket packet;
        if (received!=static_cast<qint64>(helios16::kPacketSize) ||
            !helios16::parseMsop(
                reinterpret_cast<const std::uint8_t*>(bytes.constData()),
                static_cast<std::size_t>(received),info_.mode,packet)) {
            ++invalidPackets_;
            continue;
        }
        ++validPackets_;
        for (const auto& sample:packet.samples) receiveSample(sample);
    }
}

void Helios16Panel::refreshDisplay() {
    status_->setText(QString("MSOP 有效包: %1 ｜ 无效包: %2 ｜ 已组帧: %3 ｜ 本帧: %4 点")
        .arg(validPackets_).arg(invalidPackets_).arg(frames_).arg(latest_.size()));
    if (frames_ > 0) {
        QVector<CloudPointXYZI> canonical;
        canonical.reserve(static_cast<qsizetype>(latest_.size()));
        // Helios raw decoder uses x=right and y=forward per the manual.
        // Canonical UI axes are X=forward, Y=left, Z=up.
        for (const auto& point : latest_) {
            canonical.append({point.y, -point.x, point.z, point.intensity});
        }
        view_->setCloud(std::move(canonical));
    }
}
