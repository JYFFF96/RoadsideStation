#include "Helios16Panel.h"
#include "PointCloudAxisHud.h"

#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QPainter>
#include <QPen>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QHostAddress>
#include <QPaintEvent>
#include <QPushButton>
#include <algorithm>
#include <cmath>
#include <cstdint>

Helios16CloudView::Helios16CloudView(QWidget* parent) : QWidget(parent) {
    setMinimumSize(480, 350);
    setMouseTracking(true);
}

void Helios16CloudView::setCloud(const std::vector<helios16::PointXYZI>& points) {
    points_.clear();
    // Bound rendering cost when working with a large multi-return cloud.
    const std::size_t stride=std::max<std::size_t>(1,points.size()/35000);
    points_.reserve(static_cast<qsizetype>(points.size()/stride+1));
    for (std::size_t i=0;i<points.size();i+=stride) {
        const auto& p=points[i];
        points_.append({p.x,p.y,p.z,p.intensity});
    }
    update();
}

void Helios16CloudView::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.fillRect(rect(), QColor("#0f1925"));
    painter.setRenderHint(QPainter::Antialiasing, false);
    const float yaw=yawDegrees_*helios16::kPi/180.f;
    const float tilt=tiltDegrees_*helios16::kPi/180.f;
    const float cy=std::cos(yaw),sy=std::sin(yaw);
    const float ct=std::cos(tilt),st=std::sin(tilt);
    const float scale=std::min(width(),height())/180.0f*zoom_;
    const QPointF origin(width()*0.5,height()*0.6);
    auto project=[&](float x,float y,float z) {
        const float rx=x*cy-y*sy;
        const float ry=x*sy+y*cy;
        return QPointF(origin.x()+rx*scale,origin.y()-(ry*st+z*ct)*scale);
    };
    painter.setPen(QPen(QColor("#405366"),1));
    for (int size=20;size<=100;size+=20) {
        const auto a=project(-size,-size,0),b=project(size,-size,0),
                   c=project(size,size,0),d=project(-size,size,0);
        painter.drawLine(a,b); painter.drawLine(b,c);
        painter.drawLine(c,d); painter.drawLine(d,a);
    }
    painter.setPen(QPen(QColor("#e74c3c"),2));
    painter.drawLine(project(0,0,0),project(15,0,0));
    painter.setPen(QPen(QColor("#2ecc71"),2));
    painter.drawLine(project(0,0,0),project(0,15,0));
    painter.setPen(QPen(QColor("#3498db"),2));
    painter.drawLine(project(0,0,0),project(0,0,15));
    for (const auto& point:points_) {
        const QPointF screen=project(point.x,point.y,point.z);
        if (!rect().contains(screen.toPoint())) continue;
        const float t=std::clamp((point.z+3.f)/8.f,0.f,1.f);
        painter.setPen(QColor::fromRgbF(0.2f+0.8f*t,0.85f-0.2f*t,0.95f-0.7f*t));
        painter.drawPoint(screen);
    }
    painter.setPen(QColor("#d4e1ed"));
    painter.drawText(12,24,"Helios16 / XYZ 透视投影   鼠标拖动旋转，滚轮缩放");
    painter.drawText(12,height()-14,QString("显示点数: %1").arg(points_.size()));
    // Same projected sensor axes as the point cloud; small viewport-fixed HUD.
    // Projection: (x,y,z) -> (x*cos(yaw)-y*sin(yaw),
    //                         -(x*sin(yaw)+y*cos(yaw))*sin(tilt)-z*cos(tilt)).
    PointCloudAxisHud::draw(painter, rect(),
        QPointF(cy, -sy*st), QPointF(-sy, -cy*st), QPointF(0.0, -ct));

}

void Helios16CloudView::mousePressEvent(QMouseEvent* e) {
    lastMouse_=e->pos();
}
void Helios16CloudView::mouseMoveEvent(QMouseEvent* e) {
    if (e->buttons() & Qt::LeftButton) {
        const QPoint delta=e->pos()-lastMouse_;
        yawDegrees_+=delta.x()*0.6f;
        tiltDegrees_=std::clamp(tiltDegrees_+delta.y()*0.4f,-85.f,85.f);
        update();
    }
    lastMouse_=e->pos();
}
void Helios16CloudView::wheelEvent(QWheelEvent* e) {
    zoom_=std::clamp(zoom_*(e->angleDelta().y()>0?1.15f:1.f/1.15f),0.15f,12.0f);
    update();
}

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
    view_=new Helios16CloudView(this);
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
    if (frames_>0) view_->setCloud(latest_);
}
