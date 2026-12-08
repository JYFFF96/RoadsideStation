#include "MmWaveOverviewWidget.h"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFontMetrics>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <QStringList>
#include <QPaintEvent>
#include <QPen>
#include <QSpinBox>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QtMath>
#include <algorithm>
#include <cmath>

Mr76PlanView::Mr76PlanView(QWidget* parent) : QWidget(parent) {
    setMinimumHeight(300);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setStyleSheet("background:#111d2b; border-radius:8px;");
}

void Mr76PlanView::setRange(double halfWidthMeters, double forwardMeters) {
    halfWidthMeters_ = std::clamp(halfWidthMeters, 5.0, 300.0);
    forwardMeters_ = std::clamp(forwardMeters, 10.0, 300.0);
    update();
}
void Mr76PlanView::setFieldOfView(int degrees) {
    fovDegrees_ = std::clamp(degrees, 20, 180);
    update();
}
void Mr76PlanView::setShowIds(bool show) { showIds_ = show; update(); }
void Mr76PlanView::setShowSpeeds(bool show) { showSpeeds_ = show; update(); }
void Mr76PlanView::setTargets(const QVector<Mr76TargetDisplay>& targets) {
    targets_ = targets;
    update();
}

void Mr76PlanView::wheelEvent(QWheelEvent* event) {
    const double factor = event->angleDelta().y() > 0 ? 0.85 : 1.0 / 0.85;
    setRange(halfWidthMeters_ * factor, forwardMeters_ * factor);
    event->accept();
}

void Mr76PlanView::paintEvent(QPaintEvent*) {
    QPainter p(this);
    p.fillRect(rect(), QColor("#111d2b"));
    p.setRenderHint(QPainter::Antialiasing, true);

    constexpr int left = 58;
    constexpr int top = 35;
    constexpr int right = 24;
    constexpr int bottom = 50;
    QRectF plot(left, top, std::max(1, width() - left - right),
                std::max(1, height() - top - bottom));
    const auto map = [&](double lat, double lon) -> QPointF {
        return QPointF(plot.center().x() + lat / halfWidthMeters_ * plot.width() / 2.0,
                       plot.bottom() - lon / forwardMeters_ * plot.height());
    };

    p.setFont(QFont("Sans Serif", 9));
    const QColor grid("#364a5f");
    const QColor minor("#29394c");
    const QColor textColor("#b9c0ee");
    // Grid ticks in meters, anchored at radar origin like the reference plot.
    const double xStep = halfWidthMeters_ <= 20 ? 5 : halfWidthMeters_ <= 75 ? 10 : 25;
    const double yStep = forwardMeters_ <= 60 ? 10 : forwardMeters_ <= 150 ? 20 : 50;

    p.setPen(QPen(minor, 1, Qt::DotLine));
    for (double x = -std::floor(halfWidthMeters_ / xStep) * xStep;
         x <= halfWidthMeters_; x += xStep) {
        if (x < -halfWidthMeters_) continue;
        const auto a = map(x, 0), b = map(x, forwardMeters_);
        p.drawLine(a, b);
    }
    for (double y = 0; y <= forwardMeters_; y += yStep)
        p.drawLine(map(-halfWidthMeters_, y), map(halfWidthMeters_, y));

    p.setPen(QPen(grid, 1.5));
    p.drawRect(plot);
    p.drawLine(map(0, 0), map(0, forwardMeters_));
    p.setPen(textColor);
    for (double x = -std::floor(halfWidthMeters_ / xStep) * xStep;
         x <= halfWidthMeters_; x += xStep) {
        if (x < -halfWidthMeters_) continue;
        const QPointF pos = map(x, 0);
        p.drawText(QRectF(pos.x() - 24, plot.bottom() + 6, 48, 16),
                   Qt::AlignCenter, QString::number(x, 'f', 0));
    }
    for (double y = 0; y <= forwardMeters_; y += yStep) {
        const QPointF pos = map(0, y);
        p.drawText(QRectF(6, pos.y() - 8, 45, 16), Qt::AlignRight | Qt::AlignVCenter,
                   QString::number(y, 'f', 0));
    }
    p.drawText(QRectF(plot.left(), 4, plot.width(), 22), Qt::AlignCenter,
               "纵向距离 Y（m） · 前方");
    p.drawText(QRectF(plot.left(), height() - 26, plot.width(), 22), Qt::AlignCenter,
               "横向距离 X（m） · 左 / 右");

    // Visual reference only. The configured FOV here is a viewing guide,
    // not a claim about the MR76's actual sensor parameters.
    const double halfAngle = qDegreesToRadians(fovDegrees_ / 2.0);
    const double limit = forwardMeters_;
    p.save();
    p.setClipRect(plot);
    p.setPen(QPen(QColor("#78a1ea"), 2.0));
    p.drawLine(map(0, 0), map(-limit * std::tan(halfAngle), limit));
    p.drawLine(map(0, 0), map(limit * std::tan(halfAngle), limit));
    p.setPen(QPen(QColor("#5788af"), 1.0, Qt::DashLine));
    const double circles = std::min(5.0, std::floor(forwardMeters_ / 20.0));
    for (int i = 1; i <= static_cast<int>(circles); ++i) {
        const double radius = forwardMeters_ * i / (circles + 1.0);
        QPainterPath arc;
        const int steps = 60;
        for (int k = 0; k <= steps; ++k) {
            const double a = -halfAngle + k * 2 * halfAngle / steps;
            const QPointF pos = map(radius * std::sin(a), radius * std::cos(a));
            if (k == 0) arc.moveTo(pos); else arc.lineTo(pos);
        }
        p.drawPath(arc);
    }

    // Vehicle marker at the fixed roadside radar origin.
    const QPointF radar = map(0, 0);
    p.setPen(QPen(QColor("#8ec1ff"), 2));
    p.setBrush(QColor("#3671c8"));
    p.drawRoundedRect(QRectF(radar.x() - 9, radar.y() - 15, 18, 15), 4, 4);
    p.setBrush(QColor("#6bbcff"));
    p.drawEllipse(radar + QPointF(0, -16), 3, 3);

    for (const auto& t : targets_) {
        if (!std::isfinite(t.lateralMeters) || !std::isfinite(t.longitudinalMeters) ||
            !std::isfinite(t.relativeSpeedMetersPerSec)) continue;
        if (std::abs(t.lateralMeters) > halfWidthMeters_ ||
            t.longitudinalMeters < 0 || t.longitudinalMeters > forwardMeters_) continue;
        const auto center = map(t.lateralMeters, t.longitudinalMeters);
        // A simple triangle in the reference app denotes a detected obstacle.
        const QPolygonF triangle{
            center + QPointF(0, -7), center + QPointF(-6, 5), center + QPointF(6, 5)
        };
        p.setPen(QPen(QColor("#4ae1a9"), 1.5));
        p.setBrush(QColor("#0f9f87"));
        p.drawPolygon(triangle);
        QStringList label;
        if (showIds_ && t.id >= 0) label << QString("ID:%1").arg(t.id);
        if (showSpeeds_) label << QString("%1 m/s").arg(t.relativeSpeedMetersPerSec, 0, 'f', 1);
        if (!label.isEmpty()) {
            p.setPen(QColor("#e7f4f1"));
            p.drawText(center + QPointF(9, -10), label.join("  "));
        }
    }
    p.restore();

    if (targets_.isEmpty()) {
        p.setPen(QColor("#91a0b3"));
        p.drawText(QRectF(plot.left(), plot.top() + plot.height() * 0.35,
                          plot.width(), 28), Qt::AlignCenter,
                   "未连接 CAN · 暂无真实目标数据");
    }
}

MmWaveOverviewWidget::MmWaveOverviewWidget(QWidget* parent) : QWidget(parent) {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(9);
    auto* bar = new QHBoxLayout;
    bar->setSpacing(9);
    auto* label = new QLabel("坐标范围", this);
    bar->addWidget(label);
    lateralRange_ = new QDoubleSpinBox(this);
    lateralRange_->setRange(5, 300);
    lateralRange_->setValue(50);
    lateralRange_->setSuffix(" m（左右）");
    forwardRange_ = new QDoubleSpinBox(this);
    forwardRange_->setRange(10, 300);
    forwardRange_->setValue(100);
    forwardRange_->setSuffix(" m（前方）");
    fov_ = new QSpinBox(this);
    fov_->setRange(20, 180);
    fov_->setValue(120);
    fov_->setSuffix(" °扇区");
    bar->addWidget(lateralRange_);
    bar->addWidget(forwardRange_);
    bar->addWidget(fov_);
    auto* showIds = new QCheckBox("目标 ID", this);
    showIds->setChecked(true);
    auto* showSpeeds = new QCheckBox("目标速度", this);
    showSpeeds->setChecked(true);
    bar->addWidget(showIds);
    bar->addWidget(showSpeeds);
    bar->addStretch(1);
    root->addLayout(bar);
    plot_ = new Mr76PlanView(this);
    root->addWidget(plot_, 1);
    targetStatus_ = new QLabel("目标：0   |   CAN：未连接   |   目标数据：等待 MR76 接入", this);
    targetStatus_->setStyleSheet("font-size:13px;color:#46586d;");
    root->addWidget(targetStatus_);
    connect(lateralRange_, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, &MmWaveOverviewWidget::applyRange);
    connect(forwardRange_, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, &MmWaveOverviewWidget::applyRange);
    connect(fov_, qOverload<int>(&QSpinBox::valueChanged),
            plot_, &Mr76PlanView::setFieldOfView);
    connect(showIds, &QCheckBox::toggled, plot_, &Mr76PlanView::setShowIds);
    connect(showSpeeds, &QCheckBox::toggled, plot_, &Mr76PlanView::setShowSpeeds);
}

void MmWaveOverviewWidget::applyRange() {
    plot_->setRange(lateralRange_->value(), forwardRange_->value());
}

void MmWaveOverviewWidget::setTargets(const QVector<Mr76TargetDisplay>& targets) {
    plot_->setTargets(targets);
    targetStatus_->setText(QString("目标：%1   |   CAN：等待接收模块").arg(targets.size()));
}
