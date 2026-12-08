#pragma once

#include <QVector>
#include <QWidget>

class QCheckBox;
class QDoubleSpinBox;
class QSpinBox;
class QLabel;

// RoadsideStation's embedded MR76 overview. Inspired by the radar-plane layout
// in JYFFF96/mmWaveRadar/mycustomplot.cpp, without its USB-CAN vendor library.
// It exposes a data-only API for a future MR76 CAN receiver.
struct Mr76TargetDisplay {
    int id = -1;
    double lateralMeters = 0.0;       // +right
    double longitudinalMeters = 0.0;  // +forward
    double relativeSpeedMetersPerSec = 0.0;
    int objectClass = -1;
};

class Mr76PlanView final : public QWidget {
public:
    explicit Mr76PlanView(QWidget* parent = nullptr);
    void setRange(double halfWidthMeters, double forwardMeters);
    void setFieldOfView(int degrees);
    void setShowIds(bool show);
    void setShowSpeeds(bool show);
    void setTargets(const QVector<Mr76TargetDisplay>& targets);
protected:
    void paintEvent(QPaintEvent*) override;
    void wheelEvent(QWheelEvent*) override;
private:
    double halfWidthMeters_ = 50.0;
    double forwardMeters_ = 100.0;
    int fovDegrees_ = 120;
    bool showIds_ = true;
    bool showSpeeds_ = true;
    QVector<Mr76TargetDisplay> targets_;
};

class MmWaveOverviewWidget final : public QWidget {
    Q_OBJECT
public:
    explicit MmWaveOverviewWidget(QWidget* parent = nullptr);
    void setTargets(const QVector<Mr76TargetDisplay>& targets);
private:
    void applyRange();
    Mr76PlanView* plot_ = nullptr;
    QLabel* targetStatus_ = nullptr;
    QDoubleSpinBox* lateralRange_ = nullptr;
    QDoubleSpinBox* forwardRange_ = nullptr;
    QSpinBox* fov_ = nullptr;
};
