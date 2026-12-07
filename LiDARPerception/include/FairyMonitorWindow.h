#pragma once

#include <QMainWindow>
#include <QPointF>
#include <QVector>
#include <QUdpSocket>
#include <QLabel>
#include <QTimer>
#include <QWidget>
#include <QHostAddress>
#include <QString>

class PointOverview final : public QWidget {
public:
    explicit PointOverview(QWidget* parent = nullptr);
    void setPoints(QVector<QPointF> points);
protected:
    void paintEvent(QPaintEvent* event) override;
private:
    QVector<QPointF> points_;
};

class FairyMonitorWindow final : public QMainWindow {
    Q_OBJECT
public:
    explicit FairyMonitorWindow(QWidget* parent = nullptr,
                                quint16 msopPort = 6699, quint16 difopPort = 7788,
                                const QString& sourceIp = QString());
private:
    void onMsopReady();
    void onDifopReady();
    void refreshStats();

    QUdpSocket msop_;
    QUdpSocket difop_;
    QLabel* stateLabel_ = nullptr;
    QLabel* statsLabel_ = nullptr;
    QLabel* noteLabel_ = nullptr;
    PointOverview* overview_ = nullptr;
    QTimer statsTimer_;
    quint64 validMsop_ = 0;
    quint64 invalidMsop_ = 0;
    quint64 validDifop_ = 0;
    quint64 invalidDifop_ = 0;
    quint64 rawPoints_ = 0;
    quint64 previousMsop_ = 0;
    int msopPort_ = 6699;
    int difopPort_ = 7788;
    QHostAddress sourceFilter_;
};
