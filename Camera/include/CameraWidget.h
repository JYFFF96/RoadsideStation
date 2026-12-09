#pragma once

#include <QImage>
#include <QByteArray>
#include <QLabel>
#include <QPointer>
#include <QPushButton>
#include <QWidget>
#include <QThread>
#include <QProcess>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonObject>
#include <QString>
#include <QStringList>
#include <atomic>

class QDialog;

class CameraWorker final : public QThread {
    Q_OBJECT
public:
    explicit CameraWorker(QObject* parent = nullptr);
    ~CameraWorker() override;
    void setSource(const QString& url);
    void setSources(const QStringList& urls);
    void requestStop();
signals:
    void frameReady(const QImage& frame);
    void statusChanged(const QString& status);
    void frameSizeChanged(int width, int height);
protected:
    void run() override;
private:
    QString source_;
    QStringList sources_;
    std::atomic_bool stopping_{false};
};

class CameraWidget final : public QWidget {
    Q_OBJECT
public:
    explicit CameraWidget(QWidget* parent = nullptr);
    explicit CameraWidget(const QStringList& sources, QWidget* parent = nullptr);
    void setCameraName(const QString& name);
    ~CameraWidget() override;
protected:
    bool eventFilter(QObject* watched, QEvent* event) override;
private slots:
    void startCamera();
    void showFrame(const QImage& frame);
    void startDetection();
    void readInferenceResults();
    void readInferenceErrors();
    void sendFrameToInference(const QImage& frame);
private:
    QString loadSource() const;
    QStringList sources_;
    void updateDisplay();
    void showExpandedVideo();
    QLabel* cameraName_ = nullptr;
    QLabel* video_ = nullptr;
    QLabel* detectionStats_ = nullptr;
    QPointer<QDialog> expandedDialog_;
    QPointer<QPushButton> expandedMaximizeButton_;
    QPointer<QLabel> expandedVideo_;
    QPointer<QLabel> expandedStats_;
    QProcess* inference_ = nullptr;
    QElapsedTimer inferenceClock_;
    QJsonArray detections_;
    quint64 inferenceFrames_ = 0;
    double inferenceFps_ = 0.0;
    bool detectionEnabled_ = false;
    bool inferenceReady_ = false;
    bool inferenceBusy_ = false;
    QByteArray inferenceOutputBuffer_;
    QString inferenceErrorText_;
    QImage lastFrame_;
    CameraWorker* worker_ = nullptr;
};
