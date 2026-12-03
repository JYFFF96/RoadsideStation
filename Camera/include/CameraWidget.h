#pragma once

#include <QImage>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QWidget>
#include <QThread>
#include <QString>
#include <atomic>

class CameraWorker final : public QThread {
    Q_OBJECT
public:
    explicit CameraWorker(QObject* parent = nullptr);
    ~CameraWorker() override;
    void setSource(const QString& url);
    void requestStop();
signals:
    void frameReady(const QImage& frame);
    void statusChanged(const QString& status);
    void frameSizeChanged(int width, int height);
protected:
    void run() override;
private:
    QString source_;
    std::atomic_bool stopping_{false};
};

class CameraWidget final : public QWidget {
    Q_OBJECT
public:
    explicit CameraWidget(QWidget* parent = nullptr);
    ~CameraWidget() override;
private slots:
    void startCamera();
    void stopCamera();
    void showFrame(const QImage& frame);
    void updateStats();
private:
    QString loadSource() const;
    void updateDisplay();
    QLabel* video_ = nullptr;
    QLabel* status_ = nullptr;
    QLabel* stats_ = nullptr;
    QPushButton* connect_ = nullptr;
    QPushButton* disconnect_ = nullptr;
    QImage lastFrame_;
    CameraWorker* worker_ = nullptr;
    QTimer fpsTimer_;
    quint64 frames_ = 0;
    int width_ = 0;
    int height_ = 0;
};
