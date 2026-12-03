#include "CameraWidget.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QHBoxLayout>
#include <QImage>
#include <QSettings>
#include <QPixmap>
#include <QCoreApplication>
#include <QVBoxLayout>

#include <opencv2/videoio.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <thread>
#include <vector>

CameraWorker::CameraWorker(QObject* parent) : QThread(parent) {}

CameraWorker::~CameraWorker() {
    requestStop();
    wait();
}

void CameraWorker::setSource(const QString& url) {
    source_ = url;
}

void CameraWorker::requestStop() {
    stopping_.store(true);
}

void CameraWorker::run() {
    stopping_.store(false);
    const std::string source = source_.toStdString();
    if (source.empty()) {
        emit statusChanged("未配置视频流：请在 Camera/config/camera.ini 中填写 RTSP 地址");
        return;
    }

    while (!stopping_.load()) {
        emit statusChanged("正在连接摄像头...");
        cv::VideoCapture capture;
        // OpenCV FFmpeg backend supports RTSP. Timeout properties depend on the installed OpenCV build.
        const std::vector<int> params{
            cv::CAP_PROP_OPEN_TIMEOUT_MSEC, 5000,
            cv::CAP_PROP_READ_TIMEOUT_MSEC, 3000
        };
        bool opened = capture.open(source, cv::CAP_FFMPEG, params);
        if (!opened) opened = capture.open(source, cv::CAP_ANY);
        if (!opened) {
            emit statusChanged("连接失败，3秒后重试");
        } else {
            emit statusChanged("摄像头已连接");
            int consecutiveFailures = 0;
            while (!stopping_.load()) {
                cv::Mat bgr;
                if (!capture.read(bgr) || bgr.empty()) {
                    if (++consecutiveFailures >= 5) break;
                    std::this_thread::sleep_for(std::chrono::milliseconds(30));
                    continue;
                }
                consecutiveFailures = 0;
                cv::Mat rgb;
                cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
                QImage frame(rgb.data, rgb.cols, rgb.rows,
                             static_cast<int>(rgb.step), QImage::Format_RGB888);
                emit frameReady(frame.copy()); // detach before cv::Mat is released
            }
            capture.release();
            if (!stopping_.load()) emit statusChanged("视频流中断，正在重连...");
        }
        // Interruptible retry delay; do not block the Qt UI thread.
        for (int i = 0; i < 30 && !stopping_.load(); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    emit statusChanged("已停止");
}

CameraWidget::CameraWidget(QWidget* parent) : QWidget(parent) {
    auto* root = new QVBoxLayout(this);
    auto* row = new QHBoxLayout;
    connect_ = new QPushButton("连接摄像头", this);
    disconnect_ = new QPushButton("断开", this);
    disconnect_->setEnabled(false);
    row->addWidget(connect_);
    row->addWidget(disconnect_);
    row->addStretch();
    root->addLayout(row);

    video_ = new QLabel("等待视频流", this);
    video_->setAlignment(Qt::AlignCenter);
    video_->setMinimumSize(400, 260);
    video_->setStyleSheet("QLabel { background: #101923; color: #cbd5e1; }");
    root->addWidget(video_, 1);
    status_ = new QLabel("未连接", this);
    stats_ = new QLabel("FPS: 0 | 分辨率: --", this);
    root->addWidget(status_);
    root->addWidget(stats_);

    worker_ = new CameraWorker(this);
    connect(connect_, &QPushButton::clicked, this, &CameraWidget::startCamera);
    connect(disconnect_, &QPushButton::clicked, this, &CameraWidget::stopCamera);
    connect(worker_, &CameraWorker::frameReady, this, &CameraWidget::showFrame);
    connect(worker_, &CameraWorker::statusChanged, this,
            [this](const QString& message) { status_->setText(message); });
    connect(worker_, &QThread::finished, this, [this] {
        connect_->setEnabled(true);
        disconnect_->setEnabled(false);
    });
    connect(&fpsTimer_, &QTimer::timeout, this, &CameraWidget::updateStats);
    fpsTimer_.start(1000);
}

CameraWidget::~CameraWidget() {
    worker_->requestStop();
    worker_->wait();
}

QString CameraWidget::loadSource() const {
    const QString fromEnvironment = qEnvironmentVariable("ROADSIDE_CAMERA_RTSP");
    if (!fromEnvironment.trimmed().isEmpty()) return fromEnvironment.trimmed();
    const QString configPath = QDir(QCoreApplication::applicationDirPath())
        .filePath("config/camera.ini");
    const QString fallbackPath = QDir::current().filePath("Camera/config/camera.ini");
    const QString chosenPath = QFile::exists(configPath) ? configPath : fallbackPath;
    QSettings ini(chosenPath, QSettings::IniFormat);
    return ini.value("Camera/rtsp_url").toString().trimmed();
}

void CameraWidget::startCamera() {
    if (worker_->isRunning()) return;
    const QString source = loadSource();
    if (source.isEmpty()) {
        status_->setText("缺少 RTSP 地址：请配置 camera.ini 或 ROADSIDE_CAMERA_RTSP");
        return;
    }
    worker_->setSource(source);
    connect_->setEnabled(false);
    disconnect_->setEnabled(true);
    worker_->start();
}

void CameraWidget::stopCamera() {
    if (worker_->isRunning()) {
        worker_->requestStop();
        status_->setText("正在停止（等待当前读取结束）...");
        disconnect_->setEnabled(false);
    }
}

void CameraWidget::showFrame(const QImage& frame) {
    lastFrame_ = frame;
    ++frames_;
    width_ = frame.width();
    height_ = frame.height();
    updateDisplay();
}

void CameraWidget::updateDisplay() {
    if (lastFrame_.isNull()) return;
    video_->setPixmap(QPixmap::fromImage(lastFrame_).scaled(
        video_->size(), Qt::KeepAspectRatio, Qt::FastTransformation));
}

void CameraWidget::updateStats() {
    stats_->setText(QString("接收帧率: %1 FPS | 分辨率: %2 x %3")
        .arg(frames_).arg(width_).arg(height_));
    frames_ = 0;
}
