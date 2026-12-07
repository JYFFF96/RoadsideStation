#include "CameraWidget.h"

#include "CameraLocalCredentials.h"
#include <QHBoxLayout>
#include <QImage>
#include <QBuffer>
#include <QIODevice>
#include <QRect>
#include <QFont>
#include <QPixmap>
#include <QPainter>
#include <QProcess>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QFileInfo>
#include <QCoreApplication>
#include <QDateTime>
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
    sources_ = {url};
}

void CameraWorker::setSources(const QStringList& urls) {
    sources_ = urls;
    source_ = urls.value(0);
}

void CameraWorker::requestStop() {
    stopping_.store(true);
}

void CameraWorker::run() {
    stopping_.store(false);
    const QStringList urls = sources_.isEmpty() ? QStringList{source_} : sources_;
    if (urls.isEmpty() || urls.first().isEmpty()) {
        emit statusChanged("RTSP 视频流地址为空");
        return;
    }

    while (!stopping_.load()) {
        emit statusChanged("正在连接摄像头...");
        cv::VideoCapture capture;
        // OpenCV FFmpeg backend supports RTSP. Timeout properties depend on the installed OpenCV build.
        const std::vector<int> params{
            cv::CAP_PROP_OPEN_TIMEOUT_MSEC, 3500,
            cv::CAP_PROP_READ_TIMEOUT_MSEC, 3000
        };
        bool opened = false;
        for (const QString& url : urls) {
            if (stopping_.load()) break;
            if (url.isEmpty()) continue;
            const std::string candidate = url.toStdString();
            // Never log the URL: it may contain camera credentials.
            opened = capture.open(candidate, cv::CAP_FFMPEG, params);
            if (opened) break;
        }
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

CameraWidget::CameraWidget(QWidget* parent)
    : CameraWidget(QStringList{QString::fromUtf8(kCameraRtspUrl)}, parent) {}

CameraWidget::CameraWidget(const QStringList& sources, QWidget* parent)
    : QWidget(parent), sources_(sources) {
    auto* root = new QVBoxLayout(this);
    cameraName_ = new QLabel("摄像机", this);
    cameraName_->setStyleSheet("font-size: 15px; font-weight: 700; color: #223247;");
    root->addWidget(cameraName_);
    auto* row = new QHBoxLayout;
    connect_ = new QPushButton("连接摄像头", this);
    disconnect_ = new QPushButton("断开", this);
    disconnect_->setEnabled(false);
    row->addWidget(connect_);
    row->addWidget(disconnect_);
    detection_ = new QPushButton("开启 YOLOv8 检测", this);
    row->addWidget(detection_);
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
    detectionStats_ = new QLabel("检测：未启动 | 模型：yolov8n.pt | 输入：640 | 置信度：0.40", this);
    root->addWidget(detectionStats_);

    worker_ = new CameraWorker(this);
    inference_ = new QProcess(this);
    inference_->setProcessChannelMode(QProcess::SeparateChannels);
    connect(connect_, &QPushButton::clicked, this, &CameraWidget::startCamera);
    connect(disconnect_, &QPushButton::clicked, this, &CameraWidget::stopCamera);
    connect(detection_, &QPushButton::clicked, this, &CameraWidget::toggleDetection);
    connect(inference_, &QProcess::readyReadStandardOutput, this, &CameraWidget::readInferenceResults);
    connect(inference_, &QProcess::readyReadStandardError, this, &CameraWidget::readInferenceErrors);
    connect(inference_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError) { detectionStats_->setText("检测服务启动失败：请安装 Python 依赖"); detectionEnabled_ = false; detection_->setText("开启 YOLOv8 检测"); });
    connect(inference_, &QProcess::finished, this, [this](int exitCode, QProcess::ExitStatus) {
        readInferenceErrors();
        const bool unexpected = detectionEnabled_;
        detectionEnabled_ = false;
        inferenceReady_ = false;
        inferenceBusy_ = false;
        detection_->setText("开启 YOLOv8 检测");
        if (unexpected) {
            const QString detail = inferenceErrorText_.trimmed().right(500);
            detectionStats_->setText(QString("检测进程退出(code %1): %2")
                .arg(exitCode).arg(detail.isEmpty() ? QStringLiteral("请检查 Python 依赖") : detail));
        }
    });
    connect(worker_, &CameraWorker::frameReady, this, &CameraWidget::showFrame);
    connect(worker_, &CameraWorker::statusChanged, this,
            [this](const QString& message) { status_->setText(message); });
    connect(worker_, &QThread::finished, this, [this] {
        connect_->setEnabled(true);
        disconnect_->setEnabled(false);
    });
    connect(&fpsTimer_, &QTimer::timeout, this, &CameraWidget::updateStats);
    fpsTimer_.start(1000);
    // Open the configured camera automatically after the main Qt event loop starts.
    QTimer::singleShot(0, this, &CameraWidget::startCamera);
    if (autoDetection_)
        QTimer::singleShot(0, this, &CameraWidget::toggleDetection);
}

CameraWidget::~CameraWidget() {
    if (inference_ && inference_->state() != QProcess::NotRunning) {
        inference_->terminate();
        if (!inference_->waitForFinished(1500)) inference_->kill();
    }
    worker_->requestStop();
    worker_->wait();
}

QString CameraWidget::loadSource() const {
    // Fixed RTSP URL in local C++ header; no INI configuration.
    return sources_.value(0);
}

void CameraWidget::startCamera() {
    if (worker_->isRunning()) return;
    const QString source = loadSource();
    if (source.isEmpty()) {
        status_->setText("缺少 RTSP 地址：请设置 CameraLocalCredentials.h 中的常量");
        return;
    }
    worker_->setSources(sources_);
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
    if (detectionEnabled_) sendFrameToInference(frame);
    ++frames_;
    width_ = frame.width();
    height_ = frame.height();
    updateDisplay();
}

void CameraWidget::updateDisplay() {
    if (lastFrame_.isNull()) return;
    QImage annotated = lastFrame_;
    if (detectionEnabled_ && !detections_.isEmpty()) {
        QPainter painter(&annotated);
        QPen pen(QColor(0, 255, 120)); pen.setWidth(std::max(2, annotated.width() / 640));
        painter.setPen(pen);
        QFont font = painter.font(); font.setBold(true); font.setPointSize(10); painter.setFont(font);
        for (const auto value : detections_) {
            const auto d = value.toObject();
            const double x1 = d.value("x1").toDouble() * annotated.width();
            const double y1 = d.value("y1").toDouble() * annotated.height();
            const double x2 = d.value("x2").toDouble() * annotated.width();
            const double y2 = d.value("y2").toDouble() * annotated.height();
            const QRect box(QPoint(qRound(x1), qRound(y1)), QPoint(qRound(x2), qRound(y2)));
            painter.drawRect(box);
            const auto speedValue = d.value("speed_px_s");
            const QString speedText = speedValue.isDouble()
                ? QString::number(speedValue.toDouble(), 'f', 1) + " px/s"
                : QStringLiteral("-- px/s");
            const QString caption = d.value("label").toString() + "  " + speedText;
            const int textY = box.top() >= 22 ? box.top() - 6 : std::min(annotated.height() - 6, box.top() + 20);
            painter.drawText(QPoint(box.left(), textY), caption);
        }
    }
    video_->setPixmap(QPixmap::fromImage(annotated).scaled(
        video_->size(), Qt::KeepAspectRatio, Qt::FastTransformation));
}

void CameraWidget::updateStats() {
    stats_->setText(QString("接收帧率: %1 FPS | 分辨率: %2 x %3")
        .arg(frames_).arg(width_).arg(height_));
    frames_ = 0;
}


void CameraWidget::toggleDetection() {
    if (detectionEnabled_) {
        detectionEnabled_ = false;
        detections_ = QJsonArray();
        if (inference_) {
            inference_->terminate();
            if (!inference_->waitForFinished(1500)) inference_->kill();
        }
        detection_->setText("开启 YOLOv8 检测");
        detectionStats_->setText("检测已停止");
        updateDisplay();
        return;
    }
    const QString script = QString::fromUtf8(ROADSIDESTATION_SOURCE_DIR "/Camera/python/inference_server.py");
    if (!QFileInfo::exists(script)) {
        detectionStats_->setText("找不到推理脚本：" + script);
        return;
    }
    inferenceReady_ = false;
    inferenceBusy_ = false;
    inferenceOutputBuffer_.clear();
    inferenceErrorText_.clear();
    inference_->setWorkingDirectory(QString::fromUtf8(ROADSIDESTATION_SOURCE_DIR));
    const QString projectPython = QString::fromUtf8(ROADSIDESTATION_SOURCE_DIR "/.venv/bin/python3");
    const QString python = QFileInfo::exists(projectPython)
        ? projectPython : QStringLiteral("python3");
    inference_->start(python, {script, "--model", "yolov8n.pt", "--imgsz", "640", "--conf", "0.40"});
    if (!inference_->waitForStarted(3000)) {
        detectionStats_->setText("无法启动 Python 推理服务，请检查 Python 环境");
        return;
    }
    detectionEnabled_ = true;
    inferenceClock_.start();
    detection_->setText("关闭 YOLOv8 检测");
    detectionStats_->setText("YOLOv8 正在加载模型...");
}

void CameraWidget::sendFrameToInference(const QImage& frame) {
    if (!inferenceReady_ || inferenceBusy_ || !inference_ || inference_->state() != QProcess::Running) return;
    if (inferenceClock_.isValid() && inferenceClock_.elapsed() < 200) return;
    inferenceClock_.restart();
    if (inference_->bytesToWrite() > 1024 * 1024) return;
    const QImage resized = frame.scaledToWidth(640, Qt::SmoothTransformation);
    QByteArray jpeg;
    QBuffer buffer(&jpeg);
    buffer.open(QIODevice::WriteOnly);
    resized.save(&buffer, "JPG", 75);
    QJsonObject message;
    message.insert("image", QString::fromLatin1(jpeg.toBase64()));
    message.insert("width", resized.width());
    message.insert("height", resized.height());
    message.insert("source_width", frame.width());
    message.insert("source_height", frame.height());
    message.insert("timestamp_ms", static_cast<double>(QDateTime::currentMSecsSinceEpoch()));
    const qint64 sent = inference_->write(QJsonDocument(message).toJson(QJsonDocument::Compact) + QByteArray(1, char(10)));
    if (sent > 0) inferenceBusy_ = true;
}

void CameraWidget::readInferenceResults() {
    inferenceOutputBuffer_ += inference_->readAllStandardOutput();
    QByteArray& pending = inferenceOutputBuffer_;
    while (true) {
        const int newline = pending.indexOf(char(10));
        if (newline < 0) break;
        const QByteArray line = pending.left(newline).trimmed();
        pending.remove(0, newline + 1);
        QJsonParseError error;
        const auto doc = QJsonDocument::fromJson(line, &error);
        if (error.error != QJsonParseError::NoError || !doc.isObject()) continue;
        const auto object = doc.object();
        if (object.contains("error")) {
            inferenceBusy_ = false;
            detectionStats_->setText("YOLOv8: " + object.value("error").toString());
            continue;
        }
        if (object.value("status").toString() == "ready") {
            inferenceReady_ = true;
            inferenceBusy_ = false;
            detectionStats_->setText("YOLOv8 已就绪 | 设备: " + object.value("device").toString());
            continue;
        }
        inferenceBusy_ = false;
        detections_ = object.value("detections").toArray();
        inferenceFps_ = object.value("inference_fps").toDouble();
        const auto counts = object.value("counts").toObject();
        detectionStats_->setText(QString("YOLOv8 | 推理 FPS: %1 | 目标: %2 | 人:%3 自行车:%4 汽车:%5 摩托:%6 公交:%7 卡车:%8")
            .arg(inferenceFps_, 0, 'f', 1).arg(detections_.size())
            .arg(counts.value("person").toInt()).arg(counts.value("bicycle").toInt())
            .arg(counts.value("car").toInt()).arg(counts.value("motorcycle").toInt())
            .arg(counts.value("bus").toInt()).arg(counts.value("truck").toInt()));
        updateDisplay();
    }
}

void CameraWidget::readInferenceErrors() {
    const QString chunk = QString::fromLocal8Bit(inference_->readAllStandardError());
    if (chunk.isEmpty()) return;
    inferenceErrorText_ += chunk;
    if (inferenceErrorText_.size() > 4000)
        inferenceErrorText_ = inferenceErrorText_.right(4000);
}

void CameraWidget::setCameraName(const QString& name) {
    if (cameraName_) cameraName_->setText(name);
}
