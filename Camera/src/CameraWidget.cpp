#include "CameraWidget.h"

#include "CameraLocalCredentials.h"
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
#include <QDialog>
#include <QHBoxLayout>
#include <QPushButton>
#include <QEvent>
#include <QMouseEvent>
#include <QSizePolicy>
#include <QVBoxLayout>
#include <QTimer>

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
    video_ = new QLabel("等待视频流", this);
    video_->setAlignment(Qt::AlignCenter);
    video_->setMinimumSize(400, 260);
    video_->setStyleSheet("QLabel { background: #101923; color: #cbd5e1; }");
    video_->setCursor(Qt::PointingHandCursor);
    video_->setToolTip("双击单独查看此摄像机的视频");
    video_->installEventFilter(this);
    root->addWidget(video_, 1);
    detectionStats_ = new QLabel("目标：0 | 人:0 自行车:0 汽车:0 摩托车:0 公交车:0 卡车:0", this);
    detectionStats_->setWordWrap(true);
    root->addWidget(detectionStats_);

    worker_ = new CameraWorker(this);
    inference_ = new QProcess(this);
    inference_->setProcessChannelMode(QProcess::SeparateChannels);
    connect(inference_, &QProcess::readyReadStandardOutput, this, &CameraWidget::readInferenceResults);
    connect(inference_, &QProcess::readyReadStandardError, this, &CameraWidget::readInferenceErrors);
    connect(inference_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError) {
        detectionEnabled_ = false;
        inferenceReady_ = false;
        inferenceBusy_ = false;
        video_->setToolTip("YOLOv8 启动失败，请检查 Python 依赖");
    });
    connect(inference_, &QProcess::finished, this, [this](int exitCode, QProcess::ExitStatus) {
        readInferenceErrors();
        const bool unexpected = detectionEnabled_;
        detectionEnabled_ = false;
        inferenceReady_ = false;
        inferenceBusy_ = false;
        if (unexpected) {
            const QString detail = inferenceErrorText_.trimmed().right(500);
            video_->setToolTip(QString("检测进程退出(code %1): %2")
                .arg(exitCode).arg(detail.isEmpty() ? QStringLiteral("请检查 Python 依赖") : detail));
        }
    });
    connect(worker_, &CameraWorker::frameReady, this, &CameraWidget::showFrame);
    connect(worker_, &CameraWorker::statusChanged, this,
            [this](const QString& message) { video_->setToolTip(message); });
    // Open the configured camera automatically after the main Qt event loop starts.
    QTimer::singleShot(0, this, &CameraWidget::startCamera);
    QTimer::singleShot(0, this, &CameraWidget::startDetection);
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
        video_->setToolTip("未配置有效 RTSP 地址");
        return;
    }
    worker_->setSources(sources_);
    worker_->start();
}

void CameraWidget::showFrame(const QImage& frame) {
    lastFrame_ = frame;
    if (detectionEnabled_) sendFrameToInference(frame);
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
    // One decoded frame / one inference pipeline, rendered into both views.
    const QPixmap live = QPixmap::fromImage(annotated);
    video_->setPixmap(live.scaled(
        video_->size(), Qt::KeepAspectRatio, Qt::FastTransformation));
    if (expandedVideo_) {
        expandedVideo_->setPixmap(live.scaled(
            expandedVideo_->size(), Qt::KeepAspectRatio,
            Qt::SmoothTransformation));
    }
}

void CameraWidget::startDetection() {
    if (inference_->state() != QProcess::NotRunning) return;
    const QString script = QString::fromUtf8(ROADSIDESTATION_SOURCE_DIR "/Camera/python/inference_server.py");
    if (!QFileInfo::exists(script)) {
        video_->setToolTip("找不到 YOLOv8 推理脚本：" + script);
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
        video_->setToolTip("无法启动 Python 推理服务，请检查 Python 环境");
        return;
    }
    detectionEnabled_ = true;
    inferenceClock_.start();
    video_->setToolTip("YOLOv8 正在加载模型...");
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
            video_->setToolTip("YOLOv8: " + object.value("error").toString());
            continue;
        }
        if (object.value("status").toString() == "ready") {
            inferenceReady_ = true;
            inferenceBusy_ = false;
            video_->setToolTip("YOLOv8 已就绪 | 设备: " + object.value("device").toString());
            continue;
        }
        inferenceBusy_ = false;
        detections_ = object.value("detections").toArray();
        inferenceFps_ = object.value("inference_fps").toDouble();
        const auto counts = object.value("counts").toObject();
        detectionStats_->setText(QString("目标：%1 | 人:%2 自行车:%3 汽车:%4 摩托车:%5 公交车:%6 卡车:%7")
            .arg(detections_.size())
            .arg(counts.value("person").toInt()).arg(counts.value("bicycle").toInt())
            .arg(counts.value("car").toInt()).arg(counts.value("motorcycle").toInt())
            .arg(counts.value("bus").toInt()).arg(counts.value("truck").toInt()));
        if (expandedStats_) expandedStats_->setText(detectionStats_->text());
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

bool CameraWidget::eventFilter(QObject* watched, QEvent* event) {
    if (watched == expandedDialog_ && event->type() == QEvent::WindowStateChange) {
        if (expandedMaximizeButton_) {
            expandedMaximizeButton_->setText(expandedDialog_->isMaximized()
                ? "还原窗口" : "最大化");
        }
    }
    if (watched == video_ && event->type() == QEvent::MouseButtonDblClick) {
        const auto* mouse = static_cast<QMouseEvent*>(event);
        if (mouse->button() == Qt::LeftButton) {
            showExpandedVideo();
            return true;
        }
    }
    return QWidget::eventFilter(watched, event);
}

void CameraWidget::showExpandedVideo() {
    if (expandedDialog_) {
        expandedDialog_->raise();
        expandedDialog_->activateWindow();
        return;
    }

    // This is a separate non-modal window; it DOES NOT create another
    // CameraWorker, VideoCapture, or YOLO process.
    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(QString("实时视频 - %1").arg(cameraName_->text()));
    dialog->setWindowFlags(Qt::Window | Qt::WindowMinMaxButtonsHint |
                           Qt::WindowCloseButtonHint);
    dialog->installEventFilter(this);
    dialog->setMinimumSize(640, 440);
    dialog->resize(1100, 740);

    auto* layout = new QVBoxLayout(dialog);
    auto* header = new QHBoxLayout;
    auto* title = new QLabel(cameraName_->text(), dialog);
    title->setStyleSheet("font-size:17px;font-weight:700;color:#223247;");
    header->addWidget(title);
    header->addStretch();
    auto* maximize = new QPushButton("最大化", dialog);
    maximize->setMinimumWidth(92);
    maximize->setToolTip("切换独立视频窗口最大化/还原");
    connect(maximize, &QPushButton::clicked, dialog, [dialog] {
        if (dialog->isMaximized()) dialog->showNormal();
        else dialog->showMaximized();
    });
    header->addWidget(maximize);
    layout->addLayout(header);
    auto* picture = new QLabel("等待视频流", dialog);
    picture->setAlignment(Qt::AlignCenter);
    picture->setMinimumSize(320, 220);
    picture->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    picture->setStyleSheet("QLabel { background:#101923;color:#cbd5e1; }");
    layout->addWidget(picture, 1);
    auto* counts = new QLabel(detectionStats_->text(), dialog);
    counts->setWordWrap(true);
    layout->addWidget(counts);

    expandedDialog_ = dialog;
    expandedMaximizeButton_ = maximize;
    expandedVideo_ = picture;
    expandedStats_ = counts;
    dialog->show();
    // Show the latest annotated frame immediately, if available.
    updateDisplay();
}
