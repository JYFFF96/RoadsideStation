#pragma once

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>
#include <QRegularExpression>
#include <QRegularExpressionValidator>

// MR76 is a fixed roadside 77 GHz radar using CAN, not Ethernet.
// This dialog only records settings; it does not open CAN hardware.
class MmWaveDeviceDialog final : public QDialog {
public:
    explicit MmWaveDeviceDialog(QWidget* parent = nullptr, const QJsonObject& initial = {})
        : QDialog(parent) {
        setWindowTitle(initial.isEmpty() ? "添加毫米波雷达" : "修改毫米波雷达");
        setMinimumWidth(520);
        auto* layout = new QVBoxLayout(this);
        auto* heading = new QLabel("MR76 毫米波雷达配置", this);
        heading->setStyleSheet("font-size:18px;font-weight:bold;color:#213044;");
        layout->addWidget(heading);

        auto* form = new QFormLayout;
        name_ = new QLineEdit(initial.value("name").toString("毫米波雷达1"), this);
        model_ = new QComboBox(this);
        model_->addItem("MR76（77GHz / CAN）", "MR76");

        canInterface_ = new QLineEdit(initial.value("can_interface").toString("can0"), this);
        canInterface_->setPlaceholderText("例如：can0、can1（Ubuntu SocketCAN）");
        canInterface_->setMaxLength(15);
        canInterface_->setValidator(new QRegularExpressionValidator(
            QRegularExpression("[A-Za-z0-9_.-]{1,15}"), canInterface_));
        channel_ = new QSpinBox(this);
        channel_->setRange(0, 15);
        channel_->setValue(initial.value("can_channel").toInt(0));
        baud_ = new QComboBox(this);
        baud_->addItem("500 kbps（默认）", 500000);
        baud_->addItem("250 kbps", 250000);
        baud_->addItem("1 Mbps", 1000000);
        baud_->setCurrentIndex(qMax(0, baud_->findData(initial.value("baud_rate").toInt(500000))));
        sensorId_ = new QSpinBox(this);
        sensorId_->setRange(0, 7);
        sensorId_->setValue(initial.value("sensor_id").toInt(0));

        height_ = new QDoubleSpinBox(this);
        height_->setDecimals(2);
        height_->setRange(0, 100);
        height_->setSuffix(" m");
        height_->setValue(initial.value("height_m").toDouble(5.0));

        yaw_ = new QDoubleSpinBox(this);
        yaw_->setDecimals(2);
        yaw_->setRange(-180, 180);
        yaw_->setSuffix(" °");
        yaw_->setValue(initial.value("yaw_deg").toDouble(0));
        pitch_ = new QDoubleSpinBox(this);
        pitch_->setDecimals(2);
        pitch_->setRange(-90, 90);
        pitch_->setSuffix(" °");
        pitch_->setValue(initial.value("pitch_deg").toDouble(0));

        latitude_ = new QLineEdit(initial.value("latitude").toString(), this);
        longitude_ = new QLineEdit(initial.value("longitude").toString(), this);
        latitude_->setPlaceholderText("可选，WGS84，例如：36.1250026");
        longitude_->setPlaceholderText("可选，WGS84，例如：120.4511276");
        form->addRow("设备名称：", name_);
        form->addRow("雷达型号：", model_);
        form->addRow("CAN 接口：", canInterface_);
        form->addRow("CAN 通道：", channel_);
        form->addRow("CAN 波特率：", baud_);
        form->addRow("Sensor ID：", sensorId_);
        form->addRow("固定安装高度：", height_);
        form->addRow("安装偏航角：", yaw_);
        form->addRow("安装俯仰角：", pitch_);
        form->addRow("WGS84 纬度：", latitude_);
        form->addRow("WGS84 经度：", longitude_);
        layout->addLayout(form);

        auto* help = new QLabel(
            "根据 MR76 V1.2 协议，默认 CAN 速率为 500 kbps，Sensor ID 范围 0–7。"
            "这里仅保存固定路侧安装参数，CAN 接收、目标解析及设备连接功能将在下一阶段实现。", this);
        help->setWordWrap(true);
        help->setStyleSheet("color:#64748b;");
        layout->addWidget(help);

        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
        buttons->button(QDialogButtonBox::Ok)->setText("确认");
        buttons->button(QDialogButtonBox::Cancel)->setText("取消");
        connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
        connect(buttons, &QDialogButtonBox::accepted, this, [this] {
            if (name_->text().trimmed().isEmpty() || canInterface_->text().trimmed().isEmpty()) {
                QMessageBox::warning(this, "信息不完整", "请填写设备名称和 CAN 接口。");
                return;
            }
            bool ok = true;
            if (!latitude_->text().trimmed().isEmpty()) {
                double value = latitude_->text().toDouble(&ok);
                if (!ok || value < -90 || value > 90) {
                    QMessageBox::warning(this, "纬度无效", "WGS84 纬度必须在 -90 至 90 之间。");
                    return;
                }
            }
            if (!longitude_->text().trimmed().isEmpty()) {
                double value = longitude_->text().toDouble(&ok);
                if (!ok || value < -180 || value > 180) {
                    QMessageBox::warning(this, "经度无效", "WGS84 经度必须在 -180 至 180 之间。");
                    return;
                }
            }
            accept();
        });
        layout->addWidget(buttons);
    }

    QJsonObject deviceObject() const {
        return QJsonObject{
            {"type", "毫米波雷达"},
            {"name", name_->text().trimmed()},
            {"model", model_->currentData().toString()},
            {"can_interface", canInterface_->text().trimmed()},
            {"can_channel", channel_->value()},
            {"baud_rate", baud_->currentData().toInt()},
            {"sensor_id", sensorId_->value()},
            {"height_m", height_->value()},
            {"yaw_deg", yaw_->value()},
            {"pitch_deg", pitch_->value()},
            {"latitude", latitude_->text().trimmed()},
            {"longitude", longitude_->text().trimmed()}
        };
    }

private:
    QLineEdit* name_ = nullptr;
    QComboBox* model_ = nullptr;
    QLineEdit* canInterface_ = nullptr;
    QSpinBox* channel_ = nullptr;
    QComboBox* baud_ = nullptr;
    QSpinBox* sensorId_ = nullptr;
    QDoubleSpinBox* height_ = nullptr;
    QDoubleSpinBox* yaw_ = nullptr;
    QDoubleSpinBox* pitch_ = nullptr;
    QLineEdit* latitude_ = nullptr;
    QLineEdit* longitude_ = nullptr;
};
