#pragma once
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHostAddress>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>

// Form for adding/editing one local RoboSense laser scanner.
// Source IP is used as a UDP sender filter, not as a destination for TCP.
class LidarDeviceDialog final : public QDialog {
public:
    explicit LidarDeviceDialog(QWidget* parent = nullptr, const QJsonObject& initial = {})
        : QDialog(parent) {
        setWindowTitle(initial.isEmpty() ? "添加激光雷达" : "修改激光雷达");
        setMinimumWidth(490);
        auto* layout = new QVBoxLayout(this);
        auto* title = new QLabel("激光雷达配置", this);
        title->setStyleSheet("font-size:18px;font-weight:bold;color:#213044;");
        layout->addWidget(title);

        auto* form = new QFormLayout;
        name_ = new QLineEdit(initial.value("name").toString("激光雷达1"), this);
        model_ = new QComboBox(this);
        model_->addItem("RoboSense Helios 16（16线）", "Helios16");
        model_->addItem("RoboSense Fairy 48（48线）", "Fairy48");
        model_->setCurrentIndex(qMax(0, model_->findData(initial.value("model").toString("Helios16"))));

        address_ = new QLineEdit(initial.value("address").toString("192.168.1.200"), this);
        address_->setPlaceholderText("例如：192.168.1.200");
        msopPort_ = new QSpinBox(this);
        difopPort_ = new QSpinBox(this);
        for (auto* spin : {msopPort_, difopPort_}) spin->setRange(1, 65535);
        msopPort_->setValue(initial.value("msop_port").toInt(6699));
        difopPort_->setValue(initial.value("difop_port").toInt(7788));
        height_ = new QDoubleSpinBox(this);
        height_->setRange(0.0, 100.0);
        height_->setDecimals(2);
        height_->setSuffix(" m");
        height_->setValue(initial.value("height_m").toDouble(5.0));

        form->addRow("设备名称：", name_);
        form->addRow("雷达型号：", model_);
        form->addRow("设备 IP：", address_);
        form->addRow("MSOP 端口：", msopPort_);
        form->addRow("DIFOP 端口：", difopPort_);
        form->addRow("安装高度：", height_);
        layout->addLayout(form);

        auto* help = new QLabel(
            "只允许添加一台激光雷达。端口是 Ubuntu 本机监听的 UDP 端口；"
            "设备 IP 用于过滤发送端。请在雷达中配置正确的上位机目的 IP。", this);
        help->setWordWrap(true);
        help->setStyleSheet("color:#64748b;");
        layout->addWidget(help);

        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
        buttons->button(QDialogButtonBox::Ok)->setText("确认");
        buttons->button(QDialogButtonBox::Cancel)->setText("取消");
        connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
        connect(buttons, &QDialogButtonBox::accepted, this, [this] {
            QHostAddress ip;
            if (name_->text().trimmed().isEmpty()) {
                QMessageBox::warning(this, "信息不完整", "请填写激光雷达名称。");
                return;
            }
            if (!ip.setAddress(address_->text().trimmed()) ||
                ip.protocol() != QAbstractSocket::IPv4Protocol) {
                QMessageBox::warning(this, "设备 IP 无效", "请输入有效的 IPv4 地址。");
                return;
            }
            if (msopPort_->value() == difopPort_->value()) {
                QMessageBox::warning(this, "端口冲突", "MSOP 与 DIFOP 监听端口不能相同。");
                return;
            }
            accept();
        });
        layout->addWidget(buttons);
    }

    QJsonObject deviceObject() const {
        return QJsonObject{
            {"type", "激光雷达"},
            {"name", name_->text().trimmed()},
            {"model", model_->currentData().toString()},
            {"address", address_->text().trimmed()},
            {"msop_port", msopPort_->value()},
            {"difop_port", difopPort_->value()},
            {"height_m", height_->value()}
        };
    }
private:
    QLineEdit* name_ = nullptr;
    QLineEdit* address_ = nullptr;
    QComboBox* model_ = nullptr;
    QSpinBox* msopPort_ = nullptr;
    QSpinBox* difopPort_ = nullptr;
    QDoubleSpinBox* height_ = nullptr;
};
