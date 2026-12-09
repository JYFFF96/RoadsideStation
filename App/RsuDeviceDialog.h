#pragma once
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleValidator>
#include <QFormLayout>
#include <QHostAddress>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>
#include <cmath>

// RSU credentials are used for the device's web management portal,
// NOT for MQTT, PC5, or another RSU transport.
class RsuDeviceDialog final : public QDialog {
public:
    explicit RsuDeviceDialog(QWidget* parent = nullptr, const QJsonObject& initial = {})
        : QDialog(parent) {
        setWindowTitle(initial.isEmpty() ? "添加RSU" : "修改RSU");
        resize(660, 490);
        auto* root = new QVBoxLayout(this);
        auto* heading = new QLabel(initial.isEmpty() ? "添加RSU" : "修改RSU", this);
        heading->setStyleSheet("font-size:18px;font-weight:600;color:#203047");
        root->addWidget(heading);
        auto* form = new QFormLayout;
        form->setVerticalSpacing(12);
        name_ = new QLineEdit(initial.value("name").toString(), this);
        name_->setPlaceholderText("设备名称，例如：RSU-0130");
        address_ = new QLineEdit(initial.value("address").toString(), this);
        address_->setPlaceholderText("例如：192.168.1.100");
        port_ = new QSpinBox(this);
        port_->setRange(1, 65535);
        port_->setValue(initial.value("port").toInt(80));
        username_ = new QLineEdit(initial.value("username").toString(), this);
        password_ = new QLineEdit(initial.value("password").toString(), this);
        password_->setEchoMode(QLineEdit::Password);
        latitude_ = new QLineEdit(initial.value("latitude").toString(), this);
        longitude_ = new QLineEdit(initial.value("longitude").toString(), this);
        latitude_->setPlaceholderText("纬度 -90～90，例如：36.1250026（必填）");
        longitude_->setPlaceholderText("经度 -180～180，例如：120.4511276（必填）");
        const auto validator = [this](double low, double high) {
            auto* v = new QDoubleValidator(low, high, 8, this);
            v->setNotation(QDoubleValidator::StandardNotation);
            QLocale locale = QLocale::c();
            locale.setNumberOptions(QLocale::RejectGroupSeparator);
            v->setLocale(locale);
            return v;
        };
        latitude_->setValidator(validator(-90, 90));
        longitude_->setValidator(validator(-180, 180));
        form->addRow("设备名称 *：", name_);
        form->addRow("IP地址 *：", address_);
        form->addRow("Web端口 *：", port_);
        form->addRow("网页登录用户名：", username_);
        form->addRow("网页登录密码：", password_);
        form->addRow("WGS84 纬度(度) *：", latitude_);
        form->addRow("WGS84 经度(度) *：", longitude_);
        root->addLayout(form);
        auto* note = new QLabel(
            "用户名和密码属于 RSU 的 Web 管理页面，不是 MQTT 账号。"
            "页面按实际设备登录机制手动登录；软件不会尝试通用自动填表。"
            "经纬度采用 WGS84 十进制度数，均为必填。", this);
        note->setWordWrap(true);
        note->setStyleSheet("color:#64748b;");
        root->addWidget(note);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel | QDialogButtonBox::Ok, this);
        buttons->button(QDialogButtonBox::Cancel)->setText("取消");
        buttons->button(QDialogButtonBox::Ok)->setText("确认");
        connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
        connect(buttons, &QDialogButtonBox::accepted, this, [this] {
            if (name_->text().trimmed().isEmpty()) {
                rejectInput(name_, "设备名称不能为空。"); return;
            }
            QHostAddress ip;
            if (!ip.setAddress(address_->text().trimmed())) {
                rejectInput(address_, "请输入有效的 RSU IPv4 或 IPv6 地址。"); return;
            }
            if (!checkCoordinate(latitude_, "纬度", -90, 90) ||
                !checkCoordinate(longitude_, "经度", -180, 180)) return;
            accept();
        });
        root->addWidget(buttons);
    }

    QJsonObject deviceObject() const {
        return {
            {"type", "RSU"},
            {"name", name_->text().trimmed()},
            {"address", address_->text().trimmed()},
            {"port", port_->value()},
            {"username", username_->text()},
            {"password", password_->text()},
            {"latitude", latitude_->text().trimmed()},
            {"longitude", longitude_->text().trimmed()}
        };
    }

private:
    void rejectInput(QLineEdit* field, const QString& message) {
        QMessageBox::warning(this, "RSU配置无效", message);
        field->setFocus();
        field->selectAll();
    }
    bool checkCoordinate(QLineEdit* field, const QString& label, double low, double high) {
        bool ok = false;
        const QString source = field->text().trimmed();
        const double value = QLocale::c().toDouble(source, &ok);
        if (source.isEmpty() || !ok || !std::isfinite(value) ||
            value < low || value > high || !field->hasAcceptableInput()) {
            rejectInput(field, QString("WGS84 %1必填，范围 %2 到 %3，最多8位小数。")
                               .arg(label).arg(low).arg(high));
            return false;
        }
        return true;
    }
    QLineEdit* name_ = nullptr;
    QLineEdit* address_ = nullptr;
    QLineEdit* username_ = nullptr;
    QLineEdit* password_ = nullptr;
    QLineEdit* latitude_ = nullptr;
    QLineEdit* longitude_ = nullptr;
    QSpinBox* port_ = nullptr;
};
