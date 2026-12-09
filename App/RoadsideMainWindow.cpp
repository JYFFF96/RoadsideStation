#include "RoadsideMainWindow.h"
#include "CameraAddress.h"
#include "CameraWidget.h"
#include "Helios16Panel.h"
#include "FairyMonitorWindow.h"
#include "LidarDeviceDialog.h"
#include "LidarInventory.h"
#include "MmWaveDeviceDialog.h"
#include "MmWaveOverviewWidget.h"
#include "RsuDeviceDialog.h"
#ifdef ROADSIDESTATION_HAS_WEBENGINE
#include <QWebEngineView>
#include <QWebEnginePage>
#endif
#include <QDesktopServices>
#include <QAuthenticator>
#include <QHostAddress>

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleValidator>
#include <QLocale>
#include <QFile>
#include <QFileInfo>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMenu>
#include <QPushButton>
#include <QResizeEvent>
#include <QSaveFile>
#include <QScrollArea>
#include <QScrollBar>
#include <QSpinBox>
#include <QStackedWidget>
#include <QStyle>
#include <QUrl>
#include <QStandardPaths>
#include <QTableWidget>
#include <QVBoxLayout>
#include <QUuid>
#include <QDir>

#include <algorithm>
#include <cmath>

namespace {
const QString kPanelStyle = R"(
QMainWindow { background: #f4f6f9; }
QWidget#PrimaryNav { background: #10192d; }
QWidget#SubNav { background: #edf2f7; }
QPushButton[role="primaryNav"] { text-align: left; padding: 15px 16px; color: #dbe5ed; border: none; background: transparent; font-size: 15px; font-weight: 600; }
QPushButton[role="primaryNav"][active="true"] { background: #0d968e; color: white; }
QPushButton[role="subNav"] { text-align: left; padding: 13px 14px; color: #243248; border: none; background: transparent; font-size: 14px; font-weight: 600; }
QPushButton[role="subNav"][active="true"] { background: #0d968e; color: white; border-radius: 7px; }
QPushButton[role="action"] { background: #0b998f; color: white; font-weight: 600; border: 0; border-radius: 6px; padding: 10px 18px; }
QPushButton[role="danger"] { background: #d92632; color: white; font-weight: 600; border: 0; border-radius: 6px; padding: 10px 18px; }
QPushButton[role="warning"] { background: #ee6608; color: white; font-weight: 600; border: 0; border-radius: 6px; padding: 10px 18px; }
QLabel[role="pageTitle"] { font-size: 20px; font-weight: bold; color: #152033; }
QScrollArea { border: 1px solid #e2e8f0; border-radius: 9px; background: white; }
QTableWidget { border: 1px solid #e2e8f0; background: white; gridline-color: #ecf0f5; alternate-background-color: #e9fbf6; }
QHeaderView::section { background: #eef2f7; color: #213044; border: none; border-right: 1px solid #dde4ec; padding: 10px; font-weight: bold; }
QLineEdit, QSpinBox, QComboBox { padding: 8px; border: 1px solid #dbe2ea; border-radius: 6px; background: white; min-height: 22px; }
)";

void refreshButtonStyle(QPushButton* button, bool active) {
    button->setProperty("active", active ? "true" : "false");
    button->style()->unpolish(button);
    button->style()->polish(button);
}

class CameraDialog final : public QDialog {
public:
    explicit CameraDialog(QWidget* parent, const QJsonObject& initial = {})
        : QDialog(parent) {
        setWindowTitle(initial.isEmpty() ? "添加摄像机" : "修改摄像机");
        resize(650, 475);
        auto* root = new QVBoxLayout(this);
        auto* caption = new QLabel("摄像机信息", this);
        caption->setStyleSheet("font-size: 18px; font-weight: 600;");
        root->addWidget(caption);
        auto* form = new QFormLayout;
        form->setVerticalSpacing(10);
        name_ = new QLineEdit(initial.value("name").toString(), this);
        name_->setPlaceholderText("例如：路侧摄像头1");
        address_ = new QLineEdit(initial.value("address").toString(), this);
        address_->setPlaceholderText("192.168.1.6 或 rtsp://192.168.1.6:554/Streaming/Channels/101");
        port_ = new QSpinBox(this);
        port_->setRange(1, 65535);
        port_->setValue(initial.value("port").toInt(554));
        vendor_ = new QComboBox(this);
        const QStringList choices = {
            "自动尝试常见格式", "海康旧版（h264/ch1）", "海康新版（101主码流）",
            "海康新版（102子码流）", "大华", "宇视 Uniview", "Axis"
        };
        const QStringList keys = {
            "Auto", "HikvisionOld", "HikvisionNew", "HikvisionSub",
            "Dahua", "Uniview", "Axis"
        };
        for (int i = 0; i < choices.size(); ++i) vendor_->addItem(choices[i], keys[i]);
        const int choice = vendor_->findData(initial.value("vendor").toString("Auto"));
        if (choice >= 0) vendor_->setCurrentIndex(choice);
        username_ = new QLineEdit(initial.value("username").toString("admin"), this);
        password_ = new QLineEdit(initial.value("password").toString(), this);
        password_->setEchoMode(QLineEdit::Password);
        latitude_ = new QLineEdit(initial.value("latitude").toString(), this);
        latitude_->setPlaceholderText("纬度 -90～90，例如：36.1250026（必填）");
        longitude_ = new QLineEdit(initial.value("longitude").toString(), this);
        longitude_->setPlaceholderText("经度 -180～180，例如：120.4511276（必填）");
        // Restrict typing/pasting to decimal degrees; both coordinates are mandatory.
        // Use the C locale for WGS84 coordinate strings (dot as decimal separator).
        auto makeCoordinateValidator = [this](double bottom, double top) {
            auto* validator = new QDoubleValidator(bottom, top, 8, this);
            validator->setNotation(QDoubleValidator::StandardNotation);
            QLocale locale = QLocale::c();
            locale.setNumberOptions(QLocale::RejectGroupSeparator);
            validator->setLocale(locale);
            return validator;
        };
        latitude_->setValidator(makeCoordinateValidator(-90.0, 90.0));
        longitude_->setValidator(makeCoordinateValidator(-180.0, 180.0));
        latitude_->setToolTip("WGS84 纬度：-90～90，最多8位小数，必填");
        longitude_->setToolTip("WGS84 经度：-180～180，最多8位小数，留空表示未设置");
        form->addRow("设备名称：", name_);
        form->addRow("IP / 完整RTSP：", address_);
        form->addRow("RTSP端口：", port_);
        form->addRow("厂商 / 格式：", vendor_);
        form->addRow("用户名：", username_);
        form->addRow("密码：", password_);
        form->addRow("WGS84纬度 *：", latitude_);
        form->addRow("WGS84经度 *：", longitude_);
        root->addLayout(form);
        auto* info = new QLabel("只输入 IP 时根据厂商生成地址；完整 RTSP 则优先使用你填写的地址。\n摄像机 WGS84 经纬度为必填项，用于后续位置和运动方向计算。\n密码仅保存在本机用户配置，不在表格或日志中显示。", this);
        info->setStyleSheet("color: #64748b;");
        info->setWordWrap(true);
        root->addWidget(info);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel | QDialogButtonBox::Ok, this);
        buttons->button(QDialogButtonBox::Ok)->setText("确认");
        buttons->button(QDialogButtonBox::Cancel)->setText("取消");
        connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
        connect(buttons, &QDialogButtonBox::accepted, this, [this] {
            if (name_->text().trimmed().isEmpty() || address_->text().trimmed().isEmpty()) {
                QMessageBox::warning(this, "信息不完整", "请填写设备名称和 IP/RTSP 地址。");
                return;
            }
            const auto value = deviceObject();
            if (CameraAddress::fromDevice(value).isEmpty()) {
                QMessageBox::warning(this, "无效视频地址", "请输入有效的 IPv4、域名、[IPv6] 或完整 rtsp:// URL。");
                return;
            }
            const auto validCoordinate = [this](QLineEdit* field, double min, double max,
                                                 const QString& name) -> bool {
                const QString text = field->text().trimmed();
                if (text.isEmpty()) {
                    QMessageBox::warning(this, name + "必填",
                        QString("请填写摄像机的 WGS84 %1，范围为 %2 到 %3。")
                            .arg(name).arg(min).arg(max));
                    field->setFocus();
                    return false;
                }
                bool ok = false;
                const double value = QLocale::c().toDouble(text, &ok);
                if (!ok || !std::isfinite(value) || value < min || value > max ||
                    !field->hasAcceptableInput()) {
                    QMessageBox::warning(this, name + "无效",
                        QString("WGS84 %1必须在 %2 到 %3 之间，最多8位小数。")
                            .arg(name).arg(min).arg(max));
                    field->setFocus();
                    field->selectAll();
                    return false;
                }
                return true;
            };
            if (!validCoordinate(latitude_, -90.0, 90.0, "纬度") ||
                !validCoordinate(longitude_, -180.0, 180.0, "经度"))
                return;
            accept();
        });
        root->addWidget(buttons);
    }

    QJsonObject deviceObject() const {
        return {
            {"name", name_->text().trimmed()},
            {"address", address_->text().trimmed()},
            {"port", port_->value()},
            {"vendor", vendor_->currentData().toString()},
            {"username", username_->text()},
            {"password", password_->text()},
            {"latitude", latitude_->text().trimmed()},
            {"longitude", longitude_->text().trimmed()},
            {"type", "摄像机"}
        };
    }
private:
    QLineEdit *name_ = nullptr, *address_ = nullptr, *username_ = nullptr;
    QLineEdit *password_ = nullptr, *latitude_ = nullptr, *longitude_ = nullptr;
    QSpinBox* port_ = nullptr;
    QComboBox* vendor_ = nullptr;
};

QPushButton* actionButton(const QString& title, const char* role, QWidget* parent) {
    auto* b = new QPushButton(title, parent);
    b->setProperty("role", role);
    return b;
}
}

RoadsideMainWindow::RoadsideMainWindow(QWidget* parent) : QMainWindow(parent) {
    setWindowTitle("CV2X设备管理和展示系统 - RoadsideStation");
    setMinimumSize(1100, 680);
    resize(1550, 900);
    setStyleSheet(kPanelStyle);
    loadDevices();
    buildUi();
    changePrimary(0);
    changeCategory(4); // Open inventory first, matching screenshot.
}

QString RoadsideMainWindow::deviceFilePath() const {
    return QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation)
        + "/devices.json";
}

void RoadsideMainWindow::loadDevices() {
    QFile file(deviceFilePath());
    if (!file.open(QIODevice::ReadOnly)) return;
    const auto document = QJsonDocument::fromJson(file.readAll());
    if (document.isArray()) devices_ = document.array();
}

void RoadsideMainWindow::saveDevices() const {
    const QString path = deviceFilePath();
    QDir().mkpath(QFileInfo(path).absolutePath());
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly)) {
        QMessageBox::warning(const_cast<RoadsideMainWindow*>(this), "保存失败",
                             "无法保存设备列表：" + file.errorString());
        return;
    }
    file.write(QJsonDocument(devices_).toJson(QJsonDocument::Indented));
    if (!file.commit()) {
        QMessageBox::warning(const_cast<RoadsideMainWindow*>(this), "保存失败",
                             "写入设备列表失败：" + file.errorString());
    } else {
        QFile::setPermissions(path, QFileDevice::ReadOwner | QFileDevice::WriteOwner);
    }
}

QWidget* RoadsideMainWindow::makePlaceholder(const QString& title, const QString& detail) {
    auto* page = new QWidget;
    auto* box = new QVBoxLayout(page);
    auto* label = new QLabel(title, page);
    label->setProperty("role", "pageTitle");
    box->addWidget(label);
    auto* text = new QLabel(detail, page);
    text->setStyleSheet("color:#64748b;font-size:14px;");
    text->setWordWrap(true);
    box->addWidget(text);
    box->addStretch();
    box->setContentsMargins(24, 22, 24, 24);
    return page;
}

void RoadsideMainWindow::buildUi() {
    auto* root = new QWidget(this);
    auto* row = new QHBoxLayout(root);
    row->setContentsMargins(0, 0, 0, 0);
    row->setSpacing(0);

    auto* primary = new QWidget(root);
    primary->setObjectName("PrimaryNav");
    primary->setFixedWidth(194);
    auto* nav = new QVBoxLayout(primary);
    nav->setContentsMargins(0, 0, 0, 0);
    nav->setSpacing(0);
    auto* brand = new QLabel("CV2X\n设备管理与展示系统", primary);
    brand->setStyleSheet("color:#54e3d2;font-size:21px;font-weight:bold;padding:18px 12px;background:#0c1425;");
    brand->setMinimumHeight(120);
    nav->addWidget(brand);
    const QStringList primaryNames = {"设备管理", "场景展示", "RSU配置", "车辆模拟", "RSU数据", "设备展示"};
    for (int i = 0; i < primaryNames.size(); ++i) {
        auto* button = actionButton(primaryNames[i], "primaryNav", primary);
        button->setMinimumHeight(52);
        nav->addWidget(button);
        primaryButtons_.append(button);
        connect(button, &QPushButton::clicked, this, [this, i] { changePrimary(i); });
    }
    nav->addStretch();
    row->addWidget(primary);

    subNav_ = new QWidget(root);
    subNav_->setObjectName("SubNav");
    subNav_->setFixedWidth(185);
    auto* categories = new QVBoxLayout(subNav_);
    categories->setContentsMargins(10, 18, 10, 0);
    categories->setSpacing(7);
    auto* subHeader = new QLabel("设备类型", subNav_);
    subHeader->setStyleSheet("color:#64748b;font-weight:bold;padding:0 8px;");
    categories->addWidget(subHeader);
    const QStringList categoryNames = {"摄像机", "激光雷达", "毫米波雷达", "RSU", "设备列表"};
    for (int i = 0; i < categoryNames.size(); ++i) {
        auto* button = actionButton(categoryNames[i], "subNav", subNav_);
        button->setMinimumHeight(49);
        categories->addWidget(button);
        categoryButtons_.append(button);
        connect(button, &QPushButton::clicked, this, [this, i] { changeCategory(i); });
    }
    categories->addStretch();
    row->addWidget(subNav_);

    mainStack_ = new QStackedWidget(root);
    deviceStack_ = new QStackedWidget(mainStack_);
    mainStack_->addWidget(deviceStack_);

    // Camera page: adaptive grid of embedded CameraWidgets.
    cameraPage_ = new QWidget(deviceStack_);
    auto* cameraLayout = new QVBoxLayout(cameraPage_);
    cameraLayout->setContentsMargins(18, 20, 18, 20);
    auto* cameraHeader = new QHBoxLayout;
    cameraTitle_ = new QLabel("摄像机", cameraPage_);
    cameraTitle_->setProperty("role", "pageTitle");
    cameraHeader->addWidget(cameraTitle_);
    cameraHeader->addStretch();
    auto* addCameraButton = actionButton("添加新设备（摄像机）", "action", cameraPage_);
    connect(addCameraButton, &QPushButton::clicked, this, &RoadsideMainWindow::addCamera);
    cameraHeader->addWidget(addCameraButton);
    cameraLayout->addLayout(cameraHeader);
    cameraScroll_ = new QScrollArea(cameraPage_);
    cameraScroll_->setWidgetResizable(true);
    auto* canvas = new QWidget;
    canvas->setStyleSheet("background:#ffffff;");
    cameraGrid_ = new QGridLayout(canvas);
    cameraGrid_->setContentsMargins(14, 14, 14, 14);
    cameraGrid_->setSpacing(12);
    cameraScroll_->setWidget(canvas);
    cameraLayout->addWidget(cameraScroll_, 1);
    deviceStack_->addWidget(cameraPage_);

    // LiDAR is opt-in: do not bind UDP ports before a device has been added.
    lidarPage_ = new QWidget(deviceStack_);
    auto* lidarLayout = new QVBoxLayout(lidarPage_);
    lidarLayout->setContentsMargins(18, 20, 18, 20);
    auto* lidarHeader = new QHBoxLayout;
    auto* lidarTitle = new QLabel("激光雷达", lidarPage_);
    lidarTitle->setProperty("role", "pageTitle");
    lidarHeader->addWidget(lidarTitle);
    lidarHeader->addStretch();
    lidarAddButton_ = actionButton("添加激光雷达", "action", lidarPage_);
    lidarHeader->addWidget(lidarAddButton_);
    connect(lidarAddButton_, &QPushButton::clicked, this, &RoadsideMainWindow::addLidar);
    lidarLayout->addLayout(lidarHeader);
    lidarSummary_ = new QLabel(lidarPage_);
    lidarSummary_->setWordWrap(true);
    lidarLayout->addWidget(lidarSummary_);
    lidarContentLayout_ = new QVBoxLayout;
    lidarLayout->addLayout(lidarContentLayout_, 1);
    deviceStack_->addWidget(lidarPage_);

    // MR76 inventory view; CAN acquisition / target display are staged separately.
    mmWavePage_ = new QWidget(deviceStack_);
    auto* mmWaveLayout = new QVBoxLayout(mmWavePage_);
    mmWaveLayout->setContentsMargins(18, 20, 18, 20);
    auto* mmWaveHeader = new QHBoxLayout;
    auto* mmWaveTitle = new QLabel("毫米波雷达", mmWavePage_);
    mmWaveTitle->setProperty("role", "pageTitle");
    mmWaveHeader->addWidget(mmWaveTitle);
    mmWaveHeader->addStretch();
    mmWaveAddButton_ = actionButton("添加毫米波雷达", "action", mmWavePage_);
    connect(mmWaveAddButton_, &QPushButton::clicked, this, &RoadsideMainWindow::addMmWave);
    mmWaveHeader->addWidget(mmWaveAddButton_);
    mmWaveLayout->addLayout(mmWaveHeader);
    mmWaveSummary_ = new QLabel(mmWavePage_);
    mmWaveSummary_->setWordWrap(true);
    mmWaveLayout->addWidget(mmWaveSummary_);
    mmWaveContentLayout_ = new QVBoxLayout;
    mmWaveLayout->addLayout(mmWaveContentLayout_, 1);
    deviceStack_->addWidget(mmWavePage_);
    // RSU devices are web administration portals; the login belongs to the page.
    rsuPage_ = new QWidget(deviceStack_);
    auto* rsuLayout = new QVBoxLayout(rsuPage_);
    rsuLayout->setContentsMargins(18, 20, 18, 20);
    auto* rsuHeader = new QHBoxLayout;
    auto* rsuTitle = new QLabel("RSU", rsuPage_);
    rsuTitle->setProperty("role", "pageTitle");
    rsuHeader->addWidget(rsuTitle);
    rsuHeader->addStretch();
    auto* rsuAddButton = actionButton("添加新设备（RSU）", "action", rsuPage_);
    connect(rsuAddButton, &QPushButton::clicked, this, &RoadsideMainWindow::addRsu);
    rsuHeader->addWidget(rsuAddButton);
    rsuLayout->addLayout(rsuHeader);
    auto* rsuPanel = new QFrame(rsuPage_);
    rsuPanel->setStyleSheet("QFrame {background:white;border:1px solid #e2e8f0;border-radius:9px;}");
    auto* rsuPanelLayout = new QVBoxLayout(rsuPanel);
    rsuPanelLayout->setContentsMargins(12, 12, 12, 12);
    rsuTabs_ = new QHBoxLayout;
    rsuTabs_->setSpacing(8);
    rsuPanelLayout->addLayout(rsuTabs_);
    rsuBody_ = new QVBoxLayout;
    rsuPanelLayout->addLayout(rsuBody_, 1);
    rsuLayout->addWidget(rsuPanel, 1);
    deviceStack_->addWidget(rsuPage_);

    listPage_ = new QWidget(deviceStack_);
    auto* listLayout = new QVBoxLayout(listPage_);
    listLayout->setContentsMargins(18, 20, 18, 20);
    auto* listHeader = new QHBoxLayout;
    auto* listTitle = new QLabel("已添加设备列表", listPage_);
    listTitle->setProperty("role", "pageTitle");
    listHeader->addWidget(listTitle);
    listHeader->addStretch();
    auto* add = actionButton("添加新设备", "action", listPage_);
    auto* edit = actionButton("修改设备", "warning", listPage_);
    auto* remove = actionButton("删除设备", "danger", listPage_);
    auto* addMenu = new QMenu(add);
    addMenu->addAction("摄像机", this, &RoadsideMainWindow::addCamera);
    addMenu->addAction("激光雷达", this, &RoadsideMainWindow::addLidar);
    addMenu->addAction("毫米波雷达", this, &RoadsideMainWindow::addMmWave);
    addMenu->addAction("RSU", this, &RoadsideMainWindow::addRsu);
    add->setMenu(addMenu);
    connect(edit, &QPushButton::clicked, this, &RoadsideMainWindow::editSelectedDevice);
    connect(remove, &QPushButton::clicked, this, &RoadsideMainWindow::removeSelectedDevice);
    listHeader->addWidget(add);
    listHeader->addWidget(edit);
    listHeader->addWidget(remove);
    listLayout->addLayout(listHeader);
    deviceTable_ = new QTableWidget(listPage_);
    deviceTable_->setColumnCount(8);
    deviceTable_->setHorizontalHeaderLabels({
        "设备类型", "名称", "IP/RTSP", "端口", "用户名", "密码", "协议/标签", "经纬度"});
    deviceTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    deviceTable_->setSelectionMode(QAbstractItemView::SingleSelection);
    deviceTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    deviceTable_->setAlternatingRowColors(true);
    deviceTable_->verticalHeader()->setVisible(false);
    deviceTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    listLayout->addWidget(deviceTable_, 1);
    deviceStack_->addWidget(listPage_);

    const QStringList otherNotes = {
        "场景展示模块入口已预留。",
        "RSU配置模块入口已预留。",
        "车辆模拟模块入口已预留。",
        "RSU数据模块入口已预留。",
        "设备展示模块入口已预留。"
    };
    for (int i = 0; i < otherNotes.size(); ++i)
        mainStack_->addWidget(makePlaceholder(primaryNames[i+1], otherNotes[i]));
    row->addWidget(mainStack_, 1);
    setCentralWidget(root);
    refreshDeviceTable();
    refreshLidarPage();
    refreshMmWavePage();
    refreshRsuPage();
}

void RoadsideMainWindow::changePrimary(int index) {
    activePrimary_ = index;
    for (int i = 0; i < primaryButtons_.size(); ++i)
        refreshButtonStyle(primaryButtons_[i], i == index);
    subNav_->setVisible(index == 0);
    mainStack_->setCurrentIndex(index);
}

void RoadsideMainWindow::changeCategory(int index) {
    activeCategory_ = index;
    for (int i = 0; i < categoryButtons_.size(); ++i)
        refreshButtonStyle(categoryButtons_[i], i == index);
    deviceStack_->setCurrentIndex(index);
    if (index == 4) refreshDeviceTable();
    if (index == 3) refreshRsuPage(selectedRsuId_);
    if (index == 0) rebuildCameraTiles();
    if (index == 1 && lidarAddButton_) lidarAddButton_->setEnabled(LidarInventory::canAddLidar(devices_));
}

int RoadsideMainWindow::selectedDeviceIndex() const {
    if (!deviceTable_ || !deviceTable_->currentItem()) return -1;
    const int row = deviceTable_->currentRow();
    return row >= 0 && row < devices_.size() ? row : -1;
}

void RoadsideMainWindow::refreshDeviceTable() {
    if (!deviceTable_) return;
    deviceTable_->setRowCount(devices_.size());
    for (int row = 0; row < devices_.size(); ++row) {
        const QJsonObject item = devices_[row].toObject();
        const QString address = item.value("address").toString();
        QString safeAddress = address;
        // Do not put userinfo/password into the inventory table.
        if (address.startsWith("rtsp://", Qt::CaseInsensitive) ||
            address.startsWith("rtsps://", Qt::CaseInsensitive)) {
            QUrl url(address);
            url.setUserName(QString());
            url.setPassword(QString());
            safeAddress = url.toString(QUrl::FullyEncoded);
        }
        const bool lidar = LidarInventory::isLidar(item);
        const bool mmWave = LidarInventory::isMmWave(item);
        const bool rsu = item.value("type").toString() == "RSU";
        const QString model = item.value("model").toString();
        const QString modelLabel = model == "Helios16" ? "Helios 16" :
                                   model == "Fairy48" ? "Fairy 48" : model;
        const QStringList columns = {
            item.value("type").toString("摄像机"), item.value("name").toString(),
            mmWave ? item.value("can_interface").toString("can0") : safeAddress,
            mmWave ? QString::number(item.value("baud_rate").toInt(500000) / 1000) + " kbps"
                   : QString::number(lidar ? item.value("msop_port").toInt(6699) :
                                             item.value("port").toInt(554)),
            (lidar || mmWave) ? "-" : item.value("username").toString(),
            (lidar || mmWave) ? "-" : "******",
            mmWave ? QString("MR76 / CAN ch%1 / Sensor ID %2")
                         .arg(item.value("can_channel").toInt(0))
                         .arg(item.value("sensor_id").toInt(0))
                   : lidar ? modelLabel + QString(" / DIFOP %1").arg(item.value("difop_port").toInt(7788))
                           : rsu ? QStringLiteral("Web管理页面") : item.value("vendor").toString(),
            mmWave ? QString("高度 %1m / 偏航 %2° / 俯仰 %3°")
                         .arg(item.value("height_m").toDouble(5.0))
                         .arg(item.value("yaw_deg").toDouble(0))
                         .arg(item.value("pitch_deg").toDouble(0))
                   : lidar ? QString("高度 %1 m").arg(item.value("height_m").toDouble(5.0))
                           : (item.value("latitude").toString().trimmed().isEmpty() ||
                              item.value("longitude").toString().trimmed().isEmpty()
                                  ? QStringLiteral("未设置（请修改设备补全经纬度）")
                                  : item.value("latitude").toString() + ", " +
                                    item.value("longitude").toString())
        };
        for (int col = 0; col < columns.size(); ++col) {
            auto* cell = new QTableWidgetItem(columns[col]);
            cell->setTextAlignment(Qt::AlignVCenter | (col == 0 ? Qt::AlignHCenter : Qt::AlignLeft));
            deviceTable_->setItem(row, col, cell);
        }
        deviceTable_->setRowHeight(row, 42);
    }
}

void RoadsideMainWindow::rebuildCameraTiles() {
    if (!cameraGrid_ || !cameraScroll_) return;
    const int width = cameraScroll_->viewport()->width();
    // Never exceed two cameras per row; switch to one when the viewport
    // cannot accommodate two videos with their minimum sizes.
    const int desiredColumns = width >= 860 ? 2 : 1;
    const int count = LidarInventory::cameraCount(devices_);
    if (gridColumns_ == desiredColumns && tiles_.size() == count) return;
    gridColumns_ = desiredColumns;

    while (QLayoutItem* item = cameraGrid_->takeAt(0)) delete item;
    for (auto* tile : tiles_) tile->hide();
    if (tiles_.size() != count) {
        for (auto* tile : tiles_) tile->deleteLater();
        tiles_.clear();
        for (const auto& device : devices_) {
            const QJsonObject info = device.toObject();
            if (info.value("type").toString() != "摄像机") continue;
            const QStringList urls = CameraAddress::fromDevice(info);
            auto* tile = new CameraWidget(urls, cameraScroll_->widget());
            tile->setObjectName(info.value("id").toString());
            tile->setCameraName(info.value("name").toString());
            tiles_.append(tile);
        }
    }
    for (int i = 0; i < tiles_.size(); ++i) {
        tiles_[i]->setMinimumWidth(300);
        tiles_[i]->show();
        cameraGrid_->addWidget(tiles_[i], i / desiredColumns, i % desiredColumns);
    }
    // Reset stale stretch from a prior wider layout.
    for (int col = 0; col < 4; ++col)
        cameraGrid_->setColumnStretch(col, col < desiredColumns ? 1 : 0);
    cameraGrid_->setRowStretch((tiles_.size() + desiredColumns - 1) / desiredColumns, 1);
    cameraTitle_->setText(QString("摄像机  (%1)").arg(tiles_.size()));
}

void RoadsideMainWindow::addCamera() {
    CameraDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) return;
    QJsonObject device = dialog.deviceObject();
    device["id"] = QUuid::createUuid().toString(QUuid::WithoutBraces);
    devices_.append(device);
    saveDevices();
    refreshDeviceTable();
    changePrimary(0);
    changeCategory(0);
    rebuildCameraTiles();
}

void RoadsideMainWindow::editSelectedDevice() {
    const int index = selectedDeviceIndex();
    if (index < 0) {
        QMessageBox::information(this, "选择设备", "请先在设备列表中选择一行。");
        return;
    }
    const QJsonObject current = devices_[index].toObject();
    QJsonObject edited;
    const bool isLidar = LidarInventory::isLidar(current);
    const bool isMmWave = LidarInventory::isMmWave(current);
    const bool isRsu = current.value("type").toString() == "RSU";
    if (isRsu) {
        RsuDeviceDialog dialog(this, current);
        if (dialog.exec() != QDialog::Accepted) return;
        edited = dialog.deviceObject();
    } else if (isMmWave) {
        MmWaveDeviceDialog dialog(this, current);
        if (dialog.exec() != QDialog::Accepted) return;
        edited = dialog.deviceObject();
        if (LidarInventory::mmWaveHasBusIdConflict(devices_, edited, current.value("id").toString())) {
            QMessageBox::warning(this, "Sensor ID 冲突",
                "同一个 CAN 接口上的另一台 MR76 已使用此 Sensor ID。");
            return;
        }
    } else if (isLidar) {
        LidarDeviceDialog dialog(this, current);
        if (dialog.exec() != QDialog::Accepted) return;
        edited = dialog.deviceObject();
    } else {
        CameraDialog dialog(this, current);
        if (dialog.exec() != QDialog::Accepted) return;
        edited = dialog.deviceObject();
    }
    edited["id"] = current.value("id").toString();
    devices_[index] = edited;
    saveDevices();
    refreshDeviceTable();
    if (isLidar) {
        refreshLidarPage();
    } else if (isMmWave) {
        refreshMmWavePage();
    } else if (isRsu) {
        refreshRsuPage(edited.value("id").toString());
    } else {
        // Recreate camera previews only when their RTSP source has changed.
        for (auto* tile : tiles_) tile->deleteLater();
        tiles_.clear();
        gridColumns_ = 0;
        if (activeCategory_ == 0) rebuildCameraTiles();
    }
}

void RoadsideMainWindow::removeSelectedDevice() {
    const int index = selectedDeviceIndex();
    if (index < 0) {
        QMessageBox::information(this, "选择设备", "请先在设备列表中选择一行。");
        return;
    }
    if (QMessageBox::question(this, "删除设备", "确定删除当前选中的设备吗？") != QMessageBox::Yes)
        return;
    const bool lidar = LidarInventory::isLidar(devices_.at(index).toObject());
    const bool mmWave = LidarInventory::isMmWave(devices_.at(index).toObject());
    const bool rsu = devices_.at(index).toObject().value("type").toString() == "RSU";
    devices_.removeAt(index);
    saveDevices();
    refreshDeviceTable();
    if (lidar) {
        refreshLidarPage();
    } else if (mmWave) {
        refreshMmWavePage();
    } else if (rsu) {
        refreshRsuPage();
    } else {
        for (auto* tile : tiles_) tile->deleteLater();
        tiles_.clear();
        gridColumns_ = 0;
        if (activeCategory_ == 0) rebuildCameraTiles();
    }
}

void RoadsideMainWindow::resizeEvent(QResizeEvent* event) {
    QMainWindow::resizeEvent(event);
    if (cameraScroll_ && activeCategory_ == 0 && activePrimary_ == 0)
        rebuildCameraTiles();
}

void RoadsideMainWindow::addLidar() {
    if (!LidarInventory::canAddLidar(devices_)) {
        QMessageBox::information(this, "设备数量限制",
                                 "最多只能添加一台激光雷达。请先在设备列表中修改或删除已有设备。");
        return;
    }
    LidarDeviceDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) return;
    if (!LidarInventory::canAddLidar(devices_)) return;
    QJsonObject device = dialog.deviceObject();
    device["id"] = QUuid::createUuid().toString(QUuid::WithoutBraces);
    devices_.append(device);
    saveDevices();
    refreshDeviceTable();
    refreshLidarPage();
    changePrimary(0);
    changeCategory(1);
}

void RoadsideMainWindow::refreshLidarPage() {
    if (!lidarContentLayout_ || !lidarAddButton_ || !lidarSummary_) return;
    // Destroy the previous UDP receiver before binding the new model/ports.
    while (QLayoutItem* item = lidarContentLayout_->takeAt(0)) {
        if (QWidget* widget = item->widget()) delete widget;
        delete item;
    }
    lidarViewer_ = nullptr;
    const int index = LidarInventory::firstLidarIndex(devices_);
    lidarAddButton_->setEnabled(index < 0);
    if (index < 0) {
        lidarSummary_->setText("尚未添加激光雷达（最多添加 1 台）。");
        auto* empty = new QLabel("请点击右上角「添加激光雷达」，选择 Helios 16 或 Fairy 48。", lidarPage_);
        empty->setAlignment(Qt::AlignCenter);
        empty->setStyleSheet("color:#64748b;font-size:15px;background:white;border:1px solid #e2e8f0;border-radius:8px;");
        lidarViewer_ = empty;
    } else {
        const QJsonObject info = devices_.at(index).toObject();
        const QString model = info.value("model").toString();
        const QString label = model == "Helios16" ? "Helios 16（16线）" :
                              model == "Fairy48" ? "Fairy 48（48线）" : "未知型号";
        const auto msop = static_cast<quint16>(info.value("msop_port").toInt(6699));
        const auto difop = static_cast<quint16>(info.value("difop_port").toInt(7788));
        const QString source = info.value("address").toString();
        lidarSummary_->setText(QString("%1 | %2 | IP %3 | MSOP %4 | DIFOP %5 | 安装高度 %6 m（最多1台，可在设备列表中修改/删除）")
            .arg(info.value("name").toString()).arg(label).arg(source)
            .arg(msop).arg(difop).arg(info.value("height_m").toDouble(5.0)));
        if (model == "Helios16")
            lidarViewer_ = new Helios16Panel(lidarPage_, msop, difop, source);
        else if (model == "Fairy48")
            lidarViewer_ = new FairyMonitorWindow(lidarPage_, msop, difop, source);
        else {
            auto* error = new QLabel("型号无效，请在设备列表中修改或删除设备。", lidarPage_);
            error->setAlignment(Qt::AlignCenter);
            lidarViewer_ = error;
        }
    }
    lidarContentLayout_->addWidget(lidarViewer_, 1);
}

void RoadsideMainWindow::addMmWave() {
    if (!LidarInventory::canAddMmWave(devices_)) {
        QMessageBox::information(this, "设备数量限制",
            "最多添加 2 台 MR76 毫米波雷达。请在设备列表中修改或删除已有雷达。");
        return;
    }
    MmWaveDeviceDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) return;
    QJsonObject device = dialog.deviceObject();
    if (LidarInventory::mmWaveHasBusIdConflict(devices_, device)) {
        QMessageBox::warning(this, "Sensor ID 冲突",
            "同一个 CAN 接口上的两台 MR76 不能使用相同 Sensor ID。请修改后重试。");
        return;
    }
    device["id"] = QUuid::createUuid().toString(QUuid::WithoutBraces);
    devices_.append(device);
    saveDevices();
    refreshDeviceTable();
    refreshMmWavePage();
    changePrimary(0);
    changeCategory(2);
}

void RoadsideMainWindow::refreshMmWavePage() {
    if (!mmWaveContentLayout_ || !mmWaveSummary_) return;
    while (QLayoutItem* item = mmWaveContentLayout_->takeAt(0)) {
        if (QWidget* widget = item->widget()) delete widget;
        delete item;
    }

    const int count = LidarInventory::mmWaveCount(devices_);
    mmWaveAddButton_->setEnabled(LidarInventory::canAddMmWave(devices_));
    mmWaveSummary_->setText(QString("MR76 毫米波雷达：%1 / 2 台 | CAN 数据接收尚未接入").arg(count));

    auto* container = new QWidget(mmWavePage_);
    auto* panel = new QVBoxLayout(container);
    panel->setContentsMargins(0, 0, 0, 0);
    panel->setSpacing(10);
    if (count == 0) {
        auto* info = new QLabel("尚未添加 MR76 雷达。可先配置视图，添加后保留监控界面。", container);
        info->setStyleSheet("color:#64748b;font-size:14px;");
        panel->addWidget(info);
    } else {
        for (const auto& entry : devices_) {
            const auto device = entry.toObject();
            if (!LidarInventory::isMmWave(device)) continue;
            auto* info = new QLabel(
                QString("%1  |  MR76  |  CAN: %2  |  %3 kbps  |  Sensor ID: %4  |  安装高度: %5m")
                    .arg(device.value("name").toString())
                    .arg(device.value("can_interface").toString("can0"))
                    .arg(device.value("baud_rate").toInt(500000) / 1000)
                    .arg(device.value("sensor_id").toInt())
                    .arg(device.value("height_m").toDouble(5)), container);
            info->setStyleSheet("font-size:13px;color:#34465c;");
            info->setWordWrap(true);
            panel->addWidget(info);
        }
    }
    // Two independent radar views avoid mixing local target coordinates before
    // both devices have been transformed into a shared roadside world frame.
    if (count == 0) {
        panel->addWidget(new MmWaveOverviewWidget(container), 1);
    } else {
        auto* views = new QHBoxLayout;
        views->setSpacing(12);
        for (const auto& entry : devices_) {
            const QJsonObject device = entry.toObject();
            if (!LidarInventory::isMmWave(device)) continue;
            auto* column = new QWidget(container);
            auto* columnLayout = new QVBoxLayout(column);
            columnLayout->setContentsMargins(0, 0, 0, 0);
            auto* heading = new QLabel(
                QString("%1 | %2 | Sensor ID %3")
                    .arg(device.value("name").toString(),
                         device.value("can_interface").toString("can0"))
                    .arg(device.value("sensor_id").toInt()), column);
            heading->setStyleSheet("font-size:14px;font-weight:600;color:#24364a;");
            columnLayout->addWidget(heading);
            columnLayout->addWidget(new MmWaveOverviewWidget(column), 1);
            views->addWidget(column, 1);
        }
        panel->addLayout(views, 1);
    }
    mmWaveContentLayout_->addWidget(container, 1);
}

void RoadsideMainWindow::addRsu() {
    RsuDeviceDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) return;
    QJsonObject item = dialog.deviceObject();
    item["id"] = QUuid::createUuid().toString(QUuid::WithoutBraces);
    devices_.append(item);
    saveDevices();
    refreshDeviceTable();
    refreshRsuPage(item.value("id").toString());
    changePrimary(0);
    changeCategory(3);
}

void RoadsideMainWindow::refreshRsuPage(const QString& requestedId) {
    if (!rsuTabs_ || !rsuBody_) return;
    while (QLayoutItem* item = rsuTabs_->takeAt(0)) {
        if (QWidget* w = item->widget()) delete w;
        delete item;
    }
    while (QLayoutItem* item = rsuBody_->takeAt(0)) {
        if (QWidget* w = item->widget()) delete w;
        delete item;
    }
    QList<QJsonObject> rsus;
    for (const auto& value : devices_) {
        const QJsonObject info = value.toObject();
        if (info.value("type").toString() == "RSU") rsus.append(info);
    }
    if (rsus.isEmpty()) {
        selectedRsuId_.clear();
        auto* label = new QLabel("尚未添加 RSU。请点击右上角「添加新设备（RSU）」。", rsuPage_);
        label->setAlignment(Qt::AlignCenter);
        label->setStyleSheet("color:#64748b;font-size:15px;");
        rsuBody_->addWidget(label, 1);
        return;
    }
    QString id = requestedId.isEmpty() ? selectedRsuId_ : requestedId;
    auto exists = [&rsus](const QString& candidate) {
        for (const auto& d : rsus)
            if (d.value("id").toString() == candidate) return true;
        return false;
    };
    if (!exists(id)) id = rsus.front().value("id").toString();
    selectedRsuId_ = id;
    QJsonObject selected;
    for (const auto& rsu : rsus) {
        const QString deviceId = rsu.value("id").toString();
        const bool active = deviceId == id;
        auto* button = new QPushButton(rsu.value("name").toString(), rsuPage_);
        button->setCheckable(true);
        button->setChecked(active);
        button->setStyleSheet(active
            ? "background:#0b998f;color:white;padding:10px 16px;border:0;border-radius:7px;font-weight:600;"
            : "background:white;color:#223247;padding:10px 16px;border:1px solid #dbe2ea;border-radius:7px;");
        connect(button, &QPushButton::clicked, this, [this, deviceId] {
            if (deviceId != selectedRsuId_) refreshRsuPage(deviceId);
        });
        rsuTabs_->addWidget(button);
        if (active) selected = rsu;
    }
    rsuTabs_->addStretch();
    selectRsu(selected);
}

void RoadsideMainWindow::selectRsu(const QJsonObject& device) {
    QHostAddress ip;
    if (!ip.setAddress(device.value("address").toString())) {
        rsuBody_->addWidget(new QLabel("RSU IP 地址无效，请在设备列表中修改。", rsuPage_));
        return;
    }
    const QString host = ip.protocol() == QAbstractSocket::IPv6Protocol
        ? QString("[%1]").arg(ip.toString()) : ip.toString();
    const int port = device.value("port").toInt(80);
    const QUrl url(QString("http://%1:%2/").arg(host).arg(port));
    auto* line = new QLabel(QString("Web管理地址：%1  |  WGS84：%2, %3")
        .arg(url.toString(), device.value("latitude").toString(),
             device.value("longitude").toString()), rsuPage_);
    line->setStyleSheet("color:#475569;font-size:12px;");
    rsuBody_->addWidget(line);
#ifdef ROADSIDESTATION_HAS_WEBENGINE
    auto* browser = new QWebEngineView(rsuPage_);
    // Support HTTP Basic/Digest authentication on this device only.
    // HTML form-based login remains user-driven (device-specific).
    const QString loginUser = device.value("username").toString();
    const QString loginPassword = device.value("password").toString();
    connect(browser->page(), &QWebEnginePage::authenticationRequired,
            browser, [url, loginUser, loginPassword](const QUrl& request, QAuthenticator* auth) {
        if (auth && !loginUser.isEmpty() && request.host() == url.host() &&
            request.port(80) == url.port(80) && request.scheme() == url.scheme()) {
            auth->setUser(loginUser);
            auth->setPassword(loginPassword);
        }
    });
    browser->setUrl(url);  // Credentials never go into URL or HTML scripts.
    rsuBody_->addWidget(browser, 1);
#else
    auto* panel = new QWidget(rsuPage_);
    auto* layout = new QVBoxLayout(panel);
    auto* note = new QLabel(
        "当前 Qt 构建未安装 WebEngineWidgets，无法在软件内嵌入 RSU 网页。"
        "安装 qt6-webengine-dev 后重新配置 CMake 并编译即可显示内嵌管理页面。"
        "暂时可点击下方按钮在系统浏览器中打开。", panel);
    note->setWordWrap(true);
    note->setAlignment(Qt::AlignCenter);
    layout->addWidget(note);
    auto* launch = new QPushButton("在浏览器中打开 RSU 管理页面", panel);
    connect(launch, &QPushButton::clicked, this, [url] { QDesktopServices::openUrl(url); });
    layout->addWidget(launch, 0, Qt::AlignHCenter);
    layout->addStretch();
    rsuBody_->addWidget(panel, 1);
#endif
}
