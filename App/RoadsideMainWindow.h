#pragma once

#include <QMainWindow>
#include <QJsonArray>
#include <QVector>

class QButtonGroup;
class QGridLayout;
class QVBoxLayout;
class QHBoxLayout;
class QLabel;
class QListWidget;
class QPushButton;
class QResizeEvent;
class QScrollArea;
class QStackedWidget;
class QTableWidget;
class QWidget;
class CameraWidget;

// V0.3 device management UI. Persisted camera inventory is per-user, not in Git.
class RoadsideMainWindow final : public QMainWindow {
    Q_OBJECT
public:
    explicit RoadsideMainWindow(QWidget* parent = nullptr);
    ~RoadsideMainWindow() override = default;
protected:
    void resizeEvent(QResizeEvent* event) override;
private:
    void buildUi();
    void changePrimary(int index);
    void changeCategory(int index);
    void refreshDeviceTable();
    void rebuildCameraTiles();
    void addCamera();
    void addLidar();
    void addMmWave();
    void addRsu();
    void refreshRsuPage(const QString& selectId = {});
    void selectRsu(const QJsonObject& device);
    void refreshMmWavePage();
    void refreshLidarPage();
    void editSelectedDevice();
    void removeSelectedDevice();
    void saveDevices() const;
    void loadDevices();
    QString deviceFilePath() const;
    int selectedDeviceIndex() const;
    QWidget* makePlaceholder(const QString& title, const QString& detail);

    QStackedWidget* mainStack_ = nullptr;
    QStackedWidget* deviceStack_ = nullptr;
    QWidget* subNav_ = nullptr;
    QWidget* cameraPage_ = nullptr;
    QWidget* listPage_ = nullptr;
    QWidget* lidarPage_ = nullptr;
    QWidget* mmWavePage_ = nullptr;
    QWidget* rsuPage_ = nullptr;
    QHBoxLayout* rsuTabs_ = nullptr;
    QVBoxLayout* rsuBody_ = nullptr;
    QString selectedRsuId_;
    QLabel* mmWaveSummary_ = nullptr;
    QPushButton* mmWaveAddButton_ = nullptr;
    QVBoxLayout* mmWaveContentLayout_ = nullptr;
    QWidget* lidarViewer_ = nullptr;
    QVBoxLayout* lidarContentLayout_ = nullptr;
    QLabel* lidarSummary_ = nullptr;
    QPushButton* lidarAddButton_ = nullptr;
    QGridLayout* cameraGrid_ = nullptr;
    QScrollArea* cameraScroll_ = nullptr;
    QTableWidget* deviceTable_ = nullptr;
    QLabel* cameraTitle_ = nullptr;
    QVector<QPushButton*> primaryButtons_;
    QVector<QPushButton*> categoryButtons_;
    QVector<CameraWidget*> tiles_;
    QJsonArray devices_;
    int activePrimary_ = 0;
    int activeCategory_ = 4;
    int gridColumns_ = 0;
};
