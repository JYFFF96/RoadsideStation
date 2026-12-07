#pragma once
#include <QJsonObject>
#include <QRegularExpression>
#include <QString>
#include <QStringList>
#include <QUrl>

// Returns RTSP candidate URLs. 'Auto' probes popular paths in sequence.
// IP-only, host:port, and full RTSP URLs are accepted. A full URL takes precedence.
// Passwords are assembled using QUrl so special characters are percent-encoded.
namespace CameraAddress {
inline QStringList fromDevice(const QJsonObject& camera) {
    QString address = camera.value("address").toString().trimmed();
    const QString user = camera.value("username").toString();
    const QString password = camera.value("password").toString();
    const QString vendor = camera.value("vendor").toString("Auto");
    int port = camera.value("port").toInt(554);
    if (port < 1 || port > 65535) port = 554;
    if (address.isEmpty()) return {};

    QUrl full(address);
    if (full.scheme().compare("rtsp", Qt::CaseInsensitive) == 0 ||
        full.scheme().compare("rtsps", Qt::CaseInsensitive) == 0) {
        if (!full.isValid() || full.host().isEmpty()) return {};
        // Preserve existing credentials from a full URL.
        if (full.userName().isEmpty() && !user.isEmpty()) full.setUserName(user);
        if (full.password().isEmpty() && !password.isEmpty()) full.setPassword(password);
        return {full.toString(QUrl::FullyEncoded)};
    }

    if (address.contains('/') || address.contains('?') || address.contains('@'))
        return {}; // IP/host entry must not contain a partial RTSP path.

    // Parse IPv4, hostname, or IPv6 literal; optional :port.
    QUrl base("rtsp://" + address);
    if (!base.isValid() || base.host().isEmpty()) return {};
    if (base.port(-1) > 0) port = base.port();
    base.setPort(port);
    base.setUserName(user);
    base.setPassword(password);
    const QStringList paths = [&]() -> QStringList {
        if (vendor == "HikvisionOld") return {"/h264/ch1/main/av_stream"};
        if (vendor == "HikvisionNew") return {"/Streaming/Channels/101"};
        if (vendor == "HikvisionSub") return {"/Streaming/Channels/102"};
        if (vendor == "Dahua") return {"/cam/realmonitor?channel=1&subtype=0"};
        if (vendor == "Uniview") return {"/media/video1"};
        if (vendor == "Axis") return {"/axis-media/media.amp"};
        return {"/h264/ch1/main/av_stream", "/Streaming/Channels/101",
                "/Streaming/Channels/102", "/cam/realmonitor?channel=1&subtype=0",
                "/media/video1", "/axis-media/media.amp"};
    }();

    QStringList result;
    for (const auto& path : paths) {
        QUrl candidate = base;
        const int query = path.indexOf('?');
        candidate.setPath(query < 0 ? path : path.left(query));
        if (query >= 0) candidate.setQuery(path.mid(query + 1));
        result << candidate.toString(QUrl::FullyEncoded);
    }
    return result;
}
} // namespace CameraAddress
