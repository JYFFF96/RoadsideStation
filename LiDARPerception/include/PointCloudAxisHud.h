#pragma once
// View-synchronized XYZ orientation indicator based on LaserRadar's
// SimplePointCloudView::drawHudCoordinateAxes(). Drawn in screen coordinates,
// always visible above the scene, with X-red / Y-green / Z-blue.
#include <QColor>
#include <QFont>
#include <QPainter>
#include <QPointF>
#include <QPolygonF>
#include <QRect>
#include <cmath>

namespace PointCloudAxisHud {

inline void drawAxis(QPainter& painter, QPointF origin, QPointF projected,
                     const QColor& color, const QString& letter) {
    const qreal magnitude = std::hypot(projected.x(), projected.y());
    if (magnitude < 0.075) {
        // The axis points almost straight at the camera. Show a concentric
        // sight instead of an arbitrary arrow whose angle would be unstable.
        painter.setPen(QPen(color, 2.0));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(origin, 7, 7);
        painter.setBrush(color);
        painter.drawEllipse(origin, 2.5, 2.5);
        painter.drawText(origin + QPointF(11, -9), letter);
        return;
    }
    const QPointF direction = projected / magnitude;
    const QPointF perpendicular(-direction.y(), direction.x());
    const QPointF end = origin + direction * 52.0;

    painter.setPen(QPen(color, 2.5, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(origin, end);
    painter.setPen(Qt::NoPen);
    painter.setBrush(color);
    painter.drawPolygon(QPolygonF{
        end, end - direction * 9.0 + perpendicular * 4.3,
        end - direction * 9.0 - perpendicular * 4.3
    });
    painter.setPen(color);
    painter.drawText(end + direction * 11.0 + QPointF(-4.0, 5.0), letter);
}

// All axes share ONE origin and exactly follow the scene's orientation.
// Qt screen coordinates: positive y down. The caller supplies projected
// unit vectors (without scene zoom): that decouples HUD size from cloud zoom.
inline void draw(QPainter& painter, const QRect& area,
                 QPointF xScreen, QPointF yScreen, QPointF zScreen,
                 bool zOutOfScreen = false) {
    if (area.width() < 220 || area.height() < 210) return;
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setClipRect(area);

    const QRectF panel(area.left() + 12.0, area.bottom() - 174.0, 170.0, 150.0);
    painter.setPen(QPen(QColor(100, 125, 148, 70), 1));
    painter.setBrush(QColor(7, 15, 25, 150));
    painter.drawRoundedRect(panel, 8, 8);

    QFont font = painter.font();
    font.setBold(true);
    font.setPointSize(11);
    painter.setFont(font);
    const QPointF origin(panel.left() + 77.0, panel.top() + 82.0);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor("#e7f0fc"));
    painter.drawEllipse(origin, 3.0, 3.0);

    drawAxis(painter, origin, xScreen, QColor("#ff5656"), "X");
    drawAxis(painter, origin, yScreen, QColor("#4af078"), "Y");
    if (zOutOfScreen)
        drawAxis(painter, origin, QPointF(), QColor("#5b9aff"), "Z");
    else
        drawAxis(painter, origin, zScreen, QColor("#5b9aff"), "Z");
    painter.restore();
}
} // namespace PointCloudAxisHud
