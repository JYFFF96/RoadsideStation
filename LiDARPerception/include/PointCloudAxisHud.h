#pragma once
// Corner orientation indicator adapted to QPainter from LaserRadar's
// SimplePointCloudView::drawHudCoordinateAxes approach.
// X red / Y green / Z blue; this is a screen-space HUD, not world geometry.
#include <QColor>
#include <QFont>
#include <QPainter>
#include <QPointF>
#include <QPolygonF>
#include <QRect>
#include <QtGlobal>
#include <cmath>

namespace PointCloudAxisHud {

inline void arrow(QPainter& painter, const QPointF& origin,
                  QPointF direction, const QColor& color, const QString& label) {
    const qreal magnitude = std::hypot(direction.x(), direction.y());
    if (magnitude < 1e-4) return;
    const QPointF unit(direction.x() / magnitude, direction.y() / magnitude);
    const QPointF end = origin + direction;
    const QPointF normal(-unit.y(), unit.x());
    painter.setPen(QPen(color, 2.5, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(origin, end);
    painter.setPen(Qt::NoPen);
    painter.setBrush(color);
    painter.drawPolygon(QPolygonF{
        end,
        end - unit * 8.0 + normal * 4.0,
        end - unit * 8.0 - normal * 4.0
    });
    painter.setPen(color);
    painter.drawText(end + unit * 13.0 + QPointF(-4.0, 5.0), label);
}

// x/y/zScreen are the projected directions of the sensor's positive axes,
// expressed in Qt screen coordinates (+Y goes down). A missing Z projection
// is drawn as a dot-in-circle to indicate it points out of the XY screen.
inline void draw(QPainter& painter, const QRect& area,
                 QPointF xScreen, QPointF yScreen, QPointF zScreen,
                 bool zOutOfScreen = false) {
    if (area.width() < 150 || area.height() < 130) return;
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setClipRect(area);
    const QPointF origin(area.left() + 79.0, area.bottom() - 77.0);
    const qreal scale = 42.0;
    QFont font = painter.font();
    font.setBold(true);
    font.setPointSize(10);
    painter.setFont(font);
    auto scaled = [scale](const QPointF& d) { return d * scale; };
    arrow(painter, origin, scaled(xScreen), QColor(255, 75, 75), "X");
    arrow(painter, origin, scaled(yScreen), QColor(60, 220, 95), "Y");
    if (zOutOfScreen) {
        const QPointF dotPosition = origin + QPointF(-18.0, 18.0);
        painter.setPen(QPen(QColor(65, 130, 255), 2));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(dotPosition, 7.0, 7.0);
        painter.setBrush(QColor(65, 130, 255));
        painter.drawEllipse(dotPosition, 2.5, 2.5);
        painter.drawText(dotPosition + QPointF(-5.0, 23.0), "Z");
    } else {
        arrow(painter, origin, scaled(zScreen), QColor(70, 145, 255), "Z");
    }
    painter.setPen(QColor("#e0e9f2"));
    painter.setBrush(QColor("#e0e9f2"));
    painter.drawEllipse(origin, 3.0, 3.0);
    painter.restore();
}
} // namespace PointCloudAxisHud
