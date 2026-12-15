#include "visuals.h"

#include <QJsonObject>
#include <QLineF>
#include <QLocale>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <cmath>

namespace {
const QColor ink("#0B1F5C");
const QColor blue("#3B8CF0");
const QColor cyan("#22C3F0");
const QColor orange("#F0A93A");
constexpr int sampleLimit = 120;

// dessin du contour et du masque du manchot
void drawShell(QPainter &p)
{
    p.setBrush(blue);
    p.setPen(QPen(ink, 4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    QPainterPath feathers;
    feathers.moveTo(430, 26);
    feathers.quadTo(408, -20, 462, 2);
    feathers.quadTo(456, 30, 430, 26);
    feathers.moveTo(500, 14);
    feathers.quadTo(486, -36, 542, -2);
    feathers.quadTo(528, 26, 500, 14);
    feathers.moveTo(568, 26);
    feathers.quadTo(574, -18, 614, 6);
    feathers.quadTo(594, 32, 568, 26);
    p.drawPath(feathers);

    QPainterPath shell(QPointF(60, 260));
    shell.cubicTo(60, 100, 250, 10, 500, 10);
    shell.cubicTo(750, 10, 940, 100, 940, 260);
    shell.cubicTo(940, 400, 780, 435, 500, 435);
    shell.cubicTo(220, 435, 60, 400, 60, 260);
    p.setPen(QPen(ink, 5));
    p.drawPath(shell);

    QPainterPath mask(QPointF(500, 105));
    mask.cubicTo(440, 45, 300, 35, 205, 85);
    mask.cubicTo(110, 135, 70, 250, 110, 320);
    mask.cubicTo(160, 400, 300, 420, 500, 420);
    mask.cubicTo(700, 420, 840, 400, 890, 320);
    mask.cubicTo(930, 250, 890, 135, 795, 85);
    mask.cubicTo(700, 35, 560, 45, 500, 105);
    p.setBrush(QColor("#FBF9F3"));
    p.drawPath(mask);

    p.setPen(Qt::NoPen);
    p.setBrush(QColor(59, 140, 240, 31));
    for (int x : {310, 690})
        p.drawEllipse(QPoint(x, 290), 150, 150);

    p.setPen(QPen(cyan, 8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPolyline(QPolygon{{150, 250}, {150, 170}, {392, 170}, {428, 205},
                            {572, 205}, {608, 170}, {850, 170}, {850, 250}});
}

// œil gauche pour le lidar, œil droit pour la caméra
void drawEye(QPainter &p, int x, const QPolygonF &scan, const QImage &frame)
{
    p.save();
    p.translate(x, 285);
    QPen dashed(cyan, 4, Qt::SolidLine, Qt::FlatCap);
    dashed.setDashPattern({1, 2});
    p.setPen(dashed);
    p.setBrush(Qt::NoBrush);
    p.drawEllipse(QPoint(), 106, 106);
    p.setBrush(ink);
    p.setPen(QPen(cyan, 6));
    p.drawEllipse(QPoint(), 96, 96);

    if (x == 310) {
        p.setPen(QPen(QColor(34, 195, 240, 120), 1.4));
        p.setBrush(Qt::NoBrush);
        for (int r : {28, 56, 84})
            p.drawEllipse(QPoint(), r, r);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(34, 195, 240, 48));
        p.drawPie(-75, -75, 150, 150, 65 * 16, 50 * 16);
        p.setPen(QPen(Qt::white, 2.7, Qt::SolidLine, Qt::RoundCap));
        p.drawPoints(scan);
        p.setPen(Qt::NoPen);
        p.setBrush(orange);
        p.drawPolygon(QPolygon{{0, -9}, {-7, 8}, {7, 8}});
    } else {
        if (!frame.isNull()) {
            p.save();
            // découpage circulaire de l’image caméra
            QPainterPath clip;
            clip.addEllipse(QPointF(), 88, 88);
            p.setClipPath(clip);
            const int side = qMin(frame.width(), frame.height());
            QRect source((frame.width() - side) / 2, (frame.height() - side) / 2, side, side);
            p.drawImage(QRect(-88, -88, 176, 176), frame, source);
            p.restore();
        } else {
            p.setPen(QPen(QColor("#42609F"), 4));
            p.drawRoundedRect(-31, -22, 46, 39, 7, 7);
            p.drawPolygon(QPolygon{{15, -10}, {33, -19}, {33, 14}, {15, 5}});
        }
        p.setPen(QPen(cyan, 2));
        p.drawRoundedRect(-50, 49, 100, 24, 12, 12);
        p.drawText(QRect(-50, 49, 100, 24), Qt::AlignCenter, frame.isNull() ? "CAM" : "CAM · ON");
    }
    p.setPen(Qt::NoPen);
    p.setBrush(Qt::white);
    p.drawEllipse(QPoint(-48, -53), 9, 9);
    p.restore();
}
}

RobotFace::RobotFace(QWidget *parent) : QWidget(parent)
{
    setMouseTracking(true);
    setMinimumHeight(230);
    setAccessibleName("Manchot interactif du GyroBot");
}

QSize RobotFace::sizeHint() const
{
    return {740, 360};
}

void RobotFace::setControl(bool enabled)
{
    pcControl = enabled;
    update();
}

void RobotFace::setScan(const QJsonArray &points)
{
    scan.clear();
    // aperçu lidar limité à 3 m dans l’œil gauche
    for (const auto &value : points) {
        const auto point = value.toObject();
        const double distance = point.value("distance").toDouble();
        if (distance > 0 && distance <= 3)
            scan.append(QPointF(point.value("y").toDouble() * 28, -point.value("x").toDouble() * 28));
    }
    update();
}

void RobotFace::setFrame(const QImage &frame)
{
    camera = frame;
    update();
}

QTransform RobotFace::faceTransform() const
{
    // même échelle pour le dessin et les zones cliquables
    const double scale = qMin(width() / 920., height() / 480.);
    QTransform transform;
    transform.translate(width() / 2., height() / 2.);
    transform.scale(scale, scale);
    transform.translate(-500, -215);
    return transform;
}

// dessin de la tête du robot
void RobotFace::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHints(QPainter::Antialiasing | QPainter::SmoothPixmapTransform);
    p.setTransform(faceTransform());
    drawShell(p);

    p.setPen(QPen(cyan, 4));
    p.setBrush(hovered == 6 ? QColor("#B3EEFF") : QColor(Qt::transparent));
    p.drawRoundedRect(118, 100, 44, 44, 6, 6);
    p.setPen(QPen(cyan, 5));
    p.drawLine(128, 136, 128, 124);
    p.drawLine(140, 136, 140, 114);
    p.drawLine(152, 136, 152, 128);

    p.save();
    p.translate(860, 122);
    p.setPen(QPen(cyan, 4));
    p.setBrush(hovered == 7 ? QColor("#B3EEFF") : QColor(Qt::transparent));
    p.drawEllipse(QPoint(), 20, 20);
    p.setBrush(cyan);
    p.drawEllipse(QPoint(), 5, 5);
    // huit branches espacées de 45°
    for (int i = 0; i < 8; ++i) {
        p.drawLine(20, 0, 34, 0);
        p.rotate(45);
    }
    p.restore();

    QFont label = font();
    label.setBold(true);
    label.setPixelSize(14);
    p.setFont(label);
    p.setOpacity(hovered == 2 ? .82 : 1);
    drawEye(p, 310, scan, camera);
    drawEye(p, 690, scan, camera);
    p.setOpacity(1);

    QPainterPath beak(QPointF(452, 300));
    beak.quadTo(500, 262, 548, 300);
    beak.quadTo(500, 345, 452, 300);
    p.setBrush(hovered == 5 ? orange.lighter(123) : orange);
    p.setPen(QPen(ink, 4));
    p.drawPath(beak);
    label.setPixelSize(17);
    p.setFont(label);
    p.setPen(ink);
    p.drawText(QRect(457, 283, 86, 36), Qt::AlignCenter, pcControl ? "PC" : "RC");
    p.drawText(QRect(355, 355, 290, 34), Qt::AlignCenter,
               pcControl ? "PC aux commandes" : "Télécommande active");

    p.setPen(QPen(ink, 3));
    p.setBrush(hovered == 4 ? orange.lighter(123) : orange);
    QPainterPath foot(QPointF(405, 418));
    foot.quadTo(384, 428, 392, 440);
    foot.lineTo(428, 440);
    foot.quadTo(434, 426, 420, 418);
    foot.closeSubpath();
    p.drawPath(foot);
    // deuxième patte par symétrie
    p.translate(1000, 0);
    p.scale(-1, 1);
    p.drawPath(foot);
}

int RobotFace::pageAt(QPointF position) const
{
    if (!width() || !height())
        return 0;
    // coordonnées du clic à l’échelle du dessin d’origine
    const auto pt = faceTransform().inverted().map(position);
    // numéro de page selon la zone cliquée
    if (QRectF(110, 92, 60, 60).contains(pt))
        return 6;
    if (QLineF(pt, QPointF(860, 122)).length() <= 38)
        return 7;
    for (int x : {310, 690})
        if (QLineF(pt, QPointF(x, 285)).length() <= 110)
            return 2;
    if (QRectF(450, 278, 100, 50).contains(pt))
        return 5;
    if (QRectF(380, 409, 60, 40).contains(pt) || QRectF(560, 409, 60, 40).contains(pt))
        return 4;
    return 0;
}

void RobotFace::mouseMoveEvent(QMouseEvent *event)
{
    const int page = pageAt(event->position());
    if (page == hovered)
        return;
    hovered = page;
    setCursor(hovered ? Qt::PointingHandCursor : Qt::ArrowCursor);
    update();
}

void RobotFace::leaveEvent(QEvent *)
{
    hovered = 0;
    unsetCursor();
    update();
}

void RobotFace::mousePressEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton)
        pressed = pageAt(event->position());
}

void RobotFace::mouseReleaseEvent(QMouseEvent *event)
{
    if (event->button() != Qt::LeftButton)
        return;
    const int page = pressed;
    pressed = 0;
    // validation du clic après relâchement sur la même zone
    if (page && page == pageAt(event->position()))
        emit navigate(page);
}

TrendPlot::TrendPlot(const QString &firstLabel, const QString &secondLabel, QWidget *parent)
    : QWidget(parent), labels{firstLabel, secondLabel}
{
    setMinimumSize(250, 152);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

QSize TrendPlot::sizeHint() const
{
    return {370, 210};
}

// ajout d’une mesure en gardant les 120 dernières
void TrendPlot::append(double first, double second)
{
    if (samples.size() == sampleLimit)
        samples.removeFirst();
    samples.append(QPointF(first, second));
    update();
}

void TrendPlot::clear()
{
    samples.clear();
    update();
}

void TrendPlot::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    double low = 0;
    double high = 0;
    bool empty = true;
    // recherche des bornes communes aux deux courbes
    for (const auto &sample : samples) {
        for (double value : {sample.x(), sample.y()}) {
            if (!std::isfinite(value))
                continue;
            low = qMin(low, value);
            high = qMax(high, value);
            empty = false;
        }
    }
    const double span = high - low;
    const double margin = span > 0 ? span * .1 : 1;
    high += margin;
    low -= margin;
    const QColor colors[] = {QColor("#008DBB"), QColor("#DB8112")};
    const QRectF plot(58, 12, width() - 69, height() - 52);
    // graduations de l’axe vertical
    for (int i = 0; i <= 4; ++i) {
        const double y = plot.top() + i * plot.height() / 4;
        p.setPen(QPen(QColor("#B4CCEB"), 1, Qt::DashLine));
        p.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y));
        if (!empty) {
            const double value = high - i * (high - low) / 4;
            p.setPen(ink);
            p.drawText(QRectF(0, y - 10, 52, 20), Qt::AlignRight | Qt::AlignVCenter,
                       locale().toString(value, 'f', span < 5 ? 2 : 1));
        }
    }
    if (empty) {
        p.setPen(ink);
        p.drawText(plot, Qt::AlignCenter, "En attente de mesures");
    }
    for (int series = 0; series < 2; ++series) {
        const int x = 10 + series * width() / 2;
        p.setPen(QPen(colors[series], 5, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(x, height() - 14, x + 12, height() - 14);
        p.setPen(ink);
        p.drawText(QRect(x + 21, height() - 27, width() / 2 - 30, 26),
                   Qt::AlignLeft | Qt::AlignVCenter, labels[series]);

        p.setPen(QPen(colors[series], 2.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        QPointF previous;
        bool connected = false;
        for (int i = 0; i < samples.size(); ++i) {
            const double value = series ? samples[i].y() : samples[i].x();
            // interruption de la courbe en cas de donnée manquante
            if (!std::isfinite(value)) {
                connected = false;
                continue;
            }
            // conversion du numéro d’échantillon et de sa valeur en pixels
            const QPointF point(plot.left() + i * plot.width() / (sampleLimit - 1),
                                plot.bottom() - (value - low) * plot.height() / (high - low));
            if (connected)
                p.drawLine(previous, point);
            else
                p.drawPoint(point);
            previous = point;
            connected = true;
        }
    }
}
