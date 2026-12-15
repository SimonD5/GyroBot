#pragma once

#include <QImage>
#include <QJsonArray>
#include <QPolygonF>
#include <QWidget>

class RobotFace : public QWidget
{
    Q_OBJECT

public:
    explicit RobotFace(QWidget *parent = nullptr); // initialisation de la tête interactive
    void setScan(const QJsonArray &points); // points du lidar dans l’œil gauche
    void setFrame(const QImage &frame); // image caméra dans l’œil droit
    void setControl(bool enabled); // affichage du mode PC ou RC
    QSize sizeHint() const override; // taille conseillée pour la tête

signals:
    void navigate(int page); // numéro de la page demandée

protected:
    void paintEvent(QPaintEvent *) override; // dessin du manchot
    void mouseMoveEvent(QMouseEvent *event) override; // repérage de la zone survolée
    void mousePressEvent(QMouseEvent *event) override; // zone au début du clic
    void mouseReleaseEvent(QMouseEvent *event) override; // validation du clic sur la même zone
    void leaveEvent(QEvent *) override; // fin du survol

private:
    QTransform faceTransform() const; // échelle et position du dessin
    int pageAt(QPointF position) const; // page sous le curseur, 0 hors des boutons
    QPolygonF scan; // points de l’aperçu lidar
    QImage camera; // dernière image de la caméra
    bool pcControl = false; // mode PC affiché
    int hovered = 0; // numéro de la zone survolée
    int pressed = 0; // numéro de la zone pressée
};

class TrendPlot : public QWidget
{
public:
    TrendPlot(const QString &firstLabel, const QString &secondLabel, QWidget *parent = nullptr); // création du graphique à deux courbes
    void append(double first, double second); // ajout d’une valeur par courbe
    void clear(); // effacement des mesures
    QSize sizeHint() const override; // taille conseillée du graphique

protected:
    void paintEvent(QPaintEvent *) override; // tracé des axes, courbes et légendes

private:
    QString labels[2]; // nom de chaque courbe
    QList<QPointF> samples; // 120 dernières paires de mesures
};
