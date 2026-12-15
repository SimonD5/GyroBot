#include "lidar.h"

#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QJsonDocument>
#include <QMouseEvent>
#include <QNetworkReply>
#include <QPainter>
#include <QPainterPath>
#include <QProgressBar>
#include <QPushButton>
#include <QSaveFile>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <cmath>

class LidarMap : public QWidget
{
public:
    explicit LidarMap(QWidget *parent) : QWidget(parent)
    {
        setMinimumSize(320, 280);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        setCursor(Qt::OpenHandCursor);
        setToolTip("Faire glisser la carte pour déplacer la vue");
    }

    void setPoints(const QJsonArray &points)
    {
        positions.clear();
        positions.reserve(points.size());
        for (const auto &item : points) {
            const auto point = item.toObject();
            // repère écran (horizontal = y, vertical = −x)
            positions.append(QPointF(point["y"].toDouble(), -point["x"].toDouble()));
        }
        update();
    }

    void center()
    {
        offset = {};
        update();
    }

    void setRange(double meters)
    {
        range = meters;
        update();
    }

    double range = 3;

protected:
    // dessin de la carte et des points du lidar
    void paintEvent(QPaintEvent *) override
    {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        QPainterPath frame;
        frame.addRoundedRect(rect(), 16, 16);
        painter.fillPath(frame, QColor("#0b1f5c"));
        painter.setClipPath(frame);
        // origine au centre de la carte
        painter.translate(width() / 2., height() / 2.);
        painter.scale(scale(), scale());
        painter.translate(offset);

        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(34, 195, 240, 36));
        painter.drawPie(QRectF(-240, -240, 480, 480), 64 * 16, 52 * 16);
        const QPen grid(QColor(34, 195, 240, 110), 1.4);
        painter.setPen(grid);
        painter.setBrush(Qt::NoBrush);
        painter.drawLine(0, -255, 0, 255);
        painter.drawLine(-290, 0, 290, 0);
        auto font = painter.font();
        font.setPixelSize(15);
        painter.setFont(font);
        // trois cercles espacés d’un tiers de la portée
        for (int ring = 1; ring <= 3; ++ring) {
            const int radius = 85 * ring;
            painter.setPen(grid);
            painter.drawEllipse(QPoint(), radius, radius);
            painter.setPen(QColor("#22c3f0"));
            painter.drawText(6, -radius + 18, locale().toString(range * ring / 3, 'g', 3) + " m");
        }

        painter.setPen(QPen(Qt::white, 4.5, Qt::SolidLine, Qt::RoundCap));
        // conversion des mètres en unités du dessin (rayon de 255)
        for (const auto &position : positions)
            painter.drawPoint(position * (255. / range));
        painter.setPen(QPen(Qt::white, 1.5));
        painter.setBrush(QColor("#f0a93a"));
        painter.drawPolygon(QPolygonF{{0, -16}, {-11, 12}, {11, 12}});
    }

    void mousePressEvent(QMouseEvent *event) override
    {
        if (event->button() == Qt::LeftButton) {
            // point de départ du glissement de la carte
            anchor = event->position() / scale() - offset;
            setCursor(Qt::ClosedHandCursor);
        }
    }

    void mouseMoveEvent(QMouseEvent *event) override
    {
        if (event->buttons().testFlag(Qt::LeftButton)) {
            offset = event->position() / scale() - anchor;
            update();
        }
    }

    void mouseReleaseEvent(QMouseEvent *) override { setCursor(Qt::OpenHandCursor); }

private:
    double scale() const { return qMin(width() / 600., height() / 520.); }
    QPointF offset;
    QPointF anchor;
    QList<QPointF> positions;
};

Lidar::Lidar(QObject *parent) : QObject(parent)
{
    poll.setSingleShot(true);
    connect(&poll, &QTimer::timeout, this, [this] { request(); });
}

// création de la carte et de ses boutons
QWidget *Lidar::createMap()
{
    auto *box = new QGroupBox("Carte lidar");
    box->setMinimumWidth(430);
    auto *layout = new QVBoxLayout(box);
    auto *header = new QHBoxLayout;
    status = new QLabel;
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    frequency = new QLabel("— Hz");
    header->addWidget(status, 1);
    header->addWidget(frequency);
    layout->addLayout(header);
    map = new LidarMap(box);
    layout->addWidget(map, 1);

    auto *view = new QHBoxLayout;
    auto *center = new QPushButton("Centrer");
    auto *less = new QPushButton("Zoom −");
    auto *more = new QPushButton("Zoom +");
    auto *range = new QLabel("3 m");
    view->addWidget(center);
    view->addWidget(less);
    view->addWidget(more);
    view->addStretch();
    view->addWidget(range);
    layout->addLayout(view);
    connect(center, &QPushButton::clicked, map, &LidarMap::center);
    // zoom par facteur 2 entre 0,75 et 12 m
    const auto zoom = [this, less, more, range](double factor) {
        map->setRange(qBound(0.75, map->range * factor, 12.));
        less->setEnabled(map->range < 12);
        more->setEnabled(map->range > 0.75);
        range->setText(QLocale().toString(map->range, 'g', 3) + " m");
    };
    connect(less, &QPushButton::clicked, this, [zoom] { zoom(2); });
    connect(more, &QPushButton::clicked, this, [zoom] { zoom(0.5); });

    auto *actions = new QHBoxLayout;
    start = new QPushButton("Démarrer");
    start->setObjectName("primary");
    stop = new QPushButton("Arrêter");
    savePng = new QPushButton("PNG");
    saveCsv = new QPushButton("CSV");
    savePng->setToolTip("Exporter la vue actuelle au format PNG");
    saveCsv->setToolTip("Exporter le tour complet au format CSV");
    actions->addWidget(start);
    actions->addWidget(stop);
    actions->addStretch();
    actions->addWidget(savePng);
    actions->addWidget(saveCsv);
    layout->addLayout(actions);
    connect(start, &QPushButton::clicked, this, [this] { request("demarrer"); });
    connect(stop, &QPushButton::clicked, this, [this] { request("arreter"); });
    connect(savePng, &QPushButton::clicked, this, [this] { exportScan(true); });
    connect(saveCsv, &QPushButton::clicked, this, [this] { exportScan(false); });
    refreshControls();
    return box;
}

// jauges de distance dans les quatre directions
QWidget *Lidar::createDistances()
{
    auto *box = new QGroupBox("Distances lidar");
    box->setMinimumWidth(260);
    auto *layout = new QVBoxLayout(box);
    const QStringList labels = {"Avant", "Gauche", "Droite", "Arrière"};
    for (int i = 0; i < 4; ++i) {
        auto *row = new QHBoxLayout;
        distances[i] = new QLabel("— m");
        row->addWidget(new QLabel(labels[i]));
        row->addStretch();
        row->addWidget(distances[i]);
        layout->addLayout(row);
        gauges[i] = new QProgressBar;
        gauges[i]->setRange(0, 1200);
        gauges[i]->setTextVisible(false);
        gauges[i]->setValue(0);
        gauges[i]->setFixedHeight(10);
        layout->addWidget(gauges[i]);
    }
    return box;
}

// réglage de l’angle correspondant à l’avant du robot
QWidget *Lidar::createCalibration()
{
    auto *box = new QGroupBox("Orientation du lidar");
    auto *form = new QFormLayout(box);
    rawAngle = new QLabel("—");
    currentAngle = new QLabel("—");
    form->addRow("Angle brut le plus proche", rawAngle);
    form->addRow("Zéro appliqué", currentAngle);
    angle = new QDoubleSpinBox;
    angle->setRange(0, 359.99);
    angle->setSuffix("°");
    form->addRow("Angle brut vers l’avant", angle);
    auto *help = new QLabel("Place un objet devant le robot et reporte son angle brut pour définir l’avant.");
    help->setWordWrap(true);
    form->addRow(help);
    applyZero = new QPushButton("Zéro lidar");
    form->addRow(applyZero);
    connect(angle, &QDoubleSpinBox::valueChanged, this, [this] { angleEdited = true; });
    connect(applyZero, &QPushButton::clicked, this, &Lidar::zero);
    refreshControls();
    return box;
}

void Lidar::cancelRequest()
{
    poll.stop();
    if (pending) {
        // désactivation du signal de fin avant annulation
        pending->disconnect(this);
        pending->abort();
        pending->deleteLater();
        pending = nullptr;
    }
    busy = false;
}

void Lidar::setServer(const QUrl &base)
{
    cancelRequest();
    server = base;
    angleEdited = false;
    error.clear();
    receive({});
    // première lecture sur le nouveau serveur
    if (!server.isEmpty())
        request();
}

void Lidar::setControl(bool enabled)
{
    control = enabled;
    refreshControls();
}

void Lidar::zero()
{
    request("zero");
}

void Lidar::resetMap()
{
    request("reinitialiser");
}

// lecture du lidar avec GET ou envoi d’une commande avec POST
void Lidar::request(const QString &action)
{
    const bool command = !action.isEmpty();
    if (server.isEmpty() || busy || (command && (!control || state.isEmpty()))) {
        if (command)
            emit logMessage("WARN", "Commande lidar indisponible");
        return;
    }

    // priorité aux commandes sur la lecture en cours
    cancelRequest();
    QUrl url = server;
    url.setPath("/api/mapping" + (command ? "/" + action : QString()));
    QNetworkRequest query(url);
    query.setTransferTimeout(3500);
    if (command) {
        busy = true;
        refreshControls();
        query.setHeader(QNetworkRequest::ContentTypeHeader, "application/json");
        QJsonObject body;
        // angle de référence en degrés pour le zéro lidar
        if (action == "zero")
            body["angle"] = angle->value();
        pending = network.post(query, QJsonDocument(body).toJson(QJsonDocument::Compact));
    } else {
        pending = network.get(query);
    }

    // traitement de la réponse HTTP dès sa réception
    connect(pending, &QNetworkReply::finished, this, [this, action, command] {
        auto *reply = pending;
        pending = nullptr;
        reply->deleteLater();
        const auto data = QJsonDocument::fromJson(reply->readAll()).object();
        const bool ok = reply->error() == QNetworkReply::NoError;
        if (command) {
            if (ok && action == "zero")
                angleEdited = false;
            emit logMessage(ok ? "OK" : "ERR", data["message"].toString(
                ok ? "Commande lidar envoyée" : "Lidar · " + reply->errorString()));
            // attente du nouvel état avant réactivation des boutons
            busy = false;
            state.clear();
            request();
            return;
        }

        // vérification de l’état et de la liste des points
        const bool valid = ok && data["etat"].isString() && data["points"].isArray();
        const QString message = valid ? data["erreur"].toString()
                                      : ok ? "Réponse lidar invalide" : reply->errorString();
        if (!message.isEmpty() && message != error)
            emit logMessage("ERR", "Lidar · " + message);
        error = message;
        receive(valid ? data : QJsonObject());
        // prochaine lecture dans 200 ms, ou 1,5 s en cas d’erreur
        poll.start(valid ? 200 : 1500);
    });
}

// lecture des points et calcul des distances autour du robot
void Lidar::receive(const QJsonObject &data)
{
    state = data["etat"].toString();
    points = data["points"].toArray();
    const double offset = data["angle_zero"].toDouble();
    if (map) {
        map->setPoints(points);
        frequency->setText(state == "scan" && data["frequence_hz"].isDouble()
            ? QLocale().toString(data["frequence_hz"].toDouble(), 'f', 1) + " Hz" : "— Hz");
    }

    // angles avant, gauche, droite et arrière en degrés
    constexpr double directions[] = {0, 270, 90, 180};
    double nearest = INFINITY;
    double raw = 0;
    double minima[] = {INFINITY, INFINITY, INFINITY, INFINITY};
    for (const auto &item : points) {
        const auto point = item.toObject();
        const double distance = point["distance"].toDouble();
        const double bearing = point["angle"].toDouble();
        if (distance <= 0)
            continue;
        if (distance < nearest) {
            nearest = distance;
            // angle brut = angle corrigé + décalage, modulo 360°
            raw = std::fmod(bearing + offset, 360.);
        }
        for (int i = 0; i < 4; ++i) {
            // distance minimale à ±15° autour de chaque direction
            if (std::abs(std::remainder(bearing - directions[i], 360.)) <= 15.)
                minima[i] = qMin(minima[i], distance);
        }
    }

    // conversion des mètres en centimètres pour les jauges
    for (int i = 0; i < 4 && distances[i]; ++i) {
        const bool valid = std::isfinite(minima[i]);
        distances[i]->setText(valid ? QLocale().toString(minima[i], 'f', 2) + " m" : "— m");
        gauges[i]->setValue(valid ? qMin(1200, qRound(minima[i] * 100)) : 0);
    }
    if (angle) {
        currentAngle->setText(state.isEmpty() ? "—" : QLocale().toString(offset, 'f', 2) + "°");
        rawAngle->setText(std::isfinite(nearest) ? QLocale().toString(raw, 'f', 2) + "°" : "—");
        // conservation de l’angle en cours de saisie
        if (!angleEdited && !angle->hasFocus() && !state.isEmpty()) {
            const QSignalBlocker blocker(angle);
            angle->setValue(offset);
        }
    }
    refreshControls();
    // envoi des mesures au tableau de bord
    emit updated(data);
}

void Lidar::refreshControls()
{
    const bool writable = control && !state.isEmpty() && !busy;
    if (angle) {
        angle->setEnabled(writable);
        applyZero->setEnabled(writable);
    }
    if (!map)
        return;

    // boutons de démarrage et d’arrêt selon l’état du scan
    start->setEnabled(writable && (state == "arrete" || state == "erreur"));
    stop->setEnabled(writable && (state == "demarrage" || state == "scan"));
    savePng->setEnabled(!points.isEmpty());
    saveCsv->setEnabled(!points.isEmpty());

    static const QHash<QString, QString> labels = {
        {"arrete", "Scan arrêté"}, {"demarrage", "Démarrage…"},
        {"scan", "Scan en cours"}, {"arret", "Arrêt en cours…"}, {"erreur", "Erreur lidar"}
    };
    QString text = labels.value(state, server.isEmpty() ? "Lidar déconnecté" : "Connexion…");
    if (!error.isEmpty())
        text = state.isEmpty() ? "Serveur lidar inaccessible" : "Erreur lidar · " + error;
    if (busy)
        text = "Commande en cours…";
    if (!control && !state.isEmpty())
        text += " · Lecture seule";
    status->setText(text);
    status->setToolTip(error);
}

// export de la vue en PNG ou des mesures en CSV
void Lidar::exportScan(bool png)
{
    // copie du scan avant le choix du fichier
    const auto scan = points;
    const auto image = png ? map->grab() : QPixmap();
    const auto suffix = png ? QString(".png") : QString(".csv");
    auto path = QFileDialog::getSaveFileName(map, "Exporter le scan", "gyrobot-lidar" + suffix,
                                            png ? "Image PNG (*.png)" : "Mesures CSV (*.csv)");
    if (path.isEmpty())
        return;
    if (!path.endsWith(suffix, Qt::CaseInsensitive))
        path += suffix;

    QSaveFile file(path);
    bool ok = file.open(QIODevice::WriteOnly);
    if (ok && png) {
        ok = image.save(&file, "PNG");
    } else if (ok) {
        QByteArray csv("angle_deg,distance_m,x_avant_m,y_droite_m\r\n");
        // une ligne CSV par point du tour complet
        for (const auto &item : scan) {
            const auto point = item.toObject();
            csv += QByteArray::number(point["angle"].toDouble(), 'g', 12) + ','
                 + QByteArray::number(point["distance"].toDouble(), 'g', 12) + ','
                 + QByteArray::number(point["x"].toDouble(), 'g', 12) + ','
                 + QByteArray::number(point["y"].toDouble(), 'g', 12) + "\r\n";
        }
        ok = file.write(csv) == csv.size();
    }
    if (ok && file.commit())
        emit logMessage("OK", "Export lidar · " + path);
    else
        emit logMessage("ERR", "Export lidar impossible · " + file.errorString());
}
