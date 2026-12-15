#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "lidar.h"
#include "robotlink.h"
#include "visuals.h"

#include <QComboBox>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QJsonDocument>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QProgressBar>
#include <QScreen>
#include <QSettings>
#include <cmath>

namespace {
// style commun aux widgets
const char windowStyle[] = R"(
    QWidget { font-family: "Segoe UI"; font-size: 13px; color: #0b1f5c; }
    QMainWindow, #centralwidget, QStatusBar { background: #cde9ff; }
    #panel, #header, #sidebar {
        background: #fbf9f3; border: 2px solid #0b1f5c; border-radius: 20px;
    }
    #header { padding: 3px 8px; }
    #brand { font-size: 21px; font-weight: 900; letter-spacing: 1px; padding-right: 10px; }
    #title { font-size: 21px; font-weight: 700; padding: 4px 10px 0; }
    #value, #mode, #duration { font-weight: 700; }
    #duration { font-size: 19px; }
    #note { color: #465982; font-size: 12px; }
    #robotBadge, #uartBadge, #lidarBadge {
        padding: 5px 9px; border-radius: 11px; background: #eaf3ff; font-weight: 600;
    }
    QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }
    QGroupBox {
        background: #eaf3ff; border: 2px solid #0b1f5c; border-radius: 16px;
        padding: 24px 6px 6px; font-weight: 700; font-size: 15px;
    }
    QGroupBox::title { subcontrol-origin: border; subcontrol-position: top left; left: 16px; top: 9px; }
    QPushButton {
        background: #fbf9f3; font-weight: 600; border: 2px solid #0b1f5c;
        border-radius: 14px; padding: 5px 10px; min-height: 17px;
    }
    QPushButton#tab { text-align: left; padding: 6px 12px; border-color: transparent; }
    QPushButton#tab:checked, QPushButton#primary, QPushButton#takeControl, QPushButton#filter:checked {
        color: white; background: #0b347c; border-color: #0b1f5c;
    }
    QPushButton#takeControl:checked { color: #0b1f5c; background: #f0a93a; }
    QPushButton#danger { color: white; background: #b62d3e; }
    QPushButton:hover, QPushButton#tab:hover { background: #ceeaff; color: #0b1f5c; }
    QPushButton:pressed { background: #9ccfff; }
    QPushButton:disabled, QPushButton#primary:disabled, QPushButton#danger:disabled {
        color: #697993; border-color: #b0bfd7; background: #e1e9f4;
    }
    QLineEdit, QComboBox, QDoubleSpinBox {
        background: white; border: 1px solid #94add1; border-radius: 7px; padding: 5px;
    }
    QLineEdit:focus, QComboBox:focus, QDoubleSpinBox:focus { border-color: #1874cd; }
    QLineEdit:disabled, QDoubleSpinBox:disabled { background: #e0e8f4; color: #566a87; }
    QSlider::groove:horizontal { height: 6px; background: #c0d3ef; border-radius: 3px; }
    QSlider::sub-page:horizontal { background: #378bf0; border-radius: 3px; }
    QSlider::handle:horizontal { width: 14px; margin: -4px 0; background: #0b347c; border-radius: 7px; }
    QSlider::handle:horizontal:disabled { background: #869ab7; }
    QProgressBar { background: white; border: 1px solid #8299bd; border-radius: 5px; }
    QProgressBar::chunk { background: #29ad80; border-radius: 4px; }
    QListWidget { background: transparent; border: none; }
    QListWidget::item { padding: 3px; }
    #console, #camera { background: #0b1f5c; color: #dbecff; border-radius: 12px; }
    #console { font-family: Consolas; padding: 6px; }
)";

// format des mesures et des unités
QString number(const QJsonValue &value, const QString &unit = {})
{
    if (value.isDouble()) {
        const double n = value.toDouble();
        const auto text = n == std::trunc(n) ? QString::number(n, 'f', 0) : QLocale().toString(n, 'g', 5);
        return text + unit;
    }
    if (value.isBool())
        return value.toBool() ? "Oui" : "Non";
    return value.toString("—");
}

QString elapsed(qint64 milliseconds)
{
    const auto seconds = milliseconds / 1000;
    return QString("%1:%2:%3").arg(seconds / 3600, 2, 10, QChar('0'))
        .arg(seconds / 60 % 60, 2, 10, QChar('0')).arg(seconds % 60, 2, 10, QChar('0'));
}
}

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent), ui(new Ui::MainWindow), lidar(new Lidar(this)), robot(new RobotLink(this))
{
    QCoreApplication::setOrganizationName("GyroBot");
    QCoreApplication::setApplicationName("IHM_Gyrobot");
    // chargement de mainwindow.ui
    ui->setupUi(this);
    setStyleSheet(QString::fromUtf8(windowStyle));
    resize(size().boundedTo(screen()->availableGeometry().size() - QSize(30, 70)));
    clock.start();
    setupNavigation();
    // passage en mode PC ou en lecture seule
    connect(ui->takeControl, &QPushButton::toggled, this, [this](bool pc) {
        ui->takeControl->setText(pc ? "Rendre la main" : "Prendre la main");
        ui->mode->setText(pc ? "Écriture PC" : "Lecture seule");
        face->setControl(pc);
        lidar->setControl(pc);
        refreshControls();
        logMessage("INFO", pc ? "Commandes PC activées" : "Retour en lecture seule");
    });
    // signal updated du lidar → receiveLidar
    connect(lidar, &Lidar::updated, this, &MainWindow::receiveLidar);
    connect(lidar, &Lidar::logMessage, this, [this](const QString &level, const QString &text) {
        logMessage(level, text);
    });
    // signal received du WebSocket → receiveRobot
    connect(robot, &RobotLink::received, this, &MainWindow::receiveRobot);
    connect(robot, &RobotLink::connectionChanged, this, [this](bool online, const QString &detail) {
        const bool changed = connected != online;
        // retour en lecture seule après une coupure
        if (!online && connected) {
            ui->takeControl->setChecked(false);
            resetRobot();
        }
        connected = online;
        ui->robotBadge->setText(online ? "● Robot connecté" : "○ Robot hors ligne");
        ui->robotBadge->setToolTip(detail);
        display("network", detail);
        refreshControls();
        if (changed)
            logMessage(online ? "OK" : "WARN", detail);
        if (online && cameraButton->isChecked())
            configureCamera();
    });
    connect(ui->record, &QPushButton::clicked, this, &MainWindow::toggleRecording);
    connect(ui->pause, &QPushButton::toggled, this, [this](bool paused) {
        // cumul du temps avant chaque pause
        if (paused)
            recordedTime += clock.elapsed() - recordingStart;
        else
            recordingStart = clock.elapsed();
        ui->pause->setText(paused ? "Reprendre" : "Pause");
        ui->mark->setEnabled(!paused && recording.isOpen());
    });
    connect(ui->mark, &QPushButton::clicked, this, [this] {
        logMessage("INFO", "Repère de session");
    });
    // actualisation des durées toutes les 250 ms
    auto *timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, &MainWindow::updateClock);
    timer->start(250);
    refreshControls();
    configureServers();
}

MainWindow::~MainWindow()
{
    delete ui;
}

// mise à jour des champs de même clé
void MainWindow::display(const QString &key, const QString &text)
{
    for (auto *label : fields.values(key)) {
        if (label->text() != text)
            label->setText(text);
    }
}

// connexion au robot et au serveur du lidar
void MainWindow::configureServers()
{
    const QUrl ws(robotUrl->text().trimmed());
    const QUrl http(lidarUrl->text().trimmed());
    // vérification des adresses WebSocket et HTTP
    if ((!ws.isEmpty() && (!ws.isValid() || ws.host().isEmpty() ||
                           (ws.scheme() != "ws" && ws.scheme() != "wss"))) ||
        (!http.isEmpty() && (!http.isValid() || http.host().isEmpty() ||
                             (http.scheme() != "http" && http.scheme() != "https"))) ||
        (ws.isEmpty() && http.isEmpty())) {
        QMessageBox::warning(this, "Connexion", "Renseigne une adresse ws:// ou http:// valide pour chaque service utilisé.");
        return;
    }
    // sauvegarde des adresses pour le prochain démarrage
    QSettings settings;
    settings.setValue("robot", ws.toString());
    settings.setValue("lidar", http.toString());
    ui->takeControl->setChecked(false);
    connectButton->setEnabled(true);
    robot->setUrl(ws);
    lidar->setServer(http);
}

// accès aux boutons selon le mode et les connexions
void MainWindow::refreshControls()
{
    const bool pc = ui->takeControl->isChecked();
    for (auto *widget : pcControls)
        widget->setEnabled(pc);
    for (auto *widget : robotControls)
        widget->setEnabled(pc && connected);
    testUart->setEnabled(connected);
    zeroButton->setEnabled(pc && lidarAvailable);
    resetButton->setEnabled(pc && lidarAvailable);
}

// remise à zéro après déconnexion du robot
void MainWindow::resetRobot()
{
    connected = false;
    values = {};
    lastFrame.clear();
    receivedBytes = 0;
    for (auto *plot : plots)
        plot->clear();
    for (auto *bar : std::as_const(bars))
        bar->setValue(0);
    // conservation des mesures du lidar sur sa liaison HTTP
    for (auto it = fields.cbegin(); it != fields.cend(); ++it) {
        static const QSet<QString> lidarKeys = {"LIDAR_hz", "LIDAR_age", "zero", "mapping", "count", "closest", "lidarPort"};
        if (!lidarKeys.contains(it.key()) && it.key() != "network")
            it.value()->setText("—");
    }
    ui->uartBadge->setText("UART en attente");
    frame = {};
    face->setFrame(frame);
    refreshCamera();
    refreshControls();
}

// envoi des commandes de la console
bool MainWindow::sendCommand(const QString &command)
{
    if (command.isEmpty() || !ui->takeControl->isChecked())
        return false;
    // commandes lidar vers le serveur Flask
    if (command.toUpper() == "ZERO_LIDAR" || command.toUpper() == "RESET_CARTE") {
        if (!lidarAvailable) {
            logMessage("WARN", "Lidar indisponible");
            return false;
        }
        if (command.toUpper() == "ZERO_LIDAR")
            lidar->zero();
        else
            lidar->resetMap();
        return true;
    }
    // autres commandes via debug_cmd sur le WebSocket
    if (!robot->send({{"cmd", "debug_cmd"}, {"valeur", command}})) {
        logMessage("ERR", "Commande non transmise · Vérifie la liaison robot");
        return false;
    }
    logMessage("CMD", command);
    return true;
}

// réglages caméra (format 4/3 et images par seconde)
void MainWindow::configureCamera()
{
    const int w = resolution->currentData().toInt();
    if (connected && !robot->send({{"cmd", "cam_config"}, {"res", QJsonArray{w, w * 3 / 4}},
                                   {"fps", fps->currentData().toInt()}}))
        logMessage("ERR", "Échec de l’envoi des paramètres caméra");
}

// affichage de la caméra au bon format
void MainWindow::refreshCamera()
{
    if (!cameraButton->isChecked())
        camera->setText("Caméra éteinte");
    else if (frame.isNull())
        camera->setText("En attente d’image…");
    else
        camera->setPixmap(QPixmap::fromImage(frame).scaled(camera->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
}

// affichage du dernier tour lidar sur le tableau de bord
void MainWindow::receiveLidar(const QJsonObject &data)
{
    const QJsonArray points = data["points"].toArray();
    const QString state = data["etat"].toString();
    const bool scanning = state == "scan";
    lidarAvailable = !state.isEmpty();
    const QString status = !lidarAvailable ? "Lidar hors ligne" : state == "erreur" ? "Erreur lidar"
                         : scanning ? "Lidar actif" : state == "arrete" ? "Lidar arrêté" : "Lidar en transition";
    ui->lidarBadge->setText(status);
    display("mapping", data["erreur"].isString() ? data["erreur"].toString() : status);
    display("LIDAR_hz", scanning ? number(data["frequence_hz"], " Hz") : "—");
    display("LIDAR_age", number(data["age_ms"], " ms"));
    display("zero", number(data["angle_zero"], "°"));
    display("count", data["mise_a_jour"].isDouble() ? QString::number(points.size()) : "—");
    display("lidarPort", lidarAvailable ? data["port"].toString() + " · " + number(data["baudrate"], " bauds") : "—");
    // recherche de la distance minimale sur le tour complet
    double nearest = INFINITY;
    double angle = 0;
    for (const auto &entry : points) {
        const auto point = entry.toObject();
        const double distance = point["distance"].toDouble();
        if (distance > 0 && distance < nearest) {
            nearest = distance;
            angle = point["angle"].toDouble();
        }
    }
    display("closest", std::isfinite(nearest) ? QString("%L1 m · %L2°").arg(nearest, 0, 'f', 2).arg(angle, 0, 'f', 1) : "—");
    face->setScan(points);
    const double timestamp = data["mise_a_jour"].toDouble();
    // un seul enregistrement par tour grâce à l’horodatage
    if (timestamp > 0 && timestamp != recordedScan && recording.isOpen() && !ui->pause->isChecked()) {
        recordEvent("lidar", data);
        recordedScan = timestamp;
    }
    refreshControls();
}

// état de la liaison UART du Raspberry Pi
void MainWindow::updateUart(const QJsonObject &uart)
{
    const bool active = uart["connecte"].toBool();
    ui->uartBadge->setText(active ? "● UART connecté" : "○ UART déconnecté");
    display("uartState", active ? "Connecté" : uart["statut"].toString("Déconnecté"));
    display("uartPort", uart["port"].toString("/dev/ttyAMA0"));
    display("baud", number(uart.value("baudrate").toDouble(115200), " bauds"));
    display("uartAge", number(uart["age_trame_ms"], " ms"));
    display("model", uart["carte_nom"].toString("—"));
    display("firmware", uart["firmware"].toString("—"));
    display("serial", uart["id_serie"].toString("—"));
    display("opened", active || uart["port_ouvert"].toBool() ? "Oui" : "Non");
    display("rx", active || uart["age_trame_ms"].isDouble() ? "Oui" : "En attente");
    display("handshake", active ? "OK" : "En attente");
    display("flux", number(uart["flux_hz"], " Hz"));
}

// fréquence en Hz = 1 000 / intervalle en ms
void MainWindow::updateFrame(const QString &type)
{
    const qint64 now = clock.elapsed();
    const qint64 interval = now - lastFrame.value(type, now);
    if (interval > 0)
        display(type + "_hz", QString("%L1 Hz").arg(1000.0 / interval, 0, 'f', 1));
    lastFrame[type] = now;
}

// lecture des données envoyées par le robot
void MainWindow::receiveRobot(const QJsonObject &data, qint64 bytes)
{
    receivedBytes += bytes;
    display("bytes", QString("%L1 Mo").arg(receivedBytes / 1000000., 0, 'f', 2));
    updateFrame("STATUS");
    // latence estimée entre le robot et le PC
    if (data["timestamp"].isDouble()) {
        const auto delay = QDateTime::currentMSecsSinceEpoch() - data["timestamp"].toInteger();
        display("latency", QString::number(delay) + " ms");
    }
    if (data["uart"].isObject())
        updateUart(data["uart"].toObject());

    if (data["image_cam"].isString()) {
        updateFrame("CAM");
        if (cameraButton->isChecked()) {
            // décodage de l’image Base64 après retrait du préfixe
            auto encoded = data["image_cam"].toString().toLatin1();
            if (encoded.startsWith("data:"))
                encoded.remove(0, encoded.indexOf(',') + 1);
            frame = QImage::fromData(QByteArray::fromBase64(encoded));
            face->setFrame(frame);
            refreshCamera();
        }
    }

    // unités associées aux clés du JSON
    static const QHash<QString, QString> units = {
        {"equilibre", ""}, {"boucle_hz", " Hz"}, {"temps_marche", " s"},
        {"batterie", " %"}, {"tension", " V"}, {"courant", " A"},
        {"inclinaison", "°"}, {"vitesse_angulaire", " °/s"}, {"cap", "°"},
        {"vitesse_gauche", ""}, {"vitesse_droite", ""}, {"consigne", "°"},
        {"telecommande", ""}, {"rssi", " dBm"}, {"pertes", " %"},
        {"temperature_driver_gauche", " °C"}, {"temperature_driver_droit", " °C"},
        {"temperature_imu", " °C"}, {"temperature_batterie", " °C"},
        {"angle_coupure", "°"}, {"couple_max", " %"}, {"rampe_acceleration", " m/s²"},
        {"commande_gauche", " %"}, {"commande_droite", " %"},
        {"calibration_imu", ""}, {"test_moteurs", ""}, {"offset_angle", "°"},
        {"biais_x", ""}, {"biais_y", ""}, {"biais_z", ""}, {"progression_calibration", " %"}
    };
    // mise à jour des mesures présentes dans la trame
    for (auto it = data.constBegin(); it != data.constEnd(); ++it) {
        const auto key = it.key();
        if (!units.contains(key))
            continue;
        values[key] = it.value();
        display(key, number(it.value(), units.value(key)));
        if (bars.contains(key))
            bars[key]->setValue(qBound(0, qRound(std::abs(it.value().toDouble())), 100));
    }
    if (data.contains("batterie") || data.contains("tension")) {
        updateFrame("BATT");
        display("battery", number(values["tension"], " V") + " · " + number(values["batterie"], " %"));
    }
    // ajout des mesures aux courbes de télémétrie
    if (data.contains("vitesse_gauche") || data.contains("vitesse_droite")) {
        updateFrame("ODOM");
        display("wheels", number(values["vitesse_gauche"]) + " / " + number(values["vitesse_droite"]) + " m/s");
        plots[1]->append(data["vitesse_gauche"].toDouble(NAN), data["vitesse_droite"].toDouble(NAN));
    }
    if (data.contains("inclinaison")) {
        updateFrame("IMU");
        plots[0]->append(data["inclinaison"].toDouble(NAN), values.value("consigne").toDouble(NAN));
    }
    if (data.contains("commande_gauche") || data.contains("commande_droite"))
        plots[2]->append(data["commande_gauche"].toDouble(NAN), data["commande_droite"].toDouble(NAN));
    if (data.contains("biais_x") || data.contains("biais_y") || data.contains("biais_z"))
        display("gyro", number(values["biais_x"]) + " / " + number(values["biais_y"]) + " / " + number(values["biais_z"]) + " °/s");

    // mise à jour des gains PID non modifiés par l’utilisateur
    const auto pid = data["pid"].isObject() ? data["pid"].toObject() : data;
    for (auto it = gains.cbegin(); it != gains.cend(); ++it) {
        if (pid[it.key()].isDouble() && !editedGains.contains(it.key()) && !it.value()->hasFocus()) {
            it.value()->setValue(pid[it.key()].toDouble());
            editedGains.remove(it.key());
        }
    }
    // lecture des messages texte ou JSON de la console
    auto receiveLog = [this](const QJsonValue &entry) {
        if (entry.isString())
            logMessage("INFO", entry.toString());
        else if (entry.isObject()) {
            const auto line = entry.toObject();
            logMessage(line["niveau"].toString("INFO"), line["texte"].toString(), line["heure"].toString());
        }
    };
    receiveLog(data["log"]);
    for (const auto &entry : data["logs"].toArray())
        receiveLog(entry);
    // enregistrement de la télémétrie sans les images ni les logs
    if (recording.isOpen()) {
        auto telemetry = data;
        telemetry.remove("image_cam");
        telemetry.remove("log");
        telemetry.remove("logs");
        if (!telemetry.isEmpty())
            recordEvent("robot", telemetry);
    }
}

void MainWindow::logMessage(const QString &level, const QString &text, const QString &time)
{
    if (text.isEmpty())
        return;
    const auto stamp = time.isEmpty() ? QTime::currentTime().toString("HH:mm:ss") : time;
    const auto message = stamp + "   " + level + "   " + text;
    static const QHash<QString, QColor> colors = {
        {"ERR", QColor("#ff9494")}, {"WARN", QColor("#ffd079")}, {"OK", QColor("#6ee4af")},
        {"CMD", QColor("#ffa953")}, {"INFO", QColor("#a5eaff")}
    };
    auto *item = new QListWidgetItem(message, log);
    item->setData(Qt::UserRole, level);
    item->setForeground(colors.value(level, Qt::white));
    item->setHidden(hiddenLevels.contains(level));
    // limites de l’historique (1 500 messages, 3 sur le tableau de bord)
    if (log->count() > 1500)
        delete log->takeItem(0);
    log->scrollToBottom();
    recent->insertItem(0, message);
    if (recent->count() > 3)
        delete recent->takeItem(3);
    statusBar()->showMessage(message, 4500);
    recordEvent(level, {{"texte", text}});
}

// démarrage ou arrêt de l’enregistrement CSV
void MainWindow::toggleRecording()
{
    if (recording.isOpen()) {
        if (!ui->pause->isChecked())
            recordedTime += clock.elapsed() - recordingStart;
        const bool ok = recording.flush();
        recording.close();
        ui->record->setText("Enregistrer CSV");
        ui->pause->setChecked(false);
        ui->pause->setEnabled(false);
        ui->mark->setEnabled(false);
        logMessage(ok ? "OK" : "ERR", (ok ? "Session enregistrée · " : "Erreur d’écriture · ") + recording.fileName());
        return;
    }
    // nom du fichier basé sur la date et l’heure
    const auto name = QDateTime::currentDateTime().toString("'gyrobot-'yyyyMMdd-HHmmss'.csv'");
    auto path = QFileDialog::getSaveFileName(this, "Enregistrer la session", name, "Session CSV (*.csv)");
    if (path.isEmpty())
        return;
    recording.setFileName(path);
    if (!recording.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        logMessage("ERR", recording.errorString());
        return;
    }
    recordingStart = clock.elapsed();
    recordedTime = 0;
    recordedScan = 0;
    ui->record->setText("Arrêter le CSV");
    ui->record->setToolTip(path);
    ui->pause->setEnabled(true);
    ui->mark->setEnabled(true);
    recording.write("horodatage,temps_ms,type,donnees_json\r\n");
    logMessage("INFO", "Début de session");
}

void MainWindow::recordEvent(const QString &type, QJsonObject data)
{
    if (!recording.isOpen() || ui->pause->isChecked())
        return;
    const auto timestamp = QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs).toUtf8();
    // durée de la session hors pauses
    const auto ms = recordedTime + clock.elapsed() - recordingStart;
    const auto json = QJsonDocument(data).toJson(QJsonDocument::Compact);
    // doublement des guillemets du JSON pour le CSV
    const auto line = timestamp + ',' + QByteArray::number(ms) + ",\"" + type.toUtf8().replace("\"", "\"\"")
                    + "\",\"" + QByteArray(json).replace("\"", "\"\"") + "\"\r\n";
    if (recording.write(line) != line.size()) {
        const auto error = recording.errorString();
        recording.close();
        ui->record->setText("Enregistrer CSV");
        ui->pause->setEnabled(false);
        ui->mark->setEnabled(false);
        logMessage("ERR", "Enregistrement interrompu · " + error);
    }
}

void MainWindow::updateClock()
{
    if (recording.isOpen()) {
        const auto time = recordedTime + (ui->pause->isChecked() ? 0 : clock.elapsed() - recordingStart);
        ui->duration->setText(elapsed(time));
    }
    // temps écoulé depuis la dernière trame de chaque type
    for (auto it = lastFrame.cbegin(); it != lastFrame.cend(); ++it) {
        const auto age = clock.elapsed() - it.value();
        display(it.key() + "_age", age < 1000 ? QString::number(age) + " ms" : elapsed(age));
        if (age > 3000)
            display(it.key() + "_hz", "—");
    }
}
