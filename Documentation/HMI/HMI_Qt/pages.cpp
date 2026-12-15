#include "mainwindow.h"
#include "ui_mainwindow.h"
#include "lidar.h"
#include "robotlink.h"
#include "visuals.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QJsonArray>
#include <QLineEdit>
#include <QListWidget>
#include <QProgressBar>
#include <QScrollArea>
#include <QSettings>
#include <QSlider>
#include <QButtonGroup>

namespace {
// création d’un encadré dans la grille
QVBoxLayout *card(QGridLayout *grid, const QString &title, int row, int column, int span = 1)
{
    auto *box = new QGroupBox(title);
    auto *layout = new QVBoxLayout(box);
    layout->setSpacing(8);
    grid->addWidget(box, row, column, 1, span);
    return layout;
}

QHBoxLayout *addRow(QVBoxLayout *layout)
{
    auto *row = new QHBoxLayout;
    layout->addLayout(row);
    return row;
}

QPushButton *button(QHBoxLayout *row, const QString &text, const QString &style = {})
{
    auto *control = new QPushButton(text);
    control->setObjectName(style);
    row->addWidget(control);
    return control;
}

QProgressBar *gauge(QVBoxLayout *layout)
{
    auto *bar = new QProgressBar;
    bar->setTextVisible(false);
    bar->setFixedHeight(10);
    bar->setValue(0);
    layout->addWidget(bar);
    return bar;
}

void note(QVBoxLayout *layout, const QString &text)
{
    auto *label = new QLabel(text);
    label->setWordWrap(true);
    label->setObjectName("note");
    layout->addWidget(label);
}
}

// ligne de mesure avec son nom et sa valeur
void MainWindow::field(QVBoxLayout *layout, const QString &caption, const QString &key)
{
    auto *row = addRow(layout);
    auto *label = new QLabel(caption);
    auto *value = new QLabel("—");
    value->setObjectName("value");
    value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    value->setTextFormat(Qt::PlainText);
    value->setWordWrap(true);
    value->setMinimumWidth(55);
    label->setWordWrap(true);
    row->addWidget(label, 5);
    row->addWidget(value, 6);
    // lien entre la clé de la mesure et le texte à actualiser
    fields.insert(key, value);
}

// création des onglets et des boutons du menu
void MainWindow::setupNavigation()
{
    navigation = new QButtonGroup(this);
    struct Page {
        int id;
        QString name;
        QString title;
        QWidget *(MainWindow::*create)();
    };
    // numéro, nom, titre et fonction de création de chaque page
    const Page pages[] = {
        {6, "Connexion", "Connexion et liaison carte", &MainWindow::connections},
        {7, "Init / Calib", "Calibration des capteurs", &MainWindow::calibration},
        {1, "Tête", "Tableau de bord", &MainWindow::dashboard},
        {2, "Yeux", "Lidar et caméra", &MainWindow::vision},
        {3, "Cœur", "Télémétrie", &MainWindow::telemetry},
        {4, "Pattes", "PID et moteurs", &MainWindow::motors},
        {5, "Bec", "Console de débogage", &MainWindow::console}
    };
    for (const auto &page : pages) {
        auto *tab = new QPushButton(page.name + "\n" + page.title);
        tab->setCheckable(true);
        tab->setObjectName("tab");
        tab->setCursor(Qt::PointingHandCursor);
        ui->navigation->addWidget(tab);
        navigation->addButton(tab, page.id);
        titles.insert(page.id, page.title);
        auto *scroll = new QScrollArea;
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setWidget((this->*page.create)());
        // index de la page mémorisé dans le bouton
        tab->setProperty("page", ui->pages->addWidget(scroll));
    }
    connect(navigation, &QButtonGroup::idClicked, this, &MainWindow::showPage);
    showPage(1);
}

// affichage de la page choisie dans le menu ou sur la tête
void MainWindow::showPage(int page)
{
    auto *tab = navigation->button(page);
    if (!tab)
        return;
    tab->setChecked(true);
    ui->title->setText(titles.value(page));
    ui->pages->setCurrentIndex(tab->property("page").toInt());
    if (page == 2)
        refreshCamera();
}

// page Tête avec les mesures du robot
QWidget *MainWindow::dashboard()
{
    auto *page = new QWidget;
    auto *grid = new QGridLayout(page);
    face = new RobotFace;
    face->setMinimumHeight(340);
    grid->addWidget(face, 0, 0, 1, 2);
    grid->setRowStretch(0, 2);
    grid->setColumnStretch(0, 1);
    grid->setColumnStretch(1, 1);
    // clic sur la tête → changement de page
    connect(face, &RobotFace::navigate, this, &MainWindow::showPage);

    auto *state = card(grid, "État du robot", 1, 0);
    field(state, "Équilibre", "equilibre");
    field(state, "Boucle de contrôle", "boucle_hz");
    field(state, "Temps de marche", "temps_marche");
    field(state, "Batterie 3S", "battery");
    bars["batterie"] = gauge(state);

    auto *orientation = card(grid, "Orientation", 1, 1);
    field(orientation, "Inclinaison", "inclinaison");
    field(orientation, "Vitesse angulaire", "vitesse_angulaire");
    field(orientation, "Vitesse roues G / D", "wheels");
    field(orientation, "Cap", "cap");

    auto *link = card(grid, "Liaison", 2, 0);
    field(link, "Télécommande → robot", "telecommande");
    field(link, "Robot → PC", "STATUS_hz");
    field(link, "Latence", "latency");
    field(link, "Signal", "rssi");
    field(link, "Paquets perdus", "pertes");

    auto *scan = card(grid, "Lidar", 2, 1);
    field(scan, "Fréquence", "LIDAR_hz");
    field(scan, "Points par tour", "count");
    field(scan, "Obstacle le plus proche", "closest");
    field(scan, "Port série", "lidarPort");

    recent = new QListWidget;
    recent->setFixedHeight(88);
    card(grid, "Événements récents", 3, 0, 2)->addWidget(recent);
    return page;
}

// page Yeux avec la carte lidar et la caméra
QWidget *MainWindow::vision()
{
    auto *page = new QWidget;
    auto *grid = new QGridLayout(page);
    grid->addWidget(lidar->createMap(), 0, 0, 2, 1);
    grid->setColumnStretch(0, 3);
    grid->setColumnStretch(1, 2);
    auto *video = card(grid, "Caméra avant", 0, 1);
    camera = new QLabel("Caméra éteinte");
    camera->setObjectName("camera");
    camera->setAlignment(Qt::AlignCenter);
    camera->setMinimumSize(245, 180);
    camera->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    video->addWidget(camera, 1);
    auto *row = addRow(video);
    cameraButton = button(row, "Allumer", "primary");
    cameraButton->setCheckable(true);
    resolution = new QComboBox;
    // résolutions de la caméra au format 4/3
    for (int w : {160, 320, 640})
        resolution->addItem(QString("%1 × %2").arg(w).arg(w * 3 / 4), w);
    resolution->setCurrentIndex(1);
    fps = new QComboBox;
    for (int rate : {2, 5, 10, 20})
        fps->addItem(QString("%1 Hz").arg(rate), rate);
    row->addWidget(resolution);
    row->addWidget(fps);
    field(video, "Dernière image", "CAM_age");
    connect(cameraButton, &QPushButton::toggled, this, [this](bool on) {
        cameraButton->setText(on ? "Éteindre" : "Allumer");
        frame = {};
        face->setFrame(frame);
        refreshCamera();
        if (on)
            configureCamera();
    });
    // envoi des nouveaux réglages après sélection
    connect(resolution, &QComboBox::activated, this, &MainWindow::configureCamera);
    connect(fps, &QComboBox::activated, this, &MainWindow::configureCamera);
    grid->addWidget(lidar->createDistances(), 1, 1);
    grid->setRowStretch(0, 1);
    return page;
}

// page Cœur avec les courbes en temps réel
QWidget *MainWindow::telemetry()
{
    auto *page = new QWidget;
    auto *grid = new QGridLayout(page);
    const QStringList names = {"Inclinaison (°)", "Vitesse des roues (m/s)", "Commande moteurs (%)"};
    // trois graphiques de deux courbes chacun
    for (int i = 0; i < 3; ++i) {
        plots[i] = new TrendPlot(i == 0 ? "Mesure" : "Gauche", i == 0 ? "Consigne" : "Droite");
        card(grid, names[i], i / 2, i % 2)->addWidget(plots[i]);
    }
    auto *power = card(grid, "Alimentation et températures", 1, 1);
    field(power, "Tension batterie", "tension");
    field(power, "Courant", "courant");
    field(power, "Driver gauche", "temperature_driver_gauche");
    field(power, "Driver droit", "temperature_driver_droit");
    field(power, "IMU", "temperature_imu");
    field(power, "Batterie", "temperature_batterie");
    for (int i = 0; i < 2; ++i) {
        grid->setColumnStretch(i, 1);
        grid->setRowStretch(i, 1);
    }
    return page;
}

// page Connexion pour régler les adresses du robot et du lidar
QWidget *MainWindow::connections()
{
    auto *page = new QWidget;
    auto *grid = new QGridLayout(page);
    auto *servers = card(grid, "Serveurs du GyroBot", 0, 0, 2);
    // dernières adresses utilisées ou adresses par défaut
    QSettings settings;
    robotUrl = new QLineEdit(settings.value("robot", "ws://100.121.63.60:8765").toString());
    lidarUrl = new QLineEdit(settings.value("lidar", "http://100.121.63.60:5000").toString());
    servers->addWidget(new QLabel("Robot et caméra · WebSocket"));
    servers->addWidget(robotUrl);
    servers->addWidget(new QLabel("Serveur Flask du lidar · HTTP"));
    servers->addWidget(lidarUrl);
    auto *row = addRow(servers);
    auto *apply = button(row, "Appliquer et connecter", "primary");
    connectButton = button(row, "Déconnecter");
    connect(apply, &QPushButton::clicked, this, &MainWindow::configureServers);
    connect(connectButton, &QPushButton::clicked, this, [this] {
        ui->takeControl->setChecked(false);
        robot->setUrl({});
        lidar->setServer({});
        connectButton->setEnabled(false);
        resetRobot();
    });
    field(servers, "WebSocket", "network");
    field(servers, "Lidar", "mapping");

    auto *uart = card(grid, "Connexion UART · GPIO", 1, 0);
    field(uart, "Port", "uartPort");
    field(uart, "Débit", "baud");
    field(uart, "État", "uartState");
    field(uart, "Dernière trame", "uartAge");
    testUart = button(addRow(uart), "Tester la liaison");
    // demande de test UART via le WebSocket
    connect(testUart, &QPushButton::clicked, this, [this] {
        if (robot->send({{"cmd", "uart_test"}}))
            logMessage("CMD", "Test UART demandé");
    });
    note(uart, "Raspberry Pi 5 · GPIO 14 (TXD) et GPIO 15 (RXD).");
    auto *board = card(grid, "Carte détectée", 1, 1);
    field(board, "Modèle", "model");
    field(board, "Firmware", "firmware");
    field(board, "ID série", "serial");
    field(board, "Port GPIO ouvert", "opened");
    field(board, "Réception trame", "rx");
    field(board, "Handshake", "handshake");
    field(board, "Flux télémétrie", "flux");
    grid->setRowStretch(2, 1);
    return page;
}

// page de calibration des capteurs
QWidget *MainWindow::calibration()
{
    auto *page = new QWidget;
    auto *grid = new QGridLayout(page);
    auto *steps = card(grid, "Étapes de calibration", 0, 0);
    field(steps, "IMU à plat, immobile", "calibration_imu");
    field(steps, "Zéro lidar", "zero");
    field(steps, "Test moteurs G / D", "test_moteurs");
    field(steps, "Équilibre initial", "equilibre");
    bars["progression_calibration"] = gauge(steps);
    auto *row = addRow(steps);
    auto *imu = button(row, "Calibrer IMU");
    auto *test = button(row, "Test moteurs");
    auto *sequence = button(addRow(steps), "Lancer la séquence", "primary");
    robotControls << imu << test << sequence;
    // commandes associées aux boutons de calibration
    connect(imu, &QPushButton::clicked, this, [this] { sendCommand("CALIB_IMU"); });
    connect(test, &QPushButton::clicked, this, [this] { sendCommand("TEST_MOTEURS"); });
    connect(sequence, &QPushButton::clicked, this, [this] { sendCommand("CALIB_SEQUENCE"); });

    grid->addWidget(lidar->createCalibration(), 0, 1);
    auto *bias = card(grid, "Biais mesurés", 1, 0);
    field(bias, "Gyro X / Y / Z", "gyro");
    field(bias, "Offset angle", "offset_angle");
    auto *checklist = card(grid, "Avant de démarrer", 1, 1);
    for (auto item : {"Robot posé au sol", "Roues libres", "Zone dégagée sur 1 m"})
        checklist->addWidget(new QCheckBox(item));
    grid->setRowStretch(2, 1);
    return page;
}

// page Pattes pour régler les gains PID
QWidget *MainWindow::motors()
{
    auto *page = new QWidget;
    auto *grid = new QGridLayout(page);
    auto *pid = card(grid, "Régulation d’équilibre", 0, 0);
    // paramètres de chaque gain (clé, nom, maximum, pas, valeur initiale)
    struct Gain { QString key; QString label; double max; double step; double initial; };
    const Gain parameters[] = {
        {"kp", "Angle · Kp", 40, .5, 18.5},
        {"ki", "Angle · Ki", 5, .05, .4},
        {"kd", "Angle · Kd", 10, .05, 1.2},
        {"kp2", "Vitesse · Kp", 5, .05, .6},
        {"ki2", "Vitesse · Ki", 1, .01, .08}
    };
    QSettings settings;
    for (const auto &gain : parameters) {
        auto *row = addRow(pid);
        row->addWidget(new QLabel(gain.label), 1);
        auto *input = new QDoubleSpinBox;
        input->setRange(0, gain.max);
        input->setSingleStep(gain.step);
        input->setValue(settings.value("pid/" + gain.key, gain.initial).toDouble());
        row->addWidget(input);
        auto *slider = new QSlider(Qt::Horizontal);
        slider->setRange(0, qRound(gain.max / gain.step));
        slider->setValue(qRound(input->value() / gain.step));
        pid->addWidget(slider);
        gains.insert(gain.key, input);
        pcControls << input << slider;
        // valeur du gain = position du curseur × pas
        connect(slider, &QSlider::valueChanged, this, [input, gain](int position) {
            input->setValue(gain.step * position);
        });
        connect(input, &QDoubleSpinBox::valueChanged, this, [this, slider, gain](double value) {
            // blocage du signal de retour du curseur
            const QSignalBlocker block(slider);
            slider->setValue(qRound(value / gain.step));
            if (ui->takeControl->isChecked())
                editedGains.insert(gain.key);
        });
    }
    auto *row = addRow(pid);
    auto *apply = button(row, "Appliquer au robot", "primary");
    auto *save = button(row, "Enregistrer le profil");
    robotControls << apply;
    pcControls << save;
    // sauvegarde du profil PID sur le PC
    connect(save, &QPushButton::clicked, this, [this] {
        QSettings settings;
        for (auto it = gains.cbegin(); it != gains.cend(); ++it)
            settings.setValue("pid/" + it.key(), it.value()->value());
        settings.sync();
        if (settings.status() == QSettings::NoError)
            logMessage("OK", "Profil PID enregistré sur ce PC");
        else
            logMessage("ERR", "Échec de l’enregistrement du profil");
    });
    connect(apply, &QPushButton::clicked, this, [this] {
        // préfixes des gains angle (p, i, d) et vitesse (k, j)
        const QStringList keys = {"kp", "ki", "kd", "kp2", "ki2"};
        const QString prefixes = "pidkj";
        for (int i = 0; i < keys.size(); ++i) {
            const auto value = QString::number(gains[keys[i]]->value(), 'f', 2);
            if (!sendCommand(QString(prefixes.at(i)) + value)) {
                logMessage("WARN", "Envoi du profil PID interrompu");
                return;
            }
        }
        editedGains.clear();
    });
    note(pid, "Les valeurs initiales proviennent du profil local. La télémétrie PID actualise les gains disponibles. Le bouton Appliquer envoie les cinq gains à la carte.");
    auto *right = new QVBoxLayout;
    grid->addLayout(right, 0, 1);
    auto *limits = new QGroupBox("Limites");
    auto *limitsLayout = new QVBoxLayout(limits);
    field(limitsLayout, "Angle de coupure", "angle_coupure");
    field(limitsLayout, "Couple maximal", "couple_max");
    field(limitsLayout, "Rampe d’accélération", "rampe_acceleration");
    right->addWidget(limits);
    auto *outputs = new QGroupBox("Moteurs");
    auto *outputLayout = new QVBoxLayout(outputs);
    field(outputLayout, "Gauche", "commande_gauche");
    bars["commande_gauche"] = gauge(outputLayout);
    field(outputLayout, "Droit", "commande_droite");
    bars["commande_droite"] = gauge(outputLayout);
    right->addWidget(outputs);
    right->addStretch();
    grid->setColumnStretch(0, 3);
    grid->setColumnStretch(1, 2);
    grid->setRowStretch(1, 1);
    return page;
}

// page Bec pour lire les messages et envoyer des commandes
QWidget *MainWindow::console()
{
    auto *page = new QWidget;
    auto *grid = new QGridLayout(page);
    auto *console = card(grid, "Console", 0, 0);
    auto *filters = addRow(console);
    for (const QString level : {"OK", "INFO", "WARN", "ERR", "CMD"}) {
        auto *filter = button(filters, level, "filter");
        filter->setCheckable(true);
        filter->setChecked(true);
        // filtrage de la console par niveau de message
        connect(filter, &QPushButton::toggled, this, [this, level](bool visible) {
            if (visible)
                hiddenLevels.remove(level);
            else
                hiddenLevels.insert(level);
            for (int i = 0; i < log->count(); ++i) {
                auto *line = log->item(i);
                if (line->data(Qt::UserRole).toString() == level)
                    line->setHidden(!visible);
            }
        });
    }
    log = new QListWidget;
    log->setObjectName("console");
    log->setWordWrap(true);
    log->setMinimumHeight(190);
    console->addWidget(log, 1);
    auto *row = addRow(console);
    auto *input = new QLineEdit;
    input->setPlaceholderText("Commande");
    row->addWidget(input, 1);
    auto *send = button(row, "Envoyer", "primary");
    pcControls << input << send;
    // touche Entrée = bouton Envoyer
    connect(input, &QLineEdit::returnPressed, send, &QPushButton::click);
    connect(send, &QPushButton::clicked, this, [this, input] {
        if (sendCommand(input->text().trimmed()))
            input->clear();
    });
    row = addRow(console);
    auto *imu = button(row, "Calibrer IMU");
    zeroButton = button(row, "Zéro lidar");
    resetButton = button(row, "Réinitialiser la carte");
    auto *stop = button(addRow(console), "Arrêt d’urgence", "danger");
    robotControls << imu << stop;
    connect(imu, &QPushButton::clicked, this, [this] { sendCommand("CALIB_IMU"); });
    connect(zeroButton, &QPushButton::clicked, lidar, &Lidar::zero);
    connect(resetButton, &QPushButton::clicked, lidar, &Lidar::resetMap);
    connect(stop, &QPushButton::clicked, this, [this] { sendCommand("ARRET_URGENCE"); });

    auto *frames = card(grid, "Trames reçues", 0, 1);
    auto *head = addRow(frames);
    for (auto label : {"Trame", "Cadence", "Dernière"})
        head->addWidget(new QLabel(label), 1);
    // fréquence et âge de chaque type de trame
    for (const QString type : {"IMU", "ODOM", "LIDAR", "CAM", "STATUS", "BATT"}) {
        auto *line = addRow(frames);
        line->addWidget(new QLabel(type), 1);
        for (const QString suffix : {"_hz", "_age"}) {
            auto *value = new QLabel("—");
            fields.insert(type + suffix, value);
            line->addWidget(value, 1);
        }
    }
    frames->addSpacing(20);
    field(frames, "Port série", "uartPort");
    field(frames, "Débit", "baud");
    field(frames, "WebSocket reçu", "bytes");
    frames->addStretch();
    grid->setColumnStretch(0, 3);
    grid->setColumnStretch(1, 2);
    return page;
}
