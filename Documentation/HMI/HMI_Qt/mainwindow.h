#pragma once

#include <QElapsedTimer>
#include <QFile>
#include <QHash>
#include <QImage>
#include <QJsonObject>
#include <QMainWindow>
#include <QSet>

namespace Ui { class MainWindow; }
class RobotFace;
class RobotLink;
class Lidar;
class TrendPlot;
class QVBoxLayout;
class QLineEdit;
class QDoubleSpinBox;
class QComboBox;
class QProgressBar;
class QLabel;
class QListWidget;
class QPushButton;
class QButtonGroup;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget *parent = nullptr); // création des pages et des connexions
    ~MainWindow() override; // libération de l’interface

private:
    void setupNavigation(); // création du menu de gauche
    void showPage(int page); // affichage de la page choisie
    QWidget *dashboard(); // Tête, tableau de bord
    QWidget *vision(); // Yeux, lidar et caméra
    QWidget *telemetry(); // Cœur, courbes et températures
    QWidget *motors(); // Pattes, réglages PID et moteurs
    QWidget *console(); // Bec, messages et commandes
    QWidget *connections(); // adresses des serveurs et liaison UART
    QWidget *calibration(); // réglages des capteurs
    void field(QVBoxLayout *layout, const QString &caption, const QString &key); // création d’une ligne de mesure
    void display(const QString &key, const QString &text); // mise à jour des champs de même clé
    void configureServers(); // vérification des adresses et connexion
    void refreshControls(); // accès aux boutons selon le mode PC
    void refreshCamera(); // affichage de la dernière image
    void configureCamera(); // envoi de la résolution et de la cadence
    void receiveRobot(const QJsonObject &data, qint64 bytes); // lecture de la trame du robot
    void receiveLidar(const QJsonObject &data); // résumé du scan sur le tableau de bord
    void updateUart(const QJsonObject &uart); // état de la liaison carte / Raspberry Pi
    bool sendCommand(const QString &command); // envoi d’une commande de la console
    void logMessage(const QString &level, const QString &text, const QString &time = {}); // ajout d’un message au journal
    void recordEvent(const QString &type, QJsonObject data); // écriture d’une ligne CSV
    void toggleRecording(); // début ou fin de l’enregistrement
    void updateClock(); // durée de session et âge des trames
    void updateFrame(const QString &type); // calcul de la fréquence par type de trame
    void resetRobot(); // effacement des mesures après déconnexion

    Ui::MainWindow *ui; // éléments de mainwindow.ui
    Lidar *lidar; // gestion du lidar par HTTP
    RobotLink *robot; // liaison WebSocket avec le robot
    RobotFace *face; // tête interactive du manchot
    QButtonGroup *navigation; // boutons du menu
    QHash<int, QString> titles; // titre par numéro de page
    QMultiHash<QString, QLabel *> fields; // affichages associés à chaque mesure
    QList<QWidget *> robotControls; // commandes en mode PC avec robot connecté
    QList<QWidget *> pcControls; // réglages accessibles en mode PC
    QHash<QString, QProgressBar *> bars; // jauges par nom de mesure
    QHash<QString, QDoubleSpinBox *> gains; // champs de saisie des gains PID
    QSet<QString> editedGains; // gains modifiés en attente d’envoi
    QLineEdit *robotUrl; // adresse WebSocket du robot
    QLineEdit *lidarUrl; // adresse HTTP du serveur lidar
    QPushButton *connectButton; // bouton Déconnecter
    QPushButton *testUart; // test de la liaison UART
    QPushButton *zeroButton; // réglage du zéro lidar
    QPushButton *resetButton; // effacement de la carte
    QPushButton *cameraButton; // affichage ou arrêt de la vidéo
    QComboBox *resolution; // dimensions de l’image en pixels
    QComboBox *fps; // nombre d’images par seconde
    QLabel *camera; // zone d’affichage de la vidéo
    QImage frame; // dernière image décodée
    TrendPlot *plots[3]; // inclinaison, vitesse des roues, commande moteurs
    QListWidget *log; // historique de la console
    QListWidget *recent; // trois derniers événements
    QSet<QString> hiddenLevels; // niveaux masqués dans la console
    QJsonObject values; // dernières mesures du robot
    bool connected = false; // état de la connexion WebSocket
    bool lidarAvailable = false; // disponibilité du serveur lidar
    qint64 receivedBytes = 0; // total des octets reçus du robot
    QElapsedTimer clock; // temps écoulé depuis le lancement
    QHash<QString, qint64> lastFrame; // instant de réception par type de trame (ms)
    QFile recording; // fichier CSV de la session
    double recordedScan = 0; // horodatage du dernier scan enregistré (s)
    qint64 recordingStart = 0; // début ou dernière reprise (ms)
    qint64 recordedTime = 0; // durée cumulée avant la dernière pause (ms)
};
