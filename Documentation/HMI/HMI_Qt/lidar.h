#ifndef LIDAR_H
#define LIDAR_H

#include <QJsonArray>
#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QTimer>
#include <QUrl>

class QDoubleSpinBox;
class QLabel;
class QProgressBar;
class QPushButton;
class QWidget;
class LidarMap;

class Lidar : public QObject
{
    Q_OBJECT

public:
    explicit Lidar(QObject *parent); // initialisation du minuteur de lecture
    QWidget *createMap(); // carte et boutons de commande
    QWidget *createDistances(); // distances dans les quatre directions
    QWidget *createCalibration(); // réglage de l’orientation du lidar
    void setServer(const QUrl &base); // choix du serveur et première lecture
    void setControl(bool enabled); // autorisation des commandes en mode PC
    void zero(); // envoi de l’angle choisi comme zéro
    void resetMap(); // effacement du dernier scan

signals:
    void updated(const QJsonObject &data); // mesures pour le tableau de bord
    void logMessage(const QString &level, const QString &text); // message pour la console

private:
    void cancelRequest(); // annulation de la requête HTTP
    void request(const QString &action = {}); // lecture du scan ou envoi d’une commande
    void receive(const QJsonObject &data); // mise à jour de la carte et des distances
    void refreshControls(); // état des boutons selon le scan
    void exportScan(bool png); // PNG de la vue ou CSV du tour complet

    QNetworkAccessManager network; // gestion des requêtes HTTP
    QUrl server; // adresse du serveur Flask
    QTimer poll; // délai avant la prochaine lecture
    QNetworkReply *pending = nullptr; // réponse HTTP en cours
    bool control = false; // mode PC actif
    bool busy = false; // commande en cours
    bool angleEdited = false; // angle saisi en attente de validation
    QString state; // état du scan côté serveur
    QString error; // dernière erreur du lidar ou du réseau
    QJsonArray points; // points du dernier tour

    LidarMap *map = nullptr; // dessin de la carte
    QLabel *status = nullptr; // état affiché du lidar
    QLabel *frequency = nullptr; // fréquence de rotation (Hz)
    QPushButton *start = nullptr; // début du scan
    QPushButton *stop = nullptr; // arrêt du scan
    QPushButton *savePng = nullptr; // export de la vue
    QPushButton *saveCsv = nullptr; // export des mesures
    QPushButton *applyZero = nullptr; // validation du zéro lidar
    QLabel *rawAngle = nullptr; // angle brut du point le plus proche (°)
    QLabel *currentAngle = nullptr; // zéro appliqué par le serveur (°)
    QDoubleSpinBox *angle = nullptr; // angle de l’avant du robot à saisir (°)
    QLabel *distances[4] = {}; // avant, gauche, droite, arrière (m)
    QProgressBar *gauges[4] = {}; // jauges dans le même ordre (cm)
};

#endif // LIDAR_H
