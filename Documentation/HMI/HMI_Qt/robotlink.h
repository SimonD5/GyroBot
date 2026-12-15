#ifndef ROBOTLINK_H
#define ROBOTLINK_H

#include <QJsonObject>
#include <QObject>
#include <QTimer>
#include <QUrl>

class QWebSocket;

class RobotLink : public QObject
{
    Q_OBJECT

public:
    explicit RobotLink(QObject *parent = nullptr); // initialisation des deux minuteurs
    ~RobotLink() override; // fermeture de la liaison

    void setUrl(const QUrl &url); // adresse du robot, vide pour déconnecter
    bool send(const QJsonObject &message); // envoi d’une commande JSON

signals:
    void connectionChanged(bool connected, const QString &detail); // état de la connexion et motif
    void received(const QJsonObject &data, qint64 bytes); // données reçues et taille en octets

private:
    QWebSocket *socket = nullptr; // liaison WebSocket avec le robot
    int pendingMessages = 0; // messages en attente d’envoi (32 max)
    QUrl address; // adresse utilisée à la reconnexion
    QTimer retry; // nouvelle tentative après 3 s
    QTimer timeout; // limite de connexion ou d’envoi (6 s)

    void receiveMessage(const QByteArray &message); // décodage du JSON reçu
    void open(); // ouverture du WebSocket
    void close(); // arrêt des minuteurs et de la connexion
    void reconnect(const QString &reason); // nouvel essai après une coupure
};

#endif
