#include "robotlink.h"

#include <QJsonDocument>
#include <QNetworkProxy>
#include <QWebSocket>

RobotLink::RobotLink(QObject *parent) : QObject(parent)
{
    // délai de reconnexion de 3 s
    retry.setSingleShot(true);
    retry.setInterval(3000);
    connect(&retry, &QTimer::timeout, this, &RobotLink::open);

    // délai maximal de connexion ou d’envoi de 6 s
    timeout.setSingleShot(true);
    timeout.setInterval(6000);
    connect(&timeout, &QTimer::timeout, this, [this] {
        reconnect("Délai WebSocket dépassé");
    });
}

RobotLink::~RobotLink()
{
    close();
}

// changement de serveur (adresse vide = déconnexion)
void RobotLink::setUrl(const QUrl &url)
{
    close();
    address = url;
    if (url.isEmpty()) {
        emit connectionChanged(false, "Robot déconnecté");
    } else if (!url.isValid() || url.host().isEmpty() || url.port(80) == 0
               || (url.scheme() != "ws" && url.scheme() != "wss")) {
        emit connectionChanged(false, "Adresse WebSocket invalide");
    } else {
        emit connectionChanged(false, "Connexion au robot…");
        open();
    }
}

// ouverture du WebSocket vers le robot
void RobotLink::open()
{
    socket = new QWebSocket(QString(), QWebSocketProtocol::VersionLatest, this);
    socket->setProxy(QNetworkProxy::NoProxy);
    // limite de 16 Mo par trame et par message
    constexpr quint64 maxSize = 16 * 1024 * 1024;
    socket->setMaxAllowedIncomingFrameSize(maxSize);
    socket->setMaxAllowedIncomingMessageSize(maxSize);

    connect(socket, &QWebSocket::connected, this, [this] {
        timeout.stop();
        emit connectionChanged(true, "Robot connecté");
    });
    connect(socket, &QWebSocket::disconnected, this, [this] {
        reconnect("Connexion fermée par le robot");
    });
    connect(socket, &QWebSocket::errorOccurred, this, [this](QAbstractSocket::SocketError) {
        reconnect("Erreur WebSocket · " + socket->errorString());
    });
    // même décodage JSON pour les messages texte et binaires
    connect(socket, &QWebSocket::textMessageReceived, this, [this](const QString &text) {
        receiveMessage(text.toUtf8());
    });
    connect(socket, &QWebSocket::binaryMessageReceived, this, &RobotLink::receiveMessage);
    // arrêt du minuteur après l’envoi des données en attente
    connect(socket, &QWebSocket::bytesWritten, this, [this](qint64) {
        if (pendingMessages && socket->bytesToWrite() == 0) {
            pendingMessages = 0;
            timeout.stop();
        }
    });

    timeout.start();
    socket->open(address);
}

void RobotLink::close()
{
    retry.stop();
    timeout.stop();
    pendingMessages = 0;
    if (socket) {
        // déconnexion des signaux avant fermeture du WebSocket
        socket->disconnect(this);
        socket->abort();
        socket->deleteLater();
        socket = nullptr;
    }
}

// nouvelle tentative de connexion après 3 secondes
void RobotLink::reconnect(const QString &reason)
{
    close();
    retry.start();
    emit connectionChanged(false, reason + " · Nouvelle tentative dans 3 s");
}

// lecture du JSON reçu et transmission à la fenêtre principale
void RobotLink::receiveMessage(const QByteArray &message)
{
    const auto document = QJsonDocument::fromJson(message);
    if (document.isObject())
        emit received(document.object(), message.size());
}

// envoi d’une commande au robot au format JSON
bool RobotLink::send(const QJsonObject &message)
{
    // limite de 32 messages en attente
    if (!socket || socket->state() != QAbstractSocket::ConnectedState || pendingMessages >= 32)
        return false;

    // conversion du JSON en texte UTF-8 compact
    const auto json = QJsonDocument(message).toJson(QJsonDocument::Compact);
    const auto written = socket->sendTextMessage(QString::fromUtf8(json));
    if (!socket)
        return false;
    if (written != json.size()) {
        reconnect("Échec de l’envoi WebSocket");
        return false;
    }
    // surveillance des données encore en attente d’envoi
    if (socket->bytesToWrite() > 0) {
        ++pendingMessages;
        if (!timeout.isActive())
            timeout.start();
    }
    return true;
}
