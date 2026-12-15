#include "mainwindow.h"

#include <QApplication>
#include <QIcon>

int main(int argc, char *argv[])
{
    // initialisation de Qt
    QApplication a(argc, argv);
    // icône des fenêtres de l'IHM
    a.setWindowIcon(QIcon(":/image_pinguin.ico"));
    MainWindow w;
    // affichage de la fenêtre principale
    w.show();
    // boucle des événements (clics, réseau, minuteurs)
    return QCoreApplication::exec();
}
