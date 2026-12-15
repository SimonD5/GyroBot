QT += widgets network websockets
CONFIG += c++17

SOURCES += \
    main.cpp \
    mainwindow.cpp \
    pages.cpp \
    lidar.cpp \
    visuals.cpp \
    robotlink.cpp

HEADERS += \
    mainwindow.h \
    lidar.h \
    visuals.h \
    robotlink.h

FORMS += mainwindow.ui
RESOURCES += icones.qrc

# icône du fichier .exe
win32:RC_ICONS = image_pinguin.ico

# Default rules for deployment.
qnx: target.path = /tmp/$${TARGET}/bin
else: unix:!android: target.path = /opt/$${TARGET}/bin
!isEmpty(target.path): INSTALLS += target
