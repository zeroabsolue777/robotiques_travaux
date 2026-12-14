#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include "Configuration.h"

class Robot;

class Communication {

private:

    Robot* robot = nullptr;

    String usb;
    String ble;

    bool overflowUSB = false;
    bool overflowBLE = false;

    void lire(
        Stream& port,
        String& buffer,
        bool& overflow
    );

    void traiter(String commande);

    bool traiterVitesse(const String& commande);

    bool traiterLed(const String& commande);

    bool couleurValide(int r, int g, int b);

    void repondre(const String& message);

public:

    Communication();

    void initialiser(Robot* robot);

    void actualiser();
};

#endif