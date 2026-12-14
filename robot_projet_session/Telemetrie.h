#ifndef TELEMETRIE_H
#define TELEMETRIE_H

#include "Configuration.h"
#include <ArduinoJson.h>

class Telemetrie {

private:

    unsigned long dernierEnvoi = 0;

    void envoyer(JsonDocument& doc);

public:

    Telemetrie();

    void initialiser();

    void actualiser(
        unsigned long chrono,
        float gz,
        int pwmGauche,
        int pwmDroite,
        const int capteurs[NB_IR]
    );

    void envoyerEtat(
        unsigned long chrono,
        EtatRobot etat
    );

    void envoyerCheckpoint(
        unsigned long chrono,
        int checkpoint
    );
};

#endif