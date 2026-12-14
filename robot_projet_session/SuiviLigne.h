#ifndef SUIVI_LIGNE_H
#define SUIVI_LIGNE_H

#include "Configuration.h"
#include "Calibration.h"

class SuiviLigne {

private:

    Calibration* calibration = nullptr;

    float kp = KP_LIGNE;
    float ki = KI_LIGNE;
    float kd = KD_LIGNE;

    float integrale = 0.0f;
    float erreurPrecedente = 0.0f;

    float positionLigne = 0.0f;
    float positionFiltree = 0.0f;
    float deriveeFiltree = 0.0f;
    float correction = 0.0f;

    unsigned long dernierPID = 0;

    bool premiereLecture = true;
    bool ligneDetectee = false;

    int dernierCote = 1;

    bool calculerPosition();
    void calculerPID(float dt);

public:

    SuiviLigne();

    void initialiser(Calibration* capteur);

    void commencer();
    void actualiser();

    void reinitialiserPID();

    void modifierPID(float p, float i, float d);

    float getPosition();
    float getCorrection();

    float getKp();
    float getKi();
    float getKd();

    int getDernierCote();

    bool estLigneDetectee();
};

#endif