#ifndef CALIBRATION_H
#define CALIBRATION_H

#include "Configuration.h"
#include <Adafruit_seesaw.h>

struct Capteur {

    int valeurMin;
    int valeurMax;
    int valeurLue;
    int valeurNormalisee;
    int seuil;
};

class Calibration {

private:

    Adafruit_seesaw ss;

    Capteur capteurs[NB_IR];

    bool connecte = false;
    bool calibre = false;

public:

    Calibration();

    void initialiser();

    void commencer();
    void calibrer();
    bool terminer();

    void actualiser();
    void normaliserValeurs();

    bool estConnecte();
    bool estCalibre();

    int obtenirValeur(int i);
    int obtenirValeurMin(int i);
    int obtenirValeurMax(int i);
    int obtenirValeurNormalisee(int i);
    int obtenirSeuil(int i);

    bool estSurLigne(int i);
    bool ligneDetectee();
    bool tousSurLigne();
    bool intersectionDetectee();

    void afficherCalibration();
};

#endif