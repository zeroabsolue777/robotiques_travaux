#include "SuiviLigne.h"
#include <math.h>

SuiviLigne::SuiviLigne() {
}

void SuiviLigne::initialiser(Calibration* capteur) {

    calibration = capteur;

    commencer();
}

void SuiviLigne::commencer() {

    reinitialiserPID();

    positionLigne = 0.0f;
    positionFiltree = 0.0f;

    ligneDetectee = false;
    dernierCote = 1;
}

void SuiviLigne::reinitialiserPID() {

    integrale = 0.0f;
    erreurPrecedente = 0.0f;

    deriveeFiltree = 0.0f;
    correction = 0.0f;

    dernierPID = millis();

    premiereLecture = true;
}

void SuiviLigne::actualiser() {

    if (calibration == nullptr ||
        !calibration->estCalibre()) {

        correction = 0.0f;
        ligneDetectee = false;

        return;
    }

    unsigned long maintenant = millis();

    unsigned long ecartTemps =
        maintenant - dernierPID;

    if (ecartTemps < INTERVALLE_PID) {
        return;
    }

    dernierPID = maintenant;

    float dt = ecartTemps / 1000.0f;

    calibration->actualiser();

    ligneDetectee = calculerPosition();

    if (!ligneDetectee) {

        integrale = 0.0f;
        deriveeFiltree = 0.0f;
        premiereLecture = true;

        // Conserver la derniere correction pendant une perte courte.
        return;
    }

    calculerPID(dt);
}

bool SuiviLigne::calculerPosition() {

    long sommePonderee = 0;
    long sommeValeurs = 0;

    int valeurMax = 0;

    for (int i = 0; i < NB_IR; i++) {

        int valeur =
            calibration->obtenirValeurNormalisee(i);

        valeurMax = max(valeurMax, valeur);

        if (valeur < SEUIL_BRUIT_IR) {
            valeur = 0;
        }

        sommePonderee += (long)valeur * POIDS_IR[i];

        sommeValeurs += valeur;
    }

    if (valeurMax < SEUIL_LIGNE ||
        sommeValeurs == 0) {

        return false;
    }

    positionLigne =
        (float)sommePonderee / sommeValeurs;

    if (positionLigne < -100.0f) {

        dernierCote = -1;
    }
    else if (positionLigne > 100.0f) {

        dernierCote = 1;
    }

    return true;
}

void SuiviLigne::calculerPID(float dt) {

    if (dt <= 0.0f) {
        return;
    }

    if (premiereLecture) {

        positionFiltree = positionLigne;
        erreurPrecedente = positionFiltree;

        deriveeFiltree = 0.0f;
        integrale = 0.0f;

        correction = constrain(
            kp * positionFiltree,
            -CORRECTION_MAX,
            CORRECTION_MAX
        );

        premiereLecture = false;

        return;
    }

    // Filtrage de la position pour limiter les oscillations.
    positionFiltree =
        FILTRE_POSITION * positionLigne +
        (1.0f - FILTRE_POSITION) * positionFiltree;

    float erreur = positionFiltree;

    integrale += erreur * dt;

    integrale = constrain(
        integrale,
        -INTEGRALE_MAX,
        INTEGRALE_MAX
    );

    float derivee =
        (erreur - erreurPrecedente) / dt;

    deriveeFiltree =
        FILTRE_DERIVEE * derivee +
        (1.0f - FILTRE_DERIVEE) * deriveeFiltree;

    float nouvelleCorrection =
        kp * erreur +
        ki * integrale +
        kd * deriveeFiltree;

    nouvelleCorrection = constrain(
        nouvelleCorrection,
        -CORRECTION_MAX,
        CORRECTION_MAX
    );

    // Transition progressive entre les corrections.
    correction =
        FILTRE_CORRECTION * nouvelleCorrection +
        (1.0f - FILTRE_CORRECTION) * correction;

    erreurPrecedente = erreur;
}

void SuiviLigne::modifierPID(
    float p,
    float i,
    float d
) {

    if (!isfinite(p) ||
        !isfinite(i) ||
        !isfinite(d)) {

        return;
    }

    if (p < 0.0f || i < 0.0f || d < 0.0f) {
        return;
    }

    kp = p;
    ki = i;
    kd = d;

    reinitialiserPID();
}

float SuiviLigne::getPosition() {

    return positionFiltree;
}

float SuiviLigne::getCorrection() {

    return correction;
}

float SuiviLigne::getKp() {

    return kp;
}

float SuiviLigne::getKi() {

    return ki;
}

float SuiviLigne::getKd() {

    return kd;
}

int SuiviLigne::getDernierCote() {

    return dernierCote;
}

bool SuiviLigne::estLigneDetectee() {

    return ligneDetectee;
}