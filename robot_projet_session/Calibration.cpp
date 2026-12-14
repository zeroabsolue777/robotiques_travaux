#include "Calibration.h"

Calibration::Calibration() {

    commencer();
}

void Calibration::initialiser() {

    connecte = ss.begin();

    commencer();

    Serial.println(
        connecte ? "LyneTracker connecte"
                 : "Erreur LyneTracker"
    );
}

void Calibration::commencer() {

    calibre = false;

    for (int i = 0; i < NB_IR; i++) {

        capteurs[i].valeurMin = 1023;
        capteurs[i].valeurMax = 0;
        capteurs[i].valeurLue = 0;
        capteurs[i].valeurNormalisee = 0;
        capteurs[i].seuil = 0;
    }
}

void Calibration::actualiser() {

    if (!connecte) {
        return;
    }

    for (int i = 0; i < NB_IR; i++) {

        capteurs[i].valeurLue = ss.analogRead(i);
    }

    if (calibre) {
        normaliserValeurs();
    }
}

void Calibration::calibrer() {

    if (!connecte) {
        return;
    }

    actualiser();

    for (int i = 0; i < NB_IR; i++) {

        Capteur &c = capteurs[i];

        c.valeurMin = min(c.valeurMin, c.valeurLue);
        c.valeurMax = max(c.valeurMax, c.valeurLue);
    }
}

bool Calibration::terminer() {

    calibre = false;

    if (!connecte) {
        return false;
    }

    bool valide = true;

    for (int i = 0; i < NB_IR; i++) {

        Capteur &c = capteurs[i];

        int amplitude = c.valeurMax - c.valeurMin;

        c.seuil = (c.valeurMin + c.valeurMax) / 2;

        if (amplitude < AMPLITUDE_MIN_CALIBRATION) {

            valide = false;
        }
    }

    afficherCalibration();

    if (!valide) {

        Serial.println("Calibration invalide");

        return false;
    }

    calibre = true;

    actualiser();

    Serial.println("Calibration terminee");

    return true;
}

void Calibration::normaliserValeurs() {

    if (!calibre) {
        return;
    }

    for (int i = 0; i < NB_IR; i++) {

        Capteur &c = capteurs[i];

        long amplitude = c.valeurMax - c.valeurMin;

        if (amplitude <= 0) {

            c.valeurNormalisee = 0;
        }
        else {

            // Noir = 1000, blanc = 0.
            long valeur =
                (long)(c.valeurMax - c.valeurLue)
                * 1000L / amplitude;

            c.valeurNormalisee = constrain(
                valeur,
                (long)IR_MIN,
                (long)IR_MAX
            );
        }
    }
}

bool Calibration::estConnecte() {

    return connecte;
}

bool Calibration::estCalibre() {

    return calibre;
}

int Calibration::obtenirValeur(int i) {

    if (i < 0 || i >= NB_IR) {
        return 0;
    }

    return capteurs[i].valeurLue;
}

int Calibration::obtenirValeurMin(int i) {

    if (i < 0 || i >= NB_IR) {
        return 0;
    }

    return capteurs[i].valeurMin;
}

int Calibration::obtenirValeurMax(int i) {

    if (i < 0 || i >= NB_IR) {
        return 0;
    }

    return capteurs[i].valeurMax;
}

int Calibration::obtenirValeurNormalisee(int i) {

    if (i < 0 || i >= NB_IR || !calibre) {
        return 0;
    }

    return capteurs[i].valeurNormalisee;
}

int Calibration::obtenirSeuil(int i) {

    if (i < 0 || i >= NB_IR) {
        return 0;
    }

    return capteurs[i].seuil;
}

bool Calibration::estSurLigne(int i) {

    return calibre &&
           obtenirValeurNormalisee(i) >= SEUIL_NOIR;
}

bool Calibration::ligneDetectee() {

    if (!calibre) {
        return false;
    }

    for (int i = 0; i < NB_IR; i++) {

        if (estSurLigne(i)) {
            return true;
        }
    }

    return false;
}

bool Calibration::tousSurLigne() {

    if (!calibre) {
        return false;
    }

    for (int i = 0; i < NB_IR; i++) {

        if (!estSurLigne(i)) {
            return false;
        }
    }

    return true;
}

bool Calibration::intersectionDetectee() {

    return calibre && tousSurLigne();
}

void Calibration::afficherCalibration() {

    Serial.println("RESULTATS DE CALIBRATION");

    for (int i = 0; i < NB_IR; i++) {

        Capteur &c = capteurs[i];

        Serial.print("IR");
        Serial.print(i);

        Serial.print(" | MIN : ");
        Serial.print(c.valeurMin);

        Serial.print(" | MAX : ");
        Serial.print(c.valeurMax);

        Serial.print(" | SEUIL : ");
        Serial.print(c.seuil);

        Serial.print(" | AMPLITUDE : ");
        Serial.println(c.valeurMax - c.valeurMin);
    }
}