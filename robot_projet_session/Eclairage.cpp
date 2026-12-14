#include "Eclairage.h"
#include <MeRGBLed.h>

static MeRGBLed led(0, LEDNUM);

Eclairage::Eclairage() {
}

void Eclairage::initialiser() {

    led.setpin(LED_PIN);

    eteindre();
}

void Eclairage::appliquerCouleur(
    int index,
    CouleurRGB couleur
) {

    if (index < 1 || index > LEDNUM) {
        return;
    }

    led.setColor(
        index,
        couleur.r,
        couleur.g,
        couleur.b
    );
}

void Eclairage::eteindre() {

    afficherCouleur(COULEUR_ETEINTE);
}

void Eclairage::afficherCouleur(
    CouleurRGB couleur
) {

    led.setColor(
        couleur.r,
        couleur.g,
        couleur.b
    );

    led.show();
}

void Eclairage::afficherCouleur(
    int r,
    int g,
    int b
) {

    CouleurRGB couleur = {
        (uint8_t)constrain(r, 0, 255),
        (uint8_t)constrain(g, 0, 255),
        (uint8_t)constrain(b, 0, 255)
    };

    afficherCouleur(couleur);
}

void Eclairage::afficherLed(
    int index,
    CouleurRGB couleur
) {

    appliquerCouleur(index, couleur);

    led.show();
}

void Eclairage::afficherLed(
    int index,
    int r,
    int g,
    int b
) {

    CouleurRGB couleur = {
        (uint8_t)constrain(r, 0, 255),
        (uint8_t)constrain(g, 0, 255),
        (uint8_t)constrain(b, 0, 255)
    };

    afficherLed(index, couleur);
}

void Eclairage::afficherAvant(
    CouleurRGB couleur
) {

    for (int i = 0; i < 6; i++) {

        appliquerCouleur(
            LED_AVANT[i],
            couleur
        );
    }

    led.show();
}

void Eclairage::afficherArriere(
    CouleurRGB couleur
) {

    for (int i = 0; i < 6; i++) {

        appliquerCouleur(
            LED_ARRIERE[i],
            couleur
        );
    }

    led.show();
}

void Eclairage::afficherGauche(
    CouleurRGB couleur
) {

    for (int i = 7; i <= 12; i++) {

        appliquerCouleur(i, couleur);
    }

    led.show();
}

void Eclairage::afficherDroite(
    CouleurRGB couleur
) {

    for (int i = 1; i <= 6; i++) {

        appliquerCouleur(i, couleur);
    }

    led.show();
}

CouleurRGB Eclairage::calculerCouleurArcEnCiel(
    int position
) {

    position = position % 256;

    CouleurRGB couleur;

    if (position < 85) {

        couleur.r = 255 - position * 3;
        couleur.g = position * 3;
        couleur.b = 0;
    }
    else if (position < 170) {

        position -= 85;

        couleur.r = 0;
        couleur.g = 255 - position * 3;
        couleur.b = position * 3;
    }
    else {

        position -= 170;

        couleur.r = position * 3;
        couleur.g = 0;
        couleur.b = 255 - position * 3;
    }

    return couleur;
}

void Eclairage::afficherArcEnCiel() {

    unsigned long maintenant = millis();

    if (maintenant - dernierArcEnCiel < 50UL) {
        return;
    }

    dernierArcEnCiel = maintenant;

    for (int i = 1; i <= LEDNUM; i++) {

        int position = (
            i * 21 + decalageArcEnCiel
        ) % 256;

        appliquerCouleur(
            i,
            calculerCouleurArcEnCiel(position)
        );
    }

    led.show();

    decalageArcEnCiel =
        (decalageArcEnCiel + 5) % 256;
}

void Eclairage::reinitialiserArcEnCiel() {

    dernierArcEnCiel = millis() - 50UL;

    decalageArcEnCiel = 0;
}

void Eclairage::afficherClignotement(
    CouleurRGB couleur,
    unsigned long intervalle
) {

    unsigned long maintenant = millis();

    if (maintenant - dernierClignotement
        < intervalle) {

        return;
    }

    dernierClignotement = maintenant;

    clignotementActif = !clignotementActif;

    if (clignotementActif) {

        afficherCouleur(couleur);
    }
    else {

        eteindre();
    }
}

void Eclairage::reinitialiserClignotement() {

    dernierClignotement = millis();

    clignotementActif = false;

    eteindre();
}

void Eclairage::afficherCompteRebours(
    unsigned long tempsEcoule
) {

    if (tempsEcoule < DUREE_ARC_EN_CIEL) {

        afficherArcEnCiel();
    }
    else if (
        tempsEcoule <
        DUREE_ARC_EN_CIEL + DUREE_ROUGE
    ) {

        afficherCouleur(COULEUR_ROUGE);
    }
    else if (
        tempsEcoule <
        DUREE_ARC_EN_CIEL +
        DUREE_ROUGE +
        DUREE_JAUNE
    ) {

        afficherCouleur(COULEUR_JAUNE);
    }
    else if (
        tempsEcoule <
        DUREE_ARC_EN_CIEL +
        DUREE_ROUGE +
        DUREE_JAUNE +
        DUREE_VERT
    ) {

        afficherCouleur(COULEUR_VERT);
    }
    else {

        eteindre();
    }
}

void Eclairage::afficherProgression(
    int progression
) {

    progression = constrain(progression, 0, 6);

    for (int i = 0; i < 6; i++) {

        int index;

        if (PROGRESSION_AVANT) {

            index = LED_AVANT[i];
        }
        else {

            index = LED_ARRIERE[i];
        }

        if (i < progression) {

            appliquerCouleur(
                index,
                COULEUR_VIOLET
            );
        }
        else {

            appliquerCouleur(
                index,
                COULEUR_ETEINTE
            );
        }
    }

    led.show();
}

void Eclairage::afficherColis(
    EtatColis etatColis
) {

    CouleurRGB couleur = COULEUR_ETEINTE;

    switch (etatColis) {

        case COLIS_NON_RECUPERE:

            couleur = COULEUR_ETEINTE;
            break;

        case COLIS_RECUPERE:

            couleur = COULEUR_ORANGE;
            break;

        case COLIS_DEPOSE:

            couleur = COULEUR_VERT;
            break;
    }

    if (PROGRESSION_AVANT) {

        afficherArriere(couleur);
    }
    else {

        afficherAvant(couleur);
    }
}

void Eclairage::afficherDetectionColis() {

    led.setColor(0, 0, 0);

    appliquerCouleur(
        LED_DETECTION_COLIS_1,
        COULEUR_ROUGE
    );

    appliquerCouleur(
        LED_DETECTION_COLIS_2,
        COULEUR_ROUGE
    );

    led.show();
}

void Eclairage::afficherEtatMission(
    int progression,
    EtatColis etatColis
) {

    afficherProgression(progression);

    afficherColis(etatColis);
}