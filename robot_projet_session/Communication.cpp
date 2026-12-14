#include "Communication.h"
#include "Robot.h"
#include <stdio.h>

Communication::Communication() {
}

void Communication::initialiser(Robot* robot) {

    this->robot = robot;

    Serial.begin(BAUD_RATE);
    Serial1.begin(BAUD_RATE);

    usb.reserve(TAILLE_MAX_COMMANDE);
    ble.reserve(TAILLE_MAX_COMMANDE);

    usb = "";
    ble = "";

    overflowUSB = false;
    overflowBLE = false;
}

void Communication::actualiser() {

    if (robot == nullptr) {
        return;
    }

    lire(Serial, usb, overflowUSB);
    lire(Serial1, ble, overflowBLE);
}

void Communication::lire(
    Stream& port,
    String& buffer,
    bool& overflow
) {

    while (port.available()) {

        char caractere = (char)port.read();

        if (caractere == '\r') {
            continue;
        }

        if (caractere == '\n') {

            if (overflow) {

                repondre("Commande trop longue");
            }
            else if (buffer.length() > 0) {

                traiter(buffer);
            }

            buffer = "";
            overflow = false;
        }
        else if (!overflow) {

            if (buffer.length() < TAILLE_MAX_COMMANDE) {

                buffer += caractere;
            }
            else {

                overflow = true;
                buffer = "";
            }
        }
    }
}

void Communication::traiter(String commande) {

    commande.trim();

    if (commande.length() == 0 ||
        robot == nullptr) {

        return;
    }

    if (commande == "W") {

        robot->avancerManuel();
    }
    else if (commande == "A") {

        robot->gaucheManuel();
    }
    else if (commande == "S") {

        robot->reculerManuel();
    }
    else if (commande == "D") {

        robot->droiteManuel();
    }
    else if (commande == "T") {

        robot->arreterManuel();
    }
    else if (commande == "E") {

        robot->klaxonner();
    }
    else if (commande == "C") {

        robot->commencerCalibration();
    }
    else if (commande == "GO") {

        robot->commencerMission();
    }
    else if (commande == "STOP") {

        robot->arreter();
    }
    else if (commande == "MAN") {

        robot->commencerManuel();
    }
    else if (commande == "PAUSE") {

        robot->pauseSuivi();
    }
    else if (commande == "CONTINUER") {

        robot->reprendreSuivi(false);
    }
    else if (commande == "LIGNE") {

        robot->reprendreSuivi(true);
    }
    else if (commande.startsWith("p,")) {

        if (!traiterVitesse(commande)) {
            return;
        }
    }
    else if (commande.startsWith("l,")) {

        if (!traiterLed(commande)) {
            return;
        }
    }
    else {

        repondre("Commande inconnue");

        return;
    }

    repondre(String("Commande recue : ") + commande);
}

bool Communication::traiterVitesse(
    const String& commande
) {

    long vitesse;
    char extra;

    int resultat = sscanf(
        commande.c_str(),
        "p,%ld%c",
        &vitesse,
        &extra
    );

    if (resultat != 1 ||
        vitesse < VITESSE_MIN ||
        vitesse > VITESSE_MAX) {

        repondre("Vitesse invalide");

        return false;
    }

    robot->modifierVitesse((int)vitesse);

    return true;
}

bool Communication::traiterLed(
    const String& commande
) {

    long index;
    long r;
    long g;
    long b;

    char extra;

    // Commande d'une LED : l,index,r,g,b
    int resultat = sscanf(
        commande.c_str(),
        "l,%ld,%ld,%ld,%ld%c",
        &index,
        &r,
        &g,
        &b,
        &extra
    );

    if (resultat == 4) {

        if (index < 1 || index > LEDNUM ||
            r < 0 || r > 255 ||
            g < 0 || g > 255 ||
            b < 0 || b > 255) {

            repondre("LED invalide");

            return false;
        }

        robot->allumerLed(
            (int)index,
            (int)r,
            (int)g,
            (int)b
        );

        return true;
    }

    // Commande de toutes les LED : l,r,g,b
    resultat = sscanf(
        commande.c_str(),
        "l,%ld,%ld,%ld%c",
        &r,
        &g,
        &b,
        &extra
    );

    if (resultat == 3) {

        if (r < 0 || r > 255 ||
            g < 0 || g > 255 ||
            b < 0 || b > 255) {

            repondre("Couleur invalide");

            return false;
        }

        if (!couleurValide((int)r, (int)g, (int)b)) {

            repondre("Couleur invalide");

            return false;
        }

        robot->allumerLeds(
            (int)r,
            (int)g,
            (int)b
        );

        return true;
    }

    repondre("Commande LED invalide");

    return false;
}

bool Communication::couleurValide(
    int r,
    int g,
    int b
) {

    return r >= 0 && r <= 255 &&
           g >= 0 && g <= 255 &&
           b >= 0 && b <= 255;
}

void Communication::repondre(
    const String& message
) {

    Serial.println(message);
    Serial1.println(message);
}