#ifndef MOTEURS_H
#define MOTEURS_H

#include "Configuration.h"

class Moteurs {

private:

    float angleReference = 0.0f;
    float erreurPrecedente = 0.0f;

    float anglePrecedent = 0.0f;
    float angleCumule = 0.0f;
    float angleCible = 0.0f;

    short vitesseRotation = 0;

    bool rotationActive = false;
    bool rotationReussie = false;

    unsigned long debutRotation = 0;

    long positionDebutGauche = 0;
    long positionDebutDroite = 0;

    int pwmGauche = 0;
    int pwmDroite = 0;

    float normaliserAngle(float angle);

public:

    Moteurs();

    void initialiser();
    void actualiser();

    void commander(int gauche, int droite);
    void arreter();

    void avancer(short vitesse);
    void reculer(short vitesse);
    void tournerGauche(short vitesse);
    void tournerDroite(short vitesse);

    void commencerLigneDroite();
    void avancerDroit(short vitesse);

    // Rotation non bloquante
    void commencerRotation(float angle, short vitesse);
    bool actualiserRotation();
    void annulerRotation();

    bool estRotationActive();
    bool estRotationReussie();

    // Mesure de distance avec les encodeurs
    void debuterMesure();
    float distanceFaite();

    float obtenirAngle();
    float obtenirAngleCumule();

    int obtenirPwmGauche();
    int obtenirPwmDroite();
};

#endif