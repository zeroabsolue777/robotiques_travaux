#ifndef ECLAIRAGE_H
#define ECLAIRAGE_H

#include "Configuration.h"

class Eclairage {

private:

    unsigned long dernierArcEnCiel = 0;
    unsigned long dernierClignotement = 0;

    int decalageArcEnCiel = 0;

    bool clignotementActif = false;

    CouleurRGB calculerCouleurArcEnCiel(int position);

    void appliquerCouleur(int index, CouleurRGB couleur);

public:

    Eclairage();

    void initialiser();

    void eteindre();

    void afficherCouleur(CouleurRGB couleur);

    void afficherCouleur(int r, int g, int b);

    void afficherLed(int index, CouleurRGB couleur);

    void afficherLed(int index, int r, int g, int b);

    void afficherAvant(CouleurRGB couleur);

    void afficherArriere(CouleurRGB couleur);

    void afficherGauche(CouleurRGB couleur);

    void afficherDroite(CouleurRGB couleur);

    void afficherArcEnCiel();

    void reinitialiserArcEnCiel();

    void afficherClignotement(
        CouleurRGB couleur,
        unsigned long intervalle
    );

    void reinitialiserClignotement();

    void afficherCompteRebours(
        unsigned long tempsEcoule
    );

    void afficherProgression(int progression);

    void afficherColis(EtatColis etatColis);

    void afficherDetectionColis();

    void afficherEtatMission(
        int progression,
        EtatColis etatColis
    );
};

#endif