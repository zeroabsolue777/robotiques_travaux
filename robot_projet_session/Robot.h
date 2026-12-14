#ifndef ROBOT_H
#define ROBOT_H

#include "Configuration.h"
#include "Moteurs.h"
#include "Calibration.h"
#include "SuiviLigne.h"
#include "Eclairage.h"
#include "Communication.h"
#include "Telemetrie.h"

class Robot {

private:

    Moteurs moteurs;
    Calibration calibration;
    SuiviLigne suiviLigne;
    Eclairage eclairage;
    Communication communication;
    Telemetrie telemetrie;

    EtatRobot etat = ATTENTE;

    short vitesseCroisiere = VITESSE_NORMALE;

    unsigned long debutEtat = 0;

    // Chronometre
    unsigned long debutChrono = 0;
    unsigned long chronoMission = 0;

    bool chronoActif = false;

    // Ultrason
    float distanceObstacle = DISTANCE_INVALIDE;

    unsigned long derniereLectureUltrason = 0;

    // Suivi et recuperation de ligne
    bool perteLigne = false;
    bool repriseLigne = false;

    unsigned long debutPerteLigne = 0;
    unsigned long debutRepriseLigne = 0;

    int directionRecherche = 1;

    // Intersections
    bool intersectionEnCours = false;
    bool intersectionVerrouillee = false;

    unsigned long debutDetectionIntersection = 0;
    unsigned long derniereIntersection = 0;

    int nombreIntersections = 0;

    // Mission
    bool missionActive = false;

    int progression = 0;

    bool checkpointsValides[7] = {false};

    EtatColis etatColis = COLIS_NON_RECUPERE;

    int phaseDemarrage = -1;

    // Premier virage
    bool centragePremierVirage = false;

    unsigned long debutCentrage = 0;

    float angleVirage = -ANGLE_VIRAGE;

    // Approche du colis
    bool approcheCommencee = false;

    unsigned long debutApproche = 0;

    // Verification des embranchements
    enum PhaseVerification {

        CENTRAGE_INTERSECTION,
        ROTATION_DROITE,
        ANALYSE_DROITE,
        ROTATION_GAUCHE,
        ANALYSE_GAUCHE
    };

    PhaseVerification phaseVerification =
        CENTRAGE_INTERSECTION;

    unsigned long debutAnalyse = 0;
    unsigned long derniereMesureVerification = 0;

    int nombreMesures = 0;
    int mesuresLibres = 0;
    int mesuresBloquees = 0;

    bool droiteBloquee = false;
    bool gaucheBloquee = false;

    int coteVerification = 1;

    // Stationnement
    enum PhaseStationnement {

        ORIENTATION_PARKING,
        AVANCE_PARKING,
        DEPOT_COLIS
    };

    PhaseStationnement phaseStationnement =
        ORIENTATION_PARKING;

    unsigned long debutPhaseStationnement = 0;

    bool parkingDetecte = false;

    unsigned long debutConfirmationParking = 0;

    // Conduite manuelle
    DirectionManuelle directionManuelle =
        DIRECTION_ARRET;

    unsigned long derniereCommandeManuelle = 0;

    // Klaxon
    bool klaxonActif = false;

    unsigned long debutKlaxon = 0;

    void changerEtat(EtatRobot nouvelEtat);

    const char* obtenirNomEtat(EtatRobot etat);

    void reinitialiserMission();

    void signalerErreur(const char* message);

    void envoyerMessage(const char* message);

    void executerAttente();
    void executerCalibration();
    void executerDemarrage();
    void executerRechercheLigne();
    void executerSuiviLigne();
    void executerVirage();
    void executerApprocheColis();
    void executerDemiTour();
    void executerAttentif();
    void executerVerification();
    void executerStationnement();
    void executerManuel();
    void executerTermine();

    void suivreLigne(short vitesse, bool vigilance);

    void rechercherLignePerdue();

    void commencerRepriseLigne();

    bool detecterIntersection();

    void validerIntersection();

    void commencerAnalyse();

    void analyserEmbranchement();

    void terminerVerification(bool cheminLibre);

    bool detecterStationnement();

    float mesurerObstacle();

    bool distanceValide(float distance);

    void actualiserUltrason();

    void commanderManuel(DirectionManuelle direction);

    void actualiserKlaxon();

    void arreterKlaxon();

    void afficherProgression();

    void afficherColis();

    void afficherEtatMission();

    void demarrerChrono();

    void arreterChrono();

    void actualiserChrono();

    void actualiserTelemetrie();

    void validerCheckpoint(int checkpoint);

public:

    Robot();

    void initialiser();

    void actualiser();

    void commencerCalibration();

    void commencerMission();

    void commencerSuiviLigne();

    void pauseSuivi();

    void reprendreSuivi(bool rechercher);

    void commencerManuel();

    void avancerManuel();

    void gaucheManuel();

    void reculerManuel();

    void droiteManuel();

    void arreterManuel();

    void klaxonner();

    void modifierVitesse(int vitesse);

    void allumerLeds(int r, int g, int b);

    void allumerLed(int index, int r, int g, int b);

    void arreter();

    EtatRobot obtenirEtat();

    float obtenirDistanceObstacle();

    unsigned long obtenirChrono();

    int obtenirProgression();

    EtatColis obtenirEtatColis();

    bool estMissionActive();
};

#endif