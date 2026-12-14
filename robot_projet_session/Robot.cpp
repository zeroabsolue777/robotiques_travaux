#include "Robot.h"
#include <MeUltrasonicSensor.h>
#include <MeBuzzer.h>
#include <math.h>

static MeUltrasonicSensor ultraSensor(ULTRASON_PORT);
static MeBuzzer buzzer;

Robot::Robot() {
}

void Robot::initialiser() {

    communication.initialiser(this);

    moteurs.initialiser();
    calibration.initialiser();
    suiviLigne.initialiser(&calibration);
    eclairage.initialiser();
    telemetrie.initialiser();

    buzzer.setpin(BUZZER_PIN);

    pinMode(BUZZER_PIN, OUTPUT);

    buzzer.noTone();

    reinitialiserMission();

    changerEtat(ATTENTE);
}

void Robot::actualiser() {

    communication.actualiser();

    moteurs.actualiser();

    actualiserChrono();
    actualiserKlaxon();

    switch (etat) {

        case ATTENTE:
            executerAttente();
            break;

        case CALIBRATION:
            executerCalibration();
            break;

        case DEMARRAGE:
            executerDemarrage();
            break;

        case RECHERCHE_LIGNE:
            executerRechercheLigne();
            break;

        case SUIVI_LIGNE:
            executerSuiviLigne();
            break;

        case VIRAGE:
            executerVirage();
            break;

        case APPROCHE_COLIS:
            executerApprocheColis();
            break;

        case DEMI_TOUR:
            executerDemiTour();
            break;

        case ATTENTIF:
            executerAttentif();
            break;

        case VERIFICATION:
            executerVerification();
            break;

        case STATIONNEMENT:
            executerStationnement();
            break;

        case MANUEL:
            executerManuel();
            break;

        case TERMINE:
            executerTermine();
            break;
    }

    actualiserTelemetrie();
}

void Robot::changerEtat(EtatRobot nouvelEtat) {

    moteurs.arreter();

    etat = nouvelEtat;

    debutEtat = millis();

    perteLigne = false;
    debutPerteLigne = 0;

    intersectionEnCours = false;
    debutDetectionIntersection = 0;

    switch (etat) {

        case ATTENTE:

            eclairage.eteindre();

            break;

        case CALIBRATION:

            calibration.commencer();

            eclairage.afficherCouleur(COULEUR_BLEU);

            moteurs.commencerRotation(
                ANGLE_CALIBRATION,
                VITESSE_CALIBRATION
            );

            break;

        case DEMARRAGE:

            phaseDemarrage = -1;

            eclairage.reinitialiserArcEnCiel();

            break;

        case RECHERCHE_LIGNE:

            centragePremierVirage = false;

            moteurs.commencerLigneDroite();

            break;

        case SUIVI_LIGNE:

            suiviLigne.commencer();

            derniereLectureUltrason =
                millis() - INTERVALLE_ULTRASON;

            break;

        case VIRAGE:

            moteurs.commencerRotation(
                angleVirage,
                VITESSE_PIVOT
            );

            break;

        case APPROCHE_COLIS:

            approcheCommencee = false;

            eclairage.afficherDetectionColis();

            break;

        case DEMI_TOUR:

            moteurs.commencerRotation(
                ANGLE_DEMI_TOUR,
                VITESSE_PIVOT
            );

            break;

        case ATTENTIF:

            suiviLigne.reinitialiserPID();

            break;

        case VERIFICATION:

            phaseVerification = CENTRAGE_INTERSECTION;

            droiteBloquee = false;
            gaucheBloquee = false;

            coteVerification =
                PRIORITE_DROITE ? 1 : -1;

            moteurs.commencerLigneDroite();

            break;

        case STATIONNEMENT:

            parkingDetecte = false;

            debutConfirmationParking = 0;

            phaseStationnement = ORIENTATION_PARKING;

            debutPhaseStationnement = millis();

            moteurs.commencerRotation(
                -coteVerification * ANGLE_VIRAGE,
                VITESSE_PIVOT
            );

            break;

        case MANUEL:

            directionManuelle = DIRECTION_ARRET;

            derniereCommandeManuelle = millis();

            distanceObstacle = mesurerObstacle();

            derniereLectureUltrason = millis();

            break;

        case TERMINE:

            arreterChrono();

            eclairage.reinitialiserArcEnCiel();

            break;
    }

    Serial.print("Etat : ");
    Serial.println(obtenirNomEtat(etat));

    Serial1.print("Etat : ");
    Serial1.println(obtenirNomEtat(etat));

    telemetrie.envoyerEtat(
        chronoMission,
        etat
    );
}

const char* Robot::obtenirNomEtat(EtatRobot etat) {

    switch (etat) {

        case ATTENTE:
            return "ATTENTE";

        case CALIBRATION:
            return "CALIBRATION";

        case DEMARRAGE:
            return "DEMARRAGE";

        case RECHERCHE_LIGNE:
            return "RECHERCHE_LIGNE";

        case SUIVI_LIGNE:
            return "SUIVI_LIGNE";

        case VIRAGE:
            return "VIRAGE";

        case APPROCHE_COLIS:
            return "APPROCHE_COLIS";

        case DEMI_TOUR:
            return "DEMI_TOUR";

        case ATTENTIF:
            return "ATTENTIF";

        case VERIFICATION:
            return "VERIFICATION";

        case STATIONNEMENT:
            return "STATIONNEMENT";

        case MANUEL:
            return "MANUEL";

        case TERMINE:
            return "TERMINE";

        default:
            return "INCONNU";
    }
}

void Robot::reinitialiserMission() {

    moteurs.arreter();

    arreterChrono();

    chronoMission = 0;

    missionActive = false;

    progression = 0;

    nombreIntersections = 0;

    etatColis = COLIS_NON_RECUPERE;

    for (int i = 0; i < 7; i++) {

        checkpointsValides[i] = false;
    }

    perteLigne = false;
    repriseLigne = false;

    intersectionEnCours = false;
    intersectionVerrouillee = false;

    approcheCommencee = false;
    centragePremierVirage = false;

    parkingDetecte = false;

    droiteBloquee = false;
    gaucheBloquee = false;

    directionRecherche = 1;

    directionManuelle = DIRECTION_ARRET;

    distanceObstacle = DISTANCE_INVALIDE;

    angleVirage = -ANGLE_VIRAGE;

    phaseDemarrage = -1;

    eclairage.eteindre();
}

void Robot::envoyerMessage(const char* message) {

    Serial.println(message);

    Serial1.println(message);
}

void Robot::signalerErreur(const char* message) {

    moteurs.arreter();

    envoyerMessage(message);

    repriseLigne = false;

    changerEtat(MANUEL);
}

void Robot::executerAttente() {

    moteurs.arreter();
}

void Robot::commencerCalibration() {

    if (missionActive) {

        envoyerMessage("ERREUR : mission active");

        return;
    }

    if (!calibration.estConnecte()) {

        envoyerMessage("ERREUR : capteurs IR");

        return;
    }

    reinitialiserMission();

    changerEtat(CALIBRATION);
}

void Robot::executerCalibration() {

    static unsigned long derniereCalibration = 0;

    unsigned long maintenant = millis();

    if (maintenant - derniereCalibration
        >= INTERVALLE_CALIBRATION) {

        derniereCalibration = maintenant;

        calibration.calibrer();
    }

    if (maintenant - debutEtat >= TIMEOUT_CALIBRATION) {

        moteurs.annulerRotation();

        calibration.commencer();

        envoyerMessage("ERREUR : timeout calibration");

        changerEtat(ATTENTE);

        return;
    }

    if (moteurs.actualiserRotation()) {

        if (moteurs.estRotationReussie()) {

            if (calibration.terminer()) {

                envoyerMessage("Calibration reussie");
            }
            else {

                envoyerMessage("Calibration invalide");
            }
        }
        else {

            calibration.commencer();

            envoyerMessage("ERREUR : rotation calibration");
        }

        changerEtat(ATTENTE);
    }
}

void Robot::commencerMission() {

    if (!calibration.estCalibre()) {

        envoyerMessage("ERREUR : robot non calibre");

        return;
    }

    if (missionActive) {

        envoyerMessage("ERREUR : mission deja active");

        return;
    }

    reinitialiserMission();

    missionActive = true;

    changerEtat(DEMARRAGE);
}

void Robot::executerDemarrage() {

    unsigned long duree = millis() - debutEtat;

    if (duree < DUREE_ARC_EN_CIEL) {

        eclairage.afficherArcEnCiel();
    }
    else if (duree < DUREE_ARC_EN_CIEL + DUREE_ROUGE) {

        if (phaseDemarrage != 3) {

            phaseDemarrage = 3;

            eclairage.afficherCouleur(COULEUR_ROUGE);

            envoyerMessage("3");
        }
    }
    else if (
        duree <
        DUREE_ARC_EN_CIEL +
        DUREE_ROUGE +
        DUREE_JAUNE
    ) {

        if (phaseDemarrage != 2) {

            phaseDemarrage = 2;

            eclairage.afficherCouleur(COULEUR_JAUNE);

            envoyerMessage("2");
        }
    }
    else if (duree < DUREE_DEMARRAGE) {

        if (phaseDemarrage != 1) {

            phaseDemarrage = 1;

            eclairage.afficherCouleur(COULEUR_VERT);

            envoyerMessage("1");
        }
    }
    else {

        eclairage.eteindre();

        envoyerMessage("GO!Boy");

        demarrerChrono();

        changerEtat(RECHERCHE_LIGNE);

        moteurs.avancerDroit(vitesseCroisiere);
    }
}

void Robot::executerRechercheLigne() {

    unsigned long maintenant = millis();

    if (maintenant - debutEtat
        >= TIMEOUT_RECHERCHE_LIGNE) {

        signalerErreur("ERREUR : ligne introuvable");

        return;
    }

    calibration.actualiser();

    actualiserUltrason();

    if (distanceValide(distanceObstacle) &&
        distanceObstacle <= DISTANCE_SECURITE) {

        signalerErreur("ERREUR : obstacle devant");

        return;
    }

    if (!centragePremierVirage) {

        moteurs.avancerDroit(vitesseCroisiere);

        if (calibration.ligneDetectee()) {

            centragePremierVirage = true;

            debutCentrage = maintenant;

            envoyerMessage("Premiere ligne detectee");
        }
    }
    else {

        moteurs.avancerDroit(VITESSE_APPROCHE);

        if (maintenant - debutCentrage
            >= DUREE_CENTRAGE) {

            angleVirage = -ANGLE_VIRAGE;

            changerEtat(VIRAGE);
        }
    }
}

void Robot::executerVirage() {

    if (!moteurs.actualiserRotation()) {

        return;
    }

    if (!moteurs.estRotationReussie()) {

        signalerErreur("ERREUR : virage");

        return;
    }

    envoyerMessage("Virage termine");

    commencerRepriseLigne();

    changerEtat(SUIVI_LIGNE);
}

void Robot::commencerSuiviLigne() {

    if (!calibration.estCalibre()) {

        envoyerMessage("ERREUR : robot non calibre");

        return;
    }

    if (missionActive) {

        envoyerMessage("ERREUR : mission active");

        return;
    }

    reinitialiserMission();

    demarrerChrono();

    changerEtat(SUIVI_LIGNE);
}

void Robot::executerSuiviLigne() {

    actualiserUltrason();

    if (missionActive &&
        etatColis == COLIS_NON_RECUPERE) {

        if (distanceValide(distanceObstacle) &&
            distanceObstacle <= DISTANCE_DETECTION_COLIS) {

            moteurs.arreter();

            validerCheckpoint(CHECKPOINT_A);

            envoyerMessage("Colis detecte");

            changerEtat(APPROCHE_COLIS);

            return;
        }
    }

    if (missionActive &&
        etatColis == COLIS_RECUPERE &&
        !repriseLigne) {

        if (distanceValide(distanceObstacle) &&
            distanceObstacle <= DISTANCE_VIGILANCE) {

            envoyerMessage("Objet de signalisation detecte");

            changerEtat(ATTENTIF);

            return;
        }
    }

    if (!missionActive &&
        !repriseLigne &&
        distanceValide(distanceObstacle) &&
        distanceObstacle <= DISTANCE_VIGILANCE) {

        changerEtat(ATTENTIF);

        return;
    }

    if (repriseLigne &&
        millis() - debutRepriseLigne
            < DUREE_PROTECTION_REPRISE &&
        distanceValide(distanceObstacle) &&
        distanceObstacle <= DISTANCE_SECURITE) {

        signalerErreur("ERREUR : obstacle apres rotation");

        return;
    }

    suivreLigne(vitesseCroisiere, false);
}

void Robot::suivreLigne(
    short vitesse,
    bool vigilance
) {

    unsigned long maintenant = millis();

    suiviLigne.actualiser();

    int vitesseBase = constrain(
        (int)vitesse,
        (int)VITESSE_MIN_SUIVI,
        (int)VITESSE_MAX_SUIVI
    );

    if (vigilance) {

        vitesseBase = (int)(
            vitesseBase * FACTEUR_VIGILANCE
        );

        vitesseBase = max(
            vitesseBase,
            (int)VITESSE_MIN_SUIVI
        );
    }

    if (suiviLigne.estLigneDetectee()) {

        if (perteLigne || repriseLigne) {

            perteLigne = false;
            repriseLigne = false;

            envoyerMessage("Ligne retrouvee");
        }

        directionRecherche =
            suiviLigne.getDernierCote();

        float correction =
            suiviLigne.getCorrection();

        int gauche = constrain(
            (int)(vitesseBase + correction),
            (int)VITESSE_MIN_SUIVI,
            (int)VITESSE_MAX_SUIVI
        );

        int droite = constrain(
            (int)(vitesseBase - correction),
            (int)VITESSE_MIN_SUIVI,
            (int)VITESSE_MAX_SUIVI
        );

        moteurs.commander(gauche, droite);

        return;
    }

    if (!perteLigne) {

        perteLigne = true;

        debutPerteLigne = maintenant;
    }

    if (maintenant - debutPerteLigne
        < DUREE_PERTE_LIGNE) {

        float correction =
            suiviLigne.getCorrection();

        int gauche = constrain(
            (int)(vitesseBase + correction),
            (int)VITESSE_MIN_SUIVI,
            (int)VITESSE_MAX_SUIVI
        );

        int droite = constrain(
            (int)(vitesseBase - correction),
            (int)VITESSE_MIN_SUIVI,
            (int)VITESSE_MAX_SUIVI
        );

        moteurs.commander(gauche, droite);

        return;
    }

    rechercherLignePerdue();
}

void Robot::commencerRepriseLigne() {

    repriseLigne = true;

    debutRepriseLigne = millis();

    perteLigne = false;

    directionRecherche = 1;

    intersectionVerrouillee = true;

    derniereIntersection = millis();

    distanceObstacle = DISTANCE_INVALIDE;

    suiviLigne.reinitialiserPID();
}

void Robot::rechercherLignePerdue() {

    unsigned long duree =
        millis() - debutPerteLigne;

    if (duree >= TIMEOUT_REPRISE_LIGNE) {

        signalerErreur("ERREUR : ligne perdue");

        return;
    }

    int direction = directionRecherche;

    if (duree < 400UL) {

        moteurs.avancer(VITESSE_APPROCHE);

        return;
    }
    else if (duree < 1200UL) {

        direction = directionRecherche;
    }
    else if (duree < 2400UL) {

        direction = -directionRecherche;
    }
    else if (duree < 3600UL) {

        direction = directionRecherche;
    }
    else {

        direction = -directionRecherche;
    }

    if (direction > 0) {

        moteurs.tournerDroite(VITESSE_RECHERCHE);
    }
    else {

        moteurs.tournerGauche(VITESSE_RECHERCHE);
    }
}

void Robot::executerApprocheColis() {

    unsigned long maintenant = millis();

    if (!approcheCommencee) {

        moteurs.arreter();

        if (maintenant - debutEtat
            < DUREE_SIGNAL_COLIS) {

            return;
        }

        approcheCommencee = true;

        debutApproche = maintenant;

        eclairage.eteindre();

        afficherEtatMission();

        moteurs.commencerLigneDroite();

        moteurs.debuterMesure();

        derniereLectureUltrason =
            maintenant - INTERVALLE_ULTRASON;
    }

    if (maintenant - debutApproche
        >= TIMEOUT_APPROCHE_COLIS) {

        signalerErreur("ERREUR : approche colis");

        return;
    }

    actualiserUltrason();

    if (!distanceValide(distanceObstacle)) {

        moteurs.arreter();

        return;
    }

    if (distanceObstacle <= DISTANCE_APPROCHE_COLIS) {

        moteurs.arreter();

        etatColis = COLIS_RECUPERE;

        validerCheckpoint(CHECKPOINT_B);

        afficherEtatMission();

        envoyerMessage("Colis recupere");

        changerEtat(DEMI_TOUR);

        return;
    }

    moteurs.avancerDroit(VITESSE_APPROCHE);
}

void Robot::executerDemiTour() {

    if (!moteurs.actualiserRotation()) {

        return;
    }

    if (!moteurs.estRotationReussie()) {

        signalerErreur("ERREUR : demi-tour");

        return;
    }

    envoyerMessage("Demi-tour termine");

    commencerRepriseLigne();

    changerEtat(SUIVI_LIGNE);
}

void Robot::executerAttentif() {

    actualiserUltrason();

    calibration.actualiser();

    if (detecterIntersection()) {

        moteurs.arreter();

        envoyerMessage("Intersection detectee");

        changerEtat(VERIFICATION);

        return;
    }

    if (!missionActive &&
        !calibration.ligneDetectee()) {

        moteurs.arreter();

        changerEtat(DEMI_TOUR);

        return;
    }

    if (distanceValide(distanceObstacle) &&
        distanceObstacle <= DISTANCE_SECURITE) {

        signalerErreur("ERREUR : obstacle avant intersection");

        return;
    }

    if (millis() - debutEtat
        >= TIMEOUT_RECHERCHE_LIGNE) {

        signalerErreur("ERREUR : intersection introuvable");

        return;
    }

    suivreLigne(vitesseCroisiere, true);
}

bool Robot::detecterIntersection() {

    unsigned long maintenant = millis();

    bool intersection =
        calibration.intersectionDetectee();

    if (intersectionVerrouillee) {

        if (!intersection &&
            maintenant - derniereIntersection
                >= DUREE_SORTIE_INTERSECTION) {

            intersectionVerrouillee = false;
        }

        return false;
    }

    if (!intersection) {

        intersectionEnCours = false;

        return false;
    }

    if (!intersectionEnCours) {

        intersectionEnCours = true;

        debutDetectionIntersection = maintenant;

        return false;
    }

    return maintenant - debutDetectionIntersection
        >= DUREE_DETECTION_INTERSECTION;
}

void Robot::executerVerification() {

    unsigned long maintenant = millis();

    switch (phaseVerification) {

        case CENTRAGE_INTERSECTION:

            if (maintenant - debutEtat < DUREE_CENTRAGE) {

                moteurs.avancerDroit(VITESSE_APPROCHE);

                return;
            }

            moteurs.arreter();

            moteurs.commencerRotation(
                coteVerification * ANGLE_VIRAGE,
                VITESSE_PIVOT
            );

            phaseVerification =
                coteVerification > 0
                ? ROTATION_DROITE
                : ROTATION_GAUCHE;

            break;

        case ROTATION_DROITE:
        case ROTATION_GAUCHE:

            if (!moteurs.actualiserRotation()) {

                return;
            }

            if (!moteurs.estRotationReussie()) {

                signalerErreur("ERREUR : rotation verification");

                return;
            }

            phaseVerification =
                coteVerification > 0
                ? ANALYSE_DROITE
                : ANALYSE_GAUCHE;

            commencerAnalyse();

            break;

        case ANALYSE_DROITE:
        case ANALYSE_GAUCHE:

            analyserEmbranchement();

            break;
    }
}

void Robot::commencerAnalyse() {

    moteurs.arreter();

    debutAnalyse = millis();

    derniereMesureVerification = 0;

    nombreMesures = 0;
    mesuresLibres = 0;
    mesuresBloquees = 0;

    distanceObstacle = DISTANCE_INVALIDE;

    if (coteVerification > 0) {

        envoyerMessage("Verification droite");
    }
    else {

        envoyerMessage("Verification gauche");
    }
}

void Robot::analyserEmbranchement() {

    unsigned long maintenant = millis();

    if (maintenant - debutAnalyse
        < DUREE_STABILISATION) {

        return;
    }

    if (maintenant - derniereMesureVerification
        < INTERVALLE_ULTRASON) {

        return;
    }

    derniereMesureVerification = maintenant;

    distanceObstacle = mesurerObstacle();

    nombreMesures++;

    if (distanceValide(distanceObstacle)) {

        if (distanceObstacle < DISTANCE_BLOCAGE) {

            mesuresBloquees++;
        }
        else {

            mesuresLibres++;
        }
    }

    if (nombreMesures < NB_MESURES_VERIFICATION) {

        return;
    }

    if (mesuresBloquees > 0) {

        terminerVerification(false);
    }
    else if (mesuresLibres >= 3) {

        terminerVerification(true);
    }
    else {

        signalerErreur("ERREUR : verification ultrason invalide");
    }
}

void Robot::terminerVerification(bool cheminLibre) {

    if (cheminLibre) {

        envoyerMessage("Chemin libre");

        validerIntersection();

        afficherEtatMission();

        commencerRepriseLigne();

        changerEtat(SUIVI_LIGNE);

        return;
    }

    if (coteVerification > 0) {

        droiteBloquee = true;

        envoyerMessage("Droite bloquee");
    }
    else {

        gaucheBloquee = true;

        envoyerMessage("Gauche bloquee");
    }

    if (droiteBloquee && gaucheBloquee) {

        envoyerMessage("T sans issue");

        if (missionActive &&
            etatColis == COLIS_RECUPERE) {

            changerEtat(STATIONNEMENT);
        }
        else {

            changerEtat(DEMI_TOUR);
        }

        return;
    }

    coteVerification = -coteVerification;

    moteurs.commencerRotation(
        coteVerification * ANGLE_DEMI_TOUR,
        VITESSE_PIVOT
    );

    phaseVerification =
        coteVerification > 0
        ? ROTATION_DROITE
        : ROTATION_GAUCHE;
}

void Robot::validerIntersection() {

    nombreIntersections++;

    if (missionActive &&
        etatColis == COLIS_RECUPERE) {

        int checkpoint =
            CHECKPOINT_C + nombreIntersections - 1;

        if (checkpoint <= CHECKPOINT_D) {

            validerCheckpoint(checkpoint);
        }
    }

    intersectionVerrouillee = true;

    derniereIntersection = millis();

    intersectionEnCours = false;
}

bool Robot::detecterStationnement() {

    calibration.actualiser();

    bool gauche =
        calibration.estSurLigne(0);

    bool droite =
        calibration.estSurLigne(NB_IR - 1);

    bool centre =
        calibration.estSurLigne(2);

    bool stationnement =
        gauche && droite && !centre;

    if (!stationnement) {

        parkingDetecte = false;

        debutConfirmationParking = 0;

        return false;
    }

    if (!parkingDetecte) {

        parkingDetecte = true;

        debutConfirmationParking = millis();

        return false;
    }

    return millis() - debutConfirmationParking
        >= DUREE_CONFIRMATION_PARKING;
}

void Robot::executerStationnement() {

    unsigned long maintenant = millis();

    if (maintenant - debutEtat
        >= TIMEOUT_STATIONNEMENT) {

        signalerErreur("ERREUR : stationnement");

        return;
    }

    switch (phaseStationnement) {

        case ORIENTATION_PARKING:

            if (!moteurs.actualiserRotation()) {

                return;
            }

            if (!moteurs.estRotationReussie()) {

                signalerErreur("ERREUR : orientation parking");

                return;
            }

            moteurs.commencerLigneDroite();

            moteurs.debuterMesure();

            phaseStationnement = AVANCE_PARKING;

            debutPhaseStationnement = maintenant;

            derniereLectureUltrason =
                maintenant - INTERVALLE_ULTRASON;

            break;

        case AVANCE_PARKING:

            actualiserUltrason();

            if (!distanceValide(distanceObstacle)) {

                moteurs.arreter();

                return;
            }

            if (distanceObstacle <= DISTANCE_SECURITE) {

                signalerErreur("ERREUR : obstacle parking");

                return;
            }

            if (detecterStationnement() &&
                maintenant - debutPhaseStationnement
                    >= DUREE_AVANCE_PARKING) {

                moteurs.arreter();

                phaseStationnement = DEPOT_COLIS;

                debutPhaseStationnement = maintenant;

                envoyerMessage("Robot stationne");

                return;
            }

            moteurs.avancerDroit(VITESSE_STATIONNEMENT);

            break;

        case DEPOT_COLIS:

            moteurs.arreter();

            if (maintenant - debutPhaseStationnement
                < DUREE_DEPOT_COLIS) {

                return;
            }

            etatColis = COLIS_DEPOSE;

            validerCheckpoint(CHECKPOINT_E);

            afficherEtatMission();

            envoyerMessage("Colis depose");

            changerEtat(MANUEL);

            break;
    }
}

float Robot::mesurerObstacle() {

    float distance =
        ultraSensor.distanceCm(DISTANCE_MAX_ULTRASON);

    if (!isfinite(distance) ||
        distance <= 0.0f ||
        distance > DISTANCE_MAX_ULTRASON) {

        return DISTANCE_INVALIDE;
    }

    return distance;
}

bool Robot::distanceValide(float distance) {

    return isfinite(distance) &&
           distance > 0.0f &&
           distance <= DISTANCE_MAX_ULTRASON &&
           distance != DISTANCE_INVALIDE;
}

void Robot::actualiserUltrason() {

    unsigned long maintenant = millis();

    if (maintenant - derniereLectureUltrason
        < INTERVALLE_ULTRASON) {

        return;
    }

    derniereLectureUltrason = maintenant;

    distanceObstacle = mesurerObstacle();
}

void Robot::commencerManuel() {

    if (etat == CALIBRATION) {

        envoyerMessage("ERREUR : calibration active");

        return;
    }

    repriseLigne = false;

    changerEtat(MANUEL);
}

void Robot::commanderManuel(
    DirectionManuelle direction
) {

    if (etat != MANUEL) {

        envoyerMessage("ERREUR : mode manuel requis");

        return;
    }

    derniereCommandeManuelle = millis();

    directionManuelle = direction;
}

void Robot::avancerManuel() {

    commanderManuel(DIRECTION_AVANT);
}

void Robot::gaucheManuel() {

    commanderManuel(DIRECTION_GAUCHE);
}

void Robot::reculerManuel() {

    commanderManuel(DIRECTION_ARRIERE);
}

void Robot::droiteManuel() {

    commanderManuel(DIRECTION_DROITE);
}

void Robot::arreterManuel() {

    directionManuelle = DIRECTION_ARRET;

    if (etat == MANUEL) {

        moteurs.arreter();
    }
}

void Robot::executerManuel() {

    actualiserUltrason();

    if (missionActive &&
        etatColis == COLIS_DEPOSE &&
        !checkpointsValides[CHECKPOINT_F] &&
        distanceValide(distanceObstacle) &&
        distanceObstacle <= DISTANCE_FINALE) {

        moteurs.arreter();

        directionManuelle = DIRECTION_ARRET;

        validerCheckpoint(CHECKPOINT_F);

        afficherEtatMission();

        envoyerMessage("Checkpoint final atteint");

        return;
    }

    if (millis() - derniereCommandeManuelle
        >= TIMEOUT_COMMANDE_MANUELLE) {

        directionManuelle = DIRECTION_ARRET;

        moteurs.arreter();

        return;
    }

    switch (directionManuelle) {

        case DIRECTION_AVANT:

            if (distanceValide(distanceObstacle) &&
                distanceObstacle <= DISTANCE_SECURITE) {

                moteurs.arreter();

                directionManuelle = DIRECTION_ARRET;

                return;
            }

            if (!distanceValide(distanceObstacle)) {

                moteurs.avancer(VITESSE_APPROCHE);
            }
            else {

                moteurs.avancer(vitesseCroisiere);
            }

            break;

        case DIRECTION_GAUCHE:

            moteurs.tournerGauche(vitesseCroisiere);

            break;

        case DIRECTION_ARRIERE:

            moteurs.reculer(vitesseCroisiere);

            break;

        case DIRECTION_DROITE:

            moteurs.tournerDroite(vitesseCroisiere);

            break;

        case DIRECTION_ARRET:

            moteurs.arreter();

            break;
    }
}

void Robot::pauseSuivi() {

    if (etat != SUIVI_LIGNE &&
        etat != ATTENTIF) {

        envoyerMessage("ERREUR : suivi non actif");

        return;
    }

    moteurs.arreter();

    changerEtat(MANUEL);

    envoyerMessage("Suivi suspendu");
}

void Robot::reprendreSuivi(bool rechercher) {

    if (etat != MANUEL) {

        envoyerMessage("ERREUR : mode manuel requis");

        return;
    }

    if (!calibration.estCalibre()) {

        envoyerMessage("ERREUR : robot non calibre");

        return;
    }

    if (etatColis == COLIS_DEPOSE) {

        envoyerMessage("ERREUR : phase autonome terminee");

        return;
    }

    calibration.actualiser();

    if (!rechercher &&
        !calibration.ligneDetectee()) {

        envoyerMessage("ERREUR : ligne non detectee");

        return;
    }

    commencerRepriseLigne();

    changerEtat(SUIVI_LIGNE);

    envoyerMessage("Reprise du suivi");
}

void Robot::klaxonner() {

    buzzer.tone(
        FREQUENCE_KLAXON,
        DUREE_KLAXON
    );

    klaxonActif = true;

    debutKlaxon = millis();
}

void Robot::actualiserKlaxon() {

    if (klaxonActif &&
        millis() - debutKlaxon >= DUREE_KLAXON) {

        arreterKlaxon();
    }
}

void Robot::arreterKlaxon() {

    buzzer.noTone();

    klaxonActif = false;
}

void Robot::modifierVitesse(int vitesse) {

    if (vitesse < VITESSE_MIN ||
        vitesse > VITESSE_MAX) {

        envoyerMessage("Vitesse invalide");

        return;
    }

    vitesseCroisiere = vitesse;

    Serial.print("Vitesse : ");
    Serial.println(vitesseCroisiere);

    Serial1.print("Vitesse : ");
    Serial1.println(vitesseCroisiere);
}

void Robot::allumerLeds(int r, int g, int b) {

    eclairage.afficherCouleur(r, g, b);
}

void Robot::allumerLed(
    int index,
    int r,
    int g,
    int b
) {

    eclairage.afficherLed(index, r, g, b);
}

void Robot::afficherProgression() {

    eclairage.afficherProgression(progression);
}

void Robot::afficherColis() {

    eclairage.afficherColis(etatColis);
}

void Robot::afficherEtatMission() {

    eclairage.afficherEtatMission(
        progression,
        etatColis
    );
}

void Robot::validerCheckpoint(int checkpoint) {

    if (checkpoint < CHECKPOINT_A ||
        checkpoint > CHECKPOINT_F) {

        return;
    }

    if (checkpointsValides[checkpoint]) {

        return;
    }

    checkpointsValides[checkpoint] = true;

    progression = max(progression, checkpoint);

    actualiserChrono();

    telemetrie.envoyerCheckpoint(
        chronoMission,
        checkpoint
    );

    afficherEtatMission();

    Serial.print("Checkpoint valide : ");
    Serial.println((char)('A' + checkpoint - 1));

    Serial1.print("Checkpoint valide : ");
    Serial1.println((char)('A' + checkpoint - 1));
}

void Robot::demarrerChrono() {

    debutChrono = millis();

    chronoMission = 0;

    chronoActif = true;
}

void Robot::arreterChrono() {

    actualiserChrono();

    chronoActif = false;
}

void Robot::actualiserChrono() {

    if (chronoActif) {

        chronoMission = millis() - debutChrono;
    }
}

void Robot::actualiserTelemetrie() {

    static unsigned long derniereActualisation = 0;

    unsigned long maintenant = millis();

    if (maintenant - derniereActualisation
        < INTERVALLE_TELEMETRIE) {

        return;
    }

    derniereActualisation = maintenant;

    calibration.actualiser();

    int capteurs[NB_IR];

    for (int i = 0; i < NB_IR; i++) {

        capteurs[i] =
            calibration.obtenirValeurNormalisee(i);
    }

    telemetrie.actualiser(
        chronoMission,
        moteurs.obtenirAngle(),
        moteurs.obtenirPwmGauche(),
        moteurs.obtenirPwmDroite(),
        capteurs
    );
}

void Robot::arreter() {

    moteurs.arreter();

    arreterKlaxon();

    arreterChrono();

    missionActive = false;

    repriseLigne = false;

    directionManuelle = DIRECTION_ARRET;

    changerEtat(TERMINE);

    Serial.print("Temps final : ");
    Serial.print(chronoMission);
    Serial.println(" ms");

    Serial1.print("Temps final : ");
    Serial1.print(chronoMission);
    Serial1.println(" ms");
}

void Robot::executerTermine() {

    moteurs.arreter();

    eclairage.afficherArcEnCiel();
}

EtatRobot Robot::obtenirEtat() {

    return etat;
}

float Robot::obtenirDistanceObstacle() {

    return distanceObstacle;
}

unsigned long Robot::obtenirChrono() {

    return chronoMission;
}

int Robot::obtenirProgression() {

    return progression;
}

EtatColis Robot::obtenirEtatColis() {

    return etatColis;
}

bool Robot::estMissionActive() {

    return missionActive;
}