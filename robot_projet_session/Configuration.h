#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ==================================================
// 1. CONFIGURATION MATERIELLE
// ==================================================

// Nombre de capteurs infrarouges
#define NB_IR 5

// Configuration des encodeurs
#define PULSE 9
#define RATIO 39.267

// Circonference des roues en millimetres
#define CIRC_WHEEL 202.6

// Anneau de LED
#define LEDNUM 12
#define LED_PIN 44

// Klaxon
#define BUZZER_PIN 45

// Capteur ultrason
#define ULTRASON_PORT PORT_6

// Adresse I2C du gyroscope
#define GYRO_ADDRESS 0x69

// Communication serie
#define BAUD_RATE 115200


// ==================================================
// 2. CONFIGURATION DU DA
// ==================================================

const unsigned long DA = 2411160;

// Avant-dernier chiffre du DA
const int CHIFFRE_DA = (DA / 10) % 10;

// Chiffre pair : priorite a droite
const bool PRIORITE_DROITE = (CHIFFRE_DA % 2 == 0);

// Chiffre pair : progression devant
const bool PROGRESSION_AVANT = (CHIFFRE_DA % 2 == 0);


// ==================================================
// 3. MACHINE D'ETATS
// ==================================================

enum EtatRobot {

    ATTENTE          = 0,
    CALIBRATION      = 1,
    DEMARRAGE        = 2,
    RECHERCHE_LIGNE  = 3,
    SUIVI_LIGNE      = 4,
    VIRAGE           = 5,
    APPROCHE_COLIS   = 6,
    DEMI_TOUR        = 7,
    ATTENTIF         = 8,
    VERIFICATION     = 9,
    STATIONNEMENT    = 10,
    MANUEL           = 11,
    TERMINE          = 12
};


// ==================================================
// 4. CHECKPOINTS
// ==================================================

enum Checkpoint {

    AUCUN_CHECKPOINT = 0,

    CHECKPOINT_A = 1,
    CHECKPOINT_B = 2,
    CHECKPOINT_C = 3,
    CHECKPOINT_D = 4,
    CHECKPOINT_E = 5,
    CHECKPOINT_F = 6
};


// ==================================================
// 5. VITESSES DES MOTEURS
// ==================================================

// Vitesse de croisiere initiale
const short VITESSE_NORMALE = 100;

// Limites autorisees par la commande p,x
const short VITESSE_MIN = 50;
const short VITESSE_MAX = 255;

// Vitesses des differentes actions
const short VITESSE_PIVOT = 80;
const short VITESSE_RECUL = 100;
const short VITESSE_RECHERCHE = 80;
const short VITESSE_CALIBRATION = 100;
const short VITESSE_STATIONNEMENT = 50;
const short VITESSE_APPROCHE = 50;

// Limites utilisees pour le suivi de ligne
const short VITESSE_MIN_SUIVI = 50;
const short VITESSE_MAX_SUIVI = 150;

// Reduction de vitesse en mode attentif
const float FACTEUR_VIGILANCE = 0.7f;


// ==================================================
// 6. DISTANCES EN CENTIMETRES
// ==================================================

// Detection du colis : checkpoint A
const float DISTANCE_DETECTION_COLIS = 50.0f;

// Recuperation du colis : checkpoint B
const float DISTANCE_APPROCHE_COLIS = 20.0f;

// Detection de l'objet de signalisation
const float DISTANCE_VIGILANCE = 30.0f;

// Detection d'une direction bloquee
const float DISTANCE_BLOCAGE = 30.0f;

// Distance finale : checkpoint F
const float DISTANCE_FINALE = 10.0f;

// Protection pendant le stationnement
const float DISTANCE_SECURITE = 10.0f;

// Distance maximale exploitee par l'ultrason
const float DISTANCE_MAX_ULTRASON = 100.0f;

// Valeur indiquant une mesure invalide
const float DISTANCE_INVALIDE = 999.0f;


// ==================================================
// 7. ANGLES DE ROTATION
// ==================================================

const float ANGLE_VIRAGE = 90.0f;
const float ANGLE_DEMI_TOUR = 180.0f;
const float ANGLE_CALIBRATION = 360.0f;

// Tolerance du gyroscope en degres
const float TOLERANCE_ANGLE = 3.0f;


// ==================================================
// 8. PID DU SUIVI DE LIGNE
// ==================================================

// Coefficients PID
const float KP_LIGNE = 0.025f;
const float KI_LIGNE = 0.0f;
const float KD_LIGNE = 0.002f;

// Limitation de la correction
const float CORRECTION_MAX = 45.0f;

// Limitation de l'integrale
const float INTEGRALE_MAX = 1000.0f;

// Filtres pour rendre les mouvements plus fluides
const float FILTRE_POSITION = 0.65f;
const float FILTRE_DERIVEE = 0.30f;
const float FILTRE_CORRECTION = 0.30f;

// Intervalle entre deux calculs PID
const unsigned long INTERVALLE_PID = 20UL;


// ==================================================
// 9. PID POUR AVANCER EN LIGNE DROITE
// ==================================================

const float KP_DIRECTION = 6.5f;
const float KI_DIRECTION = 0.0f;
const float KD_DIRECTION = 1.1f;


// ==================================================
// 10. CAPTEURS INFRAROUGES
// ==================================================

// Valeurs normalisees
const int IR_MIN = 0;
const int IR_MAX = 1000;

// Seuil de detection du noir
const int SEUIL_NOIR = 500;

// Seuil de detection de la ligne
const int SEUIL_LIGNE = 250;

// Elimination des petites variations
const int SEUIL_BRUIT_IR = 150;

// Amplitude minimale pour une calibration valide
const int AMPLITUDE_MIN_CALIBRATION = 50;

// Position de chaque capteur
const int POIDS_IR[NB_IR] = {

    -2000,
    -1000,
        0,
     1000,
     2000
};


// ==================================================
// 11. SEQUENCE DE DEMARRAGE
// ==================================================

// Duree totale : 6 secondes
const unsigned long DUREE_DEMARRAGE = 6000UL;

// Animation arc-en-ciel : 3 secondes
const unsigned long DUREE_ARC_EN_CIEL = 3000UL;

// Duree de chaque couleur
const unsigned long DUREE_ROUGE = 1000UL;
const unsigned long DUREE_JAUNE = 1000UL;
const unsigned long DUREE_VERT = 1000UL;


// ==================================================
// 12. TEMPORISATIONS DES CAPTEURS
// ==================================================

// Lecture du capteur ultrason
const unsigned long INTERVALLE_ULTRASON = 250UL;

// Lecture pendant la calibration
const unsigned long INTERVALLE_CALIBRATION = 20UL;

// Transmission de la telemetrie
const unsigned long INTERVALLE_TELEMETRIE = 1000UL;


// ==================================================
// 13. PERTE ET RECUPERATION DE LA LIGNE
// ==================================================

// Eviter un arret pour une perte tres courte
const unsigned long DUREE_PERTE_LIGNE = 150UL;

// Duree maximale de recuperation de la ligne
const unsigned long TIMEOUT_REPRISE_LIGNE = 5000UL;

// Duree maximale de recherche initiale
const unsigned long TIMEOUT_RECHERCHE_LIGNE = 10000UL;


// ==================================================
// 14. GESTION DES INTERSECTIONS
// ==================================================

// Confirmation de la detection d'une intersection
const unsigned long DUREE_DETECTION_INTERSECTION = 40UL;

// Attente apres une rotation
const unsigned long DUREE_STABILISATION = 1000UL;

// Eviter de detecter deux fois la meme intersection
const unsigned long DUREE_SORTIE_INTERSECTION = 500UL;

// Centrage du robot avant un pivot
const unsigned long DUREE_CENTRAGE = 200UL;

// Nombre de mesures pour confirmer une voie libre
const int NB_MESURES_VERIFICATION = 5;


// ==================================================
// 15. GESTION DU COLIS
// ==================================================

// LED rouges lors de la detection du colis
const unsigned long DUREE_SIGNAL_COLIS = 3000UL;

// Duree maximale de l'approche du colis
const unsigned long TIMEOUT_APPROCHE_COLIS = 15000UL;


// ==================================================
// 16. STATIONNEMENT
// ==================================================

// Duree maximale autorisee
const unsigned long TIMEOUT_STATIONNEMENT = 10000UL;

// Confirmation du stationnement
const unsigned long DUREE_CONFIRMATION_PARKING = 150UL;

// Avancement pendant le stationnement
const unsigned long DUREE_AVANCE_PARKING = 1000UL;

// Attente avant de confirmer le depot
const unsigned long DUREE_DEPOT_COLIS = 1000UL;


// ==================================================
// 17. SECURITES
// ==================================================

// Duree maximale d'une rotation
const unsigned long TIMEOUT_ROTATION = 10000UL;

// Duree maximale de calibration
const unsigned long TIMEOUT_CALIBRATION = 10000UL;

// Arret si aucune commande manuelle n'est recue
const unsigned long TIMEOUT_COMMANDE_MANUELLE = 500UL;

// Protection apres la reprise du suivi de ligne
const unsigned long DUREE_PROTECTION_REPRISE = 500UL;


// ==================================================
// 18. CONFIGURATION DES LED
// ==================================================

const int LED_AVANT[6] = {

    10, 11, 12, 1, 2, 3
};

const int LED_ARRIERE[6] = {

    4, 5, 6, 7, 8, 9
};

// LED utilisees pour signaler la detection du colis
const int LED_DETECTION_COLIS_1 = 2;
const int LED_DETECTION_COLIS_2 = 9;


// ==================================================
// 19. COULEURS RGB
// ==================================================

struct CouleurRGB {

    uint8_t r;
    uint8_t g;
    uint8_t b;
};

const CouleurRGB COULEUR_ETEINTE = {0, 0, 0};

const CouleurRGB COULEUR_ROUGE = {255, 0, 0};

const CouleurRGB COULEUR_VERT = {0, 255, 0};

const CouleurRGB COULEUR_BLEU = {0, 0, 255};

const CouleurRGB COULEUR_JAUNE = {255, 255, 0};

const CouleurRGB COULEUR_ORANGE = {255, 100, 0};

const CouleurRGB COULEUR_VIOLET = {50, 0, 50};

const CouleurRGB COULEUR_BLANC = {255, 255, 255};


// ==================================================
// 20. ETAT DU COLIS
// ==================================================

enum EtatColis {

    COLIS_NON_RECUPERE = 0,
    COLIS_RECUPERE = 1,
    COLIS_DEPOSE = 2
};


// ==================================================
// 21. COMMANDES DE DEPLACEMENT
// ==================================================

enum DirectionManuelle {

    DIRECTION_ARRET = 0,
    DIRECTION_AVANT = 1,
    DIRECTION_GAUCHE = 2,
    DIRECTION_ARRIERE = 3,
    DIRECTION_DROITE = 4
};


// ==================================================
// 22. COMMUNICATION
// ==================================================

// Taille maximale d'une commande recue
const int TAILLE_MAX_COMMANDE = 64;

// Configuration du klaxon
const int FREQUENCE_KLAXON = 1000;
const unsigned long DUREE_KLAXON = 200UL;


#endif