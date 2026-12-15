#include <MeAuriga.h>
#include <Wire.h>
#include <Adafruit_seesaw.h>
#include <ArduinoJson.h>
#include <math.h>

#define BAUD_RATE 115200
#define PULSE 9
#define RATIO 39.267
#define NB_IR 5
#define LED_PIN 44
#define LEDNUM 12
#define BUZZER_PIN 45

const unsigned long DA = 2411160;

const bool DEBUG = true;
const bool DROITE_EN_PREMIER = true;
const bool PREMIER_VIRAGE_GAUCHE = true;
const bool AVANT_POUR_AVANCEMENT = true;

const unsigned long PERIODE_CAPTEURS_MS = 5;
const unsigned long PERIODE_PID_MS = 5;
const unsigned long PERIODE_ULTRASON_MS = 50;
const unsigned long PERIODE_TELEMETRIE_MS = 1000;

const int SUIVI_VITESSE_BASE = 90;
const float SUIVI_CORRECTION_MAX = 85.0f;
const int SUIVI_VITESSE_MAX = 125;
const int SUIVI_VITESSE_RECHERCHE = 60;

const float SUIVI_SEUIL_COTE = 650.0f;

const unsigned long SUIVI_CONFIRM_FIN_MS = 120;
const unsigned long SUIVI_PERTE_COTE_MS = 1500;
const unsigned long SUIVI_RECHERCHE_MS = 3000;

const float SEUIL_BRUIT_NOIR = 100.0f;
const float SEUIL_INTENSITE_LIGNE = 150.0f;
const float SEUIL_POIDS_LIGNE = 20.0f;

const float KP_LIGNE = 0.060f;
const float KI_LIGNE = 0.002f;
const float KD_LIGNE = 0.00040f;

const int VITESSE_ATTENTIF = 65;
const int VITESSE_MODE_ATTENTIF = 55;

const float DIST_SIGNAL_CM = 30.0f;
const float DIST_BLOQUE_CM = 30.0f;

const float SEUIL_T = 600.0f;

const unsigned long CENTRAGE_MS = 400;
const unsigned long FENETRE_T_MS = 250;
const unsigned long MESURE_ATTENTE_MS = 150;
const unsigned long MESURE_DUREE_MS = 400;
const unsigned long IGNORER_APRES_T_MS = 1000;
const unsigned long CONFIRM_SORTIE_T_MS = 150;

const int VITESSE_PIVOT = 80;
const int VITESSE_PIVOT_LENT = 50;
const int VITESSE_CALIBRATION = 75;

const float POSITION_CENTRE = 850.0f;
const float ANGLE_CALIBRATION = 360.0f;
const float ANGLE_DEMI_TOUR = 180.0f;

const unsigned long TEMPS_MAX_CALIBRATION_MS = 15000;
const unsigned long TEMPS_MAX_PIVOT_MS = 8000;

const float RALENTI_COURBE = 0.55f;
const int VITESSE_COURBE_MIN = 50;

const float ANGLE_BALAYAGE = 100.0f;
const float ANGLE_BALAYAGE_APRES_T = 45.0f;

const unsigned long BALAYAGE_COURT_MS = 2500;

const int VITESSE_RECHERCHE_LIGNE = 75;
const unsigned long MAX_RECHERCHE_LIGNE_MS = 15000;

const unsigned long FREINAGE_MS = 250;

const int VITESSE_RECUL = 45;
const unsigned long MAX_RECUL_MS = 2000;

const int VITESSE_CENTRAGE = 50;
const unsigned long CENTRAGE_VIRAGE_MS = 450;

const float DIST_BOITE_A_CM = 50.0f;
const float DIST_COLIS_CM = 20.0f;
const float DIST_BOITE_EN_VUE_CM = 100.0f;

const unsigned long MAX_APPROCHE_MS = 15000;
const unsigned long DEPART_DOUX_MS = 1200;

const int VITESSE_STATIONNEMENT = 60;

const unsigned long STATIONNER_MS = 10000;
const unsigned long CONFIRM_PARKING_MS = 150;
const unsigned long AVANCE_PARKING_MS = 1000;

const float DIST_STATIONNEMENT_CM = 12.0f;
const float DIST_ARRIVEE_CM = 10.0f;

const int VITESSE_SUIVI_MIN = 55;
const int VITESSE_SUIVI_MAX = 130;

const float KP_DROIT = 6.5f;
const float KD_DROIT = 1.1f;
const float KI_DROIT = 0.0f;

const int SENS_DROIT = -1;
const int PLAGE_MIN_CALIBRATION = 50;

const unsigned long RAMPE_DROIT_MS = 300;
const unsigned long DUREE_KLAXON_MS = 300;
const unsigned long TIMEOUT_MANUEL_MS = 500;

const int MOITIE_AVANT[6] = {10, 11, 12, 1, 2, 3};
const int MOITIE_ARRIERE[6] = {4, 5, 6, 7, 8, 9};

enum Etat {
    ATTENTE = 0,
    CALIBRATION = 1,
    DEMARRAGE = 2,
    RECHERCHE_LIGNE = 3,
    SUIVI_LIGNE = 4,
    VIRAGE = 5,
    APPROCHE_COLIS = 6,
    DEMI_TOUR = 7,
    ATTENTIF = 8,
    VERIFICATION = 9,
    STATIONNEMENT = 10,
    MANUEL = 11,
    TERMINE = 12
};

enum ResultatSuivi {
    EN_COURS,
    FIN_DE_LIGNE,
    LIGNE_INTROUVABLE
};

enum ResultatPivot {
    PIVOT_EN_COURS,
    PIVOT_SUR_LIGNE,
    PIVOT_SANS_LIGNE,
    PIVOT_TROP_LONG
};

MeEncoderOnBoard encoderLeft(SLOT2);
MeEncoderOnBoard encoderRight(SLOT1);

MeGyro gyro(0, 0x69);
MeUltrasonicSensor ultrason(PORT_6);
Adafruit_seesaw ss;
MeRGBLed led(0, LEDNUM);

unsigned long currentTime = 0;

Etat etat = ATTENTE;

bool entreeEtat = true;
unsigned long debutEtat = 0;

int sousEtat = 0;

float distanceCm = 400.0f;

int vitesseCroisiere = SUIVI_VITESSE_BASE;

bool lyneConnecte = false;
bool estCalibre = false;

int valeurs[NB_IR];
int valeursMin[NB_IR];
int valeursMax[NB_IR];

float noirCapteur[NB_IR];

float positionLigne = 0;
float correctionPID = 0;

float integrale = 0;
float erreurPrecedente = 0;

float positionFiltree = 0;
float deriveeFiltree = 0;

unsigned long dernierPID = 0;

bool premiereLecture = true;
bool ligneDetectee = false;

unsigned long compteurCapteurs = 0;
unsigned long debutPerteLigne = 0;

bool ligneDejaVue = false;

float dernierePosition = 0;
float derniereCorrectionValide = 0;

unsigned long noirGaucheT = 0;
unsigned long noirDroiteT = 0;
unsigned long debutSortieT = 0;

bool intersectionVerrouillee = false;

float anglePrecedent = 0;
float angleCumule = 0;

unsigned long debutPivot = 0;

bool premierCyclePivot = true;

int pwmGauche = 0;
int pwmDroite = 0;

bool chronoActif = false;

unsigned long chronoDebut = 0;
unsigned long chronoFinal = 0;

int cp = 0;
int nbT = 0;

unsigned long ignorerJusqua = 0;

bool colisPossede = false;
bool colisDepose = false;

bool demiTourApresColis = false;
bool balayageDroite = true;

bool mouvementManuelEffectue = false;

unsigned long finAlerteA = 0;
unsigned long finKlaxon = 0;

unsigned long derniereCommandeManuelle = 0;

float angleRef = 0;
float erreurDroitPrec = 0;
float integraleDroit = 0;

unsigned long debutDroit = 0;
unsigned long dernierDroit = 0;

bool missionActive = false;

unsigned long debutParking = 0;
unsigned long confirmationParking = 0;

unsigned long compteurUltrason = 0;
unsigned long derniereMesureCote = 0;

int mesuresCote = 0;

// Prototypes

void envoyerLignePorts(const String &msg);
void changerEtat(Etat e);
const char* nomEtat(Etat e);

void configurerEncodeurs();
void isrEncodeurDroit();
void isrEncodeurGauche();

void commanderMoteurs(int gauche, int droite);
void moteursManuel(int gauche, int droite);
void arreterMoteurs();

void pivoterDroite(int vitesse);
void pivoterGauche(int vitesse);
void pivoter(bool droite, int vitesse);

int vitesseSuivi();
int limiteRoue();

float ecartAngle(float a, float b);

void capteursTask(unsigned long ct);
void distanceTask(unsigned long ct);
void machineEtat(unsigned long ct);
void ledTask(unsigned long ct);
void klaxonTask(unsigned long ct);
void telemetrieTask(unsigned long ct);

void etatAttente(unsigned long ct);
void etatCalibration(unsigned long ct);
void etatDemarrage(unsigned long ct);
void etatRechercheLigne(unsigned long ct);
void etatSuiviLigne(unsigned long ct);
void etatVirage(unsigned long ct);
void etatApprocheColis(unsigned long ct);
void etatDemiTour(unsigned long ct);
void etatAttentif(unsigned long ct);
void etatVerification(unsigned long ct);
void etatStationnement(unsigned long ct);
void etatManuel(unsigned long ct);
void etatTermine(unsigned long ct);

void commencerSuivi();
ResultatSuivi suivreLigne(int vitesseBase);

void actualiserLigne();
void lireCapteurs();
int captNormalise(int i);

bool estUnT();
bool estUnTAttentif(unsigned long ct);
void actualiserVerrouillageT(unsigned long ct);
bool detecterParking();

void commencerBalayage(unsigned long ct);
void balayerLigne(unsigned long ct);

void commencerPivot(unsigned long ct);

ResultatPivot pivoterVersLigne(
    bool droite,
    float angleMin,
    float angleMax,
    unsigned long ct
);

ResultatPivot pivoterAngle(
    bool droite,
    float angleVoulu,
    unsigned long ct
);

void commencerToutDroit();
void toutDroit(int vitesse);

void commencerMesure(
    unsigned long ct,
    float &distanceMin
);

bool mesurerCote(
    unsigned long ct,
    float &distanceMin
);

void cheminLibre();

void checkpointA(unsigned long ct);
void checkpoint(int numero);

unsigned long chrono();

void envoyerTelemetrie(
    bool parSeconde,
    bool avecEtat,
    int numCp
);

void afficherDiagnostic(unsigned long ct);

void anneau(int r, int g, int b);
void eteindreAnneau();

void couleurRoue(
    byte pos,
    int &r,
    int &g,
    int &b
);

void arcEnCiel(unsigned long ct);
void afficherSecteurs();

void klaxon();
void lireCommandes();

void lirePort(
    Stream &port,
    uint8_t *tampon,
    uint8_t &longueur,
    unsigned long &dernierOctet
);

void traiterCommande(String commande);
void repondre(String commande);

void cmdDeplacement(String c, String commande);
void cmdKlaxon(String commande);
void cmdLumiere(String commande);
void cmdVitesse(String commande);
void cmdManuel(String commande);
void cmdCalibration(String commande);
void cmdGo(String commande);
void cmdStop(String commande);

void signalerErreur(const char* message);

void setup() {
    Serial.begin(BAUD_RATE);
    Serial1.begin(BAUD_RATE);

    configurerEncodeurs();

    gyro.begin();
    gyro.update();

    arreterMoteurs();

    led.setpin(LED_PIN);
    eteindreAnneau();

    pinMode(BUZZER_PIN, OUTPUT);
    analogWrite(BUZZER_PIN, 0);

    lyneConnecte = ss.begin();

    envoyerLignePorts(
        lyneConnecte
        ? "LyneTracker connecte"
        : "Erreur LyneTracker"
    );

    for (int i = 0; i < NB_IR; i++) {
        valeurs[i] = 0;
        valeursMin[i] = 1023;
        valeursMax[i] = 0;
        noirCapteur[i] = 0;
    }

    currentTime = millis();

    changerEtat(ATTENTE);
}

void loop() {
    currentTime = millis();

    gyro.update();

    encoderLeft.loop();
    encoderRight.loop();

    lireCommandes();

    currentTime = millis();

    capteursTask(currentTime);
    distanceTask(currentTime);

    currentTime = millis();

    machineEtat(currentTime);

    currentTime = millis();

    ledTask(currentTime);
    klaxonTask(currentTime);
    telemetrieTask(currentTime);
}

void envoyerLignePorts(const String &msg) {
    Serial.println(msg);
    Serial1.println(msg);
}

const char* nomEtat(Etat e) {
    switch (e) {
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
    }

    return "INCONNU";
}

void changerEtat(Etat e) {
    arreterMoteurs();

    etat = e;
    entreeEtat = true;
    sousEtat = 0;

    debutEtat = currentTime;

    envoyerLignePorts(
        String("Etat : ") + nomEtat(e)
    );

    envoyerTelemetrie(false, true, 0);
}

void signalerErreur(const char* message) {
    arreterMoteurs();

    envoyerLignePorts(
        String("ERREUR : ") + message
    );

    changerEtat(MANUEL);
}

void capteursTask(unsigned long ct) {
    static unsigned long lastTime = 0;

    if (ct - lastTime < PERIODE_CAPTEURS_MS) {
        return;
    }

    lastTime = ct;

    actualiserLigne();

    compteurCapteurs++;
}

void machineEtat(unsigned long ct) {
    switch (etat) {
        case ATTENTE:
            etatAttente(ct);
            break;

        case CALIBRATION:
            etatCalibration(ct);
            break;

        case DEMARRAGE:
            etatDemarrage(ct);
            break;

        case RECHERCHE_LIGNE:
            etatRechercheLigne(ct);
            break;

        case SUIVI_LIGNE:
            etatSuiviLigne(ct);
            break;

        case VIRAGE:
            etatVirage(ct);
            break;

        case APPROCHE_COLIS:
            etatApprocheColis(ct);
            break;

        case DEMI_TOUR:
            etatDemiTour(ct);
            break;

        case ATTENTIF:
            etatAttentif(ct);
            break;

        case VERIFICATION:
            etatVerification(ct);
            break;

        case STATIONNEMENT:
            etatStationnement(ct);
            break;

        case MANUEL:
            etatManuel(ct);
            break;

        case TERMINE:
            etatTermine(ct);
            break;
    }
}

void etatAttente(unsigned long ct) {
    if (entreeEtat) {
        entreeEtat = false;

        arreterMoteurs();
        eteindreAnneau();
    }
}

void etatCalibration(unsigned long ct) {
    if (entreeEtat) {
        entreeEtat = false;
        debutEtat = ct;

        if (!lyneConnecte) {
            envoyerLignePorts("Calibration impossible");
            changerEtat(ATTENTE);
            return;
        }

        estCalibre = false;

        for (int i = 0; i < NB_IR; i++) {
            valeursMin[i] = 1023;
            valeursMax[i] = 0;
        }

        gyro.update();

        anglePrecedent = gyro.getAngleZ();
        angleCumule = 0;

        anneau(0, 0, 255);

        envoyerLignePorts("Debut calibration");
    }

    for (int i = 0; i < NB_IR; i++) {
        if (valeurs[i] < valeursMin[i]) {
            valeursMin[i] = valeurs[i];
        }

        if (valeurs[i] > valeursMax[i]) {
            valeursMax[i] = valeurs[i];
        }
    }

    float angle = gyro.getAngleZ();

    if (!isfinite(angle)) {
        arreterMoteurs();

        envoyerLignePorts("Erreur gyroscope");

        changerEtat(ATTENTE);

        return;
    }

    angleCumule += ecartAngle(
        angle,
        anglePrecedent
    );

    anglePrecedent = angle;

    if (fabs(angleCumule) >= ANGLE_CALIBRATION - 3) {
        arreterMoteurs();

        bool ok = true;

        for (int i = 0; i < NB_IR; i++) {
            Serial.print("IR");
            Serial.print(i);

            Serial.print(" MIN : ");
            Serial.print(valeursMin[i]);

            Serial.print(" MAX : ");
            Serial.print(valeursMax[i]);

            int amplitude =
                valeursMax[i] - valeursMin[i];

            Serial.print(" AMPLITUDE : ");
            Serial.println(amplitude);

            if (amplitude < PLAGE_MIN_CALIBRATION) {
                ok = false;
            }
        }

        estCalibre = ok;

        if (ok) {
            envoyerLignePorts("Calibration reussie");
        }
        else {
            envoyerLignePorts("Calibration incomplete");
        }

        changerEtat(ATTENTE);

        return;
    }

    if (ct - debutEtat >= TEMPS_MAX_CALIBRATION_MS) {
        arreterMoteurs();

        envoyerLignePorts("Calibration trop longue");

        changerEtat(ATTENTE);

        return;
    }

    int vitesse = VITESSE_CALIBRATION;

    if (fabs(angleCumule) > 315.0f) {
        vitesse = VITESSE_PIVOT_LENT;
    }

    pivoterDroite(vitesse);
}

void etatDemarrage(unsigned long ct) {
    if (entreeEtat) {
        entreeEtat = false;
        debutEtat = ct;

        arreterMoteurs();
    }

    unsigned long t = ct - debutEtat;

    if (t < 3000) {
        arcEnCiel(ct);
    }
    else if (t < 4000) {
        if (sousEtat == 0) {
            anneau(255, 0, 0);
            envoyerLignePorts("3");
            sousEtat = 1;
        }
    }
    else if (t < 5000) {
        if (sousEtat <= 1) {
            anneau(255, 255, 0);
            envoyerLignePorts("2");
            sousEtat = 2;
        }
    }
    else if (t < 6000) {
        if (sousEtat <= 2) {
            anneau(0, 255, 0);
            envoyerLignePorts("1");
            sousEtat = 3;
        }
    }
    else {
        eteindreAnneau();

        envoyerLignePorts("GO!Boy");

        chronoDebut = ct;
        chronoActif = true;

        changerEtat(RECHERCHE_LIGNE);
    }
}

void etatRechercheLigne(unsigned long ct) {
    static int confirmLigne = 0;
    static unsigned long dernierCompteur = 0;

    if (entreeEtat) {
        entreeEtat = false;

        confirmLigne = 0;
        dernierCompteur = compteurCapteurs;

        commencerSuivi();
        commencerToutDroit();

        envoyerLignePorts(
            cp == 0
            ? "Recherche premiere ligne"
            : "Retour direct vers la ligne"
        );
    }

    if (ct - debutEtat >= MAX_RECHERCHE_LIGNE_MS) {
        signalerErreur("Ligne introuvable");
        return;
    }

    if (distanceCm <= DIST_ARRIVEE_CM) {
        signalerErreur("Obstacle recherche ligne");
        return;
    }

    if (compteurCapteurs != dernierCompteur) {
        dernierCompteur = compteurCapteurs;

        bool vraieLigneNoire = false;

        for (int i = 0; i < NB_IR; i++) {
            if (noirCapteur[i] >= 450.0f) {
                vraieLigneNoire = true;
                break;
            }
        }

        if (ligneDetectee && vraieLigneNoire) {
            confirmLigne++;

            if (confirmLigne >= 3) {
                arreterMoteurs();

                if (cp == 0) {
                    envoyerLignePorts(
                        "Premiere ligne detectee"
                    );

                    changerEtat(VIRAGE);
                }
                else {
                    envoyerLignePorts(
                        "Ligne retrouvee apres colis"
                    );

                    ignorerJusqua = 0;
                    intersectionVerrouillee = false;

                    noirGaucheT = 0;
                    noirDroiteT = 0;
                    debutSortieT = 0;

                    changerEtat(SUIVI_LIGNE);
                }

                return;
            }
        }
        else {
            confirmLigne = 0;
        }
    }

    toutDroit(
        cp == 0
        ? VITESSE_RECHERCHE_LIGNE
        : VITESSE_ATTENTIF
    );
}

void etatVirage(unsigned long ct) {
    if (entreeEtat) {
        entreeEtat = false;
        arreterMoteurs();
    }

    switch (sousEtat) {
        case 0:
            arreterMoteurs();

            if (ct - debutEtat >= FREINAGE_MS) {
                debutEtat = ct;
                sousEtat = 1;
            }

            return;

        case 1:
            if (ligneDetectee ||
                ct - debutEtat >= MAX_RECUL_MS) {

                arreterMoteurs();

                debutEtat = ct;
                sousEtat = 2;

                return;
            }

            moteursManuel(
                -VITESSE_RECUL,
                -VITESSE_RECUL
            );

            return;

        case 2:
            commanderMoteurs(
                VITESSE_CENTRAGE,
                VITESSE_CENTRAGE
            );

            if (ct - debutEtat >= CENTRAGE_VIRAGE_MS) {
                arreterMoteurs();

                commencerPivot(ct);

                sousEtat = 3;
            }

            return;

        case 3: {
            ResultatPivot r = pivoterVersLigne(
                !PREMIER_VIRAGE_GAUCHE,
                45,
                150,
                ct
            );

            if (r == PIVOT_EN_COURS) {
                return;
            }

            if (r != PIVOT_SUR_LIGNE) {
                signalerErreur("Virage initial echoue");
                return;
            }

            envoyerLignePorts("Virage initial termine");

            changerEtat(SUIVI_LIGNE);

            return;
        }
    }
}

void etatSuiviLigne(unsigned long ct) {
    if (entreeEtat) {
        entreeEtat = false;

        commencerSuivi();
    }

    afficherDiagnostic(ct);

    if (sousEtat > 0) {
        noirGaucheT = 0;
        noirDroiteT = 0;

        if (distanceCm <= DIST_ARRIVEE_CM) {
            signalerErreur("Obstacle pendant balayage");
            return;
        }

        balayerLigne(ct);
        return;
    }

    actualiserVerrouillageT(ct);

    if (colisPossede &&
        !intersectionVerrouillee &&
        estUnTAttentif(ct)) {

        arreterMoteurs();

        envoyerLignePorts(
            "T detecte automatiquement"
        );

        changerEtat(ATTENTIF);

        entreeEtat = false;
        sousEtat = 1;
        debutEtat = ct;

        commencerToutDroit();

        return;
    }

    if (!colisPossede &&
        !colisDepose &&
        cp == 0 &&
        distanceCm <= DIST_BOITE_A_CM) {

        checkpointA(ct);

        changerEtat(APPROCHE_COLIS);

        return;
    }

    if (colisPossede &&
        !intersectionVerrouillee &&
        distanceCm <= DIST_SIGNAL_CM) {

        envoyerLignePorts(
            "Signalisation : mode attentif"
        );

        changerEtat(ATTENTIF);

        return;
    }

    if (distanceCm <= DIST_ARRIVEE_CM) {
        signalerErreur("Obstacle trop proche");
        return;
    }

    int vitesse = vitesseSuivi();

    if (ct - debutEtat < DEPART_DOUX_MS) {
        vitesse = VITESSE_ATTENTIF;
    }

    ResultatSuivi r = suivreLigne(vitesse);

    if (r == LIGNE_INTROUVABLE ||
        r == FIN_DE_LIGNE) {

        if (!colisPossede &&
            !colisDepose &&
            r == FIN_DE_LIGNE &&
            distanceCm <= DIST_BOITE_EN_VUE_CM) {

            changerEtat(APPROCHE_COLIS);
            return;
        }

        commencerBalayage(ct);
    }
}

void commencerBalayage(unsigned long ct) {
    arreterMoteurs();

    noirGaucheT = 0;
    noirDroiteT = 0;

    balayageDroite =
        derniereCorrectionValide > 0;

    commencerPivot(ct);

    sousEtat = 1;

    if (DEBUG) {
        Serial.print("Ligne perdue : balayage ");

        Serial.println(
            balayageDroite
            ? "droite"
            : "gauche"
        );
    }
}

void balayerLigne(unsigned long ct) {
    float a = ANGLE_BALAYAGE;

    if (ct - debutEtat < BALAYAGE_COURT_MS) {
        a = ANGLE_BALAYAGE_APRES_T;
    }

    float angleMax =
        sousEtat == 1
        ? a
        : 2 * a;

    bool droite =
        sousEtat == 1
        ? balayageDroite
        : !balayageDroite;

    ResultatPivot r = pivoterVersLigne(
        droite,
        0,
        angleMax,
        ct
    );

    if (r == PIVOT_EN_COURS) {
        return;
    }

    if (r == PIVOT_SUR_LIGNE) {
        envoyerLignePorts("Ligne retrouvee");

        commencerSuivi();

        noirGaucheT = 0;
        noirDroiteT = 0;

        sousEtat = 0;
        debutEtat = ct;

        return;
    }

    if (r == PIVOT_SANS_LIGNE &&
        sousEtat == 1) {

        commencerPivot(ct);

        sousEtat = 2;

        return;
    }

    signalerErreur("Ligne introuvable");
}

void checkpointA(unsigned long ct) {
    if (cp >= 1) {
        return;
    }

    finAlerteA = ct + 3000;

    checkpoint(1);

    envoyerLignePorts("Colis detecte");
}

void etatApprocheColis(unsigned long ct) {
    static bool surLigne = true;

    if (entreeEtat) {
        entreeEtat = false;

        surLigne = ligneDetectee;

        arreterMoteurs();
        commencerToutDroit();
    }

    afficherDiagnostic(ct);

    if (cp == 0 &&
        distanceCm <= DIST_BOITE_A_CM) {

        checkpointA(ct);
    }

    if (cp == 1 &&
        (long)(finAlerteA - ct) > 0) {

        arreterMoteurs();

        debutEtat = ct;

        return;
    }

    if (distanceCm <= DIST_COLIS_CM) {
        arreterMoteurs();

        if (cp < 1) {
            checkpointA(ct);
            return;
        }

        colisPossede = true;

        checkpoint(2);

        envoyerLignePorts("Colis recupere");

        demiTourApresColis = true;

        changerEtat(DEMI_TOUR);

        return;
    }

    if (ct - debutEtat >= MAX_APPROCHE_MS) {
        signalerErreur("Approche colis trop longue");
        return;
    }

    if (distanceCm >= 400.0f) {
        arreterMoteurs();
        return;
    }

    if (surLigne) {
        if (!ligneDetectee) {
            surLigne = false;
            commencerToutDroit();
        }
        else {
            suivreLigne(VITESSE_ATTENTIF);
        }
    }
    else {
        toutDroit(VITESSE_ATTENTIF);
    }
}

void etatDemiTour(unsigned long ct) {
    static bool modeColis = false;

    if (entreeEtat) {
        entreeEtat = false;

        commencerPivot(ct);

        modeColis = demiTourApresColis;
        demiTourApresColis = false;

        envoyerLignePorts("Demi-tour 180 demarre");

        return;
    }

    if (modeColis) {
        ResultatPivot rc = pivoterAngle(
            true,
            ANGLE_DEMI_TOUR,
            ct
        );

        if (rc == PIVOT_EN_COURS) {
            return;
        }

        if (rc == PIVOT_TROP_LONG) {
            signalerErreur("Demi-tour trop long");
            return;
        }

        ignorerJusqua = 0;

        intersectionVerrouillee = false;

        noirGaucheT = 0;
        noirDroiteT = 0;
        debutSortieT = 0;

        distanceCm = 400.0f;

        changerEtat(RECHERCHE_LIGNE);

        return;
    }

    ResultatPivot r = pivoterVersLigne(
        true,
        ANGLE_DEMI_TOUR - 30,
        230,
        ct
    );

    if (r == PIVOT_EN_COURS) {
        return;
    }

    if (r != PIVOT_SUR_LIGNE) {
        signalerErreur("Demi-tour sans ligne");
        return;
    }

    changerEtat(SUIVI_LIGNE);
}

// Detection et centrage des intersections

bool estUnT() {
    return ligneDetectee &&
           noirCapteur[0] >= SEUIL_T &&
           noirCapteur[NB_IR - 1] >= SEUIL_T;
}

bool estUnTAttentif(unsigned long ct) {
    if (intersectionVerrouillee || !estCalibre) {
        return false;
    }

    const float seuil = 450.0f;

    int nombreNoirs = 0;

    for (int i = 0; i < NB_IR; i++) {
        if (noirCapteur[i] >= seuil) {
            nombreNoirs++;
        }
    }

    bool gauche = noirCapteur[0] >= seuil;
    bool droite = noirCapteur[4] >= seuil;

    if (gauche) {
        noirGaucheT = ct;
    }

    if (droite) {
        noirDroiteT = ct;
    }

    bool deuxCotes =
        noirGaucheT != 0 &&
        noirDroiteT != 0 &&
        ct - noirGaucheT <= 250 &&
        ct - noirDroiteT <= 250;

    if (nombreNoirs >= 4 ||
        (nombreNoirs >= 3 && gauche && droite) ||
        (deuxCotes && nombreNoirs >= 3)) {

        noirGaucheT = 0;
        noirDroiteT = 0;

        return true;
    }

    return false;
}

void actualiserVerrouillageT(unsigned long ct) {
    if (!intersectionVerrouillee) {
        return;
    }

    if ((long)(ignorerJusqua - ct) > 0) {
        debutSortieT = 0;
        return;
    }

    bool ligneNormale =
        ligneDetectee &&
        noirCapteur[0] < SEUIL_T &&
        noirCapteur[NB_IR - 1] < SEUIL_T &&
        noirCapteur[2] >= 400;

    if (!ligneNormale) {
        debutSortieT = 0;
        return;
    }

    if (debutSortieT == 0) {
        debutSortieT = ct;
        return;
    }

    if (ct - debutSortieT >= CONFIRM_SORTIE_T_MS) {
        intersectionVerrouillee = false;

        noirGaucheT = 0;
        noirDroiteT = 0;
        debutSortieT = 0;

        envoyerLignePorts(
            "Intersection quittee"
        );
    }
}

void etatAttentif(unsigned long ct) {
    if (entreeEtat) {
        entreeEtat = false;
        debutEtat = ct;

        commencerSuivi();
        commencerToutDroit();

        envoyerLignePorts("Recherche du T");
    }

    afficherDiagnostic(ct);

    if (sousEtat == 1) {
        if (distanceCm <= DIST_ARRIVEE_CM ||
            ct - debutEtat >= CENTRAGE_MS) {

            arreterMoteurs();

            envoyerLignePorts("Centrage termine");

            changerEtat(VERIFICATION);
            return;
        }

        toutDroit(VITESSE_CENTRAGE);
        return;
    }

    if (estUnTAttentif(ct)) {
        arreterMoteurs();

        envoyerLignePorts("T confirme");

        sousEtat = 1;
        debutEtat = ct;

        commencerToutDroit();
        return;
    }

    if (distanceCm <= DIST_ARRIVEE_CM) {
        signalerErreur("Obstacle proche sans T confirme");
        return;
    }

    if (ct - debutEtat >= 10000UL) {
        signalerErreur("Intersection introuvable");
        return;
    }

    if (ligneDetectee) {
        suivreLigne(VITESSE_MODE_ATTENTIF);
    }
    else {
        if (debutPerteLigne == 0) {
            debutPerteLigne = ct;
            commencerToutDroit();
        }

        if (ct - debutPerteLigne <= 400) {
            toutDroit(VITESSE_CENTRAGE);
        }
        else {
            signalerErreur("Ligne perdue avant le T");
        }
    }
}

// Verification : droite puis gauche

void etatVerification(unsigned long ct) {
    static float distanceMin = 400;
    static bool prioriteDroite = true;

    if (entreeEtat) {
        entreeEtat = false;
        prioriteDroite = (nbT % 2 == 0)
        ? DROITE_EN_PREMIER
        : !DROITE_EN_PREMIER;

        arreterMoteurs();

        commencerPivot(ct);

        envoyerLignePorts(
            DROITE_EN_PREMIER
            ? "Regarde a droite"
            : "Regarde a gauche"
        );
    }

    ResultatPivot r;

    switch (sousEtat) {
        case 0:
            r = pivoterAngle(
                DROITE_EN_PREMIER,
                90,
                ct
            );

            if (r == PIVOT_EN_COURS) {
                return;
            }

            if (r != PIVOT_SUR_LIGNE) {
                signalerErreur("Pivot premier cote echoue");
                return;
            }

            commencerMesure(ct, distanceMin);

            sousEtat = 1;

            return;

        case 1:
            if (!mesurerCote(ct, distanceMin)) {
                return;
            }

            if (mesuresCote == 0) {
                signalerErreur("Mesure ultrason impossible");
                return;
            }

            Serial.print("Distance premier cote : ");
            Serial.println(distanceMin);

            if (distanceMin >= DIST_BLOQUE_CM) {
                envoyerLignePorts(
                    DROITE_EN_PREMIER
                    ? "Droite libre"
                    : "Gauche libre"
                );

                cheminLibre();

                return;
            }

            envoyerLignePorts(
                DROITE_EN_PREMIER
                ? "Droite bloquee"
                : "Gauche bloquee"
            );

            envoyerLignePorts(
                DROITE_EN_PREMIER
                ? "Demi-tour vers la gauche"
                : "Demi-tour vers la droite"
            );

            commencerPivot(ct);

            sousEtat = 2;

            return;

        case 2:
            r = pivoterAngle(
                !DROITE_EN_PREMIER,
                180,
                ct
            );

            if (r == PIVOT_EN_COURS) {
                return;
            }

            if (r != PIVOT_SUR_LIGNE) {
                signalerErreur("Pivot second cote echoue");
                return;
            }

            commencerMesure(ct, distanceMin);

            sousEtat = 3;

            return;

        case 3:
            if (!mesurerCote(ct, distanceMin)) {
                return;
            }

            if (mesuresCote == 0) {
                signalerErreur("Mesure ultrason impossible");
                return;
            }

            Serial.print("Distance second cote : ");
            Serial.println(distanceMin);

            if (distanceMin >= DIST_BLOQUE_CM) {
                envoyerLignePorts(
                    DROITE_EN_PREMIER
                    ? "Gauche libre"
                    : "Droite libre"
                );

                cheminLibre();

                return;
            }

            envoyerLignePorts("Deux cotes bloques");
            envoyerLignePorts("T sans issue");

            if (nbT < 2) {
                signalerErreur(
                    "T sans issue avant checkpoints C et D"
                );

                return;
            }

            changerEtat(STATIONNEMENT);

            return;
    }
}

void commencerMesure(
    unsigned long ct,
    float &distanceMin
) {
    arreterMoteurs();

    debutEtat = ct;

    distanceMin = 400.0f;

    mesuresCote = 0;
    derniereMesureCote = compteurUltrason;
}

bool mesurerCote(
    unsigned long ct,
    float &distanceMin
) {
    arreterMoteurs();

    unsigned long t = ct - debutEtat;

    if (t < MESURE_ATTENTE_MS) {
        derniereMesureCote = compteurUltrason;
        return false;
    }

    if (compteurUltrason != derniereMesureCote) {
        derniereMesureCote = compteurUltrason;

        mesuresCote++;

        if (distanceCm < distanceMin) {
            distanceMin = distanceCm;
        }
    }

    return t >=
        MESURE_ATTENTE_MS +
        MESURE_DUREE_MS;
}

void cheminLibre() {
    arreterMoteurs();

    envoyerLignePorts("Chemin libre");

    if (nbT < 2) {
        checkpoint(3 + nbT);
    }

    nbT++;

    Serial.print("Nombre de T franchis : ");
    Serial.println(nbT);

    intersectionVerrouillee = true;

    ignorerJusqua =
        millis() + IGNORER_APRES_T_MS;

    noirGaucheT = 0;
    noirDroiteT = 0;
    debutSortieT = 0;

    changerEtat(SUIVI_LIGNE);
}

// Stationnement

bool detecterParking() {
    bool gauche =
        noirCapteur[0] >= SEUIL_T;

    bool droite =
        noirCapteur[NB_IR - 1] >= SEUIL_T;

    bool centreBlanc =
        noirCapteur[2] < 300.0f;

    return gauche && droite && centreBlanc;
}

void etatStationnement(unsigned long ct) {
    if (entreeEtat) {
        entreeEtat = false;

        commencerPivot(ct);

        confirmationParking = 0;

        envoyerLignePorts("Stationnement");
    }

    if (sousEtat == 0) {
        ResultatPivot r = pivoterAngle(
            DROITE_EN_PREMIER,
            90,
            ct
        );

        if (r == PIVOT_EN_COURS) {
            return;
        }

        if (r != PIVOT_SUR_LIGNE) {
            signalerErreur(
                "Pivot stationnement echoue"
            );

            return;
        }

        commencerToutDroit();

        debutParking = ct;
        debutEtat = ct;

        sousEtat = 1;

        return;
    }

    if (ct - debutParking >= STATIONNER_MS) {
        signalerErreur("Zone stationnement introuvable");
        return;
    }

    if (distanceCm <= DIST_ARRIVEE_CM) {
        signalerErreur("Obstacle stationnement");
        return;
    }

    if (sousEtat == 1) {
        if (detecterParking()) {
            if (confirmationParking == 0) {
                confirmationParking = ct;
            }

            if (ct - confirmationParking >=
                CONFIRM_PARKING_MS) {

                arreterMoteurs();

                envoyerLignePorts(
                    "Zone de stationnement detectee"
                );

                commencerToutDroit();

                debutEtat = ct;
                sousEtat = 2;

                return;
            }
        }
        else {
            confirmationParking = 0;
        }

        toutDroit(VITESSE_STATIONNEMENT);

        return;
    }

    if (sousEtat == 2) {
        if (ct - debutEtat >= AVANCE_PARKING_MS) {
            arreterMoteurs();

            colisPossede = false;
            colisDepose = true;

            checkpoint(5);

            envoyerLignePorts("Colis depose");

            changerEtat(MANUEL);

            return;
        }

        toutDroit(VITESSE_STATIONNEMENT);
    }
}

void etatManuel(unsigned long ct) {
    if (entreeEtat) {
        entreeEtat = false;

        arreterMoteurs();

        derniereCommandeManuelle = ct;

        afficherSecteurs();

        envoyerLignePorts("Mode manuel : W A S D T");
    }

    afficherDiagnostic(ct);

    if (cp == 5 &&
        colisDepose &&
        distanceCm > 0 &&
        distanceCm <= DIST_ARRIVEE_CM) {

        arreterMoteurs();

        checkpoint(6);

        afficherSecteurs();

        envoyerLignePorts("Arrivee detectee");
        envoyerLignePorts("Checkpoint F valide");
        envoyerLignePorts("Envoyez STOP");

        return;
    }

    if (cp == 6) {
        arreterMoteurs();
        return;
    }

    if (pwmGauche > 0 &&
        pwmDroite > 0 &&
        distanceCm <= DIST_ARRIVEE_CM) {

        arreterMoteurs();
    }

    if (ct - derniereCommandeManuelle >=
        TIMEOUT_MANUEL_MS) {

        arreterMoteurs();
    }
}

void etatTermine(unsigned long ct) {
    if (entreeEtat) {
        entreeEtat = false;

        arreterMoteurs();
    }

    arcEnCiel(ct);
}

// Gestion des rotations

void commencerPivot(unsigned long ct) {
    gyro.update();

    anglePrecedent = gyro.getAngleZ();
    angleCumule = 0;

    debutPivot = ct;

    premierCyclePivot = true;
}

ResultatPivot pivoterVersLigne(
    bool droite,
    float angleMin,
    float angleMax,
    unsigned long ct
) {
    if (premierCyclePivot) {
        premierCyclePivot = false;

        return PIVOT_EN_COURS;
    }

    if (ct - debutPivot >= TEMPS_MAX_PIVOT_MS) {
        arreterMoteurs();

        return PIVOT_TROP_LONG;
    }

    float angle = gyro.getAngleZ();

    if (!isfinite(angle)) {
        arreterMoteurs();

        return PIVOT_TROP_LONG;
    }

    angleCumule += ecartAngle(
        angle,
        anglePrecedent
    );

    anglePrecedent = angle;

    float tourne = fabs(angleCumule);

    if (tourne < angleMin) {
        pivoter(droite, VITESSE_PIVOT);

        return PIVOT_EN_COURS;
    }

    if (ligneDetectee &&
        fabs(positionLigne) < POSITION_CENTRE) {

        arreterMoteurs();

        Serial.print(
            "Pivot termine sur la ligne : "
        );

        Serial.println(tourne);

        return PIVOT_SUR_LIGNE;
    }

    if (tourne >= angleMax) {
        arreterMoteurs();

        Serial.println(
            "Ligne non trouvee pendant pivot"
        );

        return PIVOT_SANS_LIGNE;
    }

    pivoter(droite, VITESSE_PIVOT_LENT);

    return PIVOT_EN_COURS;
}

ResultatPivot pivoterAngle(
    bool droite,
    float angleVoulu,
    unsigned long ct
) {
    if (premierCyclePivot) {
        premierCyclePivot = false;

        return PIVOT_EN_COURS;
    }

    if (ct - debutPivot >= TEMPS_MAX_PIVOT_MS) {
        arreterMoteurs();

        return PIVOT_TROP_LONG;
    }

    float angle = gyro.getAngleZ();

    if (!isfinite(angle)) {
        arreterMoteurs();

        return PIVOT_TROP_LONG;
    }

    angleCumule += ecartAngle(
        angle,
        anglePrecedent
    );

    anglePrecedent = angle;

    float tourne = fabs(angleCumule);

    if (tourne >= angleVoulu - 3.0f) {
        arreterMoteurs();

        Serial.print("Pivot termine : ");
        Serial.println(tourne);

        return PIVOT_SUR_LIGNE;
    }

    if (tourne < angleVoulu - 25.0f) {
        pivoter(droite, VITESSE_PIVOT);
    }
    else {
        pivoter(droite, VITESSE_PIVOT_LENT);
    }

    return PIVOT_EN_COURS;
}

void commencerToutDroit() {
    angleRef = gyro.getAngleZ();

    erreurDroitPrec = 0;
    integraleDroit = 0;

    debutDroit = millis();
    dernierDroit = debutDroit;
}

void toutDroit(int vitesse) {
    unsigned long maintenant = millis();

    unsigned long t =
        maintenant - debutDroit;

    if (t < RAMPE_DROIT_MS) {
        int depart =
            vitesse < 60
            ? vitesse
            : 60;

        vitesse =
            depart +
            (int)(
                (long)(vitesse - depart) *
                t /
                RAMPE_DROIT_MS
            );
    }

    float angle = gyro.getAngleZ();

    if (!isfinite(angle)) {
        arreterMoteurs();
        return;
    }

    float erreur = ecartAngle(
        angle,
        angleRef
    );

    float dt =
        (maintenant - dernierDroit) / 1000.0f;

    dernierDroit = maintenant;

    if (dt > 0.1f) {
        dt = 0.1f;
    }

    integraleDroit = constrain(
        integraleDroit + erreur * dt,
        -15.0f,
        15.0f
    );

    float correction =
        KP_DROIT * erreur +
        KD_DROIT * (
            erreur - erreurDroitPrec
        ) +
        KI_DROIT * integraleDroit;

    erreurDroitPrec = erreur;

    correction *= SENS_DROIT;

    float limite = vitesse * 0.60f;

    correction = constrain(
        correction,
        -limite,
        limite
    );

    int vg = constrain(
        (int)(vitesse + correction),
        0,
        limiteRoue()
    );

    int vd = constrain(
        (int)(vitesse - correction),
        0,
        limiteRoue()
    );

    commanderMoteurs(vg, vd);
}

// Suivi de ligne PID

void commencerSuivi() {
    integrale = 0;
    erreurPrecedente = 0;

    dernierPID = millis();

    correctionPID = 0;

    positionFiltree = positionLigne;
    deriveeFiltree = 0;

    premiereLecture = true;

    debutPerteLigne = 0;

    ligneDejaVue = ligneDetectee;

    dernierePosition = positionLigne;
    derniereCorrectionValide = 0;
}

ResultatSuivi suivreLigne(int vitesseBase) {
    static unsigned long dernierCalcul = 0;

    unsigned long maintenant = millis();

    if (maintenant - dernierCalcul < PERIODE_PID_MS) {
        return EN_COURS;
    }

    dernierCalcul = maintenant;

    if (!ligneDetectee) {
        if (debutPerteLigne == 0) {
            debutPerteLigne = maintenant;

            dernierePosition = positionLigne;
        }

        unsigned long dureePerte =
            maintenant - debutPerteLigne;

        if (!ligneDejaVue) {
            if (dureePerte >= SUIVI_RECHERCHE_MS) {
                arreterMoteurs();

                return LIGNE_INTROUVABLE;
            }

            commanderMoteurs(
                SUIVI_VITESSE_RECHERCHE,
                SUIVI_VITESSE_RECHERCHE
            );

            return EN_COURS;
        }

        if (fabs(dernierePosition) >
            SUIVI_SEUIL_COTE &&
            dureePerte < SUIVI_PERTE_COTE_MS) {

            if (derniereCorrectionValide >= 0) {
                moteursManuel(80, -40);
            }
            else {
                moteursManuel(-40, 80);
            }

            return EN_COURS;
        }

        if (fabs(dernierePosition) <=
            SUIVI_SEUIL_COTE &&
            dureePerte < SUIVI_CONFIRM_FIN_MS) {

            commanderMoteurs(
                vitesseBase,
                vitesseBase
            );

            return EN_COURS;
        }

        arreterMoteurs();

        return FIN_DE_LIGNE;
    }

    debutPerteLigne = 0;

    ligneDejaVue = true;

    float ecart = constrain(
        fabs(positionLigne) / 2000.0f,
        0.0f,
        1.0f
    );

    vitesseBase = (int)(
        vitesseBase *
        (1.0f - RALENTI_COURBE * ecart)
    );

    if (vitesseBase < VITESSE_COURBE_MIN) {
        vitesseBase = VITESSE_COURBE_MIN;
    }

    float correction = constrain(
        correctionPID,
        -SUIVI_CORRECTION_MAX,
        SUIVI_CORRECTION_MAX
    );

    derniereCorrectionValide = correction;

    int vg = constrain(
        (int)(vitesseBase + correction),
        -40,
        limiteRoue()
    );

    int vd = constrain(
        (int)(vitesseBase - correction),
        -40,
        limiteRoue()
    );

    moteursManuel(vg, vd);

    return EN_COURS;
}

void actualiserLigne() {
    lireCapteurs();

    if (!estCalibre) {
        correctionPID = 0;
        ligneDetectee = false;

        return;
    }

    float numerateur = 0;
    float denominateur = 0;
    float intensiteMax = 0;

    for (int i = 0; i < NB_IR; i++) {
        noirCapteur[i] = 0;

        int mini = valeursMin[i];
        int maxi = valeursMax[i];

        if (maxi - mini < 50) {
            continue;
        }

        float normalisee = constrain(
            (valeurs[i] - mini) *
            1000.0f /
            (maxi - mini),
            0.0f,
            1000.0f
        );

        float noir =
            1000.0f - normalisee;

        if (noir < SEUIL_BRUIT_NOIR) {
            noir = 0;
        }

        if (noir > intensiteMax) {
            intensiteMax = noir;
        }

        noirCapteur[i] = noir;

        float poids =
            noir * noir / 1000.0f;

        numerateur +=
            poids * (i - 2) * 1000.0f;

        denominateur += poids;
    }

    if (intensiteMax < SEUIL_INTENSITE_LIGNE ||
        denominateur < SEUIL_POIDS_LIGNE) {

        ligneDetectee = false;

        correctionPID = 0;
        integrale = 0;
        deriveeFiltree = 0;

        premiereLecture = true;

        dernierPID = millis();

        return;
    }

    ligneDetectee = true;

    float positionBrute =
        numerateur / denominateur;

    positionFiltree =
        premiereLecture
        ? positionBrute
        : 0.95f * positionBrute +
          0.05f * positionFiltree;

    positionLigne = positionFiltree;

    unsigned long maintenant = millis();

    float dt =
        (maintenant - dernierPID) / 1000.0f;

    if (dt <= 0.0f) {
        return;
    }

    float erreur = positionLigne;

    integrale = constrain(
        integrale + erreur * dt,
        -1000.0f,
        1000.0f
    );

    float derivee =
        premiereLecture
        ? 0
        : (erreur - erreurPrecedente) / dt;

    deriveeFiltree =
        0.3f * derivee +
        0.7f * deriveeFiltree;

    correctionPID = constrain(
        KP_LIGNE * erreur +
        KI_LIGNE * integrale +
        KD_LIGNE * deriveeFiltree,
        -SUIVI_CORRECTION_MAX,
        SUIVI_CORRECTION_MAX
    );

    erreurPrecedente = erreur;

    dernierPID = maintenant;

    premiereLecture = false;
}

void lireCapteurs() {
    if (!lyneConnecte) {
        return;
    }

    for (int i = 0; i < NB_IR; i++) {
        valeurs[i] = ss.analogRead(i);
    }
}

int captNormalise(int i) {
    if (i < 0 || i >= NB_IR) {
        return 0;
    }

    return (int)constrain(
        noirCapteur[i],
        0.0f,
        1000.0f
    );
}

void distanceTask(unsigned long ct) {
    if (etat == CALIBRATION ||
        etat == VIRAGE ||
        etat == DEMI_TOUR) {

        return;
    }

    static unsigned long lastTime = 0;

    if (ct - lastTime < PERIODE_ULTRASON_MS) {
        return;
    }

    lastTime = ct;

    float d = ultrason.distanceCm();

    if (!isfinite(d) ||
        d <= 0 ||
        d >= 400) {

        distanceCm = 400.0f;
    }
    else {
        distanceCm = d;
    }

    compteurUltrason++;
}

void afficherDiagnostic(unsigned long ct) {
    if (!DEBUG) {
        return;
    }

    static unsigned long lastTime = 0;

    if (ct - lastTime < 500) {
        return;
    }

    lastTime = ct;

    Serial.print("Distance : ");
    Serial.print(distanceCm);

    Serial.print(" | IR : ");

    for (int i = 0; i < NB_IR; i++) {
        Serial.print((int)noirCapteur[i]);

        if (i < NB_IR - 1) {
            Serial.print(" | ");
        }
    }

    Serial.print(" | Position : ");
    Serial.print(positionLigne);

    Serial.print(" | Ligne : ");

    Serial.println(
        ligneDetectee
        ? "OUI"
        : "NON"
    );
}

// Telemetrie et checkpoints

unsigned long chrono() {
    if (chronoActif) {
        return millis() - chronoDebut;
    }

    return chronoFinal;
}

void envoyerTelemetrie(
    bool parSeconde,
    bool avecEtat,
    int numCp
) {
    StaticJsonDocument<384> doc;

    doc["ts"] = millis();
    doc["chrono"] = chrono();

    if (parSeconde) {
        doc["gz"] = gyro.getAngleZ();

        JsonObject pwm =
            doc.createNestedObject("pwm");

        pwm["l"] = pwmGauche;
        pwm["r"] = pwmDroite;

        JsonArray capt =
            doc.createNestedArray("capt");

        for (int i = 0; i < NB_IR; i++) {
            capt.add(captNormalise(i));
        }

        doc["dist"] =
            round(distanceCm * 10.0f) / 10.0f;
    }

    if (avecEtat) {
        doc["etat"] = (int)etat;
    }

    if (numCp > 0) {
        doc["cp"] = numCp;
    }

    serializeJson(doc, Serial);
    Serial.println();

    serializeJson(doc, Serial1);
    Serial1.println();
}

void telemetrieTask(unsigned long ct) {
    static unsigned long lastTime = 0;

    if (ct - lastTime < PERIODE_TELEMETRIE_MS) {
        return;
    }

    lastTime = ct;

    envoyerTelemetrie(true, false, 0);
}

void checkpoint(int numero) {
    if (numero <= cp ||
        numero < 1 ||
        numero > 6) {

        return;
    }

    cp = numero;

    envoyerTelemetrie(false, false, numero);

    String message = "Checkpoint valide : ";

    message += (char)('A' + numero - 1);

    envoyerLignePorts(message);

    afficherSecteurs();
}

// Moteurs et encodeurs

void configurerEncodeurs() {
    attachInterrupt(
        encoderRight.getIntNum(),
        isrEncodeurDroit,
        RISING
    );

    attachInterrupt(
        encoderLeft.getIntNum(),
        isrEncodeurGauche,
        RISING
    );

    encoderRight.setPulse(PULSE);
    encoderLeft.setPulse(PULSE);

    encoderRight.setRatio(RATIO);
    encoderLeft.setRatio(RATIO);

    encoderRight.setPosPid(1.8, 0, 1.2);
    encoderLeft.setPosPid(1.8, 0, 1.2);

    encoderRight.setSpeedPid(0.18, 0, 0);
    encoderLeft.setSpeedPid(0.18, 0, 0);

    TCCR1A = _BV(WGM10);

    TCCR1B =
        _BV(CS11) |
        _BV(WGM12);

    TCCR2A =
        _BV(WGM21) |
        _BV(WGM20);

    TCCR2B = _BV(CS21);
}

void isrEncodeurDroit() {
    if (digitalRead(
        encoderRight.getPortB()
    ) == 0) {

        encoderRight.pulsePosMinus();
    }
    else {
        encoderRight.pulsePosPlus();
    }
}

void isrEncodeurGauche() {
    if (digitalRead(
        encoderLeft.getPortB()
    ) == 0) {

        encoderLeft.pulsePosMinus();
    }
    else {
        encoderLeft.pulsePosPlus();
    }
}

int vitesseSuivi() {
    return constrain(
        vitesseCroisiere,
        VITESSE_SUIVI_MIN,
        VITESSE_SUIVI_MAX
    );
}

int limiteRoue() {
    int l = vitesseSuivi() + 45;

    return l > SUIVI_VITESSE_MAX
        ? l
        : SUIVI_VITESSE_MAX;
}

void commanderMoteurs(
    int vitesseGauche,
    int vitesseDroite
) {
    pwmGauche = constrain(
        vitesseGauche,
        0,
        limiteRoue()
    );

    pwmDroite = constrain(
        vitesseDroite,
        0,
        limiteRoue()
    );

    encoderLeft.setMotorPwm(pwmGauche);

    encoderRight.setMotorPwm(-pwmDroite);
}

void moteursManuel(
    int vitesseGauche,
    int vitesseDroite
) {
    pwmGauche = constrain(
        vitesseGauche,
        -255,
        255
    );

    pwmDroite = constrain(
        vitesseDroite,
        -255,
        255
    );

    encoderLeft.setMotorPwm(pwmGauche);

    encoderRight.setMotorPwm(-pwmDroite);
}

void arreterMoteurs() {
    pwmGauche = 0;
    pwmDroite = 0;

    encoderLeft.setMotorPwm(0);
    encoderRight.setMotorPwm(0);
}

void pivoterDroite(int vitesse) {
    pwmGauche = vitesse;
    pwmDroite = -vitesse;

    encoderLeft.setMotorPwm(vitesse);
    encoderRight.setMotorPwm(vitesse);
}

void pivoterGauche(int vitesse) {
    pwmGauche = -vitesse;
    pwmDroite = vitesse;

    encoderLeft.setMotorPwm(-vitesse);
    encoderRight.setMotorPwm(-vitesse);
}

void pivoter(bool droite, int vitesse) {
    if (droite) {
        pivoterDroite(vitesse);
    }
    else {
        pivoterGauche(vitesse);
    }
}

float ecartAngle(float a, float b) {
    float e = a - b;

    if (!isfinite(e)) {
        return 0;
    }

    while (e > 180.0f) {
        e -= 360.0f;
    }

    while (e < -180.0f) {
        e += 360.0f;
    }

    return e;
}

// Eclairage

void anneau(int r, int g, int b) {
    led.setColor(0, r, g, b);

    led.show();
}

void eteindreAnneau() {
    anneau(0, 0, 0);
}

void couleurRoue(
    byte pos,
    int &r,
    int &g,
    int &b
) {
    if (pos < 85) {
        r = 255 - pos * 3;
        g = pos * 3;
        b = 0;
    }
    else if (pos < 170) {
        pos -= 85;

        r = 0;
        g = 255 - pos * 3;
        b = pos * 3;
    }
    else {
        pos -= 170;

        r = pos * 3;
        g = 0;
        b = 255 - pos * 3;
    }
}

void arcEnCiel(unsigned long ct) {
    static unsigned long lastTime = 0;
    static byte decalage = 0;

    if (ct - lastTime < 30) {
        return;
    }

    lastTime = ct;

    decalage += 4;

    for (int i = 1; i <= LEDNUM; i++) {
        int r, g, b;

        couleurRoue(
            (byte)(
                i * 256 /
                LEDNUM +
                decalage
            ),
            r,
            g,
            b
        );

        led.setColor(
            i,
            r / 4,
            g / 4,
            b / 4
        );
    }

    led.show();
}

void afficherSecteurs() {
    const int* secAvancement =
        AVANT_POUR_AVANCEMENT
        ? MOITIE_AVANT
        : MOITIE_ARRIERE;

    const int* secColis =
        AVANT_POUR_AVANCEMENT
        ? MOITIE_ARRIERE
        : MOITIE_AVANT;

    for (int i = 0; i < 6; i++) {
        if (i < cp) {
            led.setColor(
                secAvancement[i],
                50,
                0,
                50
            );
        }
        else {
            led.setColor(
                secAvancement[i],
                0,
                0,
                0
            );
        }

        if (colisDepose) {
            led.setColor(
                secColis[i],
                0,
                255,
                0
            );
        }
        else if (colisPossede) {
            led.setColor(
                secColis[i],
                255,
                80,
                0
            );
        }
        else {
            led.setColor(
                secColis[i],
                0,
                0,
                0
            );
        }
    }

    if (finAlerteA != 0 &&
        (long)(finAlerteA - millis()) > 0) {

        led.setColor(2, 255, 0, 0);
        led.setColor(9, 255, 0, 0);
    }

    led.show();
}

void ledTask(unsigned long ct) {
    if (etat < RECHERCHE_LIGNE ||
        etat > STATIONNEMENT) {

        return;
    }

    static unsigned long lastTime = 0;

    if (ct - lastTime < 100) {
        return;
    }

    lastTime = ct;

    afficherSecteurs();
}

void klaxon() {
    analogWrite(BUZZER_PIN, 127);

    finKlaxon = millis() + DUREE_KLAXON_MS;
}

void klaxonTask(unsigned long ct) {
    if (finKlaxon != 0 &&
        (long)(ct - finKlaxon) >= 0) {

        analogWrite(BUZZER_PIN, 0);

        finKlaxon = 0;
    }
}

// Communication USB et Bluetooth

void lireCommandes() {
    static uint8_t tamponUSB[64];
    static uint8_t longueurUSB = 0;
    static unsigned long dernierUSB = 0;

    lirePort(
        Serial,
        tamponUSB,
        longueurUSB,
        dernierUSB
    );

    static uint8_t tamponBLE[64];
    static uint8_t longueurBLE = 0;
    static unsigned long dernierBLE = 0;

    lirePort(
        Serial1,
        tamponBLE,
        longueurBLE,
        dernierBLE
    );
}

void lirePort(
    Stream &port,
    uint8_t *tampon,
    uint8_t &longueur,
    unsigned long &dernierOctet
  ) {
    if (longueur &&
        millis() - dernierOctet > 1000UL) {

        longueur = 0;
    }

    while (port.available() > 0) {
        uint8_t octet =
            (uint8_t)port.read();

        dernierOctet = millis();

        if (octet == '\r' ||
            octet == '\n') {

            if (!longueur) {
                continue;
            }

            uint8_t debut = 0;
            uint8_t fin = longueur;

            if (longueur >= 4 &&
                tampon[0] == 0xFF &&
                tampon[1] == 0x55) {

                uint8_t crc = 0;

                for (uint8_t i = 0;
                     i < longueur - 1;
                     i++) {

                    crc ^= tampon[i];
                }

                if (crc != tampon[longueur - 1]) {
                    longueur = 0;
                    continue;
                }

                debut = 2;
                fin = longueur - 1;
            }

            String commande;

            for (uint8_t i = debut;
                 i < fin;
                 i++) {

                commande += (char)tampon[i];
            }

            longueur = 0;

            commande.trim();

            if (commande.length()) {
                currentTime = millis();

                traiterCommande(commande);
            }
        }
        else if (longueur < 64) {
            tampon[longueur++] = octet;
        }
        else {
            longueur = 0;

            Serial.println("Commande trop longue");
        }
    }
}

void traiterCommande(String commande) {
    String c = commande;

    c.toLowerCase();

    if (c == "w" ||
        c == "a" ||
        c == "s" ||
        c == "d" ||
        c == "t") {

        cmdDeplacement(c, commande);
    }
    else if (c == "e") {
        cmdKlaxon(commande);
    }
    else if (c.startsWith("l,")) {
        cmdLumiere(commande);
    }
    else if (c.startsWith("p,")) {
        cmdVitesse(commande);
    }
    else if (c == "c") {
        cmdCalibration(commande);
    }
    else if (c == "go") {
        cmdGo(commande);
    }
    else if (c == "stop") {
        cmdStop(commande);
    }
    else if (c == "man") {
        cmdManuel(commande);
    }
    else if (c == "pause") {
        changerEtat(MANUEL);
    }
    else if (c == "continuer" ||
             c == "ligne") {

        if (!estCalibre) {
            envoyerLignePorts("Calibration requise");

            return;
        }

        changerEtat(SUIVI_LIGNE);
    }
    else {
        envoyerLignePorts(
            "Commande inconnue : " + commande
        );
    }
}

void repondre(String commande) {
    envoyerLignePorts(
        "Commande recue : " + commande
    );
}

void cmdDeplacement(
    String c,
    String commande
    ) {

    if (cp == 6) {
    arreterMoteurs();
    return;
    }

    if (etat != MANUEL) {
        return;
    }

    if (entreeEtat) {
        etatManuel(millis());
    }

    derniereCommandeManuelle = millis();

    int v = vitesseCroisiere;

    int vTourne =
        v / 2 > 50
        ? v / 2
        : 50;

    if (c == "w") {
        if (distanceCm <= DIST_ARRIVEE_CM) {
            bool avance =
                pwmGauche > 0 &&
                pwmDroite > 0;

            arreterMoteurs();

            if (avance &&
                mouvementManuelEffectue &&
                cp == 5 &&
                colisDepose &&
                distanceCm > 0) {

                checkpoint(6);

                klaxon();

                envoyerLignePorts(
                    "Checkpoint F valide"
                );

                envoyerLignePorts(
                    "Envoyez STOP"
                );
            }

            mouvementManuelEffectue = false;

            return;
        }

        moteursManuel(v, v);

        mouvementManuelEffectue = true;
    }
    else if (c == "s") {
        moteursManuel(-v, -v);

        mouvementManuelEffectue = false;
    }
    else if (c == "a") {
        pivoterGauche(vTourne);

        mouvementManuelEffectue = false;
    }
    else if (c == "d") {
        pivoterDroite(vTourne);

        mouvementManuelEffectue = false;
    }
    else {
        arreterMoteurs();

        mouvementManuelEffectue = false;
    }
}

void cmdKlaxon(String commande) {
    repondre(commande);

    klaxon();
}

void cmdLumiere(String commande) {
    repondre(commande);

    int a, b, c, d;

    int n = sscanf(
        commande.c_str() + 2,
        "%d,%d,%d,%d",
        &a,
        &b,
        &c,
        &d
    );

    if (n == 3) {
        anneau(
            constrain(a, 0, 255),
            constrain(b, 0, 255),
            constrain(c, 0, 255)
        );
    }
    else if (n == 4 &&
             a >= 1 &&
             a <= LEDNUM) {

        led.setColor(
            a,
            constrain(b, 0, 255),
            constrain(c, 0, 255),
            constrain(d, 0, 255)
        );

        led.show();
    }
    else {
        envoyerLignePorts(
            "Format : l,r,g,b ou l,i,r,g,b"
        );
    }
}

void cmdVitesse(String commande) {
    repondre(commande);

    vitesseCroisiere = constrain(
        (int)commande.substring(2).toInt(),
        50,
        255
    );

    envoyerLignePorts(
        "Vitesse : " +
        String(vitesseCroisiere)
    );
}

void cmdManuel(String commande) {
    repondre(commande);

    changerEtat(MANUEL);
}

void cmdCalibration(String commande) {
    repondre(commande);

    if (missionActive) {
        envoyerLignePorts(
            "Envoyez STOP avant calibration"
        );

        return;
    }

    changerEtat(CALIBRATION);
}

void cmdGo(String commande) {
    repondre(commande);

    if (!estCalibre) {
        envoyerLignePorts(
            "Calibration requise : envoyez C"
        );

        return;
    }

    bool libre =
        etat == ATTENTE ||
        etat == TERMINE ||
        etat == MANUEL;

    if (!libre || missionActive) {
        envoyerLignePorts(
            "Mission en cours : envoyez STOP"
        );

        return;
    }

    cp = 0;
    nbT = 0;

    ignorerJusqua = 0;

    intersectionVerrouillee = false;

    noirGaucheT = 0;
    noirDroiteT = 0;
    debutSortieT = 0;

    colisPossede = false;
    colisDepose = false;

    demiTourApresColis = false;

    mouvementManuelEffectue = false;

    integraleDroit = 0;

    confirmationParking = 0;
    debutParking = 0;

    finAlerteA = 0;

    chronoActif = false;
    chronoFinal = 0;

    missionActive = true;

    changerEtat(DEMARRAGE);
}

void cmdStop(String commande) {
    repondre(commande);

    arreterMoteurs();

    if (chronoActif) {
        chronoFinal = millis() - chronoDebut;
        chronoActif = false;
    }

    missionActive = false;

    analogWrite(BUZZER_PIN, 0);
    finKlaxon = 0;

    changerEtat(TERMINE);
}