/**
 * @file final_a25.ino
 * @author your name (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2025-12-11
 * @copyright Copyright (c) 2025
 */
/**
 * @details
 *  Projet de l'examen final
 *  Le robot doit être capable de lire des codes à carrés à partir du capteur de lignes.
 *  En fonction du code lu, le robot doit effectuer différentes actions.
 *
 *  Le codes à carrés sont formés de 5 positions (une par capteur) pouvant être noires ou blanches.
 *  Chaque carré a 16 mm de longueur de côté.
 *  Chaque carré peut donc être représenté par un nombre binaire de 5 bits.
 *  Le capteur de gauche représente le bit le plus significatif.
 *  Chaque nombre binaire est séparé par une bande blanche donc 0b00000.
 *
 *  Les codes suivants sont utilisés :
 *    - 0b01010 : Démarrage de la lecture des codes
 *    - 0b10101 : Fin de la lecture des codes
 *    - 0b00000 : Code de séparation (ne fait rien)
 *
 */
// AJOUT : les commentaires ci-dessus sont inverses par rapport aux constantes.
// Cette revision suit les constantes originales et l'ancien enonce (21 puis 10).

#include <Arduino.h>
#include <MeAuriga.h>
#include <Adafruit_seesaw.h>
// ========== DEBUT AJOUT : lecture atomique des encodeurs ==========
#include <util/atomic.h>
#include <math.h>
// ========== FIN AJOUT ==========

#define MAX_VALUE 32
int message[MAX_VALUE];
int messageIndex = 0;  // nombre d'entrees actuellement stockees

struct Capteur {
  int valeurMin = 1023;
  int valeurMax = 0;
  int valeurLue = 512;
  // MODIFICATION : ancien code : int seuilNormalise = 900;
  int seuilNormalise = 700;
  int valeurNormalisee = 500;
  bool surLigne = false;
};
#define LED_PIN 44
#define NB_LED 12
#define NB_IR 5
unsigned long currentTime = 0;
MeRGBLed led(0, NB_LED);
MeGyro gyro(0, 0x69);
Capteur capteurs[NB_IR];
Adafruit_seesaw ss;

// ========== DEBUT AJOUT : declarations globales ==========
MeUltrasonicSensor ultra(PORT_10); // verifier le port physique

enum MissionState { INACTIF, MESURE, FIN_MESURE };
MissionState mission = INACTIF;
bool modeAuto = true;
bool capteursPrets = false;
unsigned long debutEtat = 0;
unsigned long dernierClignotement = 0;
bool blinkState = false;
bool clignotementManuel = false;
unsigned long intervalleClignotement = 500;
const float PULSE = 9.0f;
const float RATIO = 39.267f;
const float CIRC_WHEEL = 20.26f; // cm, valeur du labo 3 a verifier
long positionInitiale = 0;
float distanceMesuree = 0;
float angleInitial = 0;
float anglePrecedent = 0;
float angleCumule = 0;
bool acquisitionMessage = false;
bool separateurVu = false;
bool lectureMessageActive = false;
// Prototypes des fonctions appelees avant leur definition.
int convertirCodeCapteur(Capteur* capteurs);
void parseData(String& receivedData);
void gererCommande(const String& cmd);
void changerEtat(MissionState nouvelEtat);
// ========== FIN AJOUT ==========

#pragma region HIDDEN MESSAGE SYSTEM
// CODE ORIGINAL : donnees conservees, meme si certains octets sont incoherents.
const uint8_t encodedWords[] PROGMEM = {
  0x69, 0x60, 0x71, 0x60, 0x6D, 0x20, 0x67, 0x64, 0x6E, 0x6E, 0x61,
  0x67, 0x68, 0x71, 0x60,
  0x79, 0x69, 0x75,
  0x75, 0x6A,
  0x6C, 0x60, 0x75,
  0x63, 0x69, 0x77, 0x68
};
const int wordLengths[] = {11, 4, 3, 2, 3, 4};
const int wordOffsets[] = {0, 11, 15, 18, 20, 23};
const int CODE_START = 0b10101;  // 21
const int CODE_END = 0b01010;    // 10
String generatePassword() {
  return String(CODE_START) + String(CODE_END);
}
String decodeWord(int code) {
  if (code < 1 || code > 7 || code == 2) return "";
  int idx = (code == 1) ? 0 : (code == 3) ? 1 : (code == 4) ? 2 :
            (code == 5) ? 3 : (code == 6) ? 4 : 5;
  String result = "";
  for (int i = 0; i < wordLengths[idx]; i++) {
    result += (char)(pgm_read_byte(encodedWords + wordOffsets[idx] + i) + 5);
  }
  return result;
}
void displayMessage(const String& password) {
  if (password != generatePassword()) {
    Serial.println(F("Mot de passe incorrect"));
    return;
  }
  Serial.println(F("Message décodé:"));
  int codesToDisplay[] = {1, 3, 4, 5, 1, 6, 4, 7};
  for (int i = 0; i < 8; i++) {
    Serial.print(decodeWord(codesToDisplay[i]));
    if (i < 7) Serial.print(" ");
  }
  Serial.println();
}
#pragma endregion

#pragma region ENCODERS
// CODE ORIGINAL : aucun deplacement motorise.
MeEncoderOnBoard Encoder_1(SLOT1);  // Roue de droite
MeEncoderOnBoard Encoder_2(SLOT2);  // Roue de gauche
void isr_process_encoder1(void) {
  if (digitalRead(Encoder_1.getPortB()) == 0) {
    Encoder_1.pulsePosMinus();
  } else {
    Encoder_1.pulsePosPlus();
  }
}
void isr_process_encoder2(void) {
  if (digitalRead(Encoder_2.getPortB()) == 0) {
    Encoder_2.pulsePosMinus();
  } else {
    Encoder_2.pulsePosPlus();
  }
}
void encodersInit() {
  attachInterrupt(Encoder_1.getIntNum(), isr_process_encoder1, RISING);
  attachInterrupt(Encoder_2.getIntNum(), isr_process_encoder2, RISING);
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
  Encoder_1.setPulse(9);
  Encoder_2.setPulse(9);
  Encoder_1.setRatio(39.267);
  Encoder_2.setRatio(39.267);
  Encoder_1.setPosPid(1.8, 0, 1.2);
  Encoder_2.setPosPid(1.8, 0, 1.2);
  Encoder_1.setSpeedPid(0.18, 0, 0);
  Encoder_2.setSpeedPid(0.18, 0, 0);
}
#pragma endregion

#pragma region TÂCHES
void lineTrackerTask(unsigned long ct) {
  static unsigned long previousTime = 0;
  const unsigned long rate = 50;  // 20 Hz
  if (ct - previousTime < rate) return;
  previousTime = ct;
  // ========== DEBUT AJOUT : verifier la calibration ==========
  bool tousCalibres = true;
  // ========== FIN AJOUT ==========
  for (int i = 0; i < NB_IR; i++) {
    Capteur& capteur = capteurs[i];
    int valeurLue = ss.analogRead(i);
    if (valeurLue < capteur.valeurMin) capteur.valeurMin = valeurLue;
    if (valeurLue > capteur.valeurMax) capteur.valeurMax = valeurLue;
    capteur.valeurLue = valeurLue;
    // ========== DEBUT AJOUT : plage minimale ajustable ==========
    if (capteur.valeurMax - capteur.valeurMin < 50) tousCalibres = false;
    // ========== FIN AJOUT ==========
    if (capteur.valeurMax > capteur.valeurMin) {
      capteur.valeurNormalisee = ((valeurLue - capteur.valeurMin) * 1.0) / (capteur.valeurMax - capteur.valeurMin) * 1000.0;
      // MODIFICATION : ancien seuil brut incompatible avec la valeur normalisee.
      // capteur.seuilNormalise = (capteur.valeurMax - capteur.valeurMin) * 0.7 + capteur.valeurMin;
      // Le seuil normalise 700 est maintenant fixe ou modifiable par !!SEUIL.
      capteur.surLigne = (capteur.valeurNormalisee > capteur.seuilNormalise);
    } else {
      capteur.valeurNormalisee = 0;
      // AJOUT : eviter de conserver un ancien etat.
      capteur.surLigne = false;
    }
  }
  // AJOUT : autoriser les transitions uniquement apres calibration.
  capteursPrets = tousCalibres;
}
void serialPrintTask(unsigned long ct) {
  static unsigned long previousTime = 0;
  const unsigned long rate = 500;  // 2 Hz
  if (ct - previousTime < rate) return;
  previousTime = ct;
  // ========== DEBUT MODIFICATION : ancien affichage conserve ==========
  /*
  for (int i = 0; i < NB_IR; i++) {
    Serial.print("IR");
    Serial.print(i);
    Serial.print(":");
    Serial.print(capteurs[i].valeurNormalisee);
    Serial.print(",");
  }
  Serial.println();
  */
  // Nouvel affichage demande par l'ancien enonce. !!IR affiche les details.
  if (modeAuto && capteursPrets) Serial.println(convertirCodeCapteur(capteurs));
  // ========== FIN MODIFICATION ==========
}
#pragma endregion

#pragma region HELPERS
// CODE ORIGINAL
void resetMessageBuffer() {
  for (int i = 0; i < MAX_VALUE; i++) message[i] = 0;
  messageIndex = 0;
}
bool pushCode(int code) {
  if (messageIndex >= MAX_VALUE) return false;
  message[messageIndex++] = code;
  return true;
}
int convertirCodeCapteur(Capteur* capteurs) {
  int code = 0;
  for (int i = 0; i < NB_IR; i++) {
    code <<= 1;
    if (!capteurs[i].surLigne) {
      code |= 1;
    }
  }
  return code;
}
#pragma endregion

// ========== DEBUT AJOUT : fonctions de mesure ==========
#pragma region MESURES ENCODEURS
// DEBUT AJOUT FONCTION : lireEncodeur()
long lireEncodeur(MeEncoderOnBoard& encodeur) {
  long position;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { position = encodeur.getPulsePos(); }
  return position;
}
// FIN AJOUT FONCTION : lireEncodeur()

// DEBUT AJOUT FONCTION : afficherEncodeurs()
void afficherEncodeurs() {
  Serial.print(F("Encodeur droit : "));
  Serial.println(lireEncodeur(Encoder_1));
  Serial.print(F("Encodeur gauche : "));
  Serial.println(lireEncodeur(Encoder_2));
}
// FIN AJOUT FONCTION : afficherEncodeurs()

// DEBUT AJOUT FONCTION : debuterMesure()
void debuterMesure() {
  positionInitiale = lireEncodeur(Encoder_2);
  distanceMesuree = 0;
}
// FIN AJOUT FONCTION : debuterMesure()

// DEBUT AJOUT FONCTION : distanceParcourue()
float distanceParcourue() {
  long difference = labs(lireEncodeur(Encoder_2) - positionInitiale);
  return difference * CIRC_WHEEL / (PULSE * RATIO);
}
// FIN AJOUT FONCTION : distanceParcourue()

// DEBUT AJOUT FONCTION : terminerMesure()
void terminerMesure() {
  distanceMesuree = distanceParcourue();
  Serial.print(F("dist:"));
  Serial.println(distanceMesuree, 2);
}
// FIN AJOUT FONCTION : terminerMesure()

#pragma endregion
// ========== FIN AJOUT ==========

// ========== DEBUT AJOUT : outils IR et codes ==========
#pragma region CAPTEURS IR
// DEBUT AJOUT FONCTION : resetCalibration()
void resetCalibration() {
  capteursPrets = false;
  for (int i = 0; i < NB_IR; i++) {
    capteurs[i].valeurMin = 1023;
    capteurs[i].valeurMax = 0;
    capteurs[i].valeurNormalisee = 0;
    capteurs[i].surLigne = false;
  }
  Serial.println(F("Calibration reinitialisee"));
}
// FIN AJOUT FONCTION : resetCalibration()

// DEBUT AJOUT FONCTION : modifierSeuil()
void modifierSeuil(int seuil) {
  if (seuil < 0 || seuil > 1000) { Serial.println(F("Seuil invalide")); return; }
  for (int i = 0; i < NB_IR; i++) capteurs[i].seuilNormalise = seuil;
  Serial.print(F("Nouveau seuil : ")); Serial.println(seuil);
}
// FIN AJOUT FONCTION : modifierSeuil()

// DEBUT AJOUT FONCTION : afficherCapteurs()
void afficherCapteurs() {
  for (int i = 0; i < NB_IR; i++) {
    Serial.print(F("IR")); Serial.print(i);
    Serial.print(F(" | Brut:")); Serial.print(capteurs[i].valeurLue);
    Serial.print(F(" | Min:")); Serial.print(capteurs[i].valeurMin);
    Serial.print(F(" | Max:")); Serial.print(capteurs[i].valeurMax);
    Serial.print(F(" | Normalise:")); Serial.print(capteurs[i].valeurNormalisee);
    Serial.print(F(" | Seuil:")); Serial.print(capteurs[i].seuilNormalise);
    Serial.print(F(" | Bit:")); Serial.println(!capteurs[i].surLigne);
  }
  Serial.println(capteursPrets ? F("Calibration OK") : F("Calibration incomplete"));
}
// FIN AJOUT FONCTION : afficherCapteurs()

// DEBUT AJOUT FONCTION : afficherBinaire()
void afficherBinaire(int code) {
  for (int i = NB_IR - 1; i >= 0; i--) Serial.print((code >> i) & 1);
}
// FIN AJOUT FONCTION : afficherBinaire()

// DEBUT AJOUT FONCTION : afficherCode()
void afficherCode() {
  if (!capteursPrets) { Serial.println(F("Calibration incomplete")); return; }
  int code = convertirCodeCapteur(capteurs);
  Serial.print(F("Binaire : ")); afficherBinaire(code);
  Serial.print(F(" | Decimal : ")); Serial.println(code);
}
// FIN AJOUT FONCTION : afficherCode()

#pragma endregion
// ========== FIN AJOUT ==========

// ========== DEBUT AJOUT : stockage et lecture avec separateur ==========
#pragma region TABLEAU MESSAGE
// DEBUT AJOUT FONCTION : ajouterCode()
void ajouterCode(int code) {
  if (code < 0 || code > 31) { Serial.println(F("Code invalide")); return; }
  if (pushCode(code)) { Serial.print(F("Code ajoute : ")); Serial.println(code); }
  else Serial.println(F("Tableau plein"));
}
// FIN AJOUT FONCTION : ajouterCode()

// DEBUT AJOUT FONCTION : afficherTableau()
void afficherTableau() {
  Serial.print(F("Message : "));
  for (int i = 0; i < messageIndex; i++) { Serial.print(message[i]); Serial.print(' '); }
  Serial.println();
  Serial.print(F("Nombre de codes : ")); Serial.println(messageIndex);
}
// FIN AJOUT FONCTION : afficherTableau()

// DEBUT AJOUT FONCTION : decoderTableau()
void decoderTableau() {
  for (int i = 0; i < messageIndex; i++) {
    String mot = decodeWord(message[i]);
    if (mot.length() == 0) { Serial.print('['); Serial.print(message[i]); Serial.print(']'); }
    else Serial.print(mot);
    Serial.print(' ');
  }
  Serial.println();
}
// FIN AJOUT FONCTION : decoderTableau()

// Exercice supplementaire : attendre 21, separer les codes par 0, finir avec 10.
// DEBUT AJOUT FONCTION : lectureMessageTask()
void lectureMessageTask() {
  if (!acquisitionMessage || !capteursPrets) return;
  int code = convertirCodeCapteur(capteurs);
  if (!lectureMessageActive) {
    if (code == CODE_START) {
      resetMessageBuffer();
      lectureMessageActive = true;
      separateurVu = false;
      Serial.println(F("Debut du message"));
    }
    return;
  }
  if (code == 0) { separateurVu = true; return; }
  if (!separateurVu) return;
  separateurVu = false;
  if (code == CODE_END) {
    lectureMessageActive = false;
    acquisitionMessage = false;
    afficherTableau();
  } else if (code != CODE_START) ajouterCode(code);
}
// FIN AJOUT FONCTION : lectureMessageTask()

#pragma endregion
// ========== FIN AJOUT ==========

// ========== DEBUT AJOUT : ultrason ==========
#pragma region ULTRASON
// DEBUT AJOUT FONCTION : lireUltrason()
float lireUltrason() { return ultra.distanceCm(); }
// FIN AJOUT FONCTION : lireUltrason()

// DEBUT AJOUT FONCTION : afficherUltrason()
void afficherUltrason() {
  Serial.print(F("Ultrason : ")); Serial.print(lireUltrason()); Serial.println(F(" cm"));
}
// FIN AJOUT FONCTION : afficherUltrason()

// DEBUT AJOUT FONCTION : obstacleDetecte()
bool obstacleDetecte(float seuil) {
  float distance = lireUltrason();
  return distance > 0 && distance < seuil;
}
// FIN AJOUT FONCTION : obstacleDetecte()

// DEBUT AJOUT FONCTION : testerObstacle()
void testerObstacle(float seuil) {
  float distance = lireUltrason();
  Serial.print(F("Distance : ")); Serial.println(distance);
  if (distance <= 0) Serial.println(F("Mesure non valide"));
  else if (distance < seuil) Serial.println(F("Obstacle detecte"));
  else Serial.println(F("Aucun obstacle dans le seuil"));
}
// FIN AJOUT FONCTION : testerObstacle()

#pragma endregion
// ========== FIN AJOUT ==========

// ========== DEBUT AJOUT : gyroscope ==========
#pragma region GYROSCOPE
// DEBUT AJOUT FONCTION : afficherAngles()
void afficherAngles() {
  Serial.print(F("Angle X : ")); Serial.println(gyro.getAngleX());
  Serial.print(F("Angle Y : ")); Serial.println(gyro.getAngleY());
  Serial.print(F("Angle Z : ")); Serial.println(gyro.getAngleZ());
}
// FIN AJOUT FONCTION : afficherAngles()

// DEBUT AJOUT FONCTION : ecartAngle()
float ecartAngle(float actuel, float initial) {
  float difference = actuel - initial;
  while (difference > 180.0f) difference -= 360.0f;
  while (difference < -180.0f) difference += 360.0f;
  return difference;
}
// FIN AJOUT FONCTION : ecartAngle()

// DEBUT AJOUT FONCTION : resetAngle()
void resetAngle() {
  angleInitial = gyro.getAngleZ();
  anglePrecedent = angleInitial;
  angleCumule = 0;
  Serial.println(F("Angle initial memorise"));
}
// FIN AJOUT FONCTION : resetAngle()

// DEBUT AJOUT FONCTION : afficherEcartAngle()
void afficherEcartAngle() {
  Serial.print(F("Ecart angulaire : ")); Serial.println(ecartAngle(gyro.getAngleZ(), angleInitial));
}
// FIN AJOUT FONCTION : afficherEcartAngle()

// DEBUT AJOUT FONCTION : gyroTask()
void gyroTask(unsigned long ct) {
  static unsigned long previousTime = 0;
  if (ct - previousTime < 20) return;
  previousTime = ct;
  gyro.update();
  float actuel = gyro.getAngleZ();
  angleCumule += ecartAngle(actuel, anglePrecedent);
  anglePrecedent = actuel;
}
// FIN AJOUT FONCTION : gyroTask()

#pragma endregion
// ========== FIN AJOUT ==========

// ========== DEBUT AJOUT : LED ==========
#pragma region LED
// DEBUT AJOUT FONCTION : afficherCouleur()
void afficherCouleur(int r, int g, int b) { led.setColor(0, r, g, b); led.show(); }
// FIN AJOUT FONCTION : afficherCouleur()

// DEBUT AJOUT FONCTION : eteindreLeds()
void eteindreLeds() { afficherCouleur(0, 0, 0); }
// FIN AJOUT FONCTION : eteindreLeds()

// DEBUT AJOUT FONCTION : allumerLed()
void allumerLed(int numero) {
  if (numero < 1 || numero > NB_LED) { Serial.println(F("Numero LED invalide")); return; }
  led.setColor(0, 0, 0, 0);
  led.setColor(numero, 0, 255, 0);
  led.show();
}
// FIN AJOUT FONCTION : allumerLed()

// DEBUT AJOUT FONCTION : ledInactif()
void ledInactif() {
  led.setColor(0, 0, 0, 0);
  led.setColor(6, 255, 255, 0);
  led.setColor(12, 255, 255, 0);
  for (int i = 0; i < NB_IR; i++) {
    if (!capteurs[i].surLigne) led.setColor(7 + i, 0, 255, 0);
    else led.setColor(7 + i, 255, 0, 0);
  }
  led.show();
}
// FIN AJOUT FONCTION : ledInactif()

// DEBUT AJOUT FONCTION : clignoter()
void clignoter(unsigned long ct, unsigned long intervalle,
               int r1, int g1, int b1, int r2, int g2, int b2) {
  if (ct - dernierClignotement < intervalle) return;
  dernierClignotement = ct;
  blinkState = !blinkState;
  if (blinkState) afficherCouleur(r1, g1, b1);
  else afficherCouleur(r2, g2, b2);
}
// FIN AJOUT FONCTION : clignoter()

// DEBUT AJOUT FONCTION : ledMesure()
void ledMesure(unsigned long ct) { clignoter(ct, 500, 0, 255, 0, 255, 0, 0); }
// FIN AJOUT FONCTION : ledMesure()

// DEBUT AJOUT FONCTION : ledFinMesure()
void ledFinMesure(unsigned long ct) { clignoter(ct, 250, 255, 255, 255, 0, 0, 255); }
// FIN AJOUT FONCTION : ledFinMesure()

// DEBUT AJOUT FONCTION : ledManuelTask()
void ledManuelTask(unsigned long ct) {
  if (!modeAuto && clignotementManuel)
    clignoter(ct, intervalleClignotement, 255, 0, 0, 0, 255, 0);
}
// FIN AJOUT FONCTION : ledManuelTask()

#pragma endregion
// ========== FIN AJOUT ==========

// ========== DEBUT AJOUT : machine a etats de l'ancien examen ==========
#pragma region MACHINE A ETATS
// DEBUT AJOUT FONCTION : afficherEtat()
void afficherEtat() {
  Serial.print(F("Etat : "));
  switch (mission) {
    case INACTIF: Serial.println(F("INACTIF")); break;
    case MESURE: Serial.println(F("MESURE")); break;
    case FIN_MESURE: Serial.println(F("FIN_MESURE")); break;
  }
}
// FIN AJOUT FONCTION : afficherEtat()

// DEBUT AJOUT FONCTION : changerEtat()
void changerEtat(MissionState nouvelEtat) {
  mission = nouvelEtat;
  debutEtat = millis();
  dernierClignotement = debutEtat;
  blinkState = true;
  clignotementManuel = false;
  afficherEtat();
  switch (mission) {
    case INACTIF:
      if (capteursPrets) ledInactif(); else eteindreLeds();
      break;
    case MESURE:
      debuterMesure();
      afficherCouleur(0, 255, 0);
      break;
    case FIN_MESURE:
      terminerMesure();
      afficherCouleur(255, 255, 255);
      break;
  }
}
// FIN AJOUT FONCTION : changerEtat()

// DEBUT AJOUT FONCTION : missionTask()
void missionTask(unsigned long ct) {
  if (!modeAuto) return;
  if (mission == FIN_MESURE) {
    if (ct - debutEtat >= 5000) changerEtat(INACTIF);
    else ledFinMesure(ct);
    return;
  }
  if (mission == MESURE) ledMesure(ct);
  if (!capteursPrets) return;
  int code = convertirCodeCapteur(capteurs);
  switch (mission) {
    case INACTIF: {
      // Actualiser les LED seulement si le code change (ou apres une transition).
      static int ancienCode = -1;
      static unsigned long ancienDebut = 0;
      if (code != ancienCode || ancienDebut != debutEtat) {
        ledInactif(); ancienCode = code; ancienDebut = debutEtat;
      }
      if (code == CODE_START) changerEtat(MESURE);
      break;
    }
    case MESURE:
      if (code == CODE_END) changerEtat(FIN_MESURE);
      break;
    case FIN_MESURE: break;
  }
}
// FIN AJOUT FONCTION : missionTask()

#pragma endregion
// ========== FIN AJOUT ==========

#pragma region COMMUNICATION et COMMANDES
// CODE ORIGINAL
void serialEvent() {
  static String receivedData = "";
  if (!Serial.available()) return;
  receivedData = Serial.readStringUntil('\n');
  parseData(receivedData);
}
void parseData(String& receivedData) {
  bool isFromBLE = false;
  if (receivedData.length() >= 2) {
    // En-tete BLE original conserve, aucune connexion BLE programmee.
    if ((uint8_t)receivedData[0] == 0xFF && (uint8_t)receivedData[1] == 0x55) {
      receivedData.remove(0, 2);
      isFromBLE = true;
      gererCommande(receivedData);
    } else if (receivedData.startsWith("!!")) {
      receivedData.remove(0, 2);
      // AJOUT : enlever notamment le CR du moniteur serie.
      receivedData.trim();
      gererCommande(receivedData);
    } else {
      Serial.print(F("Données non reconnues : "));
      Serial.println(receivedData);
      return;
    }
  } else {
    Serial.print(F("Données trop courtes : "));
    Serial.println(receivedData);
    return;
  }
  // if (debugMode) {
  //   Serial.print(F("Reçu du "));
  //   Serial.print(isFromBLE ? F("BLE") : F("Moniteur Série"));
  //   Serial.print(" : ");
  //   Serial.println(receivedData);
  // }
}
// ========== DEBUT AJOUT : aide et validation des commandes ==========
// DEBUT AJOUT FONCTION : afficherCommandes()
void afficherCommandes() {
  Serial.println(F("===== COMMANDES (prefixe !!) ====="));
  Serial.println(F("HELP, AUTO, MANUEL, CODE, IR, CALIBRER, SEUIL,700"));
  Serial.println(F("ROUGE, VERT, BLEU, BLANC, ETEINDRE, LED,7, BITS, CLIGNOTER,250"));
  Serial.println(F("ULTRASON, OBSTACLE,20, ANGLE, ZERO_ANGLE, ECART_ANGLE, ANGLE_CUMULE"));
  Serial.println(F("ENCODEURS, ZERO_DISTANCE, DISTANCE, AJOUTER,15, ENREGISTRER"));
  Serial.println(F("TABLEAU, COMPTER, EFFACER, LIRE_MESSAGE, DECODE,3, DECODE_TABLEAU"));
  Serial.println(F("PASSWORD, MESSAGE,2110, ETAT, START, STOP, RESET"));
}
// FIN AJOUT FONCTION : afficherCommandes()

// DEBUT AJOUT FONCTION : activerModeManuel()
void activerModeManuel() {
  modeAuto = false;
  clignotementManuel = false;
  acquisitionMessage = false;
  lectureMessageActive = false;
}
// FIN AJOUT FONCTION : activerModeManuel()

// DEBUT AJOUT FONCTION : entierValide()
bool entierValide(const String& valeur) {
  if (valeur.length() == 0 || valeur.length() > 5) return false;
  for (unsigned int i = 0; i < valeur.length(); i++)
    if (valeur[i] < '0' || valeur[i] > '9') return false;
  return true;
}
// FIN AJOUT FONCTION : entierValide()

// ========== FIN AJOUT ==========
void gererCommande(const String& cmd) {
  int index;
  if ((index = cmd.indexOf(',')) == -1) {
    // Gerer les commandes sans parametres (commentaire du professeur)
    // ========== DEBUT AJOUT : commandes sans parametres ==========
    // AJOUT : !!HELP
    if (cmd == "HELP") afficherCommandes();
    // AJOUT : !!CODE
    else if (cmd == "CODE") afficherCode();
    // AJOUT : !!IR
    else if (cmd == "IR") afficherCapteurs();
    // AJOUT : !!CALIBRER
    else if (cmd == "CALIBRER") { activerModeManuel(); resetCalibration(); eteindreLeds(); }
    // AJOUT : !!ROUGE
    else if (cmd == "ROUGE") { activerModeManuel(); afficherCouleur(255, 0, 0); }
    // AJOUT : !!VERT
    else if (cmd == "VERT") { activerModeManuel(); afficherCouleur(0, 255, 0); }
    // AJOUT : !!BLEU
    else if (cmd == "BLEU") { activerModeManuel(); afficherCouleur(0, 0, 255); }
    // AJOUT : !!BLANC
    else if (cmd == "BLANC") { activerModeManuel(); afficherCouleur(255, 255, 255); }
    // AJOUT : !!ETEINDRE
    else if (cmd == "ETEINDRE") { activerModeManuel(); eteindreLeds(); }
    // AJOUT : !!BITS
    else if (cmd == "BITS") {
      activerModeManuel();
      if (capteursPrets) ledInactif(); else Serial.println(F("Calibration incomplete"));
    }
    // AJOUT : !!ULTRASON
    else if (cmd == "ULTRASON") afficherUltrason();
    // AJOUT : !!ANGLE
    else if (cmd == "ANGLE") afficherAngles();
    // AJOUT : !!ZERO_ANGLE
    else if (cmd == "ZERO_ANGLE") resetAngle();
    // AJOUT : !!ECART_ANGLE
    else if (cmd == "ECART_ANGLE") afficherEcartAngle();
    // AJOUT : !!ANGLE_CUMULE
    else if (cmd == "ANGLE_CUMULE") Serial.println(angleCumule);
    // AJOUT : !!ENCODEURS
    else if (cmd == "ENCODEURS") afficherEncodeurs();
    // AJOUT : !!ZERO_DISTANCE
    else if (cmd == "ZERO_DISTANCE") { activerModeManuel(); debuterMesure(); Serial.println(F("Distance remise a zero")); }
    // AJOUT : !!DISTANCE (mesure figee en FIN_MESURE automatique)
    else if (cmd == "DISTANCE") {
      Serial.print(F("dist:")); Serial.println(modeAuto && mission == FIN_MESURE ? distanceMesuree : distanceParcourue(), 2);
    }
    // AJOUT : !!ENREGISTRER
    else if (cmd == "ENREGISTRER") {
      if (capteursPrets) ajouterCode(convertirCodeCapteur(capteurs));
      else Serial.println(F("Calibration incomplete"));
    }
    // AJOUT : !!TABLEAU
    else if (cmd == "TABLEAU") afficherTableau();
    // AJOUT : !!COMPTER
    else if (cmd == "COMPTER") Serial.println(messageIndex);
    // AJOUT : !!EFFACER
    else if (cmd == "EFFACER") { resetMessageBuffer(); Serial.println(F("Tableau efface")); }
    // AJOUT : !!LIRE_MESSAGE
    else if (cmd == "LIRE_MESSAGE") {
      activerModeManuel(); acquisitionMessage = true; separateurVu = false;
      Serial.println(F("Attente du code 21 puis des separateurs 0"));
    }
    // AJOUT : !!PASSWORD
    else if (cmd == "PASSWORD") Serial.println(generatePassword());
    // AJOUT : !!DECODE_TABLEAU
    else if (cmd == "DECODE_TABLEAU") decoderTableau();
    // AJOUT : !!ETAT
    else if (cmd == "ETAT") { afficherEtat(); Serial.println(modeAuto ? F("AUTO") : F("MANUEL")); }
    // AJOUT : !!START
    else if (cmd == "START") {
      activerModeManuel(); changerEtat(MESURE);
      // Test manuel : le code IR ne termine pas la mesure automatiquement.
      clignotementManuel = true; intervalleClignotement = 500;
    }
    // AJOUT : !!STOP
    else if (cmd == "STOP") {
      if (mission == MESURE) { acquisitionMessage = false; modeAuto = true; changerEtat(FIN_MESURE); }
      else Serial.println(F("Aucune mesure active"));
    }
    // AJOUT : !!RESET et !!AUTO
    else if (cmd == "RESET" || cmd == "AUTO") {
      activerModeManuel(); modeAuto = true; changerEtat(INACTIF);
    }
    // AJOUT : !!MANUEL
    else if (cmd == "MANUEL") { activerModeManuel(); Serial.println(F("Mode manuel")); }
    else Serial.println(F("Commande inconnue"));
    // ========== FIN AJOUT ==========
  } else {
    String gauche = cmd.substring(0, index);
    String droite = cmd.substring(index + 1);
    // Gerer les commandes avec parametres (commentaire du professeur)
    // ========== DEBUT AJOUT : commandes avec parametres ==========
    gauche.trim(); droite.trim();
    // AJOUT : !!MESSAGE,2110
    if (gauche == "MESSAGE") { displayMessage(droite); return; }
    if (!entierValide(droite)) { Serial.println(F("Parametre invalide")); return; }
    long valeur = droite.toInt();
    // AJOUT : !!LED,7
    if (gauche == "LED") {
      if (valeur >= 1 && valeur <= NB_LED) { activerModeManuel(); allumerLed(valeur); }
      else Serial.println(F("Numero LED invalide"));
    }
    // AJOUT : !!SEUIL,700
    else if (gauche == "SEUIL") {
      if (valeur >= 0 && valeur <= 1000) modifierSeuil(valeur);
      else Serial.println(F("Seuil invalide"));
    }
    // AJOUT : !!OBSTACLE,20
    else if (gauche == "OBSTACLE") {
      if (valeur > 0 && valeur <= 400) testerObstacle(valeur);
      else Serial.println(F("Distance invalide"));
    }
    // AJOUT : !!AJOUTER,15
    else if (gauche == "AJOUTER") {
      if (valeur >= 0 && valeur <= 31) ajouterCode(valeur);
      else Serial.println(F("Code invalide"));
    }
    // AJOUT : !!DECODE,3
    else if (gauche == "DECODE") {
      if (valeur >= 1 && valeur <= 7 && valeur != 2) Serial.println(decodeWord(valeur));
      else Serial.println(F("Code non disponible"));
    }
    // AJOUT : !!CLIGNOTER,250
    else if (gauche == "CLIGNOTER") {
      if (valeur >= 50 && valeur <= 10000) {
        activerModeManuel(); intervalleClignotement = valeur;
        clignotementManuel = true; dernierClignotement = millis(); blinkState = true;
        afficherCouleur(255, 0, 0);
      } else Serial.println(F("Intervalle invalide"));
    }
    else Serial.println(F("Commande inconnue"));
    // ========== FIN AJOUT ==========
  }
}
#pragma endregion

#pragma region SETUP - LOOP
void setup() {
  Serial.begin(115200);
  led.setpin(LED_PIN);
  gyro.begin();
  if (!ss.begin()) {
    Serial.println("Erreur de connexion au LyneTracker");
    while (1);
  }
  Serial.println("Connexion réussie au LyneTracker!");
  encodersInit();
  // ========== DEBUT AJOUT : initialisations supplementaires ==========
  resetMessageBuffer();
  debuterMesure();
  resetAngle();
  changerEtat(INACTIF);
  // ========== FIN AJOUT ==========
  Serial.println("Robot prêt.");
  // AJOUT : aide des commandes
  Serial.println(F("Envoyer !!HELP"));
}
void loop() {
  currentTime = millis();
  lineTrackerTask(currentTime);
  serialPrintTask(currentTime);
  // ========== DEBUT AJOUT : nouvelles taches ==========
  gyroTask(currentTime);
  missionTask(currentTime);
  ledManuelTask(currentTime);
  lectureMessageTask();
  // ========== FIN AJOUT ==========
}
#pragma endregion
