#include "Moteurs.h"
#include <MeAuriga.h>
#include <math.h>

static MeEncoderOnBoard encoderRight(SLOT1);
static MeEncoderOnBoard encoderLeft(SLOT2);

static MeGyro gyro(0, GYRO_ADDRESS);

static void rightInterrupt() {

    if (digitalRead(encoderRight.getPortB()) == 0) {
        encoderRight.pulsePosMinus();
    }
    else {
        encoderRight.pulsePosPlus();
    }
}

static void leftInterrupt() {

    if (digitalRead(encoderLeft.getPortB()) == 0) {
        encoderLeft.pulsePosMinus();
    }
    else {
        encoderLeft.pulsePosPlus();
    }
}

Moteurs::Moteurs() {
}

void Moteurs::initialiser() {

    attachInterrupt(
        encoderRight.getIntNum(),
        rightInterrupt,
        RISING
    );

    attachInterrupt(
        encoderLeft.getIntNum(),
        leftInterrupt,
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
    TCCR1B = _BV(CS11) | _BV(WGM12);

    TCCR2A = _BV(WGM21) | _BV(WGM20);
    TCCR2B = _BV(CS21);

    gyro.begin();
    gyro.update();

    arreter();
    debuterMesure();
}

void Moteurs::actualiser() {

    gyro.update();

    encoderRight.loop();
    encoderLeft.loop();
}

void Moteurs::commander(int gauche, int droite) {

    pwmGauche = constrain(gauche, -255, 255);
    pwmDroite = constrain(droite, -255, 255);

    encoderRight.loop();
    encoderLeft.loop();

    // Le moteur droit est monte en sens inverse.
    encoderLeft.setMotorPwm(pwmGauche);
    encoderRight.setMotorPwm(-pwmDroite);
}

void Moteurs::arreter() {

    commander(0, 0);

    rotationActive = false;
}

void Moteurs::avancer(short vitesse) {

    vitesse = constrain(abs(vitesse), 0, 255);

    commander(vitesse, vitesse);
}

void Moteurs::reculer(short vitesse) {

    vitesse = constrain(abs(vitesse), 0, 255);

    commander(-vitesse, -vitesse);
}

void Moteurs::tournerGauche(short vitesse) {

    vitesse = constrain(abs(vitesse), 0, 255);

    commander(-vitesse, vitesse);
}

void Moteurs::tournerDroite(short vitesse) {

    vitesse = constrain(abs(vitesse), 0, 255);

    commander(vitesse, -vitesse);
}

float Moteurs::normaliserAngle(float angle) {

    if (!isfinite(angle)) {
        return angle;
    }

    while (angle > 180.0f) {
        angle -= 360.0f;
    }

    while (angle < -180.0f) {
        angle += 360.0f;
    }

    return angle;
}

void Moteurs::commencerLigneDroite() {

    gyro.update();

    angleReference = obtenirAngle();

    erreurPrecedente = 0.0f;
}

void Moteurs::avancerDroit(short vitesse) {

    float angleActuel = obtenirAngle();

    if (!isfinite(angleActuel) ||
        !isfinite(angleReference)) {

        arreter();
        return;
    }

    vitesse = constrain(vitesse, 0, 255);

    if (vitesse == 0) {

        arreter();
        return;
    }

    float erreur = normaliserAngle(
        angleActuel - angleReference
    );

    float correction =
        KP_DIRECTION * erreur +
        KD_DIRECTION * (erreur - erreurPrecedente);

    correction = constrain(
        correction,
        -60.0f,
        60.0f
    );

    erreurPrecedente = erreur;

    int gauche = constrain(
        (int)(vitesse - correction),
        0,
        255
    );

    int droite = constrain(
        (int)(vitesse + correction),
        0,
        255
    );

    commander(gauche, droite);
}

void Moteurs::commencerRotation(
    float angle,
    short vitesse
) {

    arreter();

    rotationReussie = false;

    gyro.update();

    anglePrecedent = obtenirAngle();
    angleCumule = 0.0f;
    angleCible = angle;

    if (!isfinite(anglePrecedent) ||
        !isfinite(angleCible)) {

        Serial.println("ERREUR : angle invalide");
        return;
    }

    if (fabs(angleCible) <= TOLERANCE_ANGLE) {

        rotationReussie = true;
        return;
    }

    vitesseRotation = constrain(
        abs(vitesse),
        0,
        255
    );

    if (vitesseRotation == 0) {
        return;
    }

    debutRotation = millis();

    rotationActive = true;

    Serial.print("Angle initial : ");
    Serial.println(anglePrecedent);

    Serial.print("Angle cible : ");
    Serial.println(angleCible);
}

bool Moteurs::actualiserRotation() {

    if (!rotationActive) {
        return true;
    }

    if (millis() - debutRotation >= TIMEOUT_ROTATION) {

        annulerRotation();

        Serial.println("ERREUR : rotation trop longue");

        return true;
    }

    float angleActuel = obtenirAngle();

    if (!isfinite(angleActuel)) {

        annulerRotation();

        Serial.println("ERREUR : gyroscope");

        return true;
    }

    // Accumulation pour gerer aussi les rotations de 360 degres.
    float variation = normaliserAngle(
        angleActuel - anglePrecedent
    );

    angleCumule += variation;

    anglePrecedent = angleActuel;

    float restant =
        fabs(angleCible) - fabs(angleCumule);

    if (restant <= TOLERANCE_ANGLE) {

        arreter();

        rotationReussie = true;

        Serial.print("Rotation terminee : ");
        Serial.println(angleCumule);

        return true;
    }

    short vitesse = vitesseRotation;

    // Ralentissement en fin de pivot, sauf pour la calibration.
    if (fabs(angleCible) < ANGLE_CALIBRATION) {

        float vitesseMin = min(
            50.0f,
            (float)vitesseRotation
        );

        vitesse = constrain(
            restant * 1.2f,
            vitesseMin,
            (float)vitesseRotation
        );
    }

    if (angleCible > 0) {

        commander(vitesse, -vitesse);
    }
    else {

        commander(-vitesse, vitesse);
    }

    return false;
}

void Moteurs::annulerRotation() {

    arreter();

    rotationReussie = false;
}

bool Moteurs::estRotationActive() {

    return rotationActive;
}

bool Moteurs::estRotationReussie() {

    return rotationReussie;
}

void Moteurs::debuterMesure() {

    encoderLeft.loop();
    encoderRight.loop();

    positionDebutGauche = encoderLeft.getCurPos();
    positionDebutDroite = encoderRight.getCurPos();
}

float Moteurs::distanceFaite() {

    encoderLeft.loop();
    encoderRight.loop();

    long ecartGauche =
        encoderLeft.getCurPos() - positionDebutGauche;

    long ecartDroite =
        encoderRight.getCurPos() - positionDebutDroite;

    float positionMoyenne = (
        fabs((float)ecartGauche) +
        fabs((float)ecartDroite)
    ) / 2.0f;

    // Conversion des degres de rotation en centimetres.
    return (positionMoyenne / 360.0f)
           * (CIRC_WHEEL / 10.0f);
}

float Moteurs::obtenirAngle() {

    return gyro.getAngleZ();
}

float Moteurs::obtenirAngleCumule() {

    return angleCumule;
}

int Moteurs::obtenirPwmGauche() {

    return encoderLeft.getCurPwm();
}

int Moteurs::obtenirPwmDroite() {

    return -encoderRight.getCurPwm();
}