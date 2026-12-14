#include "Telemetrie.h"

Telemetrie::Telemetrie() {
}

void Telemetrie::initialiser() {

    dernierEnvoi = millis();
}

void Telemetrie::envoyer(JsonDocument& doc) {

    serializeJson(doc, Serial);
    Serial.println();

    serializeJson(doc, Serial1);
    Serial1.println();
}

void Telemetrie::actualiser(
    unsigned long chrono,
    float gz,
    int pwmGauche,
    int pwmDroite,
    const int capteurs[NB_IR]
) {

    unsigned long maintenant = millis();

    if (maintenant - dernierEnvoi
        < INTERVALLE_TELEMETRIE) {

        return;
    }

    dernierEnvoi = maintenant;

    StaticJsonDocument<256> doc;

    doc["ts"] = maintenant;
    doc["chrono"] = chrono;
    doc["gz"] = gz;

    JsonObject pwm = doc.createNestedObject("pwm");

    pwm["l"] = pwmGauche;
    pwm["r"] = pwmDroite;

    JsonArray capt = doc.createNestedArray("capt");

    for (int i = 0; i < NB_IR; i++) {

        capt.add(
            constrain(capteurs[i], IR_MIN, IR_MAX)
        );
    }

    envoyer(doc);
}

void Telemetrie::envoyerEtat(
    unsigned long chrono,
    EtatRobot etat
) {

    StaticJsonDocument<128> doc;

    doc["ts"] = millis();
    doc["chrono"] = chrono;
    doc["etat"] = (int)etat;

    envoyer(doc);
}

void Telemetrie::envoyerCheckpoint(
    unsigned long chrono,
    int checkpoint
) {

    if (checkpoint < CHECKPOINT_A ||
        checkpoint > CHECKPOINT_F) {

        return;
    }

    StaticJsonDocument<128> doc;

    doc["ts"] = millis();
    doc["chrono"] = chrono;
    doc["cp"] = checkpoint;

    envoyer(doc);
}