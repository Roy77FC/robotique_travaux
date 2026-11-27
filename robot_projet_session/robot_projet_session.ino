#include "fonctions_generales.h"
#include "suivre_ligne.h"
#include <ArduinoJson.h>

// projet state
enum AppState {ATTENTE, CALIB, DEMARRAGE, CHERCHE_LIGNE, SUIVRE_LIGNE, VIRER, APPROCHER_COLIS, DEMI_TOUR, ATTENTIF, VERIF_CHEMIN,  STATIONNER, MANUEL, TERMINE, CMD_INVALIDE, NON_CALIB};
enum Command  {CMD_NONE, CMD_STOP, CMD_CAL, CMD_MAN, CMD_GO, CMD_LUMIERE, CMD_KLAXON, CMD_DEPLACEMENT, CMD_INCONNUE};

const unsigned long WARNING_MS    = 3000;   // durée des clignotements (CMD_INVALIDE / NON_CALIB)
const unsigned long BLINK_RATE_MS = 250;    // demi-période du clignotement

unsigned long stateStart = 0;               // moment où l'état courant a commencé
int blinkPhase = -1;   

AppState currentState = ATTENTE;
SuivreLigne Sligne;
// Objet Json
StaticJsonDocument<256> doc;
bool fisrtTimeEnter = true;
float zAngle;

float pos;

// void telemetryTask(unsigned long ct) {
//   static unsigned long lastTime = 0;
//   const int rate = 1000; // 1 seconde

//   if (ct - lastTime < rate) {
//     return;
//   }

//   lastTime = ct;

//   // Move the telemetry code here, similar to the loop() function above
//   // Données simulées
//   unsigned long ts = ct;
//   unsigned long chrono = 124000;
//   float gz = 0.03;
//   int etat = 2;
//   int pwmL = 128;
//   int pwmR = 132;
//   float capt[5] = {0.02, 0.35, 0.91, 0.47, 0.10};

//   // Création du document JSON
//   StaticJsonDocument<256> doc;

//   doc["ts"] = ts;
//   doc["chrono"] = chrono;
//   doc["gz"] = gz;
//   doc["etat"] = etat;

//   JsonObject pwm = doc.createNestedObject("pwm");
//   pwm["l"] = pwmL;
//   pwm["r"] = pwmR;

//   JsonArray captArr = doc.createNestedArray("capt");
//   for (int i = 0; i < 5; i++) {
//     captArr.add(capt[i]);
//   }

//   // Envoi au port série
//   serializeJson(doc, Serial);
//   Serial.println();
// }

const char* stateName(AppState s) {
  switch (s) {
    case ATTENTE:         return "ATTENTE";
    case CALIB:           return "CALIBRATION";
    case DEMARRAGE:       return "DÉMARRAGE";
    case CHERCHE_LIGNE:   return "RECHERCHE DE LIGNE";
    case SUIVRE_LIGNE:    return "SUIVI DE LIGNE";
    case VIRER:           return "VIRAGE";
    case APPROCHER_COLIS: return "APPROCHE DU COLIS";
    case DEMI_TOUR:       return "DEMI-TOUR";
    case ATTENTIF:        return "ATTENTIF";
    case VERIF_CHEMIN:    return "VÉRIFICATION";
    case STATIONNER:      return "STATIONNEMENT";
    case MANUEL:          return "MANUEL";
    case TERMINE:         return "TERMINE";
    case CMD_INVALIDE:    return "CMD INVALIDE";
    case NON_CALIB:       return "NON CALIB";
  }
  return "?";
}

// ATTENTE, CALIB, DEMARRAGE, CHERCHE_LIGNE, SUIVRE_LIGNE, VIRER, APPROCHER_COLIS, DEMI_TOUR, ATTENTIF, VERIF_CHEMIN,  STATIONNER, MANUEL, TERMINE,
void changeState(AppState next, unsigned long ct) {
  stopMotors();                  // chaque état repart avec les moteurs arrêtés
  ledClear();
  ledShow();

  currentState = next;
  stateStart = ct;
  blinkPhase = -1;

  Serial.print("État : ");
  Serial.println(stateName(next));

  // Actions d'entrée : exécutées UNE seule fois
  switch (next) {
    case CALIB:        Sligne.mouvementCalibrer(ct, zAngle, true); break;
    case SUIVRE_LIGNE: Sligne.startFollow(ct); break;
    default: break;
  }
}

// ------------------------------- Bluetooth / série -------------------------------
// Lit les caractères reçus sans bloquer. Retourne une commande quand une ligne complète est reçue.
// Command commandTask() {
//   static String buf = "";

//   while (Serial.available()) {
//     char c = Serial.read();
//     if (c != '\n') { buf += c; continue; }

//     // Retire l'entête 0xFF55 s'il est présent (voir cours 09), puis les espaces / \r
//     if (buf.length() >= 2 && (uint8_t)buf[0] == 0xFF && (uint8_t)buf[1] == 0x55) buf.remove(0, 2);
//     buf.trim();

//     String msg = buf;
//     buf = "";
//     if (msg.length() == 0) continue;

//     Serial.print("cmd reçu : ");
//     Serial.println(msg);

//     if (msg == "stop")  return CMD_STOP;
//     if (msg == "lab3")  return CMD_LAB3;
//     if (msg == "cal")   return CMD_CAL;
//     if (msg == "ligne") return CMD_LIGNE;

//     Serial.println("cmd INCONNUE");
//     return CMD_INCONNUE;
//   }
//   return CMD_NONE;
// }

// Pour le projet

String commandTask() {
  static String buf = "";

  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n') { buf += c; continue; }

    // Retire l'entête 0xFF55 s'il est présent (voir cours 09), puis les espaces / \r
    if (buf.length() >= 2 && (uint8_t)buf[0] == 0xFF && (uint8_t)buf[1] == 0x55) buf.remove(0, 2);
    buf.trim();

    String msg = buf;
    buf = "";
    if (msg.length() == 0) continue;

    Serial.print("cmd reçu : ");
    Serial.println(msg);

    return msg;
  }
  return "Aucune";
}

void blinkTask(unsigned long ct, int r, int g, int b) {
  int phase = ((ct - stateStart) / BLINK_RATE_MS) % 2;   // 0 = allumé, 1 = éteint
  if (phase == blinkPhase) return;
  blinkPhase = phase;

  if (phase == 0) ledSetAll(r, g, b);
  else            ledSetAll(0, 0, 0);
  ledShow();
}

// void stateManagement(unsigned long ct, Command cmd) {

//   // "stop" fonctionne dans tous les états (sauf BOOT) et ramène en ATTENTE
//   if (cmd == CMD_STOP && currentState != BOOT) {
//     if (currentState != ATTENTE) changeState(ATTENTE, ct);
//     return;
//   }

//   switch (currentState) {

//     case BOOT:
//       if (ct - stateStart >= BOOT_DELAY_MS) changeState(ATTENTE, ct);
//       break;

//     case ATTENTE:
//       if      (cmd == CMD_LAB3)     changeState(LAB3, ct);
//       else if (cmd == CMD_CAL)      changeState(CALIB, ct);
//       else if (cmd == CMD_LIGNE)    changeState(Sligne.is_calibrated ? SUIVRE_LIGNE : NON_CALIB, ct);
//       else if (cmd == CMD_INCONNUE) changeState(CMD_INVALIDE, ct);
//       break;

//     case LAB3:
//       if (lab03.update(DIST_SEGMENT_MM, ct, zAngle)) changeState(ATTENTE, ct);
//       break;

//     case CALIB:
//       if (Sligne.mouvementCalibrer(ct, zAngle)) {
//         Sligne.is_calibrated = true;
//         changeState(ATTENTE, ct);
//       }
//       break;

//     case SUIVRE_LIGNE:
//       Sligne.followTask(ct, zAngle);
//       break;

//     case CMD_INVALIDE:
//       blinkTask(ct, 60, 0, 0);                                   // rouge
//       if (ct - stateStart >= WARNING_MS) changeState(ATTENTE, ct);
//       break;

//     case NON_CALIB:
//       blinkTask(ct, 60, 40, 0);                                  // jaune
//       if (ct - stateStart >= WARNING_MS) changeState(ATTENTE, ct);
//       break;
//   }
// }

// unsigned long ct, Command cmd

// ATTENTE, CALIB, DEMARRAGE, CHERCHE_LIGNE, SUIVRE_LIGNE, VIRER, APPROCHER_COLIS, DEMI_TOUR, ATTENTIF, VERIF_CHEMIN,  STATIONNER, MANUEL, TERMINE,
void stateManagement(unsigned long ct, String cmd) {

  static bool printOnce = false;
  static AppState lastState;

  if (cmd == "STOP")  changeState(TERMINE, ct);
  if(cmd == "E") Serial.println("Ça Klaxone");

  switch (currentState) {
    
    case ATTENTE:
      
      if (lastState != currentState) Serial.println("Je suis dans l'état attente"); lastState = currentState;
      if (cmd == "MAN")   currentState = MANUEL;
      if (cmd == "C")     changeState(CALIB, ct);
      if (cmd == "GO")    currentState = DEMARRAGE;
      if(cmd == "ligne")  changeState(Sligne.is_calibrated? SUIVRE_LIGNE : NON_CALIB, ct);
      break;

    case CALIB:

      if(lastState != currentState) Serial.println("Je suis dans l'état calibration"); lastState = currentState;
      
      if (Sligne.mouvementCalibrer(ct, zAngle)) {
        Sligne.is_calibrated = true;
        changeState(ATTENTE, ct);
      }
      break;

    case DEMARRAGE:

      if(lastState != currentState) Serial.println("Je suis dans l'état Démarrage"); lastState = currentState;
      currentState = ATTENTE;
      break;

    case CHERCHE_LIGNE:

      if(lastState != currentState) Serial.println("Je suis dans l'état chercher ligne"); lastState = currentState;
      currentState = ATTENTE;
      break;
    case SUIVRE_LIGNE:

      if(lastState != currentState) Serial.println("Je suis dans l'état suivre ligne"); lastState = currentState;
      Sligne.followTask(ct, zAngle);
      break;

    case VIRER:

      if(lastState != currentState) Serial.println("Je suis dans l'état virer"); lastState = currentState;
      currentState = ATTENTE;
      break;

    case APPROCHER_COLIS:

      if(lastState != currentState) Serial.println("Je suis dans l'état approcher colis"); lastState = currentState;
      currentState = ATTENTE;
      break;

    case DEMI_TOUR:

      if(lastState != currentState) Serial.println("Je suis dans l'état demi tour"); lastState = currentState;
      currentState = ATTENTE;
      break;

    case ATTENTIF:

      if(lastState != currentState) Serial.println("Je suis dans l'état approcher colis"); lastState = currentState;
      currentState = ATTENTE;
      break;

    case VERIF_CHEMIN:

      if(lastState != currentState) Serial.println("Je suis dans l'état vérifier chemin"); lastState = currentState;
      currentState = ATTENTE;
      break;

    case STATIONNER:

      if(lastState != currentState) Serial.println("Je suis dans l'état stationner"); lastState = currentState;
      currentState = ATTENTE;
      break;
    
    case MANUEL:

      if(lastState != currentState) Serial.println("Je suis dans l'état manuel"); lastState = currentState;
      
      break;

    case TERMINE:

      if(lastState != currentState) Serial.println("Je suis dans l'état terminé"); lastState = currentState;
      currentState = ATTENTE;
      break;

    case CMD_INVALIDE:
      blinkTask(ct, 60, 0, 0);                                   // rouge
      if (ct - stateStart >= WARNING_MS) changeState(ATTENTE, ct);
      break;

    case NON_CALIB:
      blinkTask(ct, 60, 40, 0);                                  // jaune
      if (ct - stateStart >= WARNING_MS) changeState(ATTENTE, ct);
      break;
  }

  if(currentState == MANUEL){
    if(cmd == "W") Serial.println("Avance");
    else if(cmd == "A") Serial.println("Gauche");
    else if(cmd == "S") Serial.println("Recule");
    else if(cmd == "D") Serial.println("Droite");
    else if(cmd == "T") Serial.println("Arrête");
    else if(cmd == "out") changeState(ATTENTE, ct);
  }
}


void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  encoderConfig();
  gyroBegin();
  ledSetUp();
  Sligne.setUpSuivreLigne();
}

void loop() {

  unsigned long ct = millis();
  gyroTask(millis(), zAngle);
  encodersTask(millis()); 
  stateManagement(ct, commandTask());
}