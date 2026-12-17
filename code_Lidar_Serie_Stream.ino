
/*
 * ============================================================================
 * PROJET : Acquisition synchronisée GPS / LiDAR / IMU
 * PLATEFORME : Arduino Feather M0 Adalogger
 *
 * DESCRIPTION GÉNÉRALE
 * --------------------
 * Ce programme acquiert périodiquement :
 *   - une distance fournie par le LiDAR via le bus I2C ;
 *   - l'orientation de l'IMU BNO055 sous forme de quaternion (w, x, y, z) ;
 *   - une heure UTC estimée à partir de l'heure GPS et des impulsions PPS.
 *
 * Les données sont enregistrées dans un fichier CSV sur la carte SD.
 *
 * ORGANISATION
 * ------------
 * Le programme est organisé autour d'une machine à états :
 *   INIT        : configuration du GPS et initialisation de la carte SD ;
 *   CONFIG      : vérification de la présence du LiDAR et de l'IMU ;
 *   ATTENTE_GPS : attente d'une heure GPS valide et d'une impulsion PPS ;
 *   MESURE      : acquisition LiDAR, lecture IMU et enregistrement CSV ;
 *   FIN         : fermeture propre du fichier ;
 *   ERREUR      : arrêt des acquisitions après une erreur bloquante.
 *
 * FORMAT DU FICHIER CSV
 * ---------------------
 * heure_UTC,distance_m,qW,qX,qY,qZ
 *
 * L'heure est écrite au format HH:MM:SS.mmm. Les composantes du quaternion
 * sont enregistrées avec six décimales et la distance avec trois décimales.
 *
 * ============================================================================
 */


#include <SPI.h>
#include <SD.h>

#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <Adafruit_GPS.h>

#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "wiring_private.h"

// =====================================================
// BIBLIOTHÈQUES ET GPS
// =====================================================
// Les bibliothèques suivantes donnent accès aux bus I2C/SPI, à la carte SD,
// au capteur BNO055 et au récepteur GPS Adafruit.


#define GPSSerial Serial1
Adafruit_GPS GPS(&GPSSerial);

// Port serie supplementaire : RX = D13 (PAD1), TX = D11 (PAD0)
Uart LidarSerial(&sercom1, 13, 11, SERCOM_RX_PAD_1, UART_TX_PAD_0);
void SERCOM1_Handler() { LidarSerial.IrqHandler(); }

// =====================================================
// DÉFINITIONS ET VARIABLES GLOBALES
// =====================================================
// Cette section regroupe les objets matériels, les constantes de configuration
// et les variables partagées par les différentes étapes du programme.

// Objet de communication avec l'IMU BNO055 (identifiant logiciel 55).
Adafruit_BNO055 bno = Adafruit_BNO055(55);

// Carte SD du Feather M0 Adalogger
// Broche Chip Select utilisée pour accéder à la carte SD.
const int SD_CS = 4;
File fichierSD;

// Etats
#define INIT    0
#define CONFIG  1
#define ATTENTE_GPS 2
#define MESURE  3
#define FIN 4
#define ERREUR  9

// État courant de la machine à états.
int step = INIT;



// =====================================================
// SYNCHRONISATION PPS
// =====================================================
// Le signal PPS (Pulse Per Second) du GPS déclenche une interruption à chaque
// impulsion. Le compteur et l'instant en microsecondes sont mis à jour dans
// l'interruption, puis lus de manière protégée dans le programme principal.


// Broche recevant le signal PPS du GPS.
#define PPS_PIN 6

volatile unsigned long ppsMicros = 0;
volatile unsigned long ppsCount = 0;

// Heure UTC associée à la dernière synchronisation
unsigned long utcSecondsAtSync = 0;
unsigned long ppsCountAtSync = 0;


bool heureGPS_valide = false;

unsigned long estimation_heure;

// Dernière distance LiDAR récupérée.
float distance_Lidar;

//Dernières valeur de l'IMU récupérées
float quat_w;
float quat_x;
float quat_y;
float quat_z;

// LiDAR
bool lidar_stream_demarre = false;

// Drapeau de demande d'arrêt de l'acquisition.
// Il est initialisé à false ; sa mise à true n'apparaît pas dans le code fourni (voir avec le Cerema pour savoir quand on arrete les mesures).
bool condition_arret = false;
bool finTraitee = false;

// =====================================================
// SETUP
// =====================================================
// Initialisation exécutée une seule fois au démarrage : démarrage du bus I2C,
// du port série GPS et configuration de l'entrée d'interruption PPS.


void setup() {

  Wire.begin();
  GPS.begin(9600);

  pinPeripheral(11, PIO_SERCOM);   // TX
  pinPeripheral(13, PIO_SERCOM);   // RX
  LidarSerial.begin(115200);

  //création de l'interruption pour le PPS
  pinMode(PPS_PIN, INPUT);

  attachInterrupt(
    digitalPinToInterrupt(PPS_PIN),
    interruption_PPS,
    RISING
  );



}

// =====================================================
// LOOP : MACHINE À ÉTATS
// =====================================================
// La fonction loop() pilote le déroulement du programme. Chaque passage
// exécute les actions correspondant à l'état courant, puis peut faire évoluer
// la variable step vers l'état suivant.


void loop() {
  
  switch (step) {

    // -------------------------------------------------
    // INIT
    // -------------------------------------------------

    case INIT: {


      GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCONLY);
      GPS.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ);

      // Initialisation carte SD
      if (!SD.begin(SD_CS)) {

        //erreur si on ne trouve pas la carte SD
        step = ERREUR;
        break;

      }

      // Creation du fichier CSV
      if (!initialiser_fichier_SD()) {

        //Erreur si on n'arrive pas à créer le fichier CSV
        step = ERREUR;
        break;

      }

      //La carte SD est initialisée

      delay(500);

      step = CONFIG;

    }
    break;

    // -------------------------------------------------
    // CONFIG
    // -------------------------------------------------

    case CONFIG: { 

      int capteurs_operationnels = 0;

      // Vérification de la communication UART du LiDAR
      bool Lidar_detecte = verifier_Lidar_UART();

      if (Lidar_detecte) {

        capteurs_operationnels++;

      }

      // Verification IMU
      bool IMU_detectee = bno.begin();

      if (IMU_detectee) {

        //IMU détectée
        bno.setExtCrystalUse(true);

        capteurs_operationnels++;

      }

      if (capteurs_operationnels == 2) {

        //Tous les capteurs fonctionne (sauf le gps qu'on vérifie après)

        step = ATTENTE_GPS;

      }
      else {

        //Erreur : un des capteurs ne fonctionne pas

        delay(1000);

      }

    }
    break;

    // -------------------------------------------------
    // ATTENTE GPS (pour avoir une heure initiale de référence)
    // -------------------------------------------------

    case ATTENTE_GPS: {

      //On se synchronise avec le Gps pour avoir une heure de référence initiale

      heure_gps();

      if (heureGPS_valide) {

        //L'heure du gps est valide, on peut commencer les mesures
        demarrer_stream_Lidar();

      step = MESURE;

      }

    }
    break;

    // -------------------------------------------------
    // MESURE
    // -------------------------------------------------

    case MESURE: {

      // Traitement de toutes les trames LiDAR disponibles
      // Chaque trame valide déclenche une mesure IMU
      traiter_reception_Lidar();

      // Vérification de la condition d'arrêt
      if (condition_arret) {

        step = FIN;

      }

    }
    break;

    case FIN: {

      if (!finTraitee) {

        // Arrêt du streaming LiDAR
        if (lidar_stream_demarre) {
          arreter_stream_Lidar();
        }

        // Fermeture propre du fichier CSV
        if (fichierSD) {

          fichierSD.flush();
          fichierSD.close();

        }

        finTraitee = true;

      }

    }
    break;

    case ERREUR: {
        // Arrêt des acquisitions
      if (lidar_stream_demarre) {
        arreter_stream_Lidar();
      }
      // Fermeture propre du fichier CSV
      if (fichierSD) {

        fichierSD.flush();
        fichierSD.close();

      }

      // Arrêt définitif du programme
      while (true) {
        // Le programme reste bloqué ici
      }

    }
    break;
    
  }
}




// ---------------------------------------------------------------------------
// interruption_PPS()
// Routine d'interruption appelée sur le front montant du signal PPS.
// Mémorise l'instant de l'impulsion avec micros() et incrémente son compteur.
// ---------------------------------------------------------------------------
void interruption_PPS() {

  ppsMicros = micros();
  ppsCount++;

}

// ---------------------------------------------------------------------------
// lire_reference_PPS()
// Copie de façon cohérente les deux informations modifiées par l'interruption :
// le nombre d'impulsions PPS reçues et l'instant de la dernière impulsion.
// Les interruptions sont temporairement désactivées pour éviter une lecture
// partiellement mise à jour. Les résultats sont renvoyés par référence.
// ---------------------------------------------------------------------------
void lire_reference_PPS(unsigned long  &compteur, unsigned long &instant) {

  noInterrupts(); //pour éviter qu'un nouveau pulse pose problème pendant les calculs, on désactive les interruptions

  compteur = ppsCount;
  instant = ppsMicros;

  interrupts();

}

// ---------------------------------------------------------------------------
// heure_gps()
// Lit les caractères disponibles sur le port série GPS, puis tente de parser
// la dernière trame NMEA reçue. Si le GPS possède un fix et qu'au moins une
// impulsion PPS a été détectée, l'heure UTC (en secondes depuis minuit) est
// associée au compteur PPS courant. Le drapeau heureGPS_valide indique alors
// qu'une référence temporelle est disponible.
// ---------------------------------------------------------------------------
void heure_gps() {

  while (GPSSerial.available()) {
    GPS.read();
  }

  if (!GPS.newNMEAreceived()) {return;}

  if (!GPS.parse(GPS.lastNMEA())) {return;}

  if (!GPS.fix) {return;}

  unsigned long compteur;
  unsigned long instant;

  lire_reference_PPS(compteur, instant);

  if (compteur == 0) {
    return;
  }

  // Heure UTC en secondes depuis minuit
  utcSecondsAtSync =
      (unsigned long)GPS.hour * 3600UL
    + (unsigned long)GPS.minute * 60UL
    + (unsigned long)GPS.seconds;

  // Association avec le dernier PPS
  ppsCountAtSync = compteur;

  heureGPS_valide = true;

}


// ---------------------------------------------------------------------------
// estime_heure()
// Estime l'heure UTC courante en millisecondes depuis minuit à partir de :
//   - l'heure UTC mémorisée lors de la synchronisation GPS ;
//   - la différence entre le compteur PPS courant et le compteur de référence ;
//   - le temps écoulé depuis la dernière impulsion PPS (micros()).
// Le modulo 86 400 000 ramène le résultat dans une journée de 24 heures.
// Renvoie 0 si aucune référence GPS valide n'a encore été établie.
// ---------------------------------------------------------------------------
unsigned long estime_heure() {
  
  unsigned long estimation_heure;

  if (!heureGPS_valide) {
    return 0;
  }

  unsigned long compteur;
  unsigned long instantPPS;

  lire_reference_PPS(compteur, instantPPS);

  // Nombre de secondes écoulées depuis la synchronisation
  unsigned long secondesEcoulees = compteur - ppsCountAtSync;

  // Temps écoulé depuis le dernier PPS
  unsigned long tempsMicro = micros() - instantPPS;

  // Calcul de l'heure UTC en millisecondes
  estimation_heure =
      (utcSecondsAtSync * 1000UL
       + secondesEcoulees * 1000UL
       + tempsMicro / 1000UL)
      % 86400000UL;

  return estimation_heure;

}



// =====================================================
// INITIALISATION DU FICHIER SD
// =====================================================
// Recherche un nom MESURExxx.CSV encore inutilisé, ouvre le fichier en écriture
// et écrit la ligne d'en-tête. Renvoie false si l'ouverture échoue, true sinon.


bool initialiser_fichier_SD() {

  char nomFichier[20];

  int numero = 0;

  do {

    snprintf(nomFichier, sizeof(nomFichier),
             "MESURE%03d.CSV", numero);

    numero++;

  } while (SD.exists(nomFichier) && numero < 1000);

  fichierSD = SD.open(nomFichier, FILE_WRITE);

  if (!fichierSD) {
    return false;
  }

  fichierSD.println(
    "heure_UTC,distance_m,qW,qX,qY,qZ"
  );

  fichierSD.flush();

  return true;

}


// =====================================================
// MESURE IMU
// =====================================================
// Interroge le BNO055 et renvoie son orientation sous forme de quaternion.
// Les quatre composantes sont ensuite enregistrées dans le fichier CSV.


imu::Quaternion mesure_IMU() {
  
  return bno.getQuat();

}

// =====================================================
// ENREGISTREMENT SUR CARTE SD
// =====================================================
// Formate l'heure UTC en HH:MM:SS.mmm puis écrit une ligne CSV contenant
// l'heure, la distance LiDAR et les quatre composantes du quaternion.
// Un flush est effectué au maximum une fois par seconde afin de limiter les
// pertes de données en cas de coupure tout en évitant un flush à chaque ligne.
// Si le fichier n'est plus disponible, le programme passe à l'état ERREUR.


void enregistrer_mesure_SD(float distance, float quat_w, float quat_x, float quat_y, float quat_z, unsigned long estimation_heure) {

  if (!fichierSD) {

    step = ERREUR;
    return;

  }

  // Format HH:MM:SS.mmm
  unsigned long heure = estimation_heure;

  unsigned int heures = heure / 3600000UL;

  unsigned int minutes =
    (heure % 3600000UL) / 60000UL;

  unsigned int secondes =
    (heure % 60000UL) / 1000UL;

  unsigned int millisecondes =
    heure % 1000UL;

  char heureString[20];

  snprintf(heureString, sizeof(heureString),
           "%02u:%02u:%02u.%03u",
           heures,
           minutes,
           secondes,
           millisecondes);

  // Enregistrement CSV

  fichierSD.print(heureString);
  fichierSD.print(",");

  fichierSD.print(distance, 3);
  fichierSD.print(",");

  fichierSD.print(quat_w, 6);
  fichierSD.print(",");

  fichierSD.print(quat_x, 6);
  fichierSD.print(",");

  fichierSD.print(quat_y, 6);
  fichierSD.print(",");

  fichierSD.println(quat_z, 6);


  // Sauvegarde periodique
  static unsigned long derniere_sauvegarde = 0;

  if (millis() - derniere_sauvegarde >= 1000) {

    fichierSD.flush();

    derniere_sauvegarde = millis();

  }

}


bool verifier_Lidar_UART() {

  char reponse[32];
  int i = 0;

  // Vidage du buffer de réception
  while (LidarSerial.available()) {
    LidarSerial.read();
  }

  // Première commande : sélection du mode UART
  // Le LiDAR ne répond pas à cette première commande
  LidarSerial.print("?PN\r\n");
  LidarSerial.flush();

  delay(50);

  // On vide les éventuelles données restantes
  while (LidarSerial.available()) {
    LidarSerial.read();
  }

  // Deuxième commande : demande du nom du produit
  LidarSerial.print("?PN\r\n");
  LidarSerial.flush();

  unsigned long debut = millis();
  bool finLigne = false;

  // Attente de la réponse
  while (millis() - debut < 250 && !finLigne) {

    while (LidarSerial.available()) {

      char c = LidarSerial.read();

      if (c == '\n') {
        finLigne = true;
        break;
      }

      if (c != '\r' && i < sizeof(reponse) - 1) {
        reponse[i++] = c;
      }

    }
  }

  reponse[i] = '\0';

  // Le LiDAR doit répondre par exemple : pn:LW20
  return finLigne && strncmp(reponse, "pn:", 3) == 0;
}

void demarrer_stream_Lidar() {

  // Effacer les éventuels anciens caractères reçus
  while (LidarSerial.available()) {
    LidarSerial.read();
  }

  // Arrêter les anciens flux éventuels
  LidarSerial.print("$\r\n");
  LidarSerial.flush();

  delay(10);

  // Stream de la distance brute du premier retour
  LidarSerial.print("$1,LDF,1\r\n");
  LidarSerial.flush();

  lidar_stream_demarre = true;
}

void arreter_stream_Lidar() {

  LidarSerial.print("$\r\n");
  LidarSerial.flush();

  lidar_stream_demarre = false;
}

bool extraire_distance_Lidar(char* ligne, float &distance) {

  // Vérification du type de mesure
  if (strncmp(ligne, "ldf,1:", 6) != 0) {
    return false;
  }

  // Récupération de la valeur après :
  char* debut = ligne + 6;

  char* finConversion;

  double valeur = strtod(debut, &finConversion);

  // Vérification de la conversion
  if (finConversion == debut ||
      *finConversion != '\0' ||
      !isfinite(valeur) ||
      valeur < 0.0) {

    return false;

  }

  distance = (float)valeur;

  return true;
}

void traiter_mesure_Lidar(char* ligne) {

  float distance;

  // Vérification de la trame reçue
  if (!extraire_distance_Lidar(ligne, distance)) {
    return;
  }

  // Horodatage de la réception LiDAR
  estimation_heure = estime_heure();

  // Lecture IMU déclenchée par la réception LiDAR
  imu::Quaternion quaternion = mesure_IMU();

  quat_w = quaternion.w();
  quat_x = quaternion.x();
  quat_y = quaternion.y();
  quat_z = quaternion.z();

  // Enregistrement des données synchronisées
  enregistrer_mesure_SD(
    distance,
    quat_w,
    quat_x,
    quat_y,
    quat_z,
    estimation_heure
  );

}

void traiter_reception_Lidar() {

  static char tampon[40];

  static int index = 0;

  while (LidarSerial.available()) {

    char caractere = LidarSerial.read();

    // Ignorer le retour chariot
    if (caractere == '\r') {
      continue;
    }

    // Fin d'une trame
    if (caractere == '\n') {

      tampon[index] = '\0';

      if (index > 0) {

        traiter_mesure_Lidar(tampon);

      }

      index = 0;

    }

    // Accumulation des caractères
    else {

      if (index < sizeof(tampon) - 1) {

        tampon[index++] = caractere;

      }

      // Protection contre les trames trop longues
      else {

        index = 0;

      }

    }

  }
}