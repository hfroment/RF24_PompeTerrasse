/**
 * @file RF24_PompeTerrasse.ino
 * @brief Nœud RF24Mesh pilotant une pompe de terrasse et remontant ses capteurs.
 *
 * Configure manuellement un nœud RF24Mesh, surveille les cuves et les températures,
 * puis communique son état à la passerelle MySensors.
 */

#include "RF24.h"
#include "RF24Network.h"
#include "RF24Mesh.h"
#include <SPI.h>
// #include <printf.h>

#include "MyRF24Mesh.h"
#include "MyMessage.h"

#include <dataaverage.h>

// Enable debug prints to serial monitor
// #define MY_DEBUG
//#define CUVE_BLEUE
#define CUVE_VERTE

#if defined(CUVE_BLEUE)
#define nodeID 4
#define chainePresentation F("Shaton Cuve bleue")
#elif defined(CUVE_VERTE)
#define nodeID 6
#define chainePresentation F("Shaton Cuve verte")
#else
#error "CUVE_BLEUE or CUVE_VERTE must be defined"
#endif
#define MY_REPEATER_FEATURE

#include <DallasTemperature.h>
#include <OneWire.h>

#if defined(CUVE_BLEUE)
/** Broche du bus OneWire des sondes DS18B20. */
static const uint8_t ds18b20Pin = A2;
OneWire oneWire(ds18b20Pin);        // Setup a oneWire instance to communicate with any OneWire devices (not just Maxim/Dallas temperature ICs)
DallasTemperature dsTemp(&oneWire); // Pass the oneWire reference to Dallas Temperature.
// to hold device addresses - Exterieur, Pompe, Bassin
/** Adresses des sondes DS18B20 (extérieur, pompe, bassin). */
DeviceAddress temperatureAddresses[3];
static const uint8_t NUM_TEMP_SENSORS = 3;
/** Nombre de sondes DS18B20 détectées sur le bus OneWire. */
uint8_t numberOfTemp = 0;
/** Indique qu'au moins une adresse de sonde a été trouvée au démarrage. */
bool hasTemperatureSensor = false;
#endif

/** Broches utilisées pour la pompe et les capteurs de niveau. */
enum
{
  pinPompe = 6,      /**< Sortie de commande de la pompe. */
  PIN_CUVE_HAUT = 2, /**< Entrée du détecteur de niveau haut. */
  PIN_CUVE_BAS = 3,  /**< Entrée du détecteur de niveau bas. */
};

#if defined(CUVE_BLEUE)
/** Affiche une adresse OneWire au format hexadécimal sur le port série. */
void printAdresse(const DeviceAddress &adresse)
{
  for (uint8_t i = 0; i < 8; i++)
  {
    Serial.print(F("0x"));
    if (adresse[i] < 0x10)
    {
      Serial.print(F("0"));
    }
    Serial.print(adresse[i], HEX);
    if (i < 7)
    {
      Serial.print(F(", "));
    }
  }
}
#endif

/** État de cuve principale pleine reçu du contrôleur MySensors. */
bool cuvePrincipalePleine = false;
/** Active la commande manuelle de la pompe reçue du contrôleur. */
bool forcagePompe = false;

/**
 * @brief Calcule et applique l'état demandé de la pompe.
 * @param cuveHaut Indique que le capteur haut détecte de l'eau.
 * @param cuveBas Indique que le capteur bas détecte de l'eau.
 * @param pompeOn État courant de la pompe, remplacé par le nouvel état.
 * @details Le niveau bas ou une cuve principale pleine arrête la pompe.
 * Le forçage manuel est prioritaire sur ces conditions d'arrêt.
 */
void updatePumpState(bool cuveHaut, bool cuveBas, bool &pompeOn)
{
  bool pompeDesired = pompeOn; // Conserve l'état précédent par défaut

  if (cuveHaut && !cuvePrincipalePleine)
  {
    pompeDesired = true; // Allume si cuve haute pleine et cuve principale pas pleine
  }
  if (cuveBas || cuvePrincipalePleine)
  {
    pompeDesired = false; // Éteint si cuve basse vide ou cuve principale pleine
  }
  if (forcagePompe)
  {
    pompeDesired = true; // Forçage toujours allume la pompe
  }

  // Applique le nouvel état
  if (pompeDesired != pompeOn)
  {
    pompeOn = pompeDesired;
    digitalWrite(pinPompe, pompeOn ? HIGH : LOW);
  }
}

/**
 * @brief Initialise l'état de la cuve et les périphériques avant MySensors.
 * @details Configure les sondes DS18B20 pour CUVE_BLEUE et met la pompe à
 * l'arrêt au démarrage.
 */
void setup()
{
  cuvePrincipalePleine = false;
#if defined(CUVE_BLEUE)
  // Startup up the OneWire library
  dsTemp.begin();
  dsTemp.setResolution(12);
  numberOfTemp = dsTemp.getDeviceCount();
  if (numberOfTemp > 0)
  {
    bool firstAddressFound = false;
    for (int i = 0; i < numberOfTemp; i++)
    {
      DeviceAddress adresse;
      if (!dsTemp.getAddress(adresse, i))
      {
        Serial.print(F("Unable to find address for DS18B20 #"));
        Serial.println(i);
      }
      else
      {
        Serial.print(F("Adresse du DS18B20 #"));
        Serial.print(i);
        Serial.print(F(" = "));
        printAdresse(adresse);
        Serial.println();
        firstAddressFound = true;
      }
    }
    hasTemperatureSensor = firstAddressFound;
    if (!hasTemperatureSensor)
    {
      Serial.println(F("Aucun DS18B20 valide trouvé."));
    }
  }
  else
  {
    Serial.println(F("Pas de DS18B20"));
    hasTemperatureSensor = false;
  }
  // Température Exterieur, Pompe, Bassin
  const uint8_t adresses[3][8] = {
      {0x28, 0xFF, 0xB0, 0xf2, 0x92, 0x16, 0x05, 0x6f}, // Extérieur
      {0x28, 0xFF, 0xE7, 0x52, 0xC0, 0x17, 0x05, 0xF2}, // Pompe
      {0x28, 0xFF, 0x7C, 0x05, 0xB3, 0x17, 0x01, 0x01}  // Bassin
  };
  for (uint8_t i = 0; i < 3; i++)
  {
    for (uint8_t j = 0; j < 8; j++)
    {
      temperatureAddresses[i][j] = adresses[i][j];
    }
  }
#endif
  //    // On force les 3 températures
  //    numberOfTemp = 1;
  // On éteint la pompe
  pinMode(pinPompe, OUTPUT);
  digitalWrite(pinPompe, LOW);
#if defined(CUVE_BLEUE)
  if (hasTemperatureSensor)
  {
    dsTemp.begin();
    // requestTemperatures() will not block current thread
    dsTemp.setWaitForConversion(false);
  }
#endif
  Serial.begin(115200);
  while (!Serial)
  {
    // some boards need this because of native USB capability
  }

  setupMyRF24Mesh(nodeID);

  // On présente les capteurs et actionneurs à la passerelle
  presentation();
}

/** Identifiants des enfants présentés à la passerelle MySensors. */
enum
{
  CHILD_ID_TEMP_EXTERIEUR,           /**< Température extérieure (CUVE_BLEUE). */
  CHILD_ID_TEMP_POMPE,               /**< Température de la pompe (CUVE_BLEUE). */
  CHILD_ID_TEMP_BASSIN,              /**< Température du bassin (CUVE_BLEUE). */
  CHILD_ID_CUVE_HAUT,                /**< État du détecteur de niveau haut. */
  CHILD_ID_CUVE_BAS,                 /**< État du détecteur de niveau bas. */
  CHILD_ID_POMPE,                    /**< État de la pompe. */
  CHILD_ID_CUVE_PRINCIPALE_PLEINE,   /**< État de la cuve principale pleine. */
  CHILD_ID_FORCAGE_POMPE,            /**< État du forçage manuel de la pompe. */
  CHILD_ID_CUVE_PRINCIPALE_PLEINE_LU /**< État local de la cuve principale pleine. */
};

/** Durée totale d'un cycle de mesure, en millisecondes. */
static const long cycleMs = 2500;
/** Nombre de cycles correspondant à six minutes de mesures. */
static const uint8_t cycleCountSize = 6 * (60000 / cycleMs);

#if defined(CUVE_BLEUE)
/** Messages MySensors transportant les trois températures DS18B20. */
MyMessage temperatureMsg[3] = {
    MyMessage(CHILD_ID_TEMP_EXTERIEUR, V_TEMP),
    MyMessage(CHILD_ID_TEMP_POMPE, V_TEMP),
    MyMessage(CHILD_ID_TEMP_BASSIN, V_TEMP)};
/** Moyennes temporelles des trois températures de la cuve bleue. */
DataAverage temperatureAverage[3] = {
    DataAverage(cycleCountSize),
    DataAverage(cycleCountSize),
    DataAverage(cycleCountSize)};
/** Dernières températures brutes lues pour les trois sondes. */
float temperatures[3];
#endif
/** Message MySensors du niveau haut de la cuve. */
MyMessage cuveHautMsg(CHILD_ID_CUVE_HAUT, V_STATUS);
/** Message MySensors du niveau bas de la cuve. */
MyMessage cuveBasMsg(CHILD_ID_CUVE_BAS, V_STATUS);
/** Message MySensors indiquant l'état actif ou arrêté de la pompe. */
MyMessage pompeMsg(CHILD_ID_POMPE, V_STATUS);
/** Message MySensors indiquant que la cuve principale est pleine. */
MyMessage cuvePrincipalePleineMsg(CHILD_ID_CUVE_PRINCIPALE_PLEINE, V_STATUS);
/** Message MySensors du forçage manuel de la pompe. */
MyMessage forcagePompeMsg(CHILD_ID_FORCAGE_POMPE, V_STATUS);
/** Message MySensors indiquant l'état local de la cuve principale est pleine. */
MyMessage cuvePrincipalePleineLuMsg(CHILD_ID_CUVE_PRINCIPALE_PLEINE_LU, V_STATUS);

/**
 * @brief Présente les capteurs et actionneurs à la passerelle MySensors.
 * @details En CUVE_BLEUE, publie également les premières mesures valides
 * des sondes DS18B20.
 */
void presentation()
{
  Serial.println(chainePresentation);
  // Send the sketch version information to the gateway and Controller
  sendSketchInfo(chainePresentation, F("1.0"));

  // Register all sensors to gateway (they will be created as child devices)
#if defined(CUVE_BLEUE)
  const __FlashStringHelper *tempNames[] = {F("Extérieur"), F("Pompe"), F("Bassin")};
  for (uint8_t i = 0; i < 3; i++)
  {
    present(CHILD_ID_TEMP_EXTERIEUR + i, S_TEMP, tempNames[i]);
    if (processTemperature(i))
    {
      send(temperatureMsg[i].set(temperatures[i], 1));
    }
  }
#endif
  present(CHILD_ID_POMPE, S_BINARY, F("Pompe"));
  present(CHILD_ID_CUVE_HAUT, S_BINARY, F("Plein cuve"));
  present(CHILD_ID_CUVE_BAS, S_BINARY, F("Vide cuve"));
  present(CHILD_ID_CUVE_PRINCIPALE_PLEINE, S_BINARY, F("Plein cuve Principale"));
  present(CHILD_ID_FORCAGE_POMPE, S_BINARY, F("Forcage pompe"));
  present(CHILD_ID_CUVE_PRINCIPALE_PLEINE_LU, S_BINARY, F("Plein cuve Principale (Lu)"));
  // Pour avoir le message en mqtt, on envoie l'état lu de la cuve principale pleine
  send(cuvePrincipalePleineLuMsg.set(false, 0));
}

#if defined(CUVE_BLEUE)
/**
 * @brief Lit et accumule la température d'une sonde DS18B20.
 * @param sensorIndex Indice de la sonde, de 0 à 2.
 * @return true si la mesure est valide et a été ajoutée à la moyenne,
 *         false si l'indice est invalide ou si la lecture a échoué.
 */
bool processTemperature(uint8_t sensorIndex)
{
  bool retVal = false;

  if (sensorIndex < 3)
  {
    float temp = dsTemp.getTempC(temperatureAddresses[sensorIndex]);
    if (!isnan(temp) && (temp > -127.0) && (temp < 80.0))
    {
      temperatures[sensorIndex] = temp;
      temperatureAverage[sensorIndex].addSample(temp);
      Serial.print(F("T["));
      Serial.print(sensorIndex);
      Serial.print(F("] : "));
      Serial.println(temp);
      retVal = true;
    }
    else
    {
      Serial.print(F("Erreur T["));
      Serial.print(sensorIndex);
      Serial.print(F("] : "));
      Serial.println(temp);
      retVal = false;
    }
  }

  return retVal;
}
#endif

/** États du cycle de mesure et d'attente. */
enum Etat
{
  /** Lance la demande de température des sondes. */
  FIRST_STAGE,
  /** Attend la fin du délai de conversion des sondes. */
  ATTENTE_FIRST_STAGE,
  /** Lit les températures, les niveaux et pilote la pompe. */
  SECOND_STAGE,
  /** Attend l'écoulement du reste du cycle. */
  ATTENTE_SECOND_STAGE
};

/**
 * @brief Exécute l'automate de mesure et maintient les communications RF.
 * @details Alterne les phases de démarrage des mesures, de lecture et d'attente,
 * puis transmet périodiquement l'état du nœud et traite les paquets reçus.
 */
void loop()
{
  /** Délai laissé aux sondes avant lecture, en millisecondes. */
  static const long preReadMs = 1000;
  /** Indique les premiers relevés depuis le démarrage. */
  static bool startup = true;
  /** Compteur de cycles pour la moyenne de six minutes. */
  static uint8_t cycleCount = 0;
  /** Horodatage du début de l'état courant. */
  static unsigned long tempsPrecedent = 0;
  /** État courant de l'automate de mesure. */
  static Etat etatActuel = FIRST_STAGE;

  unsigned long tempsActuel = millis();

  switch (etatActuel)
  {
  case FIRST_STAGE:
    firstStage();
    tempsPrecedent = tempsActuel; // On note l'heure de début d'attente
    etatActuel = ATTENTE_FIRST_STAGE;
    break;

  case ATTENTE_FIRST_STAGE:
    if (tempsActuel - tempsPrecedent >= preReadMs)
    { // On attend 1 seconde avant de passer à la deuxième étape
      etatActuel = SECOND_STAGE;
    }
    break;

  case SECOND_STAGE:
    cycleCount++;
    if (cycleCount >= cycleCountSize)
    {
      cycleCount = 0;
    }
    secondStage(startup || (cycleCount == 0));
    if (startup)
    {
      startup = false;
    }
    tempsPrecedent = tempsActuel; // On réinitialise le chrono
    etatActuel = ATTENTE_SECOND_STAGE;
    break;

  case ATTENTE_SECOND_STAGE:
    if (tempsActuel - tempsPrecedent >= cycleMs - preReadMs)
    {
      etatActuel = FIRST_STAGE; // On recommence le cycle
    }
    break;
  }

  loopMyRF24Mesh();
}

/**
 * @brief Lance la première phase du cycle de mesure.
 * @details Demande une conversion de température aux sondes DS18B20, pour
 * CUVE_BLEUE uniquement.
 */
void firstStage()
{
  // Serial.println(F("First stage"));
#if defined(CUVE_BLEUE)
  if (hasTemperatureSensor)
  {
    dsTemp.requestTemperatures();
  }
#endif
}

/**
 * @brief Lit les capteurs et met à jour la commande de la pompe.
 * @param sendValues `true` pour publier les moyennes de température et l'état complet.
 * @details Lit les sondes OneWire et les niveaux de cuve, applique la logique de
 * pompe, puis publie les changements ou les relevés demandés.
 */
void secondStage(bool sendValues)
{
  // Serial.println(F("Second stage"));
#if defined(CUVE_BLEUE)
  if (hasTemperatureSensor)
  {
    for (uint8_t i = 0; i < 3; i++)
    {
      processTemperature(i);
    }
  }
#endif
  /** Dernier état haut transmis, mémorisé entre deux cycles. */
  static bool cuvePleineMemo = false;
  /** Dernier état bas transmis, mémorisé entre deux cycles. */
  static bool cuveVideMemo = true;
  /** Dernier état de la pompe appliqué, mémorisé entre deux cycles. */
  static bool pompeOnMemo = false;

  /** Niveau haut lu sur l'entrée numérique, avec logique active à l'état haut. */
  bool cuveHaut = digitalRead(PIN_CUVE_HAUT) == HIGH;
  /** Niveau bas lu sur l'entrée numérique, avec logique inversée. */
  bool cuveBas = digitalRead(PIN_CUVE_BAS) != HIGH;
  /** État demandé courant de la pompe avant application. */
  bool pompeOn = pompeOnMemo;

  if (cuvePleineMemo != cuveHaut)
  {
    cuvePleineMemo = cuveHaut;
    send(cuveHautMsg.set(cuveHaut, 0));
  }
  if (cuveVideMemo != cuveBas)
  {
    cuveVideMemo = cuveBas;
    send(cuveBasMsg.set(cuveBas, 0));
  }

  updatePumpState(cuveHaut, cuveBas, pompeOn);

  if (pompeOn != pompeOnMemo)
  {
    pompeOnMemo = pompeOn;
    send(pompeMsg.set(pompeOn, 0));
  }
#ifdef MY_DEBUG
  Serial.print(F("Haut: lu = "));
  Serial.print(digitalRead(PIN_CUVE_HAUT));
  Serial.print(F(", plein = "));
  Serial.println(cuveHaut);
  Serial.print(F("Bas: lu = "));
  Serial.print(digitalRead(PIN_CUVE_BAS));
  Serial.print(F(", vide = "));
  Serial.println(cuveBas);
  Serial.print(F("Pompe: "));
  Serial.println(pompeOn);
#endif

  if (sendValues)
  {
#if defined(CUVE_BLEUE)
    for (uint8_t i = 0; i < 3; i++)
    {
      if (temperatureAverage[i].sampleCount() > cycleCountSize / 2)
      {
        send(temperatureMsg[i].set(temperatureAverage[i].average(), 1));
      }
    }
#endif
    send(cuveBasMsg.set(cuveBas, 0));
    send(cuveHautMsg.set(cuveHaut, 0));
    send(pompeMsg.set(pompeOn, 0));
    send(cuvePrincipalePleineLuMsg.set(cuvePrincipalePleine, 0));
    send(forcagePompeMsg.set(forcagePompe, 0));
  }
}

/**
 * @brief Traite les commandes reçues du contrôleur.
 * @param message Message MySensors reçu.
 * @details Seuls les messages V_STATUS destinés au forçage de la pompe ou à
 * l'état « cuve principale pleine » modifient l'état local.
 */
void receive(const MyMessage &message)
{
  // We only expect one type of message from controller. But we better check anyway.
  /*
  Serial.print(F("message reçu, type = "));
  Serial.print(message.getType());
  Serial.print(F(", sensor = "));
  Serial.print(message.getSensor());
  Serial.print(F(", value = "));
  Serial.println(message.getBool());
  */
  if (message.getType() == V_STATUS)
  {
    //Serial.println(message.getSensor());
    switch (message.getSensor())
    {
    default:
    case CHILD_ID_CUVE_HAUT:
    case CHILD_ID_CUVE_BAS:
    case CHILD_ID_POMPE:
      break;
    case CHILD_ID_CUVE_PRINCIPALE_PLEINE:
      cuvePrincipalePleine = message.getBool();
#ifdef MY_DEBUG
      Serial.print(F("cuvePrincipalePleine = "));
      Serial.print(cuvePrincipalePleine);
#endif
      break;
    case CHILD_ID_FORCAGE_POMPE:
      forcagePompe = message.getBool();
#ifdef MY_DEBUG
      Serial.print(F("forcagePompe = "));
      Serial.print(forcagePompe);
#endif
      break;
    }
  }
}
