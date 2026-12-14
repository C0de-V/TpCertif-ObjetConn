#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// --- BLE ---
const char DEVICE_NAME[]  = "LanderESP32";
const char SERVICE_UUID[] = "df0a1236-f7ce-4f49-8ca1-3677b84b58c0";
const char TEL_UUID[]     = "563a715c-d3c5-4817-9e6d-ee6aec89e222";
const char CTRL_UUID[]    = "563a715c-d3c5-4817-9e6d-ee6aec89e223";

// --- BROCHES ---
const int LCD_ADDR = 0x27;
const int MPU_ADDR = 0x68;

const int PIN_LEDS[5]     = {13, 14, 26, 33, 32};
const int PIN_BUZZER      = 4;
const int PIN_BOUTON      = 5;

const int PIN_DS          = 23;
const int PIN_SHCP        = 18;
const int PIN_STCP        = 19;
const int PIN_CHIFFRES[4] = {17, 15, 27, 25};

LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);

BLECharacteristic *pCtrlChar = NULL;
BLECharacteristic *pTelChar  = NULL;

// --- 7 SEGMENTS ---
const byte CHIFFRES[10] = {
  0b00111111, 0b00000110, 0b01011011, 0b01001111, 0b01100110,
  0b01101101, 0b01111101, 0b00000111, 0b01111111, 0b01101111
};

const byte L_P = 0b01110011;
const byte L_r = 0b00110001;
const byte L_E = 0b01111001;
const byte L_t = 0b01111000;
const byte L_A = 0b01110111;
const byte L_S = 0b01101101;
const byte L_F = 0b01110001;
const byte L_I = 0b00110000;
const byte L_L = 0b00111000;
const byte L_O = 0b00111111;

byte affichage[4] = {L_P, L_r, L_E, L_t};
int chiffreActif = 0;
unsigned long tempsDernierChiffre = 0;

// --- VARIABLES ---
bool piConnecte = false;
int angleRoll = 0;
float angleDepart = 0;
int boutonAppuye = 0;

String etatMission = "WAIT";
String dernierEtatPi = "WAIT";
int altitude = 0;
int vitesseV = 0;
int vitesseH = 0;
int distanceCible = 0;
int carburant = 100;
int alerteVitesse = 0;
int alerteBord = 0;

unsigned long tempsDebutSonFin = 0;
unsigned long tempsDernierEnvoi = 0;
unsigned long tempsDernierLcd = 0;
const unsigned long DELAI_RETOUR_PRET_MS = 15000;

// --- CALLBACKS BLE ---
class ServerCallbacks : public BLEServerCallbacks {
public:
  void onConnect(BLEServer *pServer) {
    piConnecte = true;
    Serial.println("Pi connecte en BLE.");
  }

  void onDisconnect(BLEServer *pServer) {
    piConnecte = false;
    etatMission = "WAIT";
    dernierEtatPi = "WAIT";
    alerteBord = 0;
    alerteVitesse = 0;
    Serial.println("Pi deconnecte, relance advertising.");
    pServer->getAdvertising()->start();
  }
};

class TelemetryCallbacks : public BLECharacteristicCallbacks {
public:
  void onWrite(BLECharacteristic *pCharacteristic) {
    byte *data = pCharacteristic->getData();
    String message = "";
    for (int i = 0; i < pCharacteristic->getLength(); i++) {
      message += (char)data[i];
    }

    String morceaux[8];
    int caseActuelle = 0;
    for (int i = 0; i < message.length(); i++) {
      if (message[i] == ',') {
        caseActuelle++;
      } else if (caseActuelle < 8) {
        morceaux[caseActuelle] += message[i];
      }
    }

    if (caseActuelle == 7) {
      String nouvelEtat = morceaux[0];
      if (nouvelEtat != dernierEtatPi) {
        dernierEtatPi = nouvelEtat;
        if (nouvelEtat == "PASS" || nouvelEtat == "FAIL" || nouvelEtat == "STOP") {
          tempsDebutSonFin = millis();
        }
        etatMission = nouvelEtat;
      } else if (nouvelEtat == "FLY" || nouvelEtat == "WAIT") {
        etatMission = nouvelEtat;
      }

      altitude      = morceaux[1].toInt();
      vitesseV      = morceaux[2].toInt();
      vitesseH      = morceaux[3].toInt();
      distanceCible = morceaux[4].toInt();
      carburant     = morceaux[5].toInt();
      alerteVitesse = morceaux[6].toInt();
      alerteBord    = morceaux[7].toInt();
    }
  }
};

ServerCallbacks serverCallbacks;
TelemetryCallbacks telemetryCallbacks;

// --- INITIALISATION ---
void initialiserBroches() {
  for (int i = 0; i < 5; i++) {
    pinMode(PIN_LEDS[i], OUTPUT);
    digitalWrite(PIN_LEDS[i], HIGH);
  }
  delay(500);
  for (int i = 0; i < 5; i++) {
    digitalWrite(PIN_LEDS[i], LOW);
  }

  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_BOUTON, INPUT_PULLUP);

  pinMode(PIN_DS, OUTPUT);
  pinMode(PIN_SHCP, OUTPUT);
  pinMode(PIN_STCP, OUTPUT);
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_CHIFFRES[i], OUTPUT);
    digitalWrite(PIN_CHIFFRES[i], LOW);
  }
}

int lireAngleRoll() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6, true);

  int16_t rawAccX = Wire.read() << 8 | Wire.read();
  int16_t rawAccY = Wire.read() << 8 | Wire.read();
  int16_t rawAccZ = Wire.read() << 8 | Wire.read();

  float accY = rawAccY / 16384.0;
  float accZ = rawAccZ / 16384.0;

  float rollBrut = -(atan2(accY, accZ) * 180.0 / PI);
  float roll = rollBrut - angleDepart;

  if (roll < -90) roll = -90;
  if (roll > 90)  roll = 90;
  return round(roll);
}

void initialiserMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  delay(50);
  angleDepart = 0;
  angleDepart = lireAngleRoll();
}

void setupBLE() {
  BLEDevice::init(DEVICE_NAME);
  BLEDevice::setMTU(128);

  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(&serverCallbacks);

  BLEService *pService = pServer->createService(SERVICE_UUID);

  pCtrlChar = pService->createCharacteristic(
    CTRL_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pCtrlChar->addDescriptor(new BLE2902());

  pTelChar = pService->createCharacteristic(
    TEL_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_WRITE
  );
  pTelChar->setCallbacks(&telemetryCallbacks);

  pService->start();

  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->start();
}

// --- BUZZER ---
void couperSon() {
  noTone(PIN_BUZZER);
}

void sonAlerteBord() {
  if ((millis() / 100) % 2 == 0) {
    tone(PIN_BUZZER, 2500);
  } else {
    noTone(PIN_BUZZER);
  }
}

void sonAlerteVitesse() {
  if ((millis() / 150) % 2 == 0) {
    tone(PIN_BUZZER, 1800);
  } else {
    noTone(PIN_BUZZER);
  }
}

void sonReussite() {
  unsigned long tempsEcoule = millis() - tempsDebutSonFin;
  if (tempsEcoule < 200) {
    tone(PIN_BUZZER, 1000);
  } else if (tempsEcoule < 400) {
    tone(PIN_BUZZER, 1500);
  } else {
    noTone(PIN_BUZZER);
  }
}

void sonCrash() {
  unsigned long tempsEcoule = millis() - tempsDebutSonFin;
  if (tempsEcoule < 1200) {
    tone(PIN_BUZZER, 300);
  } else {
    noTone(PIN_BUZZER);
  }
}

void gererBuzzer() {
  if (!piConnecte || etatMission == "WAIT") {
    couperSon();
    return;
  }

  if (etatMission == "FLY" && alerteBord > 0) {
    sonAlerteBord();
  } else if (etatMission == "FLY" && alerteVitesse == 1) {
    sonAlerteVitesse();
  } else if (etatMission == "PASS") {
    sonReussite();
  } else if (etatMission == "FAIL") {
    sonCrash();
  } else {
    couperSon();
  }
}

// --- AFFICHEUR 7 SEGMENTS ---
void afficherMot7Segments(byte c1, byte c2, byte c3, byte c4) {
  affichage[0] = c1;
  affichage[1] = c2;
  affichage[2] = c3;
  affichage[3] = c4;
}

void afficherAltitude7Segments(int alt) {
  if (alt < 0) alt = 0;
  if (alt > 9999) alt = 9999;

  affichage[0] = (alt >= 1000) ? CHIFFRES[(alt / 1000) % 10] : 0b00000000;
  affichage[1] = (alt >= 100)  ? CHIFFRES[(alt / 100) % 10]  : 0b00000000;
  affichage[2] = (alt >= 10)   ? CHIFFRES[(alt / 10) % 10]   : 0b00000000;
  affichage[3] = CHIFFRES[alt % 10];
}

void mettreAJour7Segments() {
  if (!piConnecte || etatMission == "WAIT") {
    afficherMot7Segments(L_P, L_r, L_E, L_t);
  } else if (etatMission == "PASS") {
    afficherMot7Segments(L_P, L_A, L_S, L_S);
  } else if (etatMission == "FAIL") {
    afficherMot7Segments(L_F, L_A, L_I, L_L);
  } else if (etatMission == "STOP") {
    afficherMot7Segments(L_S, L_t, L_O, L_P);
  } else {
    afficherAltitude7Segments(altitude);
  }
}

void rafraichir7Segments() {
  if (micros() - tempsDernierChiffre < 2000) return;
  tempsDernierChiffre = micros();

  for (int i = 0; i < 4; i++) {
    digitalWrite(PIN_CHIFFRES[i], LOW);
  }

  byte dessinInverse = ~affichage[chiffreActif];
  digitalWrite(PIN_STCP, LOW);
  shiftOut(PIN_DS, PIN_SHCP, MSBFIRST, dessinInverse);
  digitalWrite(PIN_STCP, HIGH);

  digitalWrite(PIN_CHIFFRES[chiffreActif], HIGH);
  chiffreActif = (chiffreActif + 1) % 4;
}

// --- LEDS ---
void gererLeds() {
  for (int i = 0; i < 5; i++) {
    digitalWrite(PIN_LEDS[i], LOW);
  }

  if (!piConnecte || etatMission == "WAIT") {
    int ledChoisie = 2;
    if (angleRoll < -25) ledChoisie = 0;
    else if (angleRoll < -8) ledChoisie = 1;
    else if (angleRoll > 25) ledChoisie = 4;
    else if (angleRoll > 8) ledChoisie = 3;

    digitalWrite(PIN_LEDS[ledChoisie], HIGH);
    return;
  }

  bool clignoteAllume = ((millis() / 150) % 2 == 0);

  if (alerteBord == 3) {
    if (clignoteAllume) {
      digitalWrite(PIN_LEDS[0], HIGH);
      digitalWrite(PIN_LEDS[4], HIGH);
    }
    return;
  }

  if (alerteBord == 1) {
    if (clignoteAllume) {
      digitalWrite(PIN_LEDS[0], HIGH);
    }
    return;
  }

  if (alerteBord == 2) {
    if (clignoteAllume) {
      digitalWrite(PIN_LEDS[4], HIGH);
    }
    return;
  }

  int ledChoisie = 2;
  if (distanceCible < -25) {
    ledChoisie = 0;
  } else if (distanceCible < -6) {
    ledChoisie = 1;
  } else if (distanceCible > 25) {
    ledChoisie = 4;
  } else if (distanceCible > 6) {
    ledChoisie = 3;
  }

  digitalWrite(PIN_LEDS[ledChoisie], HIGH);
}

// --- LCD ---
void mettreAJourLCD() {
  if (millis() - tempsDernierLcd < 200) return;
  tempsDernierLcd = millis();

  String ligne1 = "";
  String ligne2 = "";

  if (!piConnecte) {
    ligne1 = "Attente liaison";
    ligne2 = "Bluetooth Pi...";
  } else if (etatMission == "WAIT") {
    ligne1 = "Systeme pret!";
    ligne2 = "Pret decollage";
  } else if (etatMission == "PASS") {
    ligne1 = "MISSION REUSSIE!";
    ligne2 = "";
  } else if (etatMission == "FAIL") {
    ligne1 = "MISSION ECHOUEE!";
    ligne2 = "";
  } else if (etatMission == "STOP") {
    ligne1 = "MISSION ARRETEE";
    ligne2 = "";
  } else {
    ligne1 = "F:" + String(carburant) + "% Ang:" + String(angleRoll);
    if (alerteVitesse == 1) {
      if (ligne1.length() <= 13) ligne1 += " !V";
      else ligne1 += "!V";
    }
    ligne2 = "Vx:" + String(vitesseH) + " Vy:" + String(vitesseV);
  }

  while (ligne1.length() < 16) ligne1 += " ";
  while (ligne2.length() < 16) ligne2 += " ";

  lcd.setCursor(0, 0);
  lcd.print(ligne1);
  lcd.setCursor(0, 1);
  lcd.print(ligne2);
}

// --- SETUP & LOOP ---
void setup() {
  Serial.begin(115200);

  initialiserBroches();

  Wire.begin(21, 22);
  lcd.init();
  lcd.backlight();

  initialiserMPU6050();
  setupBLE();
}

void loop() {
  rafraichir7Segments();

  if ((etatMission == "PASS" || etatMission == "FAIL" || etatMission == "STOP") &&
      (millis() - tempsDebutSonFin >= DELAI_RETOUR_PRET_MS)) {
    etatMission = "WAIT";
    alerteBord = 0;
    alerteVitesse = 0;
  }

  if (millis() - tempsDernierEnvoi >= 50) {
    tempsDernierEnvoi = millis();

    angleRoll = lireAngleRoll();

    if (digitalRead(PIN_BOUTON) == LOW) boutonAppuye = 1;
    else boutonAppuye = 0;

    gererLeds();
    gererBuzzer();

    if (piConnecte) {
      String msg = String(angleRoll) + "," + String(boutonAppuye);
      pCtrlChar->setValue(msg.c_str());
      pCtrlChar->notify();
    }
  }

  mettreAJour7Segments();
  mettreAJourLCD();
}