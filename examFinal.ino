#include <Adafruit_seesaw.h>
#include <MeAuriga.h>
#include <Wire.h>

#define NB_IR 5
#define LEDPIN 44
#define LEDNUM 12
#define PULSE 9
#define RATIO 39.267
#define DIAMETER 6.5
#define NORM 1000.0

Adafruit_seesaw ss;
MeRGBLed led(PORT0, LEDNUM);
MeEncoderOnBoard encoderRight(SLOT1);
MeEncoderOnBoard encoderLeft(SLOT2);

float distParcourue = 0.0;
unsigned long ledTimer = 0;
bool ledToggle = false;
unsigned long finMesureStart = 0;

struct Capteur {
  int valeurMin = 1023;
  int valeurMax = 0;
  int valeurLue = 512;
  int seuilNormalise = 900;
  int valeurNormalisee = 500;
  bool onLine = false;
};

Capteur capteurs[NB_IR];

enum State {
  INACTIF,
  MESURE,
  FIN_MESURE
};

State currentState = INACTIF;

void setup() {
  Serial.begin(115200);
  led.setpin(LEDPIN);

  encoderConfig();

  if (!ss.begin()) {
    Serial.println("Erreur Seesaw !");
    while (1)
      ;
  }

  Serial.println("LyneTracker connecté");
  clearLeds();
}

#pragma region INTERRUPTION_GYRO

// ********* INTERRUPTIONS ***********

void rightEncoderInterrupt(void) {
  if (digitalRead(encoderRight.getPortB()) == 0) {
    encoderRight.pulsePosMinus();
  } else {
    encoderRight.pulsePosPlus();
    ;
  }
}

void leftEncoderInterrupt(void) {
  if (digitalRead(encoderLeft.getPortB()) == 0) {
    encoderLeft.pulsePosMinus();
  } else {
    encoderLeft.pulsePosPlus();
  }
}

// ************* DÉBUT ************

void encoderConfig() {
  attachInterrupt(encoderRight.getIntNum(), rightEncoderInterrupt, RISING);
  attachInterrupt(encoderLeft.getIntNum(), leftEncoderInterrupt, RISING);

  encoderRight.setPulse(PULSE);
  encoderLeft.setPulse(PULSE);

  encoderRight.setRatio(RATIO);
  encoderLeft.setRatio(RATIO);

  encoderRight.setPosPid(1.8, 0, 1.2);
  encoderLeft.setPosPid(1.8, 0, 1.2);

  encoderRight.setSpeedPid(0.18, 0, 0);
  encoderLeft.setSpeedPid(0.18, 0, 0);

  // DÉBUT : Ne pas modifier ce code!
  // Configuration de la fréquence du PWM
  // Copier-coller ce code si on désire
  // travailler avec les encodeurs
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);

  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
  // FIN : Ne pas modifier ce code!
}

void encoderLoop() {
  encoderLeft.loop();
  encoderRight.loop();
}

void offMotors() {
  encoderLeft.setMotorPwm(0);
  encoderRight.setMotorPwm(0);
}

#pragma endregion


float getDistanceCM() {
  float l = (fabs(encoderLeft.getPulsePos()) / (PULSE * RATIO)) * (DIAMETER * PI);
  float r = (fabs(encoderRight.getPulsePos()) / (PULSE * RATIO)) * (DIAMETER * PI);
  return (l + r) / 2.0;
}

#pragma region LEDS
void clearLeds() {
  for (int i = 0; i < LEDNUM; i++) {
    led.setColor(i, 0, 0, 0);
  }
  led.show();
}
void ledsInactif() {
  clearLeds();

  led.setColor(1, 0, 0, 255);
  led.setColor(7, 0, 0, 255);

  for (int i = 0; i < NB_IR; i++) {
    if (capteurs[i].onLine)
      led.setColor(i + 2, 0, 255, 0);  
    else
      led.setColor(i + 2, 255, 0, 0); 
  }
  led.show();
}
void ledsClignote(uint8_t r1, uint8_t g1, uint8_t b1,
                  uint8_t r2, uint8_t g2, uint8_t b2,
                  unsigned long interval) {

  if (millis() - ledTimer >= interval) {
    ledTimer = millis();
    ledToggle = !ledToggle;

    for (int i = 0; i < LEDNUM; i++) {
      ledToggle
        ? led.setColor(i, r1, g1, b1)
        : led.setColor(i, r2, g2, b2);
    }
    led.show();
  }
}
#pragma endregion

#pragma region CAPTEURS
void sensorTask() {
  for (int i = 0; i < NB_IR; i++) {
    capteurs[i].valeurLue = ss.analogRead(i);

    if (capteurs[i].valeurLue < capteurs[i].valeurMin)
      capteurs[i].valeurMin = capteurs[i].valeurLue;

    if (capteurs[i].valeurLue > capteurs[i].valeurMax)
      capteurs[i].valeurMax = capteurs[i].valeurLue;
  }
}

void normaliserValeurs() {
  for (int i = 0; i < NB_IR; i++) {
    if (capteurs[i].valeurMax > capteurs[i].valeurMin) {
      capteurs[i].valeurNormalisee =
        (capteurs[i].valeurLue - capteurs[i].valeurMin) * NORM / (capteurs[i].valeurMax - capteurs[i].valeurMin);
    }
  }
}

void trackLine() {
  for (int i = 0; i < NB_IR; i++) {
    capteurs[i].onLine =
      (capteurs[i].valeurNormalisee < capteurs[i].seuilNormalise);
  }
}
#pragma endregion

#pragma region CONVERSION
int convertirCodeCapteur(Capteur* capteurs) {
  int code = 0;

  for (int i = 0; i < NB_IR; i++) {
    code <<= 1;
    if (capteurs[i].onLine) {
      code |= 1;
    }
  }
  return code;
}
#pragma endregion

#pragma region FONCTIONSETATS
void fctInactif() {
  ledsInactif();
  int codeIR = convertirCodeCapteur(capteurs);

  Serial.print("INACTIF | Code IR : ");
  Serial.println(codeIR, BIN);

  if (codeIR == 0b10101) {
    encoderLeft.setPulsePos(0);
    encoderRight.setPulsePos(0);
    currentState = MESURE;
  }
}

void fctMesure() {
  int codeIR = convertirCodeCapteur(capteurs);
  distParcourue = getDistanceCM();

  ledsClignote(255, 255, 255, 0, 0, 255, 500);
  Serial.print("MESURE | Code IR : ");
  Serial.println(codeIR, BIN);

  if (codeIR == 0b01010) {
    offMotors();
    currentState = FIN_MESURE;
    finMesureStart = millis();
  }
}

void fctFinMesure() {
  int rate = 5000;
  unsigned long ct = millis();

  static bool firstTime = true;
  ledsClignote(0, 255, 0, 255, 0, 0, 250);

  if (firstTime) {
    Serial.println("FIN_MESURE...");
    Serial.print("dist : ");
    Serial.print(distParcourue);
    Serial.println("cm");
    firstTime = false;
  }

  if (ct - finMesureStart >= rate) {
    Serial.println("Retour à INACTIF");
    currentState = INACTIF;
    firstTime = true;
  }
}
#pragma endregion

#pragma region STATEMANAGER
void stateManager() {
  switch (currentState) {
    case INACTIF:
      fctInactif();
      break;
    case MESURE:
      fctMesure();
      break;
    case FIN_MESURE:
      fctFinMesure();
      break;
  }
}
#pragma endregion

void start() {
  sensorTask();
  normaliserValeurs();
  trackLine();
}

void loop() {
  encoderLoop();
  start();
  stateManager();
}
