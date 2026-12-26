// ============================================================
// Pulsarf_ciftmotor_claude.ino (Yumuşak Rampa + EC808D / NEMA 17 + Servo Tetik)
// balon_takip_pid.py ile birlikte çalışır (115200 baud).
//
// Protokol (PC -> Arduino):
//   "<dy,dx>"  dy -> mY (pin 2/5, Y ekseni / NEMA 17), dx -> mX (pin 4/3, X ekseni)
//   "<0,0>"    = ivmeli (yumuşak) duruş
//   "<ATES>"   = tetik servosu pin 9 -> 45 derece, sonra 0 derece
// ============================================================

#include <AccelStepper.h>
#include <Servo.h>
#include <stdlib.h>

#define DIR_Y     2
#define STEP_Y    5
#define DIR_X     4
#define STEP_X    3
#define SERVO_PIN 9
#define IF_TYPE   1   // AccelStepper::DRIVER (STEP/DIR sürücü)

// Hız limitleri (adım/sn)
const float MAX_SPEED_X = 500.0f;
const float MAX_SPEED_Y = 310.0f; // NEMA 17 için bir tık artırılmış başlangıç (gerekirse 75-140f)

// İvme / yavaşlama rampaları (adım/sn²)
const float ACCEL_Y = 340.0f;
const float ACCEL_X = 450.0f;

// Servo tetik açıları ve dönüş süresi
const int SERVO_BEKLEME_ACI = 0;
const int SERVO_TETIK_ACI   = 45;
const unsigned long SERVO_DONUS_SURESI_MS = 350;

// Bu kadar ms komut gelmezse yumuşakça dur (0 = kapalı).
const unsigned long KOMUT_ZAMAN_ASIMI_MS = 1000;
const unsigned int MAX_TAMPON = 24;

AccelStepper mX(IF_TYPE, STEP_X, DIR_X);
AccelStepper mY(IF_TYPE, STEP_Y, DIR_Y);
Servo tetikServo;

char buf[MAX_TAMPON + 1];
unsigned int bufIdx = 0;
bool okuyor = false;
unsigned long sonKomut = 0;

bool duruyorY = true;
bool duruyorX = true;

bool servoTetikte = false;
unsigned long servoTetikZamani = 0;

void eksenDurdur(AccelStepper &m, bool &duruyor) {
  if (!duruyor) {
    if (m.speed() == 0.0f) {
      m.moveTo(m.currentPosition());
    } else {
      m.stop();   // Ani fren yerine ACCEL rampasıyla yumuşak duruş
    }
    duruyor = true;
  }
}

void eksenGoreliGit(AccelStepper &m, long adim, float accel, bool &duruyor) {
  if (adim == 0) {
    eksenDurdur(m, duruyor);
    return;
  }

  float v = m.speed();
  if ((v > 0.0f && adim > 0) || (v < 0.0f && adim < 0)) {
    long frenAdimi = (long)((v * v) / (2.0f * accel)) + 1;
    if (labs(adim) <= frenAdimi) {
      eksenDurdur(m, duruyor);
      return;
    }
  }

  duruyor = false;
  m.moveTo(m.currentPosition() + adim);
}

void dur() {
  eksenDurdur(mY, duruyorY);
  eksenDurdur(mX, duruyorX);
}

void tetikServoBaslat() {
  tetikServo.write(SERVO_TETIK_ACI);
  servoTetikte = true;
  servoTetikZamani = millis();
  Serial.println("SERVO_ATES_45");
}

void komutIsle() {
  // "<ATES>" komutu: servoyu 45 dereceye çevirir, süre dolunca 0 dereceye döner.
  if (strcmp(buf, "ATES") == 0) {
    tetikServoBaslat();
    return;
  }

  // "<dy,dx>" biçimi: önce Y (mY), sonra X (mX).
  char *virgul = nullptr;
  long dy = strtol(buf, &virgul, 10);
  if (virgul == buf || virgul == nullptr) {
    return;
  }
  while (*virgul == ' ' || *virgul == '\t') {
    virgul++;
  }
  if (*virgul != ',') {
    return;
  }

  char *bitis = nullptr;
  long dx = strtol(virgul + 1, &bitis, 10);
  if (bitis == virgul + 1 || bitis == nullptr) {
    return;
  }
  while (*bitis == ' ' || *bitis == '\t') {
    bitis++;
  }
  if (*bitis != '\0') {
    return;
  }

  if (dy == 0 && dx == 0) {
    dur();
    sonKomut = 0;
    return;
  }

  sonKomut = millis();
  eksenGoreliGit(mY, dy, ACCEL_Y, duruyorY);
  eksenGoreliGit(mX, dx, ACCEL_X, duruyorX);
}

void setup() {
  Serial.begin(115200);

  mX.setMaxSpeed(MAX_SPEED_X);
  mX.setAcceleration(ACCEL_X);
  mX.setMinPulseWidth(5);

  mY.setMaxSpeed(MAX_SPEED_Y);
  mY.setAcceleration(ACCEL_Y);
  mY.setMinPulseWidth(5);

  tetikServo.attach(SERVO_PIN);
  tetikServo.write(SERVO_BEKLEME_ACI);
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();

    if (c == '<') {
      bufIdx = 0;
      okuyor = true;
    } else if (c == '>') {
      if (okuyor) {
        buf[bufIdx] = '\0';
        komutIsle();
      }
      bufIdx = 0;
      okuyor = false;
    } else if (okuyor) {
      if (bufIdx < MAX_TAMPON) {
        buf[bufIdx++] = c;
      } else {
        bufIdx = 0;
        okuyor = false;
      }
    }
  }

  if (servoTetikte && (millis() - servoTetikZamani >= SERVO_DONUS_SURESI_MS)) {
    tetikServo.write(SERVO_BEKLEME_ACI);
    servoTetikte = false;
    Serial.println("SERVO_SIFIR_0");
  }

  if (KOMUT_ZAMAN_ASIMI_MS > 0 && sonKomut != 0 &&
      millis() - sonKomut > KOMUT_ZAMAN_ASIMI_MS) {
    dur();
    sonKomut = 0;
  }

  // run() her döngüde ivme ve yavaşlama eğrisini hesaplayarak adım üretir
  mY.run();
  mX.run();
}