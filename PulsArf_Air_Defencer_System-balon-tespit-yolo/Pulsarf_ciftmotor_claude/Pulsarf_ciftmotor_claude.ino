// ============================================================
// Pulsarf_ciftmotor_claude.ino
// Pulsarf_ciftmotor.ino'nun düzeltilmiş hali. balon_takip_pid.py ile birlikte çalışır.
//
// Protokol (PC -> Arduino, 115200 baud):
//   "<dy,dx>"    dy, dx = motorun ŞU ANKİ konumuna göre GÖRELİ adım sayısı (önce Y, sonra X)
//   "<0,0>"      = olduğun yerde dur
//   "<ATES>"     = tek vuruş: tetiği çek ve bırak ("ATES_OK" yanıtı döner)
//   "<SERI_AC>"  = seri (aralıksız) ateşleme modunu başlat ("SERI_OK" yanıtı döner)
//                  360° servoda aralıksız döner; 180° servoda her TETIK_SURE_MS'de
//                  SERVO_BEKLE_ACI <-> SERVO_ATES_ACI ileri-geri süpürür.
//                  PC'nin heartbeat olarak SERI_MAX_SURE_MS içinde tekrar yollaması gerekir.
//   "<SERI_DUR>" = seri modu güvenli şekilde durdur ("SERI_DUR_OK" yanıtı döner)
//
// Orijinale göre değişenler:
//   1) <0,0> artık motoru durduruyor. Orijinalde MultiStepper::moveTo() tüm mesafeler 0
//      olunca hiçbir şey yapmıyordu; motor bir önceki hedefe gitmeye devam ediyordu
//      (balon merkezdeyken, hedef kaybolunca ve Python kapanınca durmuyordu).
//   2) Komut zaman aşımı: PC'den KOMUT_ZAMAN_ASIMI_MS boyunca komut gelmezse
//      (USB kablosu çıktı, program dondu) motorlar kendiliğinden durur.
//   3) '<' ile '>' dışındaki karakterler yok sayılır; bozuk veri gelirse tampon
//      sınırsız büyüyüp RAM'i doldurmaz.
// Pinler, hızlar ve motor sırası orijinalle aynı.
// ============================================================

#include <AccelStepper.h>
#include <MultiStepper.h>
#include <Servo.h>

// PIN ÇAKIŞMASINI ÖNLEMEK İÇİN PINLERİ DÜZELTTİK:
#define DIR_Y 2
#define STEP_Y 5
#define DIR_X 4
#define STEP_X 3
#define IF_TYPE 1   // AccelStepper::DRIVER (STEP/DIR sürücü)

// --- TETİK SERVO AYARLARI ---
// Pin 9: Timer1 pini, step motor pinleriyle (2,3,4,5) çakışmaz.
#define PIN_TETIK 9

// Scotch Yoke (İskoç boyunduruğu) mekanizmasında kullanılan tetik servosunun tipi:
//   0 = Standart 180° açısal (pozisyonel) servo.
//       Scotch Yoke kolunu 0° -> 180° -> 0° tam strok ileri itip geri çeker.
//       Her atışta aynı noktada durur, durma konumu kaymaz.
//   1 = 360° sürekli dönen (continuous rotation) servo.
//       writeMicroseconds ile hız kontrolü yapar: 1500us = DUR,
//       <ATES> gelince 1 tam tur süresi kadar dönüp tekrar DUR konumuna çekilir.
#define SERVO_360_MODU 1

#if SERVO_360_MODU == 0
  // --- 180° POZISYONEL SERVO ---
  const int SERVO_BEKLE_ACI = 0;             // Boşta bekleme açısı (derece)
  const int SERVO_ATES_ACI  = 180;           // Tetiği tam strok çeken açı (derece).
                                             // Mekanik sıkışma yaşanırsa 160-170 yapılabilir.
  const unsigned long TETIK_SURE_MS = 500;   // 180° tam yol alabilmesi için ~500 ms gerekir;
                                             // 250 ms yetmez (servo yarım yoldan dönerdi).
#else
  // --- 360° SÜREKLI DÖNEN SERVO ---
  const int SERVO_DUR_US = 1500;             // DUR (nötr) darbesi (us).
                                             // Boşta yavaş sürünme/dönme varsa 1480-1520 arası ince ayar.
  const int SERVO_DON_US = 2000;             // Tam hız dönüş darbesi (us).
                                             // Dönüş yönü ters çıkarsa 1000 yapılır.
  const unsigned long TETIK_SURE_MS = 850;   // 1 tam 360° turun süresi (ms).
                                             // Sahada --tetik-test ile tam başladığı yerde
                                             // duracak şekilde ince ayarlanacak.
#endif

// Seri mod açık kalır da USB koparsa sonsuza kadar dönmemesi için heartbeat zaman aşımı:
// bu süre içinde yeni <SERI_AC> gelmezse tetikDurdur() otomatik çağrılır.
const unsigned long SERI_MAX_SURE_MS = 5000;

const char ATES[]        = "ATES";
const char ATES_OK[]     = "ATES_OK";
const char SERI_AC[]     = "SERI_AC";
const char SERI_AC_OK[]  = "SERI_OK";
const char SERI_DUR[]    = "SERI_DUR";
const char SERI_DUR_OK[] = "SERI_DUR_OK";

// adım/sn. Motor yavaş tepki veriyorsa önce bunları artırın (bkz. Python'daki PID notları).
const float MAX_SPEED_X = 200;
const float MAX_SPEED_Y = 75;
// Not: MultiStepper ivme desteklemez, motorlar sabit MAX_SPEED ile döner.
// Bu iki değer şu an etkisiz; ileride MultiStepper yerine her motor için ayrı
// run() kullanılırsa işe yarar.
const float ACCEL_X = 800;
const float ACCEL_Y = 500;

// Bu kadar ms komut gelmezse dur. 0 yazarsanız zaman aşımı kapanır.
// Python takip ederken her karede komut yollar; merkezdeyken yollamaz ama
// o zaman zaten '<0,0>' ile durmuştur.
const unsigned long KOMUT_ZAMAN_ASIMI_MS = 1000;
const unsigned int MAX_TAMPON = 24;   // "<-2147483648,-2147483648>" bile sığar

AccelStepper mX(IF_TYPE, STEP_X, DIR_X);
AccelStepper mY(IF_TYPE, STEP_Y, DIR_Y);

MultiStepper steppers;
Servo tetikServo;

String buf = "";
bool okuyor = false;                 // '<' görüldü, '>' bekleniyor
unsigned long sonKomut = 0;          // son geçerli hareket komutunun zamanı (0 = bekleyen hareket yok)
bool tetikAktif = false;             // tek vuruş devam ediyor mu
unsigned long tetikBaslangic = 0;    // tek vuruş başlangıç zamanı (ms)
bool seriAktif = false;              // seri mod devam ediyor mu
unsigned long seriSonKomut = 0;      // son <SERI_AC> heartbeat zamanı (USB koparsa timeout)
unsigned long seriSonAdim = 0;       // 180° modunda son yön değişiminin zamanı
#if SERVO_360_MODU == 0
bool seriIleri = false;              // 180° modunda: true = ATES fazında, false = BEKLE fazında
#endif

void dur() {
  // setCurrentPosition: hedefi mevcut konuma çeker ve hızı 0 yapar -> motor bu adımda durur.
  mY.setCurrentPosition(mY.currentPosition());
  mX.setCurrentPosition(mX.currentPosition());
}

// Servoyu güvenli "durma/bekleme" konumuna çeker (moddan bağımsız yardımcı).
void servoBeklemeyeAl() {
#if SERVO_360_MODU == 0
  tetikServo.write(SERVO_BEKLE_ACI);
#else
  tetikServo.writeMicroseconds(SERVO_DUR_US);
#endif
}

// Servoya "ateş/dönüş" komutu verir (moddan bağımsız yardımcı).
void servoAteslemeyeAl() {
#if SERVO_360_MODU == 0
  tetikServo.write(SERVO_ATES_ACI);
#else
  tetikServo.writeMicroseconds(SERVO_DON_US);
#endif
}

void tetikBaslat() {
  // Seri mod aktifken tek vuruş istenirse yoksay (çakışmayı önle)
  if (seriAktif) {
    Serial.println(ATES_OK);
    return;
  }
  // Zaten tetik çekiliyken ikinci <ATES> gelirse mevcut atış süresini bozma
  if (tetikAktif) {
    Serial.println(ATES_OK);
    return;
  }
  tetikAktif = true;
  tetikBaslangic = millis();
  servoAteslemeyeAl();
  Serial.println(ATES_OK);   // Python --yazdir ile terminalde görünür
}

void tetikGuncelle() {
  if (!tetikAktif) return;
  if (millis() - tetikBaslangic >= TETIK_SURE_MS) {
    tetikAktif = false;
    servoBeklemeyeAl();
  }
}

void seriBaslat() {
  // Heartbeat: zaten seri modda isek sadece zaman damgasını yenile
  if (seriAktif) {
    seriSonKomut = millis();
    Serial.println(SERI_AC_OK);
    return;
  }
  // Tek vuruş devam ediyorsa onu kes
  tetikAktif = false;
  seriAktif = true;
  seriSonKomut = millis();
  seriSonAdim = millis();
#if SERVO_360_MODU == 0
  // 180° modda ileri-geri süpürmeye ATES fazında başla
  seriIleri = true;
  tetikServo.write(SERVO_ATES_ACI);
#else
  // 360° modda aralıksız döner, bir daha dokunmaya gerek yok
  tetikServo.writeMicroseconds(SERVO_DON_US);
#endif
  Serial.println(SERI_AC_OK);
}

void tetikDurdur() {
  seriAktif = false;
  tetikAktif = false;
  servoBeklemeyeAl();
  Serial.println(SERI_DUR_OK);
}

void seriGuncelle() {
  if (!seriAktif) return;

  // Güvenlik: USB kopmuşsa (yeni <SERI_AC> gelmemişse) sessizce dur.
  // PC muhtemelen bize erişemeyecek, bu yüzden SERI_DUR_OK basmıyoruz.
  if (millis() - seriSonKomut > SERI_MAX_SURE_MS) {
    seriAktif = false;
    servoBeklemeyeAl();
    return;
  }

#if SERVO_360_MODU == 0
  // 180° modda her TETIK_SURE_MS'de SERVO_BEKLE_ACI <-> SERVO_ATES_ACI süpür
  if (millis() - seriSonAdim >= TETIK_SURE_MS) {
    seriSonAdim = millis();
    seriIleri = !seriIleri;
    tetikServo.write(seriIleri ? SERVO_ATES_ACI : SERVO_BEKLE_ACI);
  }
  // 360° modda ise servo zaten DON_US ile aralıksız dönüyor, bir şey yapma.
#endif
}

void komutIsle() {
  // Tetik/seri paketleri: hareket komutu değil; sonKomut zaman aşımını etkilemez
  if (buf == ATES) {
    tetikBaslat();
    return;
  }
  if (buf == SERI_AC) {
    seriBaslat();
    return;
  }
  if (buf == SERI_DUR) {
    tetikDurdur();
    return;
  }

  int k = buf.indexOf(',');
  if (k <= 0) {
    return;                     // virgül yok / başta: bozuk komut
  }

  long dy = buf.substring(0, k).toInt();
  long dx = buf.substring(k + 1).toInt();
  sonKomut = millis();

  if (dy == 0 && dx == 0) {
    dur();                      // MultiStepper sıfır hareketi yok saydığı için elle durdur
    return;
  }

  // Sıra addStepper sırasıyla aynı olmalı: önce Y, sonra X
  long tgt[2] = {
    mY.currentPosition() + dy,
    mX.currentPosition() + dx
  };

  steppers.moveTo(tgt);
}

void setup() {
  Serial.begin(115200);

  // attach ÖNCESİ bekleme/dur darbesi yazılırsa açılışta:
  //   - 180° modda varsayılan 90° sıçraması olmaz
  //   - 360° modda servo kendi kendine dönmeye başlamaz
  servoBeklemeyeAl();
  tetikServo.attach(PIN_TETIK);

  mX.setMaxSpeed(MAX_SPEED_X);
  mX.setAcceleration(ACCEL_X);

  mY.setMaxSpeed(MAX_SPEED_Y);
  mY.setAcceleration(ACCEL_Y);

  steppers.addStepper(mY);      // tgt[0]
  steppers.addStepper(mX);      // tgt[1]
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '<') {
      buf = "";
      okuyor = true;
    }
    else if (c == '>') {
      if (okuyor) {
        komutIsle();
      }
      buf = "";
      okuyor = false;
    }
    else if (okuyor) {
      buf += c;
      if (buf.length() > MAX_TAMPON) {   // '>' hiç gelmedi: bozuk veri, at
        buf = "";
        okuyor = false;
      }
    }
  }

  // Güvenlik: PC sustuysa dur (bir kez)
  if (KOMUT_ZAMAN_ASIMI_MS > 0 && sonKomut != 0 &&
      millis() - sonKomut > KOMUT_ZAMAN_ASIMI_MS) {
    dur();
    sonKomut = 0;
  }

  // Tetik ve seri mod zamanlayıcıları — steppers.run()'ı bloklamadan, delay() kullanmadan
  tetikGuncelle();
  seriGuncelle();

  // Motorların hedefe ulaşabilmesi için her döngüde çağrılmalı
  steppers.run();
}
