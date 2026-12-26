const int SENSOR_PIN = A3;
const int IN1 = 7;
const int IN2 = 8;

const float SIFIR_VOLTAJ = 0.54; // Senin sensörün boşta okuduğu tam değer

// Senin test değerlerine göre güncellenmiş basınç aralığı (mbar)
const float MIN_BASINC = 1.5;   // Bu basınç ve altında tam hız (%100)
const float MAX_BASINC = 10.0;  // Bu basınç ve üstünde en yavaş (%45)

// Hız sınırları (Yüzde olarak: %0 - %100 arası)
const int MIN_HIZ_YUZDE = 45;
const int MAX_HIZ_YUZDE = 100;

// Yazılımsal PWM periyodu (20 ms = 20000 us -> 50 Hz)
const unsigned long PWM_PERIYOT = 20000;

unsigned long sonSerialZaman = 0;

void setup() {
  Serial.begin(9600);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  digitalWrite(IN2, LOW); // Yön sabit ileri
}

void loop() {
  int ham = analogRead(SENSOR_PIN);
  float voltaj = ham * (5.0 / 1023.0);
  float mbar = (voltaj - SIFIR_VOLTAJ) * (50.0 / 3.0);
  if (mbar < 0) mbar = 0;

  // Basınç arttıkça hız yüzdesini %100'den %45'e düşür
  int hizYuzde = map(mbar * 10, MIN_BASINC * 10, MAX_BASINC * 10, MAX_HIZ_YUZDE, MIN_HIZ_YUZDE);
  hizYuzde = constrain(hizYuzde, MIN_HIZ_YUZDE, MAX_HIZ_YUZDE);

  // Yazılımsal PWM sinyali üret (D7 üzerinden)
  unsigned long acikSure = (PWM_PERIYOT * hizYuzde) / 100;
  unsigned long kapaliSure = PWM_PERIYOT - acikSure;

  digitalWrite(IN1, HIGH);
  delayMicroseconds(acikSure);

  if (kapaliSure > 0) {
    digitalWrite(IN1, LOW);
    delayMicroseconds(kapaliSure);
  }

  // Seri monitöre saniyede 4 kez yazdır
  if (millis() - sonSerialZaman >= 250) {
    sonSerialZaman = millis();
    Serial.print("Basinc: ");
    Serial.print(mbar, 1);
    Serial.print(" mbar | Hiz: %");
    Serial.println(hizYuzde);
  }
}