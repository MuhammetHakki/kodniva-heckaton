#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>

constexpr uint8_t pwmBit = 14;
constexpr float girisSiniri = 35.0f;
constexpr uint32_t kareMs = 50;
constexpr float filtreKatsayisi = 0.18f;
constexpr uint8_t ilkOlcumSayisi = 10;

struct Eksen {
  uint8_t pin;
  int minUs;
  int maxUs;
  float minAci;
  float maxAci;
  float komut;
};

// Servo sınırları karttaki ISS gösterimiyle aynı. Hareket alanı
// mukavva mekanizmanın daha önce kullandığı komut sınırlarıyla kısıtlı.
Eksen yatay{4, 1050, 1950, 45, 135, 90};
Eksen dikey{5, 650, 2350, 65, 110, 90};

TwoWire imuHatti(1);
Adafruit_SSD1306 ortakEkran(128, 64, &Wire, -1);
Adafruit_SSD1306 *ekran = &ortakEkran;
constexpr uint8_t kimlikKaydi = 0x75;
constexpr uint8_t gucKaydi = 0x6B;
constexpr uint8_t ivmeAyarKaydi = 0x1C;
constexpr uint8_t ilkIvmeKaydi = 0x3B;
uint8_t imuAdresi = 0;
uint32_t sonSeriMs = 0;
bool ekranHazir = false;
bool kumandaHazir = false;
float filtreliSagSol = 0;
float filtreliIleriGeri = 0;
uint32_t sonEkranMs = 0;
bool olcumGecerli = true;

void durumGoster(const char *metin) {
  Serial.println(metin);
  if (!ekranHazir) return;
  ekran->clearDisplay();
  ekran->setCursor(0, 0);
  ekran->setTextSize(1);
  ekran->println(metin);
  ekran->display();
}

bool imuYaz(uint8_t adres, uint8_t kayit, uint8_t deger) {
  imuHatti.beginTransmission(adres);
  imuHatti.write(kayit);
  imuHatti.write(deger);
  return imuHatti.endTransmission() == 0;
}

bool imuOku(uint8_t adres, uint8_t kayit, uint8_t *veri, uint8_t uzunluk) {
  imuHatti.beginTransmission(adres);
  imuHatti.write(kayit);
  if (imuHatti.endTransmission(false) != 0 ||
      imuHatti.requestFrom(adres, uzunluk) != uzunluk) return false;
  for (uint8_t i = 0; i < uzunluk; ++i) veri[i] = imuHatti.read();
  return true;
}

bool imuBaslat() {
  for (uint8_t adres = 0x68; adres <= 0x69; ++adres) {
    uint8_t kimlik;
    if (!imuOku(adres, kimlikKaydi, &kimlik, 1) ||
        (kimlik != 0x68 && kimlik != 0x70)) continue;
    const uint8_t filtreKaydi = kimlik == 0x70 ? 0x1D : 0x1A;
    if (!imuYaz(adres, gucKaydi, 0x01) ||
        !imuYaz(adres, ivmeAyarKaydi, 0x00) ||
        !imuYaz(adres, filtreKaydi, 0x06)) continue;
    imuAdresi = adres;
    Serial.printf("IMU: 0x%02X | WHO_AM_I: 0x%02X | SDA=7 SCL=6\n",
                  unsigned(adres), unsigned(kimlik));
    return true;
  }
  return false;
}

bool egimOku(float &sagSol, float &ileriGeri) {
  uint8_t veri[6];
  if (!imuOku(imuAdresi, ilkIvmeKaydi, veri, sizeof(veri))) return false;
  float ivme[3];
  for (int i = 0; i < 3; ++i) {
    const int16_t ham =
        static_cast<int16_t>((uint16_t(veri[2*i]) << 8) | veri[2*i+1]);
    ivme[i] = ham * (9.80665f / 16384.0f);
  }
  const float x = ivme[0], y = ivme[1], z = ivme[2];
  const float buyukluk = hypotf(x, hypotf(y, z));
  if (buyukluk < 6.0f || buyukluk > 14.0f) return false;
  sagSol = atan2f(y, hypotf(x, z)) * 180.0f / PI;
  ileriGeri = atan2f(-x, hypotf(y, z)) * 180.0f / PI;
  return true;
}

void servoYaz(Eksen &eksen, float egim) {
  const float oran = constrain(egim / girisSiniri, -1.0f, 1.0f);
  const float hedef =
      90.0f + oran * (oran < 0 ? 90.0f - eksen.minAci : eksen.maxAci - 90.0f);
  const float hata = hedef - eksen.komut;
  if (fabsf(hata) >= 2.0f) eksen.komut += constrain(hata, -1.5f, 1.5f);
  const uint32_t darbe =
      lroundf(eksen.minUs + (eksen.maxUs - eksen.minUs) * eksen.komut / 180.0f);
  ledcWrite(eksen.pin, (darbe * (1UL << pwmBit) + 10000) / 20000);
}

void i2cTani() {
  for (uint8_t adres = 8; adres < 120; ++adres) {
    imuHatti.beginTransmission(adres);
    if (imuHatti.endTransmission() != 0) continue;
    Serial.printf("I2C: 0x%02X", unsigned(adres));
    if (adres == 0x68 || adres == 0x69) {
      uint8_t kimlik;
      if (imuOku(adres, kimlikKaydi, &kimlik, 1)) {
        Serial.printf(" | WHO_AM_I: 0x%02X", unsigned(kimlik));
      }
    }
    Serial.println();
  }
}

bool ekranBaslat(TwoWire &hat, uint8_t sda, uint8_t scl) {
  for (uint8_t adres = 0x3C; adres <= 0x3D; ++adres) {
    hat.beginTransmission(adres);
    if (hat.endTransmission() == 0) {
      Serial.printf("OLED: 0x%02X | SDA=%u SCL=%u\n",
                    unsigned(adres), unsigned(sda), unsigned(scl));
      return ekran->begin(SSD1306_SWITCHCAPVCC, adres, true, false);
    }
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  const bool imuHatHazir = imuHatti.begin(7, 6, 100000);
  ekranHazir = Wire.begin(8, 9, 100000) && ekranBaslat(Wire, 8, 9);
  if (ekranHazir) ekran->setTextColor(SSD1306_WHITE);
  else Serial.println("OLED bulunamadi (0x3C/0x3D).");

  const bool imuHazir = imuHatHazir && imuBaslat();

  if (!imuHazir) {
    durumGoster("IMU bulunamadi");
    while (imuHatHazir) {
      Serial.println("IMU bulunamadi | I2C SDA=7 SCL=6");
      i2cTani();
      delay(3000);
    }
    return;
  }

  durumGoster("IMU olcumu bekleniyor");
  uint8_t gecerliOrnek = 0;
  while (gecerliOrnek < ilkOlcumSayisi) {
    float sagSol, ileriGeri;
    gecerliOrnek = egimOku(sagSol, ileriGeri) ? gecerliOrnek + 1 : 0;
    delay(kareMs);
  }

  const bool yatayHazir = ledcAttach(yatay.pin, 50, pwmBit);
  const bool dikeyHazir = ledcAttach(dikey.pin, 50, pwmBit);
  if (!yatayHazir || !dikeyHazir) {
    if (yatayHazir) ledcDetach(yatay.pin);
    if (dikeyHazir) ledcDetach(dikey.pin);
    durumGoster("Servo PWM hatasi");
    return;
  }
  servoYaz(yatay, 0);
  servoYaz(dikey, 0);
  kumandaHazir = true;
}

void loop() {
  const uint32_t baslangic = millis();
  if (!kumandaHazir) {
    delay(1000);
    return;
  }

  float sagSol, ileriGeri;
  if (!egimOku(sagSol, ileriGeri)) {
    if (olcumGecerli) durumGoster("IMU verisi yok. Hedef sabit");
    olcumGecerli = false;
    delay(kareMs);
    return;
  }

  olcumGecerli = true;
  filtreliSagSol += filtreKatsayisi * (sagSol - filtreliSagSol);
  filtreliIleriGeri += filtreKatsayisi * (ileriGeri - filtreliIleriGeri);
  servoYaz(yatay, filtreliSagSol);
  servoYaz(dikey, filtreliIleriGeri);

  if (ekranHazir && baslangic - sonEkranMs >= 200) {
    sonEkranMs = baslangic;
    ekran->clearDisplay();
    ekran->setCursor(0, 0);
    ekran->setTextSize(1);
    ekran->println("SERVO HEDEF ACILARI");
    ekran->setTextSize(2);
    ekran->printf("Y: %3.0f\nD: %3.0f", yatay.komut, dikey.komut);
    ekran->display();
  }

  if (baslangic - sonSeriMs >= 1000) {
    sonSeriMs = baslangic;
    Serial.printf("IMU: %.1f, %.1f | Servo Y=%.0f D=%.0f\n",
                  sagSol, ileriGeri, yatay.komut, dikey.komut);
  }

  const uint32_t gecen = millis() - baslangic;
  if (gecen < kareMs) delay(kareMs - gecen);
}
