#include <Enrf24.h>
#include <nRF24L01.h>
#include <SPI.h>

Enrf24 nRF(9, 10, 2);   // CE , CS , IRQ bacaklarının Arduino ile bağlantıları

const byte verici_adresi[] = { 0xDE, 0xAD, 0xBE, 0x0F, 0x01 };     // verici adresi tanımlandı aynı adres alıcıda da tanımlanmalıdır

#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"


MPU6050 mpu;

#define OUTPUT_READABLE_YAWPITCHROLL
#define INTERRUPT_PIN 3  // interrupt/kesme pini

#define pot A1   //pot a1 tanımlandı

// ---------------- FİLTRE AYARLARI ----------------
#define ALFA_ACI   0.25f   // açılar için alçak geçiren filtre katsayısı (0-1, küçüldükçe daha yumuşak)
#define ALFA_GAZ   0.30f   // gaz (potansiyometre) için alçak geçiren filtre katsayısı
#define OLU_BOLGE  3.0f    // pitch/roll için ölü bölge [derece]: elin küçük titremeleri sıfır kabul edilir
#define GONDERME_PERIYODU 20   // paket gönderme periyodu [ms] (50 Hz)

unsigned long eskiZaman=0;
unsigned long yeniZaman;
unsigned long gonderZaman=0;


// MPU kontrol-durum değişkenleri
bool dmpReady = false;  //  DMP baslatma durumu
uint8_t mpuIntStatus;   //  Mpu dan gelen interrupt durum bitini tutar
uint8_t devStatus;      // her mpu isleminden sonra durumu döndürür
uint16_t packetSize;    // beklenen DMP paket boyutunu tutar (default 42 byte)
uint16_t fifoCount;     // FIFOda bulunan byte sayısını tutar
uint8_t fifoBuffer[64]; // FIFO depo arabelleği(buffer)


// hareket değişkenleri
Quaternion q;           // [w, x, y, z]         quaternion
VectorFloat gravity;    // [x, y, z]            gravity vektörü
float ypr[3];           // [yaw, pitch, roll]   yaw/pitch/roll (quaternion ve yerçekimi vektöründen hesaplanan ypr değerlerini tutar)

// filtrelenmiş değerler
float yaw_f = 0, pitch_f = 0, roll_f = 0, gaz_f = 1;
bool filtreBasladi = false;

// gönderilen paket: 16 bitlik işaretli tamsayılar (char dizisi -128..127 ile sınırlıydı, ±180 ve 180'e kadar gaz taşıyordu)
struct Paket {
  int16_t t;   // gaz   [1, 180]
  int16_t y;   // yaw   [-180, 180]
  int16_t p;   // pitch [-180, 180]
  int16_t r;   // roll  [-180, 180]
};
Paket paket;

volatile bool mpuInterrupt = false;     // MPU kesme pini durumu
void dmpDataReady() {
    mpuInterrupt = true;
}

void setup() {
    Serial.begin(115200);

    I2C_Baslat();
    MPU_Baslat();
    Kalib();

    SPI_Baslat();
    NRF_Baslat();
}

void loop() {
  yeniZaman = millis();
  if(yeniZaman-eskiZaman > 10){
    GazOku();
    eskiZaman = yeniZaman;
  }

  YPRoll();

  if(yeniZaman-gonderZaman >= GONDERME_PERIYODU){
    NRF_Gonder();
    gonderZaman = yeniZaman;
  }
}

// ---------------- FİLTRELER ----------------
// Birinci dereceden alçak geçiren filtre (üstel hareketli ortalama): x_f = x_f + a*(x - x_f)
float AlcakGecir(float onceki, float yeni, float a){
  return onceki + a * (yeni - onceki);
}

// Yaw için: -180/+180 sınırında atlama olmaması için fark [-180, 180] aralığına sarılarak filtrelenir
float AciFiltre(float onceki, float yeni, float a){
  float fark = yeni - onceki;
  if (fark > 180.0f)  fark -= 360.0f;
  if (fark < -180.0f) fark += 360.0f;
  float sonuc = onceki + a * fark;
  if (sonuc > 180.0f)  sonuc -= 360.0f;
  if (sonuc < -180.0f) sonuc += 360.0f;
  return sonuc;
}

// Ölü bölge: |x| < esik ise 0, değilse eşik kadar kaydırılır (geçişte sıçrama olmaz)
float OluBolge(float x, float esik){
  if (x >  esik) return x - esik;
  if (x < -esik) return x + esik;
  return 0.0f;
}

void GazOku(){
  int ham = analogRead(pot);
  float gaz = map(ham, 0, 1023, 1, 180);
  gaz_f = AlcakGecir(gaz_f, gaz, ALFA_GAZ);
}

void YPRoll(){

    if (!dmpReady) return;
    // read a packet from FIFO
    if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) { //  Fifodan paket oku(___güncel paket)

        // Euler açılarını derece olarak hesapla(radyan ->derece)
        // DMP, jiroskop ve ivmeölçer verisini birleştirerek (sensör füzyonu) quaternion üretir
        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

        float yaw   = ypr[0] * 180/M_PI;
        float pitch = ypr[1] * 180/M_PI;
        float roll  = ypr[2] * 180/M_PI;

        if (!filtreBasladi) {          // ilk ölçümde filtre başlangıç değeri olarak ölçümün kendisi alınır
          yaw_f = yaw; pitch_f = pitch; roll_f = roll;
          filtreBasladi = true;
        } else {
          yaw_f   = AciFiltre(yaw_f, yaw, ALFA_ACI);
          pitch_f = AlcakGecir(pitch_f, pitch, ALFA_ACI);
          roll_f  = AlcakGecir(roll_f, roll, ALFA_ACI);
        }

        #ifdef OUTPUT_READABLE_YAWPITCHROLL
            Serial.print("ypr\t");
            Serial.print(yaw);     Serial.print("\t");
            Serial.print(pitch);   Serial.print("\t");
            Serial.print(roll);    Serial.print("\t| filtreli\t");
            Serial.print(yaw_f);   Serial.print("\t");
            Serial.print(pitch_f); Serial.print("\t");
            Serial.println(roll_f);
        #endif
    }
}
void I2C_Baslat(){
      //                I2C BASLAT(I2C veriyoluna dahil etme)
    #if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
        Wire.begin();
        //Wire.setClock(400000); // 400kHz I2C clock. Derleme hatası verirse kapat!11!
    #elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
        Fastwire::setup(400, true);
    #endif
}
void MPU_Baslat(){
    //                  MPU-I2C BASLAT
    mpu.initialize();
    pinMode(INTERRUPT_PIN, INPUT);

    // DMP baslat(dmp yapılandırması..)
    devStatus = mpu.dmpInitialize();
}
void Kalib(){
      // gyro hassasiyetleri için offsetler belirlendi(Drone üzerinde tekrar yapılacak!!)     ||||KALİBRASYONLAR|||
    mpu.setXGyroOffset(220);
    mpu.setYGyroOffset(76);
    mpu.setZGyroOffset(-85);
    mpu.setZAccelOffset(1788); // 1688 default (bizim MPUda farklı olabilir!)

    if (devStatus == 0) {
        // offset ve kalibrasyon
        mpu.CalibrateAccel(6);
        mpu.CalibrateGyro(6);
        mpu.PrintActiveOffsets();

        mpu.setDMPEnabled(true);

        // Ardu kesme(harici) etkinleştir
        attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
        mpuIntStatus = mpu.getIntStatus();

        dmpReady = true; //LOOPta kullanmak için hazır

        // DMP paket boyutu al
        packetSize = mpu.dmpGetFIFOPacketSize();
    } else {
        //bellek yüklemesi ve yapılandırma başarısız
        Serial.print(F("DMP baslatma basarisiz ("));
        Serial.print(devStatus);
        Serial.println(F(")"));
    }
}

void SPI_Baslat(){
  SPI.begin();
  SPI.setDataMode(SPI_MODE0);  // SPI MODE0 seçildi, nrf24l01 MODE0 ile iletişim kurmaktadır
  SPI.setBitOrder(MSBFIRST);   // bit sıralaması MSB'den LSB'ye doğru ayarlandı
}
void NRF_Baslat(){

  nRF.begin(2000000,124);       //  datarate 250000/1000000/2000000, kanal 0/125

  nRF.setTXaddress(verici_adresi);   // verici adresi ayarlandı
}
void NRF_Gonder(){

    paket.t = (int16_t) gaz_f;
    paket.y = (int16_t) yaw_f;
    paket.p = (int16_t) OluBolge(pitch_f, OLU_BOLGE);
    paket.r = (int16_t) OluBolge(roll_f, OLU_BOLGE);

    // paket ikili (binary) olarak gönderilir; print() 0 değerinde dizeyi keseceği için write() kullanıldı
    nRF.write((const uint8_t*)&paket, sizeof(paket));
    nRF.flush();
}
