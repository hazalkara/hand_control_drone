#include <Servo.h>

#include <Enrf24.h>
#include <nRF24L01.h>
#include <string.h>
#include <SPI.h>


Servo servoThrottle;
Servo servoYaw;
Servo servoPitch;
Servo servoRoll;

Enrf24 nRF(9, 10, 2);  // CE , CS, IRQ bacaklarının Arduino ile bağlantıları tanımlandı

// vericiyle aynı paket yapısı: 16 bitlik işaretli tamsayılar
struct Paket {
  int16_t t;   // gaz   [1, 180]
  int16_t y;   // yaw   [-180, 180]
  int16_t p;   // pitch [-180, 180]
  int16_t r;   // roll  [-180, 180]
};
Paket paket;

const byte alici_adresi[] = { 0xDE, 0xAD, 0xBE, 0x0F, 0x01 };    // alıcı-verici adresi aynı olacak

#define SINYAL_KAYBI_MS 500   // bu süre boyunca paket gelmezse gaz kesilir, açılar ortalanır (failsafe)

int y_map, r_map, p_map, t_map;
unsigned long sonPaketZamani = 0;


void setup()
{
  Serial.begin(115200);
  Serial.println("test");
  SPI_Baslat();
  NRF_Baslat();

  servoThrottle.attach(7);
  servoYaw.attach(6);
  servoPitch.attach(5);
  servoRoll.attach(4);

  SinyalKaybi();   // ilk paket gelene kadar güvenli konum
}
void loop()
{
  NRF_Gelen();

  if (millis() - sonPaketZamani > SINYAL_KAYBI_MS) {
    SinyalKaybi();
  }
}
void SPI_Baslat(){
  SPI.begin();
  SPI.setDataMode(SPI_MODE0); // SPI MODE0 seçildi, nrf24l01 MODE0 ile iletişim kurmaktadır
  SPI.setBitOrder(MSBFIRST); // bit sıralaması MSB'den LSB'ye doğru ayarlandı
}
void NRF_Baslat(){

  nRF.begin(2000000,124);        //datarate, 124=kanal (vericiyle aynı)

  nRF.setRXaddress(alici_adresi); // alıcı adresi ayarlandı

  nRF.enableRX();  // Dinlemeye başla
}
void SinyalKaybi(){
  servoThrottle.write(0);   // gaz kesilir
  servoYaw.write(90);       // yaw, pitch, roll ortalanır
  servoPitch.write(90);
  servoRoll.write(90);
}
void NRF_Gelen(){

  if (nRF.read(&paket, sizeof(paket)))  // paket geldiyse
  {
    sonPaketZamani = millis();

    y_map= map(constrain(paket.y, -180, 180), -180, 180, 0, 180);
    p_map= map(constrain(paket.p, -180, 180), -180, 180, 0, 180);
    r_map= map(constrain(paket.r, -180, 180), -180, 180, 0, 180);
    t_map= map(constrain(paket.t, 1, 180), 1, 180, 0, 140);

    servoThrottle.write(t_map);
    servoYaw.write(y_map);
    servoPitch.write(p_map);
    servoRoll.write(r_map);

    Serial.print("ypr_MAP\t");
    Serial.print(y_map);
    Serial.print("\t");
    Serial.print(p_map);
    Serial.print("\t");
    Serial.print(r_map);
    Serial.print("\t");
    Serial.println(t_map);
  }
}
