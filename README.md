# El Hareketiyle Drone Kontrolü

Elin eğimiyle drone'u yönlendiren kablosuz bir kumanda. Eldivene takılan verici, elin yaw, pitch ve roll açılarını ve gaz değerini okuyup nRF24L01 ile alıcıya gönderir; alıcı bu değerleri uçuş kontrol kartının 4 kanal girişine (gaz, yaw, pitch, roll) PWM sinyali olarak iletir.

<p align="center">
  <img src="docs/images/eldiven.jpg" width="48%" alt="Eldivene takılı verici">
  &nbsp;
  <img src="docs/images/verici_ic.jpg" width="48%" alt="Verici kutusunun içi">
</p>

| | Donanım | Görev |
|---|---|---|
| **Verici** (`MPU_Verici_Birlesim_Test/`) | Arduino Nano, MPU6050, potansiyometre, nRF24L01 | MPU6050'nin DMP birimiyle yönelim açılarını hesaplar, potansiyometreden gazı okur ve gönderir |
| **Alıcı** (`Alici/alici_1_test/`) | Arduino, nRF24L01 | Gelen açıları ve gazı 4 kanal PWM sinyaline çevirir |

`nrf_pinouts.xlsx`: nRF24L01 bağlantı pinleri.

---

**[Hazal Kara](https://github.com/hazalkara)**
