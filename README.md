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

**Veri işleme ve filtreleme**

- **Sensör füzyonu:** Açılar, MPU6050'nin DMP birimi jiroskop ve ivmeölçer verisini birleştirerek ürettiği quaternion'dan hesaplanır; açılışta sensör sıfır hataları kalibre edilir.
- **Alçak geçiren filtre:** Açılar ve gaz, birinci dereceden alçak geçiren filtreyle (üstel hareketli ortalama) yumuşatılır: # El Hareketiyle Drone Kontrolü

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

x_f \leftarrow x_f + \alpha\,(x - x_f)`$ (açılar için # El Hareketiyle Drone Kontrolü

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

\alpha = 0{,}25`$, gaz için # El Hareketiyle Drone Kontrolü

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

0{,}30`$). Yaw'da ±180° geçişinde sıçrama olmaması için fark açı aralığına sarılarak filtrelenir.
- **Ölü bölge:** Pitch ve roll'da ±3°'lik ölü bölge, elin küçük titremelerinin drone'a komut olarak gitmesini önler.
- **İletişim:** Değerler 16 bitlik paket hâlinde 50 Hz ile gönderilir. Alıcı 500 ms boyunca paket alamazsa gazı keser ve açıları ortalar (sinyal kaybı güvenliği).

`nrf_pinouts.xlsx`: nRF24L01 bağlantı pinleri.

---

**[Hazal Kara](https://github.com/hazalkara)**
