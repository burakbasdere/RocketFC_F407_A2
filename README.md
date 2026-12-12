# RocketFC_F407_A2 — Roket Uçuş Bilgisayarı Firmware'i

![MCU](https://img.shields.io/badge/MCU-STM32F407VGT6-03234B?logo=stmicroelectronics)
![Language](https://img.shields.io/badge/language-C-blue)
![Framework](https://img.shields.io/badge/STM32%20HAL-F4-lightgrey)
![TEKNOFEST](https://img.shields.io/badge/TEKNOFEST-Orta%20%C4%B0rtifa%20Roket-red)
![Score](https://img.shields.io/badge/puan-89.5%20%2F%2095-brightgreen)

STM32F407 (STM32F4-Discovery) tabanlı, orta irtifa roketleri için geliştirilmiş uçuş bilgisayarı firmware'i. Sensör okuma, Kalman filtresi ile irtifa/hız kestirimi, uçuş fazı tespiti ve iki kademeli (drogue + main) paraşüt ayırma komutlarını tek bir bare-metal döngüde yönetir.

## 🏆 TEKNOFEST Orta İrtifa Roket Yarışması

Bu uçuş bilgisayarı sistemiyle **TEKNOFEST Orta İrtifa Roket Yarışması**'nda **95 üzerinden 89.5 puan** aldık.

🎥 **Test videosu:** Sistemin test videosuna [LinkedIn paylaşımımızdan](https://lnkd.in/p/dr-4GACV) ulaşabilirsiniz.

---

## İçindekiler

- [Özellikler](#özellikler)
- [Donanım](#donanım)
- [Pin Planı](#pin-planı)
- [Yazılım Mimarisi](#yazılım-mimarisi)
- [Sensör Füzyonu (Kalman Filtresi)](#sensör-füzyonu-kalman-filtresi)
- [Uçuş Durum Makinesi](#uçuş-durum-makinesi)
- [Ayırma (Deploy) Güvenliği](#ayırma-deploy-güvenliği)
- [Konfigürasyon](#konfigürasyon)
- [Telemetri / Log Formatı](#telemetri--log-formatı)
- [Derleme ve Yükleme](#derleme-ve-yükleme)
- [Debug](#debug)
- [Proje Yapısı](#proje-yapısı)
- [Bilinen Sınırlamalar ve Yol Haritası](#bilinen-sınırlamalar-ve-yol-haritası)
- [Lisans](#lisans)

---

## Özellikler

- **Üç sensörlü ölçüm:** MPU9250 (IMU), ADXL375 (high-g ivmeölçer), MS5611 (barometre) — hepsi tek SPI2 bus üzerinde, ayrı chip-select ile
- **Akıllı ivme kaynağı seçimi:** Normalde MPU9250 kullanılır; ivme 12 g'yi aştığında (MPU9250 ±16 g'de doymadan önce) ADXL375'e (±200 g) geçilir. Sensörlerden biri arızalanırsa diğeri ile devam edilir
- **3-state Kalman filtresi:** `[irtifa, hız, ivme]` durum vektörü, barometrik irtifa + dikey ivme ölçümleriyle güncellenir
- **8 durumlu uçuş state machine:** kalibrasyon → rampada hazır → itki → süzülme → drogue → main → iniş, ayrıca `FAULT` durumu
- **Çok katmanlı deploy güvenliği:** derleme zamanı kilidi (`ENABLE_DEPLOY_GPIO`), yazılımsal arm/disarm, tek seferlik ateşleme, sınırlı pulse süresi, hata durumunda tüm çıkışların LOW'a çekilmesi
- **100 Hz kontrol döngüsü**, 10 Hz telemetri, UART üzerinden CSV benzeri log
- **Saat güvenliği:** HSE (8 MHz kristal) ile 168 MHz; HSE başlamazsa HSI'ye fallback + fault LED
- **Pad kalibrasyonu:** açılışta referans basınç (32 örnek) ve dikey eksen ivme bias'ı (128 örnek) ölçülür

## Donanım

| Bileşen | Görev | Ayar |
| --- | --- | --- |
| **STM32F407VGT6** (STM32F4-Discovery) | Ana işlemci, Cortex-M4F @ 168 MHz | HSE 8 MHz + PLL, HSI fallback |
| **MPU9250** | 3 eksen ivme + 3 eksen gyro | ±16 g, ±2000 °/s, DLPF aktif |
| **ADXL375** | High-g ivmeölçer | ±200 g, 0.049 g/LSB, 800 Hz ODR |
| **MS5611** | Barometrik basınç / sıcaklık → irtifa | OSR 1024 |
| **USART2** | Telemetri / debug log | 115200 baud, 8N1 |
| **On-board LED'ler** | Durum göstergesi | PD12–PD15 |

> SPI2: Mode 3 (CPOL=1, CPHA=2nd edge), prescaler /64, software NSS.

## Pin Planı

| Sinyal | STM32 pin | Discovery header |
| --- | --- | --- |
| SPI2_SCK | PB13 | P1-37 |
| SPI2_MISO | PB14 | P1-38 |
| SPI2_MOSI | PB15 | P1-39 |
| MPU9250_CS | PB12 | P1-36 |
| ADXL375_CS | PB0 | P1-22 |
| MS5611_CS | PB1 | P1-21 |
| MPU9250_INT | PE7 | — (input, şu an kullanılmıyor) |
| ADXL375_INT | PE8 | — (input, şu an kullanılmıyor) |
| USART2_TX | PA2 | P1-14 |
| USART2_RX | PA3 | P1-13 |
| DROGUE_CMD | PE9 | P1-27 |
| MAIN_CMD | PE10 | P1-28 |
| Status LED'leri | PD12..PD15 | on-board |

**LED anlamları:**

| LED | Pin | Renk | Anlamı |
| --- | --- | --- | --- |
| Heartbeat | PD12 | Yeşil | 500 ms'de bir yanıp söner (firmware çalışıyor) |
| Drogue | PD13 | Turuncu | Drogue komutu verildi |
| Fault | PD14 | Kırmızı | Hata / HSE başlatılamadı / sensör arızası |
| Main | PD15 | Mavi | Main komutu verildi |

## Yazılım Mimarisi

```
                ┌─────────────┐
 MPU9250 ──┐    │             │
 ADXL375 ──┼──► │  spi_bus    │
 MS5611  ──┘    │             │
                └──────┬──────┘
                       ▼
        ┌──────────────────────────────┐
        │ sensör driver'ları           │
        │ mpu9250 / adxl375 / ms5611   │
        └──────────────┬───────────────┘
                       ▼
        ┌──────────────────────────────┐
        │ ivme kaynağı seçimi + bias   │  (main.c)
        └──────────────┬───────────────┘
                       ▼
        ┌──────────────────────────────┐
        │ kalman1d  [h, v, a]          │
        └──────────────┬───────────────┘
                       ▼
        ┌──────────────────────────────┐
        │ flight_state (FSM)           │
        └──────────────┬───────────────┘
                       ▼
        ┌──────────────────────────────┐
        │ deploy_output  → PE9 / PE10  │
        └──────────────────────────────┘
                 board (LED, UART log, millis)
```

| Modül | Dosyalar | Sorumluluk |
| --- | --- | --- |
| `spi_bus` | `spi_bus.c/.h` | Paylaşımlı SPI2 erişimi, CS yönetimi, register read/write |
| `mpu9250` | `mpu9250.c/.h` | WHO_AM_I kontrolü (0x71), konfigürasyon, ivme/gyro/sıcaklık okuma |
| `adxl375` | `adxl375.c/.h` | DEVID kontrolü (0xE5), ±200 g okuma |
| `ms5611` | `ms5611.c/.h` | PROM okuma, D1/D2 dönüşümü, sıcaklık kompanzasyonu, basınç→irtifa, pad referansı |
| `kalman1d` | `kalman1d.c/.h` | 3-state lineer Kalman filtresi |
| `flight_state` | `flight_state.c/.h` | Uçuş fazı tespiti, apogee/main/iniş kararları |
| `deploy_output` | `deploy_output.c/.h` | Arm durumu, tek seferlik ateşleme, pulse zamanlaması |
| `board` | `board.c/.h` | LED, UART log (`board_log`), `board_millis()` |
| `app_config` | `app_config.h` | Tüm uçuş eşikleri ve zamanlama sabitleri |

## Sensör Füzyonu (Kalman Filtresi)

Sabit ivme modeli kullanılır:

```
x = [irtifa (m), dikey hız (m/s), dikey ivme (m/s²)]

F = | 1  dt  dt²/2 |
    | 0  1   dt    |
    | 0  0   1     |
```

| Ölçüm | H | R |
| --- | --- | --- |
| Barometrik irtifa (MS5611) | `[1 0 0]` | 4.0 |
| Dikey ivme (MPU9250 / ADXL375) | `[0 0 1]` | 16.0 |

Process noise: `q_alt = 0.05`, `q_vel = 0.5`, `q_acc = 2.0`. Başlangıç kovaryansı: `P = diag(25, 25, 10)`.

**İvme kaynağı seçimi** (`select_vertical_accel_mps2`):

1. Her iki sensör sağlıklıysa: `|a_ADXL| > 12 g` ise ADXL375, değilse MPU9250 (daha düşük gürültü)
2. Sadece biri sağlıklıysa: sağlıklı olan
3. Pad'de ölçülen bias (yerçekimi dahil) çıkarılarak dikey lineer ivme elde edilir

## Uçuş Durum Makinesi

```mermaid
stateDiagram-v2
    [*] --> CALIBRATING
    CALIBRATING --> ARMED_ON_PAD: sensörler OK ve ≥ 3 s
    ARMED_ON_PAD --> BOOST: irtifa ≥ 15 m veya ivme ≥ 29.4 m/s² (3 g)
    BOOST --> COAST: (t > 0.7 s ve v > 20 m/s) veya t > 1.5 s
    COAST --> DROGUE_DEPLOYED: APOGEE (5 ardışık örnek)
    DROGUE_DEPLOYED --> MAIN_DEPLOYED: ≥ 1 s sonra, v < -1 m/s, irtifa ≤ 600 m
    MAIN_DEPLOYED --> LANDED: |v| ≤ 2 m/s ve irtifa ≤ 15 m (~5 s)
    ARMED_ON_PAD --> FAULT: sensör hatası
    BOOST --> FAULT: sensör hatası
    COAST --> FAULT: sensör hatası
    DROGUE_DEPLOYED --> FAULT: sensör hatası
    MAIN_DEPLOYED --> FAULT: sensör hatası
```

**Apogee tespiti** — aşağıdaki koşulların hepsi **5 ardışık döngüde** (~50 ms) sağlanmalı:

- Kalkıştan bu yana ≥ 2000 ms geçmiş olmalı (erken ateşleme koruması)
- Kestirilen irtifa ≥ 50 m
- Kestirilen dikey hız ≤ -3 m/s (alçalmaya başlamış)

Tüm irtifalar **rampaya göre (AGL)** hesaplanır; referans basınç açılışta ölçülür.

## Ayırma (Deploy) Güvenliği

Deploy çıkışları birden fazla bağımsız katmanla korunur:

1. **Derleme zamanı kilidi:** `ENABLE_DEPLOY_GPIO` tanımlı değilse `DROGUE_CMD` / `MAIN_CMD` pinleri **her koşulda LOW** kalır. Varsayılan build güvenlidir; sadece LED'ler ve loglar olayları gösterir.
2. **Yazılımsal arm:** Çıkışlar yalnızca FSM `deployment_allowed = true` döndürdüğünde arm edilir (`CALIBRATING` ve `FAULT` durumlarında disarm).
3. **Tek seferlik ateşleme:** Her kanal uçuş başına bir kez tetiklenebilir.
4. **Sınırlı pulse:** Komut `APP_DEPLOY_PULSE_MS` (500 ms) sonra otomatik olarak LOW'a çekilir.
5. **Fault davranışı:** Fault anında çıkışlar disarm edilir ve LOW'a çekilir; `Error_Handler()` interrupt'ları kapatıp pinleri LOW'a çeker.
6. **Donanım tarafı:** Pinler pull-down ile başlatılır; açılışta `board_safe_outputs_init()` tüm CS'leri HIGH, komutları LOW yapar.

> ⚠️ **Uyarı:** `DROGUE_CMD` ve `MAIN_CMD` yalnızca **lojik seviye (3.3 V) komut çıkışlarıdır**. Ateşleyici / e-match / servo gibi yükler doğrudan bu pinlere bağlanmamalı; uygun bir sürücü devresi (MOSFET, akım sınırlama, mekanik arm switch) kullanılmalıdır. Ateşleme donanımıyla yapılan tüm testler yarışma ve güvenlik kurallarına uygun şekilde yapılmalıdır.

Gerçek uçuş için deploy'u açmak:

```c
// Core/Inc/app_config.h
#define ENABLE_DEPLOY_GPIO
```

veya derleyiciye `-DENABLE_DEPLOY_GPIO` ekleyin.

## Konfigürasyon

Tüm uçuş parametreleri `Core/Inc/app_config.h` içindedir:

| Parametre | Değer | Açıklama |
| --- | --- | --- |
| `APP_LOOP_PERIOD_MS` | 10 | Kontrol döngüsü periyodu (100 Hz) |
| `APP_LOG_PERIOD_MS` | 100 | Telemetri periyodu (10 Hz) |
| `APP_HEARTBEAT_PERIOD_MS` | 500 | Heartbeat LED periyodu |
| `APP_LAUNCH_ALTITUDE_M` | 15.0 | Kalkış tespiti irtifa eşiği |
| `APP_LAUNCH_ACCEL_MPS2` | 29.4 | Kalkış tespiti ivme eşiği (3 g) |
| `APP_APOGEE_MIN_TIME_MS` | 2000 | Kalkıştan sonra apogee için minimum süre |
| `APP_APOGEE_MIN_ALTITUDE_M` | 50.0 | Apogee için minimum irtifa |
| `APP_APOGEE_VELOCITY_MPS` | -3.0 | Apogee hız eşiği |
| `APP_MAIN_DEPLOY_ALTITUDE_M` | 600.0 | Main paraşüt açılma irtifası (AGL) |
| `APP_MAIN_MIN_DELAY_AFTER_DROGUE_MS` | 1000 | Drogue → main arası minimum süre |
| `APP_LANDED_ALTITUDE_M` | 15.0 | İniş tespiti irtifa eşiği |
| `APP_LANDED_VELOCITY_MPS` | 2.0 | İniş tespiti hız eşiği |
| `APP_VERTICAL_AXIS_INDEX` | 2 | Dikey eksen (0=X, 1=Y, 2=Z) — sensör montajına göre ayarlayın |
| `APP_DEPLOY_PULSE_MS` | 500 | Deploy komut pulse süresi |

## Telemetri / Log Formatı

USART2 (PA2/PA3), **115200 baud, 8N1**. Açılışta sensör durumları ve kalibrasyon sonuçları yazdırılır:

```
RocketFC_F407_A2 boot
Build: safe deploy GPIO default=disabled
MPU9250: OK WHO=0x71
ADXL375: OK ID=0xE5
MS5611:  OK P=101325.0Pa T=24.50C
Pad pressure reference: 101320.4Pa OK
Vertical bias: MPU=1.0012g ADXL=0.9800g
```

Periyodik telemetri (10 Hz):

```
T,<ms>,<STATE>,ALT,<m>,VEL,<m/s>,ACC,<m/s²>,P,<Pa>,TEMP,<°C>,OK,<mpu><adxl><baro>
T,15230,COAST,ALT,812.45,VEL,35.10,ACC,-10.22,P,91850.3,TEMP,18.20,OK,111
```

Olaylar:

```
EVENT,DROGUE,<alt>,<vel>
EVENT,MAIN,<alt>,<vel>
```

Format virgülle ayrılmış olduğu için doğrudan CSV olarak kaydedilip analiz edilebilir.

## Derleme ve Yükleme

### STM32CubeIDE (önerilen)

1. `File → Import → General → Existing Projects into Workspace`
2. Bu klasörü seçin ve projeyi içe aktarın
3. `Project → Build Project`
4. ST-Link ile `Run → Debug` (Discovery kartın on-board ST-Link'i yeterlidir)

Proje STM32CubeIDE 1.15.1 ile geliştirildi.

### Makefile

`arm-none-eabi-gcc` toolchain gereklidir. Makefile varsayılan olarak STM32CubeIDE 1.15.1'in gömülü toolchain yolunu kullanır; farklı bir kurulum için `GCC_BIN` değişkenini override edin:

```bash
# Toolchain PATH'te ise
make GCC_BIN=$(dirname $(which arm-none-eabi-gcc))

# Windows / özel yol
make GCC_BIN="C:/path/to/gnu-tools-for-stm32/tools/bin"

# Temizlik
make clean
```

Çıktılar: `Debug/RocketFC_F407_A2.elf`, `.hex`, `.bin`

### Yükleme

- **STM32CubeProgrammer:** `Debug/RocketFC_F407_A2.hex` dosyasını ST-Link üzerinden yükleyin
- **st-flash:** `st-flash write Debug/RocketFC_F407_A2.bin 0x08000000`

## Debug

`main.c` içindeki `volatile` değişkenler STM32CubeIDE **Live Expressions** ekranında izlenebilir:

| Değişken | Açıklama |
| --- | --- |
| `altitude_m`, `velocity_mps`, `acceleration_mps2` | Kalman filtresi çıktıları |
| `Pressure`, `Temperature` | MS5611 ham değerleri |
| `mpu_accel_g[3]`, `mpu_gyro_dps[3]` | MPU9250 ölçümleri |
| `adxl_accel_g[3]` | ADXL375 ölçümleri |
| `mpu_ok_debug`, `adxl_ok_debug`, `baro_ok_debug`, `sensors_ok_debug` | Sensör sağlık bayrakları |
| `debug_time_ms`, `SUM` | Zaman ve döngü sayacı |

> `latitude`, `longitude`, `speed`, `satellite_count`, `fix_valid`, `utc_time`, `Humidity` değişkenleri yer tutucudur; bu sürümde GPS ve nem sensörü yoktur.

## Proje Yapısı

```
RocketFC_F407_A2/
├── Core/
│   ├── Inc/
│   │   ├── app_config.h        # Uçuş parametreleri
│   │   ├── board.h
│   │   ├── spi_bus.h
│   │   ├── mpu9250.h
│   │   ├── adxl375.h
│   │   ├── ms5611.h
│   │   ├── kalman1d.h
│   │   ├── flight_state.h
│   │   ├── deploy_output.h
│   │   └── main.h              # Pin tanımları
│   └── Src/
│       ├── main.c              # Init, ana döngü, clock/periph config
│       ├── board.c
│       ├── spi_bus.c
│       ├── mpu9250.c
│       ├── adxl375.c
│       ├── ms5611.c
│       ├── kalman1d.c
│       ├── flight_state.c
│       ├── deploy_output.c
│       └── ...                 # HAL MSP, IT, syscalls, system
├── Drivers/                    # STM32F4 HAL + CMSIS (STMicroelectronics)
├── Startup/startup_stm32f407xx.s
├── STM32F407VGTX_FLASH.ld      # Linker script
├── Makefile
├── .cproject / .project        # STM32CubeIDE proje dosyaları
└── README.md
```

## Bilinen Sınırlamalar ve Yol Haritası

- **Kalıcı kayıt yok:** Veriler sadece UART'tan akıyor. Uçuş sonrası analiz için SPI flash / SD kart kaydı eklenmeli.
- **FAULT durumu kalıcı:** Kalibrasyondan sonra herhangi bir sensör okuması başarısız olursa FSM `FAULT`'a geçer ve deploy disarm edilir. Uçuşta tek bir sensörün geçici hatası tüm ayırma sistemini devre dışı bırakabilir; ileride sensör bazlı degrade mod (ör. barometre sağlamsa sadece barometreyle apogee) değerlendirilmeli.
- **Blocking barometre okuması:** MS5611 her döngüde 2 × 3 ms `HAL_Delay` ile okunuyor. Daha yüksek döngü frekansı için asenkron (state machine / timer tabanlı) dönüşüme geçilebilir.
- **INT pinleri kullanılmıyor:** MPU9250 / ADXL375 data-ready interrupt'ları yapılandırılmış ama polling kullanılıyor.
- **GPS ve telsiz telemetri yok:** Yer istasyonu bağlantısı ve konum takibi bu sürümde mevcut değil.
- **Tek eksen kestirim:** Dikey ivme sabit bir sensör ekseninden alınıyor; roketin eğimi (tilt) hesaba katılmıyor. Gyro tabanlı attitude kestirimi ile iyileştirilebilir.

## Lisans

`Drivers/` altındaki STM32F4 HAL ve CMSIS dosyaları STMicroelectronics ve Arm'a aittir ve kendi lisans koşullarına tabidir. Proje kodu (`Core/` altındaki uygulama modülleri) için lisans henüz belirlenmemiştir.
