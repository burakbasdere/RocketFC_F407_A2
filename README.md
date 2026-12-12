# RocketFC_F407_A2 — STM32F407 Roket Uçuş Bilgisayarı

![MCU](https://img.shields.io/badge/MCU-STM32F407VGT6%20(Cortex--M4F%20%40%20168%20MHz)-03234B?logo=stmicroelectronics)
![Language](https://img.shields.io/badge/language-C-blue)
![Bare-metal](https://img.shields.io/badge/bare--metal-STM32%20HAL-lightgrey)
![TEKNOFEST](https://img.shields.io/badge/TEKNOFEST-Orta%20%C4%B0rtifa%20Roket-red)
![Score](https://img.shields.io/badge/puan-89.5%20%2F%2095-brightgreen)

Orta irtifa roketleri için STM32F407 üzerinde bare-metal C ile geliştirilmiş uçuş bilgisayarı firmware'i. Üç sensörden (IMU, high-g ivmeölçer, barometre) veri toplar, 3 durumlu Kalman filtresiyle irtifa/hız/ivme kestirir, uçuş fazını bir durum makinesiyle takip eder ve iki kademeli (drogue + main) paraşüt ayırma komutlarını çok katmanlı güvenlik kontrolleriyle üretir.

## 🏆 TEKNOFEST Orta İrtifa Roket Yarışması

Bu uçuş bilgisayarı sistemiyle **TEKNOFEST Orta İrtifa Roket Yarışması**'nda **95 üzerinden 89.5 puan** aldık.

🎥 **Test videosu:** Sistemin test videosuna [LinkedIn paylaşımımızdan](https://lnkd.in/p/dr-4GACV) ulaşabilirsiniz.

---

## Öne Çıkanlar

- **Register seviyesinde sıfırdan yazılmış sensör sürücüleri:** MPU9250, ADXL375 ve MS5611 tek bir SPI bus üzerinde. MS5611 için PROM **CRC4 doğrulaması** ve datasheet'teki **2. derece sıcaklık kompanzasyonu** (64-bit tamsayı aritmetiği) uygulanıyor
- **Dual-range ivme füzyonu:** ±16 g IMU ile ±200 g high-g ivmeölçer arasında doygunluğa göre otomatik geçiş
- **3-state Kalman filtresi** `[h, v, a]`: ölçümler **sequential scalar update** ile işleniyor, matris tersi alınmıyor. Döngü başına yaklaşık 170 çarpma-toplama işlemi
- **8 durumlu uçuş state machine:** debounce (ardışık örnek onayı), zaman kilitleri ve yedekli kalkış tespiti
- **6 katmanlı deploy güvenliği:** derleme zamanı kilidi, yazılımsal arm, tek seferlik ateşleme, sınırlı pulse, fault'ta disarm ve güvenli boot durumu
- **Hata tespiti ve tepkisi:** kimlik register'ı kontrolleri, CRC, makullük (plausibility) kontrolü, SPI timeout, HSE→HSI saat fallback'i
- **Kaynak kullanımı:** flash'ın ~%3.6'sı, RAM'in ~%2'si (`-Os`). Dinamik bellek kullanılmıyor
- **Build kalitesi:** `-Wall -Wextra` ile HAL dahil **0 uyarı** (arm-none-eabi-gcc 13.2.1, `-O0` ve `-Os`)
- **~1.400 satır** uygulama kodu (boş satırlar hariç, HAL/CMSIS hariç)

---

## İçindekiler

- [Sistem Mimarisi](#sistem-mimarisi)
- [Donanım](#donanım)
- [Saat Ağacı ve Çevre Birimleri](#saat-ağacı-ve-çevre-birimleri)
- [Sensör Sürücüleri](#sensör-sürücüleri)
- [Sensör Füzyonu ve Kalman Filtresi](#sensör-füzyonu-ve-kalman-filtresi)
- [Uçuş Durum Makinesi](#uçuş-durum-makinesi)
- [Ayırma (Deploy) Güvenliği](#ayırma-deploy-güvenliği)
- [Hata Tespiti ve Tepki (FDIR)](#hata-tespiti-ve-tepki-fdir)
- [Zamanlama Bütçesi](#zamanlama-bütçesi)
- [Kaynak Kullanımı ve Build Doğrulaması](#kaynak-kullanımı-ve-build-doğrulaması)
- [Kodlama Prensipleri](#kodlama-prensipleri)
- [Konfigürasyon](#konfigürasyon)
- [Telemetri / Log Formatı](#telemetri--log-formatı)
- [Derleme ve Yükleme](#derleme-ve-yükleme)
- [Debug](#debug)
- [Proje Yapısı](#proje-yapısı)
- [Bilinen Sınırlamalar ve Geliştirme Yol Haritası](#bilinen-sınırlamalar-ve-geliştirme-yol-haritası)
- [Lisans](#lisans)

---

## Sistem Mimarisi

```mermaid
flowchart LR
    subgraph BUS["SPI2 · 656 kHz · Mode 3"]
        MPU["MPU9250<br/>±16 g / ±2000 °/s"]
        ADXL["ADXL375<br/>±200 g"]
        BARO["MS5611<br/>OSR 1024"]
    end
    MPU --> SEL["İvme kaynağı seçimi<br/>+ pad bias düzeltmesi"]
    ADXL --> SEL
    BARO --> ALT["Basınç → irtifa<br/>(rampaya göre, AGL)"]
    SEL --> KF["Kalman filtresi<br/>x = h, v, a"]
    ALT --> KF
    KF --> FSM["Uçuş durum makinesi"]
    FSM --> DEP["deploy_output<br/>arm · one-shot · 500 ms pulse"]
    DEP --> PINS["PE9 DROGUE · PE10 MAIN"]
    FSM --> LOG["USART2 telemetri · 10 Hz"]
    FSM --> LED["Durum LED'leri"]
```

Tüm sistem tek bir **100 Hz süper döngü** (super-loop) içinde çalışır. RTOS kullanılmaz. Her döngüde sensörler okunur, Kalman filtresi ilerletilir, durum makinesi güncellenir ve deploy çıkışları servis edilir.

| Modül | Dosyalar | Sorumluluk | HAL bağımlılığı |
| --- | --- | --- | --- |
| `spi_bus` | `spi_bus.c/.h` | Paylaşımlı SPI2 erişimi, CS yönetimi, register okuma/yazma | Var |
| `mpu9250` | `mpu9250.c/.h` | Kimlik kontrolü, konfigürasyon, 14 byte burst okuma | Var |
| `adxl375` | `adxl375.c/.h` | Kimlik kontrolü, konfigürasyon, 6 byte burst okuma | Var |
| `ms5611` | `ms5611.c/.h` | PROM + CRC4, D1/D2 dönüşümü, kompanzasyon, irtifa, pad referansı | Var |
| `kalman1d` | `kalman1d.c/.h` | 3-state lineer Kalman filtresi | **Yok** (host'ta test edilebilir) |
| `flight_state` | `flight_state.c/.h` | Uçuş fazı tespiti, apogee/main/iniş kararları | **Yok** (host'ta test edilebilir) |
| `deploy_output` | `deploy_output.c/.h` | Arm durumu, tek seferlik ateşleme, pulse zamanlaması | Var |
| `board` | `board.c/.h` | LED, UART log, `board_millis()` | Var |
| `app_config` | `app_config.h` | Tüm uçuş eşikleri ve zamanlama sabitleri | — |

Algoritma modülleri (`kalman1d`, `flight_state`) donanımdan tamamen bağımsızdır; sadece standart C başlıklarına ve `app_config.h`'ye bağlıdırlar. Bu sayede PC'de birim testi ve software-in-the-loop simülasyonu ile doğrulanabilirler.

## Donanım

| Bileşen | Görev | Konfigürasyon |
| --- | --- | --- |
| **STM32F407VGT6** (STM32F4-Discovery) | Ana işlemci: Cortex-M4F, tek hassasiyetli FPU, 1 MB flash, 192 KB RAM | 168 MHz |
| **MPU9250** | 3 eksen ivme + 3 eksen gyro | ±16 g (2048 LSB/g), ±2000 °/s (16.4 LSB/°/s), DLPF ~41 Hz |
| **ADXL375** | High-g ivmeölçer | ±200 g, 49 mg/LSB, 800 Hz ODR |
| **MS5611** | Barometrik basınç ve sıcaklık | OSR 1024, 24-bit ADC |
| **USART2** | Telemetri ve debug log | 115200 baud, 8N1 |

### Pin Planı

| Sinyal | STM32 pin | Discovery header | Konfigürasyon |
| --- | --- | --- | --- |
| SPI2_SCK | PB13 | P1-37 | AF5, very high speed |
| SPI2_MISO | PB14 | P1-38 | AF5 |
| SPI2_MOSI | PB15 | P1-39 | AF5 |
| MPU9250_CS | PB12 | P1-36 | Push-pull, boşta HIGH |
| ADXL375_CS | PB0 | P1-22 | Push-pull, boşta HIGH |
| MS5611_CS | PB1 | P1-21 | Push-pull, boşta HIGH |
| MPU9250_INT | PE7 | — | Giriş (şu an kullanılmıyor) |
| ADXL375_INT | PE8 | — | Giriş (şu an kullanılmıyor) |
| USART2_TX | PA2 | P1-14 | AF7, pull-up |
| USART2_RX | PA3 | P1-13 | AF7, pull-up |
| DROGUE_CMD | PE9 | P1-27 | Push-pull, **pull-down**, boot'ta LOW |
| MAIN_CMD | PE10 | P1-28 | Push-pull, **pull-down**, boot'ta LOW |
| Durum LED'leri | PD12..PD15 | On-board | Push-pull |

| LED | Pin | Renk | Anlamı |
| --- | --- | --- | --- |
| Heartbeat | PD12 | Yeşil | 500 ms'de bir yanıp söner (ana döngü çalışıyor) |
| Drogue | PD13 | Turuncu | Drogue komutu verildi |
| Fault | PD14 | Kırmızı | Sensör hatası / FAULT durumu / `Error_Handler` |
| Main | PD15 | Mavi | Main komutu verildi |

## Saat Ağacı ve Çevre Birimleri

| Parametre | Değer | Açıklama |
| --- | --- | --- |
| Saat kaynağı | HSE 8 MHz kristal | Başarısız olursa HSI 16 MHz'e otomatik geçiş |
| PLL | M=8 (HSI'de 16), N=336, P=2, Q=7 | VCO 336 MHz |
| SYSCLK / HCLK | 168 MHz | Flash latency 5 WS, prefetch açık |
| APB1 | 42 MHz (/4) | SPI2, USART2, TIM2 (timer clock 84 MHz) |
| APB2 | 84 MHz (/2) | — |
| SPI2 | 42 MHz / 64 = **656 kHz** | Mode 3 (CPOL=1, CPHA=1), MSB first, 8-bit, software NSS |
| Zaman tabanı | SysTick 1 kHz | `HAL_GetTick()`, `board_millis()` |
| Regülatör | Voltage scale 1 | 168 MHz için gerekli |

**Neden SPI Mode 3 ve 656 kHz?** ADXL375 SPI'da yalnızca Mode 3'ü destekler. MPU9250 ve MS5611 ise Mode 0 ve Mode 3'ü destekler. Bu yüzden Mode 3 üç sensörün ortak paydasıdır. MPU9250'nin konfigürasyon register'larına SPI erişimi 1 MHz ile sınırlıdır. Bus, bu sınırın altında kalan tek bir hızda (656 kHz) çalıştırılır ve sensörler arasında prescaler değiştirmeye gerek kalmaz.

## Sensör Sürücüleri

### SPI bus katmanı (`spi_bus.c`)

- Her işlemden önce **tüm chip-select'ler deselect edilir**, ardından hedef cihaz seçilir. Böylece yanlışlıkla iki cihazın aynı anda seçilmesi (bus contention) engellenir
- Register okumalarında okuma bayrağı `reg | 0x80`, yazmalarda `reg & 0x7F` kullanılır
- Burst okuma en fazla 31 byte'tır. Tüm girişler için `NULL` ve uzunluk kontrolü yapılır
- Her işlemin **20 ms HAL timeout'u** vardır. Takılan bir SPI işlemi döngüyü kilitlemez; okuma hata olarak raporlanır

### MPU9250 (`mpu9250.c`)

| Adım | Register | Değer | Etki |
| --- | --- | --- | --- |
| Kimlik | `WHO_AM_I` (0x75) | beklenen `0x71` | Yanlış veya eksik sensör tespiti |
| Reset | `PWR_MGMT_1` (0x6B) | `0x80` + 100 ms | H_RESET |
| Saat | `PWR_MGMT_1` | `0x01` | En iyi saat kaynağını otomatik seç (gyro PLL) |
| Arayüz | `USER_CTRL` (0x6A) | `0x10` | I2C_IF_DIS: yalnızca SPI modu |
| Gyro DLPF | `CONFIG` (0x1A) | `0x03` | ~41 Hz bant genişliği |
| Gyro aralığı | `GYRO_CONFIG` (0x1B) | `0x18` | ±2000 °/s |
| İvme aralığı | `ACCEL_CONFIG` (0x1C) | `0x18` | ±16 g |
| İvme DLPF | `ACCEL_CONFIG2` (0x1D) | `0x03` | ~45 Hz bant genişliği |

Okuma, `ACCEL_XOUT_H` (0x3B) adresinden başlayan **tek bir 14 byte burst** ile yapılır. İvme, sıcaklık ve gyro aynı anda örneklenir. Veriler big-endian `int16` formatındadır.

### ADXL375 (`adxl375.c`)

| Adım | Register | Değer | Etki |
| --- | --- | --- | --- |
| Kimlik | `DEVID` (0x00) | beklenen `0xE5` | Yanlış veya eksik sensör tespiti |
| Veri hızı | `BW_RATE` (0x2C) | `0x0D` | 800 Hz ODR |
| Format | `DATA_FORMAT` (0x31) | `0x0B` | 4-wire SPI, sağa hizalı, INT active-high |
| Güç | `POWER_CTL` (0x2D) | `0x08` | Measure modu |

Okuma, `DATAX0` (0x32) adresinden başlayan 6 byte'lık **multi-byte burst** ile yapılır (`0x80 | 0x40` bayrakları). Veriler little-endian `int16` formatındadır ve 49 mg/LSB ile ölçeklenir.

### MS5611 (`ms5611.c`)

1. **Reset** (`0x1E`) ve 3 ms bekleme
2. **8 PROM word okuma**, ardından **CRC4 doğrulaması** (TE AN520 algoritması). Fabrika kalibrasyon katsayıları bozuksa sensör kullanılmaz
3. Her döngüde **D1 (basınç)** ve **D2 (sıcaklık)** dönüşümü, OSR 1024 ile. Datasheet'e göre dönüşüm süresi en fazla 2.28 ms, kodda 3 ms bekleniyor
4. Datasheet'teki **1. ve 2. derece sıcaklık kompanzasyonu**: 20 °C altında `T2`, `OFF2`, `SENS2` düzeltmeleri, -15 °C altında ek terimler. Taşmayı önlemek için hesaplar **64-bit tamsayı** ile yapılır
5. **Makullük kontrolü:** 10–120 kPa dışındaki basınç okumaları sensörü sağlıksız (unhealthy) işaretler
6. **İrtifa:** Uluslararası standart atmosfer yaklaşımı:

```math
h = 44330 \left[ 1 - \left( \frac{p}{p_0} \right)^{0.190295} \right]
```

Burada `p0` rampadaki referans basınçtır. Açılışta 32 örneğin ortalaması `double` biriktirici ile alınır, böylece tüm irtifalar rampaya göre (AGL) hesaplanır.

## Sensör Füzyonu ve Kalman Filtresi

### Dikey ivmenin elde edilmesi

Rampadayken dikey eksende 128 örnek (~640 ms) alınır ve ortalaması bias olarak saklanır. Bu ortalama hem sensör offset'ini hem de 1 g'lik yerçekimini içerir:

```math
a_z = \left( f_z - \bar{f}_{z,\text{pad}} \right) \cdot g_0, \qquad g_0 = 9.80665\ \text{m/s}^2
```

İvmeölçer özgül kuvveti (specific force) ölçer. Pad ortalaması çıkarılınca, roket dikeye yakın uçtuğu sürece kinematik dikey ivme elde edilir.

### İvme kaynağı seçimi

| Durum | Kullanılan sensör | Gerekçe |
| --- | --- | --- |
| İkisi de sağlıklı, \|a\| ≤ 12 g | MPU9250 | Çözünürlüğü ~100 kat daha iyi (0.49 mg/LSB, ADXL375'te 49 mg/LSB) |
| İkisi de sağlıklı, \|a\| > 12 g | ADXL375 | 12 g, MPU9250 tam ölçeğinin (±16 g) %75'idir. Doygunluk başlamadan geçiş yapılır |
| Yalnızca biri sağlıklı | Sağlıklı olan | Graceful degradation |

### Filtre modeli

Sabit ivme (constant-acceleration) modeli kullanılır:

```math
\mathbf{x} = \begin{bmatrix} h \\ v \\ a \end{bmatrix}, \qquad
F = \begin{bmatrix} 1 & \Delta t & \tfrac{1}{2}\Delta t^2 \\ 0 & 1 & \Delta t \\ 0 & 0 & 1 \end{bmatrix}, \qquad
Q = \operatorname{diag}(0.05,\ 0.5,\ 2.0)\,\Delta t
```

| Ölçüm | `H` | `R` | Varsayılan ölçüm gürültüsü |
| --- | --- | --- | --- |
| Barometrik irtifa | `[1 0 0]` | 4.0 | σ ≈ 2 m |
| Dikey ivme | `[0 0 1]` | 16.0 | σ ≈ 4 m/s² |

Başlangıç kovaryansı: `P0 = diag(25, 25, 10)`.

**Prediction:**

```math
\mathbf{x}^- = F\mathbf{x}, \qquad P^- = F P F^\top + Q
```

**Update (sequential scalar):** Her ölçüm ayrı ayrı işlenir. İnovasyon kovaryansı `S` skaler olduğu için matris tersi alınmaz:

```math
S = H P^- H^\top + R, \qquad K = \frac{P^- H^\top}{S}, \qquad
\mathbf{x} = \mathbf{x}^- + K\,(z - H\mathbf{x}^-), \qquad P = (I - KH)\,P^-
```

**Tasarım kararları:**

- **Matris tersi yok:** 3×3 matrisler ve skaler update ile döngü başına ~170 çarpma-toplama işlemi yapılır. Cortex-M4F'in tek hassasiyetli FPU'su için ihmal edilebilir bir yük
- **Eksik ölçüme dayanıklılık:** Barometre veya ivmeölçer sağlıksızsa ilgili update atlanır, filtre prediction ile devam eder
- **Gerçek `Δt`:** Her adımda ölçülen gerçek döngü süresi kullanılır. Döngü jitter'ı (bkz. [Zamanlama Bütçesi](#zamanlama-bütçesi)) kestirimi bozmaz
- **Sayısal koruma:** `S ≤ 1e-6` olduğunda update atlanır (sıfıra bölme koruması)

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

| Geçiş | Koşul | Tasarım gerekçesi |
| --- | --- | --- |
| CALIBRATING → ARMED_ON_PAD | Tüm sağlık bayrakları temiz **ve** ≥ 3 s | Sensörlerin oturması. Sağlık bayrağı düşükken sistem arm olmaz |
| ARMED_ON_PAD → BOOST | `h ≥ 15 m` **veya** `a ≥ 3 g` | **Yedekli kalkış tespiti:** biri barometreden, biri ivmeölçerden. Tek sensör kaçırsa da kalkış yakalanır |
| BOOST → COAST | (`t > 0.7 s` **ve** `v > 20 m/s`) **veya** `t > 1.5 s` | Zaman tabanlı fallback ile BOOST'ta takılı kalma engellenir |
| COAST → DROGUE | `t_launch ≥ 2 s`, `h ≥ 50 m`, `v ≤ -3 m/s`, **5 ardışık örnek** (~50 ms) | Zaman kilidi, itki ve basınç bozulmaları sırasında erken ateşlemeyi önler. Debounce, tek örneklik gürültünün apogee sanılmasını engeller |
| DROGUE → MAIN | Drogue'dan ≥ 1 s sonra, `v < -1 m/s`, `h ≤ 600 m` | İki ayırma arasında minimum süre. Main yalnızca alçalırken ve hedef irtifanın altında açılır |
| MAIN → LANDED | `\|v\| ≤ 2 m/s`, `h ≤ 15 m`, **500 ardışık örnek** (~5 s) | İnişin kesin onayı |
| Herhangi biri → FAULT | `sensors_ok == false` (CALIBRATING hariç) | Güvenli tarafta kalma: deploy disarm edilir |

Durum makinesi tamamen saf bir fonksiyondur: `flight_state_update(fsm, input) → output`. Girdi olarak zaman, irtifa, hız, ivme ve sensör sağlığını alır. Çıktı olarak yeni durumu ve olay bayraklarını (`drogue_event`, `main_event`, `fault_event`, `deployment_allowed`) döndürür. HAL çağrısı yapmaz; bu yüzden deterministik olarak test edilebilir.

## Ayırma (Deploy) Güvenliği

Deploy çıkışları birbirinden bağımsız altı katmanla korunur:

1. **Derleme zamanı kilidi:** `ENABLE_DEPLOY_GPIO` tanımlı değilse `DROGUE_CMD` / `MAIN_CMD` pinleri **her koşulda LOW** kalır. Varsayılan build güvenlidir; olaylar yalnızca LED ve log ile gösterilir
2. **Yazılımsal arm:** Çıkışlar yalnızca FSM `deployment_allowed = true` döndürdüğünde arm edilir. `CALIBRATING` ve `FAULT` durumlarında sistem disarm'dır
3. **Tek seferlik ateşleme:** Her kanal uçuş başına yalnızca bir kez tetiklenebilir (hem FSM'de hem `deploy_output`'ta ayrı bayraklarla)
4. **Sınırlı pulse:** Komut `APP_DEPLOY_PULSE_MS` (500 ms) sonra otomatik olarak LOW'a çekilir
5. **Fault davranışı:** Fault anında çıkışlar disarm edilir ve LOW'a çekilir. `Error_Handler()` interrupt'ları kapatır ve pinleri LOW'a çeker
6. **Güvenli boot:** Pinler pull-down ile yapılandırılır. `board_safe_outputs_init()`, GPIO init'ten önce ve sonra çağrılarak tüm CS'leri HIGH, komutları LOW yapar

> ⚠️ **Uyarı:** `DROGUE_CMD` ve `MAIN_CMD` yalnızca **lojik seviye (3.3 V) komut çıkışlarıdır**. Ateşleyici, e-match veya servo gibi yükler doğrudan bu pinlere bağlanmamalıdır. Uygun bir sürücü devresi (MOSFET, akım sınırlama, mekanik arm switch) kullanılmalıdır. Ateşleme donanımıyla yapılan tüm testler yarışma ve güvenlik kurallarına uygun şekilde yapılmalıdır.

Gerçek uçuş için deploy'u açmak:

```c
// Core/Inc/app_config.h
#define ENABLE_DEPLOY_GPIO
```

veya derleyiciye `-DENABLE_DEPLOY_GPIO` ekleyin.

## Hata Tespiti ve Tepki (FDIR)

| Hata modu | Tespit | Sistem tepkisi |
| --- | --- | --- |
| Sensör yok veya yanlış takılmış | `WHO_AM_I = 0x71`, `DEVID = 0xE5` kontrolü (boot'ta) | Boot log'unda `FAIL` olarak raporlanır, kalibrasyonu atlanır |
| Barometre kalibrasyon verisi bozuk | PROM CRC4 (boot'ta) | Boot log'unda `FAIL`, pad referansı alınmaz |
| Anlamsız basınç okuması | 10–120 kPa makullük kontrolü (her döngüde) | Barometre sağlıksız işaretlenir |
| SPI işleminin tamamlanamaması | 20 ms HAL timeout / HAL hata kodu | Okuma başarısız döner, sensör sağlıksız işaretlenir |
| Uçuşta sağlık bayrağı düşmesi | `sensors_ok == false` | `FAULT`: deploy disarm, çıkışlar LOW, kırmızı LED |
| HSE kristal arızası | `HAL_RCC_OscConfig` hata kodu | HSI + PLL ile yine 168 MHz'de devam edilir |
| HAL init hatası | `Error_Handler()` | IRQ kapatılır, deploy pinleri LOW, kırmızı LED, güvenli durma |

> Döngüdeki sağlık bayrağı şu an SPI işleminin başarıyla tamamlanmasına (ve barometrede makullük kontrolüne) dayanıyor. Kimlik kontrolü yalnızca boot'ta yapılıyor. SPI master her zaman saat ürettiği için, bağlantısı kopan bir IMU döngüde "sağlıklı" görünebilir. İyileştirme planı için bkz. [yol haritası](#bilinen-sınırlamalar-ve-geliştirme-yol-haritası).

## Zamanlama Bütçesi

> Aşağıdaki değerler saat konfigürasyonu ve kod üzerinden **hesaplanmış tahminlerdir**, donanım üzerinde ölçülmemiştir. SPI süreleri HAL overhead'ini içermez.

| Adım | Tahmini süre | Hesap |
| --- | --- | --- |
| MPU9250 burst (15 byte) | ~0.18 ms | 15 × 8 bit / 656 kHz |
| ADXL375 burst (7 byte) | ~0.09 ms | 7 × 8 bit / 656 kHz |
| MS5611 SPI trafiği (10 byte) | ~0.12 ms | 2 komut + 2 × 4 byte ADC okuması |
| MS5611 dönüşüm beklemesi | **6–8 ms** | 2 × `HAL_Delay(3)`. HAL minimum süreyi garanti etmek için +1 tick ekler, bu yüzden her bekleme 3–4 ms sürer |
| Kalman + FSM | ihmal edilebilir | ~170 MAC, FPU |
| Telemetri satırı (~75 karakter) | ~6.5 ms | 75 × 10 bit / 115200 baud, blocking, 10 Hz'de bir |
| **Normal döngü toplamı** | **~6.4–8.4 ms** | 10 ms periyodun içinde |
| **Log içeren döngü toplamı** | **~13–15 ms** | Periyodu aşar. Kalman ölçülen `Δt`'yi kullandığı için jitter tolere edilir |

Telemetri bant genişliği: ~75 byte × 10 Hz ≈ 750 B/s. Bu, 115200 baud UART kapasitesinin (~11.5 KB/s) yaklaşık %6.5'i.

Zaman karşılaştırmaları `(now - last) >= period` biçiminde işaretsiz aritmetikle yapılır. Bu yüzden 32-bit `HAL_GetTick()` sayacının ~49.7 günde bir taşması mantığı bozmaz.

## Kaynak Kullanımı ve Build Doğrulaması

| Build | Derleyici | Flash (1 MB) | RAM (128 KB)* |
| --- | --- | --- | --- |
| Debug `-O0 -g3` (Makefile) | arm-none-eabi-gcc 13.2.1 | 49.2 KiB (%4.8) | 2.6 KiB (%2.0) |
| Optimize `-Os` | arm-none-eabi-gcc 13.2.1 | 37.4 KiB (%3.6) | 2.6 KiB (%2.0) |
| Uçuşta kullanılan binary | STM32CubeIDE 1.15.1 (GNU Tools for STM32 12.3) | 32.6 KiB (%3.2) | 2.2 KiB (%1.8) |

\* `.data` + `.bss` + linker script'teki 1.5 KiB minimum heap/stack rezervi. Stack çalışma zamanında kalan RAM'i kullanabilir. 64 KB CCM RAM tamamen boş.

**Derleme uyarıları:** `-Wall -Wextra` ile HAL ve CMSIS dahil **0 uyarı** (`-O0` ve `-Os` build'lerinde).

**En büyük stack frame'leri** (`-Os`, `-fstack-usage`):

| Fonksiyon | Stack | Not |
| --- | --- | --- |
| `main` | 432 B | Sensör struct'ları, Kalman ve FSM state'i stack'te |
| `board_log` | 208 B | 192 byte format buffer'ı |
| `update_scalar` (Kalman) | 160 B | 3×3 ara matrisler |
| `kalman1d_predict` | 152 B | `F`, `FP`, `P_new` |
| `spi_bus_read_registers` | 96 B | 2 × 32 byte TX/RX buffer'ı |

## Kodlama Prensipleri

- **Dinamik bellek yok:** `malloc`/`free` kullanılmaz. Tüm buffer'lar sabit boyutludur ve sınır kontrolü yapılır
- **Tek konfigürasyon noktası:** Tüm uçuş eşikleri `app_config.h` içindedir. Kod içinde dağınık sihirli sayı yoktur
- **Donanımdan bağımsız algoritmalar:** Kalman ve FSM HAL'e bağımlı değildir. Saf fonksiyon arayüzleri sayesinde PC'de test edilebilirler
- **Taşmaya dayanıklı aritmetik:** Barometre kompanzasyonunda 64-bit tamsayı, zaman karşılaştırmalarında wrap-safe işaretsiz aritmetik kullanılır
- **Defensive programming:** Sürücü fonksiyonlarında `NULL` ve uzunluk kontrolü, her SPI işleminde timeout, her sensörde kimlik kontrolü yapılır
- **Fail-safe varsayılanlar:** Deploy çıkışları varsayılan olarak derleme zamanında kapalıdır. Belirsiz her durumda sistem disarm tarafında kalır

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
| `APP_MAIN_MIN_DELAY_AFTER_DROGUE_MS` | 1000 | Drogue ile main arası minimum süre |
| `APP_LANDED_ALTITUDE_M` | 15.0 | İniş tespiti irtifa eşiği |
| `APP_LANDED_VELOCITY_MPS` | 2.0 | İniş tespiti hız eşiği |
| `APP_VERTICAL_AXIS_INDEX` | 2 | Dikey eksen (0=X, 1=Y, 2=Z). Sensör montajına göre ayarlanmalı |
| `APP_DEPLOY_PULSE_MS` | 500 | Deploy komut pulse süresi |

## Telemetri / Log Formatı

USART2 (PA2/PA3), **115200 baud, 8N1**. Açılışta sensör durumları ve kalibrasyon sonuçları yazdırılır (örnek):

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

Olaylar (anında):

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

### Makefile (Linux / Windows)

`arm-none-eabi-gcc` toolchain'i gereklidir. Makefile varsayılan olarak STM32CubeIDE 1.15.1'in gömülü toolchain yolunu kullanır. Farklı bir kurulum için `GCC_BIN` değişkenini override edin:

```bash
# Ubuntu / Debian
sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi
make GCC_BIN=/usr/bin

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

`main.c` içindeki `volatile` değişkenler STM32CubeIDE **Live Expressions** ekranında gerçek zamanlı izlenebilir:

| Değişken | Açıklama |
| --- | --- |
| `altitude_m`, `velocity_mps`, `acceleration_mps2` | Kalman filtresi çıktıları |
| `Pressure`, `Temperature` | MS5611 ölçümleri |
| `mpu_accel_g[3]`, `mpu_gyro_dps[3]` | MPU9250 ölçümleri |
| `adxl_accel_g[3]` | ADXL375 ölçümleri |
| `mpu_ok_debug`, `adxl_ok_debug`, `baro_ok_debug`, `sensors_ok_debug` | Sensör sağlık bayrakları |
| `debug_time_ms`, `SUM` | Zaman ve döngü sayacı |

> `latitude`, `longitude`, `speed`, `satellite_count`, `fix_valid`, `utc_time` ve `Humidity` değişkenleri yer tutucudur. Bu sürümde GPS ve nem sensörü yoktur.

## Proje Yapısı

```
RocketFC_F407_A2/
├── Core/
│   ├── Inc/
│   │   ├── app_config.h        # Uçuş parametreleri
│   │   ├── main.h              # Pin tanımları
│   │   ├── board.h
│   │   ├── spi_bus.h
│   │   ├── mpu9250.h
│   │   ├── adxl375.h
│   │   ├── ms5611.h
│   │   ├── kalman1d.h
│   │   ├── flight_state.h
│   │   └── deploy_output.h
│   └── Src/
│       ├── main.c              # Init, ana döngü, clock/çevre birimi konfigürasyonu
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

## Bilinen Sınırlamalar ve Geliştirme Yol Haritası

**Güvenilirlik**

- **FAULT durumu kalıcı:** Kalibrasyondan sonra herhangi bir sensör okuması başarısız olursa FSM `FAULT`'a geçer ve deploy disarm edilir. İvme kaynağı seçiminde tek sensörle devam edebilen bir fallback olmasına rağmen, FSM şu an üç sensörün de sağlıklı olmasını şart koşuyor. Uçuşta tek bir geçici sensör hatası tüm ayırma sistemini devre dışı bırakabilir. Planlanan çözüm: sensör bazlı degrade mod (ör. barometre sağlamsa yalnızca barometreyle apogee), ardışık hata sayacı ve geçici hata toleransı
- **Sensör sağlığı yalnızca bus seviyesinde:** Boot'taki kimlik/CRC kontrolü başarısız olsa bile döngüdeki sağlık bayrağı bunu hatırlamıyor; IMU'lar için de veri tabanlı bir kontrol yok. Planlanan: boot'ta başarısız olan sensörün kalıcı olarak sağlıksız işaretlenmesi ve arm'ın engellenmesi, döngüde veri tabanlı kontroller (sabit kalan değer, `0x0000`/`0xFFFF` deseni, fiziksel aralık dışı okuma), periyodik `WHO_AM_I` doğrulaması
- **Watchdog yok:** IWDG etkin değil. `HardFault` handler'ı sonsuz döngüye giriyor ve deploy pinlerini LOW'a çekmiyor. Planlanan: IWDG + tüm fault handler'larda güvenli çıkış durumu
- **HSE fallback göstergesi:** HSI'ye geçişte yakılan fault LED'i, boot sırasında `deploy_output_init()` tarafından söndürülüyor. Bu durum log'a da yazılmıyor

**Performans**

- **Blocking I/O:** MS5611 dönüşümü (`HAL_Delay`) ve UART log'u blocking çalışıyor. Bu yüzden log içeren döngüler 10 ms periyodu aşıyor. Planlanan: timer tabanlı asenkron barometre state machine'i ve DMA ile UART
- **Interrupt pinleri kullanılmıyor:** MPU9250 ve ADXL375 data-ready interrupt'ları yapılandırılmış ama polling yapılıyor

**Kestirim**

- **Tek eksen:** Dikey ivme sabit bir sensör ekseninden alınıyor, roketin eğimi (tilt) hesaba katılmıyor. Planlanan: gyro tabanlı attitude kestirimi ve ivmenin dünya eksenine döndürülmesi
- **Basitleştirilmiş process noise:** `Q` diagonal ve `Δt` ile lineer ölçekleniyor. Planlanan: tam ayrık zamanlı (white-noise jerk) `Q` ve sayısal kararlılık için Joseph form kovaryans güncellemesi

**Altyapı**

- **Kalıcı kayıt yok:** Veriler yalnızca UART'tan akıyor. Planlanan: uçuş sonrası analiz için SPI flash veya SD kart kaydı
- **Otomatik test yok:** `kalman1d` ve `flight_state` HAL'den bağımsız olduğu için host tabanlı birim testleri ve sentetik uçuş profiliyle SIL (software-in-the-loop) simülasyonu doğrudan eklenebilir
- **GPS ve telsiz telemetri yok**

## Lisans

`Drivers/` altındaki STM32F4 HAL ve CMSIS dosyaları STMicroelectronics ve Arm'a aittir ve kendi lisans koşullarına tabidir. Proje kodu (`Core/` altındaki uygulama modülleri) için lisans henüz belirlenmemiştir.
