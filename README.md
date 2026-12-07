# Amateur Radio & FPGA/GPU SDR DIY (`amateur-radio-diy`)

> **Автор:** Микола Федчик (Mykola Fedchyk)  
> **Призначення репозиторію:** Відкриті навчально-практичні та інженерні матеріали з радіоелектроніки, цифрової обробки сигналів (DSP) і програмно-визначуваних радіосистем (SDR) — із верифікованими принциповими схемами у **KiCad 10** (`0` помилок і попереджень ERC), монтажними діаграмами у роздільній здатності **300 DPI** та перевіреним вихідним кодом на **C11**, **Verilog-2005** і **Python**.

---

## Структура проєкту

Репозиторій об’єднує два послідовні цикли — від фундаментальної фізики коливального контуру на безпаяльній макетній платі до багатоканального гетерогенного комплексу радіомоніторингу на базі ПЛІС та вбудованого GPU-сервера:

### 1. [`Radio_Circuits/`](Radio_Circuits/) — Практичний курс «Основи радіоланцюгів для програмістів» (5 частин)

Науково-популярний лабораторний практикум для розробників ПЗ, студентів інженерних спеціальностей і радіоаматорів-початківців на базі безпаяльних макетних плат Global BB-801 / BB-102, мікроконтролерів Raspberry Pi Pico 2 WH (RP2350) та трансиверів LoRa SX1262:

- **[Методичний і технічний стандарт курсу](Radio_Circuits/DOU-Radio-Circuits-For-Programmers-Series-Memo-UA.md)**
- **[Частина 1. Електромагнітні хвилі, RCL-кола, резонанс Томсона, діод Шотткі й аналоговий приймач із варикапним налаштуванням](Radio_Circuits/DOU-Radio-Circuits-For-Programmers-Part1-Waves-RCL-Pico-UA.md)**
- **[Частина 2. Амплітудна і телеграфна модуляція, настільний індуктивний маячок, теорема Котельникова—Найквіста—Шеннона, АЦП та програмне АРУ на RP2350](Radio_Circuits/DOU-Radio-Circuits-For-Programmers-Part2-Resonance-Modulation-AM-UA.md)**
- **[Частина 3. Супергетеродин, дзеркальний канал, односмугова модуляція (SSB), синтезатор Si5351A, змішувач Тейло та квадратурний I/Q SDR](Radio_Circuits/DOU-Radio-Circuits-For-Programmers-Part3-Heterodyne-IQ-SDR-Pico-UA.md)**
- **[Частина 4. Лінійна частотна модуляція LoRa (CSS), автономна пакетна мережа Store-and-Forward у стилі FidoNet та мовний вокодер Codec2](Radio_Circuits/DOU-Radio-Circuits-For-Programmers-Part4-LoRa-Mesh-Fidonet-Codec2-UA.md)**
- **[Частина 5. Криптографічний захист відкритого радіоканалу за принципом Zero-Trust: Ed25519, X25519, ChaCha20-Poly1305, сліпий репітер та захист від повторів](Radio_Circuits/DOU-Radio-Circuits-For-Programmers-Part5-Crypto-Auth-ZeroTrust-LoRa-UA.md)**
- **[`Radio_Circuits/schematics/`](Radio_Circuits/schematics/)** — 8 проєктів принципових схем KiCad 10 (`.kicad_sch`), бібліотека символів `RadioCourse.kicad_sym` і генератори монтажних схем на макетних платах.

---

### 2. [`PYNQ_SDR/`](PYNQ_SDR/) — Інженерний цикл «Програмно-визначуваний радіоприймач на Zynq-7020 та Jetson AGX Orin» (3 частини)

Поглиблений цикл для практикуючих інженерів апаратного забезпечення, розробників під ПЛІС (FPGA), фахівців із вбудованих систем реального часу та цифрової обробки радіосигналів:

- **[Архітектурне мемо та розподіл виводів комплексу PYNQ-Z1 + Jetson AGX Orin 64GB](PYNQ_SDR/DOU-DIY-SDR-PYNQ-Z1-Architecture-Memo-UA.md)**
- **[Частина 1. Ревізія PYNQ-Z1, синхронний Dual-SAR XADC, пряме оцифрування КХ 65 MSPS на AD9226 та синтез багатокаскадного DDC у Verilog](PYNQ_SDR/DOU-PYNQ-Z1-DIY-FPGA-SDR-Part1-XADC-AD9226-DDC-UA.md)**
- **[Частина 2. Когерентний векторний аналізатор антен (VNA) із деембедингом SOL та НВЧ-тракт 50 МГц – 4,4 ГГц із підвибіркою високої ПЧ 78,0 МГц у третій зоні Найквіста](PYNQ_SDR/DOU-PYNQ-Z1-DIY-FPGA-SDR-Part2-TX-Undersampling-VNA-4GHz-UA.md)**
- **[Частина 3. Гетерогенний комплекс PYNQ-Z1 + NVIDIA Jetson AGX Orin: узгодження 3,3/1,8 В (TXS0108E), синхронізація IEEE 1588 PTPv2, Zero-Copy LPDDR5, детектор 2D CA-CFAR і класифікація модуляцій за 1,64 мс](PYNQ_SDR/DOU-PYNQ-Z1-DIY-FPGA-SDR-Part3-Jetson-Orin-cuFFT-TensorRT-UA.md)**
- **[`PYNQ_SDR/schematics/`](PYNQ_SDR/schematics/)** — 5 проєктів принципових схем KiCad 10 (`.kicad_sch`), бібліотека символів `PYNQSDR.kicad_sym` і скрипти генерації монтажних та спектральних діаграм.

---

## Перевірка принципових схем та відтворення ілюстрацій

Усі 13 принципових електричних схем репозиторію проходять автоматичну перевірку електричних правил з’єднань KiCad 10 CLI без жодної помилки чи попередження:

```bash
# Електрична перевірка всіх принципових схем обох серій
for sch in Radio_Circuits/schematics/*/*.kicad_sch PYNQ_SDR/schematics/*/*.kicad_sch; do
  kicad-cli sch erc --exit-code-violations "$sch"
done

# Повторна генерація схем та 300-DPI ілюстрацій інженерної серії PYNQ + Orin
python3 PYNQ_SDR/schematics/build_pynq_kicad.py
python3 PYNQ_SDR/schematics/generate_pynq_visuals.py
```

---

## Ліцензія

Матеріали та вихідний код репозиторію поширюються на умовах ліцензії, наведеної у файлі [`LICENSE`](LICENSE). Графічні контури плат Raspberry Pi Pico / Pico 2 W у монтажних схемах `Radio_Circuits/` адаптовано з офіційної документації Raspberry Pi Ltd на умовах CC BY-SA 4.0.
