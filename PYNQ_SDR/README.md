# Програмно-визначуваний радіоприймач на PYNQ-Z1 та Jetson AGX Orin

Інженерний цикл про побудову радіокомплексу на серійній платі Digilent PYNQ-Z1 (Zynq-7020) із власними аналоговими вузлами на макетних платах FR4 та обробкою сигналів на NVIDIA Jetson AGX Orin 64GB. Тут зібрано статті, Verilog-код для ПЛІС, програми на C і CUDA, інструменти перевірки та проєкти KiCad 11.

![Паяний монтаж вузла прямого оцифрування AD9226 на макетній платі](img/pynq-sdr-p1-ad9226-3d-wiring-top.png)

*Рис. 1. Паяний монтаж вузла AD9226 на макетній платі.*

На рисунку показано тривимірну модель однієї з п’яти макетних плат. Плати ще не зібрані фізично.

## Статті

Почати варто з мемо: воно пояснює, як розподілено задачі між ПЛІС, процесором Zynq і Jetson.

**Таблиця 1. Матеріали циклу**

| Стаття | Зміст |
|---|---|
| [Архітектурне мемо](DOU-DIY-SDR-PYNQ-Z1-Architecture-Memo-UA.md) | склад комплексу, розподіл обчислень, виводи, конструктив |
| [Частина 1](DOU-PYNQ-Z1-DIY-FPGA-SDR-Part1-XADC-AD9226-DDC-UA.md) | двоканальний XADC, пряме оцифрування КХ на AD9226, DDC у Verilog |
| [Частина 2](DOU-PYNQ-Z1-DIY-FPGA-SDR-Part2-TX-Undersampling-VNA-4GHz-UA.md) | векторний аналізатор кіл 1–30 МГц і проєкт приймального тракту до 2,5 ГГц |
| [Частина 3](DOU-PYNQ-Z1-DIY-FPGA-SDR-Part3-Jetson-Orin-cuFFT-TensorRT-UA.md) | зв’язка з Jetson: PTP, 2D CA-CFAR, класифікація модуляцій |
| [Огляд РЕР/РЕБ, 2100–2700 МГц](DOU-SDR-ELINT-EW-Overview-2100-2700MHz-UA.md) | застосування SDR у військовій розвідці та боротьбі, методи радіоелектронного захисту, план розширення приймача |

## Макетні плати

Кожен вузол має принципову схему, монтажні види з обох боків і тривимірну модель паяння. Проєкти KiCad лежать у [schematics/](schematics/), векторні креслення — у [docs/kicad11/](../docs/kicad11/).

**Таблиця 2. Вузли та креслення**

| Вузол | Плата | Схема | Монтаж зверху | Монтаж знизу |
|---|---|---|---|---|
| Квадратурні входи XADC | SKV230, 50 × 70 мм | [SVG](../docs/kicad11/pynq-sdr-p1-xadc-schematic.svg) | [2D](img/pynq-sdr-p1-xadc-wiring.png), [3D](img/pynq-sdr-p1-xadc-3d-wiring-top.png) | [2D](img/pynq-sdr-p1-xadc-wiring-bottom.png), [3D](img/pynq-sdr-p1-xadc-3d-wiring-bottom.png) |
| Пряме оцифрування КХ | SKV232, 70 × 90 мм | [SVG](../docs/kicad11/pynq-sdr-p1-ad9226-schematic.svg) | [2D](img/pynq-sdr-p1-ad9226-wiring.png), [3D](img/pynq-sdr-p1-ad9226-3d-wiring-top.png) | [2D](img/pynq-sdr-p1-ad9226-wiring-bottom.png), [3D](img/pynq-sdr-p1-ad9226-3d-wiring-bottom.png) |
| Векторний аналізатор кіл | SKV173, 80 × 120 мм | [SVG](../docs/kicad11/pynq-sdr-p2-vna-tx-schematic.svg) | [2D](img/pynq-sdr-p2-vna-wiring.png), [3D](img/pynq-sdr-p2-vna-3d-wiring-top.png) | [2D](img/pynq-sdr-p2-vna-wiring-bottom.png), [3D](img/pynq-sdr-p2-vna-3d-wiring-bottom.png) |
| Конвертер до 2,5 ГГц | SKV173, 80 × 120 мм | [SVG](../docs/kicad11/pynq-sdr-p2-uhf-4ghz-schematic.svg) | [2D](img/pynq-sdr-p2-uhf-wiring.png), [3D](img/pynq-sdr-p2-uhf-3d-wiring-top.png) | [2D](img/pynq-sdr-p2-uhf-wiring-bottom.png), [3D](img/pynq-sdr-p2-uhf-3d-wiring-bottom.png) |
| Міст рівнів PYNQ-Z1 – Jetson | SKV230, 50 × 70 мм | [SVG](../docs/kicad11/pynq-sdr-p3-hetero-sync-schematic.svg) | [2D](img/pynq-sdr-p3-orin-wiring.png), [3D](img/pynq-sdr-p3-orin-3d-wiring-top.png) | [2D](img/pynq-sdr-p3-orin-wiring-bottom.png), [3D](img/pynq-sdr-p3-orin-3d-wiring-bottom.png) |

Нижні монтажні види дзеркальні: так плату видно під час паяння.

Схема конвертера містить повний тракт: діапазонні фільтри, малошумний підсилювач, змішувач, підсилювачі гетеродина і проміжної частоти. Плату ще не зібрано, розрахунок шуму наведено в [Частині 2](DOU-PYNQ-Z1-DIY-FPGA-SDR-Part2-TX-Undersampling-VNA-4GHz-UA.md).

## Структура каталогу

**Таблиця 3. Каталоги**

| Каталог | Вміст |
|---|---|
| [rtl/](rtl/) | Verilog: приймальний DDC із передаванням по UDP, синхронний детектор VNA, імпульси синхронізації; тестбенчі та обмеження виводів |
| [tools/](tools/) | еталонна модель DDC, калібрування SOL, тести, перетворення бітстриму, програми для Zynq |
| [labs/](labs/) | лабораторні роботи: захоплення XADC з драйвером ядра Linux, вимірювання синхронізації |
| [host_orin/](host_orin/) | приймання відліків, обробка на GPU (cuFFT, CFAR, TensorRT) та навчання класифікатора для Jetson |
| [results/](results/) | журнали вимірювань і звіти розміщення та трасування ПЛІС |
| [schematics/](schematics/) | проєкти KiCad 11, бібліотеки та генератори монтажних видів |
| [img/](img/) | рисунки статей |

## Як перевірити

Для симуляції потрібен Icarus Verilog, для тестів — Python із pytest і NumPy. Апаратна частина для цього не потрібна.

<details>
<summary>Команди симуляції та тестів (bash, з каталогу PYNQ_SDR)</summary>

```bash
# Симуляція синхронного детектора VNA та блока синхронізації
make -C rtl sim

# Тести еталонних моделей та обробки даних
python3 -m pytest tools labs/p1_xadc labs/p3_sync
```

</details>

Бітстрими збираються відкритим набором інструментів openXC7 (Yosys і nextpnr-xilinx). Шляхи до нього задано на початку [rtl/Makefile](rtl/Makefile), тому на іншому комп’ютері їх треба змінити.

<details>
<summary>Команди збирання бітстримів і програм (bash, з каталогу PYNQ_SDR)</summary>

```bash
# Три бітстрими для xc7z020
make -C rtl all

# Програми для Jetson AGX Orin (потрібні CUDA і, за наявності, TensorRT)
make -C host_orin

# Перевірка схем і плат усього репозиторію (KiCad 11):
# ERC, DRC, відповідність плати схемі, перелік кіл SDR-плат
make -C .. verify
```

</details>

## Перед підключенням живлення

- На клемники живлення плат із LT3042 подавайте 6 В (допустимо 5,5–6,5 В). Від 5 В стабілізатор із виходом 4,99 В не працюватиме як слід.
- Входи й виходи Jetson працюють із рівнем 1,8 В. Сигнали 3,3 В від PYNQ-Z1 подавайте лише через міст рівнів.
- На виводах 1 і 2 колодки J31 носія reServer J501 є 12 В. Перевірте орієнтацію роз’єму та налаштування виводів за [Частиною 3](DOU-PYNQ-Z1-DIY-FPGA-SDR-Part3-Jetson-Orin-cuFFT-TensorRT-UA.md).

Ліцензія — у файлі [LICENSE](../LICENSE).
