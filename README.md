# Footstep detection with an SM-24 geophone

**A low-cost seismic sensor node that detects a person walking from the vibration of their footsteps.**
An SM-24 geophone, a 24-bit ADS1256 converter and an STM32 Nucleo board log ground vibration to a microSD card on battery power. Python tools then label the recordings, train a classifier and detect walkers.

Final-year project by Kostiantyn Dubohrii, School of Engineering, Cardiff University, supervised by Dr Alistair Reid.

![MCU](https://img.shields.io/badge/MCU-STM32F4-03234B?logo=stmicroelectronics&logoColor=white)
![Firmware](https://img.shields.io/badge/firmware-C%20%C2%B7%20STM32%20HAL%20%C2%B7%20FatFs-555555)
![Tools](https://img.shields.io/badge/tools-Python%203-3776AB?logo=python&logoColor=white)
![Status](https://img.shields.io/badge/status-in%20development-orange)

![First walking recording: geophone signal with 14 labelled steps, its spectrogram, and the envelope spectrum showing the step rate](docs/img/first_walk.png)
<sub>First walking recording (15 s, two passes). Left: the 10–100 Hz signal with the 14 labelled steps (triangles) and its spectrogram. Right: the envelope spectrum shows the step rate, 1.55 Hz, 21.7 dB above the background.</sub>

## At a glance

| | |
|---|---|
| **Sensor** | SM-24 geophone, 10 Hz, damped by a 1 kΩ shunt: 20.9 V per m/s of ground velocity |
| **Converter** | ADS1256, 24-bit, gain 64 (±78 mV in 9.3 nV steps), 1000 samples/s |
| **Self‑noise** | 0.60 µV RMS with the inputs shorted (target ≤ 1 µV), about 0.03 µm/s of ground motion |
| **Logger** | Stand-alone and battery-powered, CSV files on microSD. First outdoor run: 18.3 min, no samples lost |
| **Detection** | Trigger → 18 features → random forest → walking rule. It found all 14 steps of the first walking recording |
| **Goal** | The range at which a walker is detected with ≥ 95 % accuracy and ≤ 1 false alarm per hour |

**Status (December 2026):** the development node is built and tested. The outdoor dataset is next, planned for the winter break.

## Why

Ground cameras can confirm an intruder, but recording all the time drains their batteries within hours. What is missing is a cheap sensor that stays on for months and wakes a camera only when someone approaches. Footsteps send vibration through the soil, and a buried geophone picks it up while staying hidden and drawing no power itself.

The project was motivated by the front line in Ukraine, where small infantry groups cross in fog and rain when reconnaissance drones cannot fly. The same node applies to perimeter security in general.

Seismic footstep detectors with laboratory-grade recorders reach tens of metres [1]. The low-cost SM-24 has been tested with a 12-bit converter, reaching 8–16 m [2], and with a 16-bit converter on a Raspberry Pi, without a range being reported [3]. This project measures how far it reaches with a 24-bit converter and a classifier, as detection probability against distance at a fixed false-alarm rate.

## How it works

```mermaid
flowchart TD
    GEO["SM-24 geophone<br/>1 kΩ shunt, AIN1 biased at 1.65 V"] --> ADC["ADS1256 converter<br/>24-bit, gain 64, 1000 samples/s"]
    ADC -- "SPI1 + DRDY" --> MCU["STM32F411 (NUCLEO-64)"]
    BAT["9 V battery pack<br/>fuse, diode, switch"] -- "VIN" --> MCU
    MCU -- "SPI2" --> SD[("microSD card<br/>CSV files")]
    MCU -- "USART2, 921600 Bd" --> PC["Laptop<br/>live viewers"]
    MCU -. "planned" .-> LORA["LoRa alerts"]
    SD --> PY["Python pipeline<br/>label, train, detect"]
```

1. The geophone turns ground velocity into a voltage: 20.9 µV for every µm/s above 10 Hz.
2. The ADS1256 samples it 1000 times a second. At gain 64 it covers ±78 mV in 9.3 nV steps, so a faint, distant step and a stamp beside the sensor both fit in its range.
3. The STM32 reads every sample on the converter's data-ready interrupt, buffers it and writes CSV files to the microSD card. It can also stream the samples to a laptop for live viewing.
4. On the PC, the recordings are filtered to the footstep band (10–100 Hz), candidate events are picked out, and a classifier decides which ones are steps. Three or more steps in a walking rhythm make a walker.

## Hardware

<p align="center">
  <img src="docs/img/photo_nucleo.jpg" width="31%" alt="NUCLEO-F411RE board with jumper wires">
  <img src="docs/img/photo_ads1256.jpg" width="31%" alt="ADS1256 24-bit converter module">
  <img src="docs/img/photo_ads1115.jpg" width="31%" alt="DFRobot ADS1115 16-bit converter module on a breadboard">
</p>
<p align="center"><sub>Left to right: the NUCLEO-F411RE wired up for development, the ADS1256 module, and the ADS1115 fallback converter.</sub></p>

<!-- TODO: add a photo of the SM-24 geophone and one of the node in the field, e.g. docs/img/photo_field.jpg -->

### Parts

| Part | Role | Notes |
|---|---|---|
| SM-24 geophone | Sensor | 10 Hz natural frequency, 28.8 V/(m/s) open circuit, 375 Ω coil, about £53 |
| 1 kΩ resistor | Damping shunt across the coil | Damping 0.25 → 0.69, sensitivity 20.9 V/(m/s) |
| 2 × 10 kΩ resistors | Bias divider | Holds AIN1 at 1.65 V, inside the input buffer's 0–3 V range |
| ADS1256 module | 24-bit ADC | 7.68 MHz crystal, 2.5 V reference, powered from 5 V |
| NUCLEO-F411RE | Microcontroller board | 84 MHz Cortex-M4. The NUCLEO-F401RE is a drop-in replacement |
| Digilent Pmod MicroSD | Storage | SPI2, FAT32 card |
| DFRobot DFR0553 (ADS1115) | Fallback 16-bit ADC | I²C, for close-range tests only |
| 9 V pack (6 × AA), in-line fuse, Schottky diode, switch | Power | Feeds the board's VIN pin |

### Geophone input

<p align="center"><img src="docs/img/front_end_schematic.png" width="75%" alt="Input wiring: the SM-24 coil and the 1 kΩ shunt between AIN0 and AIN1, with AIN1 biased to 1.65 V by two 10 kΩ resistors"></p>

- **Damping.** On its own the SM-24 is lightly damped (ζ = 0.25) and rings at 10 Hz after every impact. The 1 kΩ shunt adds electrical damping and brings ζ to 0.69, close to the flattest response (0.707). An impulse settles within about 93 ms, well inside the 0.5 s between steps. The cost is 2.8 dB of sensitivity.
- **Bias.** The ADS1256 input buffer only works for inputs between 0 and 3 V, but the geophone coil floats. Two 10 kΩ resistors hold AIN1 at 1.65 V, and the footstep signal rides on top. No current flows through the coil, so the divider's own noise appears on both inputs and is rejected.
- **Check before power-up:** AIN0 to AIN1 should read about 270 Ω (the coil in parallel with the shunt).

![Model of the SM-24 for four shunt values: frequency response, impulse response and pole positions](docs/img/geophone_damping.png)
<sub>Model of the SM-24 for four shunt values. The 1 kΩ shunt gives a flat response above 10 Hz and almost no ringing.</sub>

### Pin map (NUCLEO-F411RE / F401RE)

| Signal | MCU pin | Header | CubeMX setting |
|---|---|---|---|
| ADS1256 SCLK | PA5 | D13 | SPI1_SCK |
| ADS1256 DOUT | PA6 | D12 | SPI1_MISO |
| ADS1256 DIN | PA7 | D11 | SPI1_MOSI |
| ADS1256 CS | PB6 | D10 | GPIO output, label `ADS_CS` |
| ADS1256 DRDY | PA9 | D8 | GPIO_EXTI, falling edge, label `ADS_DRDY` |
| microSD SCK | PB13 | CN10-30 | SPI2_SCK |
| microSD MISO | PB14 | CN10-28 | SPI2_MISO, pull-up |
| microSD MOSI | PB15 | CN10-26 | SPI2_MOSI |
| microSD CS | PB12 | CN10-16 | GPIO output, label `SD_CS` |
| microSD card detect | PB1 | CN10-24 | GPIO input, pull-up, label `SD_CD` (optional) |
| ADS1115 SCL / SDA | PB8 / PB9 | D15 / D14 | I2C1, 400 kHz (fallback converter only) |
| Serial to laptop | PA2 / PA3 | ST-LINK USB | USART2, 921600 Bd |
| Stop button | PC13 | blue button B1 | label `B1` (the board's default) |

### Power

The node runs from a 9 V pack through an in-line fuse, a Schottky diode against reverse connection, and a switch, into the board's **VIN** pin (7–12 V).

> [!WARNING]
> On battery, set **JP5 to E5V**, **remove JP1**, and connect the battery **before** the USB cable.
> **Never connect the battery to the E5V pin.** It takes 4.75–5.25 V only: 9 V on E5V destroyed the first board.

## Firmware

The firmware is an STM32CubeIDE project built on the ST HAL and FatFs. The logger is in `geolog.c`; `ads1256.c`, `ads1115.c` and `sd_spi.c` are the drivers.

```mermaid
flowchart LR
    DRDY["DRDY interrupt<br/>1000 per second"] -- "read one sample<br/>over SPI1" --> RING["Ring buffer<br/>4096 samples, about 4 s"]
    RING --> LOOP["Main loop<br/>formats CSV text"]
    LOOP -- "8 KB blocks over SPI2" --> CARD[("microSD<br/>saved every 2 s<br/>new file every hour")]
    LOOP -- "USART2" --> LAPTOP["Laptop<br/>live copy"]
```

- The interrupt only reads the sample and stores it. All card writing happens in the main loop. A card write can pause for a few hundred milliseconds, and the ring buffer rides out these pauses, so no samples are lost.
- Every power-on starts a new session: `GEOLOG/S0045_00.CSV`, `S0045_01.CSV` and so on, with a new part every hour. The file is saved every 2 s, so a power cut loses at most the last 2 s.
- The blue button (B1) writes what is left, closes the file and stops, so the node can be switched off safely. RESET starts a new session.
- If the card fails or is pulled out, the logger retries every second and carries on in a new part.
- Status lines starting with `#` go to the laptop over the ST-LINK serial port. With `UART_MIRROR 1`, every sample is streamed too.
- A recording takes about 78 MB per hour, so a 64 GB card holds about 33 days.
- `GEO_ADC` in `geolog.h` switches between the ADS1256 and the ADS1115 at compile time.

Each file starts with a header that says how to convert it. These are the first lines of the first walking recording:

```text
sample,code,microvolts
# SM-24 geophone, ADS1256 AIN0-AIN1, gain 64, 1000 samples/s, input buffer on, VREF 2500 mV
# session 3, part 0 (new part every 3600 s). sample = count since logging started; a jump = lost samples
# microvolts = code * 2*VREF/gain / 8388607. Ground velocity (m/s) = volts / 20.9
0,-25670,-239.070
1,-18377,-171.149
2,-11909,-110.911
```

<details>
<summary><b>Setting up the CubeMX project</b></summary>

1. **SPI1** (ADS1256): full-duplex master, mode 1 (CPOL low, CPHA 2nd edge). The ADS1256 needs SCLK ≤ 1.92 MHz, so use prescaler 64 (1.31 MHz at 84 MHz). PA5 drives the green LED by default: assign it to SPI1_SCK.
2. **PB6**: GPIO output, label `ADS_CS`. **PA9**: GPIO_EXTI, falling edge, label `ADS_DRDY`; tick its EXTI interrupt in NVIC.
3. **SPI2** (microSD): full-duplex master, mode 0 (CPOL low, CPHA 1st edge). The driver sets the clock itself: about 330 kHz while the card starts, then 5.25 MHz. Pull-up on PB14. **PB12**: GPIO output, label `SD_CS`. Optional **PB1**: GPIO input with pull-up, label `SD_CD`.
4. **FATFS**: User-defined, `USE_LFN` = static buffer on the BSS. `FATFS/Target/user_diskio.c` already calls the `sd_spi.c` driver inside its USER CODE sections, so CubeMX keeps it when it regenerates the code.
5. **USART2**: 921600 Bd. At 115200 Bd the samples would not fit.
6. **Project Manager → Linker Settings**: minimum stack size 0x1000.
7. In `main.c`: `#include "geolog.h"`, then `Logger_Init(&hspi1);` in `USER CODE 2` and `Logger_Task();` inside `while (1)`. Delete any old `HAL_GPIO_EXTI_Callback`, because `geolog.c` provides it.
8. Format the card as **FAT32**. 64 GB cards come as exFAT.

For the ADS1115 instead: I2C1 on PB8/PB9 at 400 kHz with its event and error interrupts, TIM3 with its global interrupt, and `Logger_Init(&hi2c1, &htim3);`.

</details>

## Python tools

The tools are in [`footstep/`](footstep/); run them from that folder.

```bash
pip install -r footstep/requirements.txt
pip install scikit-learn joblib    # only for train_model.py and detect.py
```

| Script | What it does |
|---|---|
| `plot_geophone.py` | Live monitor: waveform, 30 s spectrogram and noise density (`python plot_geophone.py COM3`) |
| `fft_live.py` | Live spectrum, as voltage or as response-corrected ground velocity |
| `live_view.py` | Live view of the logger's stream, with a simple step detector. Finds the ST-LINK port by itself; `--demo` simulates a walker, `--save` keeps a CSV |
| `live_view2.py` | The same for two geophones: raw and 10–100 Hz signal of A and B, step marks and the B − A delay |
| `steplib.py` | Shared settings, filters, trigger, features and CSV loaders (one- and two-geophone files) |
| `wavelet_denoise.py` | Wavelet denoising test |
| `envelope_spectrum.py`\* | Rhythm detector after Houston and McGaffigan [1]: a walker shows a peak at the step rate |
| `label_steps.py`\* | Mark the steps in a recording by hand, with the trigger's suggestions |
| `make_dataset.py`\* | Turn labelled recordings into a table of features |
| `train_model.py`\* | Train and test the classifier (random forest, or `--model svm`) |
| `detect.py`\* | Find steps and walkers in a new recording |

<sub>\* Not in the repository yet.</sub>

<p align="center">
  <img src="docs/img/monitor_lab.png" width="49%" alt="Live monitor with the SM-24 on a laboratory bench">
  <img src="docs/img/live_view_demo.png" width="49%" alt="live_view.py in demo mode with a simulated walker">
</p>
<p align="center"><sub>Left: the live monitor with the geophone on a laboratory bench; short events show as vertical stripes in the spectrogram. Right: <code>live_view.py --demo</code> with a simulated walker; each orange mark is a detected step.</sub></p>

### From recordings to a detector

```bash
python label_steps.py data/d01_S0003_00.CSV   # mark the steps, saves d01_S0003_00_labels.csv
python make_dataset.py data                   # features of every candidate -> dataset.csv
python train_model.py                         # grouped cross-validation, writes model.joblib
python detect.py data/d05_S0001_00.CSV        # steps and walks in a NEW recording
```

Copy the CSVs off the card into `data/` and rename them so that names never repeat. The detector has four stages, with its settings at the top of `steplib.py`:

1. **Pre-processing.** Remove the offset, notch out 50 Hz (Q = 30) and band-pass at 10–100 Hz (fourth-order Butterworth, zero phase).
2. **Trigger.** The envelope (|signal| smoothed at 8 Hz) is compared with its 10 s running median. A candidate is a peak above twice the background and at least 0.25 s after the previous one, like the STA/LTA trigger used in seismology.
3. **Classifier.** 18 features over a 0.5 s window describe each candidate's size, impulsiveness, spectrum and envelope shape. A random forest (300 trees) is the baseline, compared with an SVM. Testing leaves whole recordings out, so a model is never scored on a recording it was trained on.
4. **Walking rule.** At least three steps 0.3–1.2 s apart make a walker, and the cadence is reported.

## Results so far

### Self-noise

With the converter inputs shorted, the node measures **0.60 µV RMS** (peak 2.2 µV): flat noise of 25–30 nV/√Hz from 1 to 500 Hz, with no 50 Hz line. That is about 18 effective bits, and as ground motion only 0.03 µm/s.

<p align="center"><img src="docs/img/monitor_self_noise.png" width="70%" alt="Live monitor with the converter inputs shorted: 0.60 µV RMS of flat noise"></p>

### Background vibration

| Site | RMS (µV) | Ground velocity (µm/s) | Largest event (µV) |
|---|---|---|---|
| Inputs shorted | 0.60 | 0.03 | 2.2 |
| University library | 188 | 9 | 679 |
| Engineering laboratory | 480–870 | 23–42 | 3106 |
| Outdoors, quiet, 10–100 Hz | 0.83 (1.77 as recorded) | 0.04 | – |

<sub>The indoor rows are full-band values from the live monitor. The outdoor row is in the 10–100 Hz band with the card-write pulses cut out (see Known issues), so the rows are not directly comparable.</sub>

Indoors, the background is 300–1500 times the node's own noise and sits right in the footstep band, so indoor sites cannot show the range. Outdoors at a quiet site, the margin in the detection band is only about three. That is why the node uses a 24-bit converter at high gain.

### First walking recording

The first recording made with the logger (session 3, 15 s, two passes; picture at the top) holds 14 steps, labelled by eye. The trigger found all 14, plus one event from handling the box. Steps came every 0.68 s on average, with most of their energy at 20–60 Hz. Even in a 12 s window, the envelope spectrum shows the step rate (1.55 Hz) 21.7 dB above the median and its harmonic (3.1 Hz) 13.6 dB above, over the 11 dB and 7 dB thresholds of [1]. This checks the method at close range; it is not a range result.

<p align="center"><img src="docs/img/wavelet.png" width="75%" alt="Wavelet denoising of the first walking recording: raw and denoised signal, and a faint and a strong step"></p>

<sub>Wavelet denoising (Daubechies-4, six levels, soft threshold, averaged over 32 shifts) cut the background by 40 dB, from 141 to 1.4 µV RMS, but the faint steps kept only 13–15 % of their peak. Features are therefore computed on the band-passed signal.</sub>

### First outdoor test

Session 45 ran for **18.3 minutes on battery with no samples lost**: 1,096,170 samples with no gaps in their numbering. The soil was too hard to push the spike in, so the geophone stood on the surface.

<p align="center"><img src="docs/img/s0045_overview.png" width="85%" alt="Overview of outdoor session 45: RMS per second, the walking stretch with trigger marks, and the spectra of walking and quiet"></p>

<sub>(a) 10–100 Hz RMS in each second of the recording. (b) The walking stretch, with the trigger's 59 candidates, about two a second, peaking at 0.5–0.8 mV. (c) The step spectrum peaks near 190 Hz, above the detection band: most likely a contact resonance of a geophone standing on hard ground.</sub>

## Known issues and lessons learned

### The microSD card writes leak into the signal

![Card-write interference: trigger marks on regular pulses, the gaps between them, and the envelope spectra](docs/img/s0045_write_interference.png)

In the quiet part of the outdoor test, the trigger fired about 150 times a minute on pulses of about 3 µV. 71 % of the gaps between them are 0.36–0.40 s, the time one 8 KB block of text holds (380 samples). They also repeat every 1.9775 s, which is the 2 s save period timed by the converter's crystal. The card's current bursts reach the converter's input, most likely through the shared supply and ground wiring. Because the pulses are regular, they pass the walking rule and give an envelope-spectrum peak 39 dB above the median: to the detector they look like a walker.

**Fix (next):** 100 µF + 100 nF decoupling at the microSD module and a separate ground return for the converter, ideally a separate 3.3 V supply for the card. To confirm the cause, doubling the text block to 16 KB should double the pulse spacing to 0.76 s.

### Other lessons

- **Plant the geophone.** Standing on hard soil, it couples poorly and the steps excite a contact resonance near 190 Hz. Next time the spike goes into a pilot hole.
- **Two boards died.** The first had the 9 V pack connected to E5V, a 5 V input. The second's STM32 shorted internally after it was transported packed tightly in a box with the battery, exposed header pins and jumper wires; the exact cause is unknown. Now: standoffs, a separate battery compartment, soldered wiring, 220–330 Ω series resistors on the signal lines, power off before handling, and the supply rails checked before every power-up.
- **Gain 64 clips close up.** Full scale is ±78 mV, a ground velocity of ±3.7 mm/s, so heavy steps within a few metres clip.
- **The microSD card did not answer at first.** MISO was stuck low: the wire was on the socket's card-detect pin, one header row off. FatFs also started the card only once per reset, so a re-inserted card was never restarted. Both fixes were tried first in a PC simulation that ran the real FatFs code against a simulated card.
- **SPI1 could not be enabled** in CubeMX until PA5 was moved from the green LED to SPI1_SCK.
- **Power.** At gain 64 with the input buffer on, the ADS1256's analogue supply alone draws 36 mA, about 180 mW. The whole node would take about 220 mW, so two lithium D-cells would last only about 18 days. The final node needs a lower-power converter or an event-triggered design.
- **Enclosure.** A 3D-printed PETG case let water in during a 12 h submersion test and during 12 h of moderate to heavy rain. Until it is fixed, the geophone is spiked into the soil and the electronics sit in a sealed box above ground.

## Roadmap

- [x] Node v1 with self-noise ≤ 1 µV RMS (measured 0.60 µV)
- [x] Stand-alone microSD logger on battery
- [x] Live viewers and an end-to-end detection pipeline
- [ ] Rebuild on a NUCLEO-F401RE, on stripboard with standoffs and series resistors
- [ ] Remove the card-write interference, plant the geophone and repeat the outdoor test
- [ ] Log two geophones at once by switching the ADS1256's input multiplexer (firmware and viewer written, hardware test next)
- [ ] Record the outdoor dataset (below)
- [ ] Train and evaluate: detection probability against distance at a fixed false-alarm rate
- [ ] Choose a lower-power converter by re-quantising and down-sampling the recordings
- [ ] LoRa alerts to a laptop at least 200 m away
- [ ] Plug-on PCB (KiCad) with a separate microSD supply and a battery monitor
- [ ] A waterproof enclosure

### Dataset plan

Walkers will follow three straight 80 m lines at 5, 10 and 20 m from geophone A. A second geophone, about 20 m further back, sees the same passes from further away. The plan is 155 filmed passes (normal, running and slow walking, five walkers) and at least 12 h of walker-free background, including rain and wind. Sixty passes with no misses would support a detection probability of at least 95 %, at 95 % confidence.

Footstep amplitude falls with distance through geometric spreading and absorption in the soil [4]: $A(d) = A_0 (d_0/d)^{0.5} e^{-\alpha (d-d_0)}$. The value of $\alpha$ will be fitted to the measured steps.

<p align="center"><img src="docs/img/attenuation_model.png" width="48%" alt="Footstep amplitude model against distance, with the planned line distances marked"></p>
<p align="center"><sub>The model with an illustrative α = 0.04 /m (not measured): spreading dominates up to about 12 m and absorption beyond. Circles: the planned line distances.</sub></p>

## Repository layout

```text
SDS.ioc            STM32CubeIDE / CubeMX project (open the folder in STM32CubeIDE)
Core/Src/          geolog.c, ads1256.c, ads1115.c, sd_spi.c, sdtest.c, main.c
Core/Inc/          geolog.h, ads1256.h, ads1115.h, sd_spi.h, sdtest.h
FATFS/             FatFs glue: Target/user_diskio.c calls the sd_spi.c driver
Drivers/, Middlewares/   ST HAL, CMSIS and FatFs, generated by CubeMX
footstep/          Python tools: steplib.py, live_view.py, live_view2.py, wavelet_denoise.py, ...
footstep/data/     recordings GEOLOG/S0001-S0051 and two card tests
docs/img/          pictures used in this README
docs/              progress review slides
```

Slides: [SM-24 progress review](docs/SM24_progress_review_v5%20%5BAutosaved%5D.pptx) (PowerPoint; GitHub offers it as a download).

## References

1. K. M. Houston and D. P. McGaffigan, "Spectrum analysis techniques for personnel detection using seismic sensors," *Proc. SPIE* 5090, 2003. [doi:10.1117/12.500739](https://doi.org/10.1117/12.500739)
2. G. Koç and K. Yeğin, "Footstep and vehicle detection using seismic sensors in wireless sensor network: field tests," *Int. J. Distributed Sensor Networks* 9(10), 2013. [doi:10.1155/2013/120386](https://doi.org/10.1155/2013/120386)
3. D.-T. Ngo et al., "AI-driven intrusion detection with seismic-acoustic fusion on embedded devices," *IEEE Access* 14, 2026. [doi:10.1109/ACCESS.2026.3665654](https://doi.org/10.1109/ACCESS.2026.3665654)
4. D.-S. Kim and J.-S. Lee, "Propagation and attenuation characteristics of various ground vibrations," *Soil Dynamics and Earthquake Engineering* 19(2), 2000. [doi:10.1016/S0267-7261(00)00002-6](https://doi.org/10.1016/S0267-7261%2800%2900002-6)

Datasheets: Texas Instruments ADS1255/ADS1256; SM-24 geophone element; STMicroelectronics UM1724 (STM32 Nucleo-64 boards).

## Acknowledgements

Supervised by Dr Alistair Reid, School of Engineering, Cardiff University.

<!-- Licence: none chosen yet. Add one (for example MIT) with GitHub's "Add file > Create new file > LICENSE" template, then link it here. -->
