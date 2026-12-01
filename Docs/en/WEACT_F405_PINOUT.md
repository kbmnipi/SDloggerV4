# 🗺️ WeAct STM32F405RGT6 64-Pin Core Board — Hardware Pinout & Schematic Notes

English mirror of `Docs/WEACT_F405_PINOUT.md` (identical `§1..§8` numbering and tables).

**Document status (finding A25):** this is **board reference material**, not the project's source of truth. The former
claim "Single Source of Truth" has been dropped: the normative firmware pin table is
**`Docs/01_hardware_and_build.md §2`**; on any discrepancy `Docs/01` wins. Everything contradicting `Docs/01` has been
corrected below by the owner's decision (decision 0.4).

The V3 legacy (LIS3DSH, "168 MHz") was removed: the project accelerometer is **BMI160**, the frequency is **84 MHz**
permanently.

## 1. Data storage (MicroSD / TF interface)
The SD card is soldered directly to the built-in **SDIO (4-bit)** controller. No SPI!
| Function | MCU pin | Note |
| :--- | :--- | :--- |
| SDIO_D0 | **PC8** | Data 0; **external 33 kΩ pull-up to 3.3 V hand soldered** (resistor left over from the previous project) — in parallel with the MCU **internal** pull-up, which must stay enabled (`src/bsp_sdio.c`). The former line "there is no external resistor on the board" was withdrawn based on the M1 result (2026-11-30) |
| SDIO_D1 | **PC9** | Data 1; no external resistor → MCU **internal** pull-up only |
| SDIO_D2 | **PC10** | Data 2; no external resistor → MCU **internal** pull-up only |
| SDIO_D3 | **PC11** | Data 3; board external pull-up **R11 = 100 kΩ to VDD33** (decision 0.4). There is no hand-soldered 33 kΩ on D3 |
| SDIO_CMD | **PD2** | Command line; **external 33 kΩ pull-up to 3.3 V hand soldered** (resistor left over from the previous project) — in parallel with the MCU **internal** pull-up (`src/bsp_sdio.c`). The former line "there is no external pull-up on the board" was withdrawn based on the M1 result (2026-11-30); "pulled to VDD33 through 100k" was wrong earlier too — the 100 kΩ belongs to D3, not to CMD |
| SDIO_CK | **PC12** | Clock |
| **SD_Card_Detect (CD)**| **PA8** | Mechanical slot switch of NC type (series R12 = 10 kΩ). **Card inserted → PA8 HIGH**; no card → the switch ties the line to GND → PA8 LOW. Active HIGH = inserted (contrary to early board revisions). The CD chain and the R11/R12 values must be re-verified on the V11 schematic (open question **D2**) |

## 2. User interface (buttons and LEDs)
Caution: the buttons on this board are **Active HIGH**!
| Function | MCU pin | Logic / circuit |
| :--- | :--- | :--- |
| **User Button (KEY)** | **PC13** | On press it closes to **VDD33 (3.3 V)** through a 330 Ω resistor. Has a pull resistor. |
| **LED Blue** | **PB2** | Anode to the PB2 pin through a 5.1k resistor, cathode to GND. **Active HIGH** (1 = lit). The only state and error-code indicator (`Docs/06`). |
| **LED Red** | — | It is the power (PWR) indicator. Connected directly to VDD33. Lit whenever the board is powered. |

## 3. Clocking and RTC
Two physical quartz resonators are fitted on the board.
| Function | MCU pins | Frequency | Note |
| :--- | :--- | :--- | :--- |
| **HSE** (High-Speed) | **PH0** / **PH1** | 8 MHz | Main clock source for the PLL. In the project the PLL yields **84 MHz** (`Docs/01 §3`); dynamic frequency change is forbidden |
| **LSE** (Low-Speed) | **PC14** / **PC15** | 32.768 kHz | Occupied by the board watch crystal. **RTC is not introduced into the project** (out of scope): `HAL_RTC_MODULE_ENABLED` off, FatFs `_FS_NORTC = 1`, no time fields in the VLOG format (`Docs/04 §1.1`). The former "for RTC one must select LSE" was removed as a requirement without a consumer (finding **A27**) |

## 4. Power and VBAT
| Function | MCU pin | Note |
| :--- | :--- | :--- |
| **VBAT** | **VBAT** | RTC supply. The board has a battery holder/pin protected by a BAT54C diode. RTC is unused → no external part is connected to VBAT |
| **VDD33** | VDD / VDDA | Main 3.3 V supply (through the ME6231A33PG LDO from USB VBUS or an external VCC). VDD monitoring is done via `VREFINT`/`PVD`, not through an external pin (`Docs/06 §2.1`) |

## 5. Debug (SWD)
| Function | MCU pin | Note |
| :--- | :--- | :--- |
| SWDIO | **PA13** | Data |
| SWCLK | **PA14** | Clock |

Project upload and debugging — **ST-Link / SWD** (`upload_protocol = stlink`, `debug_tool = stlink`); the WeAct
MiniDebugger works as an SWD interface (`Docs/01 §4.1`).

## 6. BMI160 sensor (SPI1) — project pins
SPI1 is brought out to the board headers; the sensor is connected with 8–10 cm leads.

| Function | MCU pin | Note |
| :--- | :--- | :--- |
| SPI1_SCK | **PA5** | Brought to header P1 (pin 15). Mode 3 (CPOL=1, CPHA=1), 5.25 MHz |
| SPI1_MISO | **PA6** | Brought to header P1 (pin 17). The module's `SA0/SDO` |
| SPI1_MOSI | **PA7** | Brought to header P1 (pin 18). The module's `SDA` |
| BMI160_CS | **PA4** | Brought to header P1 (pin 14). Driven in software (Push-Pull, active LOW, rests at HIGH). **External 33 kΩ pull-up to 3.3 V hand soldered** (resistor left over from the previous project): it holds `CS` at HIGH while the MCU pin is not yet configured, i.e. during the whole BOOT the sensor stays unselected and in SPI mode (M1 observation, 2026-11-30). In code the pin is `GPIO_NOPULL` (`src/drv_bmi160.c`) — the external pull-up and the push-pull output do not conflict |
| **BMI160_INT1** | **PB5** | **EXTI9_5 input** — the sensor FIFO watermark. Whether PB5 is brought to a WeAct header and whether it is occupied by something on the board — **open question D2** (check on the V11 schematic) |

## 7. UART1 (debug console)
| Function | MCU pin | Note |
| :--- | :--- | :--- |
| UART1_TX | **PA9** | AF7, 115200 8N1; on the board brought to the MiniDebugger contacts |
| UART1_RX | **PA10** | AF7, 115200 8N1 |

## 8. USB Type-C (for the future)
| Function | MCU pin | Note |
| :--- | :--- | :--- |
| USB_DP | **PA12** | Data Plus |
| USB_DN | **PA11** | Data Minus |

---
**⚠️ IMPORTANT NOTES FOR CODE AND CUBEMX:**
1. The button (PC13) is active HIGH (pressed -> pin reads 1).
2. SD-card detection (PA8) is active HIGH (card inserted -> pin reads 1, removed -> 0) — NC-type switch.
3. The LED (PB2) lights with a HIGH level (write 1 -> lit).
4. Pull-ups (clarified by the M1 result, 2026-11-30): **PC8 (D0)** and **PD2 (CMD)** — hand-soldered external
   **33 kΩ to 3.3 V** in parallel with the MCU internal pull-up (ST: ~30…50 kΩ → total ≈ 19 kΩ); the internal pull-up
   must stay enabled (`src/bsp_sdio.c`). **PC9/PC10 (D1, D2)** — internal only. **PC11 (D3)** — board external R11
   **100 kΩ**. M1 confirmed the lines resting HIGH (`[SDIO] Line idle: GPIOC IDR / GPIOD IDR`); the 4-bit switch
   failure is unrelated to the pulls (see `Docs/07 §2`, formerly a section of `Docs/03` titled "SDIO 4-bit
   Initialization Bug (HAL 1.28.3)"): the card's 4 mA output would drive any 33 kΩ, and STBITERR is a DPSM-receiver
   flag that does not arise from a CMD pull-up.
5. The open item "HIL vs Production Pin Conflict" (previously cut off mid-sentence) is **closed**: the only
   conflicting pair in the project was `PA4` (BMI160_CS) versus `LIS3DSH_CS` in V3; LIS3DSH is absent in V4, so there
   are no project pin conflicts. The PB5 (INT1) check remains open (**D2**).
