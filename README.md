# ESP32 Dual-Mode Oscilloscope & FFT Spectrum Analyzer

A real-time, dual-core digital oscilloscope and 128-point FFT spectrum analyzer built in C with ESP-IDF on the ESP32-D0WD-V3 and a 0.96" SSD1306 I2C OLED display.

## Features
- **Dual-Core FreeRTOS Architecture:** Core 0 handles deterministic ADC sampling and rising-edge trigger alignment; Core 1 handles FFT computation, HUD rendering, button debouncing, and OLED flushing via a single-slot overwrite queue.
- **Time-Domain Oscilloscope Mode:** Plots a 128-sample live waveform with auto-calculated rising-edge midpoint triggering to lock repeating AC waveforms in place, plus live DC/average voltage readout.
- **Frequency-Domain FFT Mode:** Implements an in-place 128-point Radix-2 Cooley-Tukey FFT with Hann windowing and DC-offset removal, displaying 64 magnitude bins and the dominant peak frequency (Hz).
- **Custom SSD1306 I2C Driver:** Written directly against the ESP-IDF `i2c_master` API with a compact 5x7 bitmap font renderer, auto address probing (`0x3C`/`0x3D`), and page-by-page framebuffer flushing.

## Hardware & Pinout
| Component | Pin | ESP32 GPIO | Notes |
|---|---|---|---|
| SSD1306 0.96" OLED | `VCC` / `GND` | `3V3` / `GND` | 128x64 I2C display |
| SSD1306 0.96" OLED | `SDA` / `SCL` | `GPIO 21` / `GPIO 22` | 100 kHz standard mode |
| 10k Potentiometer | Wiper (center) | `GPIO 34` (`ADC1_CH6`) | Analog DC test input (0–3.3 V) |
| Tactile Push Button | Diagonal pins | `GPIO 18` → `GND` | Internal pull-up; toggles `SCOPE`/`FFT` |
| Built-in Test Signal | DAC output | `GPIO 25` → `GPIO 34` | Optional jumper for AC/FFT verification |

## Engineering Notes & Troubleshooting
- **I2C Signal Integrity:** Long breadboard jumper wires and internal pull-ups caused mid-frame NACK errors (`ESP_ERR_INVALID_RESPONSE`) at 400 kHz and with single 1 KB transfers. Lowering the I2C clock to 100 kHz and flushing the framebuffer page-by-page (129-byte packets) resolved dropped frames.
- **Build Environment:** ESP-IDF v6.1.1 (`esp_driver_i2c`, `esp_driver_gpio`, `esp_adc`, `esp_timer`).