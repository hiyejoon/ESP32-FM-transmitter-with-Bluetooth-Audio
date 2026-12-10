# Standalone ESP32 Bluetooth FM Transmitter

### **No external RF module needed.**

Standalone ESP32 Bluetooth-to-FM transmitter with improved audio quality and significantly reduced noise. This firmware receives Bluetooth audio over A2DP, processes and downsamples the decoded PCM stream, and modulates an FM carrier generated directly by the original ESP32's internal APLL.

This fork bypasses the I2S clock path and uses direct APLL clock routing with fractional-only frequency updates.

Fork of [XtSilan/ESP32-FM-transmitter-with-Bluetooth-Audio](https://github.com/XtSilan/ESP32-FM-transmitter-with-Bluetooth-Audio) with direct APLL-to-GPIO1 routing, fractional-only APLL updates, and DSP/sample-rate tweaks that cut down the white noise on my board.

References used along the way:
- [MhageGH/esp32_BT_Speaker](https://github.com/MhageGH/esp32_BT_Speaker) — A2DP sink reference
- [Alexxdal/ESP32FMRadio](https://github.com/Alexxdal/ESP32FMRadio) — APLL / I2S FM modulation approach

---
## About This Fork

This fork contains several modifications that enabled successful FM reception and improved audio quality on my ESP-WROOM-32 using ESP-IDF 5.5.3.

In my initial setup, Bluetooth A2DP reception and PCM audio processing worked correctly with the original code, but no FM signal could be received.

After several experiments, I resolved the issue by routing the APLL clock directly to GPIO1, bypassing the I2S clock path.
However there was heavy white noise during playback.

But I found a solution! So I changed the modulation path to stop resetting the APLL's sigma-delta modulator on every update.

## Changes from the Original

### 1. Direct APLL Clock Routing

- Routed the APLL clock directly to GPIO1 (TX0).
- Changed the clock selection registers (CLK_OUT1 and CLK_OUT3) to 6.
- Disabled I2S initialization.
- Configured GPIO direction before selecting the clock output function.

### 2. APLL Noise Reduction

- Replaced repeated full APLL configuration with fractional updates when applicable.
- Eliminated unnecessary updates to unchanged integer and output divider parameters.
- Reduced APLL register writes from six to two per sample in the modulation path.
- Stopped the audio modulation timer when Bluetooth playback was paused.

### 3. Audio Processing Improvements

- Disabled the noise gate to preserve quiet musical passages.
- Fixed compressor gain at unity to preserve musical dynamics.
- Reduced excessive audio amplification.
- Relaxed the sample-to-sample slew rate limitation to minimize waveform distortion.

### 4. Increased Audio Sampling Rate

- Increased the audio modulation sampling rate from 8,000 Hz to 12,500 Hz.
- Increased the low-pass filter cutoff frequency from 2,850 Hz to 4,500 Hz.
- Disabled the output slew rate limiter.

## Tested Environment

| Item | Configuration |
|---|---|
| Board | ESP-WROOM-32 |
| Platform | Espressif32 6.13.0 |
| Framework | ESP-IDF 5.5.3 |
| FM Output | GPIO1 (TX0) |
| Configured Frequency | 98.5 MHz |
| Audio Modulation Rate | 12,500 Hz |
| Low-Pass Filter Cutoff | 4,500 Hz |

## Results

Real-time Bluetooth audio was successfully received on an FM radio. ~~Although some noise was present, most of the music was recognizable, including the lyrics.~~ And The Demon, White Noise, has finally been _silenced!_

After optimizing the APLL modulation process and adding some improvements to the audio processing pipeline, the previous overwhelming white noise was largely eliminated.

## Credits

All credit for the original Bluetooth-to-FM project goes to [XtSilan](https://github.com/XtSilan).

Thank you for sharing this fascinating project!

## Upstream Credits

- [XtSilan/ESP32-FM-transmitter-with-Bluetooth-Audio](https://github.com/XtSilan/ESP32-FM-transmitter-with-Bluetooth-Audio)
- [Alexxdal/ESP32FMRadio](https://github.com/Alexxdal/ESP32FMRadio)
- [MhageGH/esp32_BT_Speaker](https://github.com/MhageGH/esp32_BT_Speaker)
- [Espressif ESP-IDF](https://github.com/espressif/esp-idf)

## License

MIT
