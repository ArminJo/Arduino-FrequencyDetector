<div align = center>

# [Frequency Detector](https://github.com/ArminJo/Arduino-FrequencyDetector) Library for Arduino and ATtinys

Detects the main frequency of an analog signal **from 75 Hz to 9612 Hz**.<br/>
It even works on an ATtiny85 running at 1 MHz, there from 150 Hz to 2403 Hz.<br/>
The input signal can be plotted to the Arduino Serial Plotter, resulting in a **simple oscilloscope** to check the signal.<br/>
Only tested on ATtiny85 and ATmega328P.

[![Badge License: GPLv3](https://img.shields.io/badge/License-GPLv3-brightgreen.svg)](https://www.gnu.org/licenses/gpl-3.0)
 &nbsp; &nbsp; 
[![Badge Version](https://img.shields.io/github/v/release/ArminJo/Arduino-FrequencyDetector?color=yellow&logo=DocuSign&logoColor=white)](https://github.com/ArminJo/Arduino-FrequencyDetector/releases/latest)
 &nbsp; &nbsp; 
[![Badge Commits since latest](https://img.shields.io/github/commits-since/ArminJo/Arduino-FrequencyDetector/latest?color=yellow)](https://github.com/ArminJo/Arduino-FrequencyDetector/commits/master)
 &nbsp; &nbsp; 
[![Badge Build Status](https://github.com/ArminJo/Arduino-FrequencyDetector/workflows/LibraryBuildWithAction/badge.svg)](https://github.com/ArminJo/Arduino-FrequencyDetector/actions)
 &nbsp; &nbsp; 
![Badge Hit Counter](https://visitor-badge.laobi.icu/badge?page_id=ArminJo_Arduino-FrequencyDetector)
<br/>
<br/>
[![Stand With Ukraine](https://raw.githubusercontent.com/vshymanskyy/StandWithUkraine/main/badges/StandWithUkraine.svg)](https://stand-with-ukraine.pp.ua)

Available as [Arduino library "Arduino-FrequencyDetector"](https://www.arduinolibraries.info/libraries/frequency-detector).

[![Button Install](https://img.shields.io/badge/Install-brightgreen?logoColor=white&logo=GitBook)](https://www.ardu-badge.com/Arduino-FrequencyDetector)
 &nbsp; &nbsp; 
[![Button Changelog](https://img.shields.io/badge/Changelog-blue?logoColor=white&logo=AzureArtifacts)](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#revision-history)

</div>

#### If you find this library useful, please give it a star.

&#x1F30E; [Google Translate](https://translate.google.com/translate?sl=en&u=https://github.com/ArminJo/Arduino-FrequencyDetector)

<br/>

YouTube video of the WhistleSwitch example in action.

[![Demonstration of 3 whistle switches in one room](https://i.ytimg.com/vi/_e2mElB8zJs/hqdefault.jpg)](https://www.youtube.com/watch?v=_e2mElB8zJs)

<br/>

# Table of content
- [Usage](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#usage)
- [Frequency ranges](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#frequency-ranges)
- [Internal operation](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#internal-operation)
- [Error codes](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#error-codes)
- [Compile options / macros for this library](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#compile-options--macros-for-this-library)
- [Using ATtinies](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#using-attinies)
- [SimpleFrequencyDetector example](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#simplefrequencydetector-example)
- [WhistleSwitch example](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#whistleswitch-example)
- [Schematics](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#schematics)
- [Revision History](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#revision-history)

<br/>

# Usage
Connect the signal, e.g. of a MAX9814 microphone module, to pin A1 as shown in the [schematics](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#schematics).

```c++
#include <Arduino.h>

//#define FREQUENCY_RANGE_LOW  // Enable it for frequencies below 500 Hz
//#define FREQUENCY_RANGE_HIGH // Enable it for frequencies above 2000 Hz
#include "FrequencyDetector.hpp"

void setup() {
    Serial.begin(115200);
    // Use channel A1 and the internal 1.1 volt reference
    setFrequencyDetectorReadingValues(ADC_CHANNEL_DEFAULT, INTERNAL, PRESCALE_VALUE_DEFAULT, RAW_VOLTAGE_MIN_DELTA_DEFAULT);
    setFrequencyDropoutDefaults();
    setFrequencyDetectorMatchValues(1400, 1700); // Range for match in Hz
}

void loop() {
    readSignal(); // Blocks for 53 ms on an Uno
    uint16_t tFrequency = doEqualDistributionPlausi();
    computeDirectAndFilteredMatch(tFrequency);

    if (tFrequency > SIGNAL_MAX_ERROR_CODE) {
        Serial.print(tFrequency);
        Serial.println(F(" Hz"));
    }
    if (FrequencyDetectorControl.FrequencyMatchFiltered == FREQUENCY_MATCH) {
        Serial.println(F("Match"));
    }
}
```

There are additional [functions](https://github.com/ArminJo/Arduino-FrequencyDetector/blob/master/src/FrequencyDetector.h#L311) to set parameters, to print internal data and to print data for the Serial Plotter of Arduino 1.8.19.

<br/>

# Frequency ranges
The range is selected by a macro, which must be defined **before** the line `#include "FrequencyDetector.hpp"`.

| Macro | Time per sample | 1024 samples<br/>(e.g. Uno) | 512 samples<br/>(ATtiny) |
|-|-:|-:|-:|
| `FREQUENCY_RANGE_LOW` | 104 &micro;s | 75 to 1202 Hz | 150 to 1202 Hz |
| `FREQUENCY_RANGE_DEFAULT` | 52 &micro;s | **150 to 2403 Hz** | **300 to 2403 Hz** |
| `FREQUENCY_RANGE_HIGH` | 13 &micro;s | 600 to 9612 Hz | 1200 to 9612 Hz |

- `FREQUENCY_RANGE_DEFAULT` is used if no macro is defined.
- `FREQUENCY_RANGE_HIGH` is not available at 1 MHz CPU clock, because the CPU is too slow to process a sample in time.
- The CPU clock must be 16, 8 or 1 MHz.

<br/>

# Internal operation
This library analyzes a (microphone) signal and outputs the detected frequency. It simply counts zero crossings and **does not use FFT**.<br/>
It works like the [Arduino Simple Audio Frequency Meter](https://www.arduino.cc/en/Tutorial/SimpleAudioFrequencyMeter), but includes an additional noise check.

The ADC sample data is **not** stored in RAM. Only the period lengths (between 2 triggers) are stored in the `PeriodLength[]` array,
which is a byte array with a size of `NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION / 8`, i.e. 128 or 64 bytes.

The **timer 0 interrupt**, which counts the milliseconds, **is disabled during reading**, otherwise the results would be partially invalid.
The value of `millis()` is adjusted after reading, which may introduce an error of up to 1.5 %.

All results are stored in the structure `FrequencyDetectorControl`. They are computed by 3 functions, which must be called in this order:

### 1. readSignal()
Reads 1024 samples (512 for ATtinies) and computes:

| Value | Content |
|-|-|
| `FrequencyRaw` | Frequency of the signal in Hz or an [error code](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#error-codes). This is also the return value. |
| `SignalDelta` | Amplitude, i.e. maximum - minimum of all samples |
| `AverageLevel` | Average of all samples |
| `PeriodLength[]` | Length of each period in number of samples |

### 2. doEqualDistributionPlausi()
Checks if the signal is valid / not noisy.
At most 1/8 of the periods may be longer than 1.5 times or shorter than 0.75 times the average period.
Otherwise, `FrequencyRaw` is overwritten with the error code `SIGNAL_DISTRIBUTION_PLAUSI_FAILED`.

### 3. computeDirectAndFilteredMatch()
Checks if the frequency is between `FrequencyMatchLow` and `FrequencyMatchHigh`.
It ignores short dropouts and low pass filters the result to get smooth transitions between the 3 match states too low, match and too high. It computes:

| Value | Content |
|-|-|
| `FrequencyMatchDirect` | Match state of the last reading |
| `FrequencyMatchFiltered` | Low pass filtered match state |
| `FrequencyFiltered` | Low pass filtered frequency in Hz |

The match state is one of `FREQUENCY_MATCH_INVALID`, `FREQUENCY_MATCH_TOO_LOW`, `FREQUENCY_MATCH` or `FREQUENCY_MATCH_TOO_HIGH`.

<br/>

# Error codes
Values of `FrequencyRaw` up to `SIGNAL_MAX_ERROR_CODE` (4) are error codes. The corresponding text is available in the array `ErrorStrings[]`.

| Value | Name | Reason |
|-:|-|-|
| 0 | `SIGNAL_NO_TRIGGER` | No complete period detected |
| 1 | `SIGNAL_STRENGTH_LOW` | Amplitude is below `RawVoltageMinDelta` |
| 2 | `SIGNAL_FREQUENCY_TOO_LOW` | Less than 8 periods detected |
| 3 | `SIGNAL_FREQUENCY_TOO_HIGH` | Less than 8 samples per period |
| 4 | `SIGNAL_DISTRIBUTION_PLAUSI_FAILED` | Period lengths are too different, e.g. for noise |

<br/>

# Compile options / macros for this library
To customize the library to different requirements, there are some compile options / macros available.<br/>
These macros must be defined in your program **before** the line `#include "FrequencyDetector.hpp"` to take effect.

| Name | Default value | Description |
|-|-:|-|
| `FREQUENCY_RANGE_LOW`<br/>`FREQUENCY_RANGE_HIGH` | disabled | Selects another [frequency range](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#frequency-ranges). |
| `PRINT_INPUT_SIGNAL_TO_PLOTTER` | disabled | Stores up to 512 samples of the input signal, which can then be printed together with the trigger levels by `printInputSignalValuesForArduinoPlotter()`. Requires up to 1 kByte RAM. |
| `ADC_PRESCALE_VALUE_IS_NOT_CONSTANT` | disabled | Must be enabled if you do not use the constant `PRESCALE_VALUE_DEFAULT` as parameter for `setFrequencyDetectorReadingValues()` or `setFrequencyDetectorReadingPrescaleValue()`. |
| `MEASURE_READ_SIGNAL_TIMING` | disabled | Only for development. Outputs the timing of `readSignal()` at pin 12 (pin 1 for ATtinies). Requires the external library `digitalWriteFast`. |

<br/>

# Using ATtinies
The [ATtinySerialOut library](https://github.com/ArminJo/ATtinySerialOut) is required for the [print functions](https://github.com/ArminJo/Arduino-FrequencyDetector/blob/master/src/FrequencyDetector.h#L325) on ATtinies.<br/>
If you print something, you must include it in your program:

```c++
#include "ATtinySerialOut.hpp"
#include "FrequencyDetector.hpp"
```

The library is tested with [ATTinyCore](https://github.com/SpenceKonde/ATTinyCore). This core also supports Digispark boards.

<br/>

# SimpleFrequencyDetector example
[This example](https://github.com/ArminJo/Arduino-FrequencyDetector/tree/master/examples/SimpleFrequencyDetector) reads an analog signal, e.g. from a MAX9814 module, at pin A1 and prints the detected frequency or the error.
If the frequency is in the range of 1400 to 1700 Hz, the built in LED lights up.<br/>
It does not run on ATtinies, because they do not have enough pins for the status LEDs.

| Pin | LED function |
|-:|-|
| 5 | No trigger |
| 6 | Signal strength too low |
| 7 | Frequency too low or too high |
| 8 | Plausibility check failed |
| 13 | Frequency matches |

SimpleFrequencyDetector on breadboard with MAX9814 module

![SimpleFrequencyDetector on breadboard with MAX9814 module](https://github.com/ArminJo/Arduino-FrequencyDetector/blob/master/extras/SimpleFrequencyDetector_MAX9814.jpg)

YouTube demonstration of SimpleFrequencyDetector with MAX9812 module

[![Demonstration of SimpleFrequencyDetector](https://img.youtube.com/vi/tsxfSx0iY5s/0.jpg)](https://www.youtube.com/watch?v=tsxfSx0iY5s)

## Plotter output
The example can print data for the Serial Plotter of **Arduino 1.8.19**. Enable only one of the following macros.

### PRINT_INPUT_SIGNAL_TO_PLOTTER
Shows the input signal and the trigger levels. This converts the example to a simple digital oscilloscope.

![Arduino Plotter output of SimpleFrequencyDetector example with PRINT_INPUT_SIGNAL_TO_PLOTTER enabled](https://github.com/ArminJo/Arduino-FrequencyDetector/blob/master/extras/SimpleFrequencyDetectorPlotterOutput.png)

### PRINT_RESULTS_TO_SERIAL_PLOTTER
Shows the computed results. This macro is also available for the WhistleSwitch example.

![Arduino Plotter output of whistle switch in action](https://github.com/ArminJo/Arduino-FrequencyDetector/blob/master/extras/WhistleSwitchPlotterOutput.png)

- `FrequencyRaw` is the whistled frequency with all its dropouts.
- `FrequencyFiltered` has no dropouts, but follows changes of `FrequencyRaw` with a slight delay.
- `FrequencyMatchFiltered` is used by the WhistleSwitch example to decide if a match happens. It is multiplied by 100, so the value for a valid match is **200**.
At 80 and 140 you see 2 short matches and at 300 you see a long one.

<br/>

# WhistleSwitch example
[This example](https://github.com/ArminJo/Arduino-FrequencyDetector/tree/master/examples/WhistleSwitch) analyzes a microphone signal and **toggles a relay**, if the main **frequency is within a specified range for a specified time**.
By using different pitches, it is possible to control multiple relays in a single room.<br/>
**It is mainly created to run on an ATtiny85 at 1 MHz, but it also works on an ATmega328P, e.g. an Uno or Nano.**

| Function | ATtiny85 | Uno / Nano |
|-|-:|-:|
| Signal input | PB4 | A1 |
| Button | PB3 (to 5 V) | 3 (to ground) |
| Relay | PB0 | 11 |
| Feedback LED | PB1 | 13 |
| Serial output, 115200 baud | PB2 | 1 |

## Operation
- Whistle for 1.2 seconds in the selected pitch range to toggle the relay.
- The feedback LED is on while the pitch matches. It flashes slowly if the pitch is too low and fast if it is too high.
- If the match holds for `MATCH_TOO_LONG_MILLIS` (1 second) after toggling, the relay returns to its previous state.
This is useful if a machine-generated signal, e.g. from a vacuum cleaner, matches the range.
- A short press of the button also toggles the relay.
- Pressing the button twice within `RESET_WAIT_TIMEOUT_MILLIS` (0.3 seconds) performs a reset, like switching power off and on.

After power up or reset, the feedback LED first flashes the number of the selected range.
10 flashes indicate an individual range, set by advanced programming.
Then the timeout is signaled by short pulses: none for no timeout, 1 for 2 hours, 2 for 4 hours and 3 for 8 hours.

If the button is pressed during power up, the feedback LED signals the average ADC level instead. Around 5 flashes are optimal.

## Predefined ranges
Range 7 to 9 are wider than range 1 to 6 and overlap with them. The dummy ranges 10 to 13 set the [timeout](https://github.com/ArminJo/Arduino-FrequencyDetector?tab=readme-ov-file#timeout).

| Range | Frequency | Width | Approximate notes |
|-:|-:|-:|-|
| 1 | 1700 - 2050 Hz | 350 Hz | A6 - C7 |
| 2 | 1500 - 1680 Hz | 180 Hz | F#6 - G#6 |
| 3 | 1300 - 1480 Hz | 180 Hz | E6 - F#6 |
| 4 | 1150 - 1280 Hz | 130 Hz | D6 - D#6 |
| 5 | 1000 - 1130 Hz | 130 Hz | C6 - C#6 |
| 6 | 900 - 990 Hz | 90 Hz | A5 - B5 |
| | | | |
| 7 | 1550 - 1900 Hz | 350 Hz | G6 - A#6 |
| 8 | 1250 - 1530 Hz | 280 Hz | D#6 - G6 |
| 9 | 1000 - 1230 Hz | 230 Hz | C6 - D#6 |
| | | | |
| 10 | No timeout | | |
| 11 | Timeout 2 hours | | |
| 12 | Timeout 4 hours | | |
| 13 | Timeout 8 hours | | |

## Selecting the range
All settings are stored in EEPROM. Press the button until the feedback LED signals the desired programming mode, then release it.

| Press duration | Feedback | Mode |
|-:|-|-|
| 1.5 seconds | 1 flash | Simple programming |
| 4 seconds | 2 flashes | Advanced programming |

If you do nothing for `PROGRAM_MODE_TIMEOUT_MILLIS` (5 seconds), the programming mode is ended.

### Simple programming mode
1. Press the button once for range 1, twice for range 2 etc. Each press is echoed by the feedback LED.
2. Wait for `PROGRAM_MODE_SIMPLE_END_DETECT_MILLIS` (1.5 seconds). The feedback LED then echoes the number of recognized presses.

The duration required to toggle the relay is set to `OVERALL_MATCH_MILLIS_REQUIRED_DEFAULT` (1.2 seconds).

### Advanced programming mode
1. Whistle the pitch you want to detect.
2. Press the button while whistling. The minimum and maximum pitch is measured as long as you press the button.
If no pitch was detected, you can press the button again.
3. Optionally press the button a second time within 5 seconds. The duration of this press is taken as the duration required to toggle the relay.
It must be longer than 0.4 seconds. Without this second press, 1.2 seconds are taken.

At the end, the feedback LED flashes once.

## Timeout
If the relay is on for the selected timeout, which is 8 hours by default, it goes off for 1.5 seconds to signal the timeout.<br/>
Press the button or whistle the pitch in the next `TIMEOUT_RELAY_SIGNAL_TO_OFF_MINUTES` (3) minutes to restart the timeout. This is acknowledged by 5 slow flashes of the feedback LED.
Otherwise, the relay is switched off.

<br/>

# Schematics
External components for FrequencyDetector / WhistleSwitch.

### Discrete microphone amplifier with LM308
```
         + 5V                             _____                   o--O PIN REF
         |                             o-|_____|--o               |
         _                             |   1M     |               _
        | |                            |          |              | |
        | | 2k2                        o---|\     |              | | 1M
        |_|                            |  2| \____|              |_|
         |    _____           _____    |   | /6   |   ____   | |  |
         o---|_____|----o----|_____|-------|/     o--|____|--| |--o--O PIN A1
         |     2k2      |      10k     |  3             10k  | |  |
        ---            |O MICROPHONE   _    LM308        10-100nF _
        --- 1 uF        |             | |                        | |
         |              |             | | 10k                    | | 1M
        _|_            _|_            |_|                        |_|
                                       |                          |
                                       |                          |
                                      ---                        _|_
                                      ---  100 nF
                                       |
                                      _|_
```

### External circuit for 1x amplification on a Digispark board
```
         + CPU 5V                                    - * Schottky-diode
         o------------------------------------ o-----|<|--o-- USB 5V
         |                                     |    -     |
         _                                     |          |
        | |                                    o /        |
   470k | |                                     /=| Push button
        |_|                                    /          |
    1n   |   ____       ____                   o----------o
 >- | |--o--|____|--o--|____|--O PB4 550 mV    |
  500Hz  |   3k3    |   10k to enable USB      _
  High   _          |       programming       | |
  Pass  | |        ---                        | | * 1k5 pullup
   100k | |        --- 22n 2kHz Low           |_|
        |_|         |          Pass            |
         |          |                  _____   |
         o----------o         PB3 O---|_____|--o
         |                           * 68/22   |
         |                                    __
         |                                    /\` * 3V6 Z-diode
         |                                    --
         |                                     |  * = assembled USB circuit on Digispark
         |                                     |
        _|_                                   _|_
```

### External circuit for 20x amplification on a Digispark board
```
         + CPU 5V                                    - * Schottky-diode
         o------------------------------------ o-----|<|--o-- USB 5V
         |                                     |    -     |
         _                                     |          |
        | |                                    o /        |
   680k | |                                     /=| Push button
        |_|                                    /          |
   100n  |   ____       ____                   o----------o
 >- | |--o--|____|--o--|____|--O PB4 44 mV     |
  500Hz  |   3k3    |   10k to enable USB      _
  High   _          |       programming       | |
  Pass  | |        ---                        | | * 1k5 pullup
    3k3 | |        --- 22n 2kHz Low           |_|
        |_|         |          Pass            |
         |          |                  _____   |
         o----------o--O PB3 22 mV----|_____|--o
         |                           * 68/22   |
         _                                    __
        | |                                   /\` * 3V6 Z-diode
    3k3 | |                                   --
        |_|                                    |  * = assembled USB circuit on Digispark
         |                                     |
        _|_                                   _|_

  PB2 O-- Serial out 115200 baud
  PB1 O-- Feedback LED
  PB0 O-- Relay
```

<br/>

# Revision History
### Version 2.1.0
- `readSignal()` now returns `SIGNAL_FREQUENCY_TOO_HIGH`. Before, wrong frequencies were returned for signals above the upper limit.
- Corrected the documented lower frequency limits. They are twice as high as documented before, the detection itself has not changed.
- `setFrequencyDetectorDropoutTimes()` now returns true if the values are set.
- Fixed trigger levels after a weak signal and initialization of the low pass filter for dropout counts of 0.
- Fixed compile error for `ADC_PRESCALE_VALUE_IS_NOT_CONSTANT` and improved accuracy for ADC prescaler 4 and 8.
- `PRINT_INPUT_SIGNAL_TO_PLOTTER` now stores 512 instead of 1024 samples and therefore fits into the RAM of an ATmega328P.
- Pin numbers like A1 are now accepted as ADC channel for ATmega2560 and ATTinyCore.
- SimpleFrequencyDetector example no longer supports ATtinies.
- WhistleSwitch example: Fixed advanced programming, signaling of average level and blocking of the button interrupt while toggling the relay.

### Version 2.0.2
- Bug fix for overflow at `FREQUENCY_RANGE_HIGH`.

### Version 2.0.1
- Updated SimpleFrequencyDetector example.
- Renamed `printSignalValuesForArduinoPlotter()` to `printInputSignalValuesForArduinoPlotter()`,
     `printLegendForArduinoPlotter()` to `printResultLegendForArduinoPlotter()`
     and `printDataForArduinoPlotter()` to `printResultDataForArduinoPlotter()`.

### Version 2.0.0
- Added plotter output of input signal.
- Renamed `doPlausi()` to `doEqualDistributionPlausi()`.
- Changed [error values](https://github.com/ArminJo/Arduino-FrequencyDetector/blob/master/src/FrequencyDetector.h#L179) and computation.
- Added documentation.
- Added [`MEASURE_READ_SIGNAL_TIMING`](https://github.com/ArminJo/Arduino-FrequencyDetector/blob/master/src/FrequencyDetector.hpp#L55) capability.
- Refactored [WhistleSwitch example](https://github.com/ArminJo/Arduino-FrequencyDetector/tree/master/examples/WhistleSwitch) and adapted to [`EasyButtonAtInt01`](https://github.com/ArminJo/EasyButtonAtInt01) library.
- Removed blocking wait for ATmega32U4 Serial in examples.

### Version 1.1.1
- Moved libraries for WhistleSwitch example.

### Version 1.1.0
- Corrected formula for compensating `millis()`.
- New field `PeriodOfOneReadSignalMillis`.
- Now accept dropout values in milliseconds.
- New functions `printResultLegendForArduinoPlotter()` and `printResultDataForArduinoPlotter()`.

<br/>

# CI
The library examples are tested with GitHub Actions for the following boards:

- arduino:avr:uno
- ATTinyCore:avr:attinyx5:chip=85,clock=1internal (only WhistleSwitch)
