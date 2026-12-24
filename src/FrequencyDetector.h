/*
 * FrequencyDetector.h
 *
 * Analyzes a microphone signal and outputs the detected frequency.
 *
 *  Copyright (C) 2014-2026  Armin Joachimsmeyer
 *
 *  This file is part of Arduino-FrequencyDetector https://github.com/ArminJo/Arduino-FrequencyDetector.
 *
 *  Arduino-FrequencyDetector is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *  See the GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program. If not, see <https://www.gnu.org/licenses/gpl-3.0.html>.
 *
 */

#ifndef _FREQUENCY_DETECTOR_H
#define _FREQUENCY_DETECTOR_H

#define VERSION_FREQUENCY_DETECTOR "2.1.0"
#define VERSION_FREQUENCY_DETECTOR_MAJOR 2
#define VERSION_FREQUENCY_DETECTOR_MINOR 1
#define VERSION_FREQUENCY_DETECTOR_PATCH 0

// The change log is at the bottom of the file

//#define ADC_PRESCALE_VALUE_IS_NOT_CONSTANT // Enable ADC_PRESCALE_VALUE_IS_NOT_CONSTANT if you do not use the constant PRESCALE_VALUE_DEFAULT for parameter ADCPrescalerValue in the call of setFrequencyDetectorReadingValues() or setFrequencyDetectorReadingPrescaleValue()
#if defined(__AVR_ATtiny25__) || defined(__AVR_ATtiny45__) || defined(__AVR_ATtiny85__)
#include "ATtinySerialOut.h" // For redefining Print. Available as Arduino library
#define NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION 512 // This does NOT occupy RAM, only (NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION / MIN_SAMPLES_PER_PERIOD) bytes are required.
#else
#define NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION 1024
#endif

//#define PRINT_INPUT_SIGNAL_TO_PLOTTER     // If enabled, store SIGNAL_PLOTTER_BUFFER_SIZE input samples for printing to Arduino Plotter

#if ((RAMEND - RAMSTART) < 1023)
#define SIGNAL_PLOTTER_BUFFER_SIZE 100 // ATtiny85 -> Store only start of signal in plotter buffer
#elif (NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION < 1024)
#define SIGNAL_PLOTTER_BUFFER_SIZE NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION // Can store complete signal in plotter buffer
#else
#define SIGNAL_PLOTTER_BUFFER_SIZE 512 // ATmega328 -> Store only first half of signal, since 1024 samples would require the complete 2 kByte RAM
#endif

//#define FREQUENCY_RANGE_LOW // use it for frequencies below approximately 500 Hz
//#define FREQUENCY_RANGE_HIGH // use it for frequencies above approximately 2000 Hz
#if ! defined(FREQUENCY_RANGE_LOW) && ! defined(FREQUENCY_RANGE_HIGH)
#define FREQUENCY_RANGE_DEFAULT // good for frequencies from 150 to 2200 Hz
#endif

/*
 * Global settings which are required at compile time
 */
/*
 * Number of samples used for detecting the frequency of the signal.
 * 1024 16 MHz clock with prescaler 128: 106.496 milliseconds /  9.39 Hz. With 13 cycles/sample (=> 104 usec/sample |  9615 Hz sample rate)
 * 1024 16 MHz clock with prescaler  64:  53.248 milliseconds / 18.78 Hz. With 13 cycles/sample (=>  52 usec/sample | 19230 Hz sample rate)
 * 1024 16 MHz clock with prescaler  16:  13.312 milliseconds / 75.12 Hz. With 13 cycles/sample (=>  13 usec/sample | 76923 Hz sample rate)
 * 512   1 MHz clock with prescaler   4:  26.624 milliseconds / 37.56 Hz. With 13 cycles/sample (=>  52 usec/sample | 19230 Hz sample rate)
 * Ranges are for MIN_SAMPLES_PER_PERIOD = 8 and MINIMUM_NUMBER_OF_TRIGGER_PER_BUFFER = 8.
 * So we get an 1 to 8 ratio for 512 and 1 to 16 ratio for 1024 samples per buffer.
 * FREQUENCY_RANGE_HIGH -> 13 usec/sample -> 600 to 9612 Hz with 1024 samples and 1200 to 9612 Hz with 512 samples.
 * FREQUENCY_RANGE_DEFAULT -> 52 usec/sample -> 150 to 2403 Hz with 1024 samples and 300 to 2403 Hz with 512 samples.
 * FREQUENCY_RANGE_LOW -> 104 usec/sample -> 75 to 1202 Hz with 1024 samples and 150 to 1202 Hz with 512 samples.
 */

/*
 * Default values for plausibility, you may change them if required
 */
#define MIN_SAMPLES_PER_PERIOD 8   // 8 => Max frequency is 2403 Hz at 52 usec/sample, 9612 Hz at 13 usec/sample
/*
 * For n signal periods we have n or n + 1 rising slope with hysteresis trigger
 * 8 trigger per buffer = 512/8=64 samples per period => 300 Hz for 52 usec/sample, 1200 Hz for 13 usec/sample at 512 samples.
 * 4 trigger per buffer = 512/4=128 samples per period => 150 Hz for 52 usec/sample, 600 Hz for 13 usec/sample at 512 samples.
 */
#define MINIMUM_NUMBER_OF_TRIGGER_PER_BUFFER 8 // 8 => Min frequency is 300 Hz at 52 usec/sample, 1200 Hz at 13 usec/sample for 512 buffer size
#define SIZE_OF_PERIOD_LENGTH_ARRAY_FOR_PLAUSI (NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION / MIN_SAMPLES_PER_PERIOD) // 1024 / 8 = 128

/*
 * Defaults for reading
 */
#define ADC_CHANNEL_DEFAULT 1 // Channel ADC1 (PB2 on ATtiny85)
#define RAW_VOLTAGE_MIN_DELTA_DEFAULT 0x40 // 1/16 of max amplitude for minimum signal strength

/*
 * Defaults for match
 */
#define FREQUENCY_MIN_DEFAULT 1000
#define FREQUENCY_MAX_DEFAULT 2000

/*
 * Milliseconds (converted to number of readings) of allowed error (FrequencyRaw <= SIGNAL_MAX_ERROR_CODE) conditions, before match = FREQUENCY_MATCH_INVALID
 */
#define MAX_DROPOUT_MILLIS_BEFORE_NO_FILTERED_MATCH_DEFAULT 200

/*
 * Milliseconds (converted to number of readings) of required valid readings (FrequencyRaw > SIGNAL_MAX_ERROR_CODE) before any (lower, match, higher) match - to avoid short flashes at random signal input
 */
#define MIN_NO_DROPOUT_MILLIS_BEFORE_ANY_MATCH_DEFAULT 150

// sample time values for Prescaler for 16 MHz 4(13*0,25=3,25 us), 8(6,5 us), 16(13 us), 32(26 us), 64(52 us), 128(104 us)
#define ADC_PRESCALE2    1
#define ADC_PRESCALE4    2
#define ADC_PRESCALE8    3
#define ADC_PRESCALE16   4
#define ADC_PRESCALE32   5
#define ADC_PRESCALE64   6
#define ADC_PRESCALE128  7

/*
 * Default timing for reading is 19,23 kHz sample rate, giving a range from 150 to 2403 Hz at 1024 samples.
 * Formula is F_CPU / (PrescaleFactor * 13)
 * For frequency below 500 Hz it might be good to use FREQUENCY_RANGE_LOW which increases the ADC clock prescale value by factor 2.
 * For frequencies above 1 kHz it might be good to use FREQUENCY_RANGE_HIGH which decreases the ADC clock prescale value by factor 4.
 */
#if defined(FREQUENCY_RANGE_DEFAULT)
// 52 usec/sample -> 150 to 2403 Hz with 1024 samples and 300 to 2403 Hz with 512 samples.
#  if F_CPU == 16000000L
#define PRESCALE_VALUE_DEFAULT ADC_PRESCALE64 // 52 microseconds per ADC sample at 16 MHz Clock => 19.23 kHz sample rate
#  elif F_CPU == 8000000L
#define PRESCALE_VALUE_DEFAULT ADC_PRESCALE32 // 52 microseconds per ADC sample at 8 MHz Clock => 19.23 kHz sample rate
#  elif F_CPU == 1000000L
#define PRESCALE_VALUE_DEFAULT ADC_PRESCALE4 // 52 microseconds per ADC sample at 1 MHz Clock => 19.23 kHz sample rate
#  endif
#define MICROS_PER_SAMPLE 52

#elif defined(FREQUENCY_RANGE_LOW)
// 104 usec/sample -> 75 to 1202 Hz with 1024 samples and 150 to 1202 Hz with 512 samples.
#  if F_CPU == 16000000L
#define PRESCALE_VALUE_DEFAULT ADC_PRESCALE128 // 104 microseconds per ADC sample at 16 MHz Clock => 9.615 kHz sample rate
#  elif F_CPU == 8000000L
#define PRESCALE_VALUE_DEFAULT ADC_PRESCALE64 // 104 microseconds per ADC sample at 8 MHz Clock => 9.615 kHz sample rate
#  elif F_CPU == 1000000L
#define PRESCALE_VALUE_DEFAULT ADC_PRESCALE8 // 104 microseconds per ADC sample at 1 MHz Clock => 9.615 kHz sample rate
#  endif
#define MICROS_PER_SAMPLE 104

#elif defined(FREQUENCY_RANGE_HIGH)
// 13 usec/sample -> 600 to 9612 Hz with 1024 samples and 1200 to 9612 Hz with 512 samples.
#  if F_CPU == 16000000L
#define PRESCALE_VALUE_DEFAULT ADC_PRESCALE16 // 13 microseconds per ADC sample at 16 MHz Clock => 76.923 kHz sample rate
#define MICROS_PER_SAMPLE 13
#  elif F_CPU == 8000000L
#define PRESCALE_VALUE_DEFAULT ADC_PRESCALE8 // 13 microseconds per ADC sample at 8 MHz Clock => 76.923 kHz sample rate
#define MICROS_PER_SAMPLE 13
#  elif F_CPU == 1000000L
# error "At 1 MHz a sampling time of 26 microseconds can not be achieved, because the signal processing requires more than 26 clock cycles."
#define PRESCALE_VALUE_DEFAULT 42 // To avoid additional error below for !defined(PRESCALE_VALUE_DEFAULT)
#  endif
#endif // defined(FREQUENCY_RANGE_DEFAULT)

#if !defined(PRESCALE_VALUE_DEFAULT)
# error "F_CPU is not one of 16000000, 8000000 or 1000000"
#endif

#if defined(ADC_PRESCALE_VALUE_IS_NOT_CONSTANT)
#define MICROS_PER_BUFFER_READING ((uint32_t)FrequencyDetectorControl.PeriodOfOneSampleMicros * NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION)
#else
#define MICROS_PER_BUFFER_READING ((uint32_t)MICROS_PER_SAMPLE * NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION) // 52 ms (52 * 1024) for Uno and default frequency range
#endif

#define CLOCKS_FOR_READ_SIGNAL_NO_LOOP 625 // Extra clock cycles outside of the loop for one signal reading.
#define MICROS_FOR_READ_SIGNAL (MICROS_PER_BUFFER_READING + (CLOCKS_FOR_READ_SIGNAL_NO_LOOP / (F_CPU / 1000000))) // + 39 us for 16 MHz F_CPU

// number of allowed error (FrequencyRaw <= SIGNAL_MAX_ERROR_CODE) conditions, before match = FREQUENCY_MATCH_INVALID
#define MAX_DROPOUT_COUNT_BEFORE_NO_FILTERED_MATCH_DEFAULT ((MAX_DROPOUT_MILLIS_BEFORE_NO_FILTERED_MATCH_DEFAULT * 1000L) / MICROS_FOR_READ_SIGNAL) // 3 (200 / 52)
// number of required valid readings (FrequencyRaw > SIGNAL_MAX_ERROR_CODE) before any (lower, match, higher) match - to avoid short flashes at random signal input
#define MIN_NO_DROPOUT_COUNT_BEFORE_ANY_MATCH_DEFAULT ((MIN_NO_DROPOUT_MILLIS_BEFORE_ANY_MATCH_DEFAULT * 1000L) / MICROS_FOR_READ_SIGNAL)

/*
 * FrequencyRaw error values
 */
#define SIGNAL_NO_TRIGGER 0
#define SIGNAL_STRENGTH_LOW 1
// TOO_LOW - You get this error code if less than MINIMUM_NUMBER_OF_TRIGGER_PER_BUFFER (8) trigger occurs in the buffer
#define SIGNAL_FREQUENCY_TOO_LOW 2
// TOO_HIGH - You get this error code if SIZE_OF_PERIOD_LENGTH_ARRAY_FOR_PLAUSI or more periods occur in the buffer, i.e. less than MIN_SAMPLES_PER_PERIOD samples per period
#define SIGNAL_FREQUENCY_TOO_HIGH 3
// You get this error code if more than 1/8 of the samples are greater than 1.5 or less than 0.75 of the average period
#define SIGNAL_DISTRIBUTION_PLAUSI_FAILED 4
#define SIGNAL_MAX_ERROR_CODE 4 // the highest error value

const char ErrorString_0[] PROGMEM = "No trigger";
const char ErrorString_1[] PROGMEM = "Signal low";
const char ErrorString_2[] PROGMEM = "F too low";
const char ErrorString_3[] PROGMEM = "F too high / noise";
const char ErrorString_4[] PROGMEM = "Periods too different";
extern const char *ErrorStrings[SIGNAL_MAX_ERROR_CODE + 1];

// Result values for Match*. Use compiler switch -fshort-enums otherwise it inflates the generated code
enum MatchStateEnum {
    FREQUENCY_MATCH_INVALID /*Errors have happened*/, FREQUENCY_MATCH_TOO_LOW, FREQUENCY_MATCH, FREQUENCY_MATCH_TOO_HIGH
};

/*
 * Values for MatchLowPassFiltered
 * Valid values are filtered values from 50 to 150
 */
#define FILTER_VALUE_MAX        200
#define FILTER_VALUE_MIN        0
#define FILTER_VALUE_MIDDLE     ((FILTER_VALUE_MAX + FILTER_VALUE_MIN)/2)
#define FILTER_VALUE_THRESHOLD  (FILTER_VALUE_MIDDLE/2)
#define FILTER_VALUE_MATCH      FILTER_VALUE_MIDDLE
#define FILTER_VALUE_MATCH_HIGHER_THRESHOLD     (FILTER_VALUE_MAX - FILTER_VALUE_THRESHOLD)
#define FILTER_VALUE_MATCH_LOWER_THRESHOLD      (FILTER_VALUE_MIN + FILTER_VALUE_THRESHOLD)

struct FrequencyDetectorControlStruct {

    /**********************************************
     * All values are used or set by readSignal()
     *********************************************/
    // INPUT
    /*
     * 3 Values set by setFrequencyDetectorReadingPrescaleValue()
     */
    uint8_t ADCPrescalerValue;
#if defined(ADC_PRESCALE_VALUE_IS_NOT_CONSTANT)
    uint32_t FrequencyEquivalentOfOneSample;    // 1000000L / MICROS_PER_SAMPLE. 76923 for 13 us sample time
    uint16_t PeriodOfOneSampleMicros;           // MICROS_PER_SAMPLE
    uint16_t PeriodOfOneReadSignalMillis;       // to compute counts used for match timing
#endif
    /*
     * Value set by setFrequencyDetectorReadingValues()
     * Minimum signal strength value to produce valid output and do new trigger level computation. Otherwise return SIGNAL_STRENGTH_LOW
     * Threshold for minimum SignalDelta of raw ADC value for valid signal strength. 0x40=312 mV at 5 V and 68.75 mV at 1.1 V, 0x20=156/34,37 mV
     */
    uint16_t RawVoltageMinDelta;

    // INTERNALLY
    /*
     * internally computed values for automatic trigger level adjustment
     */
    uint16_t TriggerLevel; // = MinValue + ((MaxValue - MinValue)/2)
    uint16_t TriggerLevelLower; // = TriggerLevel - (tDelta / 8) - for Hysteresis

    // OUTPUT
    /*
     * Values of sampled signal input
     */
    uint16_t SignalDelta; // MaxValue - MinValue
    uint16_t AverageLevel;  // = SumOfSampleValues / NumberOfSamples

    /*
     * Values computed by readSignal() to be used by doEqualDistributionPlausi()
     */
    uint16_t FrequencyRaw;   // Frequency in Hz set by readSignal() or "error code"  SIGNAL_... set by doEqualDistributionPlausi()
    uint8_t PeriodCount; // Count of periods in current reading - !!! is clipped at SIZE_OF_PERIOD_LENGTH_ARRAY_FOR_PLAUSI (64 for 512 and 128 for 1024 samples) !!!
    uint8_t PeriodLength[SIZE_OF_PERIOD_LENGTH_ARRAY_FOR_PLAUSI]; // Array of period length of the signal for plausi, size is NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION(512) / 8 (= 64)
    uint16_t TriggerFirstPosition; // position of first detection of a trigger in all samples
    uint16_t TriggerLastPosition;  // position of last detection of a trigger in all samples

    /**************************************************
     * 9 Parameters for computeDirectAndFilteredMatch()
     *************************************************/
    // INPUT
    uint16_t FrequencyMatchLow;   // Thresholds for matching
    uint16_t FrequencyMatchHigh;

    uint8_t MaxMatchDropoutCount; // number of allowed error (FrequencyRaw <= SIGNAL_MAX_ERROR_CODE) conditions, before match = FREQUENCY_MATCH_INVALID
    uint8_t MinMatchNODropoutCount; // number of required valid readings (FrequencyRaw > SIGNAL_MAX_ERROR_CODE) before any (lower, match, higher) match - to avoid short flashes at random signal input
    // INTERNALLY
    // Clipped at MaxMatchDropoutCount + MinMatchNODropoutCount, so at least MinMatchNODropoutCount matches must happen to set FrequencyMatchFiltered not to FREQUENCY_MATCH_INVALID
    uint8_t MatchDropoutCount;      // Current dropout count. In idle state it is always at maximum value! If value falls below MaxMatchDropoutCount, filtered match is valid.

    // OUTPUT
    uint16_t FrequencyFiltered;   // Low pass filter value for frequency, e.g. to compute stable difference to target frequency.

    uint8_t FrequencyMatchDirect; // Result of match: 0 to 3, FREQUENCY_MATCH_INVALID, FREQUENCY_MATCH_TOO_LOW, FREQUENCY_MATCH, FREQUENCY_MATCH_TOO_HIGH
    uint8_t FrequencyMatchFiltered; // same range as FrequencyMatchDirect. Match state processed by low pass filter
    // INTERNALLY
    uint8_t MatchLowPassFiltered; // internal value 0 to FILTER_VALUE_MAX/200. Low pass filter value for computing FrequencyMatchFiltered
};

/*
 * Reference shift values are complicated for ATtinyX5 since we have the extra register bit REFS2
 * in ATTinyCore, this bit is handled programmatical and therefore the defines are different.
 * To keep my library small, I use the changed defines.
 * After including this file you can not call the ATTinyCore readAnalog functions reliable, if you specify references other than default!
 */
#if defined(__AVR_ATtiny25__) || defined(__AVR_ATtiny45__) || defined(__AVR_ATtiny85__)
// defines are for ADCUtils.cpp, they can be used WITHOUT bit reordering
#undef DEFAULT
#undef EXTERNAL
#undef INTERNAL1V1
#undef INTERNAL
#undef INTERNAL2V56
#undef INTERNAL2V56_EXTCAP

#define DEFAULT 0
#define EXTERNAL 4
#define INTERNAL1V1 8
#define INTERNAL INTERNAL1V1
#define INTERNAL2V56 9
#define INTERNAL2V56_EXTCAP 13
#endif

#if defined(INTERNAL1V1) && !defined(INTERNAL)
#define INTERNAL INTERNAL1V1 // for ATmega2560
#endif

extern FrequencyDetectorControlStruct FrequencyDetectorControl;

void setFrequencyDetectorControlDefaults();
void setFrequencyDropoutDefaults();
void setFrequencyDetectorReadingDefaults();
void setFrequencyDetectorReadingValues(uint8_t aADCChannel, uint8_t aADCReference, uint8_t aADCPrescalerValue,
        uint16_t aRawVoltageMinDelta);
void setFrequencyDetectorReadingPrescaleValue(uint8_t aADCPrescalerValue);
void setFrequencyDetectorMatchValues(uint16_t aFrequencyMin, uint16_t aFrequencyMax);
void setFrequencyDetectorDropoutCounts(uint8_t aMinMatchNODropoutCount, uint8_t aMaxMatchDropoutCount);
bool setFrequencyDetectorDropoutTimes(uint16_t aMinMatchNODropoutMillis, uint16_t aMaxMatchDropoutMillis);

uint16_t readSignal();
uint16_t doEqualDistributionPlausi();
void computeDirectAndFilteredMatch(uint16_t aFrequency);

void printTriggerValues(Print *aSerial);
void printFrequencyMatchValues(Print *aSerial);
void printPeriodLengthArray(Print *aSerial);
void printFrequency(Print *aSerial);
void printLegendForArduinoPlotter(Print *aSerial) __attribute__ ((deprecated ("Renamed to printResultLegendForArduinoPlotter().")));
void printDataForArduinoPlotter(Print *aSerial) __attribute__ ((deprecated ("Renamed to printResultDataForArduinoPlotter().")));
void printResultLegendForArduinoPlotter(Print *aSerial);
void printResultDataForArduinoPlotter(Print *aSerial);
#if defined(PRINT_INPUT_SIGNAL_TO_PLOTTER)
void printSignalValuesForArduinoPlotter(Print *aSerial) __attribute__ ((deprecated ("Renamed to printInputSignalValuesForArduinoPlotter().")));
void printInputSignalValuesForArduinoPlotter(Print *aSerial);
#endif

/*
 * Version 2.1.0 - 12/2026
 * - readSignal() now returns SIGNAL_FREQUENCY_TOO_HIGH. Before, wrong frequencies were returned for signals above the upper limit.
 * - Corrected the documented lower frequency limits. They are twice as high as documented before, the detection itself has not changed.
 * - setFrequencyDetectorDropoutTimes() now returns true if the values are set.
 * - Fixed trigger levels after a weak signal and initialization of the low pass filter for dropout counts of 0.
 * - Fixed compile error for ADC_PRESCALE_VALUE_IS_NOT_CONSTANT and improved accuracy for ADC prescaler 4 and 8.
 * - PRINT_INPUT_SIGNAL_TO_PLOTTER now stores 512 instead of 1024 samples and therefore fits into the RAM of an ATmega328P.
 * - Pin numbers like A1 are now accepted as ADC channel for ATmega2560 and ATTinyCore.
 * - SimpleFrequencyDetector example no longer supports ATtinies.
 * - WhistleSwitch example: Fixed advanced programming, signaling of average level and blocking of the button interrupt while toggling the relay.
 *
 * Version 2.0.2 - 4/2025
 * - Bug fix for overflow at FREQUENCY_RANGE_HIGH.
 *
 * Version 2.0.1 - 5/2023
 * - Renamed printSignalValuesForArduinoPlotter() to  printInputSignalValuesForArduinoPlotter(),
 *     printLegendForArduinoPlotter() to printResultLegendForArduinoPlotter()
 *     and printDataForArduinoPlotter() to printResultDataForArduinoPlotter().
 *
 * Version 2.0.0 - 9/2020
 * - Renamed `doPlausi()` to `doEqualDistributionPlausi()`.
 * - Changed error values and computation.
 * - Added documentation.
 * - Added MEASURE_READ_SIGNAL_TIMING capability.
 * - Added plotter output of input signal.
 * - Removed blocking wait for ATmega32U4 Serial in examples.
 *
 *
 * Version 1.1.0 - 1/2020
 * - Corrected formula for compensating millis().
 * - New field PeriodOfOneReadSignalMillis.
 * - Now accept dropout values in milliseconds.
 * - New functions printResultLegendForArduinoPlotter() and printResultDataForArduinoPlotter().
 */

#endif // _FREQUENCY_DETECTOR_H
