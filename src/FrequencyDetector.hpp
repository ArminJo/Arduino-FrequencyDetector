/**
 * FrequencyDetector.hpp
 *
 * Analyzes a microphone signal and outputs the detected frequency. It simply counts zero crossings and does not use FFT.
 * The ADC sample data is NOT stored in RAM, only the period lengths are stored in the PeriodLength[] array,
 * which is a byte array and has the size of NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION / 8.
 *
 * The timer 0 interrupt, which counts the milliseconds, is disabled during reading and enabled afterwards!
 * The value of millis() is adjusted after reading.
 * The alternative to disabling the interrupt is getting partially invalid results!
 *
 * By enabling PRINT_INPUT_SIGNAL_TO_PLOTTER it can be used as simple oscilloscope.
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
 *  FEATURES;
 *  readSignal() is the ADC read routine, which reads 1024/512 samples and computes frequency of signal.
 *
 *  doEqualDistributionPlausi() checks if the signal is not noisy and valid. It uses the following plausibility rule:
 *      Only 1/8 of the periods are allowed to be greater than 1.5 or less than 0.75 of the average period
 *
 *  computeDirectAndFilteredMatch() wait for n matches within a given frequency range (FrequencyMatchLow - FrequencyMatchHigh)
 *  and also low pass filters the result for smooth transitions between the 3 match states (lower, match, greater)
 *
 */

#ifndef _FREQUENCY_DETECTOR_HPP
#define _FREQUENCY_DETECTOR_HPP

#include <Arduino.h>

#include "FrequencyDetector.h"

//#define TRACE
//#define DEBUG
//#define INFO
#include "DebugLevel.h" // to propagate debug levels

// For external measurement of code timing. Only for development and requires the external library digitalWriteFast.
//#define MEASURE_READ_SIGNAL_TIMING
#if defined(MEASURE_READ_SIGNAL_TIMING)
#include "digitalWriteFast.h"
// Pin is initialized at setFrequencyDetectorReadingValues().
#  if !defined(READ_SIGNAL_TIMING_OUTPUT_PIN)
#    if (defined(__AVR_ATtiny25__) || defined(__AVR_ATtiny45__) || defined(__AVR_ATtiny85__))
#define READ_SIGNAL_TIMING_OUTPUT_PIN 1  // use pin 1 / LED_BUILTIN for Digispark
#    else
#define READ_SIGNAL_TIMING_OUTPUT_PIN 12  // use pin 12
#    endif
#  endif
#endif

#if !defined(STR)
#define STR_HELPER(x) #x
#define STR(x) STR_HELPER(x)
#endif

#include "MillisUtils.h" // for timer0_millis

//
#define maximumAllowableCountOf(aPeriodCountTotal) ((aPeriodCountTotal) / 8)

FrequencyDetectorControlStruct FrequencyDetectorControl;

const char *ErrorStrings[] = { ErrorString_0, ErrorString_1, ErrorString_2, ErrorString_3, ErrorString_4 };

/****************************************************************
 * Code starts here
 ***************************************************************/
/*
 * aADCChannel can be 0 to 7 or PIN_A0 to PIN_A7, or A0 to A3 for ATTinyCore
 * aADCReference can be DEFAULT (VCC) or INTERNAL (1.1 volt) !! use the definitions
 * aADCPrescalerValue can be one of ADC_PRESCALE4, ADC_PRESCALE8, ADC_PRESCALE16, ADC_PRESCALE32, ADC_PRESCALE64 or ADC_PRESCALE128
 * aRawVoltageMinDelta is the minimum (peak to peak) signal strength, below we get SIGNAL_STRENGTH_LOW
 */
void setFrequencyDetectorReadingValues(uint8_t aADCChannel, const uint8_t aADCReference, uint8_t aADCPrescalerValue,
        uint16_t aRawVoltageMinDelta) {

    // Setup ADC, setMUX + Reference
#if defined(PIN_A0)
    if (aADCChannel >= PIN_A0) {
        aADCChannel -= PIN_A0; // allow for channel or pin numbers
    }
#else
    aADCChannel &= 0x0F; // ATTinyCore has no PIN_A0 and defines A1 as (0x80 | 1). Keep only the MUX bits.
#endif

#if defined(__AVR_ATtiny25__) || defined(__AVR_ATtiny45__) || defined(__AVR_ATtiny85__)
    ADMUX = (aADCReference << REFS2) | aADCChannel;
#else
    ADMUX = (aADCReference << REFS0) | aADCChannel;
#endif

    setFrequencyDetectorReadingPrescaleValue(aADCPrescalerValue);
    FrequencyDetectorControl.RawVoltageMinDelta = aRawVoltageMinDelta;
#if defined(MEASURE_READ_SIGNAL_TIMING)
    pinModeFast(READ_SIGNAL_TIMING_OUTPUT_PIN, OUTPUT);
#endif
}

void setFrequencyDetectorReadingPrescaleValue(uint8_t aADCPrescalerValue) {
    FrequencyDetectorControl.ADCPrescalerValue = aADCPrescalerValue;
#if defined(ADC_PRESCALE_VALUE_IS_NOT_CONSTANT)
    //Formula is F_CPU / (PrescaleFactor * 13)
    FrequencyDetectorControl.PeriodOfOneSampleMicros = ((1 << aADCPrescalerValue) * 13) / (F_CPU / 1000000L);
    FrequencyDetectorControl.PeriodOfOneReadSignalMillis = ((FrequencyDetectorControl.PeriodOfOneSampleMicros
                    * (uint32_t) NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION) + (CLOCKS_FOR_READ_SIGNAL_NO_LOOP / (F_CPU / 1000000)))
    / 1000;
    FrequencyDetectorControl.FrequencyEquivalentOfOneSample = F_CPU / (13UL << aADCPrescalerValue);

#  if defined(INFO)
    Serial.print(F("SamplePeriod="));
    Serial.print(FrequencyDetectorControl.PeriodOfOneSampleMicros);
    Serial.print(F("us, samples per detection=" STR(NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION) ", SampleDuration="));
    Serial.print(FrequencyDetectorControl.PeriodOfOneSampleMicros * (uint32_t) NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION);
    Serial.println(F("us"));
#  endif
#else
#  if defined(INFO)
    Serial.print(
            F(
                    "SamplePeriod=" STR(MICROS_PER_SAMPLE) "us, samples per detection=" STR(NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION) ", SampleDuration="));
    Serial.print(MICROS_PER_BUFFER_READING);
    Serial.println(F("us"));
#  endif
#endif
}

void setFrequencyDetectorMatchValues(uint16_t aFrequencyMin, uint16_t aFrequencyMax) {
    FrequencyDetectorControl.FrequencyMatchLow = aFrequencyMin;
    FrequencyDetectorControl.FrequencyMatchHigh = aFrequencyMax;
}

void setFrequencyDetectorDropoutCounts(uint8_t aMinMatchNODropoutCount, uint8_t aMaxMatchDropoutCount) {
    FrequencyDetectorControl.MinMatchNODropoutCount = aMinMatchNODropoutCount;
    FrequencyDetectorControl.MaxMatchDropoutCount = aMaxMatchDropoutCount;
    // set initial to maximum dropouts
    FrequencyDetectorControl.MatchDropoutCount = aMinMatchNODropoutCount + aMaxMatchDropoutCount;
}

/*
 * Computes MinMatchNODropoutCount and MaxMatchDropoutCount.
 * If program size matters, use setFrequencyDetectorDropoutCounts() instead or set them directly.
 * @return true if values set, false if PeriodOfOneReadSignalMillis == 0
 */
bool setFrequencyDetectorDropoutTimes(uint16_t aMinMatchNODropoutMillis, uint16_t aMaxMatchDropoutMillis) {
    bool tRetval = true;
#if defined(ADC_PRESCALE_VALUE_IS_NOT_CONSTANT)
    if (FrequencyDetectorControl.PeriodOfOneReadSignalMillis != 0) {
        FrequencyDetectorControl.MinMatchNODropoutCount = aMinMatchNODropoutMillis
                / FrequencyDetectorControl.PeriodOfOneReadSignalMillis;
        FrequencyDetectorControl.MaxMatchDropoutCount = aMaxMatchDropoutMillis / FrequencyDetectorControl.PeriodOfOneReadSignalMillis;
        // set initial to maximum dropouts
        FrequencyDetectorControl.MatchDropoutCount = FrequencyDetectorControl.MinMatchNODropoutCount
                + FrequencyDetectorControl.MaxMatchDropoutCount;

    } else {
        tRetval = false;
#  if defined(INFO)
        Serial.println(F("Error. Values not set! Must call setFrequencyDetectorReadingPrescaleValue() before!"));
#  endif
    }

#else
    FrequencyDetectorControl.MinMatchNODropoutCount = aMinMatchNODropoutMillis
            / (((MICROS_PER_BUFFER_READING) + (CLOCKS_FOR_READ_SIGNAL_NO_LOOP / (F_CPU / 1000000))) / 1000);
    FrequencyDetectorControl.MaxMatchDropoutCount = aMaxMatchDropoutMillis
            / (((MICROS_PER_BUFFER_READING) + (CLOCKS_FOR_READ_SIGNAL_NO_LOOP / (F_CPU / 1000000))) / 1000);
    // set initial to maximum dropouts
    FrequencyDetectorControl.MatchDropoutCount = FrequencyDetectorControl.MinMatchNODropoutCount
            + FrequencyDetectorControl.MaxMatchDropoutCount;
#endif
#if defined(INFO)
    Serial.print(F("MinMatchNODropoutCount="));
    Serial.print(FrequencyDetectorControl.MinMatchNODropoutCount);
    Serial.print(F(" MaxMatchDropoutCount="));
    Serial.println(FrequencyDetectorControl.MaxMatchDropoutCount);
#endif
    return tRetval;
}

/*
 * Initialize default values for dropout counts for frequency detector.
 */
void setFrequencyDropoutDefaults() {
    setFrequencyDetectorDropoutCounts(MIN_NO_DROPOUT_COUNT_BEFORE_ANY_MATCH_DEFAULT,
    MAX_DROPOUT_COUNT_BEFORE_NO_FILTERED_MATCH_DEFAULT);
}

/*
 * Initialize default values for high and low frequency and dropout counts for frequency detector.
 */
void setFrequencyDetectorControlDefaults() {
    setFrequencyDetectorMatchValues(FREQUENCY_MIN_DEFAULT, FREQUENCY_MAX_DEFAULT);
    setFrequencyDropoutDefaults();
}

/*
 * Set channel, reference, sample rate and threshold for low signal detection.
 * Set reference to 5 volt for DC coupled signal.
 */
void setFrequencyDetectorReadingDefaults() {
    // for DC coupled signal
    setFrequencyDetectorReadingValues(ADC_CHANNEL_DEFAULT, DEFAULT, PRESCALE_VALUE_DEFAULT, RAW_VOLTAGE_MIN_DELTA_DEFAULT);
    // If you set reference to 1.1 volt for AC coupled signal you have the equivalence to an additional signal amplification of around 4
    //setFrequencyDetectorReadingValues(ADC_CHANNEL_DEFAULT, INTERNAL1V1, PRESCALE_VALUE_DEFAULT, RAW_VOLTAGE_MIN_DELTA_DEFAULT);
}

#if defined(PRINT_INPUT_SIGNAL_TO_PLOTTER)
uint16_t sReadValueBuffer[SIGNAL_PLOTTER_BUFFER_SIZE];
#endif
/*
 * ADC read routine reads NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION (1024/512) samples and computes:
 * - FrequencyDetectorControl.FrequencyRaw - Frequency of signal or error value:
 * - SIGNAL_NO_TRIGGER
 * - SIGNAL_STRENGTH_LOW if signal is too weak
 * - SIGNAL_FREQUENCY_TOO_LOW
 * - SIGNAL_FREQUENCY_TOO_HIGH
 *
 * The ADC values are NOT stored, only the rising slope trigger with hysteresis are detected and the
 * FrequencyDetectorControl.PeriodLength array is filled.
 *
 * It sets the next trigger levels for hysteresis of 1/8 peak to peak value:
 * - FrequencyDetectorControl.TriggerLevelLower - for next reading
 * - FrequencyDetectorControl.TriggerLevelUpper - for next reading
 *
 * It also sets values for plausibility check:
 * - FrequencyDetectorControl.PeriodLength[]
 * - FrequencyDetectorControl.PeriodCount
 * - FrequencyDetectorControl.TriggerFirstPosition
 * - FrequencyDetectorControl.TriggerLastPosition
 * Triggering value for next reading, trigger hysteresis is 1/8 peak to peak value
 *
 * !!! Timer0 interrupt, which counts the milliseconds is disabled during reading and enabled afterwards!!!
 * The alternative of using disable interrupt is getting wrong results!!!
 * The value of millis() is adjusted manually after reading.
 *
 * Timing: The function readSignal() needs MICROS_PER_BUFFER_READING + 625 clocks for each call.
 *
 * @return the frequency as detected during the reading or error codes (see above)
 */
uint16_t readSignal() {

    disableMillisInterrupt(); // disable Timer0 (millis()) overflow interrupt

//  ADCSRB = 0; // free running mode  - not required, since it is default
    ADCSRA = ((1 << ADEN) | (1 << ADSC) | (1 << ADATE) | (1 << ADIF) | FrequencyDetectorControl.ADCPrescalerValue);

    // Do initialization while first conversion is running
    bool tTriggerSearchStart = true;
    bool tSignalFirstTriggerFound = false;
    uint16_t tPeriodCountPosition = 0;

    // Initialize max and min
    uint16_t tValueMax = 0;
    uint16_t tValueMin = 1024;
    uint32_t tSumOfSampleValues = 0;

    uint8_t tPeriodCount = 0; // Next index in PeriodLength[] array to write -> number of valid entries in PeriodLength[] array
    // requires 30 bytes more program memory but speeds up loop by 9 cycles
    uint16_t tTriggerLevelLower = FrequencyDetectorControl.TriggerLevelLower;
    uint16_t tTriggerLevel = FrequencyDetectorControl.TriggerLevel;

    /*
     * Read 512/1024 samples but only store periods
     */
    for (unsigned int i = 0; i < NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION; i++) {
        // loop takes around 39 cycles at least and we have 52 us between each conversion for FREQUENCY_RANGE_DEFAULT
        /*
         * wait for free running conversion to finish.
         * Do not wait for ADSC here, since ADSC is only low for 1 ADC Clock cycle on free running conversion.
         */
#if defined(MEASURE_READ_SIGNAL_TIMING)
        digitalWriteFast(READ_SIGNAL_TIMING_OUTPUT_PIN, HIGH);
#endif
        loop_until_bit_is_set(ADCSRA, ADIF);
#if defined(MEASURE_READ_SIGNAL_TIMING)
        digitalWriteFast(READ_SIGNAL_TIMING_OUTPUT_PIN, LOW);
#endif
        // Get value
        uint16_t tUValue = ADCW;
        ADCSRA |= (1 << ADIF); // clear bit to recognize next conversion has finished with "loop_until_bit_is_set(ADCSRA, ADIF)".

#if defined(PRINT_INPUT_SIGNAL_TO_PLOTTER)
        if (i < SIGNAL_PLOTTER_BUFFER_SIZE) {
            sReadValueBuffer[i] = tUValue;
        }
#endif

        /*
         * Detect trigger
         */
        if (tTriggerSearchStart) {
            // rising slope - wait for value below 1. threshold
            if (tUValue < tTriggerLevelLower) {
                tTriggerSearchStart = false;
            }
        } else {
            // rising slope - wait for value to rise above 2. threshold
            if (tUValue > tTriggerLevel) {
                /*
                 * Trigger found but skip first (incomplete period)
                 */
                if (tSignalFirstTriggerFound) {
                    if (tPeriodCount < SIZE_OF_PERIOD_LENGTH_ARRAY_FOR_PLAUSI) {
                        uint16_t tPeriodLength = i - tPeriodCountPosition;
                        FrequencyDetectorControl.PeriodLength[tPeriodCount] =
                                (tPeriodLength > UINT8_MAX) ? UINT8_MAX : tPeriodLength;
                        tPeriodCount++; // stops at array size, which is reported as SIGNAL_FREQUENCY_TOO_HIGH
                    }
                } else {
                    // skip first (incomplete period)
                    FrequencyDetectorControl.TriggerFirstPosition = i;
                }
                tPeriodCountPosition = i; // start of next period
                tSignalFirstTriggerFound = true;
                tTriggerSearchStart = true;
            }
        }

        // Get average for external statistics
        tSumOfSampleValues += tUValue;

        // get max and min for automatic triggering
        if (tUValue > tValueMax) {
            tValueMax = tUValue;
        }
        if (tUValue < tValueMin) {
            tValueMin = tUValue;
        }
    }

    /*
     * Enable millis timer (0|1) overflow interrupt and compensate for disabled timer, if still disabled.
     * Simple version which does not check remainders and may introduce a 1.5 % error, but better than doing nothing ;-).
     */
    enableMillisInterrupt(MICROS_PER_BUFFER_READING / 1000);

    ADCSRA &= ~(1 << ADATE); // Disable ADC auto-triggering

    FrequencyDetectorControl.AverageLevel = tSumOfSampleValues / NUMBER_OF_SAMPLES_USED_FOR_FREQUENCY_DETECTION;
    FrequencyDetectorControl.TriggerLastPosition = tPeriodCountPosition;
    FrequencyDetectorControl.PeriodCount = tPeriodCount;

    uint16_t tDelta = tValueMax - tValueMin;
    FrequencyDetectorControl.SignalDelta = tDelta;
    // Take middle between min and max
    uint16_t tTriggerValue = tValueMin + (tDelta / 2);
    FrequencyDetectorControl.TriggerLevel = tTriggerValue;

    /*
     * check for signal strength
     */
    if (tDelta < FrequencyDetectorControl.RawVoltageMinDelta) {
        // Signal is too low to compute hysteresis from tDelta, so use the value for the minimum delta
        FrequencyDetectorControl.FrequencyRaw = SIGNAL_STRENGTH_LOW;
        uint16_t tHysteresis = FrequencyDetectorControl.RawVoltageMinDelta / 8;
        FrequencyDetectorControl.TriggerLevelLower = (tTriggerValue > tHysteresis) ? tTriggerValue - tHysteresis : 0;

    } else {
        // set hysteresis
        uint8_t TriggerHysteresis = tDelta / 8;
        FrequencyDetectorControl.TriggerLevelLower = tTriggerValue - TriggerHysteresis;

        if (tPeriodCount == 0) {
            FrequencyDetectorControl.FrequencyRaw = SIGNAL_NO_TRIGGER;
        } else if (tPeriodCount >= SIZE_OF_PERIOD_LENGTH_ARRAY_FOR_PLAUSI) {
            FrequencyDetectorControl.FrequencyRaw = SIGNAL_FREQUENCY_TOO_HIGH;
        } else if (tPeriodCount < MINIMUM_NUMBER_OF_TRIGGER_PER_BUFFER) {
            FrequencyDetectorControl.FrequencyRaw = SIGNAL_FREQUENCY_TOO_LOW; // Frequency too high is checked above
        } else {
            /*
             * Must use long intermediate value to avoid 16 Bit overflow
             * Average number of samples between triggers = (TriggerLastPosition - TriggerFirstPosition) / tPeriodCount
             * (FrequencyDetectorControl.FrequencyEquivalentOfOneSample / Average number of samples between triggers) => frequency for one period in number of samples
             */
#if defined(ADC_PRESCALE_VALUE_IS_NOT_CONSTANT)
            FrequencyDetectorControl.FrequencyRaw = ((long) tPeriodCount * FrequencyDetectorControl.FrequencyEquivalentOfOneSample)
                    / (FrequencyDetectorControl.TriggerLastPosition - FrequencyDetectorControl.TriggerFirstPosition);
#else
            FrequencyDetectorControl.FrequencyRaw = ((long) tPeriodCount * (1000000L / MICROS_PER_SAMPLE))
                    / (FrequencyDetectorControl.TriggerLastPosition - FrequencyDetectorControl.TriggerFirstPosition);
#endif

#if defined(DEBUG)
            Serial.print(F("Delta U="));
            Serial.print(tDelta);
            Serial.print(F(" TriggerValue="));
            Serial.print(tTriggerValue);
            Serial.print(F(" PeriodCount="));
            Serial.print(FrequencyDetectorControl.PeriodCount);
            Serial.print(F(" Samples="));
            Serial.print(FrequencyDetectorControl.TriggerLastPosition - FrequencyDetectorControl.TriggerFirstPosition);
            Serial.print(F(" Freq="));
            Serial.println(FrequencyDetectorControl.FrequencyRaw);
#endif
        }
    }
    return FrequencyDetectorControl.FrequencyRaw;
}

/** Overwrite FrequencyDetectorControl.FrequencyRaw with SIGNAL_DISTRIBUTION_PLAUSI_FAILED 3, if plausibility check fails.
 * Used plausibility rule is:
 * Only 1/8 of the periods are allowed to be greater than 1.5 or less than 0.75 of the average period
 * @return the (changed) FrequencyDetectorControl.FrequencyRaw
 */
uint16_t doEqualDistributionPlausi() {
    // Only check if no error was detected before
    if (FrequencyDetectorControl.FrequencyRaw > SIGNAL_FREQUENCY_TOO_HIGH) {
        uint_fast8_t tPeriodCount = FrequencyDetectorControl.PeriodCount; // 64 for 512, 128 for 1024 samples
        /*
         * check if not more than 1/8 of periods are out of range - less than 0.75 or more than 1.5
         */
        // average can be between 8 an 64
        uint8_t tAveragePeriod = (FrequencyDetectorControl.TriggerLastPosition - FrequencyDetectorControl.TriggerFirstPosition)
                / tPeriodCount; // period count is >= 8
        uint8_t tPeriodMax = tAveragePeriod + (tAveragePeriod / 2);
        uint8_t tPeriodMin = tAveragePeriod - (tAveragePeriod / 4);
        uint8_t tErrorCount = 0;
#if defined(TRACE)
            Serial.print(tAveragePeriod);
            Serial.print("  ");
            printPeriodLengthArray(&Serial);
#endif
        for (uint_fast8_t i = 0; i < tPeriodCount; ++i) {
            if (FrequencyDetectorControl.PeriodLength[i] > tPeriodMax || FrequencyDetectorControl.PeriodLength[i] < tPeriodMin) {
                tErrorCount++;
            }
        }
        if (tErrorCount > maximumAllowableCountOf(tPeriodCount)) {
            FrequencyDetectorControl.FrequencyRaw = SIGNAL_DISTRIBUTION_PLAUSI_FAILED;
        }
#if defined(TRACE)
            Serial.print(tErrorCount);
            Serial.print(F("  #="));
            Serial.print(tPeriodCount);
            Serial.print(F("  F="));
            Serial.print(FrequencyDetectorControl.FrequencyRaw);
            Serial.println(F("Hz"));
#endif
    }
    return FrequencyDetectorControl.FrequencyRaw;
}

/**
 * simple low-pass filter over 16 values
 */
uint16_t LowPassFilterWith16Values(int16_t aFilteredValue, int16_t aValue) {
    return (aFilteredValue + (((aValue - aFilteredValue) + (1 << 3)) >> 4)); // (tValue+8)/16 (+8 to avoid rounding errors)
}

/**
 * handles dropouts / no signal
 * dropout count is between 0 and (MaxMatchDropoutCount + MinMatchNODropoutCount). If it exceeds MaxMatchDropoutCount, the match will be reset.
 * determine direct match state - FrequencyDetectorControl.FrequencyMatchDirect
 * computes low-pass filtered match state FrequencyMatchFiltered and frequency FrequencyFiltered
 */
void computeDirectAndFilteredMatch(uint16_t aFrequency) {

    if (aFrequency <= SIGNAL_MAX_ERROR_CODE) {
        /*
         *  dropout / no signal handling
         */
        FrequencyDetectorControl.FrequencyMatchDirect = FREQUENCY_MATCH_INVALID;
        FrequencyDetectorControl.MatchDropoutCount++;
        if (FrequencyDetectorControl.MatchDropoutCount > FrequencyDetectorControl.MaxMatchDropoutCount) {
            FrequencyDetectorControl.FrequencyMatchFiltered = FREQUENCY_MATCH_INVALID;

            /*
             * clip value at MaxMatchDropoutCount + MinMatchNODropoutCount, so at least MinMatchNODropoutCount matches must happen
             * to set FrequencyMatchFiltered not to FREQUENCY_MATCH_INVALID
             */
            if (FrequencyDetectorControl.MatchDropoutCount
                    >= FrequencyDetectorControl.MaxMatchDropoutCount + FrequencyDetectorControl.MinMatchNODropoutCount) {
                FrequencyDetectorControl.MatchDropoutCount = FrequencyDetectorControl.MaxMatchDropoutCount
                        + FrequencyDetectorControl.MinMatchNODropoutCount;
            }
        }
    } else {
        /*
         * Valid signal
         * decrement dropout count until 0
         */
        if (FrequencyDetectorControl.MatchDropoutCount > 0) {
            FrequencyDetectorControl.MatchDropoutCount--;
        }

        /*
         * Determine direct match state and tNewFilterValue for low pass filter
         */
        uint8_t tNewFilterValue;
        if (aFrequency < FrequencyDetectorControl.FrequencyMatchLow) {
            // Frequency too low
            FrequencyDetectorControl.FrequencyMatchDirect = FREQUENCY_MATCH_TOO_LOW;
            tNewFilterValue = FILTER_VALUE_MIN;
        } else if (aFrequency > FrequencyDetectorControl.FrequencyMatchHigh) {
            // Frequency too high
            FrequencyDetectorControl.FrequencyMatchDirect = FREQUENCY_MATCH_TOO_HIGH;
            tNewFilterValue = FILTER_VALUE_MAX;
        } else {
            // Frequency matches
            FrequencyDetectorControl.FrequencyMatchDirect = FREQUENCY_MATCH;
            tNewFilterValue = FILTER_VALUE_MATCH;
        }

        /*
         * Low pass filter for smooth transitions between the 3 match states (lower, match, higher)
         */
        if (FrequencyDetectorControl.MatchDropoutCount <= FrequencyDetectorControl.MaxMatchDropoutCount
                && FrequencyDetectorControl.FrequencyMatchFiltered == FREQUENCY_MATCH_INVALID) {
            // init filter at first time when signal is valid
            FrequencyDetectorControl.MatchLowPassFiltered = tNewFilterValue;
            FrequencyDetectorControl.FrequencyFiltered = aFrequency;
        } else if (FrequencyDetectorControl.MatchDropoutCount <= FrequencyDetectorControl.MaxMatchDropoutCount) {
            /*
             * Low pass filter the frequency and the match
             */
            FrequencyDetectorControl.FrequencyFiltered = LowPassFilterWith16Values(FrequencyDetectorControl.FrequencyFiltered,
                    aFrequency);
            FrequencyDetectorControl.MatchLowPassFiltered = LowPassFilterWith16Values(FrequencyDetectorControl.MatchLowPassFiltered,
                    tNewFilterValue);
        }

        /*
         * determine new low pass filtered match state
         */
        if (FrequencyDetectorControl.MatchDropoutCount > FrequencyDetectorControl.MaxMatchDropoutCount) {
            // too much dropouts
            FrequencyDetectorControl.FrequencyMatchFiltered = FREQUENCY_MATCH_INVALID;
        } else {
            if (FrequencyDetectorControl.MatchLowPassFiltered > FILTER_VALUE_MATCH_HIGHER_THRESHOLD) {
                FrequencyDetectorControl.FrequencyMatchFiltered = FREQUENCY_MATCH_TOO_HIGH;
            } else if (FrequencyDetectorControl.MatchLowPassFiltered < FILTER_VALUE_MATCH_LOWER_THRESHOLD) {
                FrequencyDetectorControl.FrequencyMatchFiltered = FREQUENCY_MATCH_TOO_LOW;
            } else {
                FrequencyDetectorControl.FrequencyMatchFiltered = FREQUENCY_MATCH;
            }
        }
    }
}

void printFrequency(Print *aSerial) {
    /*
     * Print frequency or error code
     */
    if (FrequencyDetectorControl.FrequencyRaw > SIGNAL_MAX_ERROR_CODE) {
        aSerial->print(F("Frequency="));
        aSerial->print(FrequencyDetectorControl.FrequencyRaw);
        aSerial->print(F("Hz"));
    } else {
        aSerial->print(reinterpret_cast<const __FlashStringHelper*>(ErrorStrings[FrequencyDetectorControl.FrequencyRaw]));
    }
    aSerial->print(F(" Filtered="));
    aSerial->print(FrequencyDetectorControl.FrequencyFiltered);
    aSerial->println(F("Hz"));

}

void printPeriodLengthArray(Print *aSerial) {

    printFrequency(aSerial); //Print frequency or error code

    /*
     * Print array size and content
     */
    aSerial->print(F(" PeriodLengthArray: size="));
    aSerial->print(FrequencyDetectorControl.PeriodCount);
    aSerial->print(F(" of "));
    aSerial->print(SIZE_OF_PERIOD_LENGTH_ARRAY_FOR_PLAUSI);
    aSerial->print(F(" content="));

    for (uint_fast8_t i = 0; i < FrequencyDetectorControl.PeriodCount; ++i) {
        aSerial->print(FrequencyDetectorControl.PeriodLength[i]);
        aSerial->print(",");
    }
    aSerial->println();
}

#if defined(PRINT_INPUT_SIGNAL_TO_PLOTTER)
/*
 * Prints input signal, upper and lower trigger levels and the value of FrequencyRaw (which also codes the errors)
 * as well as caption (for 1.x IDE plotter)
 * Requires sReadValueBuffer
 */
void printSignalValuesForArduinoPlotter(Print *aSerial) {
     printInputSignalValuesForArduinoPlotter(aSerial);
}
void printInputSignalValuesForArduinoPlotter(Print *aSerial) {
    aSerial->print(F("InputValue TriggerLevel="));
    aSerial->print(FrequencyDetectorControl.TriggerLevel);
    aSerial->print(F("  TriggerLevelLower="));
    aSerial->print(FrequencyDetectorControl.TriggerLevelLower);
    aSerial->print(F(" Frequency="));
    aSerial->println(FrequencyDetectorControl.FrequencyRaw);


    aSerial->println(0); // To signal start of new buffer and to display the 0 line
    for (unsigned int i = 0; i < SIGNAL_PLOTTER_BUFFER_SIZE; ++i) {
        aSerial->print(sReadValueBuffer[i]);
        aSerial->print(' ');
        aSerial->print(FrequencyDetectorControl.TriggerLevel);
        aSerial->print(' ');
        aSerial->print(FrequencyDetectorControl.TriggerLevelLower);
        aSerial->print(' ');
        aSerial->println(FrequencyDetectorControl.FrequencyRaw);
    }
    aSerial->println();
}
#endif

void printTriggerValues(Print *aSerial) {
    aSerial->print(F("TriggerLower="));
    aSerial->print(FrequencyDetectorControl.TriggerLevelLower);
    aSerial->print(" Upper=");
    aSerial->println(FrequencyDetectorControl.TriggerLevel);
}

void printFrequencyMatchValues(Print *aSerial) {
    aSerial->print(F("Frequency min="));
    aSerial->print(FrequencyDetectorControl.FrequencyMatchLow);
    aSerial->print(F("Hz max="));
    aSerial->print(FrequencyDetectorControl.FrequencyMatchHigh);
    aSerial->println(F("Hz"));
}

void printLegendForArduinoPlotter(Print *aSerial) {
    printResultLegendForArduinoPlotter(aSerial);
}
void printResultLegendForArduinoPlotter(Print *aSerial) {
    aSerial->print(F("FrequencyMatchDirect*95 MatchDropoutCount*"));
    aSerial->print(97 / MAX_DROPOUT_COUNT_BEFORE_NO_FILTERED_MATCH_DEFAULT);
    aSerial->println(F(" MatchLowPassFiltered*2 FrequencyMatchFiltered*100 FrequencyRaw FrequencyFiltered"));
}

void printDataForArduinoPlotter(Print *aSerial) {
    printResultDataForArduinoPlotter(aSerial);
}
void printResultDataForArduinoPlotter(Print *aSerial) {
    static uint8_t sConsecutiveErrorCount = 0; // Print only 10 errors, then stop

    if (sConsecutiveErrorCount >= 10) {
// check for error condition
        if (FrequencyDetectorControl.FrequencyRaw <= SIGNAL_MAX_ERROR_CODE) {
            return;
        } else {
            // no error any more, start again with print
            sConsecutiveErrorCount = 0;
            printResultLegendForArduinoPlotter(aSerial);
        }
    }
    /*
     *  Print values for Arduino Serial Plotter
     */
// FrequencyMatchDirect 0 to 3
    aSerial->print(FrequencyDetectorControl.FrequencyMatchDirect * 95);
    aSerial->print(' ');

// MatchDropoutCount 0 to MaxMatchDropoutCount + MinMatchNODropoutCount
    aSerial->print(FrequencyDetectorControl.MatchDropoutCount * (97 / MAX_DROPOUT_COUNT_BEFORE_NO_FILTERED_MATCH_DEFAULT));
    if (FrequencyDetectorControl.MatchDropoutCount
            == FrequencyDetectorControl.MaxMatchDropoutCount + FrequencyDetectorControl.MinMatchNODropoutCount) {
        sConsecutiveErrorCount++;
    } else {
        sConsecutiveErrorCount = 0;
    }
    aSerial->print(' ');

// MatchLowPassFiltered 0 to 200
    aSerial->print(FrequencyDetectorControl.MatchLowPassFiltered * 2);
    aSerial->print(' ');

// FrequencyMatchFiltered 0 to 3
    aSerial->print(FrequencyDetectorControl.FrequencyMatchFiltered * 100);
    aSerial->print(' ');

// print them last to leave the bright colors for the first values
    uint16_t tFrequencyForPlot = FrequencyDetectorControl.FrequencyRaw;
// We can detect frequencies below 600 Hz, so this value may be not always significant but it is a first guess
    if (tFrequencyForPlot <= SIGNAL_MAX_ERROR_CODE) {
        tFrequencyForPlot = 600 + (tFrequencyForPlot * 20);
    }
    aSerial->print(tFrequencyForPlot);
    aSerial->print(' ');

    aSerial->print(FrequencyDetectorControl.FrequencyFiltered);
    aSerial->println();
}

#endif // _FREQUENCY_DETECTOR_HPP
