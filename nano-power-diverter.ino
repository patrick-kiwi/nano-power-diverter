/*
 * Solar Power Diverter for Arduino Nano
 * 
 * Monitors grid power flow via a CT sensor and diverts surplus solar power
 * to a resistive load (e.g., immersion heater) using triac control.
 * 
 * Operation: Samples voltage and current at high frequency, calculates real
 * power, and maintains an "energy bucket" that mimics the supply meter's
 * behaviour. When the bucket is sufficiently full (indicating export), the
 * load is switched on to use the surplus energy locally.
 * 
 * Hardware: Arduino Nano, voltage sensor, CT sensor (grid), triac trigger circuit
 */

#include <PinChangeInterrupt.h>
#include <Arduino.h>
#include <TimerOne.h>
#include "nonBlockingDelay.h"

// =============================================================================
// Configuration
// =============================================================================

// ADC timing - lower values = more samples per cycle but less processing time
#define ADC_TIMER_PERIOD 130  // microseconds between samples

// Debug options (uncomment to enable)
//#define WORKLOAD_CHECK              // Measures spare processing time
#define DISPLAY_POWER_CONSUMPTION     // Outputs power readings via Serial
//#define DISPLAY_LOWEST_SAMPLES_PER_CYCLE

// Mains and metering configuration
#define CYCLES_PER_SECOND 50
#define WORKING_RANGE_IN_JOULES 360   // Energy bucket capacity (0.1 Wh)
#define REQUIRED_EXPORT_IN_WATTS 0    // Target export (negative = PV generator mode)
#define ANTI_CREEP_LIMIT 5            // Joules per cycle to prevent drift (0 = disabled)

// Calibration - adjust for your hardware
// powerCal converts (ADC_voltage × ADC_current) to Watts
// Typical value ~0.05, adjust based on your CT and voltage divider
const float powerCal_grid = 0.192;

// =============================================================================
// Hardware Pin Assignments
// =============================================================================

// Analogue inputs
const byte voltageSensor = 7;
const byte currentSensor_grid = 3;

// Digital outputs (accent the active levels in case future hardware changes)
const byte outputForBlueLED = 11;   // Active LOW - indicates load ON
const byte outputForRedLED = 10;    // Active LOW - indicates load OFF
const byte outputForTrigger = 9;    // Active LOW - triac gate trigger
const byte outputForExternal = 8;   // Active HIGH - signal to ESP32

// Digital inputs
const byte EspInput = 3;            // From ESP32 (hardware interrupt)
const byte overrideButton = 2;      // Manual boost button (pin change interrupt)

// =============================================================================
// Constants
// =============================================================================

#define SECONDS_PER_MINUTE 60
#define MINUTES_PER_HOUR 60
#define JOULES_PER_WATT_HOUR 3600

#define PERSISTENCE_FOR_POLARITY_CHANGE 1   // Samples needed to confirm zero-crossing
#define CONTINUITY_CHECK_MAXCOUNT 250       // Cycles between sample rate reports

const byte delayBeforeSerialStarts = 1;     // Seconds delay for Serial monitor
const byte startUpPeriod = 3;               // Seconds for filters to settle
const int DCoffset_I = 512;                 // Nominal ADC midpoint for current
const unsigned long manualOverrideInterval = 3600000L;  // 1 hour in milliseconds

// =============================================================================
// Enumerations
// =============================================================================

enum polarities { NEGATIVE, POSITIVE };
enum ledStates { LED_OFF, LED_ON };
enum loadStates { LOAD_ON, LOAD_OFF };  // Note: LOAD_ON = LOW on trigger pin

// =============================================================================
// Global Variables
// =============================================================================

// Load state
static enum loadStates nextStateOfLoad = LOAD_OFF;

// Energy bucket (mimics supply meter behaviour)
long energyInBucket_long;
long capacityOfEnergyBucket_long;
long singleEnergyThreshold_long;

// DC offset tracking for voltage (using low-pass filter)
long DCoffset_V_long;
long DCoffset_V_min;
long DCoffset_V_max;

// Scaling factors (calculated at startup)
long antiCreepLimit_inIEUperMainsCycle;
long mainsCyclesPerHour;
long requiredExportPerMainsCycle_inIEU;

// Startup flag
bool beyondStartUpPhase = false;

// ISR communication
volatile boolean dataReady = false;
volatile int sampleI_grid;
volatile int sampleV;

// Hardware interrupt event flag
volatile int IsrEvent = 0;

// Zero-crossing detection with persistence check
enum polarities polarityOfMostRecentVsample;
enum polarities polarityConfirmed;
enum polarities polarityConfirmedOfLastSampleV;

// Sample continuity monitoring
int sampleCount_forContinuityChecker;
int sampleSetsDuringThisMainsCycle;
int lowestNoOfSampleSetsPerMainsCycle;

#ifdef DISPLAY_POWER_CONSUMPTION
long energyThisSecond_grid;
int perSecondCounter;
long IEU_per_Joule_grid;
#endif

// =============================================================================
// Function Declarations
// =============================================================================

inline void writeStates(void) __attribute__((always_inline));
void timerIsr(void);
void allGeneralProcessing(void);
void confirmPolarity(void);
int freeRam(void);

// =============================================================================
// Interrupt Service Routines
// =============================================================================

// Hardware interrupt handlers for external override signals
void executeOverride() { IsrEvent = 1; }
void executeEsp() { IsrEvent = 2; }

/*
 * Timer ISR - Triggers ADC conversions alternating between voltage and current.
 * Sets dataReady flag after each complete sample pair is available.
 */
void timerIsr(void) {
  static unsigned char sample_index = 0;
  static int sampleI_grid_raw;

  switch (sample_index) {
    case 0:
      sampleV = ADC;
      ADMUX = 0x40 + currentSensor_grid;
      ADCSRA |= (1 << ADSC);
      sample_index = 1;
      sampleI_grid = sampleI_grid_raw;
      dataReady = true;
      break;
    case 1:
      sampleI_grid_raw = ADC;
      ADMUX = 0x40 + voltageSensor;
      ADCSRA |= (1 << ADSC);
      sample_index = 0;
      break;
    default:
      sample_index = 0;  // Recovery from unexpected state
  }
}

// =============================================================================
// Setup
// =============================================================================

void setup() {
  // Configure pins
  pinMode(overrideButton, INPUT);
  pinMode(outputForTrigger, OUTPUT);
  pinMode(outputForBlueLED, OUTPUT);
  pinMode(outputForRedLED, OUTPUT);
  pinMode(outputForExternal, OUTPUT);

  // Set initial output states (all loads off, LEDs off)
  digitalWrite(outputForTrigger, LOAD_OFF);
  digitalWrite(outputForBlueLED, HIGH);
  digitalWrite(outputForRedLED, HIGH);
  digitalWrite(outputForExternal, LOW);

  delay(delayBeforeSerialStarts * 1000);
  Serial.begin(9600);
  Serial.println();
  Serial.println("-------------------------------------");
  Serial.println("Sketch ID:      nano-power-diverter.ino");
  Serial.println();

  // Calculate energy bucket capacity scaled to internal energy units (IEU)
  // IEU = Joules × CYCLES_PER_SECOND × (1/powerCal)
  capacityOfEnergyBucket_long = (long)WORKING_RANGE_IN_JOULES * CYCLES_PER_SECOND * (1 / powerCal_grid);
  energyInBucket_long = 0;
  singleEnergyThreshold_long = capacityOfEnergyBucket_long * 0.5;

  // Calculate other scaling factors
  antiCreepLimit_inIEUperMainsCycle = (float)ANTI_CREEP_LIMIT * (1 / powerCal_grid);
  mainsCyclesPerHour = (long)CYCLES_PER_SECOND * SECONDS_PER_MINUTE * MINUTES_PER_HOUR;
  requiredExportPerMainsCycle_inIEU = (long)REQUIRED_EXPORT_IN_WATTS * (1 / powerCal_grid);

#ifdef DISPLAY_POWER_CONSUMPTION
  IEU_per_Joule_grid = (long)CYCLES_PER_SECOND * (1 / powerCal_grid);
#endif

  // Initialise DC offset filter for voltage with sensible limits
  DCoffset_V_long = 512L * 256;
  DCoffset_V_min = (512L - 100) * 256;
  DCoffset_V_max = (512L + 100) * 256;

  // Configure ADC
  ADCSRA = (1 << ADPS0) | (1 << ADPS1) | (1 << ADPS2);  // Clock = system/128
  ADCSRA |= (1 << ADEN);

  // Configure timer and interrupts
  Timer1.initialize(ADC_TIMER_PERIOD);
  Timer1.attachInterrupt(timerIsr);
  attachPCINT(digitalPinToPCINT(overrideButton), executeOverride, CHANGE);
  attachInterrupt(digitalPinToInterrupt(EspInput), executeEsp, RISING);

  // Print configuration
  Serial.print("ADC mode:       ");
  Serial.print(ADC_TIMER_PERIOD);
  Serial.println(" uS fixed timer");
  Serial.print("powerCal_grid = ");
  Serial.println(powerCal_grid, 4);
  Serial.print("Anti-creep limit (J/cycle) = ");
  Serial.println(ANTI_CREEP_LIMIT);
  Serial.print("Export rate (W) = ");
  Serial.println(REQUIRED_EXPORT_IN_WATTS);
  Serial.print("Zero-crossing persistence = ");
  Serial.println(PERSISTENCE_FOR_POLARITY_CHANGE);
  Serial.print("capacityOfEnergyBucket_long = ");
  Serial.println(capacityOfEnergyBucket_long);
  Serial.print("singleEnergyThreshold_long = ");
  Serial.println(singleEnergyThreshold_long);
  Serial.print("Free RAM = ");
  Serial.println(freeRam());
  Serial.println("----");

#ifdef WORKLOAD_CHECK
  Serial.println("WORKLOAD_CHECK enabled");
  Serial.println("Displayed value = spare time (uS) per sample set");
  Serial.println();
#endif
}

// =============================================================================
// Main Loop
// =============================================================================

void loop() {
#ifdef WORKLOAD_CHECK
  static int del = 0;
  static int res = 0;
  static byte count = 0;
  static byte displayFlag = 0;
#endif

  if (dataReady) {
    dataReady = false;

    // Handle external override events
    if (IsrEvent) {
      if (IsrEvent == 1) {
        // Manual override button - force load on for 1 hour
        IsrEvent = 0;
        nblock_delay manualOverrideDelay(manualOverrideInterval);
        nextStateOfLoad = LOAD_ON;
        writeStates();
        while (manualOverrideDelay.trigger()) {}
      } else if (IsrEvent == 2) {
        // ESP32 signal - force load on while signal is high
        IsrEvent = 0;
        nextStateOfLoad = LOAD_ON;
        writeStates();
        while (digitalRead(EspInput) == HIGH) {}
      } else {
        IsrEvent = 0;
      }
    } else {
      allGeneralProcessing();
    }

#ifdef WORKLOAD_CHECK
    delayMicroseconds(del);
    if (dataReady) {
      res = del;
      del = 1;
      count = 0;
      displayFlag = 0;
    } else {
      count++;
      if (count > 50) {
        count = 0;
        del++;
      }
    }
#endif
  }

#ifdef WORKLOAD_CHECK
  switch (displayFlag) {
    case 0: displayFlag++; break;
    case 1: Serial.print(res); displayFlag++; break;
    case 2: Serial.println("uS"); displayFlag++; break;
    default: break;
  }
#endif
}

// =============================================================================
// Output State Management
// =============================================================================

/*
 * Updates all output pins simultaneously using direct port manipulation.
 * Much faster than multiple digitalWrite() calls (~0.4us vs ~3.4us per pin).
 * PORTB controls pins 8-13.
 */
inline void writeStates(void) {
  PORTB = ((!nextStateOfLoad & 1) << 3) |  // Pin 11: Blue LED (load ON indicator)
          ((nextStateOfLoad & 1) << 2)  |  // Pin 10: Red LED (load OFF indicator)
          ((nextStateOfLoad & 1) << 1)  |  // Pin 9:  Triac trigger (active low)
          (!nextStateOfLoad & 1);          // Pin 8:  ESP32 signal (active high)
}

// =============================================================================
// Signal Processing
// =============================================================================

/*
 * Main signal processing - called once per ADC sample pair.
 * Implements:
 * - DC offset removal via low-pass filter
 * - Zero-crossing detection with persistence
 * - Real power calculation
 * - Energy bucket management
 * - Load switching decisions
 */
void allGeneralProcessing() {
  static long sumP_grid;
  static long cumVdeltasThisCycle_long;
  static int sampleSetsDuringNegativeHalfOfMainsCycle;
  static long energyInBucket_prediction;

  // Low-pass filter for CT behaviour compensation
  static long lpf_long;
  const float lpf_gain = 8;    // Set to 0 to disable CT compensation
  const float alpha = 0.002;   // Filter coefficient for YHDC SCT-013-000

  // Remove DC offset from voltage sample
  long sampleVminusDC_long = ((long)sampleV << 8) - DCoffset_V_long;

  // Determine polarity of voltage sample
  polarityOfMostRecentVsample = (sampleVminusDC_long > 0) ? POSITIVE : NEGATIVE;
  confirmPolarity();

  if (polarityConfirmed == POSITIVE) {
    if (polarityConfirmedOfLastSampleV != POSITIVE) {
      // Start of new positive half-cycle (after zero-crossing)
      
      if (beyondStartUpPhase) {
        // Track minimum samples per cycle for diagnostics
        if (sampleSetsDuringThisMainsCycle < lowestNoOfSampleSetsPerMainsCycle) {
          lowestNoOfSampleSetsPerMainsCycle = sampleSetsDuringThisMainsCycle;
        }

        // Calculate real power for the completed mains cycle
        // Power is scaled by (1/powerCal) to avoid floating-point arithmetic
        long realPower_grid = sumP_grid / sampleSetsDuringThisMainsCycle;
        realPower_grid -= requiredExportPerMainsCycle_inIEU;

        // Energy = Power (over one cycle, energy numerically equals average power in IEU)
        long realEnergy_grid = realPower_grid;

#ifdef DISPLAY_POWER_CONSUMPTION
        energyThisSecond_grid += realPower_grid;
        if (perSecondCounter >= CYCLES_PER_SECOND) {
          perSecondCounter = 0;
          int powerInWatts = energyThisSecond_grid / IEU_per_Joule_grid;
          energyThisSecond_grid = 0;
          Serial.println(powerInWatts);
        } else {
          perSecondCounter++;
        }
#endif

        // Update energy bucket
        energyInBucket_long += realEnergy_grid;

        // Clamp bucket to valid range
        if (energyInBucket_long > capacityOfEnergyBucket_long) {
          energyInBucket_long = capacityOfEnergyBucket_long;
        } else if (energyInBucket_long < 0) {
          energyInBucket_long = 0;
        }

        // Continuity checker - monitors sample rate
        sampleCount_forContinuityChecker++;
        if (sampleCount_forContinuityChecker >= CONTINUITY_CHECK_MAXCOUNT) {
          sampleCount_forContinuityChecker = 0;
#ifdef DISPLAY_LOWEST_SAMPLES_PER_CYCLE
          Serial.print("Lowest samples/cycle: ");
          Serial.println(lowestNoOfSampleSetsPerMainsCycle);
#endif
          lowestNoOfSampleSetsPerMainsCycle = 999;
        }

        // Reset per-cycle accumulators
        sampleSetsDuringThisMainsCycle = 0;
        sumP_grid = 0;
        sampleSetsDuringNegativeHalfOfMainsCycle = 0;

      } else {
        // Startup phase - wait for DC filters to settle
        if (millis() > (delayBeforeSerialStarts + startUpPeriod) * 1000) {
          beyondStartUpPhase = true;
          sumP_grid = 0;
          sampleSetsDuringThisMainsCycle = 0;
          sampleCount_forContinuityChecker = 1;
          lowestNoOfSampleSetsPerMainsCycle = 999;
          Serial.println("Go!");
        }
      }
    }
  } else {
    // Negative half of mains cycle
    
    if (polarityConfirmedOfLastSampleV != NEGATIVE) {
      // Start of negative half-cycle - update DC offset filter
      long previousOffset = DCoffset_V_long;
      DCoffset_V_long = previousOffset + (cumVdeltasThisCycle_long >> 12);
      cumVdeltasThisCycle_long = 0;

      // Constrain DC offset to valid range
      if (DCoffset_V_long < DCoffset_V_min) {
        DCoffset_V_long = DCoffset_V_min;
      } else if (DCoffset_V_long > DCoffset_V_max) {
        DCoffset_V_long = DCoffset_V_max;
      }

      // Predict energy state at end of this cycle based on first half
      long averagePower = sumP_grid / sampleSetsDuringThisMainsCycle;
      energyInBucket_prediction = energyInBucket_long + averagePower;
    }

    // After a few samples into negative half, decide load state for next cycle
    if (sampleSetsDuringNegativeHalfOfMainsCycle == 3) {
      if (beyondStartUpPhase) {
        if (energyInBucket_prediction < singleEnergyThreshold_long) {
          nextStateOfLoad = LOAD_OFF;
        } else {
          nextStateOfLoad = LOAD_ON;
        }
        writeStates();
      }
    }

    sampleSetsDuringNegativeHalfOfMainsCycle++;
  }

  // Per-sample processing (every sample, regardless of polarity)
  
  // Remove DC offset from current sample and apply CT compensation filter
  long sampleIminusDC_grid = ((long)(sampleI_grid - DCoffset_I)) << 8;
  long last_lpf_long = lpf_long;
  lpf_long = last_lpf_long + alpha * (sampleIminusDC_grid - last_lpf_long);
  sampleIminusDC_grid += (lpf_gain * lpf_long);

  // Calculate instantaneous power (V × I) and accumulate
  long filtV_div4 = sampleVminusDC_long >> 2;  // Scale to 16-bit
  long filtI_div4 = sampleIminusDC_grid >> 2;
  long instP = filtV_div4 * filtI_div4;
  instP = instP >> 12;                          // Normalise scaling
  sumP_grid += instP;

  sampleSetsDuringThisMainsCycle++;

  // Store values for next iteration
  cumVdeltasThisCycle_long += sampleVminusDC_long;
  polarityConfirmedOfLastSampleV = polarityConfirmed;
}

/*
 * Confirms polarity change only after consecutive samples agree.
 * Prevents false zero-crossing detection from noise.
 */
void confirmPolarity() {
  static byte count = 0;
  
  if (polarityOfMostRecentVsample != polarityConfirmedOfLastSampleV) {
    count++;
  } else {
    count = 0;
  }

  if (count > PERSISTENCE_FOR_POLARITY_CHANGE) {
    count = 0;
    polarityConfirmed = polarityOfMostRecentVsample;
  }
}

/*
 * Returns available free RAM in bytes.
 */
int freeRam() {
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
}
