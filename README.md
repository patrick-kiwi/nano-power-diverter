# Arduino Nano Solar Power Diverter

A high-speed solar PV power diverter for Arduino Nano that monitors grid power flow and automatically diverts surplus solar energy to a resistive load such as an immersion heater.

## Overview

When your solar panels generate more power than your home is using, the excess is exported to the grid — often at a lower rate than you pay to import. This diverter detects that surplus energy in real-time and redirects it to a useful load, maximising your self-consumption and saving money.

The code samples voltage and current at high frequency, calculates real power, and uses an "energy bucket" algorithm to mimic the behaviour of your electricity meter. When the bucket fills (indicating export), the load switches on. When it empties (indicating import), the load switches off.

## Features

- **High-speed sampling** — Configurable ADC timing for maximum samples per mains cycle
- **Zero-crossing detection** — Clean triac switching with persistence checking to reject noise
- **Energy bucket algorithm** — Mimics supply meter behaviour for optimal diversion
- **DC offset tracking** — Adaptive low-pass filter for accurate measurements
- **CT compensation** — Built-in filtering to compensate for current transformer phase shift
- **Manual override** — Physical button for forced boost (1 hour)
- **ESP32 integration** — External control input for smart home integration
- **Fast I/O** — Direct port manipulation for minimal switching latency

## Hardware Requirements

- Arduino Nano (ATmega328P)
- Voltage sensor (connected to A7)
- Current transformer on grid connection (connected to A3)
- Triac/SSR module for load switching
- Resistive load (e.g., immersion heater)

### Pin Assignments

| Pin | Function | Notes |
|-----|----------|-------|
| A7 | Voltage sensor | AC voltage measurement |
| A3 | CT sensor (grid) | Current measurement |
| D2 | Override button | Manual boost input (hardware pulldown) |
| D3 | ESP32 input | External control signal |
| D8 | ESP32 output | Status signal (active high) |
| D9 | Triac trigger | Load control (active low) |
| D10 | Red LED | Load OFF indicator (active low) |
| D11 | Blue LED | Load ON indicator (active low) |

## How It Works

### The Energy Bucket

The algorithm maintains a virtual "energy bucket" that represents the meter's tolerance zone — the small range over which energy can flow back and forth without registering import or export charges.

1. Each mains cycle, real power is calculated from voltage and current samples
2. This energy is added to (export) or subtracted from (import) the bucket
3. When the bucket exceeds 50% capacity, the load switches ON
4. When the bucket drops below 50%, the load switches OFF

This simple threshold approach provides rapid response while avoiding relay chatter.

### Timing

Load switching decisions are made during the negative half-cycle, after the zero-crossing point. This allows the triac to be armed at the optimal moment for clean switching.

## Configuration

Key parameters in the code:

```cpp
#define ADC_TIMER_PERIOD 130          // Microseconds between samples
#define CYCLES_PER_SECOND 50          // Mains frequency (50Hz UK/EU, 60Hz US)
#define WORKING_RANGE_IN_JOULES 360   // Energy bucket capacity
#define REQUIRED_EXPORT_IN_WATTS 0    // Target export (usually 0)
#define ANTI_CREEP_LIMIT 5            // Prevents accumulator drift

const float powerCal_grid = 0.192;    // Calibration factor for your hardware
```

### Calibration

The `powerCal_grid` value converts raw ADC readings to watts. This depends on your specific voltage divider and CT sensor. Start with the default and adjust based on comparison with a known power meter.

## Debug Options

Uncomment these in the code to enable:

```cpp
//#define WORKLOAD_CHECK                // Measures spare processing time
#define DISPLAY_POWER_CONSUMPTION       // Outputs power readings via Serial
//#define DISPLAY_LOWEST_SAMPLES_PER_CYCLE
```

## Dependencies

- [TimerOne](https://github.com/PaulStoffregen/TimerOne)
- [PinChangeInterrupt](https://github.com/NicoHood/PinChangeInterrupt)

## Installation

1. Install the required libraries via Arduino Library Manager
2. Adjust pin assignments if your hardware differs
3. Set `CYCLES_PER_SECOND` for your mains frequency
4. Upload to Arduino Nano
5. Calibrate `powerCal_grid` against a reference meter

## Safety Warning

⚠️ **This project involves mains voltage. Incorrect wiring can cause electric shock, fire, or death. If you're not qualified to work with mains electricity, please consult a qualified electrician.**

## Acknowledgements

Based on the Mk2 PV Router design principles developed by Robin Emley and others in the OpenEnergyMonitor community.

## License

MIT License — feel free to use, modify, and share.
