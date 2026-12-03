# CAN Bus Telemetry & Fault-Detection Engine

A multithreaded simulator, written in C, of how a vehicle's safety controller (ECU) receives and checks sensor messages over a CAN bus. One thread plays the role of the car's sensors and sends battery and motor frames. A second thread plays the safety ECU: it reads the frames, decodes them, checks for faults, and raises a watchdog alarm if a sensor goes silent.

I built this to learn how CAN bus messaging works for Viking Motorsports. The code was generated with AI assistance. My part was choosing the problem, specifying the design (fixed memory, thread-safe queue, watchdog), running and testing the program, and studying how each piece works.

## What it demonstrates

- **Producer/consumer threading** with POSIX threads (`pthread`)
- **A mutex-protected circular ring buffer** that safely passes frames between threads
- **Fixed-size memory:** no `malloc`/`free` anywhere, so the memory footprint is known ahead of time
- **Bitwise packing and unpacking:** a 16-bit RPM value is split across two bytes of a CAN payload and reassembled on the receiving side
- **Fault detection:** over-temperature and RPM/throttle plausibility checks
- **A per-sensor watchdog** that reports a lost sensor once, instead of flooding the log

## How it works

```
 ┌──────────────────────┐        ┌─────────────────────┐        ┌──────────────────────┐
 │ Producer thread      │ push   │ Ring buffer         │  pop   │ Consumer thread      │
 │ (simulated sensors)  │ ─────► │ 8 frames, mutex     │ ─────► │ (simulated safety    │
 │ every 150 ms         │        │ protected           │        │ ECU), polls every    │
 └──────────────────────┘        └─────────────────────┘        │ 60 ms                │
                                                                └──────────────────────┘
                                                                 decode → fault checks
                                                                 → watchdog timers
```

### Frame format

| CAN ID | Source           | Byte 0                | Byte 1             | Byte 2            |
|--------|------------------|-----------------------|--------------------|-------------------|
| `0x101`| Battery sensor   | Temperature (°C)      | State of charge (%)| (unused)          |
| `0x102`| Motor controller | RPM high byte         | RPM low byte       | Throttle (%)      |

The RPM is packed as `(rpm >> 8) & 0xFF` and `rpm & 0xFF`, then rebuilt with `(high << 8) | low`.

### Simulated scenario

The producer sends 10 frames, alternating battery and motor readings, and injects two faults on purpose:

- **Iteration 6:** battery temperature jumps from 42 °C to 65 °C, which triggers the over-temperature fault (limit is above 60 °C).
- **Iteration 7:** RPM jumps to 5400 with 85% throttle, which triggers the plausibility warning (RPM above 5000 together with throttle above 75%).

After the producer finishes, no more frames arrive. The consumer's watchdog notices the silence and reports each sensor once when it has been quiet for more than 2 seconds.

### Design decisions

- **Fixed-size buffer (8 frames).** Memory use is known at compile time, which matches how embedded and automotive software is usually written.
- **A full buffer drops the new frame; it does not overwrite old ones.** Unread safety data should not be silently lost, and the producer logs a message when a drop happens.
- **Watchdog flags.** Each sensor has a `timed_out` flag so a lost sensor is reported once. The flag resets if that sensor's frames resume.

## Build and run

Requires a C compiler (GCC or Clang) on Linux or macOS.

```bash
gcc -Wall -Wextra -pthread -o telemetry main.c
./telemetry
```

The program runs for about 6 seconds and exits.

### Example output (fault and watchdog lines)

```
CRITICAL FAULT: BATTERY OVERHEATING! SHUTTING DOWN LOW VOLTAGE CIRCUIT!
WARNING: High RPM + High Throttle Plausibility Fault!
[WATCHDOG] FAULT: No Battery (0x101) CAN frame for >2s! Check harness/BMS.
[WATCHDOG] FAULT: No Motor (0x102) CAN frame for >2s! Check inverter/CAN bus.
Done.
```

The producer, ECU, and fault lines are interleaved in the real output, and the exact timing varies from run to run.

## Limitations and next steps

This is a learning project and a simplified model, not production automotive code.

- **The consumer polls with `usleep`** instead of waiting on a condition variable. Using `pthread_cond_wait` would avoid wasted wake-ups and cut latency.
- **The watchdog uses `time(NULL)`,** which has one-second resolution. A monotonic clock (`clock_gettime(CLOCK_MONOTONIC, ...)`) would be more accurate.
- **The frames are simulated.** The program does not talk to real CAN hardware. A natural next step is reading real frames through Linux SocketCAN.
- **The frame struct is simplified** and does not model arbitration, CAN FD, or CRC.
- **Message IDs and fault thresholds are hardcoded.** They could move to a configuration file.

## Project structure

```
main.c   # Entire program: ring buffer, producer, consumer, pack/unpack, fault checks
README.md
```


