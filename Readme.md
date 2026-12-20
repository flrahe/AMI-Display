# CAN traces – Citroën AMI / Opel Rocks-e

Raw CAN traces recorded by the AMI-Display (ESP32) on the standard OBD2 CAN
bus (pins 6 / 14), together with first findings about signals that are not yet
part of `CAN_information/Ami_Rocks-e.dbc` (branch `main`).

> This branch (`can-traces`) is an orphan branch that only holds data. It
> shares no history with `main` and is never merged. The `.trc` files are
> stored with **Git LFS**, so cloning `main` does not download them.
>
> To get the data: `git switch can-traces` (or
> `git worktree add ../AMI-Display-traces can-traces` to keep it next to the
> code).

## Files

All traces are in the folder `can-traces/`.

| File | Duration | Frames | Content |
|---|---|---|---|
| `2026-12-16_19-55-47_charging.trc` | 99.6 min | 3 039 564 | AC charging, SoC 63 → 100 %. ~1.4–1.6 kW (25–29 A) up to ~91 %, then ~0.7 kW (12.7 A), end of charge at 58.2 V |
| `2026-12-19_16-26-10_driving_1.trc` | 7.3 min | 370 400 | Drive of 2.6 km, up to 45 km/h, SoC 100 → 94 %, max. discharge −170 A (≈ 9 kW) |
| `2026-12-19_18-02-44_on_and_off.trc` | 14 s | 5 857 | Car on and parked, then switched off. Small, clean example of the power-off sequence |
| `2026-12-19_18-03-15_driving_2.trc` | 13.3 min | 692 540 | Power-on, drive of 5.2 km, up to 47 km/h, SoC 94 → 82 %, max. discharge −176 A, regen up to +63 A, power-off |

Ambient conditions: December, battery temperature 8–14 °C.

## File format

PCAN-View trace format version 1.1, written by `store_can()` in `src/main.cpp`:

```
;$FILEVERSION=1.1
       1)     2509.4 Rx 0012  8  00 00 00 00 00 04 00 00
 ^counter     ^time ms   ^ID ^DLC ^data bytes (hex)
```

- **Time** is in milliseconds since the ESP32 booted (`micros() / 1000`), not
  since the start of the trace. That's why the traces don't start at 0.
- **Timestamp overflow:** `micros()` is a 32-bit value and wraps after
  4 294 967.296 ms (≈ 71.6 min). The charging trace had one wrap. It has been
  **corrected** by adding 4 294 967.296 ms to all following timestamps. All
  other fields are unchanged. The firmware still has this issue; a fix would be
  to use the 64-bit `esp_timer_get_time()`.
- Only received frames (`Rx`), 11-bit IDs.

## Privacy

IDs **0x710 / 0x711 / 0x712** carry the VIN as ASCII (0x712 = WMI,
0x710 = VDS, 0x711 = VIS). The payload of **0x711** (serial part) has been set
to `00 00 00 00 00 00 00 00` in all files. Frames, DLC and timing are
unchanged. The manufacturer and model codes in 0x712 / 0x710 are kept.

## CAN IDs seen

Periods are medians. "Driving only" IDs are missing in the charging trace.

| ID | Period | DLC | In DBC | Notes |
|---|---|---|---|---|
| 0x012 | 10 ms | 8 | – | only byte 5 changes (0 / 4 / 6), correlates with pack voltage (U on/off) |
| 0x024 | 10 ms | 8 | – | driving only |
| 0x03C | 10 ms | 8 | – | bytes 0–1 look like counter/checksum |
| 0x050 | 10 ms | 8 | – | driving only |
| 0x05A | 10 ms | 8 | – | driving only |
| 0x05E | 10 ms | 8 | – | driving only |
| 0x060 | 10 ms | 8 | – | driving only, many distinct payloads |
| 0x1B0 | 100 ms | 8 | – | always 00 |
| 0x4E2 | 400 ms | 8 | – | driving only, `00 00 00 xx FF FF FF FF` |
| 0x580 | 100 ms | 8 | BMS_45V_Batt_V | current, voltage, SoC |
| 0x581 | 1 s | 8 | ECU_Odo | odometer, speed |
| 0x582 | 1 s | 8 | OBC_Remain | remaining charge time, see new signals |
| 0x584 | 100 ms | 8 | – | very rare (0–8 frames per trace) |
| 0x586 | 100 ms | 8 | – | see new signals |
| 0x587 | 100 ms | 8 | – | charging only, byte 0 = 0x23 / 0x3A |
| 0x589, 0x58A, 0x58B | 100 ms | 8 | – | byte 0 only, few states |
| 0x590 | 100 ms | 8 | – | constant |
| 0x591 | 100 ms | 8 | – | see new signals |
| 0x592 | 100 ms | 8 | – | only byte 7 changes |
| 0x593 | 100 ms | 8 | BMS_12V_Batt_Voltage | see below |
| 0x594 | 100 ms | 8 | BMS_45V_Temp | battery temperatures |
| 0x595 | 100 ms | 8 | – | see new signals |
| 0x5C0 | 20 ms | 8 | – | all bytes change, no correlation with anything (encrypted / checksum?) |
| 0x703 | 100 ms | 1 | – | 0 / 1 |
| 0x710, 0x711, 0x712 | 100 ms | 6 / 8 / 3 | – | VIN (see Privacy) |
| 0x713 | 100 ms | 7 | Display | gear, range, ready, handbrake |
| 0x714 | 100 ms | 2 | Status0 | handbrake |
| 0x715 | 10 ms | 8 | – | constant `00 00 19 17 0A 0B 00 00` |

## Known signals (DBC): plausibility check

All signals in `Ami_Rocks-e.dbc` decode to plausible values:

- **ECU_Odo:** odometer and speed match the drives (2.6 km and 5.2 km).
- **BMS_45V_Batt_V:** current (negative = discharge), voltage and SoC are consistent with each other.
  After power-off the voltage drops from ~53 V to ~20 V within ~3 s (contactor open, capacitors discharging).
- **BMS_45V_Temp:** 8–14 °C, slowly rising while driving.
- **Display:** gear R/N/D while driving, 3 ("Null") when parked. `remaining_distance` is 0 while charging
  and jumps to 0 right after power-off.
- **OBC_Remain_Chargetime:** 65535 (`FF FF`) when not charging.
- **BMS_12V_Batt_Voltage (0x593 bytes 0–1, ×0.01):** reads 13.3–13.9 V, a realistic range for a
  12 V battery that is being charged by the DC/DC converter. But it doesn't behave like a regulated
  12 V supply: it follows the traction current and the pack voltage closely (r = 0.985 with the 0x580
  voltage while driving), and it's always ¼ of 0x593 bytes 3–4 (see below). Two possible
  explanations:
  1. The DC/DC is a fixed-ratio (unregulated 4:1) converter, so the 12 V system really runs at
     ¼ of the pack voltage. Then the DBC name is correct.
  2. The value is not the 12 V battery but ¼ of the pack voltage (e.g. one of 4 modules).

  A multimeter on the 12 V battery while driving and charging can decide this: with explanation 1 the
  12 V voltage moves between ~13.3 and ~13.9 V along with the pack voltage. (In the firmware this
  value was removed earlier as "incorrect".)

## New candidate signals

Found by correlating the raw bytes with the known signals (current, voltage,
SoC, speed). Byte order is little-endian (Intel) like the rest of the DBC.
**None of these is confirmed yet.**

### 0x582 bytes 2–3: energy in battery – high confidence

Rises exactly with SoC (r = 1.00) while charging and falls while driving.

| SoC | 63 % | 71 % | 79 % | 87 % | 94 % | 99 % |
|---|---|---|---|---|---|---|
| raw | 335 | 382 | 428 | 473 | 514 | 542 |

With a factor of 0.01 kWh this gives ≈ 5.5 kWh at 100 %, which matches the
Ami's battery capacity (5.5 kWh). Proposal:
`SG_ OBC_Batt_Energy : 16|16@1+ (0.01,0) [0|655.35] "kWh"`

### 0x586 byte 0 / 0x591 byte 0: allowed charge current – medium confidence

While charging both step down 68 → 38 → 27 → 13, and the actual charge current
follows the steps (it ends at 12.7 A when the value is 13). Probably the charge
current limit requested by the BMS, in A. 0x586 is 0 while driving. 0x591
byte 0 also changes while driving (0–67) and correlates with SoC there (r = −0.85),
so it may be a general current limit.

| Time | 0–2000 s | ~2200 s | ~3800 s | ~4300 s – end |
|---|---|---|---|---|
| 0x586 b0 | 68 | 38 | 27 | 13 |
| actual current | 25–29 A | 26–29 A | 24.7 A | 12.7 A |

### 0x595 byte 4: SoC-like value – medium confidence

Correlates with SoC with r = 0.99 (charging: 140 → 201 for SoC 63 → 100 %,
driving: 191 → 172 for SoC 94 → 82 %). It moves at roughly 2× the SoC, but
with an offset, so it's not simply SoC × 2. Maybe a raw/internal SoC.

### 0x595 bytes 0–1 and 2–3: pack voltages – medium confidence

Both are voltages with a factor of 0.01 V and match the pack voltage of 0x580
closely (when the pack is on, > 40 V):

| | charging: mean / std of difference to 0x580 | driving: mean / std |
|---|---|---|
| 0x595 bytes 0–1 | +0.01 V / 0.26 V | +0.02 V / 0.19 V |
| 0x595 bytes 2–3 | −0.00 V / 0.25 V | +0.01 V / 0.02 V |

Bytes 2–3 also drop down to ~18 V after power-off, like 0x580. They're
probably the same voltage measured at different points (e.g. battery side and
contactor/load side), or by different devices.

### 0x593 bytes 3–4: same value × 4 – high confidence for the relation

5332–5424 raw while driving, i.e. 53.3–54.2 V with a factor of 0.01. The raw
value is **always 4 × bytes 0–1 or 4 × bytes 0–1 + 4** (charging: 35 917 × +0,
17 764 × +4, 31 × +8; driving: 2 734 × +0, 3 145 × +4). It always moves in steps of 4,
so it comes from the same measurement as bytes 0–1 and is not an independent
signal. It's probably the DC/DC input voltage (pack side) calculated from the
12 V side, or the other way round.

Compared with the 0x580 pack voltage it matches while charging (mean +0.06 V)
but reads on average 2.3 V higher while driving.

## Next steps

- Add the high-confidence signals to the DBC / SYM.
- Measure the 12 V battery with a multimeter while driving and charging, to decide what 0x593 bytes 0–1 is.
- Record a trace with more variation (e.g. empty battery) to confirm the candidate signals.
