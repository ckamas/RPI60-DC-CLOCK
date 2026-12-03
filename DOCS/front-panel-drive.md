# Front panel drive levels: why segments drop out, and what to change

The True Time 60-DC front panel (board 86-43, see `ModifiedSchematic.jpg`) was
designed to be driven by 5 V logic. In this project it is driven by a 52Pi
EP-0028 "Infinity Cascade" board (four 74HC595s) at **3.3 V**. That starves
two circuits on the panel, which is the likely cause of segments that fail to
light.

These figures are worked out from the schematic and the datasheets in this
folder (`dm8880.pdf`). **None of them has been measured on the hardware yet:**
see [Measure first](#measure-first).

## 1. Segment current: R22 and R23

**How it's wired:** the Blanking line (ribbon pin 3, shift-register bit 8)
drives **Q11**, a 2N3904 wired as an emitter follower (collector at +5 V).
Q11's emitter feeds the PROGRAM pin (pin 3) of both DM8880 decoders:

| Resistor | Value | Feeds |
|---|---|---|
| R22 | 2.2 kΩ | U2 PROGRAM pin: left digit of each pair |
| R23 | 2.2 kΩ | U1 PROGRAM pin: right digit of each pair |

The current into the PROGRAM pin sets every segment's current.

**The arithmetic:**
- The DM8880 datasheet's programming points (2.2 kΩ → 1.5 mA, 3.4 kΩ →
  1.0 mA, 7.03 kΩ → 0.5 mA, from Vcc = 5 V) imply the PROGRAM pin sits about
  1.6 V below the top of the resistor. So 2.2 kΩ from 5 V gives 1.5 mA per
  segment, the chip's top rating. *(Estimate, read off the datasheet curve.)*
- With 3.3 V logic, Q11's emitter only reaches about 2.6 V (3.3 V minus one
  Vbe). That gives about (2.6 − 1.6) / 2.2 kΩ ≈ **0.45 mA per segment,
  roughly a third of the design value.**
- The display is multiplexed across three digit pairs, so each pair is lit
  only about a third of the time. That makes the low peak current matter more.

**Change:**

| Part | Now | Change to | Approx. segment current |
|---|---|---|---|
| R22, R23 | 2.2 kΩ | **1 kΩ** | ~1.0 mA |
| or: R22, R23 | 2.2 kΩ | 680 Ω | ~1.4 mA |

Don't go below 680 Ω: 1.5 mA is the DM8880's top rated output current.

## 2. Anode drive: R10, R14, R18 (68 kΩ → 33 kΩ)

**Change:** replace the 68 kΩ series resistors **R10, R14 and R18** with
**33 kΩ**. That raises each anode transistor's base drive from ≈ 9 µA to
≈ 50 µA at 3.3 V logic. The calculation follows the table.

| Display line | Series resistor (68 kΩ → 33 kΩ) | Base-to-ground resistor (22 kΩ, unchanged) | Transistor |
|---|---|---|---|
| SEC | R18 | R19 | Q9 |
| MIN | R14 | R15 | Q7 |
| HR | R10 | R11 | Q5 |

The reference designators are read from a hard-to-read scan, so **check each
part's value on the board before swapping**. R2 and R6 drive the 100-Day and
Day digits, which the Pi doesn't use, so leave them alone.

**How it's wired:** each anode line drives an MPSA43 (NPN) through a
**68 kΩ** series resistor, with a **22 kΩ** resistor from base to ground. The
MPSA43 pulls the base of a 2N4889 high-voltage PNP through a 430 kΩ resistor,
which switches the digit pair's anode onto the +160 V supply.

**The arithmetic, with a 3.3 V logic high:**
- Current through the 68 kΩ: (3.3 − 0.65) / 68 kΩ ≈ 39 µA
- Lost in the 22 kΩ: 0.65 / 22 kΩ ≈ 30 µA
- Left for the base: **≈ 9 µA**
- The MPSA43 needs ≈ 0.37 mA of collector current (160 V through 430 kΩ).
  The datasheet's minimum gain at low current is 25, so 9 µA × 25 ≈ 0.23 mA
  isn't enough to turn it fully on. The anode may then not get its full
  voltage.
- At 5 V, the base gets ≈ 34 µA, plenty.

**With 33 kΩ at 3.3 V:**
- Current through the 33 kΩ: (3.3 − 0.65) / 33 kΩ ≈ 80 µA
- Lost in the 22 kΩ: ≈ 30 µA (unchanged)
- Left for the base: **≈ 50 µA**, so 50 µA × 25 ≈ 1.25 mA of collector
  capability, more than 3× the 0.37 mA needed.

## Alternative: fix the drive level instead of the resistors

Put a **74HCT245 or 74HCT541 buffer powered from the panel's +5 V** between the
595 board and the ribbon cable. Every line then gets a full 5 V swing. That
restores both circuits to their original design without changing any
front-panel parts, so this is the recommended fix.

Use an **HCT** part specifically: its inputs accept 3.3 V logic levels. A plain
HC part powered at 5 V needs about 3.5 V for a reliable logic high, and the Pi
can't provide that.

## Measure first

Before changing anything, with the clock running:

1. **Q11's emitter voltage.** About 2.6 V confirms the segment-current problem
   (section 1). The Blanking bit is on about 90 % of the time, so a meter
   reads close to the peak value.
2. **The voltage across each anode transistor (Q5, Q7, Q9), collector to
   emitter, while its digit pair is lit.** Well above about 1 V means it isn't
   fully on, and the anode drive (section 2) is a problem too.
3. **Whether the same segments always drop out.** If so, a weak tube segment
   or a dead DM8880 output is also possible, and no resistor change will fix
   that.

## Related

- The U3 (4042) aux latch's data inputs sit behind 33 kΩ / 1 nF filters
  (R28–R31, C1–C4). `code/clock.c` gives them 300 µs to settle before
  latching (`AUX_SETTLE_US`). Without that, fast SPI writes latch the wrong
  flags and the display sticks at " .0 .0 .0".
