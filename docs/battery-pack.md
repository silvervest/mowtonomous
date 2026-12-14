# 7S4P robot drive pack

28 recycled 18650 cells in a 4 × 7 block. Each column of 4 is one parallel group (G1–G7). The columns alternate orientation, so every series link is a short nickel ladder between neighbouring columns, on the top face and the bottom face in turn. The BMS sense taps sit at each link, all along one long edge.

| | |
|---|---|
| Full | 29.4 V (4.20 V/cell) |
| Nominal | 25.9 V (3.7 V/cell) |
| BMS cutoff | 20.3 V (2.9 V/cell) |
| Block size | ~140 × 80 × 70 mm in 20 mm-pitch holders |
| Mass | ~1.3 kg (28 cells at ~45 g) |
| BMS | DALY smart BMS, Li-ion 7S 24 V 40 A, common port, RS485 + CAN (see [BOM](../BOM.md)) |

## Layout

![Top face: G1, G3, G5, G7 positive-up; ladders join G1–G2, G3–G4, G5–G6; G7 alone is B+](img/pack-top.png)

**Top face.** Odd groups positive-up. Ladders join G1–G2, G3–G4 and G5–G6. G7 on its own is pack **B+**.

![Bottom face seen through from above: ladders join G2–G3, G4–G5, G6–G7; G1 alone is B−](img/pack-bottom.png)

**Bottom face, seen through from above.** It isn't flipped, so the columns stay in the same place as in the top view. Ladders join G2–G3, G4–G5 and G6–G7. G1 on its own is pack **B−**.

## Wiring

![Schematic: seven 4P groups in series, sense wires B0–B7 to the BMS, B+ through a 30 A fuse to P+, B− into the BMS, P− out to loads and charger](img/pack-schematic.png)

The BMS is common-port and switches the negative side. Loads and charger both connect between **P+** (after the fuse) and **P−**, so regen from the wheels flows back into the pack. Use 12 AWG silicone wire for the main leads; the sense wires are the Daly harness.

## Before welding

### Sort the cells

1. Capacity-test every cell. Discard any whose internal resistance is far above the rest.
2. **Self-discharge test:** charge, rest 2–4 weeks, re-measure. Reject any that dropped noticeably more than the others, roughly more than 0.05 V. A leaky cell is what passive balancing (100 mA on this BMS) can't hide for long.
3. **Deal the cells into groups like a snake draft:** sort by capacity, high to low. Deal cells 1–7 into G1→G7, cells 8–14 into G7→G1, and so on. Aim for group totals within about 1%.
4. Bring every cell to the same voltage (within ~0.05 V) before welding them in parallel, so no large currents flow between them.

### Prepare

- Re-wrap any cell with a nicked or loose wrap. Put a fish-paper insulator ring on every positive end; the can is negative right up to the edge of the button.
- Use snap-together 18650 holders at 20 mm pitch. They stop wraps rubbing through and leave air gaps.
- Use **pure nickel**, not nickel-plated steel: 0.2 × 10 mm, or two layers of 0.15 mm. Each ladder bridge carries about a quarter of the pack current.

## Welding and hookup

1. Load the holders: G1, G3, G5, G7 positive-up; G2, G4, G6 negative-up. Check with a meter that each column's top reads the same sign all the way down.
2. Weld the **top** ladders: G1–G2, G3–G4, G5–G6, and the single G7 strip. Test the weld settings on a scrap cell first.
3. Flip the block over its long edge. Weld the **bottom** ladders: G2–G3, G4–G5, G6–G7, and the single G1 strip.
4. Weld or solder the main leads to the **middle** of the G7 (B+) and G1 (B−) strips, with a doubled strip there, so no strip end carries the full current. Solder to the nickel, never to a cell.
5. Fit the NTC between cells near the middle of the block.
6. Attach the sense wires to the tap points along the BMS edge: the first wire (usually black) to **B0 = B−**, then B1…B7 in order. Check the wire order against the label on the Daly harness.
7. **Before plugging the harness into the BMS:** measure each pin to B0. Each step should add one group voltage, about 3.7 V per step at storage charge. A skip or a reversal means a tap is on the wrong strip.
8. Connect the BMS **B−** lead to pack negative first, then plug in the sense harness. That's Daly's usual order; follow the manual if it differs.
9. Loads and charger go on P+ (after the 30 A fuse) and P−. Wrap the pack in fish paper and heat-shrink, leaving the BMS reachable.

> **Once the first ladders are welded, adjacent columns are at different voltages.** A strip, tool or watch strap laid across the wrong pair is a dead short with no BMS in the way. Keep strip offcuts away, cover a finished face with fish paper while working on the other side, and wear eye protection.

## BMS settings

| Setting | Value |
|---|---|
| Chemistry / cells | Li-ion, 7S |
| Cell overvoltage | 4.20 V (4.10 V if the wheel boards' overvoltage margin turns out tight) |
| Cell undervoltage | 2.9 V |
| Balance start | ~4.00 V |
| Balance trigger difference | 10–20 mV |
| Cell-difference alarm | 50 mV |

Passive balancing only runs near the top of charge, so let the charger finish and sit for a while rather than unplugging the moment it reads full.

## Other shapes

The same rule works for any shape: alternate each group's orientation and link neighbouring groups on alternate faces. For example, 2 × 14 (each group two cells across, two deep) if the chassis wants a long thin pack.

## Regenerating the diagrams

The diagrams are generated by [`img/pack_diagrams.py`](img/pack_diagrams.py), which writes the SVGs. Its docstring has the headless-browser command that renders the PNGs.
