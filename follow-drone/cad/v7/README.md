# Follow drone revision 7: whole drone with wiring

A redesign of the printed parts, the layout and the wiring as one set. The frame, motors and electronics stay the same. **Not built yet.** The rear bay and side covers are closed angular panels in the style of GPS holder E1, with narrow slits for air. The front end (Pi mount, camera and radar nose, and the cover over the Pi) is a placeholder until a front body is chosen.

## Files to open

| File | What it is |
|---|---|
| [`Follow Drone rev 7 drawings.pdf`](Follow%20Drone%20rev%207%20drawings.pdf) | Eight A3 sheets: wiring diagram, pin tables, wire routes and lengths, rear bay tub, side cover, arm wire clip, mast clip, GPS holder E1 |
| [`stl/`](stl/) | The parts that stay, in the position they print in |
| [`BRIEF.md`](BRIEF.md) | The shared rules: style, clearances, where each wire may run |

## What the model says

| Check | Result |
|---|---|
| Pairs of neighbouring parts tested for collisions | 721: screws in their threads and plugs in their sockets share volume, and the Pi's power cable crosses the placeholder Pi mount . Counted before the A3 body and the plugs under the AI HAT; to be redone with the final body |
| Closest new part to a propeller | 8.4 mm (cover over the Pi, provisional). Parts that stay: 17 mm |
| Closest wire to a propeller | 14.0 mm |
| Weight ready to fly | about 1317 g with the A3 Shard sample as front body. Rev 6 was 1212 g |
| Balance point | 18 mm ahead of the centre of the four motors. Rev 6: 13 mm |

Estimates to measure before printing: thickness of the converter and receiver boards, wire diameters, camera lens size and the radar's plug position. The weight uses published, sliced and typical values, not a scale.

## Scripts

Set `V7_OUT` to a folder that holds `parts/hat.step` (the cover over the Pi, designed separately) and `V7_CACHE` to any scratch folder.

| Command | What it does |
|---|---|
| `python3 kit.py` | Rebuilds the cached kept hardware. Run it after a change to `base.py` |
| `python3 assemble.py step OUTDIR` | Whole-drone STEP and `wires.json` (the centre line of every wire) |
| `python3 check.py i n` | Collision check, share `i` of `n` |
| `python3 export_parts.py OUTDIR` | STEP and STL of each printed part |
| `python3 make_drawings.py OUTDIR [sheets]` | The drawings, as PDF and DXF |
| `python3 massprops.py` | Weight and balance point |
| `python3 magnetics.py` | Estimate of the field the battery wiring makes at the compass. It explains only about a third of what the flight logs show |

`base.py` is the kept hardware; `nose.py`, `bay.py` and `harness.py` are the new parts and wires; `drawings.py` and `dwg_*.py` make the drawings.
