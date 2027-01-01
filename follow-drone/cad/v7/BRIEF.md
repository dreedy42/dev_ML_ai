# Follow drone rev 7: brief for the parallel designers

David wants the whole drone's printed parts and wiring redone as ONE coherent, good-looking, ANGULAR design in the style of the GPS holder E1
(picture: `/mnt/project-files/GPS bracket/two screws/GPS holder two screws.png`; look at it first), with every wire having a planned place.
He keeps the frame (iFlight Chimera7 ECO), motors, electronics, and E1. Another thread draws the hat over the Pi. Flying weight is 1.21 kg;
all new parts together (nose, bay, covers, clips, without the hat) should stay under about 55 g, and the old nose they replace weighed 21 g.

## Frame of reference and tools
Axes x forward, y left, z up, mm. `cad/v7/base.py` = everything that is kept, with constants (`FC_PORTS`, `ESC_CONN`, `ESC_POWER`, `GPS_POS`, `E1_GEO`); `cad/model.py` (as `M`)
has the frame constants (`M.POSTS`, `M.Z_DECK`=12, `M.Z_TOP`=32, `M.Z_ROOF`=34, `M.STACK_X`, `M.PI_*`, `M.pw_real(x,y)` Pi-board to drone coordinates).
`cad/v7/kit.py` = checks: `load()` (cached hardware), `report(name, shape, B, allow, printed)`, `clashes`, `gaps`, `prop_gap`, `printable`, `mass`, `view` (picture). Read both files first.
Import base before gps_twin / nose_opts (it sets sys.path). Do NOT edit base.py, kit.py, model.py or other people's files; report errors in them.

## Design language (from E1)
- Flat facets only, crisp edges. Outlines are trapezoids, triangles and chamfered polygons; corners cut at 30, 45 or 60 degrees. No round outlines, no organic shapes.
- Outer walls and faces lean 21 degrees where they can (E1's lean). Outer edges get a 1.0 to 1.5 mm chamfer where it prints.
- Openings are triangles or trapezoids with 1.5 to 3 mm corner radii (strength). Where legs meet, a gusset.
- Screw pads are chamfered polygons, head recesses round. One printed colour (orange). Material ASA, 0.4 mm nozzle: walls 1.6 mm min for covers, 3 mm where loaded.
- Every part prints without supports, nothing starts in mid-air (`printable` shows no island; an overhang only as a bridge under 12 mm).
- Clearances: 0.3 mm to frame parts that it fits against, at least 1.5 mm to electronics it does not hold, at least 8 mm to propellers.
- No steel or loose parts near the GPS mast (x < -105, z > 34). Nothing may rattle: the gyro picks it up. Every snap also has a zip-tie groove (2.5 mm tie: slot 3.2 x 1.6).

## Wire lanes (fixed: parts must leave them open, wires must stay inside them)
| Lane | What | Where |
|---|---|---|
| P1 | battery pair 12 AWG (3.9 mm each), twisted, ESC rear tabs to XT60 | centre, |y| < 6, z 13..24 for x -20..-55, then down to z 6..18 for x -57..-115 |
| P2 | motor wires, 3 x 18 AWG (2.2 mm each) per arm | along the arm's top face, enter the body between the arm root and the ESC edge at z 12..20, x -14..-4 (rear arms) and x 11..23 (front arms), y 21..32 |
| P3 | converter output, white USB-C cable (4 mm round) | RIGHT side: leaves the rear bay at x -62..-54, y < -14, z 14..30; runs forward just under the top plate's right edge (y -24..-29, z 24..31); out through the window of the right side cover at x -6, up outside the A3 Shard cover, and in through its hole to the Pi's USB-C (x 15.5, y -29, z 53), straight plug |
| S1 | serial link FC UART1 to Pi header pins 6, 8, 10 (3 x 28 AWG) and radar | LEFT side: from the FC's rear edge round the left at z 25..30, y 19..26; up the left edge at x 14..24, y 29..34, to the header (y 25, z 54 to 67) |
| S2 | GPS lead (6 x 28 AWG bundle, 3 mm) | LEFT: FC rear edge (GPS socket), back through the rear bay high on the left (y 9..15, z 24..31), out at x -110, up E1's left leg front face to the GPS |
| S3 | receiver lead (4 wires) | FC rear edge to the receiver in the rear bay, left |
| S4 | camera ribbon, 16 mm wide, 0.3 thick, flat | from the camera's connector (bottom of the board) back under the nose face, up through the deck opening in front of the Pi, over the Ethernet jack (y -27..-4), to the Pi's camera socket (x ~55, y -16) |
Power on the right and in the centre, signals on the left, so they do not run side by side.

## Fixed interfaces
- Hat and nose share four deck screws: (46.1, +/-9.9) and (80.6, +/-18.0) into standoffs; deck underside 36 on 2 mm bosses, top 39; keep a flat of 5 mm radius round each screw at z 39 (the hat's feet stand there).
- Pi stands on 11 mm nylon standoffs at `M.pw_real` of `M.PI_HOLES` (four M2.5 holes, 2.7 mm, in the deck). Under the Pi stay below z 47.5.
- Rear bay floor has M3 holes at x -88 +/-15.25, y +/-15.25 (3.2 mm, bottom plate z 0..3; at most 2 mm may stick out below z 0) and kit panel holes at (-93.4, -63.0; y +/-13.5) in the floor and (same x, y +/-15.6) in the top plate.
- Converter Matek BEC12S-PRO 35 x 24 x 5.5 mm; receiver XR1 20 x 13 x 4 mm with a T antenna (64 mm across, thin coax ~100 mm); capacitor 470 uF 10 dia x 20 long lying behind the ESC between the battery wires.

## Rules for the work
- Your own file only, importable, with `parts()` returning `[dict(name, shape (placed on the drone, cq.Shape), print (same solid turned as it prints, z up), rgb, qty)]`, plus `hardware()` returning
  `[(name, shape, rgb)]` for screws, nuts, and bought parts you place. Constants at the top. A `__main__` that runs `report` on everything and prints one line per check.
- Four designers share 4 cores: one process at a time, no background jobs, runs under about a minute. No git, no messages, no writes under /mnt/project-files, no sub-agents.
- LOOK at pictures of your part (kit.view, then Read the PNG) from at least three sides before finishing. It has to look designed, not just pass.
- State numbers you did not measure as estimates. Final reply under 250 words: file, parts and grams, checks (numbers), what is estimated, any conflict with the brief.
Scratch files go in /home/user/w/<your name>/.

## Radar wiring (decided)
Radar end: JST ZH 1.5 mm 4-pin. Pi end: female Dupont on the Pi's own pins, in the gap under the AI HAT (David's photos, 31 Dec). The Pi is powered through USB-C, so header 5 V pins are free outputs.
5 V pin 4; GND pin 30; radar TX to pin 33 (GPIO13, RXD4); radar RX to pin 32 (GPIO12, TXD4), `dtoverlay=uart4-pi5`, 256000 baud. Pin 34 stays empty. The flight controller keeps pins 6, 8, 10.
Dupont ends go in shared housings (2x5 over pins 1-10, 2x3 over pins 19-24) and need something that holds them down.
