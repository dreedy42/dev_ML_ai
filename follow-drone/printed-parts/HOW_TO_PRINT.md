# How to use the 3D printer

Sovol SV08 MAX · OrcaSlicer on the PC · Mainsail in the browser

## Quick facts

| | |
|---|---|
| Printer | Sovol SV08 MAX, about 500 × 500 × 500 mm build volume, 0.4 mm nozzle |
| Printer's address | `192.168.5.126` (on 23 December). Open **http://192.168.5.126** in a browser to get Mainsail, the printer's control page. The router can hand the printer a new address; if the page doesn't open, look it up in the network settings on the printer's screen |
| Slicer | OrcaSlicer on the PC (turns an STL into G-code the printer can run) |
| Filament we use | ASA for parts that fly, PLA for quick fit tests |
| Filament path | spool → filament buffer (the box the tube runs through) → PTFE tube → print head |
| Real print time | the slicer's estimate + about 5–10 min for the start routine |

## Printing a part, start to finish

1. **Get the STL.** Each of our parts lives in `Desktop\Follow Drone\2 Printed parts\<part name>\`.
2. **Open OrcaSlicer** and check the three boxes at the top left:
   - Printer: `Sovol SV08 MAX 0.4 nozzle`
   - Filament: `Generic PLA @Sovol SV08 MAX` for PLA, our `ASA 255 David` for ASA (temperatures below)
   - Process: `0.20mm Standard @Sovol SV08 MAX` for PLA, our `4F bridge fix` for the nose in ASA (settings below)
3. **Import the part:** press **Ctrl+I**, or drag the STL onto the plate.
4. **Orientation:** the biggest flat face goes down on the plate. If it's lying wrong, use **Lay on face** (press **F**, then click the face that should touch the bed). Parts I design come in already oriented.
5. **More than one part?** Import them all and press **A** to arrange. They print as one job. Never queue a second job behind the first: the nozzle would hit the part that's still on the bed.
6. **Click "Slice plate"** (top right) and look at the preview:
   - A warning at the bottom right (for example *floating regions*) means part of the print has nothing under it. Fix that before printing (see *Supports*).
   - The panel on the right shows the time and the grams of filament.
7. **Click "Export G-code file"** and save it next to the STL. Name it after the part and the filament, for example `<part> PLA 210C.gcode` or `<part> ASA.gcode`.
8. **Send it to the printer.** Open **http://192.168.5.126** → **G-Code Files** → upload (cloud-arrow button), or drag the `.gcode` file onto the page.
9. **Run the checklist below**, then click the file → **Print**.
10. **Watch the first layer** (see *What happens when you press Print*).
11. **When it's done:** let the bed cool for a few minutes. Lift the steel sheet off the bed and flex it so the part pops off. Don't pry parts off with metal tools; that scratches the sheet.

## Before every print

- [ ] The bed is empty, with no old part, purge blob or tool on it
- [ ] The steel sheet is clean and sitting flat (no fingerprints, no grease)
- [ ] Filament is loaded and the spool has enough left for the part (grams in the slicer)
- [ ] The filament runs freely: no kink in the tube, and the spool turns easily

## What happens when you press Print

The start routine is automatic and takes about **5–7 minutes** before any plastic comes out. The temperatures here are for PLA; ASA runs hotter (see its settings below), and its bed takes longer to heat.

1. The bed heats to 60 °C.
2. The nozzle heats, gets wiped clean at the edge of the bed, and drops to **130 °C**. Sitting at 130 °C for a few minutes is normal: it keeps the nozzle from oozing while the printer measures.
3. The printer levels the gantry, sets the nozzle height and maps the bed.
4. The nozzle heats to **215 °C** and the first layer starts.

**First layer:** it should come out as flat, slightly squished lines that stick everywhere. If lines are round and don't stick, curl up, or get dragged around, cancel and see *Troubleshooting*.

## Our settings (PLA)

| Setting | Value | Where in OrcaSlicer |
|---|---|---|
| Nozzle | 215 °C first layer, 210 °C after | Filament → edit (pencil icon) |
| Bed | 60 °C (High Temp Plate, first layer and rest) | Filament → edit |
| Layer height | 0.20 mm | Process: 0.20mm Standard |
| Walls | 4 | Process → Strength → Wall loops |
| Infill | 30 %, Cubic | Process → Strength → Sparse infill |
| Supports | Off unless needed | Process → Support |

**Save these once.** In OrcaSlicer, a `*` in front of a preset name means it has unsaved changes. Click the save icon next to **Filament** and next to **Process** and give each a name (for example `PLA 215-210 David` and `0.20 4 walls 30%`). After that, just pick them from the lists.

## Our settings (ASA)

ASA is what the parts on the drone are printed in. It is tougher than PLA and doesn't go soft in the sun, but it shrinks as it cools, so it needs a hot bed, little fan and a slow cool-down. These are the settings of the two parts printed on 23 December.

| Setting | Nose option 4G | GPS bracket D3 |
|---|---|---|
| Nozzle | 260 °C first layer, 255 °C after | 260 °C |
| Bed | 95 °C | 95 °C |
| Layer height | 0.16 mm (first layer 0.25 mm) | 0.16 mm (first layer 0.20 mm) |
| Walls | 4 | 5 |
| Infill | 30 %, Cubic | 100 % |
| Brim | Auto | 5 mm |
| Supports | Only under the radar's lip: type *normal (manual)*, painted on | Off |
| Part-cooling fan | 10 to 60 % | 15 % at most, 80 % on bridges |
| Bridge speed | 25 mm/s | 25 mm/s |
| Slicer's estimate | 1 h 19 min, 20.6 g | 38 min, 8.1 g |

- **Keep the door closed** for the whole print, and air the room: ASA smells and its fumes are not good to breathe.
- **Let the part cool on the bed** with the door closed before you take it off. Pulled off hot, it can warp or crack.

## Supports: when you need them

- **The printer can't print in mid-air.** If any part of the model starts with nothing underneath it, OrcaSlicer warns *floating regions*. Either turn the part over or turn supports on.
- **Steep overhangs:** surfaces sloping more than about 45° from vertical start to droop.
- **Bridges are fine without support.** A bridge is a flat span across a gap that's held at both ends (for example the top of a window). Spans up to about 40 mm come out fine, maybe with slight sag underneath.
- **To turn supports on:** Process → **Support** → *Enable support*, type *tree (auto)*. Tick *On build plate only* when the overhangs only need holding up from the bed. That keeps support out of holes and slots, where it's hard to pull out.
- **The parts I design are checked layer by layer to print without supports.** Leave supports off for them. The one exception is nose option 4G in ASA, which gets a little support under the radar's lip.

## Filament: load, unload, change

The printer has buttons (macros) for this in Mainsail (**Macros** panel). You can also type the name into the **Console**. Both macros heat the nozzle by themselves.

- **Unload:** `UNLOAD_FILAMENT`. It heats the nozzle, pushes a little, then pulls the filament back through the buffer. Then pull the rest out by hand.
- **Load:**
  1. Cut the filament end at an angle so it's clean and pointed.
  2. Push it into the buffer and on through the tube until the print head grabs it.
  3. Run `LOAD_FILAMENT`. It pushes about 75 mm through, and plastic should come out of the nozzle in the new colour.
- **Change colour mid-print:** **Pause** → `UNLOAD_FILAMENT` → swap the spool → `LOAD_FILAMENT` → **Resume**.
- **Running out:** there's a filament sensor on the buffer. If the spool runs out, the console says *filament exhausted!*. Load more and resume.

## Troubleshooting

| Problem | What to do |
|---|---|
| Nothing comes out of the nozzle, or the extruder clicks (a clog) | 1. `UNLOAD_FILAMENT` and look at the tip: a fat blob or a burnt end means the nozzle is partly blocked. 2. Check the whole tube from the spool to the head for a kink or a snapped piece inside it. This is where it jammed before. 3. Cut the end clean and run `LOAD_FILAMENT`. 4. Still nothing: run `LOAD_FILAMENT` again, and push the filament gently by hand while it runs. |
| First layer doesn't stick, or corners lift | Wash the steel sheet with warm water and dish soap, then dry it; fingerprints are the usual cause. Make sure the sheet sits flat on its magnet. For parts with small feet or sharp corners, add a brim: Process → **Others** → Brim type → *Outer brim only*. |
| Thin hairs (strings) between parts | Normal in small amounts; pick them off. Lots of strings usually means the filament has taken on moisture: dry it or use a fresh spool. |
| Print turns into a tangle ("spaghetti") | Click **Cancel** in Mainsail right away, clear the bed, and check the first-layer advice above. |
| Mainsail says *Connection failed* but the printer is still moving | The Wi-Fi link to the printer is weak. Refresh the page. The print carries on regardless, because the printer runs the file from its own storage. |
| An ASA part lifts at the corners or splits between layers | Check that the door was closed and the bed at 95 °C, use a brim, and turn the fan down. |
| Nozzle sits at 130 °C for minutes after pressing Print | Normal: that's the start routine measuring the bed. |
| Must stop *now* (crash, smoke, nozzle digging in) | The red **Emergency stop** at the top of Mainsail cuts everything. Afterwards, press **Firmware Restart** before the printer will move again. For anything less urgent, use **Cancel**. |

## Safety

- The nozzle runs at up to 260 °C and the bed at up to 95 °C. Don't touch either until it has cooled.
- Keep hands out while the head is moving. It moves fast.
- Stay nearby for the first few minutes of every print, and check on long prints now and then.
- Never start a print with something still on the bed.

## Getting Claude to do it

You can say things like *"slice the GPS bracket and put it on the printer"*. I slice it in OrcaSlicer on your PC, check the settings and upload it over the network. I start a print only when you've said the bed is clear, because the printer has no camera for me to check it with.
