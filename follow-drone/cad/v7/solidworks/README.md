# Native SolidWorks parts

The printed parts are designed in CadQuery. `rec.py` records how each one is put together, `em.py` rewrites that as sketches, extrusions, combines and body copies, and replays them to check that the result is the same solid. `SwBuild.cs` draws those steps in SolidWorks and checks every body against the expected volume and box.

- `recipes/*.txt`: one recipe per part (mm, part axes x forward, y left, z up, the same as in the whole-drone STEP's "5 Printed parts").
- `places.txt`: where each part sits in that sub-assembly, and which imported part it replaces.
- Build: `csc /platform:x64 /r:SolidWorks.Interop.sldworks.dll /r:SolidWorks.Interop.swconst.dll SwBuild.cs` (DLLs from SolidWorks' `api\redist`, copied next to the exe).
- Run with SolidWorks open: `SwBuild part "recipes\Rear bay tub.txt" "C:\...\Rear bay tub.SLDPRT"`.

Recipes are made with `python make_recipes.py OUTDIR SHARD_SOURCE_DIR`.

Built on SolidWorks 2027 on 1 January 2027: all nine parts match in volume and box. The cover took 8 minutes, the base 2, the others under a minute each. Two hand edits are in the files: the two clip recipes have the 0.001 mm near misses at the tie groove snapped to exact values (SolidWorks refuses to combine them otherwise; `make_recipes.py` will write the near misses again), and the colour lines in `SwBuild.cs` worked from a separate helper but have not been run from there.

The three front body recipes are rev H (camera upside down, 2 January 2027). They replay correctly in CadQuery but have not been built in SolidWorks yet; the version built on 1 January was rev F, in commit 23f6086. The two small ridges that grip the camera board are drawn with flat faces here.
