# Perfboard mounting fit test

![Fit test preview](../../models/blender/balance_robot_perfboard_fit_test_preview.png)

This separate, minimal open frame tests four press-fit mounting pins before adding mounts to the chassis. The test frame remains available separately; the mounts are now also integrated into the [main chassis middle layer](06-middle-layer-circuit-mounts.md).

| Feature | Dimension |
|---|---|
| Hole centres, width × length | 45.8 × 65.8 mm |
| Actual board holes (provided) | 2 mm diameter |
| Frame rails | 4 mm wide × 2 mm thick |
| Spacer shoulders | 6 mm diameter |
| Board clearance above frame top | 7 mm |
| Board seating plane above print bed | 9 mm |
| Pins above seating plane | 3 mm, including 0.5 mm tapered tips |
| Overall footprint | 51.8 × 71.8 mm |
| Overall height | 12 mm |

The hole dimensions are interpreted as centre-to-centre spacing. Board thickness was not supplied: pins have no retaining lip and may protrude above the board. The fit is held by friction.

## Print and check

The user confirmed on 16 October 2026 that the [2.0 mm pin test print](../../models/stl/balance_robot_perfboard_fit_test_2p0mm.stl) fitted perfectly. Use **2.0 mm nominal pin diameter** for future mounts for this perfboard, with **45.8 × 65.8 mm centre spacing** and **7 mm spacers above the mounting surface**. Preserve the tested 3 mm pin height and 0.5 mm tapered tips. Printer settings and filament were not recorded.

The [1.9 mm](../../models/stl/balance_robot_perfboard_fit_test_1p9mm.stl) and [2.1 mm](../../models/stl/balance_robot_perfboard_fit_test_2p1mm.stl) variants remain available if a different printer or material requires another fit test; neither was reported as tested.

Import STL units as millimetres, print at 100% scale with the flat frame on the bed and pins upward. No supports are needed. A 0.15–0.20 mm layer height is a reasonable starting point; use the same material and settings intended for the chassis mounts.

Check all four holes align before gently pressing the unpowered board onto the shoulders. Stop if the board bends or the pins require excessive force. Check underside component and solder clearance, and record the best pin diameter before transferring the mounts to the chassis.

The editable [Blender scene](../../models/blender/balance_robot_perfboard_fit_test.blend) contains the successful nominal version. [The generation script](../../models/scripts/balance_robot_perfboard_fit_test.py) reproduces all three STLs and checks their meshes are closed. The 2.0 mm version is physically fit-tested; the mounts have now been transferred to the [main chassis](06-middle-layer-circuit-mounts.md), whose integrated fit still needs physical verification.
