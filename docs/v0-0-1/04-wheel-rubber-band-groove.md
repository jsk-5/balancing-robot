# Wheel rubber-band groove

![Grooved wheel](../../models/blender/balance_robot_wheel_grooved_6mm_preview.png)

The separate wheel variant preserves the main chassis model's 100 mm wheel diameter, D-shaft bore and calibrated M4 hub fittings. The original chassis scene and wheel export remain available unchanged.

- Printable model: [grooved wheel STL](../../models/stl/balance_robot_wheel_grooved_6mm.stl), in millimetres.
- Editable model: [Blender source](../../models/blender/balance_robot_wheel_grooved_6mm.blend).
- Rebuild using Blender in background mode with `models/scripts/balance_robot_grooved_wheel.py`.

The original tread was 5.01 mm wide. The new rim is 7.2 mm wide, centred on the original tread, with a 6.2 mm wide circumferential groove and 0.5 mm retaining lips on each side. The groove is 0.8 mm deep (98.4 mm nominal root diameter), so a nominal 1 mm thick band stands 0.2 mm above the lips and gives an approximately 100.4 mm fitted outside diameter before stretch/compression. The existing 128-sided circumference is retained.

The 0.2 mm total width allowance is an initial printing clearance, not a verified physical fit. Band circumference/stretch was not supplied; choose a band that grips the approximately 309 mm groove-root circumference under light tension. Print with the broad wheel face towards the bed (hub up), checking the slicer preview around the widened rim's underside. The STL is already placed with its lowest rim surface at Z=0; the recessed original wheel face may need support depending on the slicer. Check band retention, chassis clearance and shaft/clamp fit before powered testing. Secure the prototype during motor tests.

Generation validates a closed manifold mesh and positive volume. Physical printing and band fit remain to be checked.

## Rim-only fit test

The [rim-only STL](../../models/stl/balance_robot_wheel_groove_fit_test_6mm.stl) and [editable Blender model](../../models/blender/balance_robot_wheel_groove_fit_test_6mm.blend) remove the hub and solid centre for a lower-material band fit test. The outer diameter, groove and retaining lips match the full wheel. The open centre is 90 mm in diameter, leaving 4.2 mm of radial material beneath the groove. The ring is 7.2 mm tall and sits flat at Z=0; print flat on one retaining lip. This part is for band-fit testing only and has no motor attachment.

Rebuild with `models/scripts/balance_robot_wheel_groove_fit_test.py` using Blender in background mode.

## Six-spoke grooved wheel

![Six-spoke wheel](../../models/blender/balance_robot_wheel_spoked_grooved_6mm_preview.png)

The six-spoke variant reuses the groove geometry from the earlier fit-test design and preserves the calibrated D-shaft bore and M4 clamp. Print two copies for the robot.

- [Printable STL, millimetres](../../models/stl/balance_robot_wheel_spoked_grooved_6mm.stl)
- [Editable Blender source](../../models/blender/balance_robot_wheel_spoked_grooved_6mm.blend)
- Rebuild with `blender --background --python models/scripts/balance_robot_spoked_wheel.py`. This reads the saved solid grooved wheel, leaving earlier variants available.

Six evenly spaced spokes are 6 mm wide and have a 6.105 mm web thickness after flattening the underside. The openings run between radii 16 and 44 mm, keeping a 32 mm diameter hub pad and at least 5.2 mm of radial material below the groove across the web thickness. Window corners use a 1.5 mm bevel setting with four segments. The 100 mm outer diameter, 7.2 mm rim width, 6.2 mm groove width, 0.8 mm groove depth and 0.5 mm retaining lips are unchanged.

Mesh volume falls from 44,287.8 to 25,181.9 mm³: a 43.1% reduction relative to the solid grooved wheel. Actual filament savings depend on infill, perimeters and supports; compare both in the slicer with identical settings.

Generation checks a closed manifold mesh, positive volume and one connected component. The preview was visually checked. On 24 October 2026 the recessed underside was extended down by 1.095 mm, placing the rim, spokes and hub pad together at Z=0. Print hub-up with this flat face on the bed; the spokes no longer start in mid-air and do not need underside supports. The D-bore profile continues through the added material; the groove and upper shaft/clamp fittings are unchanged. The STL was checked for watertightness, a flat lower underside and unchanged protected geometry. Slicer and physical print validation are still pending. Physical spoke strength, runout and fit of the complete new wheel remain untested; check both wheels before powered use.
