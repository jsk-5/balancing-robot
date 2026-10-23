# Wheel rubber-band groove

![Grooved wheel](../../../models/blender/balance_robot_wheel_grooved_6mm_preview.png)

The separate wheel variant preserves the main chassis model's 100 mm wheel diameter, D-shaft bore and calibrated M4 hub fittings. The original chassis scene and wheel export remain available unchanged.

- Printable model: [grooved wheel STL](../../../models/stl/balance_robot_wheel_grooved_6mm.stl), in millimetres.
- Editable model: [Blender source](../../../models/blender/balance_robot_wheel_grooved_6mm.blend).
- Rebuild using Blender in background mode with `models/scripts/balance_robot_grooved_wheel.py`.

The original tread was 5.01 mm wide. The new rim is 7.2 mm wide, centred on the original tread, with a 6.2 mm wide circumferential groove and 0.5 mm retaining lips on each side. The groove is 0.8 mm deep (98.4 mm nominal root diameter), so a nominal 1 mm thick band stands 0.2 mm above the lips and gives an approximately 100.4 mm fitted outside diameter before stretch/compression. The existing 128-sided circumference is retained.

The 0.2 mm total width allowance is an initial printing clearance, not a verified physical fit. Band circumference/stretch was not supplied; choose a band that grips the approximately 309 mm groove-root circumference under light tension. Print with the broad wheel face towards the bed (hub up), checking the slicer preview around the widened rim's underside. The STL is already placed with its lowest rim surface at Z=0; the recessed original wheel face may need support depending on the slicer. Check band retention, chassis clearance and shaft/clamp fit before powered testing. Secure the prototype during motor tests.

Generation validates a closed manifold mesh and positive volume. Physical printing and band fit remain to be checked.

## Rim-only fit test

The [rim-only STL](../../../models/stl/balance_robot_wheel_groove_fit_test_6mm.stl) and [editable Blender model](../../../models/blender/balance_robot_wheel_groove_fit_test_6mm.blend) remove the hub and solid centre for a lower-material band fit test. The outer diameter, groove and retaining lips match the full wheel. The open centre is 90 mm in diameter, leaving 4.2 mm of radial material beneath the groove. The ring is 7.2 mm tall and sits flat at Z=0; print flat on one retaining lip. This part is for band-fit testing only and has no motor attachment.

Rebuild with `models/scripts/balance_robot_wheel_groove_fit_test.py` using Blender in background mode.
