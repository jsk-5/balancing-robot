# Middle plate with bolted perfboard mounts

![Middle plate with M2 perfboard mounts](../../models/blender/balance_robot_modular_middle_preview.png)

The modular middle plate uses **eight M2 bolts and nuts** to secure the two 50 × 70 mm perfboards, replacing the original press-fit pins. The projecting MPU9250 tongue has been removed: the sensor now mounts beneath the [protected battery top deck](09-protected-battery-top.md). The middle plate fits within the original chassis depth again.

The four-hole pattern on each board remains **45.8 × 65.8 mm**, with board centres at X = −43 and +11 mm. The original 6 mm diameter shoulders provide 7 mm clearance above the shelf. Each shoulder has a **2.3 mm through-bore**. A hexagonal pocket opens on the underside: **4.3 mm across flats × 1.8 mm deep**, sized for a nominal 4 mm AF × 1.6 mm thick M2 nut with printing clearance.

Insert nuts from beneath the plate and bolts from above the boards. The pockets prevent rotation, but nuts may fall out until a bolt engages. Hold them in place during assembly. With 1.6 mm boards and no washers, M2 × 14 mm bolts engage the complete nut and project about 0.4 mm below the plate. **The user's M2 × 20 mm bolts also fit**, projecting 6.4 mm below the plate, with their tips 11.1 mm above the modelled NEMA17 motor tops. Keep wiring clear of these tips.

Board thickness and bolt-head sizes have not been measured. Check the actual hardware stack before tightening. The model was checked with 3.8 mm diameter M2 heads; confirm the bolts pass through the perfboard mounting holes without forcing.

![Circuit footprints; front at bottom](../../models/blender/balance_robot_modular_middle_layout.png)

## Files and printing

- [Middle plate STL](../../models/stl/balance_robot_modular_middle.stl)
- [Editable modular Blender project](../../models/blender/balance_robot_modular_chassis.blend)
- [Generation script](../../models/scripts/balance_robot_modular_chassis.py)
- [Underside nut-pocket preview](../../models/blender/balance_robot_modular_middle_underside.png)

The STL contains only the plate and arrives flat on Z = 0, with shoulders upward. Its print dimensions are **159 × 71.8 × 12 mm**. Import at 100% in millimetres. Reference outlines and labels are not printable parts. The nut recess roofs are short bridges; inspect them after printing and clear any sag before loading nuts.

The M4 chassis nut bosses still rise locally to Z = 83.5 mm, leaving only 1 mm below the perfboards near the sides at Y = −6…+6 mm. Check underside components there. Load the chassis nuts before installing circuits. Each perfboard lifts off after removing its four M2 bolts.

The updated plate passes connected-manifold, bolt/nut clearance and bare-PCB checks. Physical print fit, stiffness and populated-board clearance remain untested.
