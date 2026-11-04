# Middle-layer circuit mounts

![Top-down cutaway with board outlines](../../models/blender/balance_robot_chassis_circuit_layout.png)

The main chassis now holds two **50 × 70 mm perfboards** and one **28 × 64 mm buck-boost board** on its middle shelf. Dimensions were supplied on 23 October 2026. Green and amber outlines in the cutaway show board footprints only; they are not printed geometry. The front is the bottom of the image.

## Layout and mounting

Coordinates are millimetres in the original chassis frame: X across the chassis, Y front-to-back, Z upwards. All boards have their longer side along Y and are centred at Y = 0.

| Feature | Dimensions / position |
|---|---|
| Perfboard centres X | −43 and +11 mm |
| Perfboard outer size, X × Y | 50 × 70 mm each |
| Gap between perfboards | 4 mm |
| Converter centre X | +55 mm |
| Converter outer size, X × Y | 28 × 64 mm |
| Gap between second perfboard and converter | 5 mm |
| Shelf top / board seating plane | Z = 77.5 / 84.5 mm |
| Perfboard mounting-hole centres, X × Y | 45.8 × 65.8 mm |
| Eight mounting pins | 2.0 mm diameter; 3 mm high, including 0.5 mm tapered tips |
| Spacer shoulders | 6 mm diameter; 7 mm above shelf |
| Converter support pads | Four 3 × 8 mm edge pads; 7 mm above shelf |
| Converter pad centres | X = 42.5 / 67.5, Y = −25.5 / +25.5 mm |
| Four rounded zip-tie slots | 3 × 12 mm through the shelf |
| Zip-tie slot centres | X = 38.5 / 71.5, Y = −15 / +15 mm |

The perfboard pin and taper geometry reproduces the [successful 2.0 mm fit test](03-perfboard-fit-test.md). Each board presses onto four pins and can be lifted slightly more than 3 mm before being brought forward. No retaining lip is added. Nominal board outlines assume the mounting pattern is centred on each board.

The circular spacers extend 0.9 mm beyond each end of the 70 mm shelf. They join the shelf through its full 5 mm thickness, with the tested 7 mm exposed spacer height. Overall chassis depth at these spacers is consequently 71.8 mm; overall width and height remain 161 and 150 mm. The boards themselves remain within the original 70 mm depth.

The converter rests on four edge pads, leaving 7 mm of underside clearance. Route one zip tie across the converter through each left/right pair of slots and underneath the shelf. The 12 mm slot length permits moving each tie to avoid components. Slots suit narrow ties, e.g. 2.5 mm wide; check the actual tie thickness. Converter component positions and underside solder layout were not supplied, so verify pad contact and tie routing against the actual circuit before tightening. The converter is removed by releasing or cutting its ties.

The existing cable slots, wheel geometry and motor interfaces are retained. A separate [five-part modular version](07-modular-chassis.md) now preserves these mounts while adding tab joints, captive nuts and battery slots. The modular middle plate has since been [revised to M2 perfboard fasteners](08-bolted-middle-plate.md), and the sensor now mounts beneath the [protected battery top deck](09-protected-battery-top.md). Its side nut bosses require checking local underside-component clearance. The press-fit dimensions on this page describe the original one-piece chassis.

## Files and validation

- [Updated editable chassis](../../models/blender/balance_robot_chassis.blend)
- [Updated chassis STL, in millimetres](../../models/stl/balance_robot_chassis.stl)
- [Assembly preview](../../models/blender/balance_robot_chassis_preview.png)
- [Generation script](../../models/scripts/balance_robot_chassis_circuit_mounts.py)

The script preserves the pre-mount mesh inside the Blender source and rebuilds from it when rerun. It exports only the chassis as STL; wheels and motor references are excluded. It validates a single connected, closed manifold mesh with outward orientation, all eight pin-tip heights, and four unobstructed tie slots. Bare-board lift/front-removal envelopes were checked against the original chassis and clear its pillars and walls. Running the script twice produced the same validated volume (270,929.382 mm³).

The integrated assembly has not been printed or physically tested. Only the original perfboard pin fit is physically confirmed. Clearance for mounted components, connectors and wiring needs checking with the actual circuits; the geometric removal check does not model those items. Use the successful test's printer/material settings and import the STL at 100% in millimetres.
