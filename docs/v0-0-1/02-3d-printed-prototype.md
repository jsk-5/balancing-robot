# First 3D-printed chassis prototype

The chassis was developed to support the PID-balancing goal in [00-goals.md](00-goals.md), using the components listed in [01-part-selection.md](01-part-selection.md).

## Build process

I started in Blender with two inward-mounted NEMA 17 motors, outward-facing shafts, battery/electronics platforms and four supporting pillars. Revisions used the saved Blender scene to preserve manual edits.

Before printing the full chassis, I made a flat motor-mount plate and labelled shaft, bolt and nut gauges. The motor plate fitted correctly. I changed the wheel-hub clamp from M3 to M4 and applied these successful printed fits:

| Interface | Selected dimensions |
|---|---|
| Motor mount | 31 mm M3 pattern; 3 mm plate thickness |
| D-shaft bore | 5.3 mm curved diameter; 4.7 mm flat-to-curve |
| M4 bolt hole | 4.1 mm for a sliding fit |
| M4 nut pocket | 7.0 mm across flats; 3.2 mm thick |

I widened the chassis to 161 mm, shortened its base to match the 70 mm-deep top, and made the walls and pillars flush with the horizontal plates. The internal plates now span 155 mm between the side walls.

Wheels increased from 80 to 100 mm diameter. Lowering the axle to 34 mm gave the current design 16 mm of upright ground clearance.

Boolean operations, mesh repair and manifold checks produced one connected chassis and two separate wheel/hub meshes. The current source is [balance_robot_chassis.blend](../../outputs/balance_robot_chassis.blend). Parts are exported from Blender for Bambu Studio; motor and shaft references are excluded. The combined assembly and balancing performance still need testing.

## TODO

- [ ] Separate the chassis into pieces so outward faces can print directly on the hotbed for the preferred surface finish.
- [ ] Move the top-panel holes closer together to zip-tie a battery onto it.
- [ ] Increase clearance between the chassis corners and wheels.
- [ ] Add a circumferential wheel groove to hold a rubber band in place.
- [ ] Add prongs in the circuit slot to press-fit perfboard; test against the actual board thickness.

