# First 3D-printed chassis prototype

![3d model preview](../../models/blender/balance_robot_chassis_preview.png)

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
| Perfboard press-fit mount | 2.0 mm pins; 45.8 × 65.8 mm hole centres; 7 mm spacers above mounting surface |

The 2.0 mm perfboard pin test print fitted perfectly, confirmed on 16 October 2026. Reuse these dimensions for the chassis mounts; see [the fit-test notes](03-perfboard-fit-test.md) for the tested geometry and files. The mounts are now integrated for two 50 × 70 mm perfboards, alongside a zip-tied 28 × 64 mm converter; see [the middle-layer layout](06-middle-layer-circuit-mounts.md). The integrated assembly has not yet been printed.

I widened the chassis to 161 mm, shortened its base to match the 70 mm-deep top, and made the walls and pillars flush with the horizontal plates. The internal plates now span 155 mm between the side walls.

Wheels increased from 80 to 100 mm diameter. Lowering the axle to 34 mm gave the current design 16 mm of upright ground clearance.

## Thoughts on using codex with Blender MCP
I accidentally designed much of this model with the free tier of codex. I thought the performance using this was relatively poor and it required significant guidance.

When I swapped to using sol-6.1-light, the process was much smoother and the model started recommending genuine improvements, eg:
- Printing some test pieces for tolerances of the nuts, bolts and motor shafts
- Caught the fact my wheel size didnt clear the bottom of the robot chassis, which I missed.

Because the model uses the blender MCP, it seems to draw the polygons in a very awkward way. Which means simple operations like extending a face become difficult.

Overall, I think I would've completed the model in approximately the same time. Because I used the model I haven't become more confident using blender at all, any subsequent model will still have to lean on using an LLM. Whereas if I had done the model on my own, my skills would've improved.

Since the 3d model I'm using for this project isn't super complex - this isn't a problem.

## TODO

- [x] Create a five-part [modular chassis](07-modular-chassis.md) with outward faces on the bed, tab joints and a small hardware fit test; physical validation is pending.
- [x] Add zip-tie slots to the modular top for the 140 × 45 × 20 mm battery ([details](07-modular-chassis.md)).
- [ ] Increase clearance between the chassis corners and wheels.
- [x] Create a separate grooved wheel for a 6 mm wide, 1 mm thick rubber band (see [04-wheel-rubber-band-groove.md](04-wheel-rubber-band-groove.md)).
- [x] Add two sets of the tested perfboard pins and converter zip-tie slots to the middle layer ([layout and validation](06-middle-layer-circuit-mounts.md)).
- [ ] Print and check the integrated circuit mounts, component clearance and converter tie routing.


The [six-spoke grooved wheel](04-wheel-rubber-band-groove.md#six-spoke-grooved-wheel) now provides a lighter printable alternative, with 43.1% less model volume than the solid grooved wheel. Physical validation is pending.
