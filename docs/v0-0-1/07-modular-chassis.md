# Five-part modular chassis and joint fit test

![Exploded modular chassis](../../models/blender/balance_robot_modular_exploded.png)

The chassis is split into **left and right side panels, base, middle electronics shelf and top battery plate**. Each side panel retains its two corner pillars. Motor interfaces, wheel clearance and converter supports/zip-tie slots are retained. The [revised middle plate](08-bolted-middle-plate.md) replaces the perfboard pins with M2 bolts/nuts. The [revised top assembly](09-protected-battery-top.md) holds the battery with two zip ties and mounts the MPU9250 beneath the top deck. The frame remains 161 × 71.8 × 150 mm; the battery sits above it on a 2 mm cushioning pad.

This is a new modular version; the original one-piece files remain available. Use the `balance_robot_modular_*` files for this assembly.

## Print the joint test first

Print [this combined test STL](../../models/stl/balance_robot_joint_fit_test.stl), which contains **two separate pieces already placed on the bed**. Alternatively, print the [panel coupon](../../models/stl/balance_robot_joint_test_panel.stl) and [plate coupon](../../models/stl/balance_robot_joint_test_plate.stl) individually; do not print both alternatives. The coupons are 20 × 52 × 7 mm and 24 × 48 × 11 mm respectively.

![Two-piece fit test in print orientation](../../models/blender/balance_robot_joint_fit_test_preview.png)

Use the same filament and settings intended for the chassis. Import millimetres at 100% scale and retain the supplied orientation. A 0.2 mm layer height is a useful starting point. Try the small test without supports and inspect the counterbore roof and horizontal bolt bore; these have short bridging regions. Add only local support if your printer needs it. The full chassis no longer requires support beneath entire shelves.

1. Slide an M4 nut into the plate coupon's open loading slot, seating it at the bottom. Its flats should prevent rotation.
2. Turn the panel coupon upright and engage both locating tabs. The panel's raised block fits into the plate's central relief.
3. Insert one of the user's bolts from the **outer, recessed-head side** of the panel and tighten gently into the nut. The bolt head should sit below the outside face, the joint should close without forcing, and the nut must not spin.
4. Check both pieces meet squarely, the joint does not rock, and it can be disassembled. Check the counterbore roof did not sag into the bolt hole.

The fit test reproduces the middle joint's two tabs, counterbore reinforcement, plate relief, nut loading slot and bolt length. Base and top use the same profiles, with their tabs at the outward face so they start on the bed. At the base/top panel edges, the tab sockets are open-ended. Physical fit has not yet been confirmed; adjust `TAB_CLEARANCE`, `HEAD_DIAMETER`, `HEAD_DEPTH` or nut dimensions in the script if the coupon identifies a problem, then regenerate all matching parts.

## Hardware and joint dimensions

The design uses **six M4 bolts and six standard M4 hex nuts**, two bolts per horizontal plate. It assumes the supplied bolts have a 4 mm thread diameter, consistent with the previous 4.1 mm bolt fit test. These are **cylindrical-head bolts**, not countersunk screws. The user's measurements supplied on 23 October 2026 are implemented directly:

| Feature | Dimension |
|---|---|
| Threaded shank length, measured under head | 16 mm |
| Actual head diameter × height | 7 × 4 mm |
| Modelled head recess | 7.4 mm diameter × 4.2 mm deep |
| Head position when seated | 0.2 mm below side-panel outer face |
| Local side-panel thickness at screws | 7 mm |
| Plastic beneath head seat | 2.8 mm |
| Through-bore | 4.1 mm |
| Nut pocket | 7.0 mm across flats; 3.2 mm axial thickness, using earlier tested fit |
| Nut centre, absolute X | 64 mm |
| Screw tip, absolute X | 60.3 mm |
| Tip beyond inner face of nut pocket | 2.1 mm, contained within plate boss |
| Locating tabs per joint | Two, at Y = −19 / +19 mm |
| Tab width × height × projection | 6 × 3 × 2 mm, with 0.3 mm tip lead-in |
| Blind tab sockets | 6.4 × 3.4 mm; 2.2 mm deep |
| Nominal tab clearance | 0.2 mm per face |

The existing side walls are only 3 mm thick, so a 4 mm head could not safely be recessed into them alone. The added inward blocks provide a proper flat head seat; matching reliefs in the plates accommodate these blocks. The nut position is moved inwards to suit the full 16 mm shank without an exposed screw tip. Flush heads preserve the model's nominal wheel clearance. Do not add a washer under the head without rechecking recess depth and engagement.

## Battery attachment and protected sensor

The [top design](09-protected-battery-top.md) supports a **140 × 45 × 20 mm battery envelope** directly on a 2 mm pad. Two 4.5 mm zip ties pass through four rounded 6 × 3 mm slots at X = ±40, Y = ±26 mm. No cradle or guard hoops are required.

Two M3 × 12 mm bolts and M3 nuts secure the SparkFun MPU9250 beneath the deck, centred at X = 0, Y = −18 mm, inside the frame. The sensor nuts load sideways into blind bosses; the battery-facing surface remains smooth. See the linked notes for print orientations, nut access and connector clearance.

## Full-part files and orientation

All STLs already lie on Z = 0 in their intended print orientation. The layout preview shows separate parts, not a requirement to print them simultaneously.

| Part | STL | Printed bounding box, mm | Face on bed |
|---|---|---|---|
| Left side | [left side](../../models/stl/balance_robot_modular_left_side.stl) | 150 × 70 × 10 | Outer face |
| Right side | [right side](../../models/stl/balance_robot_modular_right_side.stl) | 150 × 70 × 10 | Outer face |
| Base | [base](../../models/stl/balance_robot_modular_base.stl) | 159 × 70 × 11 | Underside |
| Middle | [middle](../../models/stl/balance_robot_modular_middle.stl) | 159 × 71.8 × 12 | Underside; shoulders upward |
| Top | [top](../../models/stl/balance_robot_modular_top.stl) | 159 × 70 × 13 | Battery-facing outer face; bosses upward |

![Print orientations](../../models/blender/balance_robot_modular_print_layout.png)

[Editable modular Blender project](../../models/blender/balance_robot_modular_chassis.blend) includes assembled, exploded, print-layout, coupon, middle-plate circuit-layout and zip-tie battery/sensor scenes. A [separate fit-test Blender file](../../models/blender/balance_robot_joint_fit_test.blend) is also provided. The [generation script](../../models/scripts/balance_robot_modular_chassis.py) reproduces the parts from the one-piece chassis with circuit mounts.

## Assembly and checks

Load the nuts before attaching circuits; the top plate's nut slots face downward in the assembled robot. Hold those nuts in place until their screws engage. Attach the three plates loosely to one side, then bring the other side onto all six tabs and fit its three screws. Tighten progressively while keeping the frame square. Install the motors and wheels after the frame is assembled, since the wheels obstruct access to some screw heads.

Removing a shelf requires loosening/removing a side panel to release its locating tabs; it is not a slide-out shelf. Each perfboard lifts off independently after removing its four M2 bolts. See the [bolted-mount notes](08-bolted-middle-plate.md) for the circuit hardware and sensor position.

The script checks all five chassis parts and both coupon pieces are connected, closed manifold meshes with outward normals; all 10 assembled part-pair intersection volumes are zero. It checks the six screw/head and nut envelopes, eight M2 perfboard bolt/nut paths, two M3 sensor bolt/nut paths, nut-loading access, board seating heights and bare-board envelopes, four converter supports, four converter tie slots, battery/pad envelopes, continuous zip-tie routes and four battery slots. The modular parts were also checked against the existing motor and wheel reference meshes with no positive-volume interference. STL files were checked for valid triangle counts and bed placement.

These are geometric checks, not a load or print test. The hardware coupon, frame stiffness and full assembly fit still need physical verification. New middle-shelf nut bosses rise to Z = 83.5 mm, leaving only 1 mm below the Z = 84.5 mm board seating plane locally near each side at Y = −6…+6 mm. Check underside components and solder joints there. The base bosses stop at Z = 11 mm, 2 mm below the modelled motors. Top chassis-joint bosses project down to Z = 139 mm; sensor shoulders reach Z = 137 mm and its screw heads reach Z = 132.4 mm. Account for these when routing wires and checking component heights.
