# Zip-tie battery mounting and underside MPU9250

![Battery held by two zip ties, with the sensor beneath the top deck](../../models/blender/balance_robot_protected_top.png)

The GNB battery rests on a cushioning pad directly on the top deck and is held by two zip ties. The previous cradle and guard hoops have been removed. The MPU9250 remains **beneath the deck, inside the chassis perimeter**, in the position accepted by the user. The chassis still has five printable parts.

The orange battery, black pad/zip ties, red sensor and grey fasteners in the previews are reference objects, not printable geometry. The tie locking heads and wire are schematic; they do not specify the actual lock or connector dimensions.

## Battery attachment

HobbyRC lists the [GNB 4500mAh 3S 60C MD-1](https://www.hobbyrc.co.uk/gnb-4500mah-3s-60c-md-1-lipo-battery) at approximately **138 × 44 × 18 mm**, excluding wires/connectors. The design uses a conservative **140 × 45 × 20 mm envelope**, centred across chassis X.

| Feature | Implemented size / location |
|---|---|
| Battery support | Smooth top deck at Z = 150 mm |
| Cushioning allowance | 2 mm; Z = 150…152 mm |
| Maximum battery envelope | X = ±70, Y = ±22.5, Z = 152…172 mm |
| Zip ties | Two, 4.5 mm wide as specified by the user |
| Rounded slots | Four 6 × 3 mm slots at X = ±40, Y = ±26 mm |
| Reference tie thickness | 1.5 mm assumed; verify actual ties |
| Additional printed battery parts | None |
| Sensor hardware | Two M3 × 12 mm bolts and two M3 hex nuts |

Thread each tie through a front/rear pair of slots, beneath the deck and over the battery. The 6 mm slot length provides clearance for the 4.5 mm tie width. Choose sufficient tie length for the loop, locking head and usable tail. Fit the cushioning pad and tighten snugly without compressing the pouch. Check the actual tie thickness, battery and cable routing before assembly; keep the leads clear of the wheels.

The former guard/cradle mounting holes are removed. The original auxiliary round holes remain. Sensor fasteners sit entirely beneath the smooth battery-facing surface.

## Underside sensor mount

![MPU9250 mounted beneath the top deck](../../models/blender/balance_robot_protected_imu_detail.png)

The mounting pattern is for the SparkFun SEN-13762 from the supplied [hookup guide](https://learn.sparkfun.com/tutorials/mpu-9250-hookup-guide/all). The [Eagle board source](https://github.com/sparkfun/MPU-9250_Breakout/blob/master/Hardware/SparkFun_MPU-9250_Breakout.brd), retrieved 29 October 2026, has file blob SHA `fa01d7be6ddca65dc350892c6718028b39f310dd`. It specifies 3.302 mm mounting holes 12.192 mm apart and a 17.018 × 17.78 mm complete PCB outline. Keep its breakaway mounting strip attached.

| Feature | Implemented size / location |
|---|---|
| PCB centre | X = 0, Y = −18 mm |
| PCB footprint | X = ±8.89, Y = −26.509…−9.491 mm |
| Inset from front edge | 8.491 mm |
| M3 hole centres | X = ±6.096, Y = −12.285 mm |
| PCB top / shoulder contact | Z = 137 mm; 8 mm below deck underside |
| Assumed PCB thickness | 1.6 mm, bottom Z = 135.4 mm |
| Contact shoulders | 5.4 mm diameter, inside the PCB mounting strip |
| Printed screw bores | 3.4 mm diameter, blind at Z = 147.8 mm |
| Solid plastic above blind holes | 2.2 mm deck skin |
| Sensor nut pockets | 5.7 mm AF × 2.6 mm tall, Z = 144.6…147.2 mm |
| Sensor fasteners | Two M3 × 12 mm bolts and two M3 hex nuts |

The board remains component-side up, parallel to the middle plate, with its mounting strip facing inward. The chip remains on the robot's centreline. Two rigid shoulders hold it against the deck's underside bosses. Wide nut housings are nearer the deck, leaving a checked **5 mm component envelope** above the main PCB area. The sensor's nominal 8 mm stand-off does not imply all connectors can use that entire height; check your headers and solder joints.

Slide each nut horizontally into its housing from the outer side, then insert the M3 bolts upward through the PCB. With the assumed board thickness and no washers, the 12 mm shanks end at Z = 147.4 mm: 0.2 mm beyond the seated nuts and 0.4 mm short of the blind-hole roof. Do not substitute longer screws; check actual board, nut and bolt dimensions before tightening. No sensor screw or nut is exposed on the battery support surface.

Route sensor wires inside the frame and keep high-current battery leads away from the board. Confirm the installed axis orientation in firmware. The print geometry provides about 48 mm between the lowest sensor screw heads and the perfboard seating plane; populated-board components and wiring still need to fit within that space.

## Print files and orientation

All exports are in millimetres, placed on Z = 0 in print orientation. Import at 100% scale.

| Part | File | Printed dimensions | Bed face |
|---|---|---|---|
| Revised middle plate | [middle STL](../../models/stl/balance_robot_modular_middle.stl) | 159 × 71.8 × 12 mm | Underside; M2 shoulders upward |
| Revised top deck | [top STL](../../models/stl/balance_robot_modular_top.stl) | 159 × 70 × 13 mm | Smooth battery-facing side; bosses upward |

The existing side panels, base and M4 joint coupons remain applicable. Check M3 nut fits before installing electronics. Captive-nut channels and blind bores may need local support or bridge tuning for your printer.

The [editable Blender project](../../models/blender/balance_robot_modular_chassis.blend) includes the complete zip-tie battery assembly, top close-up, middle circuit layout, exploded view, print layout and original joint coupon. Regenerate using [the chassis script](../../models/scripts/balance_robot_modular_chassis.py).

## Validation

The five printable chassis parts are connected closed manifolds with outward normals and no positive-volume interference between assembled parts. Checks cover the battery and pad envelopes, two continuous 4.5 mm zip-tie routes, sensor PCB and 5 mm component clearance, two M3 screws/nuts and nut-loading access, blind sensor-hole roofs, the retained M2 perfboard mounts, converter mounts and M4 chassis joints. Reference parts are excluded from the STL exports. Fresh background generation reproduced the revised top STL triangle geometry exactly; its triangle edges are closed and it is placed on Z = 0. These are geometric checks; printer fit, wiring clearance and impact resistance have not been physically tested.
