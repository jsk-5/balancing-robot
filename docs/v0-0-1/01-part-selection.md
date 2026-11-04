# Balancing robot part selection



- 2x NEMA 17 motors
- 3s li ion battery * [link](https://www.hobbyrc.co.uk/gnb-4500mah-3s-60c-md-1-lipo-battery)
    - Opted for a reputable UK based seller for the lipo
- MPU9250 
- 2x DRV8825
- 2x wheel *
    - Many online sellers were charging ridiculous amounts for wheels. Eventually opted for an on-demand 3d printing service to print [these](https://www.printables.com/model/1156620-80x10mm-wheel-with-5mm-d-shaft)
- 2x weel to ddrive adapter *
- ESP32 
- charger for li ion battery * [link](https://www.hobbyrc.co.uk/isdt-pd60-60w-smart-charger)
- 18 awg wire red/back (rated for 7-10A)
- 22 awg wire multicolours
- RD6006 power supply * [link](https://www.aliexpress.com/item/1005011772560930.html?spm=a2g0o.cart.0.0.624538daL0oicY&mp=1&pdp_npi=6%40dis%21GBP%21GBP+160.81%21GBP+117.39%21%21GBP+117.39%21%21%21%400b884c0217893319167302387e0d9e%2112000056508444142%21ct%21UK%21199463125%21%211%210%21)

*need to purchase

## Block diagram

![Block diagram for how components will be connected](images/balancing_robot_block_diagram.drawio.svg)

The [detailed circuit diagram](assets/balance_robot_circuit.svg) shows the full net connections. MPU9250 SDA/SCL use GPIO 21/23; motor 1 STEP/DIR use GPIO 4/16 and motor 2 use GPIO 5/18. Both DRV8825s use 1/8 stepping (M0 + M1 to 3V3; M2 to GND). See the [handover notes](05-development-handover.md) for the firmware microstep setting that must match this wiring.
