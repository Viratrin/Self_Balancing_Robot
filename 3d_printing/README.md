# ESP8266 balancing robot chassis

This chassis takes the SparkFun kit motors and wheels, the four-AA holder, the Adafruit #3886 MPU-6050 and a breadboard carrying the ESP8266 NodeMCU CP2102 and TB6612FNG. Choose the upper mount that matches how your breadboard is installed. Both use the same frame.

## Before the full print

1. Print `Fit_sheet.pdf` on US Letter paper at actual size. Measure the 50 mm scale bar on each page. Compare your holder, boards and loaded battery pack with their outlines. The NodeMCU outline uses the Amica v1.0 reference. Check the header spacing, access to a free contact for each jumper, and USB plug clearance with your actual board.
2. Print one `gauge.stl` flat at 100%. It is 30 × 11.4 × 4 mm and duplicates the motor bridge's two 3.4 mm square holes at 17.5 mm centres. Hold it on the **inboard face** of each gearbox with the motor can up and axle below the holes. Install the intended screws and nuts, seat the wheel fully and rotate it once. Check that the gauge sits flat, both screws pass freely and there is at least 1 mm between the rotating wheel and the nearest fastener. A protruding screw tip can matter as much as its head.
3. Lay out both unplugged PCBs on the breadboard before attaching anything. For the 30-row, 2.54 mm reference layout, straddle the centre trench with both boards. Use rows 3–17 for the NodeMCU and 22–29 for the driver. Face the USB port toward row 1. Confirm the two sides of each breakout land on separate contact strips and that the jumper ends, driver wires and USB plug can all be installed together. A different board footprint may require shifting the layout.

## Parts to slice

Import STLs in millimetres at 100%. Lay each part on its broad flat face, as exported. Suggested starting settings are 0.20 mm layers, three perimeters and 25% infill in PLA or PETG. The parts have straight through-cuts and can be printed flat without supports.

| File | Quantity | Location |
| --- | ---: | --- |
| cheek.stl | 2 | Side frames carrying the motors |
| battery.stl | 1 | Lower deck for the AA pack and IMU |
| electronics.stl | 1 | Upper deck for either electronics layout |
| key.stl | 8 | One per deck tab |
| spacer.stl | 4 | Rigid 3 mm spacers under the IMU |
| holderRail.stl | 2 for the original holder, 0 for a loose breadboard | Crossrails above the upper deck |
| gauge.stl | 1 for the bench test | Checks both motor mounts |

The lower deck measures 128 × 128 mm including tabs. Each optional rail is 164 mm long. For assembly, set aside four gearbox through-fasteners, four small IMU fasteners, and straps or kit Dual Lock for the payload. For the rail option, narrow cable ties are useful. Check the actual hole diameters and required grip lengths before choosing screws.

## Assembly

1. **Motors and wheels.** Mount each gearbox on the outside of a cheek using the two bridge holes. Point the can upward and the wheel shaft outward. Size the screw length for the actual gearbox, 4 mm cheek and nut. Check wheel clearance again after tightening.
2. **Decks.** Put the battery deck in the lower cheek slots with the IMU holes toward the front. Slide the upper deck into the upper slots before closing the second cheek. Slide a key down into each tab outside its cheek until the head rests on the deck. The cheeks have 104 mm of clear span. Deck undersides are 54 mm apart. Secure any key that can lift or shake loose during rocking.
3. **Battery.** The model reserves 76 × 76 × 40 mm for a loaded pack, centred laterally and 9 mm aft of deck centre. These are design allowances. Dry-fit your pack with the leads and intended attachment in place. Secure it using two straps through the lower deck slots or kit Dual Lock. With the full payload on the chassis, support the axle and adjust the pack until the body rests close to the intended upright angle. Mark that position and restrain the pack against sliding.
4. **IMU.** Place a spacer under each corner of the Adafruit board. Use the four deck holes that put its marked Y axis parallel to the wheel axle. The two available 20.32 × 12.70 mm patterns are rotated 90° apart. M2 fasteners with suitable heads and nuts are a starting point. Check solder and connector clearance, then anchor the cable to a nearby slot with slack at the plug. Record the installed +X and +Z directions for later tilt tests.
5. **Electronics.** Follow one of the two mounts below. Keep leads clear of the wheels and leave the USB socket and intended enable jumper accessible.
6. **Final fit.** With power disconnected, turn the wheels through a full revolution and rock the assembled robot over both wheels. Check both gearboxes, screw ends, rail ties and cable loops. Verify that the battery pack, electronics holder and deck keys stay seated. Repeat with the actual USB cable plugged in for tethered testing.

### If the breadboard is already bonded to the SparkFun holder

Leave it attached. Press each rail's two feet into a pair of rectangular sockets near the front or rear of the upper deck. The rails run parallel to the wheel axle. Use the neighbouring slots and the rail openings to tie each rail down. Centre the factory holder across both rails with its 152.4 mm dimension parallel to the axle. The rail lips leave 156 mm between them.

Strap the holder around the rails in two places, near opposite ends of the holder, keeping the attachment clear of breadboard contacts. The lips locate the holder laterally. The straps must also prevent lifting and fore/aft sliding. Keep the underside free of bulky attachments that would cause rocking. Move any battery holder attached underneath to the lower deck. Plug in USB and check the cable can exit the front or rear edge with the holder strapped down.

### If the breadboard is loose

Attach it directly to the 114 × 104 mm upper platform using the insulating underside or the perimeter strap slots. Orient its long dimension parallel to the axle and centre it between the side frames. Check USB access over the side frame before bonding it down. Omit both rails.

## Design checks and sources

Open `chassis.scad` in OpenSCAD for the reference assembly. Set `part` to `"compact"` to view the loose-breadboard layout or `"frame"` for just the core. The coloured payload blocks indicate dimensions and assumed placement. Screw heads, cable bends, moulded underside details and printer tolerances require physical checks.

The seven STL designs passed connected, closed-mesh checks. The supplied checker also tests the printed parts against each other and against selected hardware and plug envelopes. With the assumed 65 mm tyres and axle location, the lowest printed frame point stays at least 27 mm above a level surface over ±25° of fore/aft tilt. This is a geometric clearance check. Tyre compression, motor torque and balancing performance require a physical build.

To regenerate the geometry, run `node build.cjs` followed by `node check.cjs` in the extracted directory. Dimensions are in millimetres. If you change the geometry, update any affected verification envelopes and paper templates too.

- [SparkFun factory holder drawing, DEV-11235](https://cdn.sparkfun.com/assets/f/6/3/f/6/KIT_PLATE_V3-29III12.pdf)
- [SparkFun DG01D gearmotor drawing](https://cdn.sparkfun.com/datasheets/Robotics/DG01D.jpg)
- [Adafruit MPU-6050 PCB CAD](https://github.com/adafruit/Adafruit-MPU6050-PCB)
- [NodeMCU DevKit v1.0 reference design](https://github.com/nodemcu/nodemcu-devkit-v1.0)
