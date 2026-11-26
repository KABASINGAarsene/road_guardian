# Road Guardian

**A two-way Edge AI road-sign safety system.** It warns the driver in the moment and quietly reports violations to a fleet manager.

Built on an **Arduino Nano 33 BLE Sense** with an OV7675 camera, a small neural network trained in Edge Impulse, and a browser dashboard connected over Bluetooth.

---

## 1. Problem statement

Picture a driver who leaves home after an argument about money and school fees. Their hands are on the wheel, but their mind is still at home. A STOP sign comes up and they never see it. They did not ignore it on purpose. They zoned out.

This is not rare. Road crashes in Rwanda have been rising. Figures reported by the Igihe news outlet (not independently verified):

| Year | Accidents | Deaths |
|---|---|---|
| 2022 | 8,660 | 676 |
| 2023 | 9,995 | 761 |
| 2024 | 12,189 | 751 |
| 2025 (to October) | 10,320 | 719 |

Accidents rose about 41% from 2022 to 2024. Police have also reported about 94,843 drivers apprehended for distracted driving in 2024-25. That figure counts drivers stopped, not crashes caused by distraction. Rwanda National Police figures for some years differ from Igihe's, so treat the numbers as indicative.

**The problem:** drivers miss or ignore road signs, and nobody finds out until it is too late.

## 2. The gap

Existing tools do not connect a road sign to what the driver does next:

- Police and e-ticketing need an officer present.
- Speed and red-light cameras work only at fixed places.
- CCTV and ANPR (Automatic Number Plate Recognition) act only afterwards.
- Telematics and dashcams record the drive but have no sign context.
- No tool links the sign to the driver's action in real time.

## 3. Our solution

Road Guardian reads the sign, checks the driver's response, and acts in both directions:

- **To the driver:** a spoken and on-screen alert at the moment it matters.
- **To the fleet manager:** a time-stamped violation record, so drivers can be coached or retrained before a crash.

Demo signs: **STOP**, **Turn Left**, **Road Hump Ahead**.

**Long-term vision (a target, not a result):** cut road crashes by 50% in three years among vehicles using the system.

**First adopters:** public transport agencies and businesses running many vehicles. We would start with a small pilot.

## 4. How the system works

1. **Camera.** The OV7675 captures frames on the Nano 33 BLE Sense.
2. **AI recognition (Edge AI).** A small neural network runs on the board itself, with no internet needed. A sign must be confirmed in three pictures before it counts.
3. **Check the driver's response with the built-in motion sensor (BMI270/BMM150):**
   - **Road Hump Ahead** (warning): spoken and on-screen alert only. Nothing is logged.
   - **STOP** (regulatory): the vehicle must come to rest and stay still for 5 seconds. Otherwise it is a violation.
   - **Turn Left** (regulatory): the vehicle must turn in the correct direction within the check window.
4. **Bluetooth.** Results are sent from the board (advertised as `TrafficEnforcer`) to the dashboard.
5. **Dashboard (Chrome or Edge).**
   - In-cab display for the driver.
   - Fleet manager console with safety score, violation counts and a violation log.
   - Export as CSV or JSON, with a verification hash chain.
6. **Logger (optional).** `logger.py` saves every violation to `violationlog.jsonl` and `violationlog.csv` on the laptop.

## 5. Project files

| File | Purpose |
|---|---|
| `road_guardian.ino` | Firmware for the Arduino Nano 33 BLE Sense (v16, colour check off) |
| `dashboard.html` | Driver display and fleet console |
| `logger.py` | Local server that saves violations to disk |

## 6. Setup

**Hardware:** Arduino Nano 33 BLE Sense, OV7675 camera module, USB cable.

**Arduino libraries:** the Edge Impulse inference library for the trained model (`TrafficSignDetection_inferencing`), `Arduino_OV767X`, `ArduinoBLE`, `Arduino_BMI270_BMM150`.

**Steps:**
1. Open `road_guardian.ino` in the Arduino IDE, select **Arduino Nano 33 BLE**, and upload.
2. Open the Serial Monitor at 115200 baud. The first line should show the firmware version.
3. In a terminal, from the project folder, run `python logger.py`.
4. Open `http://localhost:8000/dashboard.html` in Chrome or Edge (do not double-click the file, because Bluetooth needs localhost).
5. Power the car, wait for the board to be ready, press **Connect**, choose `TrafficEnforcer`, and press **Pair**.
6. No car handy? Use the demo tools at the bottom of the dashboard. They do not enter the evidence log.

## 7. Limitations and future work

- The demo uses Bluetooth to a laptop. Phone or cellular reporting is future work.
- Three demo signs only. More signs need more training data.
- Prototype tested in controlled conditions, not on live roads.
- Built for cars, buses and trucks. Adapting it to motorcycles is future work.
- Real-world crash reduction is a goal, not a measured result.

## 8. Team

Capstone project. Add team names, supervisor and date here.
