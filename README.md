# IOT05-Flood-Early-Warning-System-EWS-
# Flood Early Warning System (EWS)
 
**IoT Final Project, Group 05**
 
 
| Member                         | Student ID |
| ------------------------------ | ---------- |
| Nadira Fayyaza Aisy            | 2406368933 |
| Ziyadzharif Alfarabi Kurniawan | 2406369053 |
| Evandra Rasya Fadhillah	                | 2406450352|
| Muhammad Fairuz Dzaki	                               |         2406368864   |
| Lando Akmalkane Airell M.                | 2406450390    |
 
---
 
## 1. Introduction
 
### Problem
 
Floods are costly when the warning comes late. Water levels are often checked by eye, and the floodgate is opened by hand. Each manual step costs minutes that a rising river does not give.
 
### Solution
 
Two ESP32 boards with **no wire between them**. Both connect over WiFi to the HiveMQ MQTT broker (topic prefix `iotfinpro/group05/flood`), and a Node-RED dashboard monitors and controls both.
 
- **ESP A** watches the water upstream and saves power by sleeping.
- **ESP B** sits at the floodgate, is always on, and acts on the warning.

 <img width="782" height="458" alt="Screenshot 2026-12-13 231522" src="https://github.com/user-attachments/assets/e555ba07-9eaa-4470-9723-0190fdbca9d7" />
<img width="681" height="738" alt="Screenshot 2026-12-13 165254" src="https://github.com/user-attachments/assets/08dc2286-5e64-4400-855e-6afb0279116f" />




 
### Acceptance criteria
 
1. ESP A classifies the water as **SAFE** (> 25 cm), **WARNING** (≤ 25 cm) or **DANGER** (≤ 15 cm).
2. In AUTO mode ESP A is awake about 8 s, then deep-sleeps for 20 s. It stays awake in WARNING and never sleeps in DANGER.
3. ESP B classifies its own water as normal, **SECONDARY** (≤ 20 cm) or **FULL** (≤ 10 cm), and reads a float switch for **OVERFLOW**.
4. The gate opens (servo 90°) if ESP A is DANGER **and** ESP B is at least SECONDARY, **or** ESP B is FULL, **or** the float switch reports OVERFLOW. It closes (0°) after the water has stayed low for 10 s.
5. The buzzer is slow for a secondary warning or an upstream DANGER, fast for FULL or an open gate, and continuous for OVERFLOW.
6. The two boards talk only through WiFi and MQTT. If ESP A is silent for 90 s, ESP B keeps working on its own sensor and the float switch.
7. The dashboard shows both nodes and lets the user control them.
8. At least six course modules are used.
 
### Roles and responsibilities
 
| Role | Responsibility | Person |
|---|---|---|
| ESP A Code and circuit  | Water detection node, deep-sleep cycle, MQTT publishing,Node-RED flow | Lando Akmalkane Airell M, Evan |
| ESP B Code and Circuit | Floodgate node, float switch, servo, buzzer, gate logic | Ziyadzharif Alfarabi Kurniawan, Nadira Fayyaza Aisy |
| Documentation  | report, README | Muhammad Fairuz Dzaki |
 
### Timeline
 
| Day | Phase | Activity |
|---|---|---|
| Thursday ==10 Dec 2026== | Circuit | Build the circuits of both nodes |
| Thursday | Testing | Test boards, broker and dashboard |
| Thursday | Debugging | Fix problems found during testing |
| Friday ==11 Dec 2026== | Finish | Complete everything and verify the final prototype |
 
---
 
## 2. Implementation
 
### 2.1 Hardware
 
| Component | Board | Role |
|---|---|---|
| HC-SR04 #1 | ESP A | Distance to the water (smaller = higher water) |
| HC-SR04 #2 | ESP B | Water level near the gate |
| Float switch | ESP B | Last-line OVERFLOW sensor (hardware interrupt) |
| MG996R servo | ESP B | Floodgate: 0° closed, 90° open |
| Active buzzer | ESP B | Slow beep, fast beep, continuous |
| Green, yellow, red LEDs | Both | Level indication, 220 Ω resistor on each |
 
**Pin assignment**
 
| Signal | ESP A | ESP B |
|---|---|---|
| HC-SR04 TRIG | GPIO19 | GPIO19 |
| HC-SR04 ECHO (via divider) | GPIO18 | GPIO18 |
| Green / Yellow / Red LED | GPIO25 / 26 / 27 | GPIO25 / 26 / 27 |
| Servo signal | not used | GPIO13 |
| Buzzer | not used | GPIO23 |
| Float switch (INPUT_PULLUP, other wire to GND) | not used | GPIO4 |
 
**Wiring notes**
 
- The HC-SR04 echoes at 5 V, so each ECHO line goes through a **1 kΩ / 2 kΩ divider** to the ESP32 pin.
- The servo runs from an **external 5 V** supply, with its **GND shared** with the ESP32. The ESP32 itself runs from USB.
 

 
### 2.2 Software
 
- C/C++ with the Arduino framework in **PlatformIO** (`framework = arduino`).
- Libraries: **PubSubClient** (MQTT) and **ArduinoJson**. The servo uses the ESP32 built-in PWM, with no extra library.
- Each board is split into FreeRTOS tasks.
 
| Node | Tasks |
|---|---|
| ESP A | SensorTask, LogicTask, MqttTask, PowerTask |
| ESP B | SensorTask, FloatTask, ControlTask, ServoTask, MqttTask |
 

 
Dashboard modes for ESP A: **AUTO**, **AWAKE** (never sleeps) and **SLEEP** (sleeps 60 s, but never in DANGER). The commands are retained, so a sleeping ESP A gets the newest one when it wakes.
 


 
If no status arrives from ESP A for 90 s, ESP B ignores it and uses only its own sensor and the float switch. A float-switch OVERFLOW always opens the gate, even in manual mode.
 
**MQTT topics** (prefix `iotfinpro/group05/flood`, broker `broker.hivemq.com:1883`)
 
| Topic | Direction | Content |
|---|---|---|
| `/espA/status` | ESP A → ESP B, Node-RED | Level, distance, mode, state (retained) |
| `/espA/cmd` | Node-RED → ESP A | AUTO, AWAKE, SLEEP (retained) |
| `/espA/online` | ESP A | online, sleeping, offline (last will) |
| `/espB/status` | ESP B → Node-RED | Level, float, gate, buzzer, mode (retained) |
| `/espB/alert` | ESP B → Node-RED | Events for dashboard pop-ups |
| `/espB/cmd` | Node-RED → ESP B | AUTO, GATE_ACTIVE, GATE_REST, SILENCE |
| `/espB/online` | ESP B | online, offline (last will) |
 
**Course modules used**
 
| Module | Used for |
|---|---|
| M2 Task management | Separate FreeRTOS tasks on both boards |
| M3 Memory and queue | Queues between tasks, heap and stack monitoring |
| M4 Mutex and semaphore | Protect shared state, float-switch interrupt signal |
| M5 Software timer and interrupt | Status reports, buzzer rhythm, 10 s gate-close delay, float switch |
| M7 WiFi and MQTT | HiveMQ, PubSubClient, ArduinoJson |
| M8 Power management | ESP A deep sleep, lower CPU clock |
| M9 Node-RED | Dashboard (`@flowfuse/node-red-dashboard`) |
 
### 2.3 Node-RED dashboard
 
- **Monitoring:** water-level gauges, danger level, node state (active or sleeping), gate position, buzzer and float status, history chart, pop-up alerts.
- **Controls:** ESP A Auto / Wake up / Sleep. ESP B Auto gate / Gate ACTIVE / Gate REST / Silence buzzer.
 
<img width="481" height="336" alt="Screenshot 2026-12-13 224409" src="https://github.com/user-attachments/assets/4b8b7ccb-5bb3-4cc1-adb0-6cf3ba232125" />


### 2.4 How to run
 
1. Open `ESP_A_WaterDetection` and `ESP_B_Floodgate` in PlatformIO (VS Code).
2. In each `src/main.cpp`, set `WIFI_SSID` and `WIFI_PASSWORD` to your WiFi.
3. Upload ESP A and ESP B to their boards.
4. ESP B also needs the **ESP32Servo** library: add `madhephaestus/ESP32Servo` to `lib_deps` in `ESP_B_Floodgate/platformio.ini`.
5. Import the Node-RED flow (==add the exported flow file to the repo, for example `node-red/flows.json`==) and deploy it.
 
**Repository structure**
 
```
IOT05-Flood-Early-Warning-System-EWS-/
├── ESP_A_WaterDetection/   platformio.ini, src/main.cpp
├── ESP_B_Floodgate/        platformio.ini, src/main.cpp
├── node-red/               ==add the exported flow==
└── README.md
```

---
 
## 3. Testing and Evaluation
 
### 3.1 Testing
 
The water level was changed by moving a target in front of each HC-SR04 and by lifting the float switch by hand.
 
| No. | Test | Expected | Result |
|---|---|---|---|
| 1 | ESP A > 25 cm | SAFE, green LED, sleep cycle | ==Pass  |
| 2 | ESP A ≤ 25 cm | WARNING, yellow LED, stays awake, pop-up | ==Pass  |
| 3 | ESP A ≤ 15 cm | DANGER, red LED, never sleeps, ESP B slow beep | ==Pass  |
| 4 | ESP B ≤ 20 cm only | Slow beep, gate stays closed | ==Pass  |
| 5 | ESP A DANGER + ESP B ≥ SECONDARY | Gate opens, fast beep, "Floodgate OPEN" | ==Pass  |
| 6 | ESP B ≤ 10 cm | FULL, gate opens | ==Pass  |
| 7 | Float switch triggered | OVERFLOW, gate opens, continuous buzzer | ==Pass  |
| 8 | Water drops | After 10 s gate closes, buzzer stops, ESP A back to sleep cycle | ==Pass  |
| 9 | ESP A silent for 90 s | ESP B keeps working alone | ==Pass  |
| 10 | Dashboard controls | All buttons act as labeled | ==Pass  |
 
### 3.2 Result
 
<img width="580" height="320" alt="Screenshot 2026-12-13 231711" src="https://github.com/user-attachments/assets/c86438ff-d971-4693-b3f0-f0dd5a438a40" />



 
### 3.3 Evaluation
 
- **Works as designed:** two boards with no wire cooperate through the broker, the gate needs both nodes to agree (or a local emergency), and ESP A saves power by sleeping.
- **Safe fallback:** the 10 s close delay stops the gate from chattering, and the 90 s silence rule keeps the gate protected if the upstream link fails.
- **Limitations:**
  - The HC-SR04 can be disturbed by foam, rain and temperature, so real use needs a weatherproof sensor.
  - The thresholds (25, 20, 15, 10 cm) are placeholders and must be calibrated on a real basin.
  - The public broker has no password or encryption.
  - The system depends on WiFi, so ESP B's local sensors are the safeguard.
 
---
 
## 4. Conclusion
 
The Flood Early Warning System turns a warning into an action without a person in the loop. ESP A detects rising water and sleeps to save power, and ESP B combines that warning with its own sensor and a float switch to open the gate, sound the buzzer, and close the gate again once the water stays low. It uses seven course modules. Future work: sensor filtering and calibration, a secured MQTT connection, battery or solar power for ESP A, and phone notifications.
 
---
 
## 5. References
 
1. Espressif Systems, "ESP32 Series Datasheet." https://www.espressif.com/en/products/socs/esp32
2. Elec Freaks, "HC-SR04 Ultrasonic Ranging Module User Guide."
3. Amazon Web Services, "FreeRTOS Kernel Developer Documentation." https://www.freertos.org
4. OASIS, "MQTT Version 3.1.1," 2014. https://docs.oasis-open.org/mqtt/mqtt/v3.1.1/mqtt-v3.1.1.html
5. HiveMQ GmbH, "HiveMQ MQTT Broker Documentation." https://www.hivemq.com
6. N. O'Leary, "PubSubClient: Arduino Client for MQTT." https://pubsubclient.knolleary.net
7. B. Blanchon, "ArduinoJson Documentation." https://arduinojson.org
8. OpenJS Foundation, "Node-RED Documentation." https://nodered.org
9. FlowFuse Inc., "Node-RED Dashboard Documentation." https://dashboard.flowfuse.com
10. TowerPro, "MG996R High Torque Metal Gear Servo Datasheet."
 
