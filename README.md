# Adaptive End Effector – Logarithmic Robotic Tentacle

**Hardware Hackathon 4.0 | Adaptive Robotic End-Effector Mechanisms for Industrial Automation**

## 1. Project Overview

Conventional robotic grippers are generally designed to handle objects of specific shapes and sizes. However, in industrial environments, objects can vary significantly in their geometry, dimensions, weight, and surface characteristics. This makes it difficult for a single conventional gripper to handle different objects efficiently.

To explore an alternative approach, we developed an **Adaptive End Effector using a Logarithmic Robotic Tentacle**.

Our project uses a flexible, segmented tentacle structure controlled by three independently operated servo motors. Each servo motor pulls an individual tendon through a pulley-based mechanism, allowing the tentacle to bend in different directions.

Instead of relying on rigid gripping jaws, the tentacle is designed to adapt its shape around objects, providing a more flexible approach to robotic grasping.

The primary objective is to develop a mechanism capable of grasping, lifting, and releasing objects of different shapes and sizes.

## 2. Problem Statement

### Adaptive Robotic End-Effector Mechanisms for Industrial Automation

Industrial robotic arms often require specialised end effectors for handling different materials, geometries, weights and surface characteristics. Conventional grippers designed for a single application limit the flexibility of robotic systems and increase the cost and downtime associated with changing production requirements.

Our project explores the development of an adaptive robotic end effector that can accommodate variations in object shape and size without extensive mechanical reconfiguration.

## 3. Our Approach

We chose a logarithmic tentacle-inspired design to explore a more flexible gripping mechanism.

The system consists of a single segmented tentacle with three independently controlled tendons. Each tendon is connected to a servo motor through a pulley mechanism.

The working concept is based on differential tendon movement:

- Pulling one tendon creates bending towards its direction.
- The other two tendons are allowed to loosen to accommodate the movement.
- By independently controlling the three servo motors, different bending directions can be achieved.
- Coordinated tendon movement allows the tentacle to adapt around an object.

We selected fishing line as the tendon material to reduce friction and allow smoother movement through the tentacle.
<img width="830" height="1012" alt="image" src="https://github.com/user-attachments/assets/eeee2c89-1eb0-47cc-9949-ac9b5d8f1dac" />

## Target Users

The adaptive robotic tentacle is designed for applications where conventional rigid grippers may struggle to handle objects with different shapes, sizes, and surface characteristics.

Potential target users include:

- **Manufacturing and Industrial Automation:** Industries looking for flexible gripping solutions to handle objects with varying geometries on production and assembly lines.
- **Warehouse and Logistics Operations:** Automated material-handling systems that need to pick and move objects of different shapes and sizes.
- **Robotics and Research Institutions:** Students, researchers, and robotics developers exploring soft robotics, tendon-driven mechanisms, and adaptive gripping technologies.
- **Agriculture:** Agricultural automation systems that require gentle handling of fruits, vegetables, and other delicate objects.
- **Rescue and Disaster Management Teams:** Robotic systems designed to retrieve objects from narrow, confined, or difficult-to-reach spaces.
- **Drone and Aerial Robotics Developers:** Developers exploring lightweight robotic grippers for aerial object retrieval and handling.
- **Educational Institutions and Makers:** Students and hobbyists interested in experimenting with flexible robotic mechanisms, embedded systems, and 3D-printed robotic designs.

The system can be further developed for applications requiring adaptable, lightweight, and flexible object-gripping mechanisms.

## 4. System Architecture

The prototype consists of three main sections:

### Mechanical System

- 3D-printed logarithmic segmented tentacle.
- Three tendon pathways.
- 3D-printed pulley mechanism.
- Servo motor mounting arrangement.
- Laser-cut base for supporting the pulley system.

  <img width="1280" height="960" alt="image" src="https://github.com/user-attachments/assets/08e64d7c-6369-40f9-a817-144e01be185c" />
  <img width="1600" height="1200" alt="image" src="https://github.com/user-attachments/assets/a31fe4ee-3458-4d2f-bccd-73afbc324839" />



### Electronic System

- GLYPH 2040 RP2040 development board.
- Three MG90S metal gear servo motors.
- Custom-designed PCB.
- Capacitor for servo supply stabilization.
- External 5V power supply connection.

  <img width="303" height="367" alt="image" src="https://github.com/user-attachments/assets/a79f2f8c-9f4f-48c5-9abf-797b0d13ae9f" />
  <img width="376" height="506" alt="image" src="https://github.com/user-attachments/assets/29b45333-fea9-4ad5-adde-36569e0497f4" />
  <img width="1280" height="960" alt="image" src="https://github.com/user-attachments/assets/b272e95a-e098-4744-afd7-274d4c6b90e4" />


### Software System

- Firmware developed using FirmGen-CraftifAI
- Independent servo motor control.
- Tendon movement and bending control.
<img width="1600" height="955" alt="image" src="https://github.com/user-attachments/assets/3a0a7a3d-b272-4210-b6bf-cb073570a683" />



## 5. Hardware Components – Bill of Materials

| Component | Quantity | Cost |
|---|---:|---:|
| MG90S Metal Gear Micro Servo Motor | 3 | ₹897 |
| GLYPH 2040 RP2040 Development Board | 1 | ₹599 |
| 2×40 Male Pin Header | 1 | ₹44 |
| 220 µF 50 V Capacitor | 1 | ₹29 |
| Desoldering Wick | 2 | ₹198 |
| 2-Pin Screw Terminal (5.01 mm) | 1 | ₹29 |
| USB-A to USB-C Power-Only Cable | 1 | ₹199 |
| Male Header Pins | 2 | ₹48 |
| Female Header Pins | 2 | ₹48 |
| Female 2-Pin JST Cable | 1 | ₹49 |
| **Total** | | **₹2,140** |

**Total listed component cost: ₹2,140**

### Additional Mechanical Materials
- 3D-printing filament for the tentacle and pulley.
- Fishing line for tendon actuation.
- Flexible backbone material.
- Laser-cut base material.

*Note: The total includes the listed electronic and supporting components. Mechanical fabrication costs are not included.*

## 6. PCB Design

One of the important design decisions was to make our PCB expandable.

Although our initial prototype uses only one tentacle, we designed the PCB to support up to three tentacles in the future.

The PCB was designed around the GLYPH 2040 RP2040 development board and includes:

| PCB Feature               | Provision                |
| ------------------------- | ------------------------ |
| Microcontroller footprint | GLYPH 2040 RP2040        |
| Servo connections         | 9 (3 per tentacle)       |
| Capacitor footprints      | 3                        |
| External power input      | 5V, 2A connection points |

For the initial implementation, we use only three servo connections and one capacitor to control a single tentacle.

The PCB design was completed, Gerber files were generated, and the board was manufactured by Lions Circuit. The required components were subsequently soldered onto the PCB and the board was tested.

- [PCB Layout (.KiCad PCB)](pcb/silicore.kicad_pcb)
- [PCB Gerber File (.ZIP)](pcb/pcb_design.zip)
- [PCB Folder](pcb/)

<img width="1067" height="567" alt="Screenshot 2026-12-19 114440" src="https://github.com/user-attachments/assets/bf4129ce-ea4c-4ac0-b3ea-3fde44ce9998" />
<img width="463" height="582" alt="Screenshot 2026-12-19 115530" src="https://github.com/user-attachments/assets/b31a5c2d-756e-4f21-bd54-49cc90ef2ed9" />


## 7. Mechanical Design and CAD

The mechanical structure was designed using 3D modelling software.

The major CAD components include:

1. **Logarithmic Tentacle:** A segmented structure with gradually decreasing diameter towards the tip.
2. **Pulley Mechanism:** Designed to convert servo rotation into tendon-pulling movement.
3. **Servo Mounting:** Dedicated mounting positions for three MG90S servo motors.
4. **Laser-Cut Base:** A supporting structure for mounting the pulley system.

During the pulley design, we calculated the required tendon displacement and used an estimated travel of approximately 7 cm as a reference for determining the pulley dimensions.

<img width="1600" height="955" alt="image" src="https://github.com/user-attachments/assets/f83a37bf-2498-4039-b8a6-c5b6fdd78900" />
<img width="1600" height="955" alt="image" src="https://github.com/user-attachments/assets/dc694b47-0a47-48c0-ac4d-146a48aa0ff8" />


### CAD Files

- [Complete CAD Assembly (.STEP)](cad/cad_complete.step.step)
- [Laser-Cut Design (.DXF)](cad/laser_cut.dxf)
- [Pulley System (.STL)](cad/pulley_system.stl)
- [Servo Holder (.STL)](cad/servo_holder.stl)
- [Soft Tentacle (.STL)](cad/soft_tentacle.stl)
- [CAD Folder](cad/)

## 8. Firmware Development – FirmGen

We used **FirmGen by CraftifAI**, an agentic AI firmware-generation tool from its Orbit embedded-engineering suite, to assist with firmware development.

Initially, RP2040 was not available as a supported platform in FirmGen. With the help of the hackathon organizers, an RP2040 platform was made available, allowing us to continue the development process.

We uploaded our hardware schematic and provided natural-language instructions describing the expected functionality.

Through multiple iterations and doubt-solving sessions, we refined our requirements and generated the firmware for controlling the three servo motors.

The generated firmware was used to control the tendon-pulling mechanism and produce the required tentacle bending movements.
  <img width="1600" height="900" alt="image" src="https://github.com/user-attachments/assets/aa4dc91c-2714-4284-9d84-0045b29b43f7" />

  <img width="1600" height="900" alt="image" src="https://github.com/user-attachments/assets/3ee30b22-ffb5-4f73-99bf-4208aa05e974" />

### Firmware Files

- [Firmware source code](code/)
- [FirmGen exported chat](code/FirmGen-Export/)
- [FirmGen task list screenshots](docs/images/)

## 9. How to Build the Project

The following steps describe the overall prototype development process.

**Step 1 – Fabricate the Mechanical Parts**

3D-print the segmented tentacle and pulley mechanism using the provided CAD models.

**Step 2 – Prepare the Base**

Laser-cut the base according to the design files and prepare the mounting arrangement.

**Step 3 – Assemble the Tentacle**

Connect the tentacle segments using the selected flexible backbone material and route the three fishing-line tendons through their respective pathways.

**Step 4 – Assemble the Pulley System**

Mount the three MG90S servo motors in their designated positions and connect the tendons to the pulley mechanism.

**Step 5 – Assemble the Electronics**

Solder the required components onto the custom PCB and connect the GLYPH 2040 RP2040 development board.

**Step 6 – Connect the Power Supply**

Connect the external 5V supply to the designated PCB power input and establish the servo and controller connections according to the circuit schematic.

**Step 7 – Upload the Firmware**

Use the generated FirmGen firmware to program the RP2040 controller.

**Step 8 – Test the Movement**

Test the individual servo movements and observe how tendon pulling produces the required bending motion.

## 10. Repository Structure

```text
Hardware_Hackathon4.0_Adaptive-Logarithmic-Tentacle-End-Effector/
│
├── cad/
│   ├── README.md
│   ├── cad_complete.step.step
│   ├── laser_cut.dxf
│   ├── pulley_system.stl
│   ├── servo_holder.stl
│   └── soft_tentacle.stl
│
├── code/
│
├── docs/
│   ├── Day-01.md
│   ├── Day-02.md
│   ├── Day-03.md
│   └── Day-04.md
│
├── pcb/
│   ├── README.md
│   ├── pcb_design.zip
│   └── silicore.kicad_pcb
│
└── README.md


## 11. Four-Day Development Journey

Our project evolved through four days of designing, experimenting and building.

| Day   | Development                                                                                      |
| ----- | ------------------------------------------------------------------------------------------------ |
| Day 1 | Problem identification, concept development, reference research and component selection.         |
| Day 2 | Tentacle CAD design, pulley calculations, PCB design and Gerber generation.                      |
| Day 3 | FirmGen firmware development, laser-cut base design, tendon material selection and PCB assembly. |
| Day 4 | Mechanical fabrication, final assembly and firmware integration.                                 |

- [Day 1 – Problem Selection and Initial Concept](docs/Day-01.md)
- [Day 2 – Mechanical Design and PCB Development](docs/Day-02.md)
- [Day 3 – Firmware Development and PCB Testing](docs/Day-03.md)
- [Day 4 – Assembly and Integration](docs/Day-04.md)


## 12. Project Gallery

<img width="720" height="1280" alt="image" src="https://github.com/user-attachments/assets/1422bad7-a5c1-45a9-a656-398073570a27" />
<img width="960" height="1280" alt="image" src="https://github.com/user-attachments/assets/c12b522a-5549-4af3-9dda-4cbd7703a950" />
<img width="960" height="1280" alt="image" src="https://github.com/user-attachments/assets/a48eb5bb-17db-49ba-aa31-f7ec09d2cdee" />
<img width="717" height="1600" alt="image" src="https://github.com/user-attachments/assets/64c53b82-68f0-404f-adaf-96b00309faf1" />




## 13. Project Demonstration

A short demonstration of our robotic tentacle, showing its mechanical structure, servo actuation and bending mechanism.

**Demo Video:** https://youtube.com/shorts/aME6i-YcByg?si=jace-nBHKDRYCYLc

## 14. Current Limitations and Future Improvements

The current prototype represents our initial implementation of a tendon-driven adaptive robotic end effector. While the design provides a foundation for flexible gripping, there are several opportunities to improve its capabilities and explore new applications in future versions.

Some of the improvements and possible extensions include:

- **Gripping Force Control:** Integrating force sensors to regulate gripping pressure and prevent damage to delicate objects.
- **Object Detection:** Using cameras or sensors to identify object shapes, sizes, and positions before gripping.
- **Grasp Verification:** Adding sensors to confirm whether an object has been successfully gripped, lifted, or released.
- **Multi-Tentacle Expansion:** Using the expandable PCB design to control up to three tentacles, allowing objects to be held more securely from multiple directions.
- **Improved Motion Control:** Developing more precise tendon coordination and bending algorithms for smoother and more controlled movements.
- **Material Optimization:** Exploring flexible materials such as **TPU (Thermoplastic Polyurethane)** for 3D printing the tentacle segments, improving flexibility, durability, and adaptability.
- **Vacuum Suction Integration:** Adding vacuum-based suction cups at the end of the tentacle or as an additional gripping mechanism. This could make it easier to pick up flat objects such as sheets, cards, and other objects that are difficult to grip using mechanical bending alone.
- **Multiple-Arm Gripping:** Expanding the design to use multiple tentacles working together, making it easier to grasp larger, irregularly shaped, or heavier objects.
- **Rescue and Drone Applications:** Exploring the use of lightweight, flexible tentacle-based grippers in rescue operations, where they could help retrieve objects from narrow or difficult-to-reach spaces. They could also be integrated with drones for object retrieval and handling in areas that are difficult for humans to access.

These improvements could help develop the prototype into a more versatile gripping system with potential applications in industrial automation, object handling, rescue operations, and aerial robotics. 

## 15. Acknowledgements

We would like to thank the Hardware Hackathon 4.0 organizers and mentors for providing us with the opportunity, resources and technical guidance to develop this project.

We also acknowledge the support provided by the FirmGen team and CraftifAI during firmware development, particularly in enabling the RP2040 platform for our implementation.

PCB fabrication was carried out with Lions Circuit.

---

**Project:** Adaptive End Effector – Logarithmic Robotic Tentacle

**Hackathon:** Hardware Hackathon 4.0

**Repository:** Hardware_Hackathon4.0_AdaptiveLogarithmicTentacle
