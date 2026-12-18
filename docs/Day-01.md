# Day 1 – Finding the Problem and Developing the Initial Idea

The first day of the hackathon began with exploring the different challenges provided to us. We were given a total of 10 problem statements, each addressing a different real-world engineering problem. After going through the available options and discussing their possibilities, we decided to work on **"Adaptive Robotic End-Effector Mechanisms for Industrial Automation."**

### Understanding the Problem

In industries, robotic arms are widely used for picking, placing, sorting, and handling materials. However, most conventional grippers are designed to handle specific types of objects. When the shape, size, weight, or surface of an object changes, the gripper may not be able to handle it effectively. This creates a need for different gripping mechanisms, increasing both cost and the time required to reconfigure robotic systems.

We found this problem interesting because we wanted to explore whether a single gripping mechanism could adapt to different objects without requiring major mechanical changes.

### Our Initial Idea – A Logarithmic Robotic Tentacle

After discussing the problem and exploring a few existing robotic gripper designs, we came up with the idea of developing an **Adaptive End Effector using a Logarithmic Robotic Tentacle**.

Instead of using a conventional rigid gripper with two or more jaws, we decided to experiment with a flexible, segmented tentacle structure. The idea was to make the tentacle bend around objects of different shapes and sizes, allowing it to achieve a more adaptive grip.

Our initial concept involved using three independently controlled servo motors, each connected to an individual tendon. These tendons would run through the tentacle and be controlled using a pulley-based mechanism. By varying the movement of each servo independently, we aimed to bend the tentacle in different directions and achieve the required gripping motion.

The overall objective was to develop a mechanism that could grasp, lift, and release objects with different geometries.

### Exploring Existing Designs and Mechanisms

Before moving into the actual design, we spent some time studying reference models of soft robotic grippers and tentacle-inspired mechanisms. We particularly focused on understanding how tendon-driven systems work, how pulleys can be used to control tendon movement, and how segmented structures can achieve flexible bending.

This research helped us get a clearer picture of the mechanical arrangement required for our project. It also gave us a direction for developing our own tentacle structure and its actuation mechanism.

### Identifying the Required Components

Once we had a basic understanding of how the mechanism would work, we started identifying the electronic components needed to build the prototype.

We decided to use three MG90S metal gear servo motors to independently control the three tendons. For the controller, we selected the GLYPH 2040 development board based on the RP2040 microcontroller.

We also identified the supporting components required for the power connections, servo interfacing, and hardware setup.

**Initial component list:**

| Component | Quantity | Cost |
|---|---:|---:|
| MG90S Metal Gear Micro Servo Motor | 3 | ₹897 |
| GLYPH 2040 RP2040 Development Board | 1 | ₹599 |
| 2×40 Male Pin Header | 1 | ₹44 |
| 220 µF 50 V Through-Hole Capacitor | 1 | ₹29 |
| Desoldering Wick | 2 | ₹198 |
| 2-Pin Screw Terminal (5.01 mm Pitch) | 1 | ₹29 |
| USB-A to USB-C Power-Only Cable | 1 | ₹199 |
| **Total** | | **₹1,995** |

### End of Day 1

By the end of the first day, we had moved from exploring different problem statements to having a clear direction for our project. We had selected the problem, developed the initial concept of a logarithmic tentacle-based adaptive end effector, explored reference mechanisms, and identified the components required to build the prototype.

Although the actual fabrication and implementation were yet to begin, Day 1 gave us the foundation to move forward with the mechanical design and development of our robotic tentacle.
