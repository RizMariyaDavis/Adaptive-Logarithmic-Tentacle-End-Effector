# Day 4 – Final Assembly and Bringing the Tentacle to Life

After spending the previous three days working on the mechanical design, electronics, and firmware, Day 4 was all about bringing everything together. We finally received all the 3D-printed and laser-cut parts that we had designed, and it was time to assemble them into our actual prototype.

### Assembling the Mechanical Structure

We started by collecting all the fabricated components, including the segmented logarithmic tentacle, pulley mechanism, and the laser-cut base.

We assembled the different parts together and arranged the three MG90S servo motors in their designated positions. The fishing lines were then integrated into the tentacle as tendons and connected to the pulley mechanism.

With the mechanical assembly completed, we had our physical robotic tentacle ready for its first movement tests.

### Bringing the Tentacle to Life with Firmware

Once the assembly was ready, we moved on to the software integration. We used FirmGen to generate and refine the firmware required to control the three servo motors through our GLYPH 2040 RP2040 development board.

The main objective was to make the servo motors pull the tendons, producing the bending movement of the tentacle. By controlling the servo movements, we aimed to achieve the required tendon tension and make the tentacle bend in the desired direction.

After integrating the generated code with our hardware, we began working towards getting the tentacle to respond to the servo commands.

It was exciting to finally connect the mechanical structure we had designed with the electronics and firmware we had been developing throughout the hackathon.

### The Final Outcome

By the end of Day 4, we had brought together the major parts of our project:

- The 3D-printed logarithmic tentacle structure.
- The 3D-printed pulley mechanism.
- The laser-cut mounting base.
- Three independently controlled MG90S servo motors.
- Fishing-line tendons for transmitting the pulling force.
- The GLYPH 2040 RP2040-based control system.
- Firmware generated and refined using FirmGen.

What started as an idea from one of the ten hackathon problem statements had now taken the form of a physical robotic prototype.

### Wrapping Up the Hackathon

Looking back at these four days, the project was a continuous process of learning, designing, making decisions, and improving our initial ideas. From selecting the problem statement and studying existing mechanisms to designing the tentacle, developing the PCB, generating firmware, and assembling the prototype, every stage introduced something new for us to understand.

One of the most interesting parts of the experience was seeing how mechanical design, electronics, and embedded programming had to work together to make a single mechanism function.

Our final prototype represents our attempt to develop an adaptive robotic end effector using a logarithmic tentacle and tendon-driven actuation, with the potential to handle objects of different shapes and sizes.

The four-day hackathon gave us the opportunity to take an idea from concept to a physical prototype and gain practical experience in mechanical design, PCB development, embedded systems, and soft robotics.
