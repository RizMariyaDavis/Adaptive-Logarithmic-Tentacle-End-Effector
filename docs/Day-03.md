# Day 3 – Firmware Development, PCB Assembly and Mechanical Improvements

After spending the first two days working on the mechanical and electronic designs, we finally moved towards making everything work together. Day 3 was mainly focused on firmware development, PCB assembly, and making a few important changes to our mechanical design based on what we observed.

### Getting Started with Firmware Development Using FirmGen

We started the day by moving into the software side of the project. Since our tentacle uses three independently controlled servo motors, we needed firmware that could control each servo and produce the required bending movements.

For this, we decided to use **FirmGen, an agentic AI firmware-generation tool developed by CraftifAI as part of its Orbit embedded-engineering suite**. It helps generate microcontroller firmware using hardware specifications, datasheets, and natural-language instructions.

Initially, we faced a small difficulty because RP2040 was not available as a supported platform in FirmGen. However, the hackathon organizers helped by building a platform for RP2040, allowing us to continue with our development.

We then uploaded our circuit schematic and started describing how we wanted the hardware to function. Through several iterations, discussions, and doubt-solving sessions, we gradually refined our requirements and understood how to frame the instructions properly.

One of the useful parts of this process was that we were not just generating code. We were also learning how the firmware interacted with our hardware, understanding the different configurations, and resolving questions that came up along the way.

After multiple rounds of refinement, we were able to obtain the firmware required to control our three servo motors independently.

### Designing the Pulley Base

While working on the software, we also continued with the mechanical development. We designed the base for the pulley system, which would hold the servo motors and support the complete pulley arrangement.

The base was designed to accommodate the servo mounting positions and provide a stable platform for the tendon-pulling mechanism. Once the design was completed, we prepared it for laser cutting.

### A Change in Our Tendon Material

During this stage, we also revisited one of our earlier material choices.

On Day 2, we had considered using desoldering wick as the tendon material. However, after evaluating its suitability for the mechanism, we realized that it introduced too much friction for the smooth movement we needed.

Since the tendons had to move freely through the tentacle during bending, this could affect the overall performance of the arm.

We therefore decided to switch to **fishing line** as the tendon material. Its smoother surface and flexibility made it a more suitable option for reducing friction and allowing easier tendon movement.

This was an important change because we realized that even a small material choice could make a significant difference in the movement of the entire mechanism.

### PCB Manufacturing, Soldering and Testing

Another major milestone on Day 3 was receiving the manufactured PCB.

The PCB that we had designed and submitted to Lions Circuit on Day 2 was now ready. We started assembling the board by soldering the required components and connections.

We populated the board with the components needed for our initial single-tentacle setup, including the GLYPH 2040 RP2040 development board connections and the servo motor interfacing components.

After completing the soldering, we moved on to testing the PCB to check whether the connections and assembled hardware were functioning as expected.

It was exciting to finally see our PCB design turn into an actual board that we could use for the project.

### Wrapping Up Day 3

Day 3 helped us move one step closer to having a working prototype. We made progress on the firmware using FirmGen, designed the laser-cut pulley base, identified the friction issue with our initial tendon material, and switched to fishing line for smoother movement.

We also received our manufactured PCB, completed the required soldering, and tested the assembled board.

One of the biggest lessons from the day was that developing a robotic mechanism involves continuous testing and improvement. Some design choices that seem suitable during the planning stage may need to be changed when we start considering how the actual mechanism will move.

With the firmware developed, the PCB assembled, and the mechanical design further refined, we were ready to move towards integrating the complete system and testing the tentacle's movement.
