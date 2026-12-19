# Day 2 – Bringing Our Idea to Life: 3D Designing and PCB Development

After finalizing our project idea on Day 1, we started working on turning that idea into something real. Most of the second day went into designing the tentacle, figuring out how its pulley mechanism would work, and developing a PCB to control the entire system.

### Designing the Tentacle

We began by creating the 3D model of our logarithmic tentacle. Our main aim was to design a structure that could bend easily and wrap around objects of different shapes and sizes.

We went with a segmented design in which the diameter gradually decreases towards the tip, giving the tentacle its characteristic shape. Getting the structure right was important because we wanted the segments to move smoothly without restricting the bending motion.

We also had to think about what materials could be used inside the tentacle. After exploring a few possibilities, we decided to use desoldering wick as the tendons, which would transmit the pulling force from the pulley system. For the backbone, we considered using a shoelace or a similar flexible material that could hold the segments together while still allowing them to bend.

### The Challenging Part – Designing the Pulley System

Once we had a basic tentacle design, the next big challenge was figuring out how to make it move.

Our plan was to use three MG90S servo motors, with each motor controlling one tendon through a pulley mechanism. The idea was simple, but getting the dimensions right was not that easy.

We needed to figure out how much the tendons had to move to achieve the required bending. This meant calculating the tendon displacement first and then deciding the appropriate pulley radius.

After working through the calculations, we arrived at an estimated tendon travel of around **10 cm**. We used this value as a reference while designing the pulley system.

Another important thing we figured out was how the three tendons should work together. To bend the tentacle in a particular direction, one tendon needs to be pulled while the other two are allowed to loosen. This allows the tentacle to bend towards the required direction instead of restricting its movement.

After working through these details, we created the 3D model of the pulley system and included dedicated mounting spaces for all three MG90S servo motors.

### Designing a PCB for Future Expansion

While working on the mechanical design, we also started developing the PCB for controlling the tentacle.

One thing we wanted to keep in mind was future expansion. Instead of making a PCB that could control only one tentacle, we decided to design it in a way that could support up to three tentacles.

We selected the GLYPH 2040 RP2040 development board as the main controller and designed the PCB around its footprint.

The board included:
- Footprint for the GLYPH 2040 RP2040 development board.
- Connections for up to 9 servo motors (3 per tentacle).
- Three capacitor footprints for power supply stabilization.
- 5V, 2A external power supply connection points.

Even though the PCB was designed for three tentacles, we planned to initially use only three servo connections and one capacitor for controlling our single tentacle. The remaining connections would allow us to expand the system in the future without having to redesign the entire PCB.

Once we completed the PCB layout, we generated the Gerber files and sent them to **Lions Circuit** for manufacturing. This was an important step because our electronic design was now moving from the software stage towards an actual hardware implementation.

### Wrapping Up Day 2

Day 2 was quite challenging, especially when it came to figuring out the pulley dimensions and the tendon displacement required for proper bending. We had to consider how the mechanical parts would work together rather than designing each component separately.

By the end of the day, we had completed the initial 3D designs of the tentacle and pulley mechanism, worked out the servo mounting arrangements, and finished the PCB layout with provisions for future expansion. We had also generated the Gerber files and sent the PCB design for manufacturing.

It felt like we were finally moving beyond just discussing an idea. We now had actual designs for the mechanical structure and electronics that would bring our adaptive robotic tentacle to life.
