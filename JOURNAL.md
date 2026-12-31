---
title: "ATLAS"
github: "https://github.com/Akshobhyza/ATLAS"
description: "Meet ATLAS, an autonomous robot built to find, pickup, and sort objects with absolutely no human control. Combining custom manufacturing, programming, and artificial intelligence, ATLAS is designed as a compact bot made to make your life easier."
created_at: "2026-08-11"
total_time: "6h 42m"
---

# August 12, 2026: First journal, CAD
<!-- fabricate:entry 7781 -->

This is my first design of my autonomous rover, Atlas. In this session, I fully designed V1 of this robot. The chassis of the robot features a 4WD system with Skid-Steering. The drivetrain is powered by 4 seperate 12V motors, geared in a 3:7 ratio using 27 and 63 teeth herringbone gears. The actual base of the robot is made up of 1 flat plate, with a 25x25 grid of 3mm holes, spaced 10mm apart. The goal of this grid system was that the robot should be modular, meaning that you can use the same robot to do multiple things, by designing attachments that you can screw onto the chassis, making it extremely efficient at doing many different tasks. The robot is eventually going to be powered with a Raspberry Pi, controlling 2 arduinos, one for sensor information and another to control motors (drivetrain, servos, etc). The robot is going to use this modular design to mount a 4DoF robotic arm, which will be powered by 4 micro servos, and at it will also use Object Detection powered by the Raspberry-Pi Cam V2. At the end, the robot should be able to autonomously drive around whatever area you put it in, find loose objects on the ground, pick them up, and put them into a fixed location, while avoiding obstacles and ensuring the safety of people/animals around it. This is just a sneak peek at the potential of this robot, and in the future, I hope to make even more out of it. (sorry if this was a little wordy lol)

![](https://fabricate.hackclub-assets.com/6551b16c9c6d7e7b3d43df642745b2ef497b31e646a96809a2c5efbe3eeb8b93/image-png/image.png)

![](https://fabricate.hackclub-assets.com/653fd5801bd2b5312bd2b55185703ee48f782eccba385a75ea38e804a5163d0a/image-png/Screenshot%202026-08-12%20at%2011.04.58%E2%80%AFAM.png)

![](https://fabricate.hackclub-assets.com/afe0b1e456489908915e4b7960093c454b62b723c24b73b9440b10e487b34522/image-png/Screenshot%202026-08-12%20at%2011.05.58%E2%80%AFAM.png)

**Total time spent: 2h**

# August 19, 2026: Coding Raspberry pi
<!-- fabricate:entry 7780 -->

Devlog #2: I made the first version of object recognition with OpenCV on my Raspberry Pi 3B+. The goal of having object recognition on my robot is so that it knows when there is an object that it needs to pick up, and so that it can orient itself to the appropriate position to pick up the object, and pick it up precisely. Below are some pictures of the code that im running and the output:

![](https://fabricate.hackclub-assets.com/1e3a79f328c8cc2e9c5ca3f14c44a3f927df10f240203b5b8b2e6bac27ea024a/image-png/Screenshot%202026-08-19%20at%207.41.36%E2%80%AFPM.png)

![](https://fabricate.hackclub-assets.com/dc9074ce99ad08a98d4f14227cffde80f0c2dd9da0a2d7bdd0c586dabc43f224/image-png/Screenshot%202026-08-19%20at%207.43.06%E2%80%AFPM.png)

**Total time spent: 1h 6m**

# August 20, 2026: Made the schematic
<!-- fabricate:entry 7779 -->

Update: As required for funding, I made the schematic of the wiring for ATLAS. I started off with no prior knowledge about KiCad or even what a schematic Is, and in 2 hours, built a full schematic, checked it with electrical rules, connections, and all verifications, and now I have a working wiring diagram that will be helpful when building. Below is a picture of my schematic:

![](https://fabricate.hackclub-assets.com/a32f3e967210a8d6a7cf1281aec81ce447eacc27f486a85d695bb241cf559033/image-png/Screenshot%202026-08-20%20at%207.32.49%E2%80%AFPM.png)

**Total time spent: 2h 18m**

# December 31, 2026: Fixed the CAD
<!-- fabricate:entry 8672 -->

Today I realized that this robotic arm was not going to work because it simply did not have enough strength. it was built with many weak points and was powered only using cheap sg90 servo motors, which did not have the strength or accuracy needed to complete the tasks that I wanted it to do, so I reworked the arm and made it much sturdier and changed the motors to heavy duty MG996R servos because they have almost 8x the torque and are much more accurate under load.

![](https://fabricate.hackclub-assets.com/e30f9875bc37bfdffee73694d7e03ba444834545a6abe01caf73641a45404b58/image-png/Screenshot%202026-12-31%20at%2010.39.35%E2%80%AFAM.png)
![](https://fabricate.hackclub-assets.com/b1234e69055fd98741b4ac966182f4511717ca69cd10b391f4e260281eb6269c/image-png/Screenshot%202026-12-31%20at%2010.39.41%E2%80%AFAM.png)

**Total time spent: 1h 18m**
