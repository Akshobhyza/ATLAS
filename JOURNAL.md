---
title: "ATLAS"
github: "https://github.com/Akshobhyza/ATLAS"
description: "Meet ATLAS, an autonomous robot built to find, pickup, and sort objects with absolutely no human control. Combining custom manufacturing, programming, and artificial intelligence, ATLAS is designed as a compact bot made to make your life easier."
created_at: "2026-08-11"
total_time: "20h 57m"
---

# August 12, 2026
<!-- fabricate:entry 7781 -->

This is my first design of my autonomous rover, Atlas. In this session, I fully designed V1 of this robot. The chassis of the robot features a 4WD system with Skid-Steering. The drivetrain is powered by 4 seperate 12V motors, geared in a 3:7 ratio using 27 and 63 teeth herringbone gears. The actual base of the robot is made up of 1 flat plate, with a 25x25 grid of 3mm holes, spaced 10mm apart. The goal of this grid system was that the robot should be modular, meaning that you can use the same robot to do multiple things, by designing attachments that you can screw onto the chassis, making it extremely efficient at doing many different tasks. The robot is eventually going to be powered with a Raspberry Pi, controlling 2 arduinos, one for sensor information and another to control motors (drivetrain, servos, etc). The robot is going to use this modular design to mount a 4DoF robotic arm, which will be powered by 4 micro servos, and at it will also use Object Detection powered by the Raspberry-Pi Cam V2. At the end, the robot should be able to autonomously drive around whatever area you put it in, find loose objects on the ground, pick them up, and put them into a fixed location, while avoiding obstacles and ensuring the safety of people/animals around it. This is just a sneak peek at the potential of this robot, and in the future, I hope to make even more out of it. (sorry if this was a little wordy lol)

![](https://fabricate.hackclub-assets.com/6551b16c9c6d7e7b3d43df642745b2ef497b31e646a96809a2c5efbe3eeb8b93/image-png/image.png)

![](https://fabricate.hackclub-assets.com/653fd5801bd2b5312bd2b55185703ee48f782eccba385a75ea38e804a5163d0a/image-png/Screenshot%202026-08-12%20at%2011.04.58%E2%80%AFAM.png)

![](https://fabricate.hackclub-assets.com/afe0b1e456489908915e4b7960093c454b62b723c24b73b9440b10e487b34522/image-png/Screenshot%202026-08-12%20at%2011.05.58%E2%80%AFAM.png)

**Total time spent: 1h 57m**

# August 19, 2026
<!-- fabricate:entry 7780 -->

Devlog #2: I made the first version of object recognition with OpenCV on my Raspberry Pi 3B+. The goal of having object recognition on my robot is so that it knows when there is an object that it needs to pick up, and so that it can orient itself to the appropriate position to pick up the object, and pick it up precisely. Below are some pictures of the code that im running and the output:

![](https://fabricate.hackclub-assets.com/1e3a79f328c8cc2e9c5ca3f14c44a3f927df10f240203b5b8b2e6bac27ea024a/image-png/Screenshot%202026-08-19%20at%207.41.36%E2%80%AFPM.png)

![](https://fabricate.hackclub-assets.com/dc9074ce99ad08a98d4f14227cffde80f0c2dd9da0a2d7bdd0c586dabc43f224/image-png/Screenshot%202026-08-19%20at%207.43.06%E2%80%AFPM.png)

**Total time spent: 1h 6m**

# August 20, 2026
<!-- fabricate:entry 7779 -->

Update: As required for funding, I made the schematic of the wiring for ATLAS. I started off with no prior knowledge about KiCad or even what a schematic Is, and in 2 hours, built a full schematic, checked it with electrical rules, connections, and all verifications, and now I have a working wiring diagram that will be helpful when building. Below is a picture of my schematic:

![](https://fabricate.hackclub-assets.com/a32f3e967210a8d6a7cf1281aec81ce447eacc27f486a85d695bb241cf559033/image-png/Screenshot%202026-08-20%20at%207.32.49%E2%80%AFPM.png)

**Total time spent: 2h 18m**

# August 28, 2026
<!-- fabricate:entry 7777 -->

********THE ARM WORKS!******** Update: after another 5 Hours of work, my robotic arm now works ***extremely smoothly and precisely.*** No matter where you put an object that is an acceptable size (fits in the claw), if it is in the cameras FOV, the arm can pick it up. It does this using ***inverse kinematics*** and ***trigonometry*** to calculate the position that each servo needs to be at to grab the object. Below is a video of the robotic arm picking up a light roll of double sided tape (and if the video doesn't work then a photo):

![](https://fabricate.hackclub-assets.com/7e929161e43e58a095d2a4fcf51eaac7b07cbf39961e96cdc6f7be6fd973701c/video-quicktime/IMG_2384.mov)

![](https://fabricate.hackclub-assets.com/2ba1f93b03ff113ec3e5567b76339248322179846d58d5423909dc1e652d82c1/image-jpeg/F4C7C281-FDDC-44A5-AB2D-1798545DF000_1_106_c.jpeg)

**Total time spent: 5h 38m**

# October 4, 2026
<!-- fabricate:entry 7776 -->

Its been 10 hours since the last devlog, and a lot has changed. Firstly, I changed out my drivetrain from a 4wd with motors that had only 0.2kgcm of torque at 22000 rpm (way too much) to a 2wd with 2 motors that have 12.4kgcm of torque that spin at 100rpm, which is perfect for this robot. This change also prompted a redesign of the whole chassis, which i made and printed out. The next step to this is to wire up my arm, pi, arduino, and battery.

![](https://fabricate.hackclub-assets.com/a7f6def177d657c5f8e2747ae45e2e1aa35e5eb52b01cbdbaccabffa3e910874/image-jpeg/IMG_1074.jpeg)

![](https://fabricate.hackclub-assets.com/7d4ee946b8921da64383aed2e625aa037a4ac68762552f120edca3ed5b9f0b76/image-jpeg/IMG_1073.jpeg)

**Total time spent: 9h 58m**
