## Introduction
This folder constains several subfolder and a file as follows:

| Subfolder name | Purpose |
|--------------|---------|
|[development_stages](software/development_stages)| In the early stage of development, I uploaded firmware by parts based on the different components such as MPU6050 and HC05 so that I can guarantee each part is functioning before proceeding, assiting with debug|
|[known_good_firmware](software/known_good_firmware)| Firmware versions that balanced on hardware. `good_ver1.c`: the first version to balance (40 s run). `good_ver2.c`: adds the live `y` (gyro-gain scale) and `b` (deadband compensation) commands used in the tuning sweeps; both default to off, so it behaves like ver1 until they are set|
|[tests_LQR](software/tests_LQR)| This contains the test result logs from after I changed the algorithm to LQR|
|[tests_PID](software/tests_PID)| This contains the readings printed on PuTTY from when I was using the PID algorithm|

> **Who did what.** The development_stages firmware was written by Claude, as I was new to C.
> In the LQR stage I wrote and integrated the firmware and ran every hardware test.
> Claude reviewed the code, helped analyse the logs (for example, finding the IMU lag mismatch) and suggested specific changes, which I implemented and tested.