# Six-actuator tensegrity robot · ISSAI

**C++ and Arduino firmware for a research prototype at the Institute of Smart Systems and Artificial Intelligence, Nazarbayev University.** I led the firmware work during my May–July 2024 robotics internship. The team was studying an assistive platform for early intervention in children with cerebral palsy.

Six linear actuators move a shared platform. If one actuator reaches its target early and immediately starts the next move, the platform can drift away from the intended trajectory. The firmware gives each actuator a sequence of positions and lets selected waypoints act as synchronization points.

## Following a trajectory

The clearest entry point is [adastra_optimized_final.cpp](adastra_optimized_final.cpp).

1. **Represent the motion.** A `Trajectory` holds a sequence of `Point` objects. Each point carries a target position and a flag indicating whether the actuator should wait there.
2. **Read the position.** The firmware reads potentiometers on six analog channels. Each actuator associates its sensor with a motor-driver output and a trajectory.
3. **Correct the error.** `updateActuatorSetpoint` compares the latest reading with the current target. The controller output determines how the actuator moves toward that target.
4. **Coordinate the next move.** At a locking point, the routine checks that all six actuators are within tolerance before advancing.
5. **Log the motion.** The main loop streams six comma-separated sensor readings over Serial.

## Validation

In our closed-loop tests, actuator position error stayed **below 5% of the target**. I also built a Python pipeline to compare live actuator readings with OptiTrack motion capture of the platform. The percentage refers to actuator position error. It does not quantify the platform's 3D tracking error or a clinical outcome.

## Repository guide

| File | Contents |
| --- | --- |
| [adastra_optimized_final.cpp](adastra_optimized_final.cpp) | Trajectory representation, feedback control, synchronization and the six-channel loop |
| [adastra_pid_traj.cpp](adastra_pid_traj.cpp) | Earlier control and telemetry experiments |
| [raspinovka.yaml](raspinovka.yaml) | Pin assignments and embedded development notes |
| [Mechanical model](arnur.STL) · [Part 2](arnur_part2.STL) | Prototype geometry, with additional revisions in the repository root |

This is a lab archive. The firmware variants are separate experiments. The optimized sketch includes Arduino and ArduinoSTL headers, and the pin assignments and calibration are specific to the prototype. The Python comparison pipeline and the motion-capture recordings are outside this archive.
