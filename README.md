# Multi-Environment Quadcopter Dynamics and Controls

Dynamic modelling and control of a quadrotor that operates across air and water, with a smooth transition through the interface between the two. Built in MATLAB/Simulink at IIT Madras.

## Overview

Most quadrotor models assume a single operating medium. This project models a **single vehicle, single dynamic equation, three media**: the rigid-body dynamics are extended with medium-dependent terms — added mass, hydrodynamic drag, buoyancy, and Coriolis effects — that blend linearly across a transition layer at the air-water interface. Separate controllers handle the aerial phase (Cartesian PID stack) and the aquatic phase (cylindrical PID, propellers reoriented for underwater thrust), with a mode selector switching between them based on altitude/depth.

The result is a single simulation that can track a reference trajectory continuously from flight, through water entry, to underwater navigation, and back. Terrestrial (rolling) locomotion is modelled conceptually as ongoing work but not yet integrated into the main simulation.

## Architecture

![Architecture diagram](architecture_diagram.png)

At a high level:

1. **Reference Trajectory** generates the desired position and yaw.
2. **Aerial Controller** and **Aquatic Controller** each compute motor commands for their own regime — a stacked PID for x/y/z/yaw in air, and a cylindrical (r, z, yaw) PID underwater.
3. **Mode Selector / Mode Shifter** picks (and blends across the transition layer) which controller's output actually drives the motors, based on current altitude.
4. **Medium-dependent parameters** (fluid density, drag, added mass, thrust/torque coefficients) are switched the same way, as a function of altitude.
5. **Unified Dynamic Model** combines rigid-body dynamics with these medium-dependent terms to compute net forces and moments.
6. **6-DOF integration** turns forces/moments into velocity, position, and attitude, which is fed back to the controllers and mode selector, and logged for visualization.

All of this is implemented as a single Simulink model, `Multimedium_Vehicle_final_position.slx`.

## Repository contents

| File | Description |
|---|---|
| `Multimedium_Vehicle_final_position.slx` | Main Simulink model: reference trajectory, aerial/aquatic controllers, mode switching, unified dynamics, 6-DOF integration. |
| `drone_animation.m` | Runs the simulation, then animates the resulting trajectory in 3D (air/water/land regions) and exports it to video. |
| `architecture_diagram.png` | High-level architecture diagram (this README). |
| `MMQ_Presentation.pdf` | Full write-up: modelling assumptions, controller derivations, and simulation results in each environment. |
| `mmq_traj.mp4` | Sample pre-rendered output of `drone_animation.m`. |

## How to run

**Requirements:** MATLAB with Simulink, and the Image Processing Toolbox (used to letterbox video frames).

1. Open this folder in MATLAB.
2. Run `drone_animation.m`.

This runs `Multimedium_Vehicle_final_position.slx` for 500 s of simulated time, then plays back a 3D animation of the resulting trajectory and saves it to `trajectory_recording.mp4` (falls back to `.avi` if MPEG-4 encoding isn't available, e.g. on Linux).

To change the reference trajectory, mode-switching altitude, or vehicle parameters, edit the corresponding blocks inside the Simulink model directly.

## Visualization

`drone_animation.m` renders:
- a blue water block and a brown land block, split along the x-axis, both spanning z = -30 to 0,
- the quadrotor as an assembled rigid body (base, legs, motors, propellers) driven by the logged position and Euler angles,
- the reference path and a growing trace of the actual flown trajectory,
- a live time/position subtitle, recorded frame-by-frame into an MP4.

`mmq_traj.mp4` is a sample recording showing what this looks like end to end, without needing to run the simulation first.

## Background

`MMQ_Presentation.pdf` has the full derivation of the unified dynamic equation, the aerial and aquatic controller designs, the transition strategy across the air-water interface, and simulation results (position control and trajectory tracking) for each environment individually and combined.

## Status

- Aquatic x-y control has known steady-state fluctuations that are being addressed.
- Terrestrial (rolling) dynamics are modelled on paper but not yet in the Simulink model.
- Porting the control algorithms to a physical vehicle is planned.
