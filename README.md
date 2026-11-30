# Autonomous Person Following with Pioneer 3-DX and NVIDIA Jetson TX2

**Computer vision · Embedded AI · ROS Melodic · Mobile robotics**

> **Project goal:** Enable a Pioneer 3-DX mobile robot to **detect, track, and autonomously follow a selected person**, maintaining a safe separation while accounting for obstacles and loss of visual contact.
>
> **Current status:** The person-detection and camera PTU-tracking prototypes have been demonstrated. Monocular distance estimation and direction/velocity control have been developed and tested in non-actuating stages. **End-to-end autonomous mobile following has not yet been validated.**

## Overview

This research and development project combines the **Pioneer 3-DX** differential-drive robot with an **NVIDIA Jetson TX2** for onboard visual perception. An **SSD-MobileNet V2** detector identifies people in frames from a CSI camera. A local UDP bridge transfers detections from the Python 3 inference environment to **ROS Melodic**. A pan–tilt unit (**PTU**) can move the camera to track the detected person.

The next part of the project estimates the person's distance and direction and computes bounded linear and angular velocity *proposals*. These proposals are currently evaluated in **dry-run mode**, not sent to the Pioneer motors. The long-term goal is reliable, obstacle-aware mobile person following.

## Hardware and software

| Component | Role |
|---|---|
| **Pioneer 3-DX** | Differential-drive mobile robot; future following platform |
| **NVIDIA Jetson TX2** | Embedded GPU for person detection and ROS processes |
| **CSI camera** | Image acquisition for the visual pipeline |
| **SSD-MobileNet V2 / TensorRT** | GPU-accelerated person detection and bounding boxes |
| **Pan–Tilt Unit (PTU)** | Camera orientation and visual target alignment |
| **LiDAR** | Intended obstacle sensing; **not currently validated as operational** |
| **Ubuntu 18.04 / ROS Melodic** | Robot middleware on the Jetson |
| **ROSARIA** | Pioneer base interface, tested independently |
| **Python 3.6 / Python 2.7 + localhost UDP** | Compatibility bridge between inference and the ROS environment |

*These versions describe the documented legacy Jetson environment, not a recommendation to install the same obsolete stack on a new computer.*

## System architecture

```text
CSI camera (1280 × 720)
        |
        v
SSD-MobileNet V2 + TensorRT (Jetson TX2)
        |
        v
Person bounding box / image center / confidence
        |
        v
Python 3 detector -- UDP 127.0.0.1:5005 --> Python 2 ROS bridge
                                                  |
                              +-------------------+-------------------+
                              |                                       |
                    /person/center                          /person/bbox
                    /person/visible                                |
                              |                           +---------+---------+
                              v                           |                   |
                     PTU tracking V2               A4 distance node   B1 direction node
                              |                           |                   |
                          /ptu/cmd                 /person/distance_m   direction error
                              |                           |                   |
                           FLIR PTU                  B2 linear          B3 angular
                                                    dry run              dry run
                                                        \                 /
                                                         \               /
                                                          v             v
                                                      B4 integrated dry run
                                                               |
                                                      /person/cmd_vel_dry_run
                                                               |
                                                         MONITORING ONLY

                    No connection from B4 to the live Pioneer /cmd_vel
```

**Important:** Camera-relative direction is not necessarily the direction relative to the Pioneer chassis when the PTU is rotated. A calibrated camera/PTU-to-base transformation and synchronized measurements are needed before base steering.

## Experimental progress

| Stage | What was demonstrated | Status |
|---|---|---|
| **Person detection** | SSD-MobileNet V2 initialized; 120 live camera frames processed at **15.39 cumulative FPS**, with recorded person confidence up to **0.97** | Demonstrated baseline |
| **ROS integration** | Local detection-to-ROS communication using `/person/center` and `/person/visible` | Demonstrated prototype |
| **PTU tracking** | Pan/tilt calibration, dry runs, and physical camera-tracking experiments | Demonstrated prototype; **V2 retained** |
| **A3: Distance calibration** | Preliminary inverse bounding-box-height model | Preliminary; repeatability limitations |
| **A4: Distance estimation** | ROS node produced numeric distance estimates; V2 adds filtering and validity checks | Initial node tested; V2 needs further validation |
| **B1: Direction estimation** | LEFT / CENTER / RIGHT classification from image-space error | Tested |
| **B2: Linear velocity** | Forward speed proposals, limits and invalid-data zeroing | **Dry-run only** |
| **B3: Angular velocity** | Positive and negative turn proposals, limits and zeroing | **Dry-run only** |
| **B4: Combined controller** | Integrates linear/angular proposals into a ROS `Twist` for monitoring | Prototype documented; full test results pending |
| **Autonomous person following** | Obstacle-aware, distance-regulated physical pursuit | **Not yet demonstrated** |

### Selected measured results

- **Person detection:** 120 frames, **15.39 FPS** average over the application loop (including capture and processing, **not** pure inference FPS).
- **Independent Pioneer motion test:** nominal 0.10 m forward request; **0.094 m final odometry displacement**. This is *not* a person-following result or independently measured physical travel.
- **A3 calibration:** with a stationary person at 3.0 m, bounding-box-height coefficient of variation was **0.43%** (versus **10.35%** in a more variable scene). The difference does not isolate a single causal factor.
- **A4 distance model:** preliminary constant **K = 1569.33 m·px**; sample estimated distances included **3.444, 3.494 and 3.536 m**. These were computational outputs, **not independently verified range-accuracy measurements**.
- **B2 linear controller:** proposed speeds up to **0.10 m/s**, with **0 m/s** on invalid distance.
- **B3 angular controller:** recorded proposals around **+0.145 rad/s** and **−0.181 rad/s**, within a configured **±0.20 rad/s** bound. No wheel movement was commanded by these dry-run controllers.

## Control concepts

### Distance estimation (preliminary)

The first approach estimates distance from person bounding-box height:

$$
\hat d = \frac{K}{h_b}, \qquad K = 1569.33\;\mathrm{m\cdot px}
$$

This simple monocular model is **sensitive to a person's height, posture, framing, PTU angle, and bounding-box errors**. It is not a substitute for verified metric ranging. A4 V2 introduces a five-sample median filter, multiple valid samples before acceptance, confidence checks and freshness diagnostics. The monitored range in the development notes was **2.8–4.2 m**; this is a *provisional software monitoring interval*, not proof of accurate ranging throughout it.

### Camera-relative direction

For image width $W=1280$ and horizontal bounding-box center $c_x$:

$$
e_x = \frac{c_x - W/2}{W/2} = \frac{c_x-640}{640}
$$

B1 classifies the person as **LEFT**, **CENTER**, or **RIGHT**. The report discusses hysteresis to reduce rapid state switching near the central threshold. Correct chassis-relative bearing must also incorporate the PTU pan orientation and camera calibration.

### Motion proposals (not physical actuation)

For a desired following distance $d_{\mathrm{ref}}=3.5\,\mathrm m$:

$$
v^* = \operatorname{clip}\!\left(K_v(\hat d-d_{\mathrm{ref}}),\,0,\,0.10\right)
$$

For the experimental camera-relative directional signal, the B3 dry-run uses a calibrated/sign-convention-dependent proportional relationship and a **±0.20 rad/s** angular bound. The original controller notes use $\omega^*=-K_\omega e_x$ with $K_\omega=0.50$; this is a *software test convention*, **not a validated robot-base steering law when the PTU turns**.

The integrated B4 prototype combines the proposals into `geometry_msgs/Twist` on **`/person/cmd_vel_dry_run`**, *never* the physical robot's `/cmd_vel`.

## ROS interface (development-stage)

| ROS topic | Meaning |
|---|---|
| `/person/center` | Image-space detection center; prototype `PointStamped` uses `z` for confidence, **not depth** |
| `/person/visible` | Detection visibility / validity flag |
| `/person/bbox` | Bounding-box data for distance estimation |
| `/person/distance_m` | Estimated distance in meters |
| `/person/distance_valid` | Distance-validity flag |
| `/person/distance_status` | Distance-estimator diagnostic state |
| `/person/direction_error` | Image-relative horizontal direction error |
| `/person/direction_valid` | Direction-data validity |
| `/person/linear_velocity_dry_run` | Proposed linear speed |
| `/person/angular_velocity_dry_run` | Proposed angular speed |
| `/person/cmd_vel_dry_run` | Combined **non-actuating** velocity proposal |
| `/joint_states` | PTU pan/tilt feedback |
| `/ptu/cmd` | PTU joint-position/speed requests; **can move real hardware** |

The exact message definitions and publication details depend on the corresponding prototype version. Some of the current data streams lack a common source timestamp; before physical deployment, they need consistent capture-time and stale-data handling.

## Reproducing the software experiments

The development reports describe these scripts and ROS interfaces. **This README does not assume that every script, model weight, ROS package, or launch file has already been committed to the repository.** Verify that the required files exist before following an example.

The documented Jetson workspace is `~/person_detection/`, with a `distance_estimation/` subdirectory for A4 and B1–B4 prototypes. Example *read-only* checks, from a configured ROS Melodic shell:

```bash
source /opt/ros/melodic/setup.bash
source ~/catkin_ws/devel/setup.bash  # if this workspace is installed

rostopic list | grep -E 'person|joint_states|ptu'
rostopic echo -n 1 /person/visible
rostopic echo -n 1 /person/distance_status
rostopic echo -n 1 /person/cmd_vel_dry_run
```

These commands **inspect ROS state only**. Starting the PTU driver or a tracker in movement-enabled mode can move physical hardware. Never connect dry-run velocity topics to the Pioneer base without a separate, validated safety and actuation design.

## Safety and known limitations

- **No verified LiDAR obstacle-avoidance pipeline** at this stage.
- **No completed end-to-end autonomous mobile person-following test.** The base remained stationary for A3–A4 / B1–B4 work.
- Monocular bounding-box height is affected by pose, occlusion, identity switching and camera motion; distance estimates are preliminary.
- Separate ROS topics may be received out of sync. Freshness, capture timestamps, and coordinated validity checks require improvement.
- The experimental camera-facing direction controller is not yet a calibrated robot-base bearing controller.
- A wired/power-constrained test setup and an unverified physical emergency-stop procedure preclude unsupervised base motion.
- PTU commands or software `hold` requests **do not constitute an emergency stop**.

## Roadmap

- [x] Run person detection on the Jetson TX2.
- [x] Connect detection outputs to ROS Melodic.
- [x] Calibrate and test PTU-based visual alignment (V2 currently retained).
- [x] Develop a preliminary monocular distance estimator.
- [x] Validate B1 direction and B2/B3 velocity proposals in dry-run experiments.
- [ ] Complete synchronized evaluation of A4 V2 and the integrated B4 controller.
- [ ] Improve target association, distance validation, timestamps and PTU-to-base transformations.
- [ ] Restore and validate obstacle sensing, range/stop safeguards and the physical test environment.
- [ ] Perform supervised, low-speed Pioneer following trials with independent ground-truth measurements.
- [ ] Quantitatively evaluate distance regulation, target reacquisition, latency and safety performance.

## Documentation and demonstrations

The project documentation contains the detailed Jetson recovery process, detector configuration, PTU calibration, experiment logs, mathematical models, controller development, and numerical results. If you publish the documents and demonstration videos in this repository, link them here using their **actual committed paths or public video URLs**. Avoid sharing sensitive network credentials or unredacted laboratory information.

## Project scope

This repository focuses on **person detection, PTU-based camera tracking, distance/direction estimation, and autonomous person following**. Fall detection is **not part of the current project scope**.

---

**Research status:** Work in progress. Results are prototype-level unless explicitly identified as measured and validated. Contributions, issue reports, and reproducible test suggestions are welcome.
