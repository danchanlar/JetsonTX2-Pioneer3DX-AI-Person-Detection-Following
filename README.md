# Safety-Aware Person Following for the Pioneer 3-DX

**Development and Experimental Validation · NVIDIA Jetson TX2 · ROS Melodic · Computer Vision · Sonar Monitoring**

> **Project status: Completed (software integration and experimental validation).** The delivered system integrates person detection, camera pan–tilt tracking, approximate monocular distance and direction estimation, person-following **dry-run** control, sonar obstacle monitoring, fail-closed STOP requests, independent ROS-level supervision, and a non-actuating Safety Gate. **Continuous autonomous person following was not demonstrated or approved for physical operation.**

## 1. Project overview

The Pioneer 3-DX is a differential-drive mobile robot controlled through ROSAria on an NVIDIA Jetson TX2. The project investigates a camera-based person-following architecture intended to maintain a **3.5 m target separation**, while giving precedence to obstacle monitoring and STOP conditions. SSD-MobileNet V2 identifies people in CSI-camera images; a localhost UDP bridge links the Python 3 inference process with legacy ROS Melodic/Python 2.7 nodes. The FLIR pan–tilt unit (PTU) was tested separately for camera alignment.

The project **ends at software-level integration and Safety Gate validation**, with earlier, distinct *supervised short physical motion* experiments. The final following output is not connected to the robot's wheel-velocity command topic.

## 2. Hardware and software

| Component | Purpose / tested status |
|---|---|
| Pioneer 3-DX | Differential-drive base; short, independently supervised motion trials completed |
| NVIDIA Jetson TX2 | Embedded detection and ROS processing |
| CSI camera (OV5693) | Visual input; 1280 × 720 frames in recorded detector experiments |
| SSD-MobileNet V2 / TensorRT | GPU-accelerated person detections and bounding boxes |
| FLIR PTU | Camera pan/tilt; V2 controller retained as experimental baseline |
| Pioneer ultrasonic sonars | 16 PointCloud points per message; obstacle monitoring tested |
| LiDAR | No verified working live scan; **not available as a validated obstacle sensor** |
| ROSAria | Sonar, odometry, motor-state/service and velocity interfaces |
| Ubuntu 18.04 / ROS Melodic | Documented legacy Jetson environment |
| Python 3.6 / Python 2.7 / UDP | Perception-to-ROS interoperability |
| External power cable | Constrains physical workspace and introduces cable-related hazards |

*These versions document the original environment; they are not installation recommendations for new systems.*

## 3. Final software architecture

```text
CSI Camera (Jetson TX2)
        |
        v
SSD-MobileNet V2 -> Bounding box / image center / confidence
        |
        v
Python 3 detector -> localhost UDP/JSON -> Python 2 ROS bridge
                                              |
                     +------------------------+---------------------+
                     |                        |                     |
                     v                        v                     v
              FLIR PTU V2           Direction estimation   Monocular distance
          (separate physical         (camera-relative)       estimation (K/h)
            PTU experiments)                 \                  /
                                              \                /
                                               v              v
                                        Dynamic following controller
                                        Target 3.5 m; DRY-RUN Twist
                                                      |
                                                      v
                                           B8.10 Safety Gate <----------+
                                                      |                 |
                                                      v                 |
                                           Gated DRY-RUN Twist          |
                                           Zero when STOP=True         |
                                                      ^                 |
                                                      |                 |
Pioneer sonars -> B8.5.3 sonar monitor -> B8.5.4 STOP integration -----+
   (16 points)       OBSTACLE / UNKNOWN        STOP on both states
                                                      |
                                                      v
                                  B8.5.5 independent ROS supervisor
                                  + motor state / odometry monitoring
                                                      |
                                                      v
                                  ROSAria disable_motors service on trip

NO connection from the gated dry-run Twist to /RosAria/cmd_vel.
Automatic physical stopping while moving was NOT validated.
```

**Interpretation:** The identifiers `B5.6`, `B8.5.3`, `B8.10`, etc. are **historical experiment/script identifiers**, not the current automatically numbered LaTeX section numbers. For section references in the report, use LaTeX `\label` / `\ref` rather than copying these identifiers as section numbers.

## 4. Development workflow and results

| Component | Evidence | Final assessment |
|---|---|---|
| Live person detection | 120 frames; **15.39 FPS** cumulative application throughput | Demonstrated; not pure model inference FPS |
| UDP-to-ROS integration | Person center, visibility and bounding-box publications | Demonstrated |
| PTU tracking | Supervised pan/tilt calibration and physical tracking prototypes | V2 retained; complete quantitative tracking accuracy not established |
| Monocular distance estimation | Preliminary **K = 1569.33 m·px**; three 3.5 m trials had estimated errors **0.059–0.393 m** | Computational pipeline verified; cross-run robustness limited |
| Following controller | Target distance **3.5 m**; bounded approach/turn commands; invalid inputs yield zero proposals | **Dry-run**, no wheel actuation |
| Separate supervised base tests | **0.050 m** odometry translation; **0.1043 rad** odometry rotation | Short physical motion demonstrated; not autonomous following |
| Sonar acquisition | **16 points/message**, approximately **10 Hz** | Verified ROS communication |
| Sonar obstacle detection | Near returns including **0.472 m**, **0.658 m**, **0.727 m** (separate trials) | Demonstrated at selected positions; not complete coverage |
| Sonar STOP integration | `OBSTACLE` and `UNKNOWN` both generate STOP requests | Verified, **observe-only** |
| Independent supervisor | **5/5** offline logic tests passed; ROSAria motor-disable service self-test successful | ROS-level logic validated; physical stop during motion not proven |
| STOP logger | **599 stationary samples over 30 s**; STOP true; motors reported disabled | No stopping latency/distance could be determined |
| Safety Gate | `BLOCK_SONAR_STOP` with zero gated velocities | Software blocking verified; not connected to base motors |
| Continuous autonomous following | No sustained, obstacle-aware physical following experiment | **Not validated; excluded from completed scope** |

### 4.1 Person perception and distance

The bounding-box based range approximation is:

$$
\hat d = \frac{K}{h_b}, \qquad K=1569.33\;\mathrm{m\,px}.
$$

The nominal monitored distance interval was **2.8–4.2 m**, but this is a software configuration, not a verified measurement-accuracy envelope. The detector's box height depends on posture, frame clipping, target identity, camera geometry, and visual conditions. Even internally stable runs produced different distance estimates at the same nominal 3.5 m reference.

The image-relative horizontal error is:

$$
e_x=\frac{c_x-640}{640}, \qquad W=1280.
$$

This value is **camera-relative**, not necessarily chassis-relative when the PTU rotates. Persistent identity association and complete camera/PTU/base geometric calibration were not established.

### 4.2 Dynamic following (non-actuating)

The B5.6 dry-run controller proposes forward and angular speeds using person direction, preliminary range estimates, and explicit validity checks. Its documented bounds are:

$$
0\le v\le0.05\;\mathrm{m/s}, \qquad |\omega|\le0.05\;\mathrm{rad/s}.
$$

The later Safety Gate applies tighter caps (**0.025 m/s** linear and **0.04 rad/s** angular), rejects stale/invalid inputs, and blocks all proposed movement when sonar STOP is active. **These are software command constraints, not independently established safe real-world operating limits.**

### 4.3 Sonar obstacle monitor and STOP request

The observation-only sonar monitor (`b8_5_3_sonar_obstacle_monitor.py`) subscribes to `/RosAria/sonar`. Its initial front-sector index selection (`0–7`) is a **working assumption**, not a physically verified sonar map. It calculates radial distances from reported PointCloud coordinates, uses a provisional **0.80 m** near-echo threshold and requires **two consecutive near-detection frames**.

It emits:

- `OBSTACLE` when a nearby echo is confirmed.
- `UNKNOWN` for missing, stale, insufficient or non-confirming evidence. **No near echo does not prove a clear swept path.**

The separate STOP integration (`b8_5_4_sonar_stop_integration.py`) uses a **fail-closed** policy:

```text
OBSTACLE -> STOP_REQUEST = True
UNKNOWN  -> STOP_REQUEST = True
STALE    -> STOP_REQUEST = True
MISSING  -> STOP_REQUEST = True
```

An actual diagnostic observation was:

```text
state=STOP_REQUEST
reason=SONAR_PATH_NOT_VERIFIED
sonar_status=UNKNOWN
age=0.21s
mode=OBSERVE_ONLY
no_actuation=true
```

The STOP integration **publishes a request, not a physical motor-braking action**. Because sonar coverage was not verified, the system never established a reliable `CLEAR` state that could authorize movement.

### 4.4 Independent supervisor and Safety Gate

The independent supervisor (`b8_5_5_sonar_supervisor.py`) observes sonar STOP, motor-state reports and odometry and can request `/RosAria/disable_motors` on a trip in protect mode. Its five **offline logic tests** passed. A ROS service self-test also returned successfully, but there is **no measured automatic stopping distance or latency while the robot was moving**. It is not an independently certified hardware emergency stop.

The Safety Gate (`b8_10_person_following_safety_gate.py`) receives dry-run controller proposals plus validity/freshness/STOP information and publishes only `/person/following_v1/cmd_vel_safety_gated`. Under sonar uncertainty, its observed status was **`BLOCK_SONAR_STOP`** and the output `Twist` had zero linear and angular speeds. The gated topic remains **disconnected** from the live `/RosAria/cmd_vel` actuator interface.

## 5. ROS interfaces

| Topic or service | Meaning |
|---|---|
| `/person/center`, `/person/visible`, `/person/bbox` | Camera detection information; some legacy messages lack original acquisition timestamps |
| `/person/distance_m`, `/person/distance_valid`, `/person/distance_status` | Preliminary monocular ranging and diagnostics |
| `/person/following_v1/cmd_vel_dry_run` | B5.6 non-actuating following proposal |
| `/person/following_v1/valid`, `/person/following_v1/status` | Following-controller validity and state |
| `/RosAria/sonar` | Sonar PointCloud |
| `/person/sonar_monitor/status`, `/person/sonar_monitor/detail` | Sonar classification and diagnostics |
| `/person/sonar_stop/request`, `/person/sonar_stop/detail` | Fail-closed STOP request and reason |
| `/person/following_v1/safety_gate/status` | Gate decision, e.g. `BLOCK_SONAR_STOP` |
| `/person/following_v1/cmd_vel_safety_gated` | **Non-actuating** gated `Twist` |
| `/RosAria/pose`, `/RosAria/motors_state` | Robot odometry and reported motor status |
| `/RosAria/disable_motors` | ROS service to request motor disable |
| `/RosAria/cmd_vel` | **Physical base actuation topic: NOT connected to the final dry-run output** |
| `/joint_states`, `/ptu/cmd` | PTU feedback and real PTU actuation interface |

The exact topics may depend on the version of a particular prototype; verify them against the running ROS graph and source files.

## 6. Reproducing read-only diagnostics

The following commands **inspect an already running ROS configuration**. They do not start the robot, enable motors, or authorize movement.

```bash
source /opt/ros/melodic/setup.bash
source ~/catkin_ws/devel/setup.bash

rostopic info /RosAria/cmd_vel
rostopic echo -n 1 /person/sonar_monitor/detail
rostopic echo -n 1 /person/sonar_stop/request
rostopic echo -n 1 /person/sonar_stop/detail
rostopic echo -n 1 /person/following_v1/safety_gate/status
rostopic echo -n 1 /person/following_v1/cmd_vel_safety_gated
rostopic echo -n 1 /RosAria/motors_state
```

Relevant implementation filenames, as documented in the Jetson workspace `~/person_detection/distance_estimation/`:

```text
b5_6_dynamic_person_following_dry_run.py
b8_5_3_sonar_obstacle_monitor.py
b8_5_4_sonar_stop_integration.py
b8_5_5_sonar_supervisor.py
b8_6_6_stop_validation_logger.py
b8_10_person_following_safety_gate.py
```

Scripts, ROS packages, weights and launch files must be checked for availability in the actual repository. Do not infer that every file described in the experimental report has been committed.

## 7. Safety boundaries and study limitations

- **Continuous autonomous person following was not tested.** The final velocity path is dry-run only.
- The **LiDAR was not operational as a validated live obstacle sensor**.
- Sonar returns detected nearby objects in selected tests, but **sensor orientation, acoustic coverage and obstacle clearance were not verified across the full swept path**. Low cables and some surfaces may be missed.
- The external power tether and existing furniture restrict the robot's available motion and require separate workspace management.
- The STOP request node operates in **observe-only** mode. A software STOP request is not proof of actuator braking.
- The independent supervisor passed logic tests but **physical stopping under motion, stopping latency and stopping distance remain unverified**.
- Monocular distance accuracy, target identity continuity, time synchronization, and camera-to-base transforms remain insufficiently validated for continuous following.
- The earlier supervised motor tests **must not be represented as end-to-end person-following experiments**.

The experiment was deliberately concluded rather than bypassing an unresolved sonar STOP condition.

## 8. Final deliverables and conclusions

**Completed:** embedded person detection; perception-to-ROS integration; experimental PTU tracking; preliminary monocular range and direction estimation; bounded following dry runs; sonar monitoring; fail-closed STOP integration; independently tested ROS-level supervisor logic; and Safety Gate blocking validation. A set of short, directly supervised base movements was also conducted separately.

**Not claimed:** certified stopping, reliable free-path authorization, complete obstacle avoidance, persistent target identification, or continuous autonomous human following.

The main result is a **documented modular software architecture whose final non-actuating control path inhibits commanded motion when sensor information is missing or unsafe**. This provides an experimentally grounded basis for future research, not a finished autonomous deployment.

## 9. Future work (not part of this completed project)

1. Calibrated, acquisition-time synchronized and identity-aware person tracking, bearing and distance estimation.
2. Verified sonar placement and full swept-path sensing coverage; potentially additional sensing or restoration of LiDAR.
3. Safe power-tether management or an appropriately engineered onboard power solution, plus verified workspace clearances.
4. Independent physical stopping validation, including measured response time and stopping distance.
5. Redesigned continuous-operation supervisor and progressively supervised physical person-following tests, only after those prerequisites are satisfied.

## 10. Documentation

The full LaTeX report contains the experiment chronology, controller mathematics, terminal logs, numerical results, validation evidence and limitations. Preserve original images, logs and controller revisions alongside it. When publishing source code, reports or demonstration videos, link only to their actual repository paths or verified public URLs, and avoid exposing laboratory credentials.

---

**Research status: Completed as a software integration and experimental validation study (December 2026).**
