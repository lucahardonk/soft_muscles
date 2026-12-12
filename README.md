# Soft Muscles

Pneumatic artificial muscles, light and precisely controllable, that we developed and tested to bring the forgotten world of artificial muscles back to life.

![Type: Collaboration](https://img.shields.io/badge/Type-Collaboration-blue)
![Status: Working prototype](https://img.shields.io/badge/Status-Working%20prototype-orange)
![Category: Robotics](https://img.shields.io/badge/Category-Robotics-red)
![Arduino](https://img.shields.io/badge/Arduino-00878F?logo=arduino&logoColor=white)
![Raspberry Pi](https://img.shields.io/badge/Raspberry%20Pi-A22846?logo=raspberrypi&logoColor=white)
![Pneumatics](https://img.shields.io/badge/Pneumatics-lightgrey)

![Soft Muscles poster: an artificial muscle scaled to an arm lifting a cordless power drill, the pressure and sensing rig, and the contracted muscle](project_poster.png)

▶️ [Watch the demo on YouTube](https://youtu.be/G58l4q06AY4)

## 📚 Contents

- [Project Description](#project-description)
- [How it works](#operation)
- [Technology and engineering decisions](#technology)
- [File guide](#files)
- [Project photos](#photos)
- [Videos](#videos)
- [Authors and contributions](#authors)
- [Future work](#future)

<a id="project-description"></a>
## 🎯 Project Description

This project was made in collaboration with **Ruben Malacarne**. The idea was to bring to life the forgotten world of **artificial muscles**.

Our approach is very innovative: we experimented with **40 different materials** and did **hundreds of tests** during the summer break.

The muscles are **very light and capable**, and they can be **controlled precisely**. We got them to **pull 80 kg**. The only limitation is that they **wear out fast**: just about **100 repetitions** of stretch and relaxation.

Overall it was a great experience, and it taught me a lot about electronics and robotics with pneumatic systems.

<a id="operation"></a>
## ⚙️ How It Works

1. A **high-pressure tank** supplies air to the rig.
2. Valves let air into the muscle or out of it.
3. When the muscle is inflated, its **braided sleeve widens** and the muscle **shortens**, pulling on whatever it is attached to, like a biological muscle.
4. A sensor on the joint reads the position: a **Raspberry Pi** reads a potentiometer through an **analog-to-digital converter**, so the contraction can be controlled.

In the **lift test**, a muscle scaled to my arm lifts a cordless power drill.

<a id="technology"></a>
## 🛠️ Technology and Engineering Decisions

| Technology or component | Role in this build | What we did |
| --- | --- | --- |
| Pneumatic muscle (braided sleeve) | The actuator | Tested 40 materials over hundreds of tests |
| High-pressure tank + valves | Air supply and muscle inflation | Built the rig, with a 3D-printed tank holder |
| Raspberry Pi + ADC + potentiometer | Reading the joint position | Mounted the potentiometer on the elbow joint |
| Arduino | Control of motor, piston, tank valve and muscles | Wrote the control sketches |
| 3D-printed parts | Elbow joint, servo-valve adapter, mounts | Designed and printed the parts in `soft_mussles_3d/` |

### 🔍 Engineering Spotlight: sizing the arm

**Why it mattered:** the muscles had to move a skeleton arm of a realistic size.

**Implementation:** the [human skeleton model](https://www.thingiverse.com/thing:1892579) (by bdario91 on Thingiverse) was not the right size, so we rescaled it. [`soft_muscle_code/Manouvrier_trend_for_riscaling.py`](soft_muscle_code/Manouvrier_trend_for_riscaling.py) fits a linear regression on height and bone-length data to pick the scale for a smaller, 1 m tall human.

<a id="files"></a>
## 📁 File Guide

| File or folder | Why open it? |
| --- | --- |
| [`soft_muscle_code/multiple_muscle_control/`](soft_muscle_code/multiple_muscle_control) | Arduino control of motor, piston, tank valve, two muscles, pressure sensor and AS5600 encoder |
| [`soft_muscle_code/multiple_muscle_control_servo_version/`](soft_muscle_code/multiple_muscle_control_servo_version) | The servo version of the same controller |
| [`soft_muscle_code/contatore_ripetizioni_muscolo/`](soft_muscle_code/contatore_ripetizioni_muscolo) | Repetition counter for the muscle tests |
| [`soft_muscle_code/soft_muscole_nodered_interface.json`](soft_muscle_code/soft_muscole_nodered_interface.json) | Node-RED interface |
| [`soft_mussles_3d/`](soft_mussles_3d) | 3D-printed parts: elbow joint, servo-valve adapter, tank and electronics holders, rack and pinion |
| [`soft-gripper-6.snapshot.9/`](soft-gripper-6.snapshot.9) | Soft gripper mold model |

<a id="photos"></a>
## 🖼️ Project Photos

![The drill lift test on the workbench with the muscle on an aluminium rail](media/drill_lift_bench.jpg)

*The lift test setup on the bench.*

![The rig with the high-pressure tank and the control boards on a yellow printed holder](media/pressure_and_sensing_rig.jpg)

*The pressure tank and the control electronics.*

![The black braided muscle contracted on the bench](media/muscle_contracted.jpg)

*The muscle, contracted.*

<a id="videos"></a>
## 🎬 Videos

**On YouTube**
- [▶️ Demo](https://youtu.be/G58l4q06AY4)
- [▶️ Short 1](https://youtube.com/shorts/hb1pzWS_5U0)
- [▶️ Short 2](https://youtube.com/shorts/YmyjJfwd9jU)
- [▶️ Video](https://youtu.be/NUJxTBiwRSQ)

**In this repository** (GitHub doesn't play these inline: click to open or download)
- [▶️ Ruben explains the project](media/ruben_explains.mp4)
- [▶️ Lifting the drill, controlled with a joystick](media/drill_lift_joystick.mp4)
- [▶️ Strength test](media/strength_test.mp4)
- [▶️ Wrist test](media/wrist_test.mp4)

<a id="authors"></a>
## 👤 Authors and Contributions

- **Luca Hardonk** and **Ruben Malacarne** developed and tested the muscles together.

<a id="future"></a>
## 🔭 Future Work

- **Better valve:** a more precise and faster pneumatic valve, maybe custom made.
- **Reliability:** solve the wear problem, so the muscles last more than about 100 repetitions.
