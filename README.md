# SO-ARM100 MuJoCo Simulation & Motion Planning

This repository contains kinematics, motion planning, and collision-avoidance implementations for the **SO-ARM100** robotic arm (5-DOF + gripper) simulated in **MuJoCo**.

<p align="center">
  <img src="so_arm100.png" alt="SO-ARM100 Robot Model" width="450" />
</p>

---

## 📌 Features

1. **Direct Joint Position Control (`joint_angle_input_program.py`)**
   - Applies forward position commands to arm actuators within physical joint limits.
   - Initial state computation via forward kinematics (`mj_fwdPosition`).

2. **Smooth Joint Trajectory Generation (`joint_trajectory_gen.py`)**
   - Implements **Quintic (5th-order) Polynomial Splines** between start and target poses.
   - Guarantees zero boundary velocities and accelerations for jerk-minimized, smooth transitions.

3. **Cartesian Path Following with Numerical IK (`cartesian_trajectory_gen.py`)**
   - Implements **Damped Least-Squares (Levenberg-Marquardt)** Inverse Kinematics.
   - Generates and follows 3D geometric task-space trajectories (e.g., triangle path).

4. **Real-Time Obstacle Avoidance using APF (`apf_obstacle_avoidance.py`)**
   - Implements **Artificial Potential Fields (APF)** in operational/joint space.
   - End-effector attraction to dynamic target markers combined with repulsive fields around critical body segments (Upper Arm, Moving Jaw) for obstacle avoidance.

---

## 📂 Repository Structure

```text
├── assets/                       # STL mesh files for arm links and actuators
├── scene.xml                     # Base MuJoCo simulation environment
├── scene2.xml                    # Environment with target and obstacle markers
├── so_arm100.xml                 # SO-ARM100 kinematic model definition
├── so_arm100_apf.xml             # Model configured with APF tracking sites
├── joint_angle_input_program.py  # Joint pose input and FK verification
├── joint_trajectory_gen.py       # Quintic polynomial joint trajectory generator
├── cartesian_trajectory_gen.py   # DLS numerical IK Cartesian path follower
├── apf_obstacle_avoidance.py     # Artificial Potential Field obstacle avoidance
├── requirements.txt              # Python package dependencies
└── README.md
```

---

## 🚀 Getting Started

### 1. Prerequisites
- Python 3.8+
- MuJoCo 3.0+

### 2. Installation
Clone the repository and install the required dependencies:

```bash
git clone https://github.com/<your-username>/trs_so_arm100.git
cd trs_so_arm100
pip install -r requirements.txt
```

### 3. Running Simulations

- **Run Joint Trajectory Generation (Quintic Spline):**
  ```bash
  python3 joint_trajectory_gen.py
  ```

- **Run Cartesian Triangle Trajectory with Numerical IK:**
  ```bash
  python3 cartesian_trajectory_gen.py
  ```

- **Run Obstacle Avoidance (Artificial Potential Field):**
  ```bash
  python3 apf_obstacle_avoidance.py
  ```

- **Run Direct Joint Angle Control:**
  ```bash
  python3 joint_angle_input_program.py
  ```

---

## ⚙️ Joint Configuration Reference

| Joint Index | Joint Name | Range (Radians) | Range (Degrees) |
| :---: | :--- | :---: | :---: |
| `0` | Base Rotation | `[-1.92, 1.92]` | `[-110°, 110°]` |
| `1` | Pitch (Shoulder) | `[-3.32, 0.174]` | `[-190°, 10°]` |
| `2` | Elbow | `[-0.174, 3.14]` | `[-10°, 180°]` |
| `3` | Wrist Pitch | `[-1.66, 1.66]` | `[-95°, 95°]` |
| `4` | Wrist Roll | `[-2.79, 2.79]` | `[-160°, 160°]` |
| `5` | Jaw (Gripper) | `[-0.174, 1.75]` | `[-10°, 100°]` |

---

## 📜 License
This project is licensed under the terms described in the [LICENSE](LICENSE) file.
