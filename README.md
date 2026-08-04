# Robotic Arm Control: PD, LQR and MPC

A C++17 project for modeling and controlling a nonlinear two-link planar manipulator. The repository implements and compares three joint-space controllers:

- Proportional-Derivative control with gravity compensation
- Linear Quadratic Regulation based on a locally linearized model
- Finite-horizon Model Predictive Control with torque constraints

The project also includes nonlinear arm dynamics, fourth-order Runge-Kutta integration, model linearization, controller tests, CSV logging and Python-based result visualization.

## Results at a glance

All controllers regulate the same nonlinear plant from

```text
x(0)   = [1.0, -0.5, 0.0, 0.0]
x_ref  = [0.5,  0.5, 0.0, 0.0]
```

where the state is

```text
x = [q1, q2, dq1, dq2]
```

| Controller | Main behavior | Main trade-off |
|---|---|---|
| PD | Fast response with visible overshoot | Simple, but gain tuning determines damping and effort |
| LQR | Fast and smooth local stabilization | Very high initial unconstrained torque in the shown configuration |
| MPC | Smooth constrained response with explicit prediction | Higher computation cost and slower convergence |

### Joint-angle response

<table>
<tr>
<td width="50%"><img src="data/pd_joint_angles.png" alt="PD joint-angle response"></td>
<td width="50%"><img src="data/lqr_joint_angles.png" alt="LQR joint-angle response"></td>
</tr>
<tr>
<td align="center"><b>PD</b></td>
<td align="center"><b>LQR</b></td>
</tr>
<tr>
<td colspan="2"><img src="data/mpc_joint_angles.png" alt="MPC joint-angle response"></td>
</tr>
<tr>
<td colspan="2" align="center"><b>MPC</b></td>
</tr>
</table>

## System model

The manipulator is described by

```math
M(q)\ddot q + C(q,\dot q)\dot q + G(q) = \tau,
```

where:

- `q = [q1, q2]^T` contains the joint angles,
- `M(q)` is the inertia matrix,
- `C(q, dq)dq` contains Coriolis and centrifugal terms,
- `G(q)` is the gravity torque,
- `tau` is the applied joint torque.

The first-order state representation is

```math
x = \begin{bmatrix}q_1 & q_2 & \dot q_1 & \dot q_2\end{bmatrix}^T,
```

```math
\dot x = f(x,\tau).
```

The nonlinear plant is integrated with classical RK4:

```math
x_{k+1}=x_k+\frac{\Delta t}{6}(k_1+2k_2+2k_3+k_4).
```

## Controllers

### PD with gravity compensation

The baseline controller applies

```math
\tau = G(q) + K_p(q_{ref}-q) + K_d(\dot q_{ref}-\dot q).
```

It is computationally inexpensive and provides good regulation when the gains are properly tuned. In the current simulation it settles quickly, but the transient response contains overshoot and oscillation.

<table>
<tr>
<td width="50%"><img src="data/pd_ee_position.png" alt="PD end-effector position"></td>
<td width="50%"><img src="data/pd_ee_trajectory.png" alt="PD end-effector trajectory"></td>
</tr>
</table>

<details>
<summary>PD torque plot</summary>

![PD joint torques](data/pd_joint_torques.png)

</details>

### Linear Quadratic Regulator

The nonlinear dynamics are linearized around an operating point:

```math
\delta\dot x = A\delta x + B\delta u.
```

The feedback matrix is obtained from the continuous-time algebraic Riccati equation and the controller uses

```math
\delta u = -K\delta x.
```

The absolute command includes the operating-point torque, typically gravity compensation. LQR provides rapid local stabilization, but it does not directly enforce actuator limits. The displayed torque response therefore contains a large initial command and should be interpreted as an unconstrained optimal-control result.

<table>
<tr>
<td width="50%"><img src="data/lqr_ee_position.png" alt="LQR end-effector position"></td>
<td width="50%"><img src="data/lqr_ee_trajectory.png" alt="LQR end-effector trajectory"></td>
</tr>
</table>

<details>
<summary>LQR joint velocity and torque plots</summary>

![LQR joint velocities](data/lqr_joint_velocities.png)

![LQR joint torques](data/lqr_joint_torques.png)

</details>

### Model Predictive Control

At each controller update, MPC linearizes the nonlinear dynamics around the current state and gravity-compensation torque. It predicts the state over a finite horizon and optimizes a sequence of torque deviations:

```math
\tau_k = \tau_{op} + \Delta\tau_k,
```

where

```math
\tau_{op}=G(q).
```

The discrete local model is

```math
x_{k+1}=A_d x_k+B_d\Delta\tau_k+c_d.
```

The objective is

```math
J = \sum_{k=0}^{N-1}
(x_k-x_{ref})^TQ(x_k-x_{ref})
+\Delta\tau_k^TR\Delta\tau_k
+(x_N-x_{ref})^TQ(x_N-x_{ref}).
```

The current implementation uses:

- a horizon of 20 samples,
- 50 gradient-descent iterations,
- a step size of `2e-4`,
- torque-deviation regularization,
- absolute actuator limits enforced through deviation bounds,
- an analytical costate gradient.

The analytical forward/backward gradient replaced a finite-difference implementation and reduced the measured solve time from approximately **500 ms to 14 ms** under the original 100-iteration configuration, while preserving the final control result. Reducing the optimizer to 50 iterations and doubling the step size preserved essentially the same final state in the reported simulation.

Warm-start sequence shifting was investigated but is currently disabled because it degraded the result when the gravity operating point changed between MPC updates. Each solve therefore starts with zero torque deviation around the current gravity-compensation input.

<table>
<tr>
<td width="50%"><img src="data/mpc_ee_position.png" alt="MPC end-effector position"></td>
<td width="50%"><img src="data/mpc_ee_trajectory.png" alt="MPC end-effector trajectory"></td>
</tr>
</table>

<details>
<summary>MPC joint velocity and torque plots</summary>

![MPC joint velocities](data/mpc_joint_velocities.png)

![MPC joint torques](data/mpc_joint_torques.png)

</details>

## MPC gradient computation

For the linear prediction model and quadratic cost, the control gradient can be evaluated with one forward rollout and one backward costate pass.

Terminal costate:

```math
\lambda_N=2Q(x_N-x_{ref}).
```

Backward recursion:

```math
\lambda_k=2Q(x_k-x_{ref})+A_d^T\lambda_{k+1}.
```

Control gradient:

```math
\frac{\partial J}{\partial\Delta\tau_k}
=2R\Delta\tau_k+B_d^T\lambda_{k+1}.
```

This changes the dominant work per optimizer iteration from many complete finite-difference rollouts to one forward and one backward pass.

## Project structure

```text
RoboticArmControl/
├── CMakeLists.txt
├── README.md
├── include/
│   ├── TwoLinkArm.hpp
│   ├── PDController.hpp
│   ├── Linearizer.hpp
│   ├── LQR.hpp
│   ├── LQRController.hpp
│   ├── MPC.hpp
│   └── MPCController.hpp
├── src/
│   ├── main.cpp
│   ├── TwoLinkArm.cpp
│   ├── PDController.cpp
│   ├── Linearizer.cpp
│   ├── LQR.cpp
│   ├── LQRController.cpp
│   ├── MPC.cpp
│   └── MPCController.cpp
├── tests/
│   ├── test_two_link_arm.cpp
│   └── test_rk4.cpp
├── scripts/
│   └── plot_results.py
├── data/
```


## Dependencies

- C++17 compiler
- CMake 3.10 or newer
- Eigen3
- GoogleTest, downloaded through CMake when tests are enabled
- Python 3 with Matplotlib and a CSV reader for plotting

## Build

```bash
git clone <repository-url>
cd RoboticArmControl

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build -j
```

## Run

The executable name in the current CMake configuration is `two_link_arm`:

```bash
./build/two_link_arm pd
./build/two_link_arm lqr
./build/two_link_arm mpc
```

Simulation output is written to CSV files such as:

```text
data/pd.csv
data/lqr.csv
data/mpc.csv
```

## Run tests

```bash
ctest --test-dir build --output-on-failure
```

The current tests validate key low-level behavior, including:

- gravity compensation at equilibrium,
- response symmetry for positive and negative torque perturbations,
- RK4 state propagation.

## Reproducing plots

After generating CSV output, run the plotting script, for example:

```bash
python3 scripts/plot_results.py pd
python3 scripts/plot_results.py lqr
python3 scripts/plot_results.py mpc
```

Adapt the arguments to the actual plotting interface used by the repository.

## Interpretation

The comparison highlights different engineering priorities:

- **PD** is the simplest and cheapest controller. It performs well for this regulation task but requires direct gain tuning and offers no prediction or optimality criterion.
- **LQR** gives very fast local convergence and negligible runtime, but the unconstrained formulation can request unrealistic transient torques.
- **MPC** explicitly predicts future behavior and enforces torque limits. Its response is slower in the current tuning, but its formulation is the most extensible for state/input constraints and future trajectory-tracking work.

The plots should not be interpreted as a universal ranking of the controllers. They reflect the selected weights, gains, limits, prediction horizon and update rate.

## License

Add the repository license here, for example MIT, BSD-3-Clause or Apache-2.0.
