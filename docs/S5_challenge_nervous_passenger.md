# Session 5 · Challenge: balance a nervous passenger on the Dashgo

> A 91 kg person is standing on the Dashgo. Something startles him: he throws his arms out into a **T-pose** and tries to keep his balance, but he can't. His ankles are not stiff enough, so on his own he falls in about one second. **The robot has to balance him**, then deliver him to two places without letting him fall.

This is the cart-pole problem with a person on the cart, the same idea behind self-balancing transporters. It uses everything from the week: a ROS 2 node with QoS-aware topics (S1–S2), a discretised design (S3), Lyapunov stability (S4), and **ros2_control** with a physics simulator.

| You will learn | You will deliver |
|---|---|
| System identification from logs (free fall, velocity step) | Identified λ, b, τ with plots |
| Linearisation, ZOH discretisation, discrete LQR | Your gains file `my_gains.yaml` + derivation |
| A Lyapunov certificate $V=z^\top Pz$ for the closed loop | Plot of $V$ during the catch phase |
| ros2_control in Gazebo: `gz_ros2_control`, state-only joints, joint-force inputs | Score card + CSV of 3 Gazebo runs (seeds 1, 2, 3) |

> **Realism note.** The Dashgo B1 is advertised for about 50 kg. 91 kg is a deliberate stress scenario: the model assumes a stronger drive (2.5 N m per wheel, `wheel_effort` in the xacro). Discuss in your report what a real deployment would need (motor sizing, safety stop, harness).

---

## 1. The passenger model (what is in the URDF)

`tools/build_passenger.py` converts the person model (14 rigid links, 13 joints, STL meshes) into `passenger.urdf.xacro`:

* **Mass 91 kg** split with Winter's anthropometric fractions (trunk 49.7 %, thighs 10 % each …). Each segment's centre of mass and inertia come from the convex hull of its own meshes. Whole-body centre of mass: **0.966 m** above the soles.
* All 13 body joints are **passive spring-dampers** (muscle tone): legs almost locked, head turns, arms in a T-pose swing about vertical axes.
* Two virtual joints at the soles, `passenger_sway_pitch` and `passenger_sway_roll`, model the *ankle strategy*: torsional spring $K$ plus damper.
  * Sideways (roll): feet apart, $K_{roll}=3\,mgh$, **stable**.
  * Forward/backward (pitch): $K_{pitch}=0.85\,mgh<mgh$, **unstable**. Real people's intrinsic ankle stiffness is also below $mgh$ (about 90 %); they need active reflexes, which our nervous passenger has lost.
* The sway joints are **state-only** joints in ros2_control: `joint_state_broadcaster` publishes the lean on `/joint_states`, but nobody can command it. In the real world this signal would come from an IMU on the person's vest.
* Gazebo `ApplyJointForce` systems let the `nervous_passenger` node push him (45 N m for 0.3 s at t = 3 s), make him fidget (band-limited noise) and flail his arms.

```bash
ros2 launch dashgo_description display.launch.py passenger:=true   # pose him with the sliders
```

## 2. Physics, linearised

With $\theta$ the lean (+ forward), $a$ the robot acceleration, $m=91$ kg, $h=0.966$ m and $I$ the inertia about the soles:

$$I\ddot\theta = (mgh-K)\,\theta - c\,\dot\theta - m h\,a + T_{nervous}\quad\Rightarrow\quad \ddot\theta=\lambda^2\theta-d\,\dot\theta-b\,a$$

* $\lambda^2=(mgh-K)/I$: the unstable pole. The person alone falls as $e^{\lambda t}$.
* $b=mh/I$: accelerating **forward** makes him lean **back**. To catch a forward lean you must drive *under* him.

diff_drive_controller takes a **velocity** command, and the wheels follow it with a lag: $\dot v=(u-v)/\tau$. State and input:

$$z=[\,e_s,\ v-v_{ref},\ \theta,\ \dot\theta\,]^\top,\qquad u=v_{cmd}=v_{ref}+\Delta u,\qquad \Delta u = -Kz$$

$e_s$ is the position error along the path with respect to a moving reference ($s_{ref}(t)$, a trapezoidal profile). It is clipped to ±0.35 m (reference governor). While turning in place, the robot holds the point where it actually stands.

## 3. Step 1: identify the passenger

```bash
ros2 launch dashgo_bringup s5_challenge_gazebo.launch.py controller:=false     # nobody balances him
ros2 run dashgo_control identify_passenger --ros-args -p use_sim_time:=true
```
The node fits $\theta(t)=A e^{\lambda t}$ between 0.5° and 8° and prints λ, the implied ankle stiffness and $b$. Also measure τ: command a 0.3 m/s step **without** the passenger (`mode:=practice`) and fit the 63 % rise time of `/diff_drive_controller/odom` twist.

## 4. Step 2: design the controller

1. Build $A, B$ for $z$ (see `dashgo_control/balance.py::continuous_model`).
2. Discretise with **ZOH** at $T_s=0.01$ s (Session 3): `zoh(A, B, Ts)`.
3. Choose $Q, R$ and solve the discrete Riccati equation for $K$ (`dlqr`), or place the poles yourself.
4. **Lyapunov certificate** (Session 4): the Riccati solution $P$ gives $V_k=z_k^\top P z_k$ with $V_{k+1}-V_k=-z_k^\top(Q+K^\top RK)z_k<0$. Put $P$ in `lyapunov_P` and plot `/balance/state` (last element = $V$).
5. Check robustness: λ ±15 %, τ ×2, push 30–60 N m (offline first, `tools/` or a notebook).
6. Optional: a small **integral** term on $e_s$ (5th gain, first position in `K`). It removes the steady position offset caused by his slight forward lean bias. Too much integral gain makes him fall again: find the limit.

Put your gains in a copy of `config/passenger_challenge.yaml` and run:

```bash
ros2 launch dashgo_bringup s5_challenge_dynamic.launch.py challenge_file:=$HOME/my_gains.yaml   # fast iteration
ros2 launch dashgo_bringup s5_challenge_gazebo.launch.py  challenge_file:=$HOME/my_gains.yaml   # the exam
ros2 launch dashgo_bringup s5_challenge_gazebo.launch.py  challenge_file:=$HOME/my_gains.yaml seed:=2 push_torque:=55.0
```

Or replace `balance_law()` in `passenger_challenge.py` with your own law (nonlinear, gain-scheduled, energy-based …). Its inputs and outputs are documented in the file.

## 5. The run and the score

| Phase | What happens |
|---|---|
| CATCH (10 s) | a spotter holds him until your controller has published for 1 s, then lets go; 3 s later he gets scared and pushes |
| TURN | rotate to face the target, still balancing |
| DRIVE | trapezoidal profile, $v_{ref}\le 0.35$ m/s, $a_{ref}\le 0.15$ m/s² |
| HOLD (5 s) | stay balanced on the target; the position error is measured at the end |
| Target 1 (2.0, 0.0) → 90° turn → Target 2 (2.0, 1.5) | |

**PASS** = never leans more than **8°** (he falls at 12°), both targets within **15 cm**, all inside 120 s.
Bonus: RMS lean < 1.5°, both errors < 5 cm, same gains pass seeds 1–5 and `push_torque:=60`.

## Expected response

* **No controller (`K = 0`, the default you receive):** a spotter holds him while ros2_control starts, then lets go. He does not even need the push: his slight forward lean and his fidgeting are enough. The lean grows exponentially (λ ≈ 1.9 s⁻¹ in Gazebo, doubling time ≈ 0.37 s) and he passes 12° in about 2 s. Score card: `outcome FELL … !!! THE PASSENGER FELL !!!  RESULT FAIL`. In Gazebo the robot then tips over too: 111 kg with a high centre of mass on a small base.
* **A working design** (LQR + small integral). Fast dynamic simulator: peak lean ≈ 3.5°, RMS ≈ 1.5°, targets at t ≈ 22 s and ≈ 36 s, errors of a few cm. Gazebo (seed 1): peak 5.9°, targets at t ≈ 24 s and ≈ 50 s (the turn in place is slower with real contacts), errors 0.4 cm and 1.2 cm, `RESULT PASS`. Watch for these signatures:
  * at the push the robot *jumps forward* under him, then drifts back to the start;
  * to start each leg the robot first moves slightly **backwards** to lean him forward (non-minimum phase), then accelerates;
  * during the 90° turn the lean barely changes (the turn is about his vertical axis);
  * $V$ jumps at the push and then decreases monotonically.
* **Pure LQR without integral in Gazebo:** he stays up, but in our tests the targets were missed by 12–16 cm. His centre of mass sits slightly forward, and a state feedback can only hold that bias with a steady offset.

## Rubric (100)
| Item | Points |
|---|---|
| Identification (λ, b, τ) with plots and fit quality | 15 |
| Model, ZOH discretisation and design, clearly derived | 20 |
| Lyapunov certificate: $P$, decreasing $V$ shown on real data | 15 |
| Gazebo PASS, seeds 1–3 | 30 |
| Robustness study + bonus criteria | 10 |
| Report quality, realism discussion (payload rating, safety) | 10 |

## Practice track (optional, before the challenge)
`mode:=practice payload_mass:=50.0` replaces the passenger with a 50 kg box and runs the Lyapunov waypoint mission from Session 4 (`mission.yaml`). The baseline gains pass empty and fail loaded: tune `dashgo_controllers.yaml` acceleration limits and the gains until 0, 25 and 50 kg all pass.
