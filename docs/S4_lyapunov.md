# Session 4 · Lyapunov stability: proving (and measuring) that your controller works

**Goal:** design a go-to-pose controller *from* a Lyapunov function, then check online, from the ROS data, that the function really decreases.

| You will learn | You will deliver |
|---|---|
| Lyapunov's direct method, $V>0$, $\dot V\le 0$ | Derivation of the pose controller (handwritten is fine) |
| Polar error coordinates of a unicycle | Plots of `/lyapunov/V` for `pose`, `point` and `naive` |
| Barbalat / LaSalle when $\dot V$ is only semi-definite | Violation counts and an explanation of each |
| Discrete-time effects on $V$ | |

---

## 1. Error coordinates

Goal $(x_g, y_g, \theta_g)$. With $\lambda=\operatorname{atan2}(y_g-y,\ x_g-x)$:

$$\rho=\|p_g-p\|,\qquad \alpha=\lambda-\theta,\qquad \beta=\lambda-\theta_g$$

$$\dot\rho=-v\cos\alpha,\qquad \dot\alpha=\frac{v\sin\alpha}{\rho}-\omega,\qquad \dot\beta=\frac{v\sin\alpha}{\rho}$$

(Derive $\dot\lambda = v\sin\alpha/\rho$ yourself: it is the key step.)

## 2. Point stabilisation

$V_1=\tfrac12\rho^2+\tfrac12\alpha^2$. Choose $v=k_\rho\,\rho\cos\alpha$ and $\omega=k_\alpha\alpha+k_\rho\sin\alpha\cos\alpha$:

$$\dot V_1=-k_\rho\,\rho^2\cos^2\alpha-k_\alpha\alpha^2\le 0$$

## 3. Pose stabilisation (position and heading)

$V=\tfrac12\rho^2+\tfrac12(\alpha^2+h\beta^2)$, with $v=k_1\rho\cos\alpha$ and

$$\omega=k_2\alpha+k_1\frac{\sin\alpha\cos\alpha}{\alpha}(\alpha+h\beta)\ \Rightarrow\ \dot V=-k_1\cos^2\alpha\,\rho^2-k_2\alpha^2\le 0$$

$\dot V$ does not contain $\beta$, so it is only negative **semi**-definite. Barbalat's lemma ($\dot V$ uniformly continuous, $V$ bounded below) gives $\rho,\alpha\to 0$, and then the closed-loop equations force $\beta\to 0$.

**Saturation keeps the proof.** $\dot V$ is linear in $(v,\omega)$. If both are divided by the same factor $s\ge1$ (`saturate_twist`), $\dot V$ is divided by $s$ and stays $\le 0$. Clipping $v$ and $\omega$ separately does **not** have this property.

## 4. Run it and measure

```bash
ros2 launch dashgo_bringup s4_lyapunov.launch.py mode:=pose     # goal (2.0, 1.0, 90°)
ros2 launch dashgo_bringup s4_lyapunov.launch.py mode:=naive
ros2 run rqt_plot rqt_plot /lyapunov/V/data /lyapunov/V_dot/data /lyapunov/V_dot_measured/data
ros2 topic echo /lyapunov/violations
```

The node computes $V_k$ from the real odometry every $T_s$ and counts the samples with $V_k>V_{k-1}$.

The `naive` mode uses $v=k_\rho\rho$, $\omega=k_\alpha\alpha$: no $\cos\alpha$ and no compensation term. It looks reasonable, and with the default gains it even works. Now make the heading gain weak compared with the speed gain and put the goal **behind** the robot:

```bash
ros2 launch dashgo_bringup s2_sim.launch.py controller:=false integrator:=rk4      # plant + RViz2 only
ros2 run dashgo_control lyapunov_controller --ros-args -p mode:=naive \
     -p k_rho:=1.0 -p k_alpha:=0.3 -p goal_x:=-1.5 -p goal_y:=0.5
# then the same with -p mode:=point  (restart the launch to reset the robot)
```

## 5. Discrete time and the singularity

* The proof is in continuous time. With a period $T_s$, $V_{k+1}-V_k = T_s\dot V+O(T_s^2)$, so the decrease is not guaranteed for any $T_s$. With the common scaling of $(v,\omega)$ the steps stay small, and in our tests $V$ still decreased at 2 Hz. Measure it for your gains and do not assume it.
* At $\rho=0$ the polar coordinates are **singular**: $\lambda=\operatorname{atan2}(0,0)$ is undefined and $v\sin\alpha/\rho$ blows up. If the law keeps running at the goal, numerical noise sets $\alpha$ and $\beta$ and the robot starts spinning again. That is why the node stops inside `position_tolerance` / `heading_tolerance`, and why the unit test only checks the decrease for $\rho>5$ cm.

## Expected response

* `pose`, 50 Hz: `Goal reached. V=2.9e-04, samples with V increasing: 0` after ≈ 34 s (default gains $k_1=0.4$, $k_2=1.5$). $V$ decreases monotonically: fast at first ($\alpha$ is corrected), then slowly ($\rho$, $\beta$).
* $V$-dot predicted and measured overlap (measured is noisier).
* `naive` with $k_\rho=1.0$, $k_\alpha=0.3$ and the goal at $(-1.5, 0.5)$ behind the robot: it drives forward while turning too slowly, circles **away** from the goal and never arrives. $V$ grows from 5.2 to more than 20 (unbounded) and almost every sample is a violation. The Lyapunov `point` law with **the same gains** converges with $V$ strictly decreasing: the $\cos\alpha$ and $\sin\alpha\cos\alpha$ terms are what the proof bought you.
* Aggressive pose gains ($k_1=1$, $k_2=3$) reach the goal in ≈ 10 s. Run with `-p k_rho:=1.0 -p k_alpha:=3.0 -p position_tolerance:=0.0` (never stop) and the robot later starts spinning at the goal: $V$ jumps from ≈ 0 back to ≈ 0.4. That is the $\rho=0$ singularity.

## Tasks
1. Prove $\dot\lambda=v\sin\alpha/\rho$ and complete the derivation of §3.
2. Show the $V$ plots for `pose`, `point`, `naive`, with the goal in front and behind.
3. Measure the violations of your gains at 50, 10, 5 and 2 Hz. Relate the result to Session 3 and to the common scaling of $(v,\omega)$.
5. Reproduce the singularity (tolerance 0) and propose a fix (e.g. switch to a pure rotation when $\rho$ is small).
4. Why does dividing $v$ and $\omega$ by the same factor keep $\dot V\le 0$? Show it.
