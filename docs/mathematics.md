# Implementation notes for the Group 30 garage

These notes map the preliminary report's equations to executable choices. The reference
path stays fixed while the local planner and pedestrian behaviour vary.

## State, frames and dynamics (PDF equations 1–4, 6)

The clear floor is $[0,8]^2$ m in the garage frame, with origin at bottom left,
$x$ to the right, $y$ upwards and positive yaw counterclockwise from $+x$.
The workspace is planar. Pose $q=(x,y,\theta)$ lies in
$\mathbb R^2\times S^1$. The time-dependent free poses exclude intersections
of the oriented vehicle footprint with fixed solids $O_s$ or the moving pedestrian.
The state $X=(x,y,\theta,v)$ adds forward speed $v$ [m/s]. The reference point is
the midpoint of the rear axle, at the planar origin of the racecar base link.
The planner input $u=(a,\delta)$ comprises acceleration [m/s²] and equivalent
front-wheel steering [rad].

For step duration $h=\Delta t=0.1$ s, wheelbase $L=0.325$ m and saturation
$\mathrm{clip}$ to the indicated closed intervals, the forward Euler map in
**dynamics.py** is

$$
\begin{aligned}
a'&=\mathrm{clip}(a,-2,1),\qquad \delta'=\mathrm{clip}(\delta,-0.5,0.5),\\
x^+&=x+hv\cos\theta,\qquad y^+=y+hv\sin\theta,\\
\theta^+&=\mathrm{wrap}_{[-\pi,\pi)}(\theta+hv\tan\delta'/L),\\
v^+&=\mathrm{clip}(v+ha',0,0.8).
\end{aligned}
$$

Positions and heading use the **old** speed. Thus an accelerating car initially at
rest moves on the second Euler step. The first state of every plan is the latest
measurement, including any physical speed error. Successor speeds are bounded.
The model is forward-only. $R_{\min}=L/\tan(0.5)=0.595$ m describes the
rear axle, and the continuous full-speed stopping distance is
$v_{\max}^2/(2|a_{\min}|)=0.16$ m. Euler braking covers 0.20 m. See
[the geometry audit](preliminary-review.md) for the turning envelope.

## Execution and measurement

**garage_env.py** runs one joint-actuated racecar in PyBullet. Predictions
never advance this world. The bundled racecar chassis only has a visual mesh.
A temporary URDF adds a solid 0.456 × 0.29 × 0.06 m chassis box centred
0.178 m ahead of the rear axle. The original wheels, camera, laser and
visuals remain. The base starts at height 0.001 m, settles for 60 physics
ticks before time zero, and provides position, yaw and the world linear
velocity projected on $(\cos\theta,\sin\theta)$. No pose resets drive the car.

The selected acceleration integrates a speed command from the preceding
command, bounded to [0, 0.8] m/s. The four wheel targets ramp linearly to it
over 24 physics ticks of $h/24$ s. For curvature $\kappa=\tan\delta'/L$,
side sign $b=+1$ on the left and $-1$ on the right, define
$A_b=1-b(0.10\,\mathrm m)\kappa$, $B=L\kappa$ and
$D_b=b(0.0225\,\mathrm m)\kappa$. The URDF places the pivots 0.10 m
from the centreline and tyre centres another 0.0225 m outboard. The motor targets
for commanded centre speed $v_c$ are

$$
\delta_b=\mathrm{atan2}(B,A_b),\quad
\omega_{b,r}=\frac{v_c}{r_e}(A_b-D_b),\quad
\omega_{b,f}=\frac{v_c}{r_e}(\sqrt{A_b^2+B^2}-D_b).
$$

The nominal tyre radius is 0.050 m. A 0.051 m effective rolling radius $r_e$
compensates for the observed straight-line speed scale in Bullet. Front
hinges use position control with gain 0.35 and wheel joints use velocity
control, each limited to 10 N m. The virtual 0.50 rad steering bound gives
about 0.58 rad on the inner joint, within its URDF range. Contact dynamics,
slip, actuator transients, the ramp and discretisation all contribute to
[measured mismatch](validation.md). Command limits do not guarantee exact
physical speed or acceleration bounds. The measured state is never clamped
to hide this.

## Forecast and information boundary (9–10)

At decision time $t_0$, the normal predictor receives only pedestrian position
$p_0$ [m] and velocity $v_p$ [m/s]. For future index $i=1,\ldots,N$,

$$
\hat p_i=p_0+ihv_p .
$$

Row zero of the prediction array corresponds to the **first successor**.
The extrapolation is unbounded, even near the end of the diagonal. No switch time,
endpoint event or behaviour label is supplied to either normal planner. In S0 the
array and the pedestrian body are absent. An explicit oracle option instead
evaluates the scripted trajectory at $t_0+ih$. It remains a forecast of the
pedestrian only. The car still has to plan and execute each step.

## Reference line and occupied geometry

Both planners accept a ReferencePath at construction and implement
**plan(state, ped_prediction)**. The default contains the original $M=18$
waypoints $w_j$. For segment length $\ell_j=\|w_{j+1}-w_j\|$ and unit
tangent $e_j=(w_{j+1}-w_j)/\ell_j$, the point on that segment nearest the
rear axle $r=(x,y)$ is $z_j=w_j+\alpha_j e_j$, with
$\alpha_j=\mathrm{clip}((r-w_j)^\top e_j,0,\ell_j)$. Use the segment
minimising $\|r-z_j\|^2$, breaking ties towards the first. Then

$$
s(X)=\sum_{m<j}\ell_m+\alpha_j,\qquad e_{\rm lat}(X)=\|r-z_j\|.
$$

Both quantities are in metres. The initial projection searches the whole path.
For rollouts, **planning.py** considers segments whose arc intervals overlap
$[s_0-0.5,s_0+Nhv_{\max}+0.5]$ m, with $s_0=s(X_0)$. This limits
shortcuts to other lanes. The projection is local and can jump at corners.

The planar cover comprises $n_c=3$ discs of radius $r_c=0.19$ m at
$c_j(X)=r+o_j(\cos\theta,\sin\theta)$, with $o_j=(0.02,0.18,0.34)$ m.
For the nominal body envelope $[-0.06,0.42]\times[-0.17,0.17]$ m in body
coordinates, the maximum longitudinal separation from the nearest centre is
0.08 m. The farthest corner distance is therefore
$\sqrt{0.08^2+0.17^2}=0.188$ m. The cover includes that rectangle, with extra
round overhang near both ends. This conservative planar approximation omits wheel articulation and vertical motion.

For sample $k$, stage $t=0,\ldots,N-1$ and successor $X^+=X_{k,t+1}$, define

$$
d_{k,t}=\min_j\|c_j(X^+)-\hat p_{t+1}\|,\quad
g_p=d_{k,t}-r_c-r_p,\qquad
g_s=\min_j D_s(c_j(X^+))-r_c .
$$

Here $r_p=0.20$ m, $d_{k,t}$ is a centre distance and $g_p$ and $g_s$ are
surface gaps in metres. S0 uses $g_p=+\infty$. The field $D_s$ measures
distance to the nearest garage boundary, rectangular wall or cylindrical
pillar in plan view. Distances inside solids are nonpositive. Cache the
field on a 0.01 m grid. Round to the nearest cell and subtract
$0.01/\sqrt2$ m, the largest rounding distance, so discretisation cannot
inflate positive free space. Points outside the map use boundary cells.

## Running and terminal cost (7–8)

Write $[z]_+=\max(0,z)$, $\mathbf1$ for an indicator and
$\Delta\delta_t$ for the bounded steering change from the previous action
(previously executed steering for $t=0$, initially zero). At each step,

$$
\begin{aligned}
J_{k,t} ={}&-w_s(s^+-s_t)+w_d e_{\rm lat}(X^+)^2\\
&+w_p[d_{\rm safe}-g_p]_+^2+w_b[d_b-g_s]_+^2\\
&+C_{\rm coll}(\mathbf1_{g_p\le0}+\mathbf1_{g_s\le0})\\
&+w_a(a'_t)^2+w_\delta(\delta'_t)^2+w_\Delta(\Delta\delta_t)^2.
\end{aligned}
$$

$S_k$ sums these costs through the first goal entry or step $N$.
At entry $s^+$ receives full path length, an explicit terminal completion
reward. Remaining stage costs vanish. The implementation uses the equivalent
telescoping progress difference. The goal region $B$ has centre
$g=(7.44,7.44)$ m and radius $\epsilon_B=0.35$ m. The start pose
$q_0=(0.56,0.64,\pi/2)$ has zero commanded speed. There is no final
heading or stop condition. The finish time limit $T_{\max}$ is 40 s.

| Parameter | Default | Meaning |
|---|---:|---|
| $w_s$ | 42 m⁻¹ | Reward projected progress |
| $w_d$ | 7 m⁻² | Penalise squared projection error |
| $d_{\rm safe}, w_p$ | 0.15 m, 180 m⁻² | Desired extra pedestrian gap and shortfall penalty |
| $d_b, w_b$ | 0.07 m, 350 m⁻² | Static buffer and shortfall penalty |
| $C_{\rm coll}$ | 500 | Added independently per predicted static or pedestrian collision at each stage |
| $w_a$ | 0.015 s⁴/m² | Acceleration effort |
| $w_\delta$ | 0.08 rad⁻² | Steering effort |
| $w_\Delta$ | 0.8 rad⁻² | Steering increment smoothing |

All terms are dimensionless per decision step. These are engineering settings,
not fitted physical constants. Changing the timestep would require retuning.
The static buffer, effort, smoothness and completion credit extend the report.
The penalties are soft. Even large $C_{\rm coll}/\lambda$ cannot ensure safety
if all candidates collide or their weighted mean takes a different path.

## MPPI sampling and update (5, 11–14)

Use $N=25$ steps (2.5 s), $K=500$ candidate sequences, nominal sequence
$U=(u_0,\dots,u_{N-1})$ initially zero and diagonal covariance
$\Sigma=\mathrm{diag}(\sigma_a^2,\sigma_\delta^2)$ with standard deviations
1.0 m/s² and 0.40 rad. Independent Gaussian noise is drawn for each
candidate and time. The prior $P$ has independent zero-mean controls, the
proposal $Q_U$ independent controls centred on $U$, both with covariance
$\Sigma$ per stage. The associated joint densities are $p$ and $q_U$.
Raw proposals are $V_{k,t}=u_t+\epsilon_{k,t}$ with
$\epsilon_{k,t}\sim\mathcal N(0,\Sigma)$. Only the clipped commands enter
the bicycle and physical costs. The Gaussian density ratio applies to
**raw** variables. Clipping creates boundary probability masses in actuator space.

For dimensionless temperature $\lambda=0.65$, the unrestricted minimiser
of $\mathbb E_Q S+\lambda\,\mathrm{KL}(Q\Vert P)$ has density proportional
to $p(V)\exp(-S(V)/\lambda)$. Here $\mathrm{KL}$ is relative entropy,
$\mathbb E_Q[\log(q/p)]$, and the normaliser is
$\eta=\mathbb E_P[\exp(-S/\lambda)]$. The controller estimates a mean of
this tilted distribution with self-normalised samples. This is a Gaussian
mean approximation. Equation (11) restricted to Gaussian proposals does
not in general have (14) as an exact minimiser.

Expanding $\log(q_U/p)$ gives
$\sum_t u_t^\top\Sigma^{-1}\epsilon_{k,t}+\tfrac12\sum_t u_t^\top\Sigma^{-1}u_t$.
The second term cancels under normalisation. The remaining operations are

$$
\begin{aligned}
A_k &= S_k+\lambda\sum_t u_t^\top\Sigma^{-1}\epsilon_{k,t},\quad
\beta=\min_k A_k,\\
w_k &=\frac{\exp(-(A_k-\beta)/\lambda)}{\sum_j\exp(-(A_j-\beta)/\lambda)},\\
U^+ &= \mathrm{clip}\left(U+\sum_k w_k\epsilon_k\right).
\end{aligned}
$$

The minimum subtraction leaves at least one exponent equal to zero.
Weights sum to one. Lower temperature concentrates cost preference and
larger covariance spreads controls, changes the likelihood correction and
increases saturation. Finite sampling can put nearly all weight on a few
trajectories. The implementation executes $u^+_0$ only, shifts the rest
one slot left and appends zero. A separate rollout of the updated sequence
provides the preview. It is not necessarily any one sampled path.

## Deterministic local comparison

**baseline.py** holds each of 7 evenly spaced accelerations from −2 to
1 m/s² and 21 steering angles from −0.5 to 0.5 rad constant for $N=12$
steps. It scores all 147 sequences with the same model, map, observation
format and objective, executes the first command of the minimum-cost
sequence, then replans. Ties use the first grid entry. This is a
short-horizon trajectory sampler without a formal stopping-admissibility
test. It constrains motion to constant-control arcs while evaluating them.
The two planners have different search spaces and budgets. Compare outcomes
alongside step timings and candidate counts, and avoid attributing
differences solely to the choice of optimiser.
