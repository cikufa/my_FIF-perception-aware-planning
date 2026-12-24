# Polynomial FIF with independent camera pitch

Documentation audit: 2026-12-23. Implementation introduced at `1c77fe3`; source inspected on integrated `fif@6fc1a4e`. This describes a local extension, not an algorithm published in the FIF paper. The live baseline page is https://app.notion.com/p/4389e1c6aea3812da06fd212847e050c.

## Original versus added

| Retained from FIF | Added for independent pitch |
| --- | --- |
| Body xyz/yaw polynomial planning; acceleration-derived body attitude | One camera-relative tilt polynomial |
| Position snap and yaw acceleration costs; fixed segment durations | Pitch acceleration cost using the yaw construction |
| ESDF collision potential; the existing FIM, metric, visibility/filtering and information potential | Pitched camera pose in every information query and its gradient chain |
| Free vertex derivative parameterization and Ceres solver | Packing, derivatives and exports for the new variable |

The geometric composition and chain rule are standard rotation calculus. The specific camera-joint model and choice to mirror yaw are our extension. Equal angular weights are a starting configuration, not a result establishing equivalence to PIVOT's regularizer.

## State, camera geometry and conventions

$T_{ab}$ maps frame $b$ into frame $a$. Body position is $p$, heading is $\psi$, and camera-relative tilt is $\theta$. Use metres, seconds and radians internally; input waypoint angles are degrees. Optical axes are right/down/forward ($x_c,y_c,z_c$). Saved $T_{wc}$ is camera-to-world; COLMAP uses its inverse.

$$
q(t)=[p(t)^T,\psi(t),\theta(t)]^T.
$$

Keep FIF's body attitude: with $z=(\ddot p+g e_z)/\|\ddot p+g e_z\|$, $h=[\cos\psi,\sin\psi,0]^T$, $y=(z\times h)/\|z\times h\|$, and $x=y\times z$, set $R_{wb}=[x,y,z]$. The code additionally normalizes $x$. These expressions require nonzero normalization denominators. Body roll/pitch therefore remain acceleration-derived.

For nominal mount $(R_{bc},r_{bc})$, rotate about the optical right axis at the camera centre:

$$
R_x(\theta)=\begin{bmatrix}1&0&0\\0&\cos\theta&-\sin\theta\\0&\sin\theta&\cos\theta\end{bmatrix},\quad R_{wc}=R_{wb}R_{bc}R_x(\theta),\quad p_c=p+R_{wb}r_{bc}.
$$

This is an ideal camera-centred tilt joint; it adds no independent body pitch, roll joint or offset-gimbal translation. For the stock mount,

$$
R_{bc}=\begin{bmatrix}1&0&0\\0&0&1\\0&-1&0\end{bmatrix},\qquad r_{bc}=[0,0.3,0]^T\ \mathrm{m}.
$$

For a level body, the optical axis is $R_{wc}e_3=[-\sin\psi\cos\theta,\cos\psi\cos\theta,\sin\theta]^T$: positive tilt looks upward, and camera azimuth is $\psi+90^\circ$. With body tilt, $\theta$ is not generally camera world Euler pitch. Body yaw can move $p_c$ through the lever arm; camera tilt alone cannot.

## Polynomial variables and boundary conditions

For segment $s$, local time $\tau\in[0,\Delta_s]$:

$$
p_s(\tau)=\sum_{k=0}^{9}a_{s,k}\tau^k,\qquad \psi_s(\tau)=\sum_{k=0}^{5}b_{s,k}\tau^k,\qquad \theta_s(\tau)=\sum_{k=0}^{5}c_{s,k}\tau^k.
$$

Pitch copies yaw's quintic family, segmentation, initialization and derivative constraints. Durations are fixed and equal in the current setup, $\Delta_s=T/S$; the example uses $S=5$, $T=10$ s. Position is continuous through derivative four; yaw/pitch through derivative two.

- Supplied waypoint angles are fixed; start/end angular velocity and acceleration are zero.
- At supplied interior waypoints, `waypoint_zero_deriv_max` sets the zero derivative orders for position, yaw and pitch. Other internal vertices retain their free derivatives.
- Four columns `[x,y,z,yaw_deg]` imply zero pitch at supplied waypoints. Five add `camera_pitch_deg`. Zero endpoint pitch does not force zero pitch between endpoints.
- Ceres optimizes free vertex derivatives, with coefficients recovered as $c=L[d_f^T,d_p^T]^T$. It does not independently optimize every coefficient or every rendered pose.

For five segments and only two supplied endpoints: 60 position, 12 yaw and 12 pitch free parameters, totaling 84. This count changes with constraints. `JointYawPitch` packs all three families; existing `Joint` keeps the initialized pitch polynomial fixed. Fixing $\theta(t)\equiv0$ recovers the old mount and objective subspace. Merely setting the pitch cost weight to zero does not disable pitch optimization.

## Objective and numerical evaluation

Keep the existing information scalar $\mu(T_{wc})$ and potential $U_I$, collision potential $U_o$ and body ESDF distance $D(p)$:

$$
\begin{aligned}
J={}&w_p\int_0^T\|p^{(4)}\|^2dt+w_\psi\int_0^T\ddot\psi^2dt+w_\theta\int_0^T\ddot\theta^2dt\\
&+\int_0^T\left[w_oU_o(D(p))+w_IU_I(\mu(T_{wc}))\right]\|\dot p\|dt.
\end{aligned}
$$

The third dynamic term is new. The information matrix remains the same six-dimensional localization FIM; planning now has five scalar channels. GP/Quad/PC and T/D retain their native metric, threshold and filtering definitions. In particular native D must not be relabeled as the separate matched regularized PC-LogDet method.

The example has $(w_p,w_\psi,w_\theta,w_o,w_I)=(0.01,2,2,20000,2)$, Ceres L-BFGS, and a 100-iteration cap. Angular costs use integrated squared acceleration, not angular rate or a hard actuator bound. Dynamic costs are closed-form polynomial quadratic forms. ESDF/information use left-sample quadrature, approximately 0.1 s apart, avoiding segment endpoints by $10^{-3}$ s and skipping body speed below $10^{-6}$ m/s. Failed field/ESDF lookups skip the affected contribution in the inherited implementation; they must be audited before a feasibility claim.

The $\|\dot p\|$ factor weights these costs by body path length; stationary pointing receives no information-integral reward. Collision is a soft penalty at the body position, without a new gimbal collision model. The default information potential saturates above its threshold, so increasing information there gives no further benefit.

<toggle heading="h3">
Derivative details

Let $E_x=[e_x]_\times$, $\eta_j$ a free pitch parameter, and $B_{kj}=\partial\theta(t_k)/\partial\eta_j$ from the polynomial map. At fixed body trajectory and yaw:

$$
\partial_\theta R_{wc}=R_{wc}E_x,\qquad \partial_\theta p_c=0.
$$

Using FIF's existing local rotation derivative convention $\phi$ and row-major matrix vectorization:

$$
\mu_\theta=\frac{\partial\mu}{\partial\phi}\frac{\partial\phi}{\partial\operatorname{vec}_rR_{wc}}\operatorname{vec}_r(R_{wc}E_x).
$$

For one information quadrature contribution:

$$
\frac{\partial J_{I,k}}{\partial\eta_j}=w_I\|\dot p_k\|\Delta t_k\,U'_I(\mu_k)\,\mu_{\theta,k}\,B_{kj}.
$$

There is no pitch-only camera-position or speed derivative. For the angular smoothness quadratic $J_\theta=[d_f^T,d_p^T]Q[d_f^T,d_p^T]^T$, with symmetric $Q$:

$$
\nabla_{d_p}J_\theta=2Q_{pf}d_f+2Q_{pp}d_p.
$$

Multiply by $w_\theta$ in the total objective. Existing yaw and acceleration chains also use the pitched orientation:

$$
\partial_\psi R_{wc}=(\partial_\psi R_{wb})R_{bc}R_x(\theta),\qquad \partial_\psi p_c=(\partial_\psi R_{wb})r_{bc}.
$$

Replace $\psi$ by $\ddot p_j$ for the corresponding acceleration chains. Position-parameter derivatives additionally include direct body translation and the path-length weight derivative. This preserves the existing information objective while accounting for the new kinematics.
</toggle>

## Attribution and manuscript wording

FIF provides the four-channel polynomial planner and information-field objective. We extend the existing yaw polynomial machinery to camera-relative pitch, add its analogous acceleration penalty, and differentiate the pitched camera pose. This specific extension is not attributed to a published five-channel FIF method. The rotation composition and chain rule are standard; equal weights and the ideal tilt joint are disclosed modeling choices.

Suggested wording: “To provide an independent elevation control while retaining FIF's planning objective, we augment its body-position and heading trajectory with a quintic camera-tilt trajectory. Camera orientation is composed as $R_{wc}=R_{wb}(\ddot p,\psi)R_{bc}R_x(\theta)$. The added tilt uses the same segment durations, continuity and boundary construction as heading, with an analogous squared-acceleration penalty. Information is evaluated at the resulting camera pose using the original FIF representation and scalar criterion.” Add feasibility or actuation-matching claims only after the pending checks on the baseline page are satisfied.

## Source and evidence pointers

- `act_map_exp/src/exp_utils.cpp`: `quadAccYawToRwb`, `cameraPoseWithPitch`.
- `act_map_exp/include/act_map_exp/quad_traj_opt_impl.h`: `setUpPolyTraj`, `planLinear`, `calculateCostAndGrad`, `calculateIntegralCost`, Ceres packing and camera exports.
- `act_map_exp/include/act_map_exp/poly_traj_helper.h`: coefficient maps and `getDynamicCost`.
- `act_map_exp/tests/test_quad_traj_opt_pitch.cpp`: archived gradient fixture uses `QuadTraceVoxel`, released r1 quadratic trace layer and the existing negative-information option; this is distinct from the GP-D planning pilot.
- `warehouse_rebuild/PITCH_VALIDATION.md`: recorded checks. No new experiment or gradient test was run for this documentation audit.
- `warehouse_rebuild/FIF_PITCH_FORMULATION.tex`: longer derivation pinned to the original implementation; `POLYNOMIAL_PITCH.md` documents the original modes. The integrated decoupled comparison has its own camera-centre contract.
