# Report
## Table of Contents
1. [Introduction](#1-introduction)
2. [Problem Statement](#2-Methodology)
3. [Methodology and Mathematical Formulation](#3-Methodology-and-Mathematical-Formulation)
4. [MATLAB Implementation](#4-MATLAB-Implementation)
5. [Numerical Results and Validation](#5-Numerical-Results-and-Validation)
6. [Critical Discussion](#6-Critical-Discussion)
7. [Conclusion](#7-Conclusion)

## 1. Introduction
Modern manufacturing of complex mechanical components relies on the integration of Computer-Aided Design (CAD), Computer-Aided Manufacturing (CAM), and Computer Numerical Control (CNC) technologies.

CAD systems are used to create the geometry of a part using mathematical representations such as points, curves, surfaces, and volumes. Complex geometries are commonly described by parametric models, including B-splines and NURBS, which provide a flexible and accurate representation of free-form shapes.

The designed geometry is then transferred to a CAM system, where the machining strategy and the corresponding toolpaths are generated. These toolpaths define the trajectory that the cutting tool must follow to manufacture the desired part.
![alt text](image.png)

Figure 1. Digital manufacturing chain from CAD design to CNC machining.

The generated toolpath is subsequently processed by a postprocessor, which converts the CAM data into a machine-specific NC program. This program contains the motion and machining instructions required by the target machine tool.

Finally, the CNC controller interprets the NC code, performs trajectory interpolation and motion planning, and generates the axis commands necessary to execute the machining process. The complete CAD/CAM/CNC chain enables the transformation of a digital design into a physical component through an automated manufacturing workflow.

Although this digital manufacturing chain is well established, several challenges arise during the generation and execution of toolpaths. These challenges motivate the problem addressed in this work and are discussed in the following section.

## 2. Problem Statement

### 2.1. Origin of the problem

During the CAM stage, a continuous toolpath is often divided into small straight segments. These segments are sent to the CNC controller as G01 commands.

![Toolpath discretization](../Figures/figure2_toolpath_discretization.png)

*Figure 2. Continuous toolpath and its linear approximation.*

At the junction of two segments, the tool must change its direction. If the tool moves at a non-zero speed, a sudden change in direction requires an acceleration that the machine cannot physically produce.

The machine must therefore slow down or stop at sharp corners. This increases the cycle time. If the machine tries to maintain a high speed, it may also produce vibrations and tracking errors.

The problem starts at the CAM stage, but the proposed solution is applied in the CNC trajectory generation module, before the axis control loops.

### 2.2. Requirements for solving the problem

To obtain smooth motion, the toolpath must satisfy the following geometric conditions:

| Continuity | Meaning |
|---|---|
| $G^0$ | The segments share the same position at their junction. |
| $G^1$ | The tangent direction is continuous. |
| $G^2$ | The curvature is continuous. |

![Geometric continuity](../Figures/figure3_geometric_continuity.png)

*Figure 3. Position, tangent and curvature continuity.*

Curvature, represented by $\kappa$, describes how quickly the direction of a curve changes along the path. A straight line has zero curvature, while a circle of radius $R$ has a curvature of $1/R$.

At constant feedrate, the normal acceleration is:

$$
a_n = v^2\kappa
$$

where $v$ is the feedrate.

This equation shows the link between geometry and the physical motion of the machine. A high curvature requires a high acceleration for the same speed.

The solution must therefore satisfy the following requirements:

- Ensure $G^2$ continuity.
- Control the geometric error.
- Minimize the maximum curvature.
- Respect the machine's velocity, acceleration and jerk limits.
- Reduce computation time.

### 2.3. Existing solutions and their limitations

According to the literature review in [1], there are two main groups of toolpath smoothing methods.

![Global and local smoothing](../Figures/figure4_smoothing_methods.png)

*Figure 4. Global toolpath smoothing and local corner smoothing.*

#### A. Global toolpath smoothing

These methods use splines to replace a group of linear segments with a smooth curve. Some methods use curvature or pseudo-jerk as optimization criteria.

However, higher-order splines can create unwanted oscillations, especially when the segments are very short.

Controlling the geometric error can also require a large amount of computation. Improving overall smoothness does not necessarily minimize the maximum curvature.

#### B. Local corner smoothing

These methods keep the straight portions of the toolpath and replace only the sharp corners with smooth curves.

| Authors | Method | Main result or limitation |
|---|---|---|
| Jouaneh et al. | Circular arcs | $G^1$ continuity, but curvature changes suddenly. |
| Jouaneh et al. | Double clothoids | Improve curvature continuity. |
| Yutkowitz and Chester | Fourth-order polynomials | Continuous acceleration, but high computation cost. |
| Pateloup et al. and Zhang et al. | Cubic B-splines | Smooth corner transitions. |
| Zhao et al. | Spline blending | Calculate curvature peaks, but real-time curvature optimization is computationally expensive. |

### 2.4. Research gap

Previous studies already considered curvature and achieved smooth corner transitions.

However, a continuous curvature does not necessarily mean a low maximum curvature.

![Maximum curvature comparison](../Figures/figure5_maximum_curvature.png)

*Figure 5. Example of two G² Bézier curves with different maximum curvatures, at the same transition length.*

For a given normal acceleration limit, the maximum constant speed in a corner is:

$$
v_{\max}=\sqrt{\frac{a_{\max}}{\kappa_{\max}}}
$$

Reducing the maximum curvature allows the tool to move faster without exceeding this acceleration limit.

The remaining challenge is to find a suitable curve with a low maximum curvature, while respecting the geometric tolerance and reducing computation time.

### 2.5. Research question

How can the maximum curvature of a corner transition be minimized to increase the cornering speed and reduce cycle time, while respecting G² continuity, geometric tolerances, machine motion limits and computation time requirements?

### 2.6. Proposed solution and reproduction objective

Sencer et al. (2015) [1] propose a local corner smoothing algorithm based on a fifth-degree Bézier curve.

The method has three main steps:

1. **Corner smoothing:** Smooth the corners and optimize the curve shape for a fixed transition length. Then adjust the curve size according to the geometric tolerance.
2. **Feedrate scheduling:** Plan the feedrate while respecting acceleration and jerk limits.
3. **Trajectory interpolation:** Interpolate the trajectory to generate position commands for the machine axes.

To reduce computation time, the authors calculate the optimal shape parameter in advance for different corner angles and use a regression model to estimate it during trajectory generation.

The objective of this project is to reproduce the method in MATLAB and compare the numerical results with those published in the reference article.


## 3. Methodology and Mathematical Formulation

### 3.1. Local Corner Blending Strategy

**Method selected: Local corner blending**

- The original toolpath consists of two consecutive linear segments.
- Only the sharp corner region is replaced by a smooth curve.
- The remaining linear segments are preserved.
- A quintic Bézier curve is used to construct the transition.

![Quintic Bézier corner blending](../Figures/figure2_corner_blending.png)

*Figure 6 — Quintic Bézier corner blending, adapted from Figure 2 of Sencer et al. (2015).*

**Geometric configuration (Figure 6a):**

- $P_{\mathrm{start}}$: starting point of the incoming segment.
- $P_{\mathrm{trans}}$: original sharp corner.
- $P_{\mathrm{end}}$: ending point of the outgoing segment.
- $\theta$: interior corner angle.

**Main requirements:**

1. Ensure $G^2$ geometric continuity.
2. Minimize the maximum curvature.
3. Respect the geometric tolerance.

### 3.2. Quintic Bézier Curve Construction


**Why a quintic Bézier curve instead of a cubic Bézier curve?**

**Cubic Bézier — Degree 3, four control points**

- **$G^0$ — Position continuity:** The curve connects the two linear segments.
- **$G^1$ — Tangent continuity:** The tangent directions are aligned at both junctions.
- **$G^2$ — Curvature continuity:** A single cubic Bézier curve cannot generally satisfy the required zero-curvature conditions at both junctions while producing a nontrivial corner transition.

**Quintic Bézier — Degree 5, six control points**

- **$G^0$ — Position continuity:** $P_0$ and $P_5$ define the connections with the linear segments.
- **$G^1$ — Tangent continuity:** $P_1$ and $P_4$ are positioned to match the tangent directions.
- **$G^2$ — Curvature continuity:** $P_2$ and $P_3$ are determined from the second-derivative conditions to obtain zero curvature at both junctions.
- **$C^2$ — Motion continuity:** With suitable time-based interpolation and feedrate planning, the $G^2$ path can be followed with continuous position, velocity, and acceleration.

**Therefore, the quintic Bézier curve provides sufficient geometric flexibility to achieve $G^2$ corner blending, which supports $C^2$ continuous CNC motion when combined with appropriate trajectory planning and interpolation.**

**Parametric equation — Equation (1):**

$$
B(u)=\sum_{i=0}^{5}
\binom{5}{i}(1-u)^{5-i}u^iP_i,
\qquad u\in[0,1]
$$

- $P_0$ and $P_5$: beginning and end of the Bézier transition.
- $P_1,P_2,P_3,P_4$: intermediate control points.

**Step 1 — Determine the tangent directions (Equation 5):**

$$
\mathbf{t}_s=
\frac{P_{\mathrm{trans}}-P_{\mathrm{start}}}
{\|P_{\mathrm{trans}}-P_{\mathrm{start}}\|}
$$

$$
\mathbf{t}_e=
\frac{P_{\mathrm{end}}-P_{\mathrm{trans}}}
{\|P_{\mathrm{end}}-P_{\mathrm{trans}}\|}
$$

- $\mathbf{t}_s$: incoming unit tangent vector.
- $\mathbf{t}_e$: outgoing unit tangent vector.

**Step 2 — Position the transition endpoints (Equation 4):**

The transition length is:

$$
L_T=2c+d
$$

The first and last control points are placed at a distance
$L_T$ from the original corner:
$$
\boxed{
P_0=P_{\mathrm{trans}}-L_T\mathbf{t}_s
}
$$

$$
\boxed{
P_5=P_{\mathrm{trans}}+L_T\mathbf{t}_e
}
$$

### 3.3. Derivation of the Geometric Continuity Conditions

**Step 3 — First derivative: $G^1$ continuity**

At the endpoints, Equation (3) gives:

$$
B_u(0)=5(P_1-P_0)
$$

$$
B_u(1)=5(P_5-P_4)
$$

- The first derivative defines the tangent direction.
- For $G^1$ continuity, the Bézier tangent must align with
  the neighboring linear segment.

The authors therefore impose:

$$
\boxed{
P_1=P_0+c\mathbf{t}_s
}
$$

$$
\boxed{
P_4=P_5-c\mathbf{t}_e
}
$$

**Step 4 — Second derivative: $G^2$ continuity**

The second derivatives at the endpoints are:

$$
B_{uu}(0)=20(P_2-2P_1+P_0)
$$

$$
B_{uu}(1)=20(P_5-2P_4+P_3)
$$

- Straight segments have zero curvature.
- $G^1$ continuity alone does not ensure curvature continuity.
- The authors impose zero second derivatives at both endpoints
  as a sufficient condition for zero curvature.

$$
B_{uu}(0)=0,\qquad B_{uu}(1)=0
$$

**Step 5 — Determine $P_2$:**

$$
P_2-2P_1+P_0=0
$$

$$
P_2=2P_1-P_0
$$

Substituting $P_1=P_0+c\mathbf{t}_s$:

$$
\boxed{P_2=P_0+2c\mathbf{t}_s}
$$

**Step 6 — Determine $P_3$:**

$$
P_5-2P_4+P_3=0
$$

$$
P_3=2P_4-P_5
$$

Substituting $P_4=P_5-c\mathbf{t}_e$:

$$
\boxed{P_3=P_5-2c\mathbf{t}_e}
$$

**Final result — Six control points (Equation 9):**

$$
\begin{aligned}
P_0 &= P_{\mathrm{trans}}-(2c+d)\mathbf{t}_s\\
P_1 &= P_0+c\mathbf{t}_s\\
P_2 &= P_0+2c\mathbf{t}_s\\
P_3 &= P_5-2c\mathbf{t}_e\\
P_4 &= P_5-c\mathbf{t}_e\\
P_5 &= P_{\mathrm{trans}}+(2c+d)\mathbf{t}_e
\end{aligned}
$$

**Key findings:**

- $P_0,P_1,P_2$ are aligned with the incoming segment.
- $P_3,P_4,P_5$ are aligned with the outgoing segment.
- The resulting transition satisfies the required $G^2$
  geometric continuity conditions.
- The ratio $n=c/d$ controls the Bézier shape and will be
  optimized in the next section.





### 3.4. Curvature Optimization

The first objective has been achieved: the quintic Bézier curve
provides a $G^2$-continuous transition between the two linear
segments.

However, several Bézier curves can satisfy these continuity
conditions while having different curvature distributions.

The next objective is therefore to determine the curve geometry
that minimizes the maximum curvature.

#### 3.4.1. Physical Motivation: Curvature and CNC Acceleration

**Why is curvature optimization necessary?**

- In CNC machining, the tool must change its direction when
  passing through a corner.
- This change of direction requires acceleration.
- A sharper curve produces higher curvature and requires
  greater normal acceleration at the same feedrate.
- Machine drives have acceleration limits that must not
  be exceeded.

The acceleration along a toolpath can be decomposed into
tangential and normal components:

$$
\mathbf{a}=\dot{v}\mathbf{T}+v^2\kappa\mathbf{N}
$$

where:

- $v$: toolpath feedrate.
- $\dot{v}=dv/dt$: tangential acceleration.
- $\kappa$: toolpath curvature.
- $\mathbf{T}$: unit tangent vector.
- $\mathbf{N}$: unit normal vector.

**Assumption used by the authors: Constant cornering speed**

If the tool moves through the corner at constant speed:

$$
\dot{v}=0
$$

The tangential acceleration disappears, giving Equation (16):

$$
\boxed{\mathbf{a}=v^2\kappa\mathbf{N}}
$$

Considering the maximum curvature and a prescribed normal
acceleration limit:

$$
\boxed{
v_{\mathrm{cornering,max}}=
\sqrt{\frac{a_{\max}}{\kappa_{\max}}}
}
$$

Therefore, minimizing $\kappa_{\max}$ allows a higher
cornering speed without exceeding the acceleration limit.
**Physical interpretation:**

- For a fixed feedrate $v$, acceleration increases with curvature.
- Reducing the maximum curvature reduces the peak normal
  acceleration required for cornering.
- This can allow a higher feedrate without exceeding the
  machine acceleration limits.

**Optimization objective:**

$$
\boxed{\min(\kappa_{\max})}
$$

where $\kappa_{\max}$ is the maximum curvature along the
Bézier transition.

#### 3.4.2. Influence of the Control-Point Ratio — Figure 3

**Question: How do the geometric parameters $c$ and $d$ affect the Bézier curve?**

The shape of the quintic Bézier curve is controlled by two Euclidean distances, $c$ and $d$, which determine the positions of its control points.

The transition length is defined as:

$$
L_T=2c+d
$$

**Geometric effects (Figure 3a):**

- **Increasing $d$:** When the transition endpoints are fixed, the intermediate control points move further away from the original corner $P_{\mathrm{trans}}$, leading to a larger cornering error.
- **Increasing $c$:** The intermediate control points move closer to $P_{\mathrm{trans}}$, reducing the cornering error.
- **Effect on curvature:** Changing $c$ and $d$ also modifies the Bézier shape and its curvature distribution.
- **Trade-off:** A smaller cornering error does not necessarily mean a lower maximum curvature.

**Next question:** How can these two parameters be adjusted to minimize the maximum curvature of the Bézier transition?
**Question: How do the geometric parameters $c$ and $d$ affect the Bézier curve?**

The shape of the quintic Bézier curve is controlled by two Euclidean distances, $c$ and $d$, which determine the positions of its control points.

The transition length is defined as:

$$
L_T=2c+d
$$

**Geometric effects (Figure 3a):**

- **Increasing $d$:** With fixed junction points, the intermediate control points move further away from the original corner $P_{\mathrm{trans}}$, increasing the cornering error.
- **Increasing $c$:** The intermediate control points move closer to $P_{\mathrm{trans}}$, reducing the cornering error.
- **Effect on curvature:** Changing $c$ and $d$ modifies the Bézier shape and its curvature distribution.
- **Trade-off:** A smaller cornering error does not necessarily produce a lower maximum curvature.

**Introduction of the control-point ratio**

To investigate the influence of these two parameters on curvature, the authors introduce:

$$
\boxed{n=\frac{c}{d}}
$$

By keeping the transition length fixed at $L_T=1$ (Equation 18), the two parameters can be expressed using only $n$:

$$
d=\frac{1}{2n+1},\qquad c=\frac{n}{2n+1}
$$

The influence of $n$ on the curvature distribution is examined in Figure 3(b), for a fixed corner angle $\theta=60^\circ$.

- For each value of $n$, the curvature $\kappa(u)$ is calculated along the Bézier curve.
- The curvature is obtained from the analytical expression in Equation (17).
- Different values of $n$ produce different curvature distributions, even though the $G^2$ continuity conditions remain satisfied.

**Maximum curvature optimization (Figure 4)**

The objective is to determine the value of $n$ that minimizes the maximum curvature along the Bézier transition.

The authors use the following procedure:

1. Fix the corner angle $\theta$ and the transition length $L_T=1$.
2. Vary the ratio $n$ over the interval $[0,2]$.
3. Calculate the curvature at 100 discrete values of the Bézier parameter $u$.
4. Extract the maximum curvature for each value of $n$:

$$
\kappa_{\max}(n,\theta)=\max_{u\in[0,1]}\kappa(u,n,\theta)
$$

5. Find the ratio that minimizes this maximum:

$$
\boxed{
n_{\mathrm{opt}}(\theta)=
\underset{n}{\operatorname{arg\,min}}
\left[\kappa_{\max}(n,\theta)\right]
}
$$

Figure 4 illustrates this optimization for three corner angles: $\theta=40^\circ$, $80^\circ$ and $120^\circ$.

The process is then repeated for corner angles ranging from $10^\circ$ to $150^\circ$. The resulting optimal ratios are used to establish a direct relationship between $n_{\mathrm{opt}}$ and $\theta$.

Using power-law regression, the authors obtain Equation (19):

$$
\boxed{
n_{\mathrm{opt}}(\theta)=
\frac{\theta^{0.9927}}{2.0769}
}
$$

where $\theta$ is expressed in radians.

This relationship allows the optimal control-point ratio to be estimated directly from the corner angle, without performing the numerical optimization for every CNC corner.

### 3.5. Control of the Cornering Error

After determining the optimal control-point ratio,
the Bézier curve must also satisfy the geometric
tolerance imposed by the machining process.

According to Sencer et al. (2015), the maximum
cornering error occurs at the midpoint of the
symmetric Bézier curve, where $u=0.5$.

The maximum deviation from the original corner is
defined by Equation (20):

$$
\varepsilon =
\left\|P_{\mathrm{trans}}-B(0.5)\right\|
$$

Using the Bézier control-point construction, the
maximum cornering error can be expressed as:

$$
\varepsilon =
\frac{7n+16}{32}
d\sqrt{2+2\cos(\theta)}
$$

where $n=c/d$, $\theta$ is the interior corner
angle, and $d$ is a geometric parameter.

To determine $d$, the equation is rearranged:

$$
32\varepsilon =
(7n+16)d\sqrt{2+2\cos(\theta)}
$$

Therefore:

$$
d =
\frac{32\varepsilon}
{(7n+16)\sqrt{2+2\cos(\theta)}}
$$

Since $c=nd$, the second parameter is:

$$
c =
\frac{32n\varepsilon}
{(7n+16)\sqrt{2+2\cos(\theta)}}
$$

These expressions correspond to Equation (23)
of the reference article.

Unlike the previous curvature optimization,
where $L_T=1$ was fixed, the transition length
is now determined by the prescribed tolerance:

$$
L_T=2c+d
$$

Thus, the optimal ratio determines the shape
of the Bézier curve, while the tolerance controls
its size.

The values of $c$ and $d$ can then be used
to construct the six control points.


## 4. MATLAB Implementation

### 4.1. Geometric Construction of the Quintic Bézier Curve

The geometric corner-smoothing method was first
implemented in MATLAB using the equations presented
in Section 3.1.

The initial toolpath was defined by three points:

$$
P_{\mathrm{start}}=(0,0),\quad
P_{\mathrm{trans}}=(1,1),\quad
P_{\mathrm{end}}=(2,0)
$$

For this first example, the transition length was
chosen as half the length of the incoming segment,
with $c=L_T/4$ and $d=L_T/2$.

The six control points were calculated and the
quintic Bézier curve was evaluated using 100
equally spaced values of $u$.

![Quintic Bézier corner smoothing](../Figures/bezier_quintic.png)

*Figure 4.1 — Original toolpath, control polygon and
quintic Bézier curve.*

The resulting curve replaces the sharp corner
with a smooth transition. The control-point
arrangement ensures tangent alignment and zero
curvature at the junctions, as described in
Section 3.2.

### 4.2. Effect of the Control-Point Ratio

The influence of the ratio $n=c/d$ on the Bézier
curve was investigated using the method described
in Section 3.3.

Following Figure 3(a) of Sencer et al. (2015),
the corner angle was fixed at 60 degrees and the
transition length at $L_T=1$.

Three ratios were considered:

$$
n=0.2,\quad n=0.6,\quad n=0.9
$$

For each ratio, the parameters $c$ and $d$ and
the six control points were recalculated while
keeping $P_0$ and $P_5$ fixed.

![Effect of n on the Bezier curve](../Figures/effect_of_control_point_ratio_on_bezier_curve.png)

*Figure 4.2 — Influence of the control-point ratio
on the quintic Bézier shape, based on Figure 3(a)
.*

The results show that changing $n$ modifies the
shape of the transition without changing its
start and end points.

The next step is to calculate the curvature for
each ratio and compare the results with
Figure 3(b) of the article.

### 4.3. Effect of the Control-Point Ratio on Curvature

The curvature of the quintic Bézier curves was calculated in MATLAB using the formulation presented in Section 3.3.

Following Figure 3(b) of Sencer et al. (2015), the corner angle and transition length were fixed at:

$$
\theta=60^\circ,\qquad L_T=1
$$

Three control-point ratios were investigated:

$$
n=0.2,\qquad n=0.6,\qquad n=0.9
$$

For each ratio, the six control points and the corresponding Bézier curve were calculated.

The first and second derivatives of the $x$ and $y$ coordinates were approximated numerically using the MATLAB `gradient()` function.

The curvature was then evaluated at 500 equally spaced values of the Bézier parameter $u$.

![Effect of n on Bezier curvature](../Figures/Effect_of_n_on_bezier_curve.png)

*Figure 4.3 — Effect of the control-point ratio on the curvature of the quintic Bézier curve, based on Figure 3(b) of Sencer et al. (2015).*

The results show that changing the ratio $n$ modifies the curvature distribution along the Bézier curve.

For $n=0.2$, two curvature peaks appear near the beginning and end of the curve.

For $n=0.6$, the curvature distribution is more uniform, with a lower maximum value.

For $n=0.9$, the maximum curvature occurs near the middle of the curve.

These results follow the general trends presented in the original article.

This analysis shows that the control-point ratio influences not only the geometric shape of the transition but also its maximum curvature.

The next step is to determine the optimal ratio $n$ that minimizes the maximum curvature.


## 5. Numerical Results and Validation
## 6. Critical Discussion
## 7. Conclusion

## References