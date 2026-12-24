# The Kalman Filter

*Recommended introduction:* [Why Kalman Filters Work So Well](https://www.youtube.com/watch?v=zFmO_b05jU4), a video by The Synthetic Mind.

## 1. Introduction

A tracker never observes a target directly. It receives a sequence of noisy
position reports and must estimate from them where the target is and how fast
it is moving. The Kalman filter (Kalman, 1960) is the standard solution to this
problem when the target's motion and the sensor's errors can be described by
linear equations with Gaussian noise.

The filter maintains an *estimate* of the target's state together with a
measure of the *uncertainty* of that estimate. Each time a new scan arrives it
performs two operations. The *prediction step* advances the estimate to the
time of the scan. The *update step* corrects the predicted estimate using the
measurement taken at that time.

![One simulated target, its detections and the resulting track](figures/kalman_track.png)

**Figure 1.** A Kalman filter following one simulated target from `sim.py`,
seen from above. The filter receives only the detections. The track is its
running estimate, and each circle shows the uncertainty of that estimate at two
standard deviations. The circles shrink as detections accumulate, and the
uncertainty grows again at the one scan where the detection is missing. False
alarms are omitted.

**Table 1.** The two steps of the filter.

| Step | Effect on the estimate | Effect on the uncertainty |
|---|---|---|
| Prediction | Advanced in time according to the motion model | Increases |
| Update | Moved toward the measurement | Decreases |

Sections 2 to 5 develop the filter for a single coordinate, where every
quantity is an ordinary number. Section 6 states the general matrix form.
Section 7 examines the behaviour of the filter over a sequence of scans, and
Section 8 relates the theory to the implementation in `03_tracker.ipynb`.
Section 9 collects the equations for reference and Section 10 gives exercises.

## 2. Estimates and uncertainty

Let $x$ denote the true position of a target along one axis. The filter does
not know $x$. It holds an estimate $\hat{x}$ and a variance $P$, where

$$
P = \mathrm{E}\big[(\hat{x} - x)^2\big]
$$

is the expected squared error of the estimate. A small $P$ indicates a
confident estimate and a large $P$ an uncertain one. The pair $(\hat{x}, P)$
may be pictured as a bell curve centred on $\hat{x}$ with width $\sqrt{P}$.

Two elementary properties of variance are used throughout. For a constant $a$
and independent random quantities $u$ and $w$,

$$
\mathrm{Var}(au) = a^2\mathrm{Var}(u), \qquad
\mathrm{Var}(u + w) = \mathrm{Var}(u) + \mathrm{Var}(w).
$$

## 3. The prediction step

Suppose the estimate was last corrected at time $t$ and a scan arrives at time
$t + \Delta t$. Under a constant-velocity model, a target at position $x$ with
speed $v$ moves to

$$
x' = x + v\Delta t + \text{(random disturbance)}.
$$

The predicted estimate is obtained by applying the same rule to the current
estimates of position and speed. Its variance, for $\Delta t = 1$, is

$$
P^- = P_{xx} + 2P_{xv} + P_{vv} + q_x ,
$$

where $P_{xx}$ and $P_{vv}$ are the variances of the position and speed
estimates, $P_{xv}$ is their covariance, and $q_x$ is the variance contributed
by the random disturbance. Every term on the right is added to $P_{xx}$, so the
prediction is less certain than the estimate it was computed from. The
superscript minus sign marks a quantity that has been predicted but not yet
corrected.

## 4. The update step

### 4.1 Statement of the problem

At the time of the scan, two independent estimates of the same quantity are
available.

**Table 2.** The two estimates combined by the update step. Both refer to the
position of the target at the time of the current scan.

| | Predicted estimate | Measurement |
|---|---|---|
| Symbol | $\hat{x}^-$, with variance $P^-$ | $z$, with variance $R$ |
| Source | The previous estimate, advanced by the motion model | The sensor, at the current time |
| Information used | All earlier scans | The current scan only |
| Source of error | Unmodelled changes in the target's speed | Sensor noise |

The measurement is not a report of an earlier position. It is a noisy
observation of where the target is now, and the prediction is an inference
about where the target is now. The problem is to combine them into a single
estimate $\hat{x}^+$ that is better than either.

### 4.2 Derivation of the gain

Consider estimates formed as a weighted average of the two,

$$
\hat{x}^+ = (1 - K)\hat{x}^- + K z = \hat{x}^- + K(z - \hat{x}^-).
\tag{1}
$$

The weights sum to one, so that if both inputs are correct on average the
result is also correct on average. The scalar $K$ is called the *gain*, and the
difference $z - \hat{x}^-$ the *innovation*.

Because the errors of the two inputs are independent, the properties of
Section 2 give the variance of (1) as

$$
P^+(K) = (1 - K)^2 P^- + K^2 R.
\tag{2}
$$

This is a quadratic in $K$ with a single minimum. Setting its derivative to
zero,

$$
\frac{dP^+}{dK} = -2(1 - K)P^- + 2KR = 0 ,
$$

yields the *Kalman gain*

$$
K = \frac{P^-}{P^- + R}.
\tag{3}
$$

Substituting (3) into (2) and simplifying gives the variance of the optimal
estimate:

$$
P^+ = \frac{P^- R}{P^- + R} = (1 - K)P^-.
\tag{4}
$$

Equations (1), (3) and (4) constitute the update step.

### 4.3 Example

Let the prediction be $\hat{x}^- = 10$ with $P^- = 4$, and the measurement
$z = 12$ with $R = 1$. Then

$$
K = \frac{4}{4 + 1} = 0.8, \qquad
\hat{x}^+ = 10 + 0.8(12 - 10) = 11.6, \qquad
P^+ = (1 - 0.8) \times 4 = 0.8 .
$$

![The prediction, the detection and the updated estimate on one axis](figures/kalman_blend.png)

**Figure 2.** The update step of Section 4.3. The dashed drone is the
prediction, the white marker is the detection, and the solid drone is the
updated estimate. It lies between the two, nearer to the more certain one, and
its curve is narrower than both. The bar underneath shows the innovation and
the fraction of it, the gain, by which the estimate moves.

Table 3 evaluates equation (2) for several values of $K$ and confirms that
$K = 0.8$ is the minimum.

**Table 3.** Variance of the weighted average for $P^- = 4$ and $R = 1$.

| $K$ | $P^+(K)$ | Interpretation |
|---|---|---|
| 0 | 4.00 | Measurement ignored |
| 0.5 | 1.25 | Unweighted average |
| 0.7 | 0.85 | |
| **0.8** | **0.80** | Kalman gain |
| 0.9 | 0.85 | |
| 1 | 1.00 | Prediction ignored |

![Variance of the blend as a function of the gain](figures/kalman_gain_curve.png)

**Figure 3.** Equation (2) for the example. The total variance is the sum of a
part inherited from the prediction, which falls as $K$ increases, and a part
inherited from the detection, which rises. The Kalman gain is the point where
the total is smallest, and the slope there is zero. Using either input alone,
at $K = 0$ or $K = 1$, gives a larger variance.

## 5. Properties of the update

### 5.1 Interpretation of the gain

By equation (3) the gain depends on both variances and on nothing else. In
particular it does not depend on the values $\hat{x}^-$ and $z$. It lies
between 0 and 1 and equals the prediction's share of the total uncertainty.

The gain is not a measure of the quality of the prediction. By equation (1) it
is the fraction of the innovation by which the estimate is moved. A gain near 1
arises when the prediction is uncertain relative to the measurement, and the
estimate then follows the measurement closely. A gain near 0 arises when the
prediction is already confident, and the measurement then changes it very
little.

**Table 4.** The update for several prediction variances, with
$\hat{x}^- = 10$, $z = 12$ and $R = 1$.

| $P^-$ | $K$ | $\hat{x}^+$ | $P^+$ |
|---|---|---|---|
| 0.01 | 0.01 | 10.02 | 0.0099 |
| 0.25 | 0.20 | 10.40 | 0.20 |
| 1 | 0.50 | 11.00 | 0.50 |
| 4 | 0.80 | 11.60 | 0.80 |
| 100 | 0.99 | 11.98 | 0.99 |

### 5.2 Reduction of variance

**Proposition 1.** If $P^- > 0$ and $R > 0$, then $P^+ < P^-$ and $P^+ < R$.

*Proof.* From equation (4),

$$
P^+ = P^- \cdot \frac{R}{P^- + R} = R \cdot \frac{P^-}{P^- + R}.
$$

Both fractions are strictly less than 1 when $P^-$ and $R$ are positive. ∎

The result also follows from the derivation. The choices $K = 0$ and $K = 1$ in
equation (2) correspond to using one input alone, and give variances $P^-$ and
$R$. The minimum over all $K$ cannot exceed either.

Equation (4) may be rewritten as

$$
\frac{1}{P^+} = \frac{1}{P^-} + \frac{1}{R}.
\tag{5}
$$

The reciprocal of a variance is called *precision* or *information*.
Equation (5) states that the information in two independent estimates adds. In
the example, $1/4 + 1/1 = 1.25$ and $1/1.25 = 0.8$.

![Gain and blended variance](figures/kalman_gain.png)

**Figure 4.** Left: the Kalman gain as a function of the prediction variance,
for $R = 1$. Right: the updated variance $P^+$ compared with the variance of
each input alone. The updated variance is below both for every value of $P^-$.

### 5.3 Bayesian interpretation

The derivation of Section 4.2 considers only weighted averages. A stronger
statement is available when the errors are Gaussian. If the prediction and the
measurement are each represented by a Gaussian density, Bayes' rule gives the
density of $x$ given both as their normalised product, which is again Gaussian
with mean (1) and variance (4). Under the Gaussian assumption, therefore, no
estimator of any form has a smaller expected squared error.

### 5.4 Limitations

Proposition 1 concerns the variance computed by the filter. That variance
equals the true expected squared error only if the assumptions of the
derivation hold.

**Table 5.** Assumptions of the update step and the consequence of violating
each.

| Assumption | Consequence of violation |
|---|---|
| The measurement originates from the target being tracked | A false alarm displaces the estimate, while the computed variance still decreases |
| The errors of the prediction and the measurement are independent | Equation (2) omits a term, and the computed variance is wrong |
| The variances $q$ and $R$ are correct | The filter is overconfident or underconfident |
| The target follows the assumed motion model | After a manoeuvre the estimate lags behind the target |

The first row deserves emphasis. Equation (4) contains neither $z$ nor
$\hat{x}^-$, so a measurement far from the prediction reduces the computed
variance by exactly as much as one close to it. The filter cannot detect an
implausible measurement by itself. A tracker must therefore decide which
measurements are acceptable before the update is applied. This is the role of
the gate described in Section 6.

## 6. The multivariate filter

In the tracker the state is the vector
$\mathbf{x} = [x,\ \dot{x},\ y,\ \dot{y}]^{\mathsf{T}}$ and the uncertainty
is a $4 \times 4$ covariance matrix $\mathbf{P}$. The scalar equations become
matrix equations of the same form.

*Prediction.*

$$
\hat{\mathbf{x}}^- = \mathbf{F}\hat{\mathbf{x}}, \qquad
\mathbf{P}^- = \mathbf{F}\mathbf{P}\mathbf{F}^{\mathsf{T}} + \mathbf{Q}
$$

*Update.*

$$
\mathbf{S} = \mathbf{H}\mathbf{P}^-\mathbf{H}^{\mathsf{T}} + \mathbf{R}, \qquad
\mathbf{K} = \mathbf{P}^-\mathbf{H}^{\mathsf{T}}\mathbf{S}^{-1}
$$

$$
\hat{\mathbf{x}}^+ = \hat{\mathbf{x}}^- + \mathbf{K}(\mathbf{z} - \mathbf{H}\hat{\mathbf{x}}^-), \qquad
\mathbf{P}^+ = (\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{P}^-
$$

Here $\mathbf{F}$ is the transition matrix of the motion model and $\mathbf{Q}$
the covariance of its random disturbance. The matrix $\mathbf{H}$ selects the
measured components of the state, in this case $x$ and $y$, and $\mathbf{R}$ is
the covariance of the sensor noise. The matrix $\mathbf{S}$ is the covariance
of the innovation and corresponds to the denominator $P^- + R$ of equation (3).

For one coordinate of the constant-velocity model with time step $\Delta t$ and
noise intensity $q$,

$$
\mathbf{F} = \begin{bmatrix} 1 & \Delta t \cr 0 & 1 \end{bmatrix}, \qquad
\mathbf{Q} = q \begin{bmatrix} \Delta t^3/3 & \Delta t^2/2 \cr \Delta t^2/2 & \Delta t \end{bmatrix}.
$$

Proposition 1 generalises: $\mathbf{P}^- - \mathbf{P}^+$ is positive
semidefinite, so the uncertainty does not increase in any direction of the
state space. The speed components become more certain even though the sensor
does not measure speed. An error in speed produces an error in position one
time step later, so the two are correlated through the off-diagonal entries of
$\mathbf{P}$, and a measurement of position carries information about both.

![Covariance ellipses before and after one update](figures/kalman_covariance.png)

**Figure 5.** The uncertainty of one coordinate at scan 3 of Section 7, drawn
as ellipses in the plane of position error and speed error. The tilt of the
dashed ellipse is the covariance 0.68: if the predicted position is too high,
the predicted speed is probably too high as well. The detection constrains
position only, shown by the vertical band, here one unit beyond the predicted
position. The gain is 0.63 for position and 0.25 for speed, so the estimate
moves in both, and the updated ellipse is smaller in both.

The innovation covariance also provides a test of whether a measurement is
plausible. The *Mahalanobis distance*

$$
d = \sqrt{(\mathbf{z} - \mathbf{H}\hat{\mathbf{x}}^-)^{\mathsf{T}}\mathbf{S}^{-1}(\mathbf{z} - \mathbf{H}\hat{\mathbf{x}}^-)}
$$

expresses the size of the innovation in units of its own standard deviation. A
tracker accepts a measurement for a track only if $d$ is below a threshold
called the *gate*.

## 7. Behaviour over a sequence of scans

Figure 6 shows the variance of the $x$ position of a single track over 20
scans. The values are computed from the equations of Section 6 with
$q = 0.01$, $R = 1$ and $\Delta t = 1$. The track is started from one
measurement, so its initial position variance is 1, and its initial speed
variance is 1. No measurement is available at scans 12 and 13.

![Position variance and gain over 20 scans](figures/kalman_cycle.png)

**Figure 6.** Top: position variance over 20 scans. Each prediction raises the
variance and each update lowers it. The horizontal line is the variance of a
single measurement. Bottom: the gain used at each update.

**Table 6.** Selected values from Figure 6.

| Scan | Variance after prediction | Gain | Variance after update |
|---|---|---|---|
| 1 | 2.00 | 0.67 | 0.67 |
| 2 | 2.01 | 0.67 | 0.67 |
| 5 | 1.06 | 0.51 | 0.51 |
| 11 | 0.59 | 0.37 | 0.37 |
| 12 | 0.57 | no measurement | |
| 13 | 0.88 | no measurement | |
| 14 | 1.31 | 0.57 | 0.57 |
| 20 | 0.57 | 0.36 | 0.36 |

Three features of the figure follow from the theory.

*Initial transient.* At the first scans the speed is almost unknown. The term
$P_{vv}$ in the prediction variance of Section 3 is large, and each prediction
adds more than one unit of variance. As the speed estimate improves, the
increase per prediction becomes small.

*Steady state.* After about ten scans the increase in variance at each
prediction equals the decrease at each update, and the gain settles near 0.36.
The updated variance is then well below $R$: the track, having combined many
measurements, is more certain than any single one of them.

*Missed measurements.* When no measurement is available the update is omitted
and the predicted estimate is retained. This is called *coasting*. The variance
increases at every coasted scan, and the first update afterwards uses a
correspondingly larger gain.

## 8. Correspondence with the implementation

**Table 7.** Quantities of this chapter and their counterparts in
`03_tracker.ipynb` and `sim.py`.

| Quantity | Implementation |
|---|---|
| Motion model $\mathbf{F}$, $\mathbf{Q}$ with $q = 0.01$ | `CombinedLinearGaussianTransitionModel` of two `ConstantVelocity(0.01)` |
| Prediction step | `KalmanPredictor(motion)` |
| Measurement model $\mathbf{H}$, $\mathbf{R}$ | `sensor`, with `mapping=(0, 2)` and `noise_covar=np.diag([1.0, 1.0])` |
| Update step | `updater.update(hyp)` |
| Coasting | `track.append(hyp.prediction)` |
| Mahalanobis distance and gate | `DistanceHypothesiser` with `Mahalanobis()` and `missed_distance=3` |
| Initial speed variance of a new track | `np.diag([0, 1, 0, 1])` |

## 9. Summary

**Table 8.** The equations of the filter.

| Quantity | One coordinate | General form |
|---|---|---|
| Predicted estimate | $\hat{x}^- = \hat{x} + \hat{v}\Delta t$ | $\hat{\mathbf{x}}^- = \mathbf{F}\hat{\mathbf{x}}$ |
| Predicted uncertainty | $P^- = P_{xx} + 2P_{xv} + P_{vv} + q_x$ | $\mathbf{P}^- = \mathbf{F}\mathbf{P}\mathbf{F}^{\mathsf{T}} + \mathbf{Q}$ |
| Innovation | $z - \hat{x}^-$ | $\mathbf{z} - \mathbf{H}\hat{\mathbf{x}}^-$ |
| Innovation uncertainty | $P^- + R$ | $\mathbf{S} = \mathbf{H}\mathbf{P}^-\mathbf{H}^{\mathsf{T}} + \mathbf{R}$ |
| Gain | $K = P^- / (P^- + R)$ | $\mathbf{K} = \mathbf{P}^-\mathbf{H}^{\mathsf{T}}\mathbf{S}^{-1}$ |
| Updated estimate | $\hat{x}^+ = \hat{x}^- + K(z - \hat{x}^-)$ | $\hat{\mathbf{x}}^+ = \hat{\mathbf{x}}^- + \mathbf{K}(\mathbf{z} - \mathbf{H}\hat{\mathbf{x}}^-)$ |
| Updated uncertainty | $P^+ = (1 - K)P^-$ | $\mathbf{P}^+ = (\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{P}^-$ |

The main points of the chapter are these.

- The prediction and the measurement are two estimates of the same quantity at the same time.
- The gain is the fraction of the innovation by which the estimate moves. It is large when the prediction is uncertain relative to the measurement.
- The gain is the weight that minimises the variance of the result, and the result is more certain than either input.
- Prediction increases uncertainty and update decreases it. A track that receives no measurements coasts, and its uncertainty grows.
- The computed uncertainty is correct only when the assumptions of Table 5 hold. In particular the filter cannot recognise a false alarm, so a gate is applied before the update.

## 10. Exercises

1. A prediction $\hat{x}^- = 14$ has variance $P^- = 9$. A measurement $z = 20$ has variance $R = 3$. Compute $K$, $\hat{x}^+$ and $P^+$. (Answer: 0.75, 18.5, 2.25.)
2. Show from equation (3) that the unweighted average, $K = 0.5$, is optimal only when $P^- = R$.
3. Suppose the sensor is replaced by a noisier one with $R = 4$. State, without calculating, whether the steady-state gain of Figure 6 rises or falls. Check the answer by changing `R` in `docs/figures/kalman_figures.py`.
4. In `03_tracker.ipynb`, replace `make_truths(0.01)` with `make_truths(0.5)` and leave the filter unchanged. Identify the assumption of Table 5 that is now violated and describe the effect on the tracks.
5. A false alarm lies at a Mahalanobis distance of 5 from a track. Use equation (4) to explain why the gate must reject it before the update, instead of relying on the filter to give it little weight.

The figures in this chapter are drawn by `docs/figures/kalman_figures.py`, in the
style of the project blueprint.

## References

- Kalman, R. E. (1960). A new approach to linear filtering and prediction problems. *Journal of Basic Engineering*, 82(1), 35–45.

## Further reading

Listed from the most introductory to the most advanced.

- The Synthetic Mind. *Why Kalman Filters Work So Well*. Video. https://www.youtube.com/watch?v=zFmO_b05jU4
- Labbe, R. *Kalman and Bayesian Filters in Python*. Free online book, written as Jupyter notebooks.
- Stone Soup documentation, Tutorial 1: "An introduction to Stone Soup: using the Kalman filter".
- Simon, D. (2006). *Optimal State Estimation: Kalman, H∞, and Nonlinear Approaches*. Wiley.
- Särkkä, S. (2013). *Bayesian Filtering and Smoothing*. Cambridge University Press.
- Bar-Shalom, Y., Li, X. R., and Kirubarajan, T. (2001). *Estimation with Applications to Tracking and Navigation*. Wiley. The standard reference for target tracking.
