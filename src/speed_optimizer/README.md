# Speed Optimizer

This package implements two lap-to-lap learning approaches for autonomous racing:

- **ALIM:** Learning a spatial acceleration limit and regenerating the velocity profile.
- **RA:** Directly learning a spatial velocity profile from normalized risk feedback.

Both approaches use driving measurements from previous laps to adjust the reference velocity for subsequent laps.

## 1. ALIM: Acceleration Limit Learning

ALIM is an adapted implementation of the acceleration-limit learning method proposed by Alp et al.

For each track segment, three feedback signals are collected:

- RMS lateral tracking error
- Maximum absolute lateral tracking error
- Maximum absolute road-wheel steering angle

Three piecewise functions convert these measurements into acceleration increments.

$$
\Delta a_i = \Delta a_{e,i} + \Delta a_{p,i} + \Delta a_{\delta,i}
$$

The acceleration limit is updated as:

$$
a_{lim,i}^{k+1}
=\operatorname{clip}(a_{lim,i}^{k}+\lambda\Delta a_i,1,17)
$$

The updated acceleration limit is converted into a curvature-based velocity bound:

$$
v_{cap,i}=\sqrt{\frac{a_{lim,i}}{|\kappa_i|}}
$$

Forward and backward integration then generates the velocity profile under combined acceleration constraints.

The experimental learning gains are 1.0, 1.5, 2.0 and 3.0.

The baseline uses reconstructed piecewise rules rather than an exact reproduction of the original implementation.

## 2. RA: Risk-Adaptive Velocity Learning

Instead of learning an acceleration limit, RA directly updates the stored velocity of each track segment.

### Risk channels

| Channel | Feedback | Normalization reference |
|---|---|---|
| Tracking (T) | Lateral error | 5 m |
| Stability (S) | Vehicle sideslip | 12 degrees |
| Actuator (A) | Steering-wheel angle | 180 degrees |
| Feasibility (F) | Speed shortfall at high throttle | 5 m/s |

The instantaneous learning risk is the maximum over the selected channels.

For each segment, the 95th percentile of this composite risk is calculated. An additional lateral tracking-quality term is included:

$$
R_{lat,i}=R^{\ast}\frac{e_{95,i}}{e^{\ast}}
$$

$$
R_{eff,i}=\max(R_{95,i},R_{lat,i})
$$

### Velocity update

For segments with sufficient valid evidence, the nominal learning rule is:

$$
\tilde v_i^{k+1}
=v_i^k
\left(\frac{R^*+\epsilon}{R_{eff,i}+\epsilon}\right)^\gamma
$$

- Risk below target: increase velocity.
- Risk equal to target: maintain velocity.
- Risk above target: decrease velocity.

The main experimental parameters are:

| Parameter | Value |
|---|---:|
| Target risk | 0.50 |
| Learning exponent | 0.15 |
| Regularization constant | 0.02 |
| Lateral error reference | 0.75 m |
| Minimum local sample count | 8 |
| Lateral error trend threshold | 0.02 m |

A separate additive recovery rule is available for eligible segments with severe effective risk.

### Learning gates

The attribution mechanism determines whether the collected feedback is suitable for learning.

| State | Learning behavior |
|---|---|
| WARMUP | Hold stored velocity |
| TRANSIENT | Hold stored velocity |
| VALID | Allow normal risk-adaptive learning |
| SATURATED | Prevent upward exploration; optionally cap memory at achieved speed |
| UNSAFE | Prevent upward velocity updates |

The trend gate also suppresses positive learning when lateral tracking error increases between laps despite effective risk remaining below the target.

An UNSAFE classification does not necessarily produce an active velocity reduction.

### RA variants

| Variant | Learning channels | Saturation gate | Severe level includes peak |
|---|---|---|---|
| Original RA | T, S, A, F | Yes | Yes |
| RA-SF | T, S, A | Yes | No |
| RA-T | T | No | Yes |
| RA-TS | T, S | No | Yes |
| RA-TSA | T, S, A | No | Yes |

RA-SF separates longitudinal execution feasibility from the aggregated safety-related risk.

## 3. Velocity Projection

The RA velocity request passes through:

1. Attribution-based learning gates
2. Spatial smoothing
3. Acceleration constraints
4. Velocity bounds and local clamps
5. Incident-derived speed ceiling
6. Downward kinematic projection

ALIM uses its own velocity planner and shares the final incident ceiling and downward projection.

Both approaches use the same low-level controllers, runtime stability governor and independent safety monitor in the reported experimental configurations.

The stored velocity, commanded velocity and actual vehicle velocity are distinct quantities.

## 4. Source Files

| File | Description |
|---|---|
| `optimizer_node.py` | ROS2 interfaces, feedback collection and learning execution |
| `alim.py` | Acceleration-limit learning and velocity planning |
| `risk_adaptive.py` | Risk aggregation and direct velocity learning |
| `gates.py` | Attribution-based memory update restrictions |
| `projection.py` | Spatial smoothing and velocity constraints |
| `stability_guard.py` | Runtime stability-related velocity intervention |

Risk measurements and attribution classification are implemented in the `racing_measurement` and `state_machine` packages, respectively.

## 5. Further Documentation

- [Detailed algorithm specification](../../docs/ALGORITHM.md)
- [Experimental configurations](../../configs/)
- [Experimental results](../../docs/RESULTS.md)

The current implementation is an experimental research framework. No formal convergence or closed-loop safety guarantee is claimed.
