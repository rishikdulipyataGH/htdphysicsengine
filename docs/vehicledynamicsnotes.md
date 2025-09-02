# Vehicle Dynamics and Drifting Physics Reference

## Tire Physics Model

### Pacejka's Magic Formula

The tire model is the most critical component for realistic vehicle dynamics, especially for drifting. We use a simplified version of Pacejka's Magic Formula.

**Lateral Force (Cornering):**
```
Fy = D × sin(C × arctan(B × α - E × (B × α - arctan(B × α))))
```

Simplified version:
```
Fy = D × sin(C × arctan(B × α))
```

Where:
- α = slip angle (radians)
- B = stiffness factor (~10)
- C = shape factor (~1.3)
- D = peak value = μ × Fz (friction × load)
- E = curvature factor (omitted in simplified version)

**Longitudinal Force (Traction):**
```
Fx = D × sin(C × arctan(B × κ))
```

Where:
- κ = slip ratio
- B = stiffness factor (~10)
- C = shape factor (~1.65)
- D = peak value = μ × Fz

### Slip Angle

The slip angle is the angle between the tire's heading direction and its actual velocity vector:

```
α = arctan(Vy / |Vx|)
```

Where:
- Vy = lateral velocity at tire contact patch
- Vx = longitudinal velocity at tire contact patch

For drifting, large slip angles (> 10°) are common.

### Slip Ratio

The slip ratio represents wheel spin (acceleration) or lock-up (braking):

```
κ = (ω × R - Vx) / |Vx|  (during acceleration)
κ = (Vx - ω × R) / |Vx|  (during braking)
```

Where:
- ω = wheel angular velocity
- R = tire radius
- Vx = longitudinal velocity

Values:
- κ = 0: free rolling
- κ = 1: complete wheel spin
- κ = -1: complete lock-up

### Friction Circle

The total friction force is limited by the friction circle:

```
√(Fx² + Fy²) ≤ μ × Fz
```

This means longitudinal and lateral forces compete for available grip.

### Combined Slip Model

When both longitudinal and lateral slip occur simultaneously:

```
Fx_combined = Fx × (1 - γy × |α|)
Fy_combined = Fy × (1 - γx × |κ|)
```

Where γx and γy are coupling factors (~0.1 to 0.3).

## Weight Transfer

### Longitudinal Transfer (Acceleration/Braking)

During acceleration or braking, weight transfers between front and rear axles:

```
ΔFz = (ax × m × h) / L
Fz_front = Fz_static_front - ΔFz
Fz_rear = Fz_static_rear + ΔFz
```

Where:
- ax = longitudinal acceleration
- m = vehicle mass
- h = center of gravity height
- L = wheelbase

### Lateral Transfer (Cornering)

During cornering, weight transfers between inner and outer wheels:

```
ΔFz = (ay × m × h) / T
Fz_outer = Fz_static + ΔFz
Fz_inner = Fz_static - ΔFz
```

Where:
- ay = lateral acceleration
- T = track width

### Roll Effects

Vehicle roll during cornering:

```
φ = (ay × m × h) / (Kφ + m × g × h)
```

Where:
- φ = roll angle
- Kφ = roll stiffness

## Suspension Model

### Spring-Damper System

Each wheel has a spring-damper suspension:

```
Fsuspension = -ks × Δx - cs × Δv
```

Where:
- ks = spring stiffness (N/m)
- cs = damping coefficient (Ns/m)
- Δx = suspension compression
- Δv = compression velocity

### Load Calculation

The normal force on each tire:

```
Fz = Fstatic + Fsuspension + Fweight_transfer + Faero_downforce
```

## Drivetrain Model

### Engine Torque

Simplified engine torque curve:

```
τengine = τmax × f(RPM) × throttle
```

Where f(RPM) is the torque curve function.

### Transmission

Torque at wheels:

```
τwheel = τengine × igear × idiff × ηdrivetrain / ndriven_wheels
```

Where:
- igear = gear ratio
- idiff = differential ratio
- ηdrivetrain = efficiency (~0.85)
- ndriven_wheels = number of driven wheels

### Wheel Angular Acceleration

```
α = (τdrive - τbrake - Fx × R) / Iwheel
```

Where:
- Iwheel = wheel moment of inertia
- R = tire radius

## Aerodynamics

### Drag Force

```
Fdrag = 0.5 × ρ × Cd × A × v²
```

Where:
- ρ = air density (1.225 kg/m³)
- Cd = drag coefficient (~0.3)
- A = frontal area (~2.2 m²)
- v = velocity

### Downforce

```
Fdownforce = 0.5 × ρ × Cl × A × v²
```

Where Cl is the lift coefficient (negative for downforce).

## Drifting Physics

### Drift Initiation Techniques

1. **Handbrake Entry:**
   - Lock rear wheels (κ = -1)
   - Rear tires lose lateral grip
   - Car rotates around front axle

2. **Power Over:**
   - Apply excess throttle in turn
   - Rear wheels spin (κ > 0.2)
   - Lateral force reduces due to friction circle

3. **Scandinavian Flick:**
   - Turn opposite direction briefly
   - Quick steering reversal
   - Weight transfer initiates rotation

### Drift Angle

The drift angle (body slip angle) is:

```
β = arctan(vy / vx)
```

Where v is the vehicle's center of mass velocity.

For drifting:
- β > 10°: Light drift
- β > 20°: Moderate drift
- β > 30°: Extreme drift

### Drift Maintenance

Maintaining a drift requires balancing:

1. **Throttle Control:**
   ```
   τrear = f(β, ω, v)
   ```
   More throttle increases rear slip, rotating the car more.

2. **Counter-Steering:**
   ```
   δsteer = -kp × β - kd × dβ/dt
   ```
   Counter-steer to prevent spin-out.

3. **Weight Balance:**
   Keep weight transfer controlled to maintain tire loads.

### Drift Scoring

Simple drift scoring formula:

```
Score = ∫(β × v × fstyle) dt
```

Where:
- β = drift angle
- v = velocity
- fstyle = style factor (proximity to ideal line, smoothness)

## Vehicle Stability

### Understeer Gradient

```
K = (Wf/Cf) - (Wr/Cr)
```

Where:
- Wf, Wr = front/rear weight distribution
- Cf, Cr = front/rear cornering stiffness

Results:
- K > 0: Understeer (stable, pushy)
- K = 0: Neutral steer
- K < 0: Oversteer (tail-happy, good for drifting)

### Yaw Rate

Natural yaw rate:

```
r = v × tan(δ) / L
```

Where:
- r = yaw rate
- v = velocity
- δ = steering angle
- L = wheelbase

### Stability Control (Disabled for Drifting!)

Real cars have stability control that prevents drifting:

```
if (|β| > βmax || |r - rtarget| > threshold) {
    applyBrakeToIndividualWheels()
    reduceEngineThrottle()
}
```

For our drift game, this is disabled!

## Implementation Details

### Update Loop

1. **Input Processing:**
   - Read throttle, brake, steering, handbrake
   - Apply input smoothing/filtering

2. **Tire Forces:**
   ```cpp
   for each tire:
       calculateSlipAngle()
       calculateSlipRatio()
       calculateLoad()
       Fx = calculateLongitudinalForce()
       Fy = calculateLateralForce()
       applyForceToChassis()
   ```

3. **Integration:**
   - Update chassis using rigid body dynamics
   - Update wheel rotations

4. **Constraints:**
   - Keep vehicle on ground
   - Limit maximum velocities

### Tuning Parameters

For realistic drifting:

```cpp
// Tire parameters
staticFriction = 1.2    // Good grip when not sliding
kineticFriction = 0.9   // Maintains drift when sliding
peakSlipAngle = 8°      // Optimal grip angle
slideSlipAngle = 15°    // Transition to full slide

// Vehicle parameters
mass = 1200 kg          // Typical sports car
weightDistribution = 52/48  // Slight front bias
wheelbase = 2.5 m       // Affects rotation speed
trackWidth = 1.5 m      // Affects stability

// Drivetrain
maxTorque = 350 Nm      // Enough power to break traction
driveType = RWD         // Rear wheel drive for drifting
```

### Drift Detection

```cpp
bool isDrifting = (
    driftAngle > 10° &&     // Significant slip angle
    velocity > 5 m/s &&     // Moving fast enough
    rearSlipAngle > 5°     // Rear tires sliding
)
```

## Common Issues and Solutions

1. **Car Won't Drift:**
   - Increase engine torque
   - Reduce rear tire friction
   - Ensure RWD configuration

2. **Instant Spin-Out:**
   - Increase rotational damping
   - Reduce friction drop-off rate
   - Implement progressive steering

3. **Unrealistic Physics:**
   - Check weight transfer calculations
   - Verify slip angle calculations
   - Ensure proper coordinate transformations

4. **Jittery Behavior:**
   - Increase physics timestep frequency
   - Add input smoothing
   - Check for sign errors in forces

This vehicle model provides realistic drifting physics while remaining computationally efficient for real-time simulation!
