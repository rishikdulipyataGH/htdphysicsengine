# Complete Physics Engine Mathematics and Theory Reference

## 1. Vector Mathematics

### 1.1 Basic Vector Operations

**Vector Addition and Subtraction:**
```
a + b = (ax + bx, ay + by, az + bz)
a - b = (ax - bx, ay - by, az - bz)
```

**Scalar Multiplication:**
```
ka = (kax, kay, kaz)
```

**Vector Magnitude (Length):**
```
|v| = √(vx² + vy² + vz²)
```

**Squared Magnitude (Optimization):**
```
|v|² = vx² + vy² + vz²
```
Used to avoid expensive square root operations when comparing distances.

**Unit Vector (Normalization):**
```
v̂ = v/|v| = (vx/|v|, vy/|v|, vz/|v|)
```
Properties: |v̂| = 1

**Zero Vector:**
```
0 = (0, 0, 0)
```

### 1.2 Dot Product (Scalar Product)

**Algebraic Definition:**
```
a · b = axbx + ayby + azbz
```

**Geometric Definition:**
```
a · b = |a||b|cos(θ)
```
Where θ is the angle between vectors.

**Properties:**
- Commutative: a · b = b · a
- Distributive: a · (b + c) = a · b + a · c
- Scalar multiplication: (ka) · b = k(a · b)

**Physical Interpretations:**
- Work done by force: W = F · d
- Projection of a onto b: projₑa = (a · b̂)b̂
- Component of a along b: compₑa = a · b̂

**Special Cases:**
- Parallel vectors: a · b = |a||b| (cos 0° = 1)
- Perpendicular vectors: a · b = 0 (cos 90° = 0)
- Opposite vectors: a · b = -|a||b| (cos 180° = -1)

### 1.3 Cross Product (Vector Product)

**Algebraic Definition:**
```
a × b = (aybz - azby, azbx - axbz, axby - aybx)
```

**Determinant Form:**
```
       | i   j   k  |
a × b = | ax  ay  az |
       | bx  by  bz |
```

**Geometric Definition:**
```
a × b = |a||b|sin(θ)n̂
```
Where n̂ is unit vector perpendicular to both a and b (right-hand rule).

**Magnitude:**
```
|a × b| = |a||b|sin(θ)
```
Represents area of parallelogram formed by a and b.

**Properties:**
- Anti-commutative: a × b = -(b × a)
- Distributive: a × (b + c) = a × b + a × c
- Not associative: (a × b) × c ≠ a × (b × c)
- Scalar multiplication: (ka) × b = k(a × b)

**Triple Product Identities:**
```
a · (b × c) = b · (c × a) = c · (a × b)  (Scalar triple product)
a × (b × c) = b(a · c) - c(a · b)        (Vector triple product - BAC-CAB rule)
```

**Physical Applications:**
- Torque: τ = r × F
- Angular momentum: L = r × p
- Magnetic force: F = q(v × B)

### 1.4 Vector Projection and Reflection

**Projection of a onto b:**
```
projₑa = ((a · b)/|b|²)b = (a · b̂)b̂
```

**Component (scalar projection):**
```
compₑa = a · b̂ = |a|cos(θ)
```

**Rejection (perpendicular component):**
```
rejₑa = a - projₑa
```

**Reflection across normal n:**
```
r = v - 2(v · n̂)n̂
```

### 1.5 Distance Formulas

**Point to Point:**
```
d = |p₂ - p₁| = √((x₂-x₁)² + (y₂-y₁)² + (z₂-z₁)²)
```

**Point to Line:**
```
d = ||(p - a) × v̂|| = ||(p - a) - ((p - a) · v̂)v̂||
```
Where line passes through point a with direction v̂.

**Point to Plane:**
```
d = |n̂ · (p - p₀)|
```
Where plane has normal n̂ and contains point p₀.

---

## 2. Matrix Mathematics

### 2.1 3x3 Rotation Matrices

**Rotation around X-axis:**
```
     | 1    0       0    |
Rx = | 0  cos(θ) -sin(θ) |
     | 0  sin(θ)  cos(θ) |
```

**Rotation around Y-axis:**
```
     | cos(θ)  0  sin(θ) |
Ry = |   0     1    0    |
     |-sin(θ)  0  cos(θ) |
```

**Rotation around Z-axis:**
```
     | cos(θ) -sin(θ)  0 |
Rz = | sin(θ)  cos(θ)  0 |
     |   0       0     1 |
```

**General Rotation (Rodrigues' Formula):**
For rotation by angle θ around axis k̂:
```
R = I + sin(θ)K + (1 - cos(θ))K²
```
Where K is the skew-symmetric matrix of k̂:
```
     | 0   -kz   ky |
K =  | kz   0   -kx |
     |-ky   kx   0  |
```

**Properties of Rotation Matrices:**
- Orthogonal: R^T R = I
- Determinant: det(R) = 1
- Inverse: R⁻¹ = R^T
- Preserves length: |Rv| = |v|
- Preserves angles between vectors

### 2.2 Matrix-Vector Operations

**Linear Transformation:**
```
v' = Mv
```

**Change of Basis:**
```
v_world = R * v_local + translation
```

**Inverse Transformation:**
```
v_local = R^T * (v_world - translation)
```

---

## 3. Quaternion Mathematics

### 3.1 Quaternion Fundamentals

**Definition:**
```
q = w + xi + yj + zk
q = (w, v) = (w, x, y, z)
```
Where i² = j² = k² = ijk = -1

**Quaternion Multiplication Rules:**
```
i² = j² = k² = -1
ij = k, jk = i, ki = j
ji = -k, kj = -i, ik = -j
```

**Unit Quaternion for Rotation:**
```
q = cos(θ/2) + sin(θ/2)(nxi + nyj + nzk)
q = cos(θ/2) + sin(θ/2)n̂
```
Where θ is rotation angle and n̂ is rotation axis.

**Magnitude:**
```
|q| = √(w² + x² + y² + z²)
```

**Conjugate:**
```
q* = w - xi - yj - zk = (w, -v)
```

**Inverse:**
```
q⁻¹ = q*/|q|²
```
For unit quaternions: q⁻¹ = q*

### 3.2 Quaternion Operations

**Addition:**
```
q₁ + q₂ = (w₁ + w₂, x₁ + x₂, y₁ + y₂, z₁ + z₂)
```

**Multiplication (Hamilton Product):**
```
q₁q₂ = (w₁w₂ - x₁x₂ - y₁y₂ - z₁z₂,
        w₁x₂ + x₁w₂ + y₁z₂ - z₁y₂,
        w₁y₂ - x₁z₂ + y₁w₂ + z₁x₂,
        w₁z₂ + x₁y₂ - y₁x₂ + z₁w₂)
```

**Compact Form:**
```
q₁q₂ = (w₁w₂ - v₁·v₂, w₁v₂ + w₂v₁ + v₁×v₂)
```

**Dot Product:**
```
q₁·q₂ = w₁w₂ + x₁x₂ + y₁y₂ + z₁z₂
```

### 3.3 Vector Rotation Using Quaternions

**Full Formula:**
```
v' = qvq⁻¹ = qvq*
```
Where v is treated as pure quaternion (0, v).

**Expanded Form (Rodrigues' Rotation):**
```
v' = v + 2w(q × v) + 2(q × (q × v))
```
Where q = (w, q) with q being the vector part.

**Optimized Form:**
```
t = 2(q × v)
v' = v + wt + q × t
```

### 3.4 Quaternion Conversions

**From Axis-Angle:**
```
q = cos(θ/2) + sin(θ/2)n̂
w = cos(θ/2)
x = nx·sin(θ/2)
y = ny·sin(θ/2)
z = nz·sin(θ/2)
```

**To Axis-Angle:**
```
θ = 2·acos(w)
n̂ = (x, y, z)/sin(θ/2)
```

**From Euler Angles (ZYX convention):**
```
q = qz·qy·qx
```
Where:
```
qx = cos(φ/2) + sin(φ/2)i  (roll)
qy = cos(θ/2) + sin(θ/2)j  (pitch)
qz = cos(ψ/2) + sin(ψ/2)k  (yaw)
```

**Expanded:**
```
w = cos(φ/2)cos(θ/2)cos(ψ/2) + sin(φ/2)sin(θ/2)sin(ψ/2)
x = sin(φ/2)cos(θ/2)cos(ψ/2) - cos(φ/2)sin(θ/2)sin(ψ/2)
y = cos(φ/2)sin(θ/2)cos(ψ/2) + sin(φ/2)cos(θ/2)sin(ψ/2)
z = cos(φ/2)cos(θ/2)sin(ψ/2) - sin(φ/2)sin(θ/2)cos(ψ/2)
```

**To Rotation Matrix:**
```
     | 1-2(y²+z²)   2(xy-wz)    2(xz+wy)  |
R =  | 2(xy+wz)   1-2(x²+z²)   2(yz-wx)  |
     | 2(xz-wy)     2(yz+wx)  1-2(x²+y²) |
```

### 3.5 Quaternion Interpolation

**Linear Interpolation (LERP):**
```
q(t) = (1-t)q₀ + tq₁
q(t) = q(t)/|q(t)|  (renormalize)
```

**Spherical Linear Interpolation (SLERP):**
```
q(t) = (sin((1-t)Ω)/sin(Ω))q₀ + (sin(tΩ)/sin(Ω))q₁
```
Where Ω = acos(q₀·q₁)

**SLERP Alternative (for small angles):**
When q₀·q₁ ≈ 1:
```
q(t) = q₀ + t(q₁ - q₀)
```

### 3.6 Quaternion Derivatives

**Time Derivative:**
```
dq/dt = (1/2)ωq
```
Where ω is angular velocity as pure quaternion (0, ωx, ωy, ωz).

**Discrete Integration:**
```
q(t+Δt) = q(t) + (Δt/2)ω(t)q(t)
```

**Exponential Map:**
```
q = exp(θn̂/2) = cos(θ/2) + sin(θ/2)n̂
```

---

## 4. Classical Mechanics

### 4.1 Newton's Laws of Motion

**First Law (Inertia):**
```
ΣF = 0 ⟹ v = constant
```
An object at rest stays at rest, an object in motion stays in motion unless acted upon by a force.

**Second Law (F = ma):**
```
F = ma = m(dv/dt) = dp/dt
```
Where p = mv is momentum.

**Third Law (Action-Reaction):**
```
F₁₂ = -F₂₁
```
Every action has an equal and opposite reaction.

### 4.2 Linear Motion

**Position, Velocity, Acceleration:**
```
v = dx/dt
a = dv/dt = d²x/dt²
```

**Kinematic Equations (constant acceleration):**
```
v = v₀ + at
x = x₀ + v₀t + (1/2)at²
v² = v₀² + 2a(x - x₀)
x = x₀ + (1/2)(v₀ + v)t
```

**Force and Impulse:**
```
F = dp/dt
J = ∫F dt = Δp = m(v₂ - v₁)
```

**Work and Energy:**
```
W = ∫F·dx = F·d (constant force)
KE = (1/2)mv²
W = ΔKE
```

**Power:**
```
P = dW/dt = F·v
```

### 4.3 Angular Motion

**Angular Displacement, Velocity, Acceleration:**
```
ω = dθ/dt
α = dω/dt = d²θ/dt²
```

**Relationship to Linear Motion:**
```
v = ω × r
a_tangential = α × r
a_centripetal = ω × (ω × r) = -ω²r
```

**Torque:**
```
τ = r × F
τ = Iα
```

**Angular Momentum:**
```
L = r × p = r × mv
L = Iω (for rigid body)
τ = dL/dt
```

**Rotational Kinetic Energy:**
```
KE_rot = (1/2)Iω²
```

### 4.4 Moment of Inertia

**Point Mass:**
```
I = mr²
```

**Discrete System:**
```
I = Σmᵢrᵢ²
```

**Continuous Body:**
```
I = ∫r²dm
```

**Common Shapes (about center of mass):**

**Sphere (solid):**
```
I = (2/5)MR²
```

**Sphere (hollow):**
```
I = (2/3)MR²
```

**Cylinder (solid, axis):**
```
I = (1/2)MR²
```

**Cylinder (solid, perpendicular):**
```
I = (1/12)M(3R² + L²)
```

**Box (about center):**
```
Ix = (1/12)M(b² + c²)
Iy = (1/12)M(a² + c²)
Iz = (1/12)M(a² + b²)
```

**Parallel Axis Theorem:**
```
I = I_cm + Md²
```
Where d is distance from center of mass to new axis.

**Perpendicular Axis Theorem (2D):**
```
Iz = Ix + Iy
```

### 4.5 Inertia Tensor

**3x3 Matrix Form:**
```
     | Ixx  -Ixy  -Ixz |
I =  |-Iyx   Iyy  -Iyz |
     |-Izx  -Izy   Izz |
```

**Components:**
```
Ixx = ∫(y² + z²)dm
Iyy = ∫(x² + z²)dm
Izz = ∫(x² + y²)dm
Ixy = Iyx = ∫xy dm
Ixz = Izx = ∫xz dm
Iyz = Izy = ∫yz dm
```

**Angular Momentum with Tensor:**
```
L = Iω
```

**Torque with Tensor:**
```
τ = Iα + ω × (Iω)
```

---

## 5. Rigid Body Dynamics

### 5.1 Newton-Euler Equations

**Linear Motion:**
```
F = ma
dp/dt = F
v = dx/dt
```

**Angular Motion:**
```
τ = Iα (simplified)
dL/dt = τ
ω = dθ/dt
```

**Complete Equations of Motion:**
```
m(dv/dt) = ΣF
I(dω/dt) + ω × (Iω) = Στ
```

### 5.2 Combined Linear and Angular Motion

**Velocity of Point on Rigid Body:**
```
v_point = v_cm + ω × r
```
Where r is position relative to center of mass.

**Acceleration of Point:**
```
a_point = a_cm + α × r + ω × (ω × r)
```

**Force at Point Creates Torque:**
```
τ = r × F
```
Where r is from center of mass to force application point.

### 5.3 Energy

**Total Kinetic Energy:**
```
KE = KE_linear + KE_rotational
KE = (1/2)mv² + (1/2)Iω²
KE = (1/2)mv² + (1/2)ω^T I ω
```

**Potential Energy:**
```
PE = mgh (gravitational)
PE = (1/2)kx² (spring)
```

**Conservation of Energy:**
```
E_total = KE + PE = constant (no dissipation)
```

### 5.4 Momentum

**Linear Momentum:**
```
p = mv
```

**Angular Momentum:**
```
L = Iω = r × p
```

**Conservation Laws:**
```
Σp_initial = Σp_final (no external forces)
ΣL_initial = ΣL_final (no external torques)
```

---

## 6. Collision Physics

### 6.1 Collision Detection

**Sphere-Sphere Intersection:**
```
|c₂ - c₁| ≤ r₁ + r₂
```
Or squared to avoid sqrt:
```
|c₂ - c₁|² ≤ (r₁ + r₂)²
```

**Penetration Depth:**
```
d = (r₁ + r₂) - |c₂ - c₁|
```

**Contact Normal:**
```
n̂ = (c₂ - c₁)/|c₂ - c₁|
```

**Contact Point:**
```
p = c₁ + n̂(r₁ - d/2)
```

### 6.2 Collision Response

**Relative Velocity:**
```
v_rel = v₂ - v₁
v_rel = (v₂ + ω₂ × r₂) - (v₁ + ω₁ × r₁)  (with rotation)
```

**Separating Velocity:**
```
v_sep = v_rel · n̂
```

**Coefficient of Restitution:**
```
e = -v_sep_after/v_sep_before
e = (v₂' - v₁')·n̂ / (v₁ - v₂)·n̂
```
- e = 0: perfectly inelastic (maximum energy loss)
- e = 1: perfectly elastic (no energy loss)
- 0 < e < 1: realistic collision

### 6.3 Impulse-Based Resolution

**Linear Impulse Magnitude:**
```
j = -(1 + e)v_rel·n̂ / (1/m₁ + 1/m₂)
```

**With Rotation:**
```
j = -(1 + e)v_rel·n̂ / (1/m₁ + 1/m₂ + n̂·((I₁⁻¹(r₁×n̂))×r₁) + n̂·((I₂⁻¹(r₂×n̂))×r₂))
```

**Applied Impulses:**
```
J₁ = -jn̂
J₂ = +jn̂
```

**Velocity Changes:**
```
Δv₁ = -jn̂/m₁
Δv₂ = +jn̂/m₂
Δω₁ = I₁⁻¹(r₁ × (-jn̂))
Δω₂ = I₂⁻¹(r₂ × (+jn̂))
```

### 6.4 Friction

**Coulomb Friction Model:**
```
|F_friction| ≤ μ|F_normal|
```
- Static friction: F_s ≤ μ_s·N
- Kinetic friction: F_k = μ_k·N

**Friction Impulse:**
```
j_t = -v_rel_tangent / (1/m₁ + 1/m₂)
```
Clamped to: |j_t| ≤ μ|j_n|

**Tangent Vector:**
```
t̂ = (v_rel - (v_rel·n̂)n̂) / |v_rel - (v_rel·n̂)n̂|
```

### 6.5 Position Correction

**Baumgarte Stabilization:**
```
correction = β(penetration - slop) / (1/m₁ + 1/m₂)
```
Where:
- β ≈ 0.2 (correction factor)
- slop ≈ 0.01m (allowed penetration)

**Applied Corrections:**
```
Δx₁ = -correction·n̂·(1/m₁)/(1/m₁ + 1/m₂)
Δx₂ = +correction·n̂·(1/m₂)/(1/m₁ + 1/m₂)
```

---

## 7. Numerical Integration

### 7.1 Integration Methods

**Explicit Euler (Forward Euler):**
```
x(t+Δt) = x(t) + v(t)Δt
v(t+Δt) = v(t) + a(t)Δt
```
- First-order accurate: O(Δt²) error
- Energy tends to increase
- Can be unstable

**Implicit Euler (Backward Euler):**
```
x(t+Δt) = x(t) + v(t+Δt)Δt
v(t+Δt) = v(t) + a(t+Δt)Δt
```
- First-order accurate
- Energy tends to decrease
- Unconditionally stable
- Requires solving system of equations

**Semi-Implicit Euler (Symplectic Euler):**
```
v(t+Δt) = v(t) + a(t)Δt
x(t+Δt) = x(t) + v(t+Δt)Δt
```
- First-order accurate
- Symplectic (preserves phase space)
- Better energy conservation
- Simple and stable

**Verlet Integration:**
```
x(t+Δt) = 2x(t) - x(t-Δt) + a(t)Δt²
v(t) = (x(t+Δt) - x(t-Δt))/(2Δt)
```
- Second-order accurate: O(Δt³) error
- Time-reversible
- Good energy conservation
- No velocity storage needed

**Velocity Verlet:**
```
x(t+Δt) = x(t) + v(t)Δt + (1/2)a(t)Δt²
v(t+Δt) = v(t) + (1/2)(a(t) + a(t+Δt))Δt
```
- Second-order accurate
- Includes velocity explicitly
- Time-reversible

**Runge-Kutta 4 (RK4):**
```
k₁ = f(t, y)
k₂ = f(t + Δt/2, y + k₁Δt/2)
k₃ = f(t + Δt/2, y + k₂Δt/2)
k₄ = f(t + Δt, y + k₃Δt)
y(t+Δt) = y(t) + (Δt/6)(k₁ + 2k₂ + 2k₃ + k₄)
```
- Fourth-order accurate: O(Δt⁵) error
- Very accurate but expensive

### 7.2 Stability Analysis

**Stability Criterion (CFL Condition):**
```
Δt < 2/ω_max
```
Where ω_max is maximum frequency in system.

**Spring-Mass System:**
```
Δt < 2√(m/k)
```

**Wave Equation:**
```
Δt < Δx/c
```
Where c is wave speed.

### 7.3 Error Types

**Truncation Error:**
- Euler: O(Δt²) per step, O(Δt) global
- Verlet: O(Δt⁴) per step, O(Δt²) global
- RK4: O(Δt⁵) per step, O(Δt⁴) global

**Round-off Error:**
- Accumulates with number of steps
- Worse with smaller Δt

**Total Error:**
```
E_total = E_truncation + E_roundoff
```

---

## 8. Constraints and Joints

### 8.1 Constraint Types

**Position Constraint:**
```
C(x) = 0
```

**Velocity Constraint:**
```
dC/dt = J·v = 0
```
Where J is Jacobian matrix.

**Acceleration Constraint:**
```
d²C/dt² = J·a + (dJ/dt)·v = 0
```

### 8.2 Common Constraints

**Distance Constraint:**
```
C = |x₂ - x₁| - L = 0
```
Maintains fixed distance L between points.

**Point-to-Point (Ball Joint):**
```
C = x₂ - x₁ = 0
```

**Hinge Joint:**
```
C₁ = x₂ - x₁ = 0 (position)
C₂ = a₁ · a₂ - 1 = 0 (axis alignment)
```

**Slider (Prismatic) Joint:**
```
C = (x₂ - x₁) × n̂ = 0
```
Movement only along axis n̂.

### 8.3 Constraint Forces

**Lagrange Multiplier Method:**
```
F_constraint = J^T λ
```
Where λ is Lagrange multiplier.

**Constraint Impulse:**
```
J_constraint = J^T λ_impulse
```

**Baumgarte Stabilization:**
```
J·a = -β₁C - β₂(dC/dt)
```
Where β₁, β₂ are stabilization parameters.

---

## 9. Damping and Dissipation

### 9.1 Linear Damping

**Viscous Damping Force:**
```
F_damping = -cv
```
Where c is damping coefficient.

**Exponential Decay:**
```
v(t) = v₀e^(-λt)
```
Where λ = c/m is decay rate.

**Discrete Damping:**
```
v(t+Δt) = v(t) × d^Δt
```
Where d is damping factor (0 to 1).

### 9.2 Angular Damping

**Angular Damping Torque:**
```
τ_damping = -c_angular·ω
```

**Discrete Angular Damping:**
```
ω(t+Δt) = ω(t) × d_angular^Δt
```

### 9.3 Critical Damping

**Damping Ratio:**
```
ζ = c/(2√(mk))
```
- ζ < 1: Underdamped (oscillates)
- ζ = 1: Critically damped (fastest return)
- ζ > 1: Overdamped (slow return)

**Critical Damping Coefficient:**
```
c_critical = 2√(mk)
```

---

## 10. Forces and Torques

### 10.1 Common Forces

**Gravity:**
```
F_gravity = mg
F_gravity = -GMm/r² r̂ (Newton's law)
```

**Spring (Hooke's Law):**
```
F_spring = -k(x - x₀)
F_spring = -k(|x| - L₀)x̂ (3D spring)
```

**Drag:**
```
F_drag = -(1/2)ρC_dAv²v̂
F_drag = -bv (linear drag)
```

**Buoyancy:**
```
F_buoyancy = ρ_fluid·V_displaced·g
```

**Centripetal:**
```
F_centripetal = mv²/r = mω²r
```

**Normal Force:**
```
F_normal = -N·n̂
```
Where N is magnitude perpendicular to surface.

### 10.2 Torque Generation

**From Force:**
```
τ = r × F
```

**From Angular Impulse:**
```
ΔL = τΔt = J_angular
```

**Motor Torque:**
```
τ_motor = k_motor·(θ_desired - θ_current) - c_motor·ω
```

---

## 11. Coordinate Systems and Transformations

### 11.1 Coordinate Frame Conversion

**World to Local:**
```
v_local = R^T(v_world - origin)
```

**Local to World:**
```
v_world = R·v_local + origin
```

**With Quaternion:**
```
v_local = q*·(v_world - origin)·q
v_world = q·v_local·q* + origin
```

### 11.2 Basis Vectors

**Orthonormal Basis:**
```
e₁ · e₂ = 0
e₂ · e₃ = 0
e₃ · e₁ = 0
|e₁| = |e₂| = |e₃| = 1
```

**Gram-Schmidt Orthogonalization:**
```
u₁ = v₁
u₂ = v₂ - proj_{u₁}v₂
u₃ = v₃ - proj_{u₁}v₃ - proj_{u₂}v₃
e_i = u_i/|u_i|
```

### 11.3 Moving Reference Frames

**Velocity in Rotating Frame:**
```
v_inertial = v_rotating + ω × r
```

**Acceleration in Rotating Frame:**
```
a_inertial = a_rotating + 2ω × v_rotating + ω × (ω × r) + α × r
```
- a_rotating: acceleration in rotating frame
- 2ω × v: Coriolis acceleration
- ω × (ω × r): Centrifugal acceleration
- α × r: Euler acceleration

---

## 12. Optimization Techniques

### 12.1 Computational Optimizations

**Squared Distances (avoid sqrt):**
```
d² < r² instead of d < r
```

**Inverse Mass Caching:**
```
Store 1/m instead of m
a = F × (1/m) instead of a = F/m
```

**Precomputed Constants:**
```
Store 2/5 for sphere inertia
Store 1/12 for box inertia
```

### 12.2 Spatial Partitioning

**Uniform Grid:**
```
cell_x = floor(x / cell_size)
cell_y = floor(y / cell_size)
cell_z = floor(z / cell_size)
hash = cell_x + cell_y × width + cell_z × width × height
```

**Octree Subdivision:**
```
if (num_objects > threshold && depth < max_depth)
    subdivide into 8 children
```

**AABB (Axis-Aligned Bounding Box):**
```
min = (min_x, min_y, min_z)
max = (max_x, max_y, max_z)
overlap = (max₁ ≥ min₂) && (min₁ ≤ max₂) for all axes
```

### 12.3 Broad Phase Algorithms

**Sweep and Prune:**
```
Sort by x: O(n log n) first time, O(n) incremental
Check overlaps only for swapped pairs
```

**Bounding Volume Hierarchy:**
```
Build tree: O(n log n)
Query: O(log n) average
```

---

## 13. Sleep and Activity Management

### 13.1 Sleep Criteria

**Motion Metric:**
```
motion = v·v + ω·ω
```

**Biased Average:**
```
motion_new = bias × motion_old + (1 - bias) × motion_current
bias = (1/2)^Δt
```

**Sleep Threshold:**
```
if (motion < ε_sleep) then sleep
if (motion > ε_wake) then wake
```

### 13.2 Island Detection

**Connected Components:**
```
Bodies in contact form islands
Islands sleep/wake together
```

**Island Update:**
```
if any body in island is awake:
    wake entire island
```

---

## 14. Fixed Timestep Architecture

### 14.1 Accumulator Pattern

**Frame-Rate Independent Physics:**
```
accumulator += frame_time
while (accumulator ≥ fixed_timestep) {
    integrate(fixed_timestep)
    accumulator -= fixed_timestep
}
interpolation_alpha = accumulator / fixed_timestep
```

### 14.2 Interpolation for Rendering

**Linear Interpolation:**
```
render_position = position + velocity × interpolation_alpha
```

**Quaternion Interpolation:**
```
render_orientation = SLERP(orientation_prev, orientation_current, alpha)
```

### 14.3 Spiral of Death Prevention

**Maximum Accumulation:**
```
max_steps = 5
if (accumulator > fixed_timestep × max_steps) {
    accumulator = fixed_timestep × max_steps
}
```

---

## 15. Advanced Topics

### 15.1 Continuous Collision Detection

**Time of Impact:**
```
Find t ∈ [0, Δt] where objects first touch
```

**Conservative Advancement:**
```
Advance by safe time step
Check collision
Repeat until Δt consumed
```

**Swept Volumes:**
```
Test intersection of motion paths
```

### 15.2 Soft Body Physics

**Mass-Spring Model:**
```
F_spring = -k(|x_i - x_j| - L₀)
F_damper = -c(v_i - v_j)
```

**Finite Element Method:**
```
Discretize continuum equations
Solve system of equations
```

### 15.3 Fluid Dynamics

**Navier-Stokes Equations:**
```
∂v/∂t + (v·∇)v = -∇p/ρ + ν∇²v + f
∇·v = 0 (incompressibility)
```

**SPH (Smoothed Particle Hydrodynamics):**
```
A(r) = Σ_j m_j (A_j/ρ_j) W(r - r_j, h)
```
Where W is smoothing kernel.

---

## Constants and Typical Values

**Physical Constants:**
```
g = 9.81 m/s² (Earth surface gravity)
G = 6.674×10⁻¹¹ N(m/kg)² (gravitational constant)
ρ_air = 1.225 kg/m³ (sea level, 15°C)
ρ_water = 1000 kg/m³
```

**Typical Simulation Parameters:**
```
fixed_timestep = 1/60 s (60 Hz)
position_correction = 0.2 (20% Baumgarte)
penetration_slop = 0.01 m
linear_damping = 0.99
angular_damping = 0.99
sleep_threshold = 0.01 m²/s²
restitution_default = 0.5
friction_default = 0.3
```

**Numerical Tolerances:**
```
epsilon_float = 1e-6
epsilon_normalization = 1e-4
epsilon_zero_vector = 1e-10
```
