# Drift Physics Simulation

A complete demonstration of the physics engine featuring a vehicle performing automated drift maneuvers around an obstacle course.

## Features Demonstrated

- **Rigid Body Dynamics**: Full Newton-Euler physics for all objects
- **Advanced Vehicle Physics**: 
  - Pacejka tire model for realistic grip/slip behavior
  - 4-wheel independent suspension
  - Weight transfer simulation
  - RWD drivetrain optimized for drifting
- **Collision System**: Sphere-sphere collisions with proper impulse resolution
- **Drift Mechanics**: 
  - Handbrake-initiated drifts
  - Counter-steering control
  - Dynamic throttle modulation
  - Drift angle calculation and scoring
- **Automated Control**: AI driver performing figure-8 drift patterns

## Building the Simulation

### Windows

#### Option 1: Use the build script
```bash
build_simulation.bat
```

#### Option 2: Manual compilation

With MinGW/g++:
```bash
g++ -std=c++11 -I./include -O2 -o drift_sim.exe drift_simulation.cpp
```

With MSVC:
```bash
cl /std:c++11 /I.\include /O2 /Fe:drift_sim.exe drift_simulation.cpp
```

### Linux/Mac

```bash
g++ -std=c++11 -I./include -O2 -o drift_sim drift_simulation.cpp
# or
clang++ -std=c++11 -I./include -O2 -o drift_sim drift_simulation.cpp
```

## Running the Simulation

```bash
# Windows
drift_sim.exe

# Linux/Mac
./drift_sim
```

## Simulation Parameters

Edit the configuration section in `drift_simulation.cpp` to customize:

```cpp
namespace Config {
    const float SIMULATION_DURATION = 30.0f;    // Total runtime
    const float VEHICLE_MASS = 1200.0f;         // Vehicle weight
    const float MAX_ENGINE_TORQUE = 400.0f;     // Engine power
    const bool VERBOSE_OUTPUT = true;           // Console logging
    const bool CSV_OUTPUT = false;              // Save trajectory data
}
```

## Understanding the Output

### Real-time Console Output
```
[T=  5.00s] Pos( -12.34,    1.00,    8.56) Speed:  22.45 m/s Drift: 25.3° Score:   145.23 Phase: 2
```

- **T**: Simulation time
- **Pos**: Vehicle position (X, Y, Z)
- **Speed**: Current velocity magnitude
- **Drift**: Body slip angle (key drift metric)
- **Score**: Cumulative drift points
- **Phase**: Current control phase (0-4)

### Control Phases

1. **Phase 0**: Initial acceleration
2. **Phase 1**: First drift entry (left turn)
3. **Phase 2**: Transition to right drift
4. **Phase 3**: Return to left drift
5. **Phase 4**: Dynamic drift maintenance

### Final Statistics

The simulation provides comprehensive performance metrics:
- Maximum speed achieved
- Maximum drift angle
- Total drift score
- Performance rating (Excellent/Good/Fair/Needs Practice)

## Obstacle Course Layout

The simulation creates a figure-8 course with:
- **14 cones** arranged in two circles
- **4 gate markers** for drift zones
- All obstacles are dynamic and can be knocked over

## Physics Details

### Vehicle Dynamics
- **Tire Model**: Simplified Pacejka with transition from static to kinetic friction
- **Suspension**: Spring-damper system with 20kN/m stiffness
- **Weight Transfer**: Calculated for both longitudinal and lateral acceleration
- **Aerodynamics**: Drag force and optional downforce

### Collision Response
- **Detection**: Sphere-sphere broad and narrow phase
- **Resolution**: Impulse-based with restitution coefficient
- **Position Correction**: Baumgarte stabilization to prevent penetration
- **Ground Contact**: Special handling for tire-ground interaction

### Integration
- **Method**: Semi-implicit Euler with fixed timestep
- **Frequency**: 60 Hz (16.67ms per step)
- **Damping**: Linear and angular velocity damping for stability

## Customization Guide

### Modify the Course
Edit `createCourseLayout()` to change obstacle positions:
```cpp
obstacles.push_back({
    Vector3D(x, y, z),    // Position
    radius,               // Collision radius
    "ObstacleName"        // Debug name
});
```

### Adjust Vehicle Behavior
Modify tire parameters in `Vehicle.h`:
```cpp
float staticFriction = 1.2f;    // Peak grip
float kineticFriction = 0.9f;   // Sliding friction
```

### Change Control Pattern
Edit `DriftController::update()` to create new driving patterns.

## Troubleshooting

### Vehicle won't drift
- Increase `MAX_ENGINE_TORQUE`
- Reduce rear tire `staticFriction`
- Ensure RWD configuration

### Simulation runs slowly
- Reduce `LOG_FREQUENCY` 
- Disable `VERBOSE_OUTPUT`
- Compile with optimization (`-O2` or `/O2`)

### Vehicle spins out immediately
- Increase `angularDamping` in chassis setup
- Reduce steering sensitivity
- Check weight distribution

## Data Export

Enable CSV output to analyze trajectories:
```cpp
const bool CSV_OUTPUT = true;
```

Output file `drift_trajectory.csv` contains:
- Time, Position (X,Y,Z)
- Velocity components
- Drift angle and score
- Control inputs
- Phase information

## Performance Notes

- Simulation is deterministic (same inputs = same outputs)
- No external dependencies required
- Typical performance: 1000+ fps on modern hardware
- Memory usage: < 10 MB

## Credits

Physics engine based on:
- "Game Physics Engine Development" by Ian Millington
- "Real-Time Collision Detection" by Christer Ericson
- "Vehicle Dynamics and Control" by Rajamani

Tire model inspired by:
- Pacejka's "Magic Formula"
- Racing simulation best practices
