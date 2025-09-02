# Physics Engine Core

A lightweight, header-only physics engine built from scratch in C++.

## Features

- **Rigid Body Dynamics** - Forces, torques, and angular momentum
- **Collision Detection** - Efficient collision detection and response
- **Vehicle Physics** - Suspension, tire friction, and drift mechanics
- **Quaternion Mathematics** - Stable rotation without gimbal lock
- **Constraint System** - Physics constraints for joints
- **Optimized Math** - Custom Vector3D and Quaternion implementations

## Structure

```
physicsengine/
├── include/physics/    # Header files (engine core)
│   ├── collision/      
│   ├── constraints/    
│   ├── dynamics/       
│   ├── math/          
│   └── vehicle/       
├── src/               # Implementation files
│   └── math/          
└── docs/              # Documentation
    ├── physicsmathnotes.md
    └── vehicledynamicsnotes.md
```

## Quick Start

```cpp
#include <physics/dynamics/PhysicsWorld.h>
#include <physics/dynamics/RigidBody.h>
#include <physics/math/Vector3D.h>

using namespace physics;

int main() {
    PhysicsWorld world;
    world.setGravity(Vector3D(0, -9.81f, 0));
    
    RigidBody* body = world.addRigidBody(1.0f);
    body->setPosition(Vector3D(0, 10, 0));
    
    float dt = 1.0f / 60.0f;
    world.step(dt);
    
    return 0;
}
```

## Documentation

- [Complete Physics Mathematics Reference](docs/physicsmathnotes.md)
- [Vehicle Dynamics Reference](docs/vehicledynamicsnotes.md)

## License

MIT License - see [LICENSE](LICENSE) for details.
