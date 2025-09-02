#ifndef PHYSICS_DYNAMICS_PHYSICSWORLD_H
#define PHYSICS_DYNAMICS_PHYSICSWORLD_H

#include "RigidBody.h"
#include "../math/Vector3D.h"
#include <vector>
#include <memory>
#include <algorithm>

namespace physics {

/**
 * The main physics world that contains and simulates all bodies.
 * Handles integration, collision detection, and constraint solving.
 */
class PhysicsWorld {
private:
    // All bodies in the world
    std::vector<std::unique_ptr<RigidBody>> bodies;
    
    // Global forces
    Vector3D gravity;
    
    // Simulation parameters
    float fixedTimeStep;
    float timeAccumulator;
    int maxSubSteps;
    
    // Performance stats
    int activeBodyCount;
    float lastStepTime;
    
public:
    // Constructor
    PhysicsWorld() 
        : gravity(0, -9.81f, 0),  // Earth gravity
          fixedTimeStep(1.0f / 60.0f),  // 60 Hz physics
          timeAccumulator(0.0f),
          maxSubSteps(5),
          activeBodyCount(0),
          lastStepTime(0.0f) {}
    
    // Add a body to the world
    RigidBody* addRigidBody(float mass = 1.0f) {
        bodies.push_back(std::make_unique<RigidBody>(mass));
        return bodies.back().get();
    }
    
    // Remove a body from the world
    void removeRigidBody(RigidBody* body) {
        bodies.erase(
            std::remove_if(bodies.begin(), bodies.end(),
                [body](const std::unique_ptr<RigidBody>& b) {
                    return b.get() == body;
                }),
            bodies.end()
        );
    }
    
    // Main simulation step (with fixed timestep and interpolation)
    void step(float deltaTime) {
        // Accumulate time
        timeAccumulator += deltaTime;
        
        // Limit accumulation to prevent spiral of death
        if (timeAccumulator > fixedTimeStep * maxSubSteps) {
            timeAccumulator = fixedTimeStep * maxSubSteps;
        }
        
        // Fixed timestep integration
        while (timeAccumulator >= fixedTimeStep) {
            integrateStep(fixedTimeStep);
            timeAccumulator -= fixedTimeStep;
        }
        
        // Store remaining time for interpolation
        // (useful for rendering smooth motion)
        lastStepTime = timeAccumulator / fixedTimeStep;
    }
    
    // Single integration step
    void integrateStep(float deltaTime) {
        // Apply global forces
        applyGlobalForces();
        
        // Integrate all bodies
        activeBodyCount = 0;
        for (auto& body : bodies) {
            body->integrate(deltaTime);
            if (body->getIsAwake()) {
                activeBodyCount++;
            }
        }
        
        // TODO: Collision detection would go here
        // detectCollisions();
        // resolveCollisions();
        
        // TODO: Constraint solving would go here
        // solveConstraints();
    }
    
    // Apply gravity and other global forces
    void applyGlobalForces() {
        for (auto& body : bodies) {
            if (!body->getIsStatic() && body->getIsAwake()) {
                // Apply gravity: F = mg
                Vector3D gravityForce = gravity * body->getMass();
                body->applyForce(gravityForce);
            }
        }
    }
    
    // Getters and setters
    void setGravity(const Vector3D& g) { gravity = g; }
    const Vector3D& getGravity() const { return gravity; }
    
    void setFixedTimeStep(float timeStep) { 
        fixedTimeStep = timeStep; 
    }
    
    float getFixedTimeStep() const { return fixedTimeStep; }
    
    int getBodyCount() const { return static_cast<int>(bodies.size()); }
    int getActiveBodyCount() const { return activeBodyCount; }
    
    // Get interpolation factor for smooth rendering
    float getInterpolationFactor() const { return lastStepTime; }
    
    // Access to bodies for rendering/debugging
    const std::vector<std::unique_ptr<RigidBody>>& getBodies() const {
        return bodies;
    }
};

} // namespace physics

#endif // PHYSICS_DYNAMICS_PHYSICSWORLD_H
