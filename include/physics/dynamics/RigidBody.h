#ifndef PHYSICS_DYNAMICS_RIGIDBODY_H
#define PHYSICS_DYNAMICS_RIGIDBODY_H

#include "../math/Vector3D.h"
#include "../math/Quaternion.h"

namespace physics {

/**
 * Represents a rigid body in the physics simulation.
 * Based on Newton-Euler equations of motion.
 * Following "Game Physics Engine Development" by Ian Millington
 */
class RigidBody {
private:
    // Linear motion properties
    Vector3D position;           // Center of mass position in world space
    Vector3D velocity;           // Linear velocity
    Vector3D acceleration;       // Linear acceleration
    Vector3D forceAccumulator;  // Sum of all forces acting on the body
    
    // Angular motion properties  
    Quaternion orientation;      // Orientation in world space
    Vector3D angularVelocity;    // Angular velocity (rad/s)
    Vector3D torqueAccumulator;  // Sum of all torques
    
    // Physical properties
    float mass;                  // Mass in kg
    float inverseMass;           // 1/mass (cached for performance)
    float linearDamping;         // Velocity damping (0 = no damping, 1 = full damping)
    float angularDamping;        // Angular velocity damping
    
    // Inertia tensor (resistance to rotation)
    // For simplicity, we'll start with a scalar moment of inertia
    float momentOfInertia;
    float inverseMomentOfInertia;
    
    // State flags
    bool isAwake;                // Is the body active in simulation?
    bool isStatic;               // Static bodies don't move
    
    // Sleep detection (optimization for resting bodies)
    float motion;                // Recent motion amount
    static constexpr float SLEEP_EPSILON = 0.01f;
    
public:
    // Constructor
    RigidBody(float mass = 1.0f) 
        : position(0, 0, 0),
          velocity(0, 0, 0),
          acceleration(0, 0, 0),
          forceAccumulator(0, 0, 0),
          orientation(Quaternion::identity()),
          angularVelocity(0, 0, 0),
          torqueAccumulator(0, 0, 0),
          mass(mass),
          inverseMass(mass > 0 ? 1.0f / mass : 0.0f),
          linearDamping(0.99f),
          angularDamping(0.99f),
          momentOfInertia(mass * 0.4f),  // Sphere approximation
          inverseMomentOfInertia(mass > 0 ? 1.0f / (mass * 0.4f) : 0.0f),
          isAwake(true),
          isStatic(mass <= 0),
          motion(0.0f) {}
    
    // Apply a force at the center of mass
    void applyForce(const Vector3D& force) {
        if (!isStatic) {
            forceAccumulator += force;
            setAwake(true);
        }
    }
    
    // Apply a force at a specific point (creates torque)
    void applyForceAtPoint(const Vector3D& force, const Vector3D& worldPoint) {
        if (!isStatic) {
            // Force contributes to linear motion
            forceAccumulator += force;
            
            // Calculate torque: r × F
            Vector3D r = worldPoint - position;
            Vector3D torque = r.cross(force);
            torqueAccumulator += torque;
            
            setAwake(true);
        }
    }
    
    // Apply an impulse (instant change in velocity)
    void applyImpulse(const Vector3D& impulse) {
        if (!isStatic) {
            velocity += impulse * inverseMass;
            setAwake(true);
        }
    }
    
    // Apply torque
    void applyTorque(const Vector3D& torque) {
        if (!isStatic) {
            torqueAccumulator += torque;
            setAwake(true);
        }
    }
    
    // Integrate the equations of motion (called each physics step)
    void integrate(float deltaTime) {
        if (!isAwake || isStatic) return;
        
        // Linear motion integration (Newton's second law: F = ma)
        acceleration = forceAccumulator * inverseMass;
        velocity += acceleration * deltaTime;
        velocity *= std::pow(linearDamping, deltaTime);  // Apply damping
        position += velocity * deltaTime;
        
        // Angular motion integration
        Vector3D angularAcceleration = torqueAccumulator * inverseMomentOfInertia;
        angularVelocity += angularAcceleration * deltaTime;
        angularVelocity *= std::pow(angularDamping, deltaTime);
        
        // Update orientation using quaternion integration
        Quaternion spin(0, 
            angularVelocity.x * 0.5f * deltaTime,
            angularVelocity.y * 0.5f * deltaTime,
            angularVelocity.z * 0.5f * deltaTime
        );
        orientation = orientation * spin;
        orientation.normalize();
        
        // Clear force accumulators
        clearAccumulators();
        
        // Update motion for sleep detection
        updateMotion(deltaTime);
    }
    
    // Clear force and torque accumulators
    void clearAccumulators() {
        forceAccumulator.clear();
        torqueAccumulator.clear();
    }
    
    // Sleep management
    void setAwake(bool awake) {
        if (awake) {
            isAwake = true;
            motion = SLEEP_EPSILON * 2.0f;
        } else {
            isAwake = false;
            velocity.clear();
            angularVelocity.clear();
        }
    }
    
    // Update motion value for sleep detection
    void updateMotion(float deltaTime) {
        float currentMotion = velocity.dot(velocity) + angularVelocity.dot(angularVelocity);
        float bias = std::pow(0.5f, deltaTime);
        motion = bias * motion + (1 - bias) * currentMotion;
        
        if (motion < SLEEP_EPSILON) {
            setAwake(false);
        }
    }
    
    // Getters
    const Vector3D& getPosition() const { return position; }
    const Vector3D& getVelocity() const { return velocity; }
    const Quaternion& getOrientation() const { return orientation; }
    const Vector3D& getAngularVelocity() const { return angularVelocity; }
    float getMass() const { return mass; }
    bool getIsAwake() const { return isAwake; }
    bool getIsStatic() const { return isStatic; }
    
    // Setters
    void setPosition(const Vector3D& pos) { 
        position = pos; 
        setAwake(true);
    }
    
    void setVelocity(const Vector3D& vel) { 
        velocity = vel;
        setAwake(true);
    }
    
    void setOrientation(const Quaternion& orient) {
        orientation = orient;
        orientation.normalize();
        setAwake(true);
    }
    
    void setMass(float m) {
        mass = m;
        inverseMass = mass > 0 ? 1.0f / mass : 0.0f;
        isStatic = mass <= 0;
        // Update moment of inertia
        momentOfInertia = mass * 0.4f;
        inverseMomentOfInertia = mass > 0 ? 1.0f / (mass * 0.4f) : 0.0f;
    }
    
    void setDamping(float linear, float angular) {
        linearDamping = linear;
        angularDamping = angular;
    }
};

} // namespace physics

#endif // PHYSICS_DYNAMICS_RIGIDBODY_H
