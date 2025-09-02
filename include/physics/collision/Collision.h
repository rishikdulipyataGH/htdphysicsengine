#ifndef PHYSICS_COLLISION_H
#define PHYSICS_COLLISION_H

#include "../math/Vector3D.h"
#include "../dynamics/RigidBody.h"
#include <vector>

namespace physics {

/**
 * Contact information for collision resolution.
 * Based on "Real-Time Collision Detection" by Christer Ericson
 */
struct Contact {
    RigidBody* bodyA;
    RigidBody* bodyB;
    Vector3D contactPoint;     // World space contact point
    Vector3D contactNormal;    // Normal from A to B
    float penetrationDepth;    // How much the bodies overlap
    float restitution;         // Bounciness (0 = no bounce, 1 = perfect bounce)
    float friction;            // Friction coefficient
};

/**
 * Simple collision shapes for broad phase detection
 */
class CollisionShape {
public:
    enum Type {
        SPHERE,
        BOX,
        PLANE
    };
    
    Type type;
    RigidBody* body;
    
    CollisionShape(Type t, RigidBody* b) : type(t), body(b) {}
    virtual ~CollisionShape() = default;
};

/**
 * Sphere collision shape - simplest and fastest
 */
class SphereShape : public CollisionShape {
public:
    float radius;
    
    SphereShape(RigidBody* body, float r) 
        : CollisionShape(SPHERE, body), radius(r) {}
};

/**
 * Collision detection algorithms
 */
class CollisionDetector {
public:
    // Check if two spheres are colliding
    static bool sphereSphereCollision(
        const Vector3D& posA, float radiusA,
        const Vector3D& posB, float radiusB,
        Contact& contact)
    {
        // Vector from A to B
        Vector3D delta = posB - posA;
        float distanceSquared = delta.magnitudeSquared();
        float radiusSum = radiusA + radiusB;
        
        // Check if spheres overlap
        if (distanceSquared < radiusSum * radiusSum) {
            float distance = std::sqrt(distanceSquared);
            
            // Calculate contact information
            if (distance > 0.0001f) {
                contact.contactNormal = delta / distance;
            } else {
                // Spheres are at same position, use arbitrary normal
                contact.contactNormal = Vector3D::up();
            }
            
            contact.penetrationDepth = radiusSum - distance;
            
            // Contact point is between the sphere centers
            contact.contactPoint = posA + contact.contactNormal * 
                (radiusA - contact.penetrationDepth * 0.5f);
            
            return true;
        }
        
        return false;
    }
    
    // Collision response using impulse method
    static void resolveCollision(Contact& contact) {
        RigidBody* bodyA = contact.bodyA;
        RigidBody* bodyB = contact.bodyB;
        
        if (!bodyA || !bodyB) return;
        
        // Get relative velocity at contact point
        Vector3D relativeVelocity = bodyB->getVelocity() - bodyA->getVelocity();
        
        // Velocity along collision normal
        float velocityAlongNormal = relativeVelocity.dot(contact.contactNormal);
        
        // Don't resolve if bodies are moving apart
        if (velocityAlongNormal > 0) return;
        
        // Calculate impulse magnitude
        float restitution = contact.restitution;
        float invMassA = bodyA->getIsStatic() ? 0 : 1.0f / bodyA->getMass();
        float invMassB = bodyB->getIsStatic() ? 0 : 1.0f / bodyB->getMass();
        
        float impulseMagnitude = -(1 + restitution) * velocityAlongNormal;
        impulseMagnitude /= invMassA + invMassB;
        
        // Apply impulse
        Vector3D impulse = contact.contactNormal * impulseMagnitude;
        
        if (!bodyA->getIsStatic()) {
            bodyA->applyImpulse(-impulse);
        }
        if (!bodyB->getIsStatic()) {
            bodyB->applyImpulse(impulse);
        }
        
        // Position correction to prevent sinking
        const float percent = 0.2f;  // Penetration percentage to correct
        const float slop = 0.01f;    // Penetration allowance
        float correction = std::max(contact.penetrationDepth - slop, 0.0f) / 
                          (invMassA + invMassB) * percent;
        Vector3D correctionVector = contact.contactNormal * correction;
        
        if (!bodyA->getIsStatic()) {
            bodyA->setPosition(bodyA->getPosition() - correctionVector * invMassA);
        }
        if (!bodyB->getIsStatic()) {
            bodyB->setPosition(bodyB->getPosition() + correctionVector * invMassB);
        }
    }
};

} // namespace physics

#endif // PHYSICS_COLLISION_H
