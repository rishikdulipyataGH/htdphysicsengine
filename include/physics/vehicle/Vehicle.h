#ifndef PHYSICS_VEHICLE_H
#define PHYSICS_VEHICLE_H

#include "../dynamics/RigidBody.h"
#include "../math/Vector3D.h"
#include <algorithm>
#include <cmath>

namespace physics {

/**
 * Tire physics model based on Pacejka's Magic Formula
 * Simplified for real-time simulation while maintaining drift capability
 */
class Tire {
public:
    // Tire properties
    float radius = 0.3f;           // Wheel radius in meters
    float width = 0.2f;             // Tire width
    float mass = 15.0f;             // Wheel mass
    
    // Friction coefficients (key for drifting!)
    float staticFriction = 1.2f;    // Peak grip
    float kineticFriction = 0.9f;   // Sliding friction
    float rollingResistance = 0.015f;
    
    // Tire state
    Vector3D worldPosition;         // Position in world space
    Vector3D localPosition;         // Position relative to car
    float slipAngle = 0.0f;        // Lateral slip angle (radians)
    float slipRatio = 0.0f;        // Longitudinal slip ratio
    float load = 0.0f;             // Normal force on tire
    float angularVelocity = 0.0f;  // Wheel rotation speed
    
    // Suspension
    float suspensionRestLength = 0.5f;
    float suspensionTravel = 0.2f;
    float suspensionStiffness = 20000.0f;  // N/m
    float suspensionDamping = 2000.0f;     // Ns/m
    float suspensionCompression = 0.0f;
    
    /**
     * Simplified Pacejka tire model
     * Returns lateral force based on slip angle
     */
    float calculateLateralForce(float slipAngle, float load) {
        // Pacejka simplified: Fy = D * sin(C * atan(B * slip))
        const float B = 10.0f;  // Stiffness factor
        const float C = 1.3f;   // Shape factor  
        const float D = load * staticFriction;  // Peak force
        
        float force = D * std::sin(C * std::atan(B * slipAngle));
        
        // Transition to kinetic friction for large slip (drifting!)
        if (std::abs(slipAngle) > 0.2f) {
            float blend = std::min(1.0f, (std::abs(slipAngle) - 0.2f) / 0.3f);
            force = force * (1.0f - blend) + 
                   D * kineticFriction * std::tanh(slipAngle * 3.0f) * blend;
        }
        
        return force;
    }
    
    /**
     * Calculate longitudinal force (acceleration/braking)
     */
    float calculateLongitudinalForce(float slipRatio, float load) {
        const float B = 10.0f;
        const float C = 1.65f;
        const float D = load * staticFriction;
        
        return D * std::sin(C * std::atan(B * slipRatio));
    }
};

/**
 * Vehicle physics model for drifting simulation
 * Based on "Vehicle Dynamics and Control" by Rajamani
 */
class Vehicle {
private:
    RigidBody* chassis;
    
    // Vehicle dimensions
    float wheelbase = 2.5f;         // Distance between axles
    float trackWidth = 1.5f;        // Distance between left/right wheels
    float centerOfGravityHeight = 0.5f;
    
    // Mass properties
    float totalMass = 1200.0f;      // kg
    float massDistribution = 0.52f;  // Front weight ratio (52% front, 48% rear)
    
    // Drivetrain
    float engineTorque = 0.0f;      // Current engine output
    float maxEngineTorque = 350.0f; // Nm
    float brakeTorque = 0.0f;
    float maxBrakeTorque = 3000.0f;
    bool rearWheelDrive = true;     // RWD for better drifting!
    
    // Transmission
    float gearRatio = 3.5f;         // Simplified single gear
    float differentialRatio = 3.73f;
    
    // Aerodynamics
    float dragCoefficient = 0.3f;
    float frontalArea = 2.2f;       // m²
    float downforceCoefficient = 0.1f;
    
    // Control inputs
    float steering = 0.0f;          // -1 to 1
    float throttle = 0.0f;          // 0 to 1
    float brake = 0.0f;             // 0 to 1
    float handbrake = 0.0f;         // 0 to 1 (locks rear wheels)
    
    // Steering
    float maxSteerAngle = 0.6f;     // ~35 degrees
    float steerSpeed = 2.5f;        // Steering response speed
    float currentSteerAngle = 0.0f;
    
    // Tires (FL, FR, RL, RR)
    Tire tires[4];
    
    // Drift detection
    float driftAngle = 0.0f;        // Body slip angle
    bool isDrifting = false;
    float driftScore = 0.0f;
    
public:
    Vehicle(RigidBody* body) : chassis(body) {
        chassis->setMass(totalMass);
        
        // Initialize tire positions (local space)
        // Front left
        tires[0].localPosition = Vector3D(-trackWidth/2, 0, wheelbase/2);
        // Front right  
        tires[1].localPosition = Vector3D(trackWidth/2, 0, wheelbase/2);
        // Rear left
        tires[2].localPosition = Vector3D(-trackWidth/2, 0, -wheelbase/2);
        // Rear right
        tires[3].localPosition = Vector3D(trackWidth/2, 0, wheelbase/2);
    }
    
    /**
     * Main vehicle update - this is where the magic happens!
     */
    void update(float deltaTime) {
        Vector3D position = chassis->getPosition();
        Vector3D velocity = chassis->getVelocity();
        Quaternion orientation = chassis->getOrientation();
        
        // Get local velocity (car's reference frame)
        Vector3D localVelocity = orientation.conjugate().rotate(velocity);
        
        // Update steering with smooth response
        float targetSteer = steering * maxSteerAngle;
        currentSteerAngle += (targetSteer - currentSteerAngle) * 
                            std::min(1.0f, steerSpeed * deltaTime);
        
        // Calculate weight transfer
        float longitudinalTransfer = localVelocity.z * 0.02f * totalMass;
        float lateralTransfer = localVelocity.x * 0.03f * totalMass;
        
        // Update each tire
        Vector3D totalForce(0, 0, 0);
        Vector3D totalTorque(0, 0, 0);
        
        for (int i = 0; i < 4; i++) {
            Tire& tire = tires[i];
            
            // Transform to world space
            tire.worldPosition = position + orientation.rotate(tire.localPosition);
            
            // Suspension (simplified spring-damper)
            float groundHeight = 0.0f;  // Assume flat ground
            float suspensionLength = tire.worldPosition.y - groundHeight - tire.radius;
            tire.suspensionCompression = tire.suspensionRestLength - suspensionLength;
            
            if (tire.suspensionCompression > 0) {
                // Calculate load with weight transfer
                float baseLoad = totalMass * 9.81f / 4.0f;
                
                // Longitudinal transfer (front/back)
                if (i < 2) {  // Front tires
                    baseLoad += longitudinalTransfer / 2.0f;
                } else {  // Rear tires
                    baseLoad -= longitudinalTransfer / 2.0f;
                }
                
                // Lateral transfer (left/right)
                if (i % 2 == 0) {  // Left tires
                    baseLoad -= lateralTransfer / 2.0f;
                } else {  // Right tires
                    baseLoad += lateralTransfer / 2.0f;
                }
                
                tire.load = std::max(0.0f, baseLoad + 
                    tire.suspensionCompression * tire.suspensionStiffness);
                
                // Calculate tire velocity at contact patch
                Vector3D tireVelocity = velocity + 
                    chassis->getAngularVelocity().cross(tire.worldPosition - position);
                Vector3D localTireVel = orientation.conjugate().rotate(tireVelocity);
                
                // Slip angle (critical for drifting!)
                if (std::abs(localTireVel.z) > 0.5f) {
                    tire.slipAngle = std::atan2(localTireVel.x, std::abs(localTireVel.z));
                } else {
                    tire.slipAngle = 0.0f;
                }
                
                // Apply steering to front wheels
                if (i < 2) {
                    tire.slipAngle -= currentSteerAngle;
                }
                
                // Calculate slip ratio (for acceleration/braking)
                float wheelSpeed = tire.angularVelocity * tire.radius;
                if (std::abs(localTireVel.z) > 0.1f) {
                    tire.slipRatio = (wheelSpeed - localTireVel.z) / std::abs(localTireVel.z);
                } else {
                    tire.slipRatio = 0.0f;
                }
                
                // Apply handbrake (locks rear wheels for drifting!)
                if (i >= 2 && handbrake > 0) {
                    tire.angularVelocity *= (1.0f - handbrake);
                    tire.slipRatio = -1.0f;  // Full lock
                }
                
                // Calculate forces
                float Fx = tire.calculateLongitudinalForce(tire.slipRatio, tire.load);
                float Fy = tire.calculateLateralForce(tire.slipAngle, tire.load);
                
                // Apply drive torque to driven wheels
                if ((rearWheelDrive && i >= 2) || (!rearWheelDrive && i < 2)) {
                    float driveTorque = engineTorque * gearRatio * differentialRatio / 2.0f;
                    Fx += driveTorque / tire.radius * throttle;
                }
                
                // Apply brakes
                if (brake > 0) {
                    float brakeForce = brake * maxBrakeTorque / tire.radius;
                    Fx -= brakeForce * (localTireVel.z > 0 ? 1.0f : -1.0f);
                }
                
                // Transform forces to world space
                Vector3D worldForce = orientation.rotate(Vector3D(Fy, 0, Fx));
                
                // Apply to chassis
                totalForce += worldForce;
                totalTorque += (tire.worldPosition - position).cross(worldForce);
                
                // Update wheel rotation
                tire.angularVelocity += (Fx * tire.radius / 
                    (tire.mass * tire.radius * tire.radius)) * deltaTime;
                
                // Rolling resistance
                tire.angularVelocity *= (1.0f - tire.rollingResistance * deltaTime);
            }
        }
        
        // Aerodynamic drag
        float speed = velocity.magnitude();
        if (speed > 0.1f) {
            Vector3D dragForce = -velocity.normalized() * 
                (0.5f * 1.225f * dragCoefficient * frontalArea * speed * speed);
            totalForce += dragForce;
            
            // Downforce (helps with grip at high speed)
            float downforce = 0.5f * 1.225f * downforceCoefficient * frontalArea * speed * speed;
            totalForce += Vector3D(0, -downforce, 0);
        }
        
        // Apply forces to rigid body
        chassis->applyForce(totalForce);
        chassis->applyTorque(totalTorque);
        
        // Calculate drift angle (for scoring/detection)
        if (velocity.magnitude() > 1.0f) {
            Vector3D forward = orientation.rotate(Vector3D(0, 0, 1));
            Vector3D velocityDir = velocity.normalized();
            driftAngle = std::acos(std::max(-1.0f, std::min(1.0f, forward.dot(velocityDir))));
            
            // Detect drifting state
            isDrifting = (driftAngle > 0.2f) && (speed > 5.0f);
            
            if (isDrifting) {
                // Simple drift scoring based on angle and speed
                driftScore += driftAngle * speed * deltaTime;
            }
        }
    }
    
    // Control methods
    void setSteering(float value) { 
        steering = std::max(-1.0f, std::min(1.0f, value)); 
    }
    
    void setThrottle(float value) { 
        throttle = std::max(0.0f, std::min(1.0f, value));
        engineTorque = maxEngineTorque * throttle;
    }
    
    void setBrake(float value) { 
        brake = std::max(0.0f, std::min(1.0f, value)); 
    }
    
    void setHandbrake(float value) { 
        handbrake = std::max(0.0f, std::min(1.0f, value)); 
    }
    
    // State getters
    bool getIsDrifting() const { return isDrifting; }
    float getDriftAngle() const { return driftAngle; }
    float getDriftScore() const { return driftScore; }
    float getSpeed() const { return chassis->getVelocity().magnitude(); }
    
    void resetDriftScore() { driftScore = 0.0f; }
};

} // namespace physics

#endif // PHYSICS_VEHICLE_H
