/**
 * Drift Simulation - Complete physics demonstration
 * 
 * This simulation creates a vehicle that performs drifting maneuvers
 * around an obstacle course, demonstrating:
 * - Rigid body dynamics
 * - Vehicle physics with tire model
 * - Collision detection and response
 * - Drift scoring system
 * - Automated control patterns
 */

#include <iostream>
#include <iomanip>
#include <vector>
#include <memory>
#include <cmath>
#include <fstream>
#include <sstream>

// Include physics engine headers
#include "physics/dynamics/PhysicsWorld.h"
#include "physics/dynamics/RigidBody.h"
#include "physics/vehicle/Vehicle.h"
#include "physics/collision/Collision.h"
#include "physics/math/Vector3D.h"
#include "physics/math/Quaternion.h"

using namespace physics;

// ============================================================================
// SIMULATION CONFIGURATION
// ============================================================================

namespace Config {
    // Simulation parameters
    const float SIMULATION_DURATION = 30.0f;    // seconds
    const float FIXED_TIMESTEP = 1.0f / 60.0f;  // 60 Hz physics
    const int LOG_FREQUENCY = 10;               // Log every N frames
    
    // Vehicle parameters
    const float VEHICLE_MASS = 1200.0f;         // kg
    const float MAX_ENGINE_TORQUE = 400.0f;     // Nm (increased for better drifting)
    const float VEHICLE_START_HEIGHT = 1.0f;    // meters above ground
    
    // Ground parameters
    const float GROUND_LEVEL = 0.0f;
    const float GROUND_FRICTION = 0.8f;
    const float GROUND_RESTITUTION = 0.1f;
    
    // Obstacle parameters
    const float CONE_MASS = 5.0f;               // kg
    const float CONE_RADIUS = 0.3f;             // meters
    const float CONE_RESTITUTION = 0.3f;
    const float CONE_FRICTION = 0.6f;
    
    // Collision parameters
    const float VEHICLE_COLLISION_RADIUS = 2.0f; // Approximate car as sphere
    
    // Output settings
    const bool VERBOSE_OUTPUT = true;
    const bool CSV_OUTPUT = false;
    const std::string OUTPUT_FILE = "drift_trajectory.csv";
}

// ============================================================================
// OBSTACLE COURSE LAYOUT
// ============================================================================

struct ObstacleDefinition {
    Vector3D position;
    float radius;
    std::string name;
};

std::vector<ObstacleDefinition> createCourseLayout() {
    std::vector<ObstacleDefinition> obstacles;
    
    // Create a figure-8 course with cones
    // First circle of cones
    float radius1 = 15.0f;
    for (int i = 0; i < 8; i++) {
        float angle = (i / 8.0f) * 2.0f * M_PI;
        obstacles.push_back({
            Vector3D(radius1 * cos(angle) - 10.0f, 
                    Config::CONE_RADIUS, 
                    radius1 * sin(angle)),
            Config::CONE_RADIUS,
            "Cone_Circle1_" + std::to_string(i)
        });
    }
    
    // Second circle of cones
    float radius2 = 12.0f;
    for (int i = 0; i < 6; i++) {
        float angle = (i / 6.0f) * 2.0f * M_PI;
        obstacles.push_back({
            Vector3D(radius2 * cos(angle) + 10.0f, 
                    Config::CONE_RADIUS, 
                    radius2 * sin(angle)),
            Config::CONE_RADIUS,
            "Cone_Circle2_" + std::to_string(i)
        });
    }
    
    // Add some gates to drift through
    obstacles.push_back({Vector3D(0, Config::CONE_RADIUS, -8), Config::CONE_RADIUS, "Gate1_Left"});
    obstacles.push_back({Vector3D(0, Config::CONE_RADIUS, -12), Config::CONE_RADIUS, "Gate1_Right"});
    obstacles.push_back({Vector3D(0, Config::CONE_RADIUS, 8), Config::CONE_RADIUS, "Gate2_Left"});
    obstacles.push_back({Vector3D(0, Config::CONE_RADIUS, 12), Config::CONE_RADIUS, "Gate2_Right"});
    
    return obstacles;
}

// ============================================================================
// CONTROL SYSTEM
// ============================================================================

class DriftController {
private:
    float time;
    int phase;
    float phaseTimer;
    
    // Control state
    float steering;
    float throttle;
    float brake;
    float handbrake;
    
public:
    DriftController() : time(0), phase(0), phaseTimer(0),
                       steering(0), throttle(0), brake(0), handbrake(0) {}
    
    void update(float dt, const Vector3D& position, const Vector3D& velocity, 
                float driftAngle, float speed) {
        time += dt;
        phaseTimer += dt;
        
        // Automated drift sequence - Figure 8 pattern
        switch (phase) {
            case 0: // Initial acceleration
                throttle = 0.9f;
                steering = 0.0f;
                brake = 0.0f;
                handbrake = 0.0f;
                
                if (speed > 15.0f && phaseTimer > 2.0f) {
                    phase = 1;
                    phaseTimer = 0;
                }
                break;
                
            case 1: // Enter first drift (left turn)
                throttle = 0.7f;
                steering = -0.8f;  // Turn left
                brake = 0.0f;
                handbrake = (phaseTimer < 0.2f) ? 1.0f : 0.0f; // Quick handbrake tap
                
                if (phaseTimer > 3.5f) {
                    phase = 2;
                    phaseTimer = 0;
                }
                break;
                
            case 2: // Transition to right drift
                throttle = 0.8f;
                steering = 0.9f;   // Quick transition right
                brake = 0.0f;
                handbrake = (phaseTimer < 0.15f) ? 0.8f : 0.0f;
                
                if (phaseTimer > 3.5f) {
                    phase = 3;
                    phaseTimer = 0;
                }
                break;
                
            case 3: // Back to left drift
                throttle = 0.75f;
                steering = -0.7f;
                brake = 0.0f;
                handbrake = (phaseTimer < 0.1f) ? 0.6f : 0.0f;
                
                if (phaseTimer > 3.0f) {
                    phase = 4;
                    phaseTimer = 0;
                }
                break;
                
            case 4: // Maintain and modulate drift
                // Dynamic control based on drift angle
                if (abs(driftAngle) > 0.5f) {  // Too much angle
                    steering *= 0.9f;  // Reduce counter-steer
                    throttle = 0.6f;   // Reduce power
                } else if (abs(driftAngle) < 0.2f) {  // Not enough angle
                    throttle = 0.85f;  // More power
                    handbrake = 0.3f;  // Light handbrake
                } else {
                    throttle = 0.7f + 0.1f * sin(time * 2.0f);  // Modulate throttle
                    handbrake = 0.0f;
                }
                
                // Oscillating steering for figure-8
                steering = 0.6f * sin(time * 0.3f);
                brake = 0.0f;
                
                if (phaseTimer > 5.0f) {
                    phase = 1;  // Loop back
                    phaseTimer = 0;
                }
                break;
        }
        
        // Add some dynamic adjustments based on speed
        if (speed < 10.0f && phase > 0) {
            throttle = std::min(1.0f, throttle + 0.2f);
        } else if (speed > 30.0f) {
            throttle *= 0.8f;
            brake = 0.2f;
        }
    }
    
    float getSteering() const { return steering; }
    float getThrottle() const { return throttle; }
    float getBrake() const { return brake; }
    float getHandbrake() const { return handbrake; }
    int getPhase() const { return phase; }
};

// ============================================================================
// GROUND COLLISION SYSTEM
// ============================================================================

void handleGroundCollision(RigidBody* body, float groundLevel = Config::GROUND_LEVEL) {
    Vector3D pos = body->getPosition();
    Vector3D vel = body->getVelocity();
    
    // Simple ground plane collision at y = groundLevel
    float penetration = groundLevel - (pos.y - Config::VEHICLE_COLLISION_RADIUS);
    
    if (penetration > 0) {
        // Position correction
        pos.y += penetration;
        body->setPosition(pos);
        
        // Velocity correction with restitution
        if (vel.y < 0) {
            vel.y = -vel.y * Config::GROUND_RESTITUTION;
            
            // Apply ground friction to horizontal velocity
            vel.x *= (1.0f - Config::GROUND_FRICTION * Config::FIXED_TIMESTEP);
            vel.z *= (1.0f - Config::GROUND_FRICTION * Config::FIXED_TIMESTEP);
            
            body->setVelocity(vel);
        }
        
        // Apply upward impulse to prevent sinking
        Vector3D normal(0, 1, 0);
        float impulseMagnitude = penetration * 1000.0f; // Stiff response
        body->applyImpulse(normal * impulseMagnitude);
    }
}

// ============================================================================
// COLLISION DETECTION SYSTEM
// ============================================================================

struct CollisionPair {
    RigidBody* bodyA;
    RigidBody* bodyB;
    std::string nameA;
    std::string nameB;
    float radiusA;
    float radiusB;
};

void checkAndResolveCollisions(std::vector<CollisionPair>& pairs) {
    for (auto& pair : pairs) {
        Contact contact;
        contact.bodyA = pair.bodyA;
        contact.bodyB = pair.bodyB;
        contact.restitution = Config::CONE_RESTITUTION;
        contact.friction = Config::CONE_FRICTION;
        
        bool collision = CollisionDetector::sphereSphereCollision(
            pair.bodyA->getPosition(), pair.radiusA,
            pair.bodyB->getPosition(), pair.radiusB,
            contact
        );
        
        if (collision) {
            CollisionDetector::resolveCollision(contact);
            if (Config::VERBOSE_OUTPUT) {
                std::cout << "  [COLLISION] " << pair.nameA << " hit " << pair.nameB << std::endl;
            }
        }
    }
}

// ============================================================================
// DATA LOGGING SYSTEM
// ============================================================================

class DataLogger {
private:
    std::ofstream csvFile;
    bool csvEnabled;
    
public:
    DataLogger(bool enableCSV = false) : csvEnabled(enableCSV) {
        if (csvEnabled) {
            csvFile.open(Config::OUTPUT_FILE);
            if (csvFile.is_open()) {
                // Write CSV header
                csvFile << "Time,PosX,PosY,PosZ,VelX,VelY,VelZ,Speed,DriftAngle,DriftScore,"
                       << "Steering,Throttle,Brake,Handbrake,Phase\n";
            }
        }
    }
    
    ~DataLogger() {
        if (csvFile.is_open()) {
            csvFile.close();
        }
    }
    
    void logState(float time, const Vector3D& position, const Vector3D& velocity,
                  float speed, float driftAngle, float driftScore,
                  const DriftController& controller) {
        
        if (Config::VERBOSE_OUTPUT) {
            std::cout << std::fixed << std::setprecision(2);
            std::cout << "[T=" << std::setw(6) << time << "s] ";
            std::cout << "Pos(" << std::setw(7) << position.x << ", " 
                     << std::setw(7) << position.y << ", " 
                     << std::setw(7) << position.z << ") ";
            std::cout << "Speed: " << std::setw(6) << speed << " m/s ";
            std::cout << "Drift: " << std::setw(5) << (driftAngle * 180.0f / M_PI) << "° ";
            std::cout << "Score: " << std::setw(8) << driftScore << " ";
            std::cout << "Phase: " << controller.getPhase();
            std::cout << std::endl;
        }
        
        if (csvEnabled && csvFile.is_open()) {
            csvFile << time << ","
                   << position.x << "," << position.y << "," << position.z << ","
                   << velocity.x << "," << velocity.y << "," << velocity.z << ","
                   << speed << "," << driftAngle << "," << driftScore << ","
                   << controller.getSteering() << "," << controller.getThrottle() << ","
                   << controller.getBrake() << "," << controller.getHandbrake() << ","
                   << controller.getPhase() << "\n";
        }
    }
};

// ============================================================================
// MAIN SIMULATION
// ============================================================================

int main() {
    std::cout << "================================================================================\n";
    std::cout << "                        DRIFT PHYSICS SIMULATION\n";
    std::cout << "================================================================================\n";
    std::cout << "Simulation Duration: " << Config::SIMULATION_DURATION << " seconds\n";
    std::cout << "Physics Timestep: " << Config::FIXED_TIMESTEP * 1000 << " ms\n";
    std::cout << "Vehicle Mass: " << Config::VEHICLE_MASS << " kg\n";
    std::cout << "Max Engine Torque: " << Config::MAX_ENGINE_TORQUE << " Nm\n";
    std::cout << "================================================================================\n\n";
    
    // Initialize physics world
    PhysicsWorld world;
    world.setGravity(Vector3D(0, -9.81f, 0));
    world.setFixedTimeStep(Config::FIXED_TIMESTEP);
    
    // Create vehicle chassis
    RigidBody* chassis = world.addRigidBody(Config::VEHICLE_MASS);
    chassis->setPosition(Vector3D(0, Config::VEHICLE_START_HEIGHT, 0));
    chassis->setDamping(0.95f, 0.95f); // Slight damping for stability
    
    // Create vehicle with custom parameters
    Vehicle vehicle(chassis);
    vehicle.setThrottle(0.0f);
    vehicle.setSteering(0.0f);
    
    // Create obstacle course
    std::vector<ObstacleDefinition> courseLayout = createCourseLayout();
    std::vector<RigidBody*> obstacles;
    std::vector<CollisionPair> collisionPairs;
    
    std::cout << "Creating obstacle course with " << courseLayout.size() << " cones...\n";
    
    for (const auto& obsDef : courseLayout) {
        RigidBody* cone = world.addRigidBody(Config::CONE_MASS);
        cone->setPosition(obsDef.position);
        cone->setDamping(0.9f, 0.9f);
        obstacles.push_back(cone);
        
        // Add to collision pairs (vehicle vs cone)
        collisionPairs.push_back({
            chassis, cone,
            "Vehicle", obsDef.name,
            Config::VEHICLE_COLLISION_RADIUS, obsDef.radius
        });
    }
    
    // Also add cone-to-cone collision pairs
    for (size_t i = 0; i < obstacles.size(); i++) {
        for (size_t j = i + 1; j < obstacles.size(); j++) {
            collisionPairs.push_back({
                obstacles[i], obstacles[j],
                courseLayout[i].name, courseLayout[j].name,
                courseLayout[i].radius, courseLayout[j].radius
            });
        }
    }
    
    // Initialize control system
    DriftController controller;
    
    // Initialize data logger
    DataLogger logger(Config::CSV_OUTPUT);
    
    // Simulation variables
    float simulationTime = 0.0f;
    int frameCount = 0;
    float maxSpeed = 0.0f;
    float maxDriftAngle = 0.0f;
    float totalDriftScore = 0.0f;
    int collisionCount = 0;
    
    std::cout << "\n";
    std::cout << "Starting simulation...\n";
    std::cout << "================================================================================\n";
    
    // Main simulation loop
    while (simulationTime < Config::SIMULATION_DURATION) {
        // Update controller based on current state
        Vector3D position = chassis->getPosition();
        Vector3D velocity = chassis->getVelocity();
        float speed = velocity.magnitude();
        float driftAngle = vehicle.getDriftAngle();
        
        controller.update(Config::FIXED_TIMESTEP, position, velocity, driftAngle, speed);
        
        // Apply control inputs to vehicle
        vehicle.setSteering(controller.getSteering());
        vehicle.setThrottle(controller.getThrottle());
        vehicle.setBrake(controller.getBrake());
        vehicle.setHandbrake(controller.getHandbrake());
        
        // Update vehicle physics (before world step)
        vehicle.update(Config::FIXED_TIMESTEP);
        
        // Step physics world
        world.step(Config::FIXED_TIMESTEP);
        
        // Handle ground collisions for all bodies
        handleGroundCollision(chassis);
        for (auto* obstacle : obstacles) {
            handleGroundCollision(obstacle);
        }
        
        // Check and resolve body-to-body collisions
        checkAndResolveCollisions(collisionPairs);
        
        // Update statistics
        maxSpeed = std::max(maxSpeed, speed);
        maxDriftAngle = std::max(maxDriftAngle, std::abs(driftAngle));
        totalDriftScore = vehicle.getDriftScore();
        
        // Log state periodically
        if (frameCount % Config::LOG_FREQUENCY == 0) {
            logger.logState(simulationTime, position, velocity, speed, 
                           driftAngle, totalDriftScore, controller);
        }
        
        // Update time
        simulationTime += Config::FIXED_TIMESTEP;
        frameCount++;
    }
    
    // Final statistics
    std::cout << "\n================================================================================\n";
    std::cout << "                           SIMULATION COMPLETE\n";
    std::cout << "================================================================================\n";
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "Total Simulation Time: " << simulationTime << " seconds\n";
    std::cout << "Total Frames: " << frameCount << "\n";
    std::cout << "Active Bodies: " << world.getBodyCount() << "\n";
    std::cout << "\n";
    std::cout << "VEHICLE STATISTICS:\n";
    std::cout << "  Final Position: (" << chassis->getPosition().x << ", " 
             << chassis->getPosition().y << ", " 
             << chassis->getPosition().z << ")\n";
    std::cout << "  Final Speed: " << chassis->getVelocity().magnitude() << " m/s\n";
    std::cout << "  Max Speed: " << maxSpeed << " m/s\n";
    std::cout << "  Max Drift Angle: " << (maxDriftAngle * 180.0f / M_PI) << " degrees\n";
    std::cout << "\n";
    std::cout << "DRIFT PERFORMANCE:\n";
    std::cout << "  Total Drift Score: " << totalDriftScore << "\n";
    std::cout << "  Average Score Rate: " << (totalDriftScore / simulationTime) << " points/sec\n";
    std::cout << "  Drifting Success: " << (totalDriftScore > 100 ? "EXCELLENT!" : 
                                           totalDriftScore > 50 ? "Good" : 
                                           totalDriftScore > 20 ? "Fair" : "Needs Practice") << "\n";
    
    if (Config::CSV_OUTPUT) {
        std::cout << "\nTrajectory data saved to: " << Config::OUTPUT_FILE << "\n";
    }
    
    std::cout << "================================================================================\n";
    
    return 0;
}
