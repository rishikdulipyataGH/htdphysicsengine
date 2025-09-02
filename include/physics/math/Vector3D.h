#ifndef PHYSICS_MATH_VECTOR3D_H
#define PHYSICS_MATH_VECTOR3D_H

#include <cmath>
#include <iostream>

namespace physics {

/**
 * Represents a 3D vector or point in space.
 * This is the workhorse of any physics engine - used for positions,
 * velocities, accelerations, forces, and more.
 */
class Vector3D {
public:
    // Public for performance - common practice in physics engines
    float x, y, z;
    
    // Constructors
    Vector3D() : x(0.0f), y(0.0f), z(0.0f) {}
    Vector3D(float x, float y, float z) : x(x), y(y), z(z) {}
    
    // Basic operations
    Vector3D operator+(const Vector3D& v) const {
        return Vector3D(x + v.x, y + v.y, z + v.z);
    }
    
    Vector3D operator-(const Vector3D& v) const {
        return Vector3D(x - v.x, y - v.y, z - v.z);
    }
    
    Vector3D operator*(float scalar) const {
        return Vector3D(x * scalar, y * scalar, z * scalar);
    }
    
    Vector3D operator/(float scalar) const {
        float invScalar = 1.0f / scalar;
        return Vector3D(x * invScalar, y * invScalar, z * invScalar);
    }
    
    // Unary negation operator
    Vector3D operator-() const {
        return Vector3D(-x, -y, -z);
    }
    
    // Compound assignment operators
    Vector3D& operator+=(const Vector3D& v) {
        x += v.x; y += v.y; z += v.z;
        return *this;
    }
    
    Vector3D& operator-=(const Vector3D& v) {
        x -= v.x; y -= v.y; z -= v.z;
        return *this;
    }
    
    Vector3D& operator*=(float scalar) {
        x *= scalar; y *= scalar; z *= scalar;
        return *this;
    }
    
    // Dot product - measures how much two vectors point in the same direction
    float dot(const Vector3D& v) const {
        return x * v.x + y * v.y + z * v.z;
    }
    
    // Cross product - creates a vector perpendicular to both input vectors
    Vector3D cross(const Vector3D& v) const {
        return Vector3D(
            y * v.z - z * v.y,
            z * v.x - x * v.z,
            x * v.y - y * v.x
        );
    }
    
    // Magnitude (length) of the vector
    float magnitude() const {
        return std::sqrt(x * x + y * y + z * z);
    }
    
    // Squared magnitude - faster when you don't need the exact length
    float magnitudeSquared() const {
        return x * x + y * y + z * z;
    }
    
    // Normalize the vector (make it unit length)
    void normalize() {
        float mag = magnitude();
        if (mag > 0.0f) {
            float invMag = 1.0f / mag;
            x *= invMag;
            y *= invMag;
            z *= invMag;
        }
    }
    
    // Get a normalized copy without modifying this vector
    Vector3D normalized() const {
        Vector3D result = *this;
        result.normalize();
        return result;
    }
    
    // Zero out the vector
    void clear() {
        x = y = z = 0.0f;
    }
    
    // Check if vector is approximately zero
    bool isZero(float epsilon = 0.0001f) const {
        return magnitudeSquared() < epsilon * epsilon;
    }
    
    // Static utility vectors
    static Vector3D zero() { return Vector3D(0, 0, 0); }
    static Vector3D up() { return Vector3D(0, 1, 0); }
    static Vector3D down() { return Vector3D(0, -1, 0); }
    static Vector3D right() { return Vector3D(1, 0, 0); }
    static Vector3D left() { return Vector3D(-1, 0, 0); }
    static Vector3D forward() { return Vector3D(0, 0, -1); }  // OpenGL convention
    static Vector3D back() { return Vector3D(0, 0, 1); }
};

// Non-member operators
inline Vector3D operator*(float scalar, const Vector3D& v) {
    return v * scalar;
}

// Output stream operator for debugging
inline std::ostream& operator<<(std::ostream& os, const Vector3D& v) {
    os << "(" << v.x << ", " << v.y << ", " << v.z << ")";
    return os;
}

} // namespace physics

#endif // PHYSICS_MATH_VECTOR3D_H
