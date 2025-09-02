#ifndef PHYSICS_MATH_QUATERNION_H
#define PHYSICS_MATH_QUATERNION_H

#include "Vector3D.h"
#include <cmath>

namespace physics {

/**
 * Quaternion for representing rotations.
 * Much more stable than Euler angles, no gimbal lock!
 * Based on "3D Math Primer for Graphics and Game Development"
 */
class Quaternion {
public:
    // Real part and imaginary components
    float w, x, y, z;
    
    // Constructors
    Quaternion() : w(1.0f), x(0.0f), y(0.0f), z(0.0f) {}  // Identity quaternion
    Quaternion(float w, float x, float y, float z) : w(w), x(x), y(y), z(z) {}
    
    // Create from axis and angle (angle in radians)
    static Quaternion fromAxisAngle(const Vector3D& axis, float angle) {
        float halfAngle = angle * 0.5f;
        float sinHalf = std::sin(halfAngle);
        float cosHalf = std::cos(halfAngle);
        
        Vector3D normalizedAxis = axis.normalized();
        return Quaternion(
            cosHalf,
            normalizedAxis.x * sinHalf,
            normalizedAxis.y * sinHalf,
            normalizedAxis.z * sinHalf
        );
    }
    
    // Create from Euler angles (in radians)
    static Quaternion fromEuler(float pitch, float yaw, float roll) {
        float cy = std::cos(yaw * 0.5f);
        float sy = std::sin(yaw * 0.5f);
        float cp = std::cos(pitch * 0.5f);
        float sp = std::sin(pitch * 0.5f);
        float cr = std::cos(roll * 0.5f);
        float sr = std::sin(roll * 0.5f);
        
        return Quaternion(
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy
        );
    }
    
    // Quaternion multiplication (combines rotations)
    Quaternion operator*(const Quaternion& q) const {
        return Quaternion(
            w * q.w - x * q.x - y * q.y - z * q.z,
            w * q.x + x * q.w + y * q.z - z * q.y,
            w * q.y - x * q.z + y * q.w + z * q.x,
            w * q.z + x * q.y - y * q.x + z * q.w
        );
    }
    
    // Rotate a vector by this quaternion
    Vector3D rotate(const Vector3D& v) const {
        // This is the optimized version of q * v * q^-1
        Vector3D qv(x, y, z);
        Vector3D uv = qv.cross(v);
        Vector3D uuv = qv.cross(uv);
        
        return v + ((uv * w) + uuv) * 2.0f;
    }
    
    // Normalize the quaternion
    void normalize() {
        float mag = std::sqrt(w*w + x*x + y*y + z*z);
        if (mag > 0.0f) {
            float invMag = 1.0f / mag;
            w *= invMag;
            x *= invMag;
            y *= invMag;
            z *= invMag;
        }
    }
    
    // Get conjugate (inverse for unit quaternions)
    Quaternion conjugate() const {
        return Quaternion(w, -x, -y, -z);
    }
    
    // Spherical linear interpolation (smooth rotation interpolation)
    static Quaternion slerp(const Quaternion& q1, const Quaternion& q2, float t) {
        // Calculate angle between quaternions
        float dot = q1.w * q2.w + q1.x * q2.x + q1.y * q2.y + q1.z * q2.z;
        
        // If quaternions are nearly parallel, use linear interpolation
        if (dot > 0.9995f) {
            Quaternion result(
                q1.w + t * (q2.w - q1.w),
                q1.x + t * (q2.x - q1.x),
                q1.y + t * (q2.y - q1.y),
                q1.z + t * (q2.z - q1.z)
            );
            result.normalize();
            return result;
        }
        
        // Clamp dot product
        if (dot < -1.0f) dot = -1.0f;
        if (dot > 1.0f) dot = 1.0f;
        
        float theta = std::acos(dot);
        float sinTheta = std::sin(theta);
        
        float weight1 = std::sin((1.0f - t) * theta) / sinTheta;
        float weight2 = std::sin(t * theta) / sinTheta;
        
        return Quaternion(
            weight1 * q1.w + weight2 * q2.w,
            weight1 * q1.x + weight2 * q2.x,
            weight1 * q1.y + weight2 * q2.y,
            weight1 * q1.z + weight2 * q2.z
        );
    }
    
    // Identity quaternion (no rotation)
    static Quaternion identity() {
        return Quaternion(1.0f, 0.0f, 0.0f, 0.0f);
    }
};

} // namespace physics

#endif // PHYSICS_MATH_QUATERNION_H
