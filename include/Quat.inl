#pragma once
#include <cfloat>

#include "Mat.inl"

namespace GALAXY::Math
{
    template<typename T>
    inline Quat Vec3<T>::ToQuaternion() const
    {
        using Real = Detail::Real<T>;
        Quat result;
        const Vec3<Real> half = Vec3<Real>(*this) * (DegToRad * 0.5f);
        const Vec3<Real> c(std::cos(half.x), std::cos(half.y), std::cos(half.z));
        const Vec3<Real> s(std::sin(half.x), std::sin(half.y), std::sin(half.z));

        result.w = static_cast<float>(c.x * c.y * c.z + s.x * s.y * s.z);
        result.x = static_cast<float>(s.x * c.y * c.z - c.x * s.y * s.z);
        result.y = static_cast<float>(c.x * s.y * c.z + s.x * c.y * s.z);
        result.z = static_cast<float>(c.x * c.y * s.z - s.x * s.y * c.z);
        return result;
    }

    template<typename T>
    inline Quat Vec3<T>::ToQuaternion(const Vec3& a)
    {
        return a.ToQuaternion();
    }

    template<typename U>
    inline Quat Quat::AngleAxis(float angle, const Vec3<U>& axis)
    {
        const float half = angle * DegToRad * 0.5f;
        const Vec3f v = Vec3f(axis).Normalized() * std::sin(half);
        return { v.x, v.y, v.z, std::cos(half) };
    }

    inline void Quat::ToAngleAxis(float& angle, Vec3f& axis) const
    {
        const Quat q = w < 0.f ? -*this : *this;
        const Vec3f v(q.x, q.y, q.z);
        const float length = v.Length();
        angle = 2.f * std::atan2(length, q.w) * RadToDeg;
        axis = length > 0.f ? v / length : Vec3f::Right();
    }

    template<typename U>
    inline Vec3<U> Quat::ToEuler() const
    {
        const double qx = x, qy = y, qz = z, qw = w;
        const double length = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
        if (length < FLT_MIN)
            return {};

        const double diffLength = std::hypot(qw + qy, qx - qz);
        const double sumLength = std::hypot(qw - qy, qx + qz);
        double halfDiff = std::atan2(qx - qz, qw + qy);
        double halfSum = std::atan2(qx + qz, qw - qy);

        // gimbal lock
        const double epsilon = 1e-6 * length;
        if (sumLength < epsilon)
            halfSum = halfDiff;
        else if (diffLength < epsilon)
            halfDiff = halfSum;

        constexpr double pi = 3.14159265358979323846;
        const double pitch = std::remainder(halfSum + halfDiff, 2.0 * pi);
        const double yaw = 2.0 * std::atan2(diffLength, sumLength) - 0.5 * pi;
        const double roll = std::remainder(halfSum - halfDiff, 2.0 * pi);

        const double toDegrees = 180.0 / pi;
        return Vec3<U>(
            static_cast<U>(pitch * toDegrees),
            static_cast<U>(yaw * toDegrees),
            static_cast<U>(roll * toDegrees)
        );
    }

    inline Vec3f Quat::ToEuler() const
    {
        return ToEuler<float>();
    }

    inline Vec3f Quat::ToEuler(const Quat& a)
    {
        return a.ToEuler<float>();
    }

    template<typename U>
    inline Quat Quat::LookRotation(const Vec3<U>& forward, const Vec3<U>& up)
    {
        const Vec3f z = -Vec3f(forward).Normalized();
        if (z.LengthSquared() == 0.f)
            return Identity();

        // up parallel to forward
        Vec3f x = Vec3f(up).Normalized().Cross(z);
        x = x.LengthSquared() > 1e-12f ? x.Normalized() : Detail::Orthogonal(z);

        return Detail::QuatFromBasis(x, z.Cross(x), z);
    }

    inline Quat Quat::FromToRotation(const Vec3f& from, const Vec3f& to)
    {
        const Vec3f a = from.Normalized();
        const Vec3f b = to.Normalized();
        if (a.LengthSquared() == 0.f || b.LengthSquared() == 0.f)
            return Identity();

        const Vec3f half = a + b;
        const float length = half.Length();
        if (length < 1e-6f)
        {
            const Vec3f axis = Detail::Orthogonal(a);
            return { axis.x, axis.y, axis.z, 0.f };
        }
        const Vec3f h = half / length;
        const Vec3f v = a.Cross(h);
        return Quat(v.x, v.y, v.z, a.Dot(h)).Normalized();
    }

    inline float Quat::Angle(const Quat& b) const
    {
        const Quat d = GetConjugate() * b;
        return 2.f * std::atan2(Vec3f(d.x, d.y, d.z).Length(), std::abs(d.w)) * RadToDeg;
    }

    inline Quat Quat::SLerp(const Quat& a, const Quat& b, float time)
    {
        if (time <= 0.0f)
            return a;
        if (time >= 1.0f)
            return b;

        // shortest path
        float d = a.Dot(b);
        const float sign = d < 0.0f ? -1.0f : 1.0f;
        d *= sign;

        float s0 = 1.0f - time;
        float s1 = time;
        if (d < 0.9995f)
        {
            const float s = std::sqrt(1.0f - d * d);
            const float angle = std::atan2(s, d);
            s0 = std::sin((1.0f - time) * angle) / s;
            s1 = std::sin(time * angle) / s;
        }
        return a * s0 + b * (sign * s1);
    }

    inline Quat Quat::RotateTowards(const Quat& from, const Quat& to, float maxAngle)
    {
        if (maxAngle <= 0.f)
            return from;

        const float angle = from.Angle(to);
        return angle > maxAngle ? SLerp(from, to, maxAngle / angle).Normalized() : to;
    }

    inline Quat Quat::Normalized() const
    {
        const float length = std::sqrt(Dot(*this));
        return length < FLT_MIN ? Identity() : Quat(x / length, y / length, z / length, w / length);
    }

    constexpr Mat3 Quat::ToRotationMatrix3() const
    {
        const float x2 = x * 2.0f, y2 = y * 2.0f, z2 = z * 2.0f;
        const float xx = x * x2, yy = y * y2, zz = z * z2;
        const float xy = x * y2, xz = x * z2, yz = y * z2;
        const float wx = w * x2, wy = w * y2, wz = w * z2;
        return { { 1.0f - (yy + zz), xy + wz, xz - wy },
                 { xy - wz, 1.0f - (xx + zz), yz + wx },
                 { xz + wy, yz - wx, 1.0f - (xx + yy) } };
    }

    constexpr Mat3 Quat::ToRotationMatrix3(const Quat& a)
    {
        return a.ToRotationMatrix3();
    }

    constexpr Mat4 Quat::ToRotationMatrix4() const
    {
        return ToRotationMatrix3();
    }

    constexpr Mat4 Quat::ToRotationMatrix4(const Quat& a)
    {
        return a.ToRotationMatrix4();
    }
}
