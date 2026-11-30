#pragma once
#include "Mat.h"

namespace GALAXY::Math
{
    class Quat
    {
    public:
        float x = 0.f, y = 0.f, z = 0.f, w = 1.f;

        constexpr Quat() = default;

        explicit constexpr Quat(float a) : x(a), y(a), z(a), w(a) {}

        constexpr Quat(float a, float b, float c, float d = 1) : x(a), y(b), z(c), w(d) {}

        // not euler angles, see FromEuler
        template<typename U>
        explicit constexpr Quat(const Vec3<U>& a)
            : x(static_cast<float>(a.x)), y(static_cast<float>(a.y)), z(static_cast<float>(a.z)), w(1.f)
        {
        }

        template<typename U>
        explicit constexpr Quat(const Vec4<U>& a)
            : x(static_cast<float>(a.x)),
              y(static_cast<float>(a.y)),
              z(static_cast<float>(a.z)),
              w(static_cast<float>(a.w))
        {
        }

        // in MathsIO.h
        explicit Quat(const std::string& str);

        constexpr Quat operator+(const Quat& a) const
        {
            return { x + a.x, y + a.y, z + a.z, w + a.w };
        }

        constexpr Quat operator-(const Quat& a) const
        {
            return { x - a.x, y - a.y, z - a.z, w - a.w };
        }

        constexpr Quat operator-() const
        {
            return { -x, -y, -z, -w };
        }

        constexpr Quat operator*(const Quat& a) const
        {
            return { w * a.x + x * a.w + y * a.z - z * a.y,
                     w * a.y + y * a.w + z * a.x - x * a.z,
                     w * a.z + z * a.w + x * a.y - y * a.x,
                     w * a.w - x * a.x - y * a.y - z * a.z };
        }

        constexpr Quat operator*(float a) const
        {
            return { x * a, y * a, z * a, w * a };
        }

        template<typename U>
        constexpr Vec3<U> operator*(const Vec3<U>& v) const
        {
            using Real = Detail::Real<U>;
            const Vec3<Real> p(v);
            const Vec3<Real> axis(x, y, z);
            const Vec3<Real> uv = axis.Cross(p);
            const Vec3<Real> uuv = axis.Cross(uv);
            return p + (uv * w + uuv) * static_cast<Real>(2);
        }

        constexpr Quat& operator+=(const Quat& a)
        {
            return *this = *this + a;
        }

        constexpr Quat& operator-=(const Quat& a)
        {
            return *this = *this - a;
        }

        constexpr Quat& operator*=(const Quat& a)
        {
            return *this = *this * a;
        }

        constexpr Quat& operator*=(float a)
        {
            return *this = *this * a;
        }

        constexpr bool operator==(const Quat& a) const
        {
            return x == a.x && y == a.y && z == a.z && w == a.w;
        }

        constexpr bool operator!=(const Quat& a) const
        {
            return !(*this == a);
        }

        constexpr float& operator[](size_t i)
        {
            assert(i < 4);
            switch (i)
            {
            case 0:
                return x;
            case 1:
                return y;
            case 2:
                return z;
            default:
                return w;
            }
        }

        constexpr const float& operator[](size_t i) const
        {
            assert(i < 4);
            switch (i)
            {
            case 0:
                return x;
            case 1:
                return y;
            case 2:
                return z;
            default:
                return w;
            }
        }

        static constexpr Quat Identity()
        {
            return { 0, 0, 0, 1 };
        }

        // degrees
        template<typename U>
        static Quat AngleAxis(float angle, const Vec3<U>& axis);
        void ToAngleAxis(float& angle, Vec3f& axis) const;

        // Rz * Ry * Rx
        template<typename U>
        static Quat FromEuler(const Vec3<U>& euler)
        {
            return euler.ToQuaternion();
        }

        template<typename U>
        Vec3<U> ToEuler() const;

        template<typename U>
        static Vec3<U> ToEuler(const Quat& a)
        {
            return a.ToEuler<U>();
        }

        Vec3f ToEuler() const;
        static Vec3f ToEuler(const Quat& a);

        // forward is -Z
        template<typename U>
        static Quat LookRotation(const Vec3<U>& forward, const Vec3<U>& up);

        static Quat FromToRotation(const Vec3f& from, const Vec3f& to);

        float Angle(const Quat& b) const;

        static float Angle(const Quat& a, const Quat& b)
        {
            return a.Angle(b);
        }

        static Quat SLerp(const Quat& a, const Quat& b, float time);

        static Quat RotateTowards(const Quat& from, const Quat& to, float maxAngle);

        constexpr float Dot(const Quat& a) const
        {
            return x * a.x + y * a.y + z * a.z + w * a.w;
        }

        static constexpr float Dot(const Quat& a, const Quat& b)
        {
            return a.Dot(b);
        }

        constexpr Quat GetConjugate() const
        {
            return { -x, -y, -z, w };
        }

        constexpr void Conjugate()
        {
            *this = GetConjugate();
        }

        static constexpr Quat Conjugate(const Quat& a)
        {
            return a.GetConjugate();
        }

        constexpr Quat GetInverse() const
        {
            const float d = w * w + x * x + y * y + z * z;
            return d != 0.f ? Quat(-x / d, -y / d, -z / d, w / d) : *this;
        }

        constexpr void Inverse()
        {
            *this = GetInverse();
        }

        static constexpr Quat Inverse(const Quat& a)
        {
            return a.GetInverse();
        }

        Quat Normalized() const;

        void Normalize()
        {
            *this = Normalized();
        }

        static Quat Normalize(const Quat& a)
        {
            return a.Normalized();
        }

        [[deprecated("Use Normalized")]] Quat GetNormalize() const
        {
            return Normalized();
        }

        constexpr Mat3 ToRotationMatrix3() const;
        static constexpr Mat3 ToRotationMatrix3(const Quat& a);
        constexpr Mat4 ToRotationMatrix4() const;
        static constexpr Mat4 ToRotationMatrix4(const Quat& a);

        float* Data()
        {
            return &x;
        }

        const float* Data() const
        {
            return &x;
        }

        // in MathsIO.h
        void Print() const;

        static void Print(const Quat& a)
        {
            a.Print();
        }

        std::string ToString(int precision = 6) const;

        static std::string ToString(const Quat& a, int precision = 6)
        {
            return a.ToString(precision);
        }

#ifdef MATH_GLM_EXTENSION
        glm::quat ToGlm() const
        {
            return glm::quat(w, x, y, z);
        }

        bool operator==(const glm::quat& b) const
        {
            return x == b.x && y == b.y && z == b.z && w == b.w;
        }
#endif
    };

    constexpr bool AlmostEqual(const Quat& a, const Quat& b, float epsilon = 1e-5f)
    {
        return AlmostEqual(a.x, b.x, epsilon) && AlmostEqual(a.y, b.y, epsilon) && AlmostEqual(a.z, b.z, epsilon)
            && AlmostEqual(a.w, b.w, epsilon);
    }
}
