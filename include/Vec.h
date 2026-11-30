#pragma once
#include <cassert>
#include <cmath>
#include <cstddef>
#include <string>
#include <type_traits>

#include "MathsCommon.h"

namespace GALAXY::Math
{
    template<typename T>
    class Vec2
    {
    public:
        T x = 0, y = 0;

        constexpr Vec2() = default;

        explicit constexpr Vec2(T value) : x(value), y(value) {}

        constexpr Vec2(T _x, T _y) : x(_x), y(_y) {}

        template<typename U>
        constexpr Vec2(const Vec2<U>& a);

        template<typename U>
        constexpr Vec2(const Vec3<U>& a);

        // in MathsIO.h
        explicit Vec2(const std::string& str);

        template<typename U>
        constexpr Vec2& operator=(const Vec2<U>& a)
        {
            x = static_cast<T>(a.x);
            y = static_cast<T>(a.y);
            return *this;
        }

        template<typename U>
        constexpr Vec2& operator=(const Vec3<U>& a);

        template<typename U>
        constexpr Vec2 operator+(const Vec2<U>& b) const
        {
            return { static_cast<T>(x + b.x), static_cast<T>(y + b.y) };
        }

        template<typename U>
        constexpr Vec2 operator-(const Vec2<U>& b) const
        {
            return { static_cast<T>(x - b.x), static_cast<T>(y - b.y) };
        }

        constexpr Vec2 operator-() const
        {
            return { static_cast<T>(-x), static_cast<T>(-y) };
        }

        template<typename U>
        constexpr Vec2 operator*(const Vec2<U>& b) const
        {
            return { static_cast<T>(x * b.x), static_cast<T>(y * b.y) };
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec2 operator*(U b) const
        {
            return { static_cast<T>(x * b), static_cast<T>(y * b) };
        }

        template<typename U>
        constexpr Vec2 operator/(const Vec2<U>& b) const
        {
            return { static_cast<T>(x / b.x), static_cast<T>(y / b.y) };
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec2 operator/(U b) const
        {
            return { static_cast<T>(x / b), static_cast<T>(y / b) };
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        friend constexpr Vec2 operator*(U a, const Vec2& b)
        {
            return b * a;
        }

        template<typename U>
        constexpr Vec2& operator+=(const Vec2<U>& b)
        {
            return *this = *this + b;
        }

        template<typename U>
        constexpr Vec2& operator-=(const Vec2<U>& b)
        {
            return *this = *this - b;
        }

        template<typename U>
        constexpr Vec2& operator*=(const Vec2<U>& b)
        {
            return *this = *this * b;
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec2& operator*=(U b)
        {
            return *this = *this * b;
        }

        template<typename U>
        constexpr Vec2& operator/=(const Vec2<U>& b)
        {
            return *this = *this / b;
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec2& operator/=(U b)
        {
            return *this = *this / b;
        }

        template<typename U>
        constexpr bool operator==(const Vec2<U>& b) const
        {
            return Detail::Equal(x, b.x) && Detail::Equal(y, b.y);
        }

        template<typename U>
        constexpr bool operator!=(const Vec2<U>& b) const
        {
            return !(*this == b);
        }

        // ignores z
        template<typename U>
        constexpr bool operator==(const Vec3<U>& b) const;

        template<typename U>
        constexpr bool operator!=(const Vec3<U>& b) const
        {
            return !(*this == b);
        }

        constexpr T& operator[](size_t i)
        {
            assert(i < 2);
            switch (i)
            {
            case 0:
                return x;
            default:
                return y;
            }
        }

        constexpr const T& operator[](size_t i) const
        {
            assert(i < 2);
            switch (i)
            {
            case 0:
                return x;
            default:
                return y;
            }
        }

        static constexpr Vec2 Right()
        {
            return { 1, 0 };
        }

        static constexpr Vec2 Up()
        {
            return { 0, 1 };
        }

        static constexpr Vec2 Left()
        {
            return { -1, 0 };
        }

        static constexpr Vec2 Down()
        {
            return { 0, -1 };
        }

        static constexpr Vec2 Zero()
        {
            return Vec2(static_cast<T>(0));
        }

        static constexpr Vec2 One()
        {
            return Vec2(static_cast<T>(1));
        }

        constexpr T LengthSquared() const
        {
            return x * x + y * y;
        }

        static constexpr T LengthSquared(const Vec2& a)
        {
            return a.LengthSquared();
        }

        T Length() const
        {
            return static_cast<T>(std::sqrt(LengthSquared()));
        }

        static T Length(const Vec2& a)
        {
            return a.Length();
        }

        constexpr T Dot(const Vec2& b) const
        {
            return x * b.x + y * b.y;
        }

        static constexpr T Dot(const Vec2& a, const Vec2& b)
        {
            return a.Dot(b);
        }

        constexpr T Cross(const Vec2& b) const
        {
            return x * b.y - y * b.x;
        }

        static constexpr T Cross(const Vec2& a, const Vec2& b)
        {
            return a.Cross(b);
        }

        constexpr Vec2 Ortho() const
        {
            return { -y, x };
        }

        static constexpr Vec2 Ortho(const Vec2& a)
        {
            return a.Ortho();
        }

        T Distance(const Vec2& b) const
        {
            return (b - *this).Length();
        }

        static T Distance(const Vec2& a, const Vec2& b)
        {
            return a.Distance(b);
        }

        constexpr Vec2 Lerp(const Vec2& b, float t) const
        {
            if (t <= 0)
                return *this;
            if (t >= 1)
                return b;
            if constexpr (std::is_integral_v<T>)
                return {
                    static_cast<T>(x + (static_cast<double>(b.x) - static_cast<double>(x)) * static_cast<double>(t)),
                    static_cast<T>(y + (static_cast<double>(b.y) - static_cast<double>(y)) * static_cast<double>(t))
                };
            else
                return *this * (1 - t) + b * t;
        }

        static constexpr Vec2 Lerp(const Vec2& a, const Vec2& b, float t)
        {
            return a.Lerp(b, t);
        }

        static constexpr Vec2 Min(const Vec2& a, const Vec2& b)
        {
            return { static_cast<T>(b.x < a.x ? b.x : a.x), static_cast<T>(b.y < a.y ? b.y : a.y) };
        }

        static constexpr Vec2 Max(const Vec2& a, const Vec2& b)
        {
            return { static_cast<T>(a.x < b.x ? b.x : a.x), static_cast<T>(a.y < b.y ? b.y : a.y) };
        }

        static constexpr Vec2 Clamp(const Vec2& a, const Vec2& min, const Vec2& max)
        {
            return Min(Max(a, min), max);
        }

        static constexpr Vec2 Abs(const Vec2& a)
        {
            return { static_cast<T>(a.x < 0 ? -a.x : a.x), static_cast<T>(a.y < 0 ? -a.y : a.y) };
        }

        constexpr Vec2 Reflect(const Vec2& normal) const
        {
            return *this - normal * (2 * Dot(normal));
        }

        constexpr Vec2 Project(const Vec2& onto) const
        {
            const T length = onto.LengthSquared();
            return length != 0 ? onto * Dot(onto) / length : Vec2();
        }

        Vec2 Normalized() const
        {
            const T length = Length();
            return length != 0 ? *this / length : Vec2();
        }

        void Normalize()
        {
            *this = Normalized();
        }

        static Vec2 Normalize(const Vec2& a)
        {
            return a.Normalized();
        }

        [[deprecated("Use Normalized")]] Vec2 GetNormalize() const
        {
            return Normalized();
        }

        constexpr Vec2<float> ToVec2f() const
        {
            return *this;
        }

        constexpr Vec2<int> ToVec2i() const
        {
            return *this;
        }

        T* Data()
        {
            return &x;
        }

        const T* Data() const
        {
            return &x;
        }

        // in MathsIO.h
        void Print(int precision = 6) const;

        static void Print(const Vec2& a, int precision = 6)
        {
            a.Print(precision);
        }

        std::string ToString(int precision = 6) const;

        static std::string ToString(const Vec2& a, int precision = 6)
        {
            return a.ToString(precision);
        }

#ifdef MATH_GLM_EXTENSION
        glm::vec2 ToGlm() const
        {
            return glm::vec2(x, y);
        }

        bool operator==(const glm::vec2& b) const
        {
            return x == b.x && y == b.y;
        }
#endif
    };

    typedef Vec2<float> Vec2f;
    typedef Vec2<double> Vec2d;
    typedef Vec2<int> Vec2i;
    typedef Vec2<unsigned int> Vec2u;

    template<typename T>
    class Vec3
    {
    public:
        T x = 0, y = 0, z = 0;

        constexpr Vec3() = default;

        explicit constexpr Vec3(T value) : x(value), y(value), z(value) {}

        constexpr Vec3(T _x, T _y, T _z) : x(_x), y(_y), z(_z) {}

        template<typename U>
        constexpr Vec3(const Vec2<U>& a, T _z = 0);

        template<typename U>
        constexpr Vec3(const Vec3<U>& a);

        template<typename U>
        constexpr Vec3(const Vec4<U>& a);

        // in MathsIO.h
        explicit Vec3(const std::string& str);

        constexpr Vec3 operator+(const Vec3& b) const
        {
            return { static_cast<T>(x + b.x), static_cast<T>(y + b.y), static_cast<T>(z + b.z) };
        }

        constexpr Vec3 operator-(const Vec3& b) const
        {
            return { static_cast<T>(x - b.x), static_cast<T>(y - b.y), static_cast<T>(z - b.z) };
        }

        constexpr Vec3 operator-() const
        {
            return { static_cast<T>(-x), static_cast<T>(-y), static_cast<T>(-z) };
        }

        template<typename U>
        constexpr Vec3 operator*(const Vec3<U>& b) const
        {
            return { static_cast<T>(x * b.x), static_cast<T>(y * b.y), static_cast<T>(z * b.z) };
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec3 operator*(U b) const
        {
            return { static_cast<T>(x * b), static_cast<T>(y * b), static_cast<T>(z * b) };
        }

        template<typename U>
        constexpr Vec3 operator/(const Vec3<U>& b) const
        {
            return { static_cast<T>(x / b.x), static_cast<T>(y / b.y), static_cast<T>(z / b.z) };
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec3 operator/(U b) const
        {
            return { static_cast<T>(x / b), static_cast<T>(y / b), static_cast<T>(z / b) };
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        friend constexpr Vec3 operator*(U a, const Vec3& b)
        {
            return b * a;
        }

        constexpr Vec3& operator+=(const Vec3& b)
        {
            return *this = *this + b;
        }

        constexpr Vec3& operator-=(const Vec3& b)
        {
            return *this = *this - b;
        }

        template<typename U>
        constexpr Vec3& operator*=(const Vec3<U>& b)
        {
            return *this = *this * b;
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec3& operator*=(U b)
        {
            return *this = *this * b;
        }

        template<typename U>
        constexpr Vec3& operator/=(const Vec3<U>& b)
        {
            return *this = *this / b;
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec3& operator/=(U b)
        {
            return *this = *this / b;
        }

        template<typename U>
        constexpr bool operator==(const Vec3<U>& b) const
        {
            return Detail::Equal(x, b.x) && Detail::Equal(y, b.y) && Detail::Equal(z, b.z);
        }

        template<typename U>
        constexpr bool operator!=(const Vec3<U>& b) const
        {
            return !(*this == b);
        }

        constexpr T& operator[](size_t i)
        {
            assert(i < 3);
            switch (i)
            {
            case 0:
                return x;
            case 1:
                return y;
            default:
                return z;
            }
        }

        constexpr const T& operator[](size_t i) const
        {
            assert(i < 3);
            switch (i)
            {
            case 0:
                return x;
            case 1:
                return y;
            default:
                return z;
            }
        }

        static constexpr Vec3 Right()
        {
            return { 1, 0, 0 };
        }

        static constexpr Vec3 Up()
        {
            return { 0, 1, 0 };
        }

        static constexpr Vec3 Left()
        {
            return { -1, 0, 0 };
        }

        static constexpr Vec3 Down()
        {
            return { 0, -1, 0 };
        }

        static constexpr Vec3 Forward()
        {
            return { 0, 0, -1 };
        }

        static constexpr Vec3 Back()
        {
            return { 0, 0, 1 };
        }

        static constexpr Vec3 Zero()
        {
            return Vec3(static_cast<T>(0));
        }

        static constexpr Vec3 One()
        {
            return Vec3(static_cast<T>(1));
        }

        constexpr T LengthSquared() const
        {
            return x * x + y * y + z * z;
        }

        static constexpr T LengthSquared(const Vec3& a)
        {
            return a.LengthSquared();
        }

        T Length() const
        {
            return static_cast<T>(std::sqrt(LengthSquared()));
        }

        static T Length(const Vec3& a)
        {
            return a.Length();
        }

        constexpr T Dot(const Vec3& b) const
        {
            return x * b.x + y * b.y + z * b.z;
        }

        static constexpr T Dot(const Vec3& a, const Vec3& b)
        {
            return a.Dot(b);
        }

        constexpr Vec3 Cross(const Vec3& b) const
        {
            return { (y * b.z) - (z * b.y), (z * b.x) - (x * b.z), (x * b.y) - (y * b.x) };
        }

        static constexpr Vec3 Cross(const Vec3& a, const Vec3& b)
        {
            return a.Cross(b);
        }

        T Distance(const Vec3& b) const
        {
            return (b - *this).Length();
        }

        static T Distance(const Vec3& a, const Vec3& b)
        {
            return a.Distance(b);
        }

        constexpr Vec3 Lerp(const Vec3& b, float t) const
        {
            if (t <= 0)
                return *this;
            if (t >= 1)
                return b;
            if constexpr (std::is_integral_v<T>)
                return {
                    static_cast<T>(x + (static_cast<double>(b.x) - static_cast<double>(x)) * static_cast<double>(t)),
                    static_cast<T>(y + (static_cast<double>(b.y) - static_cast<double>(y)) * static_cast<double>(t)),
                    static_cast<T>(z + (static_cast<double>(b.z) - static_cast<double>(z)) * static_cast<double>(t))
                };
            else
                return *this * (1 - t) + b * t;
        }

        static constexpr Vec3 Lerp(const Vec3& a, const Vec3& b, float t)
        {
            return a.Lerp(b, t);
        }

        static constexpr Vec3 Min(const Vec3& a, const Vec3& b)
        {
            return { static_cast<T>(b.x < a.x ? b.x : a.x),
                     static_cast<T>(b.y < a.y ? b.y : a.y),
                     static_cast<T>(b.z < a.z ? b.z : a.z) };
        }

        static constexpr Vec3 Max(const Vec3& a, const Vec3& b)
        {
            return { static_cast<T>(a.x < b.x ? b.x : a.x),
                     static_cast<T>(a.y < b.y ? b.y : a.y),
                     static_cast<T>(a.z < b.z ? b.z : a.z) };
        }

        static constexpr Vec3 Clamp(const Vec3& a, const Vec3& min, const Vec3& max)
        {
            return Min(Max(a, min), max);
        }

        static constexpr Vec3 Abs(const Vec3& a)
        {
            return { static_cast<T>(a.x < 0 ? -a.x : a.x),
                     static_cast<T>(a.y < 0 ? -a.y : a.y),
                     static_cast<T>(a.z < 0 ? -a.z : a.z) };
        }

        constexpr Vec3 Reflect(const Vec3& normal) const
        {
            return *this - normal * (2 * Dot(normal));
        }

        constexpr Vec3 Project(const Vec3& onto) const
        {
            const T length = onto.LengthSquared();
            return length != 0 ? onto * Dot(onto) / length : Vec3();
        }

        Vec3 Normalized() const
        {
            const T length = Length();
            return length != 0 ? *this / length : Vec3();
        }

        void Normalize()
        {
            *this = Normalized();
        }

        static Vec3 Normalize(const Vec3& a)
        {
            return a.Normalized();
        }

        [[deprecated("Use Normalized")]] Vec3 GetNormalize() const
        {
            return Normalized();
        }

        Quat ToQuaternion() const;
        static Quat ToQuaternion(const Vec3& a);

        T* Data()
        {
            return &x;
        }

        const T* Data() const
        {
            return &x;
        }

        // in MathsIO.h
        void Print(int precision = 6) const;

        static void Print(const Vec3& a, int precision = 6)
        {
            a.Print(precision);
        }

        std::string ToString(int precision = 6) const;

        static std::string ToString(const Vec3& a, int precision = 6)
        {
            return a.ToString(precision);
        }

#ifdef MATH_GLM_EXTENSION
        glm::vec3 ToGlm() const
        {
            return glm::vec3(x, y, z);
        }

        bool operator==(const glm::vec3& b) const
        {
            return x == b.x && y == b.y && z == b.z;
        }
#endif
    };

    typedef Vec3<float> Vec3f;
    typedef Vec3<double> Vec3d;
    typedef Vec3<int> Vec3i;
    typedef Vec3<unsigned int> Vec3u;

    template<typename T>
    class Vec4
    {
    public:
        T x = 0, y = 0, z = 0, w = 0;

        constexpr Vec4() = default;

        explicit constexpr Vec4(T value) : x(value), y(value), z(value), w(value) {}

        constexpr Vec4(T _x, T _y, T _z, T _w) : x(_x), y(_y), z(_z), w(_w) {}

        template<typename U>
        constexpr Vec4(const Vec2<U>& a, T _z = 0, T _w = 0);

        template<typename U>
        constexpr Vec4(const Vec3<U>& a, T _w = 0);

        template<typename U>
        constexpr Vec4(const Vec4<U>& a);

        // in MathsIO.h
        explicit Vec4(const std::string& str);

        // doesn't touch w

        template<typename U>
        constexpr Vec4& operator=(const Vec3<U>& a);

        constexpr Vec4 operator+(const Vec4& b) const
        {
            return { static_cast<T>(x + b.x),
                     static_cast<T>(y + b.y),
                     static_cast<T>(z + b.z),
                     static_cast<T>(w + b.w) };
        }

        constexpr Vec4 operator-(const Vec4& b) const
        {
            return { static_cast<T>(x - b.x),
                     static_cast<T>(y - b.y),
                     static_cast<T>(z - b.z),
                     static_cast<T>(w - b.w) };
        }

        constexpr Vec4 operator-() const
        {
            return { static_cast<T>(-x), static_cast<T>(-y), static_cast<T>(-z), static_cast<T>(-w) };
        }

        template<typename U>
        constexpr Vec4 operator*(const Vec4<U>& b) const
        {
            return { static_cast<T>(x * b.x),
                     static_cast<T>(y * b.y),
                     static_cast<T>(z * b.z),
                     static_cast<T>(w * b.w) };
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec4 operator*(U b) const
        {
            return { static_cast<T>(x * b), static_cast<T>(y * b), static_cast<T>(z * b), static_cast<T>(w * b) };
        }

        template<typename U>
        constexpr Vec4 operator/(const Vec4<U>& b) const
        {
            return { static_cast<T>(x / b.x),
                     static_cast<T>(y / b.y),
                     static_cast<T>(z / b.z),
                     static_cast<T>(w / b.w) };
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec4 operator/(U b) const
        {
            return { static_cast<T>(x / b), static_cast<T>(y / b), static_cast<T>(z / b), static_cast<T>(w / b) };
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        friend constexpr Vec4 operator*(U a, const Vec4& b)
        {
            return b * a;
        }

        constexpr Vec4& operator+=(const Vec4& b)
        {
            return *this = *this + b;
        }

        constexpr Vec4& operator-=(const Vec4& b)
        {
            return *this = *this - b;
        }

        template<typename U>
        constexpr Vec4& operator*=(const Vec4<U>& b)
        {
            return *this = *this * b;
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec4& operator*=(U b)
        {
            return *this = *this * b;
        }

        template<typename U>
        constexpr Vec4& operator/=(const Vec4<U>& b)
        {
            return *this = *this / b;
        }

        template<typename U, typename = Detail::Arithmetic<U>>
        constexpr Vec4& operator/=(U b)
        {
            return *this = *this / b;
        }

        template<typename U>
        constexpr bool operator==(const Vec4<U>& b) const
        {
            return Detail::Equal(x, b.x) && Detail::Equal(y, b.y) && Detail::Equal(z, b.z) && Detail::Equal(w, b.w);
        }

        template<typename U>
        constexpr bool operator!=(const Vec4<U>& b) const
        {
            return !(*this == b);
        }

        constexpr T& operator[](size_t i)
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

        constexpr const T& operator[](size_t i) const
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

        static constexpr Vec4 Right()
        {
            return { 1, 0, 0, 0 };
        }

        static constexpr Vec4 Up()
        {
            return { 0, 1, 0, 0 };
        }

        static constexpr Vec4 Left()
        {
            return { -1, 0, 0, 0 };
        }

        static constexpr Vec4 Down()
        {
            return { 0, -1, 0, 0 };
        }

        static constexpr Vec4 Forward()
        {
            return { 0, 0, -1, 0 };
        }

        static constexpr Vec4 Back()
        {
            return { 0, 0, 1, 0 };
        }

        static constexpr Vec4 Homogeneous()
        {
            return { 0, 0, 0, 1 };
        }

        static constexpr Vec4 Zero()
        {
            return Vec4(static_cast<T>(0));
        }

        static constexpr Vec4 One()
        {
            return Vec4(static_cast<T>(1));
        }

        constexpr T LengthSquared() const
        {
            return x * x + y * y + z * z + w * w;
        }

        static constexpr T LengthSquared(const Vec4& a)
        {
            return a.LengthSquared();
        }

        T Length() const
        {
            return static_cast<T>(std::sqrt(LengthSquared()));
        }

        static T Length(const Vec4& a)
        {
            return a.Length();
        }

        constexpr T Dot(const Vec4& b) const
        {
            return x * b.x + y * b.y + z * b.z + w * b.w;
        }

        static constexpr T Dot(const Vec4& a, const Vec4& b)
        {
            return a.Dot(b);
        }

        T Distance(const Vec4& b) const
        {
            return (b - *this).Length();
        }

        static T Distance(const Vec4& a, const Vec4& b)
        {
            return a.Distance(b);
        }

        constexpr Vec4 Lerp(const Vec4& b, float t) const
        {
            if (t <= 0)
                return *this;
            if (t >= 1)
                return b;
            if constexpr (std::is_integral_v<T>)
                return {
                    static_cast<T>(x + (static_cast<double>(b.x) - static_cast<double>(x)) * static_cast<double>(t)),
                    static_cast<T>(y + (static_cast<double>(b.y) - static_cast<double>(y)) * static_cast<double>(t)),
                    static_cast<T>(z + (static_cast<double>(b.z) - static_cast<double>(z)) * static_cast<double>(t)),
                    static_cast<T>(w + (static_cast<double>(b.w) - static_cast<double>(w)) * static_cast<double>(t))
                };
            else
                return *this * (1 - t) + b * t;
        }

        static constexpr Vec4 Lerp(const Vec4& a, const Vec4& b, float t)
        {
            return a.Lerp(b, t);
        }

        static constexpr Vec4 Min(const Vec4& a, const Vec4& b)
        {
            return { static_cast<T>(b.x < a.x ? b.x : a.x),
                     static_cast<T>(b.y < a.y ? b.y : a.y),
                     static_cast<T>(b.z < a.z ? b.z : a.z),
                     static_cast<T>(b.w < a.w ? b.w : a.w) };
        }

        static constexpr Vec4 Max(const Vec4& a, const Vec4& b)
        {
            return { static_cast<T>(a.x < b.x ? b.x : a.x),
                     static_cast<T>(a.y < b.y ? b.y : a.y),
                     static_cast<T>(a.z < b.z ? b.z : a.z),
                     static_cast<T>(a.w < b.w ? b.w : a.w) };
        }

        static constexpr Vec4 Clamp(const Vec4& a, const Vec4& min, const Vec4& max)
        {
            return Min(Max(a, min), max);
        }

        static constexpr Vec4 Abs(const Vec4& a)
        {
            return { static_cast<T>(a.x < 0 ? -a.x : a.x),
                     static_cast<T>(a.y < 0 ? -a.y : a.y),
                     static_cast<T>(a.z < 0 ? -a.z : a.z),
                     static_cast<T>(a.w < 0 ? -a.w : a.w) };
        }

        constexpr Vec4 Reflect(const Vec4& normal) const
        {
            return *this - normal * (2 * Dot(normal));
        }

        constexpr Vec4 Project(const Vec4& onto) const
        {
            const T length = onto.LengthSquared();
            return length != 0 ? onto * Dot(onto) / length : Vec4();
        }

        Vec4 Normalized() const
        {
            const T length = Length();
            return length != 0 ? *this / length : Vec4();
        }

        void Normalize()
        {
            *this = Normalized();
        }

        static Vec4 Normalize(const Vec4& a)
        {
            return a.Normalized();
        }

        [[deprecated("Use Normalized")]] Vec4 GetNormalize() const
        {
            return Normalized();
        }

        constexpr Vec4 GetHomogenize() const
        {
            return { static_cast<T>(x / w), static_cast<T>(y / w), static_cast<T>(z / w), static_cast<T>(1) };
        }

        constexpr void Homogenize()
        {
            *this = GetHomogenize();
        }

        static constexpr Vec4 Homogenize(const Vec4& a)
        {
            return a.GetHomogenize();
        }

        constexpr Vec3<T> ToVector3() const
        {
            return { x, y, z };
        }

        static constexpr Vec3<T> ToVector3(const Vec4& a)
        {
            return a.ToVector3();
        }

        T* Data()
        {
            return &x;
        }

        const T* Data() const
        {
            return &x;
        }

        // in MathsIO.h
        void Print(int precision = 6) const;

        static void Print(const Vec4& a, int precision = 6)
        {
            a.Print(precision);
        }

        std::string ToString(int precision = 6) const;

        static std::string ToString(const Vec4& a, int precision = 6)
        {
            return a.ToString(precision);
        }

#ifdef MATH_GLM_EXTENSION
        glm::vec4 ToGlm() const
        {
            return glm::vec4(x, y, z, w);
        }

        bool operator==(const glm::vec4& b) const
        {
            return x == b.x && y == b.y && z == b.z && w == b.w;
        }
#endif
    };

    typedef Vec4<float> Vec4f;
    typedef Vec4<double> Vec4d;
    typedef Vec4<int> Vec4i;
    typedef Vec4<unsigned int> Vec4u;

    template<typename T>
    template<typename U>
    constexpr Vec2<T>::Vec2(const Vec2<U>& a) : x(static_cast<T>(a.x)), y(static_cast<T>(a.y))
    {
    }

    template<typename T>
    template<typename U>
    constexpr Vec2<T>::Vec2(const Vec3<U>& a) : x(static_cast<T>(a.x)), y(static_cast<T>(a.y))
    {
    }

    template<typename T>
    template<typename U>
    constexpr Vec3<T>::Vec3(const Vec2<U>& a, T _z) : x(static_cast<T>(a.x)), y(static_cast<T>(a.y)), z(_z)
    {
    }

    template<typename T>
    template<typename U>
    constexpr Vec3<T>::Vec3(const Vec3<U>& a) : x(static_cast<T>(a.x)), y(static_cast<T>(a.y)), z(static_cast<T>(a.z))
    {
    }

    template<typename T>
    template<typename U>
    constexpr Vec3<T>::Vec3(const Vec4<U>& a) : x(static_cast<T>(a.x)), y(static_cast<T>(a.y)), z(static_cast<T>(a.z))
    {
    }

    template<typename T>
    template<typename U>
    constexpr Vec4<T>::Vec4(const Vec2<U>& a, T _z, T _w) : x(static_cast<T>(a.x)), y(static_cast<T>(a.y)), z(_z), w(_w)
    {
    }

    template<typename T>
    template<typename U>
    constexpr Vec4<T>::Vec4(const Vec3<U>& a, T _w)
        : x(static_cast<T>(a.x)), y(static_cast<T>(a.y)), z(static_cast<T>(a.z)), w(_w)
    {
    }

    template<typename T>
    template<typename U>
    constexpr Vec4<T>::Vec4(const Vec4<U>& a)
        : x(static_cast<T>(a.x)), y(static_cast<T>(a.y)), z(static_cast<T>(a.z)), w(static_cast<T>(a.w))
    {
    }

    template<typename T>
    template<typename U>
    constexpr Vec2<T>& Vec2<T>::operator=(const Vec3<U>& a)
    {
        return *this = Vec2(a);
    }

    template<typename T>
    template<typename U>
    constexpr bool Vec2<T>::operator==(const Vec3<U>& b) const
    {
        return *this == Vec2<U>(b);
    }

    template<typename T>
    template<typename U>
    constexpr Vec4<T>& Vec4<T>::operator=(const Vec3<U>& a)
    {
        return *this = Vec4(a, w);
    }

    template<typename T>
    constexpr bool AlmostEqual(const Vec2<T>& a, const Vec2<T>& b, float epsilon = 1e-5f)
    {
        return AlmostEqual(a.x, b.x, epsilon) && AlmostEqual(a.y, b.y, epsilon);
    }

    template<typename T>
    constexpr bool AlmostEqual(const Vec3<T>& a, const Vec3<T>& b, float epsilon = 1e-5f)
    {
        return AlmostEqual(a.x, b.x, epsilon) && AlmostEqual(a.y, b.y, epsilon) && AlmostEqual(a.z, b.z, epsilon);
    }

    template<typename T>
    constexpr bool AlmostEqual(const Vec4<T>& a, const Vec4<T>& b, float epsilon = 1e-5f)
    {
        return AlmostEqual(a.x, b.x, epsilon) && AlmostEqual(a.y, b.y, epsilon) && AlmostEqual(a.z, b.z, epsilon)
            && AlmostEqual(a.w, b.w, epsilon);
    }
}
