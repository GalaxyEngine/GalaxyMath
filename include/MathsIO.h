#pragma once
#include <iomanip>
#include <iostream>
#include <sstream>

#include "Maths.h"

namespace GALAXY::Math
{
    template<typename T>
    inline Vec2<T>::Vec2(const std::string& str)
    {
        std::istringstream ss(str);
        char discard;
        ss >> x >> discard >> y;
    }

    template<typename T>
    inline std::string Vec2<T>::ToString(int precision) const
    {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(precision) << x << ", " << y;
        return oss.str();
    }

    template<typename T>
    inline void Vec2<T>::Print(int precision) const
    {
        std::cout << ToString(precision) << std::endl;
    }

    template<typename T>
    inline std::ostream& operator<<(std::ostream& os, const Vec2<T>& v)
    {
        return os << v.x << " " << v.y;
    }

    template<typename T>
    inline Vec3<T>::Vec3(const std::string& str)
    {
        std::istringstream ss(str);
        char discard;
        ss >> x >> discard >> y >> discard >> z;
    }

    template<typename T>
    inline std::string Vec3<T>::ToString(int precision) const
    {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(precision) << x << ", " << y << ", " << z;
        return oss.str();
    }

    template<typename T>
    inline void Vec3<T>::Print(int precision) const
    {
        std::cout << ToString(precision) << std::endl;
    }

    template<typename T>
    inline std::ostream& operator<<(std::ostream& os, const Vec3<T>& v)
    {
        return os << v.x << " " << v.y << " " << v.z;
    }

    template<typename T>
    inline Vec4<T>::Vec4(const std::string& str)
    {
        std::istringstream ss(str);
        char discard;
        ss >> x >> discard >> y >> discard >> z >> discard >> w;
    }

    template<typename T>
    inline std::string Vec4<T>::ToString(int precision) const
    {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(precision) << x << ", " << y << ", " << z << ", " << w;
        return oss.str();
    }

    template<typename T>
    inline void Vec4<T>::Print(int precision) const
    {
        std::cout << ToString(precision) << std::endl;
    }

    template<typename T>
    inline std::ostream& operator<<(std::ostream& os, const Vec4<T>& v)
    {
        return os << v.x << " " << v.y << " " << v.z << " " << v.w;
    }

    inline Quat::Quat(const std::string& str)
    {
        std::istringstream ss(str);
        char discard;
        ss >> x >> discard >> y >> discard >> z >> discard >> w;
    }

    inline std::string Quat::ToString(int precision) const
    {
        return Vec4f(x, y, z, w).ToString(precision);
    }

    inline void Quat::Print() const
    {
        std::cout << "Quaternion { " << ToString() << " }" << std::endl;
    }

    inline std::string Mat3::ToString() const
    {
        std::string out;
        for (const Vec3f& column : content)
        {
            out += "{";
            for (int i = 0; i < 3; i++)
                out += " " + std::to_string(column[i]);
            out += "}";
        }
        return out;
    }

    inline void Mat3::Print() const
    {
        for (const Vec3f& column : content)
            column.Print();
        std::cout << std::endl;
    }

    inline std::string Mat4::ToString() const
    {
        std::string out;
        for (const Vec4f& column : content)
        {
            out += "{";
            for (int i = 0; i < 4; i++)
                out += " " + std::to_string(column[i]);
            out += "}";
        }
        return out;
    }

    inline void Mat4::Print() const
    {
        for (const Vec4f& column : content)
            column.Print();
        std::cout << std::endl;
    }
}
