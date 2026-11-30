#pragma once
#include "Vec.h"

namespace GALAXY::Math
{
    // column-major: content[column][row]
    class Mat3
    {
    public:
        Vec3f content[3];

        constexpr Mat3() = default;

        explicit constexpr Mat3(float diagonal)
            : content{ { diagonal, 0.f, 0.f }, { 0.f, diagonal, 0.f }, { 0.f, 0.f, diagonal } }
        {
        }

        constexpr Mat3(const Vec3f& m0, const Vec3f& m1, const Vec3f& m2) : content{ m0, m1, m2 } {}

        constexpr Mat3(const Mat4& m);

        explicit constexpr Mat3(const float* data)
            : content{ { data[0], data[1], data[2] }, { data[3], data[4], data[5] }, { data[6], data[7], data[8] } }
        {
        }

        explicit constexpr Mat3(const double* data)
            : content{ { static_cast<float>(data[0]), static_cast<float>(data[1]), static_cast<float>(data[2]) },
                       { static_cast<float>(data[3]), static_cast<float>(data[4]), static_cast<float>(data[5]) },
                       { static_cast<float>(data[6]), static_cast<float>(data[7]), static_cast<float>(data[8]) } }
        {
        }

        constexpr Vec3f& operator[](size_t i)
        {
            assert(i < 3);
            return content[i];
        }

        constexpr const Vec3f& operator[](size_t i) const
        {
            assert(i < 3);
            return content[i];
        }

        constexpr Mat3 operator*(const Mat3& b) const
        {
            return { content[0] * b.content[0].x + content[1] * b.content[0].y + content[2] * b.content[0].z,
                     content[0] * b.content[1].x + content[1] * b.content[1].y + content[2] * b.content[1].z,
                     content[0] * b.content[2].x + content[1] * b.content[2].y + content[2] * b.content[2].z };
        }

        constexpr Mat3 operator+(const Mat3& b) const
        {
            return { content[0] + b.content[0], content[1] + b.content[1], content[2] + b.content[2] };
        }

        constexpr Mat3 operator-(const Mat3& b) const
        {
            return { content[0] - b.content[0], content[1] - b.content[1], content[2] - b.content[2] };
        }

        constexpr Mat3 operator-() const
        {
            return { -content[0], -content[1], -content[2] };
        }

        constexpr Mat3 operator*(float b) const
        {
            return { content[0] * b, content[1] * b, content[2] * b };
        }

        constexpr Mat3 operator/(float b) const
        {
            return { content[0] / b, content[1] / b, content[2] / b };
        }

        friend constexpr Mat3 operator*(float a, const Mat3& b)
        {
            return b * a;
        }

        constexpr Mat3& operator*=(const Mat3& b)
        {
            return *this = *this * b;
        }

        constexpr Mat3& operator+=(const Mat3& b)
        {
            return *this = *this + b;
        }

        constexpr Mat3& operator-=(const Mat3& b)
        {
            return *this = *this - b;
        }

        constexpr Mat3& operator*=(float b)
        {
            return *this = *this * b;
        }

        constexpr Mat3& operator/=(float b)
        {
            return *this = *this / b;
        }

        constexpr bool operator==(const Mat3& b) const
        {
            return content[0] == b.content[0] && content[1] == b.content[1] && content[2] == b.content[2];
        }

        constexpr bool operator!=(const Mat3& b) const
        {
            return !(*this == b);
        }

        static constexpr Mat3 Identity()
        {
            return Mat3(1.f);
        }

        constexpr Mat3 GetTranspose() const
        {
            return { { content[0].x, content[1].x, content[2].x },
                     { content[0].y, content[1].y, content[2].y },
                     { content[0].z, content[1].z, content[2].z } };
        }

        constexpr void Transpose()
        {
            *this = GetTranspose();
        }

        static constexpr Mat3 Transpose(const Mat3& a)
        {
            return a.GetTranspose();
        }

        constexpr float GetDeterminant() const;

        static constexpr float GetDeterminant(const Mat3& a)
        {
            return a.GetDeterminant();
        }

        constexpr Mat3 GetAdjugate() const;

        // false if singular
        bool TryInverse(Mat3& out) const;

        // identity if singular
        Mat3 GetInverseMatrix() const;

        static Mat3 GetInverseMatrix(const Mat3& a)
        {
            return a.GetInverseMatrix();
        }

        void Inverse()
        {
            *this = GetInverseMatrix();
        }

        [[deprecated("Use GetInverseMatrix")]] Mat3 CreateInverseMatrix() const
        {
            return GetInverseMatrix();
        }

        Quat GetRotation() const;
        static Quat GetRotation(const Mat3& a);

        Vec3f GetScale() const
        {
            return { Vec3f(content[0]).Length(), Vec3f(content[1]).Length(), Vec3f(content[2]).Length() };
        }

        static Vec3f GetScale(const Mat3& a)
        {
            return a.GetScale();
        }

        Mat3 ToRotationMatrix() const;
        static Mat3 ToRotationMatrix(const Mat3& a);

        Mat3 GetNormalMatrix() const;

        template<typename U>
        static Mat3 CreateRotationMatrix(const Vec3<U>& rotation);
        static Mat3 CreateRotationMatrix(const Quat& rotation);

        template<typename U>
        static constexpr Mat3 CreateScaleMatrix(const Vec3<U>& scale)
        {
            Mat3 out(1.f);
            out.content[0].x = static_cast<float>(scale.x);
            out.content[1].y = static_cast<float>(scale.y);
            out.content[2].z = static_cast<float>(scale.z);
            return out;
        }

        template<typename U>
        constexpr Vec3<U> operator*(const Vec3<U>& a) const
        {
            return { static_cast<U>(content[0].x * a.x + content[1].x * a.y + content[2].x * a.z),
                     static_cast<U>(content[0].y * a.x + content[1].y * a.y + content[2].y * a.z),
                     static_cast<U>(content[0].z * a.x + content[1].z * a.y + content[2].z * a.z) };
        }

        template<typename U, typename W>
        static Mat3 CreateTransformMatrix(const Vec3<U>& rotation, const Vec3<W>& scale)
        {
            return CreateRotationMatrix(rotation) * CreateScaleMatrix(scale);
        }

        template<typename U>
        static Mat3 CreateTransformMatrix(const Quat& rotation, const Vec3<U>& scale)
        {
            return CreateRotationMatrix(rotation) * CreateScaleMatrix(scale);
        }

        const float* Data() const
        {
            return &content[0].x;
        }

        float* Data()
        {
            return &content[0].x;
        }

        static const float* Data(const Mat3& a)
        {
            return a.Data();
        }

        // in MathsIO.h
        void Print() const;

        static void Print(const Mat3& a)
        {
            a.Print();
        }

        std::string ToString() const;

        static std::string ToString(const Mat3& a)
        {
            return a.ToString();
        }

#ifdef MATH_GLM_EXTENSION
        Mat3(const glm::mat3& m)
        {
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    content[i][j] = m[i][j];
        }

        glm::mat3 ToGlm() const
        {
            glm::mat3 m;
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    m[i][j] = content[i][j];
            return m;
        }

        bool operator==(const glm::mat3& b) const
        {
            return ToGlm() == b;
        }
#endif
    };

    // column-major: content[column][row]
    class Mat4
    {
    public:
        Vec4f content[4];

        constexpr Mat4() = default;

        explicit constexpr Mat4(float diagonal)
            : content{ { diagonal, 0.f, 0.f, 0.f },
                       { 0.f, diagonal, 0.f, 0.f },
                       { 0.f, 0.f, diagonal, 0.f },
                       { 0.f, 0.f, 0.f, diagonal } }
        {
        }

        constexpr Mat4(const Vec4f& m0, const Vec4f& m1, const Vec4f& m2, const Vec4f& m3) : content{ m0, m1, m2, m3 }
        {
        }

        constexpr Mat4(const Mat3& m);

        explicit constexpr Mat4(const float* data)
            : content{ { data[0], data[1], data[2], data[3] },
                       { data[4], data[5], data[6], data[7] },
                       { data[8], data[9], data[10], data[11] },
                       { data[12], data[13], data[14], data[15] } }
        {
        }

        explicit constexpr Mat4(const double* data)
            : content{ { static_cast<float>(data[0]),
                         static_cast<float>(data[1]),
                         static_cast<float>(data[2]),
                         static_cast<float>(data[3]) },
                       { static_cast<float>(data[4]),
                         static_cast<float>(data[5]),
                         static_cast<float>(data[6]),
                         static_cast<float>(data[7]) },
                       { static_cast<float>(data[8]),
                         static_cast<float>(data[9]),
                         static_cast<float>(data[10]),
                         static_cast<float>(data[11]) },
                       { static_cast<float>(data[12]),
                         static_cast<float>(data[13]),
                         static_cast<float>(data[14]),
                         static_cast<float>(data[15]) } }
        {
        }

        constexpr Vec4f& operator[](size_t i)
        {
            assert(i < 4);
            return content[i];
        }

        constexpr const Vec4f& operator[](size_t i) const
        {
            assert(i < 4);
            return content[i];
        }

        constexpr Mat4 operator*(const Mat4& b) const
        {
            return { content[0] * b.content[0].x + content[1] * b.content[0].y + content[2] * b.content[0].z
                         + content[3] * b.content[0].w,
                     content[0] * b.content[1].x + content[1] * b.content[1].y + content[2] * b.content[1].z
                         + content[3] * b.content[1].w,
                     content[0] * b.content[2].x + content[1] * b.content[2].y + content[2] * b.content[2].z
                         + content[3] * b.content[2].w,
                     content[0] * b.content[3].x + content[1] * b.content[3].y + content[2] * b.content[3].z
                         + content[3] * b.content[3].w };
        }

        constexpr Mat4 operator+(const Mat4& b) const
        {
            return { content[0] + b.content[0],
                     content[1] + b.content[1],
                     content[2] + b.content[2],
                     content[3] + b.content[3] };
        }

        constexpr Mat4 operator-(const Mat4& b) const
        {
            return { content[0] - b.content[0],
                     content[1] - b.content[1],
                     content[2] - b.content[2],
                     content[3] - b.content[3] };
        }

        constexpr Mat4 operator-() const
        {
            return { -content[0], -content[1], -content[2], -content[3] };
        }

        constexpr Mat4 operator*(float b) const
        {
            return { content[0] * b, content[1] * b, content[2] * b, content[3] * b };
        }

        constexpr Mat4 operator/(float b) const
        {
            return { content[0] / b, content[1] / b, content[2] / b, content[3] / b };
        }

        friend constexpr Mat4 operator*(float a, const Mat4& b)
        {
            return b * a;
        }

        constexpr Mat4& operator*=(const Mat4& b)
        {
            return *this = *this * b;
        }

        constexpr Mat4& operator+=(const Mat4& b)
        {
            return *this = *this + b;
        }

        constexpr Mat4& operator-=(const Mat4& b)
        {
            return *this = *this - b;
        }

        constexpr Mat4& operator*=(float b)
        {
            return *this = *this * b;
        }

        constexpr Mat4& operator/=(float b)
        {
            return *this = *this / b;
        }

        constexpr bool operator==(const Mat4& b) const
        {
            return content[0] == b.content[0] && content[1] == b.content[1] && content[2] == b.content[2]
                && content[3] == b.content[3];
        }

        constexpr bool operator!=(const Mat4& b) const
        {
            return !(*this == b);
        }

        static constexpr Mat4 Identity()
        {
            return Mat4(1.f);
        }

        constexpr Mat4 GetTranspose() const
        {
            return { { content[0].x, content[1].x, content[2].x, content[3].x },
                     { content[0].y, content[1].y, content[2].y, content[3].y },
                     { content[0].z, content[1].z, content[2].z, content[3].z },
                     { content[0].w, content[1].w, content[2].w, content[3].w } };
        }

        constexpr void Transpose()
        {
            *this = GetTranspose();
        }

        static constexpr Mat4 Transpose(const Mat4& a)
        {
            return a.GetTranspose();
        }

        constexpr float GetDeterminant() const;

        static constexpr float GetDeterminant(const Mat4& a)
        {
            return a.GetDeterminant();
        }

        constexpr Mat4 GetAdjugate() const;

        // false if singular
        bool TryInverse(Mat4& out) const;

        // identity if singular
        Mat4 GetInverseMatrix() const;

        static Mat4 GetInverseMatrix(const Mat4& a)
        {
            return a.GetInverseMatrix();
        }

        void Inverse()
        {
            *this = GetInverseMatrix();
        }

        [[deprecated("Use GetInverseMatrix")]] Mat4 CreateInverseMatrix() const
        {
            return GetInverseMatrix();
        }

        Quat GetRotation() const;
        static Quat GetRotation(const Mat4& a);

        Vec3f GetScale() const
        {
            return { Vec3f(content[0]).Length(), Vec3f(content[1]).Length(), Vec3f(content[2]).Length() };
        }

        static Vec3f GetScale(const Mat4& a)
        {
            return a.GetScale();
        }

        Mat3 ToRotationMatrix() const;
        static Mat3 ToRotationMatrix(const Mat4& a);

        Mat3 GetNormalMatrix() const;

        template<typename U>
        static Mat4 CreateRotationMatrix(const Vec3<U>& rotation);
        static Mat4 CreateRotationMatrix(const Quat& rotation);

        template<typename U>
        static constexpr Mat4 CreateScaleMatrix(const Vec3<U>& scale)
        {
            Mat4 out(1.f);
            out.content[0].x = static_cast<float>(scale.x);
            out.content[1].y = static_cast<float>(scale.y);
            out.content[2].z = static_cast<float>(scale.z);
            return out;
        }

        template<typename U>
        constexpr Vec4<U> operator*(const Vec4<U>& a) const
        {
            return {
                static_cast<U>(content[0].x * a.x + content[1].x * a.y + content[2].x * a.z + content[3].x * a.w),
                static_cast<U>(content[0].y * a.x + content[1].y * a.y + content[2].y * a.z + content[3].y * a.w),
                static_cast<U>(content[0].z * a.x + content[1].z * a.y + content[2].z * a.z + content[3].z * a.w),
                static_cast<U>(content[0].w * a.x + content[1].w * a.y + content[2].w * a.z + content[3].w * a.w)
            };
        }

        template<typename U>
        constexpr Vec3<U> TransformPoint(const Vec3<U>& a) const
        {
            return { static_cast<U>(content[0].x * a.x + content[1].x * a.y + content[2].x * a.z + content[3].x),
                     static_cast<U>(content[0].y * a.x + content[1].y * a.y + content[2].y * a.z + content[3].y),
                     static_cast<U>(content[0].z * a.x + content[1].z * a.y + content[2].z * a.z + content[3].z) };
        }

        template<typename U>
        constexpr Vec3<U> TransformDirection(const Vec3<U>& a) const
        {
            return { static_cast<U>(content[0].x * a.x + content[1].x * a.y + content[2].x * a.z),
                     static_cast<U>(content[0].y * a.x + content[1].y * a.y + content[2].y * a.z),
                     static_cast<U>(content[0].z * a.x + content[1].z * a.y + content[2].z * a.z) };
        }

        template<typename U>
        constexpr Vec3<U> MultiplyPoint3x4(const Vec3<U>& a) const
        {
            return TransformPoint(a);
        }

        template<typename U>
        static constexpr Vec3<U> MultiplyPoint3x4(const Mat4& m, const Vec3<U>& a)
        {
            return m.TransformPoint(a);
        }

        template<typename U>
        [[deprecated("Ignores the translation: use TransformPoint or TransformDirection")]]
        constexpr Vec3<U> operator*(const Vec3<U>& a) const
        {
            return TransformDirection(a);
        }

        // TRS matrices only
        bool TryAffineInverse(Mat4& out) const;

        Mat4 GetAffineInverse() const;

        // OpenGL, depth [-1, 1]
        static Mat4 CreateProjectionMatrix(float fov, float aspect, float near_, float far_);

        // Vulkan / D3D, depth [0, 1]
        static Mat4 CreateProjectionMatrixZO(float fov, float aspect, float near_, float far_);

        // near = 1, far = 0
        static Mat4 CreateProjectionMatrixReversedZ(float fov, float aspect, float near_, float far_);

        static constexpr Mat4 CreateOrthographicMatrix(
            float left, float right, float bottom, float top, float near_, float far_
        );
        static constexpr Mat4 CreateOrthographicMatrixZO(
            float left, float right, float bottom, float top, float near_, float far_
        );
        static constexpr Mat4 CreateOrthographicMatrixReversedZ(
            float left, float right, float bottom, float top, float near_, float far_
        );

        static Vec3f UnProject(const Vec3f& ndc, const Mat4& inverseViewProjection)
        {
            return (inverseViewProjection * Vec4f(ndc, 1.f)).GetHomogenize().ToVector3();
        }

        static Mat4 CreateViewMatrix(const Vec3f& position, const Quat& rotation);
        static Mat4 LookAtRH(const Vec3f& position, const Vec3f& target, const Vec3f& up);
        static Mat4 LookAtLH(const Vec3f& position, const Vec3f& target, const Vec3f& up);

        template<typename U>
        static constexpr Mat4 CreateTranslationMatrix(const Vec3<U>& translation)
        {
            Mat4 out(1.f);
            out.content[3] = translation;
            return out;
        }

        template<typename U>
        static Mat4 CreateTransformMatrix(const Vec3<U>& position, const Vec3<U>& rotation, const Vec3<U>& scale);

        template<typename U>
        static Mat4 CreateTransformMatrix(const Vec3<U>& position, const Quat& rotation, const Vec3<U>& scale);

        void DecomposeTransformMatrix(Vec3f& position, Quat& rotation, Vec3f& scale) const;

        static void DecomposeTransformMatrix(const Mat4& a, Vec3f& position, Quat& rotation, Vec3f& scale)
        {
            a.DecomposeTransformMatrix(position, rotation, scale);
        }

        constexpr Vec3f GetTranslation() const
        {
            return content[3];
        }

        static constexpr Vec3f GetTranslation(const Mat4& a)
        {
            return a.GetTranslation();
        }

        const float* Data() const
        {
            return &content[0].x;
        }

        float* Data()
        {
            return &content[0].x;
        }

        static const float* Data(const Mat4& a)
        {
            return a.Data();
        }

        // in MathsIO.h
        void Print() const;

        static void Print(const Mat4& a)
        {
            a.Print();
        }

        std::string ToString() const;

        static std::string ToString(const Mat4& a)
        {
            return a.ToString();
        }

#ifdef MATH_GLM_EXTENSION
        Mat4(const glm::mat4& m)
        {
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                    content[i][j] = m[i][j];
        }

        glm::mat4 ToGlm() const
        {
            glm::mat4 m;
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                    m[i][j] = content[i][j];
            return m;
        }

        bool operator==(const glm::mat4& b) const
        {
            return ToGlm() == b;
        }
#endif
    };

    constexpr bool AlmostEqual(const Mat3& a, const Mat3& b, float epsilon = 1e-5f)
    {
        return AlmostEqual(a[0], b[0], epsilon) && AlmostEqual(a[1], b[1], epsilon) && AlmostEqual(a[2], b[2], epsilon);
    }

    constexpr bool AlmostEqual(const Mat4& a, const Mat4& b, float epsilon = 1e-5f)
    {
        return AlmostEqual(a[0], b[0], epsilon) && AlmostEqual(a[1], b[1], epsilon) && AlmostEqual(a[2], b[2], epsilon)
            && AlmostEqual(a[3], b[3], epsilon);
    }

    constexpr Mat3::Mat3(const Mat4& m) : content{ m.content[0], m.content[1], m.content[2] } {}

    constexpr Mat4::Mat4(const Mat3& m) : content{ m.content[0], m.content[1], m.content[2], { 0.f, 0.f, 0.f, 1.f } } {}

    constexpr float Mat3::GetDeterminant() const
    {
        return content[0].Dot(content[1].Cross(content[2]));
    }

    constexpr Mat3 Mat3::GetAdjugate() const
    {
        return Mat3(content[1].Cross(content[2]), content[2].Cross(content[0]), content[0].Cross(content[1]))
            .GetTranspose();
    }

    constexpr float Mat4::GetDeterminant() const
    {
        const Vec3f a(content[0]), b(content[1]), c(content[2]), d(content[3]);
        const float x = content[0].w, y = content[1].w, z = content[2].w, w = content[3].w;
        const Vec3f s = a.Cross(b);
        const Vec3f t = c.Cross(d);
        const Vec3f u = a * y - b * x;
        const Vec3f v = c * w - d * z;
        return s.Dot(v) + t.Dot(u);
    }

    constexpr Mat4 Mat4::GetAdjugate() const
    {
        const Vec3f a(content[0]), b(content[1]), c(content[2]), d(content[3]);
        const float x = content[0].w, y = content[1].w, z = content[2].w, w = content[3].w;
        const Vec3f s = a.Cross(b);
        const Vec3f t = c.Cross(d);
        const Vec3f u = a * y - b * x;
        const Vec3f v = c * w - d * z;
        const Vec3f r0 = b.Cross(v) + t * y;
        const Vec3f r1 = v.Cross(a) - t * x;
        const Vec3f r2 = d.Cross(u) + s * w;
        const Vec3f r3 = u.Cross(c) - s * z;
        return { { r0.x, r1.x, r2.x, r3.x },
                 { r0.y, r1.y, r2.y, r3.y },
                 { r0.z, r1.z, r2.z, r3.z },
                 { -b.Dot(t), a.Dot(t), -d.Dot(s), c.Dot(s) } };
    }

    constexpr Mat4 Mat4::CreateOrthographicMatrix(
        float left, float right, float bottom, float top, float near_, float far_
    )
    {
        Mat4 m = CreateOrthographicMatrixZO(left, right, bottom, top, near_, far_);
        m.content[2].z = -2.f / (far_ - near_);
        m.content[3].z = -(far_ + near_) / (far_ - near_);
        return m;
    }

    constexpr Mat4 Mat4::CreateOrthographicMatrixZO(
        float left, float right, float bottom, float top, float near_, float far_
    )
    {
        Mat4 m(1.f);
        m.content[0].x = 2.f / (right - left);
        m.content[1].y = 2.f / (top - bottom);
        m.content[2].z = -1.f / (far_ - near_);
        m.content[3].x = -(right + left) / (right - left);
        m.content[3].y = -(top + bottom) / (top - bottom);
        m.content[3].z = -near_ / (far_ - near_);
        return m;
    }

    constexpr Mat4 Mat4::CreateOrthographicMatrixReversedZ(
        float left, float right, float bottom, float top, float near_, float far_
    )
    {
        return CreateOrthographicMatrixZO(left, right, bottom, top, far_, near_);
    }
}
