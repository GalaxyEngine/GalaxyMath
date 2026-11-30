#pragma once
#include "Mat.h"
#include "Quat.h"

namespace GALAXY::Math
{
    namespace Detail
    {
        inline Quat QuatFromBasis(const Vec3f& x, const Vec3f& y, const Vec3f& z)
        {
            const float trace = x.x + y.y + z.z;
            if (trace > 0.f)
            {
                const float s = 2.f * std::sqrt(trace + 1.f);
                return Quat((y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s, 0.25f * s);
            }
            if (x.x > y.y && x.x > z.z)
            {
                const float s = 2.f * std::sqrt(1.f + x.x - y.y - z.z);
                return Quat(0.25f * s, (y.x + x.y) / s, (z.x + x.z) / s, (y.z - z.y) / s);
            }
            if (y.y > z.z)
            {
                const float s = 2.f * std::sqrt(1.f + y.y - x.x - z.z);
                return Quat((y.x + x.y) / s, 0.25f * s, (z.y + y.z) / s, (z.x - x.z) / s);
            }
            const float s = 2.f * std::sqrt(1.f + z.z - x.x - y.y);
            return Quat((z.x + x.z) / s, (z.y + y.z) / s, 0.25f * s, (x.y - y.x) / s);
        }

        inline Vec3f Orthogonal(const Vec3f& v)
        {
            return v.Cross(std::abs(v.z) < 0.9f ? Vec3f(0, 0, 1) : Vec3f(1, 0, 0)).Normalized();
        }

        // handles negative and zero scales
        inline Vec3f Orthonormalize(Vec3f (&axes)[3])
        {
            Vec3f scale;
            bool valid[3];
            int last = -1, count = 0;
            for (int i = 0; i < 3; i++)
            {
                const float length = axes[i].Length();
                for (int j = 0; j < i; j++)
                {
                    if (valid[j])
                        axes[i] -= axes[j] * axes[i].Dot(axes[j]);
                }
                scale[i] = axes[i].Length();
                valid[i] = scale[i] > 0.f && scale[i] > length * 1e-6f;
                if (valid[i])
                {
                    axes[i] = axes[i] / scale[i];
                    last = i;
                    count++;
                }
            }

            if (count == 0)
            {
                axes[0] = Vec3f(1, 0, 0);
                axes[1] = Vec3f(0, 1, 0);
                axes[2] = Vec3f(0, 0, 1);
                return scale;
            }
            if (count == 1)
            {
                axes[(last + 1) % 3] = Orthogonal(axes[last]);
                axes[(last + 2) % 3] = axes[last].Cross(axes[(last + 1) % 3]);
                return scale;
            }
            if (count == 2)
            {
                const int i = !valid[0] ? 0 : !valid[1] ? 1 : 2;
                axes[i] = axes[(i + 1) % 3].Cross(axes[(i + 2) % 3]);
                return scale;
            }

            if (axes[0].Dot(axes[1].Cross(axes[2])) < 0.f)
            {
                for (int i = 0; i < 3; i++)
                {
                    axes[i] = -axes[i];
                    scale[i] = -scale[i];
                }
            }
            return scale;
        }
    }

    inline bool Mat3::TryInverse(Mat3& out) const
    {
        const float determinant = GetDeterminant();
        if (determinant == 0.f || !std::isfinite(determinant))
            return false;
        out = GetAdjugate() / determinant;
        return true;
    }

    inline Mat3 Mat3::GetInverseMatrix() const
    {
        Mat3 out(1.f);
        TryInverse(out);
        return out;
    }

    inline Quat Mat3::GetRotation() const
    {
        Vec3f axes[3] = { content[0], content[1], content[2] };
        Detail::Orthonormalize(axes);
        return Detail::QuatFromBasis(axes[0], axes[1], axes[2]);
    }

    inline Quat Mat3::GetRotation(const Mat3& a)
    {
        return a.GetRotation();
    }

    inline Mat3 Mat3::ToRotationMatrix() const
    {
        return { Vec3f(content[0]).Normalized(), Vec3f(content[1]).Normalized(), Vec3f(content[2]).Normalized() };
    }

    inline Mat3 Mat3::ToRotationMatrix(const Mat3& a)
    {
        return a.ToRotationMatrix();
    }

    template<typename U>
    inline Mat3 Mat3::CreateRotationMatrix(const Vec3<U>& rotation)
    {
        return rotation.ToQuaternion().ToRotationMatrix3();
    }

    inline Mat3 Mat3::CreateRotationMatrix(const Quat& rotation)
    {
        return rotation.ToRotationMatrix3();
    }

    inline bool Mat4::TryInverse(Mat4& out) const
    {
        const float determinant = GetDeterminant();
        if (determinant == 0.f || !std::isfinite(determinant))
            return false;
        out = GetAdjugate() / determinant;
        return true;
    }

    inline Mat4 Mat4::GetInverseMatrix() const
    {
        Mat4 out(1.f);
        TryInverse(out);
        return out;
    }

    inline Quat Mat4::GetRotation() const
    {
        Vec3f axes[3] = { content[0], content[1], content[2] };
        Detail::Orthonormalize(axes);
        return Detail::QuatFromBasis(axes[0], axes[1], axes[2]);
    }

    inline Quat Mat4::GetRotation(const Mat4& a)
    {
        return a.GetRotation();
    }

    inline Mat3 Mat4::ToRotationMatrix() const
    {
        return { Vec3f(content[0]).Normalized(), Vec3f(content[1]).Normalized(), Vec3f(content[2]).Normalized() };
    }

    inline Mat3 Mat4::ToRotationMatrix(const Mat4& a)
    {
        return a.ToRotationMatrix();
    }

    template<typename U>
    inline Mat4 Mat4::CreateRotationMatrix(const Vec3<U>& rotation)
    {
        return rotation.ToQuaternion().ToRotationMatrix4();
    }

    inline Mat4 Mat4::CreateRotationMatrix(const Quat& rotation)
    {
        return rotation.ToRotationMatrix4();
    }

    inline Mat3 Mat3::GetNormalMatrix() const
    {
        const Mat3 cofactors = GetAdjugate().GetTranspose();
        const float determinant = GetDeterminant();
        return determinant != 0.f && std::isfinite(determinant) ? cofactors / determinant : cofactors;
    }

    inline Mat3 Mat4::GetNormalMatrix() const
    {
        return Mat3(*this).GetNormalMatrix();
    }

    inline bool Mat4::TryAffineInverse(Mat4& out) const
    {
        Mat3 linear;
        if (!Mat3(*this).TryInverse(linear))
            return false;
        const Vec3f translation = -(linear * GetTranslation());
        out = Mat4(linear);
        out.content[3] = Vec4f(translation, 1.f);
        return true;
    }

    inline Mat4 Mat4::GetAffineInverse() const
    {
        Mat4 out(1.f);
        TryAffineInverse(out);
        return out;
    }

    inline Mat4 Mat4::CreateProjectionMatrixZO(float fov, float aspect, float near_, float far_)
    {
        const float tanHalfFov = std::tan(fov * DegToRad * 0.5f);
        Mat4 m;
        m.content[0].x = 1.0f / (aspect * tanHalfFov);
        m.content[1].y = 1.0f / tanHalfFov;
        m.content[2].z = -far_ / (far_ - near_);
        m.content[2].w = -1.0f;
        m.content[3].z = -(far_ * near_) / (far_ - near_);
        return m;
    }

    inline Mat4 Mat4::CreateProjectionMatrix(float fov, float aspect, float near_, float far_)
    {
        Mat4 m = CreateProjectionMatrixZO(fov, aspect, near_, far_);
        m.content[2].z = -(far_ + near_) / (far_ - near_);
        m.content[3].z = -(2.0f * far_ * near_) / (far_ - near_);
        return m;
    }

    inline Mat4 Mat4::CreateProjectionMatrixReversedZ(float fov, float aspect, float near_, float far_)
    {
        return CreateProjectionMatrixZO(fov, aspect, far_, near_);
    }

    inline Mat4 Mat4::CreateViewMatrix(const Vec3f& position, const Quat& rotation)
    {
        return CreateTransformMatrix(position, rotation, Vec3f(1.f)).GetAffineInverse();
    }

    inline Mat4 Mat4::LookAtRH(const Vec3f& position, const Vec3f& target, const Vec3f& up)
    {
        const Vec3f f = (target - position).Normalized();
        const Vec3f s = f.Cross(up).Normalized();
        const Vec3f u = s.Cross(f);
        return { { s.x, u.x, -f.x, 0.f },
                 { s.y, u.y, -f.y, 0.f },
                 { s.z, u.z, -f.z, 0.f },
                 { -s.Dot(position), -u.Dot(position), f.Dot(position), 1.f } };
    }

    inline Mat4 Mat4::LookAtLH(const Vec3f& position, const Vec3f& target, const Vec3f& up)
    {
        const Vec3f f = (target - position).Normalized();
        const Vec3f s = up.Cross(f).Normalized();
        const Vec3f u = f.Cross(s);
        return { { s.x, u.x, f.x, 0.f },
                 { s.y, u.y, f.y, 0.f },
                 { s.z, u.z, f.z, 0.f },
                 { -s.Dot(position), -u.Dot(position), -f.Dot(position), 1.f } };
    }

    template<typename U>
    inline Mat4 Mat4::CreateTransformMatrix(const Vec3<U>& position, const Vec3<U>& rotation, const Vec3<U>& scale)
    {
        return CreateTransformMatrix(position, rotation.ToQuaternion(), scale);
    }

    template<typename U>
    inline Mat4 Mat4::CreateTransformMatrix(const Vec3<U>& position, const Quat& rotation, const Vec3<U>& scale)
    {
        Mat4 m = rotation.ToRotationMatrix4();
        m.content[0] *= scale.x;
        m.content[1] *= scale.y;
        m.content[2] *= scale.z;
        m.content[3] = position;
        return m;
    }

    inline void Mat4::DecomposeTransformMatrix(Vec3f& position, Quat& rotation, Vec3f& scale) const
    {
        const float w = content[3].w != 0.f ? content[3].w : 1.f;

        position = Vec3f(content[3]) / w;

        Vec3f axes[3] = { Vec3f(content[0]) / w, Vec3f(content[1]) / w, Vec3f(content[2]) / w };
        scale = Detail::Orthonormalize(axes);
        rotation = Detail::QuatFromBasis(axes[0], axes[1], axes[2]);
    }
}
