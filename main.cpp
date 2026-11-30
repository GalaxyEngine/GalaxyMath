#include "VTest/VTest.hpp"
#ifdef __APPLE__
#define PCOMPARE(a, b) COMPARE_WITH_PRECISION(a, b, 1e-4f)
#else
#define PCOMPARE(a, b) COMPARE_WITH_PRECISION(a, b, 1e-5f)
#endif

#define MATH_GLM_EXTENSION
#include "MathsIO.h"
using namespace GALAXY::Math;

#include <cassert>
#include <unordered_map>
#include <unordered_set>
#include <glm/gtx/matrix_decompose.hpp>
#include <glm/gtc/matrix_inverse.hpp>


#pragma region Test helpers
static bool Near(float a, float b, float precision = 1e-4f)
{
    return std::abs(a - b) <= precision;
}

static bool Near(const Vec3f& a, const Vec3f& b, float precision = 1e-4f)
{
    return Near(a.x, b.x, precision) && Near(a.y, b.y, precision) && Near(a.z, b.z, precision);
}

static bool Near(const Mat3& a, const Mat3& b, float precision = 1e-4f)
{
    return Near(a[0], b[0], precision) && Near(a[1], b[1], precision) && Near(a[2], b[2], precision);
}

static bool Near(const Mat4& a, const Mat4& b, float precision = 1e-4f)
{
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            if (!Near(a[i][j], b[i][j], precision))
                return false;
    return true;
}

// q and -q are the same rotation
static bool SameRotation(const Quat& a, const Quat& b, float precision = 1e-4f)
{
    return Near(a.Dot(a), 1.f, precision) && Near(b.Dot(b), 1.f, precision) &&
        Near(std::abs(a.Dot(b)), 1.f, precision);
}

template <typename F>
static bool ForEachEuler(F function, bool gimbalLock = true)
{
    for (int x = -180; x <= 180; x += 45)
        for (int y = -90; y <= 90; y += 15)
            for (int z = -180; z <= 180; z += 45)
            {
                if (!gimbalLock && std::abs(y) == 90)
                    continue;
                if (!function(Vec3f((float)x, (float)y, (float)z)))
                    return false;
            }
    return true;
}

template <typename T>
static Vec2d Convert(const Vec2<T>& v) { return v; }

template <typename T>
static Vec3d Convert(const Vec3<T>& v) { return v; }

template <typename T>
static Vec4d Convert(const Vec4<T>& v) { return v; }

static Vec2d Convert(const glm::vec2& v) { return {v.x, v.y}; }
static Vec3d Convert(const glm::vec3& v) { return {v.x, v.y, v.z}; }
static Vec4d Convert(const glm::vec4& v) { return {v.x, v.y, v.z, v.w}; }
static Quat Convert(const Quat& q) { return q; }
static Quat Convert(const glm::quat& q) { return {q.x, q.y, q.z, q.w}; }
static Mat3 Convert(const Mat3& m) { return m; }
static Mat3 Convert(const glm::mat3& m) { return m; }
static Mat4 Convert(const Mat4& m) { return m; }
static Mat4 Convert(const glm::mat4& m) { return m; }

template <typename A, typename B>
static bool Same(const A& a, const B& b)
{
    if constexpr (std::is_integral_v<A> || std::is_same_v<A, std::string>)
        return a == b;
    else if constexpr (std::is_arithmetic_v<A>)
        return AlmostEqual<double>(a, b);
    else
        return AlmostEqual(Convert(a), Convert(b));
}
#pragma endregion

VTEST(MATH_TEST)
{
#pragma region Vector 2 Tests
    NAMESPACE(Vector_2)
    {
        TEST(Constructors)
        {
            constexpr Vec2f v1 = Vec2f(1.f);
            REQUIRE(Same(Vec2f(), Vec2f(0, 0)));
            REQUIRE(Same(v1, Vec2d(1, 1)));
            REQUIRE(Same(Vec2f(Vec3f(3.5f, 6.6f, 1.2f)), Vec2d(3.5, 6.6)));
            REQUIRE(Same(Vec2f("2.5, 1.33"), Vec2d(2.5, 1.33)));
        }
        TEST(Comparison Operators)
        {
            REQUIRE(Vec2i(3, 6) != Vec2f(Vec3f(3.5f, 6.6f, 1.2f)));
            REQUIRE(Vec2f(3, 6) != Vec2d(3.5f, 6.6f));
            REQUIRE(Vec2f(3, 6) != Vec3d(3.5f, 6.6f, 1.2f));
        }
        TEST(Arithmetic Operators)
        {
            REQUIRE(Same(Vec2d(2, 2) + Vec2f(1), Vec2i(3)));
            REQUIRE(Same(Vec2i(2, 2) - Vec2f(1), Vec2d(1)));
            REQUIRE(Same(-Vec2i(2, 2), Vec2d(-2, -2)));
            REQUIRE(Same(Vec2i(2, 2) * 4, Vec2d(8)));
            REQUIRE(Same(Vec2i(2, 2) * Vec2f(1, 2), Vec2d(2, 4)));
            REQUIRE(Same(Vec2i(2.5, 3) / 3, Vec2d(0, 1)));
            REQUIRE(Same(Vec2f(2.5, 3) * 3.1415, 3.1415 * Vec2f(2.5, 3)));
        }
        TEST(Assignement Operators)
        {
            Vec2f value = Vec2f(2.5f, 1.33f);
            REQUIRE(Same(value, Vec2f(2.5f, 1.33f)));
            value += Vec2f(1.1f, 6.3f);
            REQUIRE(Same(value, Vec2f(3.6f, 7.63f)));
            value -= Vec2d(5.3f, 4.7f);
            REQUIRE(Same(value, Vec2f(-1.7f, 2.93f)));
            value *= 5.f;
            REQUIRE(Same(value, Vec2f(-8.5f, 14.65f)));
            value *= Vec2f(-2, 3);
            REQUIRE(Same(value, Vec2f(17.f, 43.95f)));
            value /= 2;
            REQUIRE(Same(value, Vec2f(8.5f, 21.975f)));
        }
        TEST(Subscript Operators)
        {
            constexpr Vec2i value(1.f, 3.95f);
            Vec2i value2 = value;

            COMPARE(value[0], 1);
            COMPARE(value[1], 3.0f);

            value2[1] = 5;
            COMPARE(value2[1], 5);
        }
        TEST(Methods)
        {
            constexpr Vec2f value(1.54f, 2.321f);
            constexpr Vec2f value2(98.54f, 12.321f);
            constexpr Vec2f manualOrthoResult(-value.y, value.x);
            const float* data = value.Data();

            COMPARE(value.LengthSquared(), glm::length2(value.ToGlm()));
            COMPARE(value.Length(), glm::length(value.ToGlm()));
            COMPARE(value.Dot(value2), glm::dot(value.ToGlm(), value2.ToGlm()));
            REQUIRE(Same(value.Cross(value2), value.x * value2.y - value.y * value2.x));
            REQUIRE(Same(value.Ortho(), manualOrthoResult));
            REQUIRE(Same(value.Normalized(), glm::normalize(value.ToGlm())));
            REQUIRE(Same(value.ToString(2), std::string("1.54, 2.32")));
            REQUIRE(Same(value.ToVec2i(), Vec2i(1, 2)));
            REQUIRE(Same(Vec2i(1, 2).ToVec2f(), Vec2f(1.f, 2.f)));
            COMPARE(data[0], 1.54f);
            COMPARE(data[1], 2.321f);
        }
    }
#pragma endregion

#pragma region Vector 3 Tests
    NAMESPACE(Vector_3)
    {
        TEST(Constructors)
        {
            constexpr Vec3f v1 = Vec3f(1.f);
            REQUIRE(Same(v1, Vec3d(1, 1, 1)));
            REQUIRE(Same(Vec3f(Vec2d(3.5f, 6.6f), 0.1f), Vec3d(3.5, 6.6, 0.1)));
            REQUIRE(Same(Vec3f("2.5, 1.33, 6.75"), Vec3d(2.5, 1.33, 6.75)));
            REQUIRE(Same(Vec3i("2, 1, 6"), Vec3d(2, 1, 6)));
            REQUIRE(Same(Vec3i(Vec4d(2.5, 6.9, 1.1, 1.0)), Vec3d(2, 6, 1)));
        }
        TEST(Comparison Operators)
        {
            REQUIRE(Vec3i(3, 6, 1) != Vec3f(3.5f, 6.6f, 1.2f));
            REQUIRE(Same(Vec3d(3, 6, 1), Vec3i(3.5f, 6.6f, 1.2f)));
            REQUIRE(Vec3i(3, 6, 1) != Vec3d(4.5f, 6.6f, 1.2f));
        }
        TEST(Arithmetic Operators)
        {
            REQUIRE(Same(Vec3d(2, 2, 2) + Vec3f(1), Vec3i(3)));
            REQUIRE(Same(Vec3i(2, 2, 2) - Vec3f(1, 1, 1), Vec3d(1)));
            REQUIRE(Same(-Vec3i(2, 2, 2), Vec3d(-2, -2, -2)));
            REQUIRE(Same(Vec3i(2, 2, 2) * 4, Vec3d(8)));
            REQUIRE(Same(Vec3i(2, 2, 2) * Vec3f(1, 2, 5), Vec3d(2, 4, 10)));
            REQUIRE(Same(Vec3i(2.5, 3, 9.0) / 3, Vec3d(0, 1, 3)));
            REQUIRE(Same(Vec3f(2.5, 3, 9.0) * 3.1415, 3.1415 * Vec3f(2.5, 3, 9.0)));
        }
        TEST(Assignement Operators)
        {
            Vec3f value = Vec3f(2.5f, 1.33f, 2.5f);
            REQUIRE(Same(value, Vec3f(2.5f, 1.33f, 2.5f)));
            value += Vec3d(1.1f, 6.3f, 5.6f);
            REQUIRE(Same(value, Vec3f(3.6f, 7.63f, 8.1f)));
            value -= Vec3f(5.3f, 4.7f, 3.6f);
            REQUIRE(Same(value, Vec3f(-1.7f, 2.93f, 4.5f)));
            value *= 5.f;
            REQUIRE(Same(value, Vec3f(-8.5f, 14.65f, 22.5f)));
            value *= Vec3f(-2, 3, 4);
            REQUIRE(Same(value, Vec3f(17, 43.95f, 90.0)));
            value /= 2;
            REQUIRE(Same(value, Vec3f(8.5, 21.975, 45)));
        }
        TEST(Subscript Operators)
        {
            constexpr Vec3i value(1.f, 3.95f, -50);
            Vec3i value2 = value;
            COMPARE(value[0], 1);
            COMPARE(value[1], 3.00f);
            COMPARE(value[2], -50);

            value2[1] = 5;
            COMPARE(value2[1], 5);
        }
        TEST(Methods)
        {
            constexpr Vec3f value(1.54f, 2.321f, 23.478f);
            constexpr Vec3f value2(98.54f, 12.321f, 37.89f);
            const Vec3 lerpGLM(
                glm::mix(value.x, value2.x, glm::clamp(0.5f, 0.0f, 1.0f)),
                glm::mix(value.y, value2.y, glm::clamp(0.5f, 0.0f, 1.0f)),
                glm::mix(value.z, value2.z, glm::clamp(0.5f, 0.0f, 1.0f))
            );
            constexpr Vec3f angle(147.5, 34.25f, 144.0f);
            constexpr Vec3f radAngle = angle * DegToRad;

            COMPARE(value.LengthSquared(), glm::length2(value.ToGlm()));
            COMPARE(value.Length(), glm::length(value.ToGlm()));
            COMPARE(value.Dot(value2), glm::dot(value.ToGlm(), value2.ToGlm()));
            REQUIRE(Same(value.Cross(value2), glm::cross(value.ToGlm(), value2.ToGlm())));
            REQUIRE(Same(Vec3f::Cross(value, value2), glm::cross(value.ToGlm(), value2.ToGlm())));
            REQUIRE(Same(value.Normalized(), glm::normalize(value.ToGlm())));
            COMPARE(value.Distance(value2), glm::distance(value.ToGlm(), value2.ToGlm()));
            REQUIRE(Same(value.Lerp(value2, 0.5f), lerpGLM));
            REQUIRE(Same(angle.ToQuaternion(), glm::quat(radAngle.ToGlm())));
            REQUIRE(Same(value.ToString(5), std::string("1.54000, 2.32100, 23.47800")));
        }
    }
#pragma endregion

#pragma region Vector 4 Tests
    NAMESPACE(Vector_4)
    {
        TEST(Constructors)
        {
            constexpr Vec4f v1 = Vec4f(1.f);
            REQUIRE(Same(v1, Vec4d(1, 1, 1, 1)));
            REQUIRE(Same(Vec4f(Vec3d(3.5f, 6.6f, 7.5), 0.1f), Vec4d(3.5, 6.6, 7.5, 0.1f)));
            REQUIRE(Same(Vec4f("2.5, 1.33, 6.75, 2.32"), Vec4d(2.5, 1.33, 6.75, 2.32)));
            REQUIRE(Same(Vec4i("2, 1, 6, 5"), Vec4d(2, 1, 6, 5)));
            REQUIRE(Same(Vec4i(Vec2d(2.5, 6.9), 1.f, 0.5f), Vec4d(2, 6, 1, 0)));
            REQUIRE(Same(Vec4i(Vec3d(2.5, 6.9, 4.5f), 0.5f), Vec4d(2, 6, 4, 0)));
            REQUIRE(Same(Vec4i(Vec3d(2.5, 6.9, 7.7)), Vec4d(2, 6, 7, 0)));
        }
        TEST(Comparison Operators)
        {
            REQUIRE(Vec4i(3, 6, 1, 5) != Vec4f(3.5f, 6.6f, 1.2f, 5.6f));
            REQUIRE(Same(Vec4d(3, 6, 1, 5), Vec4i(3.5f, 6.6f, 1.2f, 5.6f)));
            REQUIRE(Vec4i(3, 6, 1, 5) != Vec4d(4.5f, 6.6f, 1.2f, 5.6f));
        }
        TEST(Arithmetic Operators)
        {
            REQUIRE(Same(Vec4d(2, 2, 2, 2) + Vec4f(1), Vec4i(3)));
            REQUIRE(Same(Vec4i(2, 2, 2, 2) - Vec4f(1, 1, 1, 1), Vec4d(1)));
            REQUIRE(Same(-Vec4i(2, 2, 2, 2), Vec4d(-2, -2, -2, -2)));
            REQUIRE(Same(Vec4i(2, 2, 2, 2) * 4, Vec4d(8)));
            REQUIRE(Same(Vec4i(2, 2, 2, 2) * Vec4f(1, 2, 5, 3), Vec4d(2, 4, 10, 6)));
            REQUIRE(Same(Vec4i(2.5, 3, 9.0, 6.6) / 3, Vec4d(0, 1, 3, 2)));
            REQUIRE(Same(Vec4f(2.5, 3, 9.0, 11.2) * 3.1415, 3.1415 * Vec4f(2.5, 3, 9.0, 11.2)));
        }
        TEST(Assignement Operators)
        {
            Vec4f value = Vec4f(2.5f, 1.33f, 2.5f, 1.33f);
            REQUIRE(Same(value, Vec4f(2.5f, 1.33f, 2.5f, 1.33f)));
            value += Vec4d(1.1f, 6.3f, 5.6f, 9.2f);
            REQUIRE(Same(value, Vec4f(3.6f, 7.63f, 8.1f, 10.53f)));
            value -= Vec4f(5.3f, 4.7f, 3.6f, 1.1f);
            REQUIRE(Same(value, Vec4f(-1.7f, 2.93f, 4.5f, 9.43f)));
            value *= 5.f;
            REQUIRE(Same(value, Vec4f(-8.5f, 14.65f, 22.5f, 47.15f)));
            value *= Vec4f(-2, 3, 4, 0.2f);
            REQUIRE(Same(value, Vec4f(17, 43.95f, 90.0, 9.43f)));
            value /= 2;
            REQUIRE(Same(value, Vec4f(8.5, 21.975, 45, 4.715)));
        }
        TEST(Subscript Operators)
        {
            constexpr Vec4i value(1.f, 3.95f, -50, 2.5f);
            Vec4i value2 = value;
            COMPARE(value[0], 1);
            COMPARE(value[1], 3.00f);
            COMPARE(value[2], -50);
            COMPARE(value[3], 2.00f);

            value2[0] = 2;
            COMPARE(value2[0], 2);
        }
        TEST(Methods)
        {
            constexpr Vec4f value(1.54f, 2.32f, 23.47f, 3.62f);
            constexpr Vec4f value2(98.54f, 12.32f, 37.89f, 3.57f);
            const std::string stringValue = value.ToString(4);
            COMPARE(value.LengthSquared(), glm::length2(value.ToGlm()));
            COMPARE(value.Length(), glm::length(value.ToGlm()));
            COMPARE(value.Dot(value2), glm::dot(value.ToGlm(), value2.ToGlm()));
            PCOMPARE(value.Distance(value2), glm::distance(value.ToGlm(), value2.ToGlm()));
            REQUIRE(Same(value.GetHomogenize(), Vec4f(Vec3f(value) / value.w, 1.f)));
            REQUIRE(Same(value.Normalized(), glm::normalize(value.ToGlm())));
            REQUIRE(Same(value.ToVector3(), Vec3f(value)));
            REQUIRE(Same(stringValue, std::string("1.5400, 2.3200, 23.4700, 3.6200")));
        }
    }
#pragma endregion

#pragma region Quaternion Tests
    NAMESPACE(Quaternion)
    {
        TEST(Constructors)
        {
            constexpr Quat quat = Quat(1);
            REQUIRE(Same(Quat(), Quat(0, 0, 0, 1)));
            REQUIRE(Same(quat, Quat(1, 1, 1, 1)));
            REQUIRE(Same(Quat(1, 2, 3), Quat(1, 2, 3, 1)));
            REQUIRE(Same(Quat("1, 2, 3, 1"), Quat(1, 2, 3, 1)));
            REQUIRE(Same(Quat(Vec3f(1, 2, 3)), Quat(1, 2, 3, 1)));
            REQUIRE(Same(Quat(Vec4f(1, 2, 3, 1)), Quat(1, 2, 3, 1)));
        }
        TEST(Comparison Operators)
        {
            REQUIRE(Quat(0) != Quat(0, 0, 0, 1));
        }
        TEST(Arithmetic Operators)
        {
            constexpr Quat quat1 = Quat(1, 2, 3, 4);
            constexpr Quat quat2 = Quat(5, 6, 7, 8);
            constexpr Vec3f vectorValue = Vec3f(2.56f, 453.14f, 573.3f);

            REQUIRE(Same(quat1 + quat2, quat1.ToGlm() + quat2.ToGlm()));

            REQUIRE(Same(quat1 - quat2, quat1.ToGlm() - quat2.ToGlm()));

            REQUIRE(Same(quat1 * quat2, quat1.ToGlm() * quat2.ToGlm()));
            REQUIRE(Same(quat1 * 5, Quat(5, 10, 15, 20)));
            REQUIRE(Same(quat1 * vectorValue, quat1.ToGlm() * vectorValue.ToGlm()));
        }
        TEST(Subscript Operators)
        {
            constexpr Quat value(1.f, 3.95f, -50, 2.5f);
            Quat value2 = value;
            COMPARE(value[0], 1);
            COMPARE(value[1], 3.95f);
            COMPARE(value[2], -50);
            COMPARE(value[3], 2.50f);

            value2[0] = 2;
            COMPARE(value2[0], 2);
        }
        TEST(Assignement Operators)
        {
            Quat quat1 = Quat(1, 2, 3, 4);
            Quat quat2 = Quat(5, 6, 7, 8);
            const glm::quat glmQuat = quat1.ToGlm() * 5.f * quat2.ToGlm();
            constexpr Vec3f vectorValue = Vec3f(2.56f, 453.14f, 573.3f);

            quat1 *= 5;
            REQUIRE(Same(quat1, Quat(5, 10, 15, 20)));

            quat1 *= quat2;
            REQUIRE(Same(quat1, glmQuat));
            REQUIRE(Same(quat1 * vectorValue, quat1.ToGlm() * vectorValue.ToGlm()));
        }
        TEST(Methods)
        {
            constexpr float angle = 36.32f;
            constexpr Vec3f axis(0, 1, 0);
            constexpr Vec3f euler(32.5f, -63.21f, 17.93f);
            const Quat eulerQuat = Quat::FromEuler(euler);
            constexpr Quat quat1 = Quat(1, 2, 3, 4);
            constexpr Quat quat2 = Quat(5, 6, 7, 8);
            const glm::quat glmEulerQuat = glm::quat(DegToRad * euler.ToGlm());

            REQUIRE(Same(Quat::Identity(), Quat(0, 0, 0, 1)));
            REQUIRE(Same(Quat::AngleAxis(angle, axis), glm::angleAxis(angle * DegToRad, axis.ToGlm())));

            REQUIRE(Same(eulerQuat, glmEulerQuat));
            REQUIRE(Same(eulerQuat.ToRotationMatrix4(), glm::mat4_cast(glmEulerQuat)));
            REQUIRE(Same(eulerQuat.ToRotationMatrix3(), glm::mat3_cast(glmEulerQuat)));
            REQUIRE(Same(Quat::LookRotation(Vec3f::Forward(), Vec3f::Up()), Quat::Identity()));
            REQUIRE(Same(Quat::SLerp(quat1, quat2, 0.5f), glm::mix(quat1.ToGlm(), quat2.ToGlm(), 0.5f)));
            REQUIRE(Same(quat1.GetInverse(), glm::inverse(quat1.ToGlm())));
            REQUIRE(Same(quat1.Normalized(), glm::normalize(quat1.ToGlm())));
            REQUIRE(Same(quat1.GetConjugate(), glm::conjugate(quat1.ToGlm())));
            COMPARE(quat1.Dot(quat2), glm::dot(quat1.ToGlm(), quat2.ToGlm()));
            // REQUIRE(Same(eulerQuat.ToEuler(), glm::eulerAngles(glmEulerQuat) * RadToDeg));
            REQUIRE(Near(eulerQuat.ToEuler().x, euler.x));
            REQUIRE(Near(eulerQuat.ToEuler().y, euler.y));
            REQUIRE(Near(eulerQuat.ToEuler().z, euler.z));

            REQUIRE(Same(quat1.ToString(), std::string("1.000000, 2.000000, 3.000000, 4.000000")));
        }
    }
#pragma endregion

#pragma region Matrix 4 Tests

    NAMESPACE(Matrix_4)
    {
        float values[16] = {
            2.5f, 10.35f, 147.3f, 10.35f,
            5.6f, 72.36f, 69.69f, 5.75f,
            78.f, 14.f, 3.25f, 10.5f,
            7.8f, 32.6f, 71.f, 6.78f
        };
        Mat4 matrix = Mat4(values);

        constexpr Mat4 matrix2 = Mat4(
            Vec4f(1.2f, 5.8f, 3.4f, 9.1f),
            Vec4f(6.3f, 2.7f, 8.9f, 4.5f),
            Vec4f(7.2f, 3.1f, 5.6f, 2.8f),
            Vec4f(9.4f, 4.7f, 1.8f, 6.2f)
        );

        TEST(Constructors)
        {
            REQUIRE(Same(Mat4(1), Mat4::Identity()));
            REQUIRE(Same(Mat4::Identity(), glm::mat4(1)));
        }

        TEST(ComparisonOperators)
        {
            auto glmMatrix = glm::mat4(
                values[0], values[1], values[2], values[3],
                values[4], values[5], values[6], values[7],
                values[8], values[9], values[10], values[11],
                values[12], values[13], values[14], values[15]
            );

            REQUIRE(matrix != matrix2);
            REQUIRE(Same(matrix, Mat4(values)));
            REQUIRE(Same(matrix.ToGlm(), glmMatrix));
            REQUIRE(Same(matrix, matrix.ToGlm()));
        }

        TEST(ArithmeticOperators)
        {
            Mat4 multiply = matrix * matrix2;
            glm::mat4 glmMultiply = matrix.ToGlm() * matrix2.ToGlm();
            REQUIRE(Same(multiply, glmMultiply));

            Vec4f vec4Value(5, 6, 3.2f, 14.f);
            REQUIRE(Same(matrix * vec4Value, matrix.ToGlm() * vec4Value.ToGlm()));

            vec4Value.w = 0;
            REQUIRE(Same(Vec3f(matrix * vec4Value), matrix.TransformDirection(Vec3f(vec4Value))));

            REQUIRE(Same(matrix + matrix2, matrix.ToGlm() + matrix2.ToGlm()));
        }

        TEST(TransformationMethods)
        {
            Vec3f translation(1, 2, 3);
            Mat4 translationMatrix = Mat4::CreateTranslationMatrix(translation);
            glm::mat4 glmTranslationMatrix = glm::translate(glm::mat4(1), translation.ToGlm());
            REQUIRE(Same(translationMatrix, glmTranslationMatrix));

            Vec3f euler(32.5f, -63.21f, 17.93f);
            Mat4 rotationMatrix = Mat4::CreateRotationMatrix(euler);
            glm::mat4 glmRotationMatrix =
                glm::eulerAngleZYX(DegToRad * euler.z, DegToRad * euler.y, DegToRad * euler.x);
            REQUIRE(Same(rotationMatrix, glmRotationMatrix));

            Quat eulerQuat = euler.ToQuaternion();
            Mat4 quatRotationMatrix = Mat4::CreateRotationMatrix(eulerQuat);
            glm::mat4 glmQuatRotationMatrix = glm::mat4(eulerQuat.ToGlm());
            REQUIRE(Same(quatRotationMatrix, glmQuatRotationMatrix));

            Vec3f scale(1, 2, 3);
            Mat4 scaleMatrix = Mat4::CreateScaleMatrix(scale);
            glm::mat4 glmScaleMatrix = glm::scale(glm::mat4(1), scale.ToGlm());
            REQUIRE(Same(scaleMatrix, glmScaleMatrix));

            Mat4 transformMatrix = Mat4::CreateTransformMatrix(translation, euler, scale);
            glm::mat4 glmTransformMatrix = glmTranslationMatrix * glmRotationMatrix * glmScaleMatrix;
            REQUIRE(Same(transformMatrix, glmTransformMatrix));

            Mat4 transformQuatMatrix = Mat4::CreateTransformMatrix(translation, eulerQuat, scale);
            glm::mat4 glmTransformQuatMatrix = glmTranslationMatrix * glmQuatRotationMatrix * glmScaleMatrix;
            REQUIRE(Same(transformQuatMatrix, glmTransformQuatMatrix));

            glm::vec3 glmGetTranslation, glmGetScale, glmSkew;
            glm::quat glmGetRotation;
            glm::vec4 glmPerspective;
            Vec3f getTranslation;
            Quat getRotation;
            Vec3f getScale;

            transformMatrix.DecomposeTransformMatrix(getTranslation, getRotation, getScale);

            bool decomposeSuccess = glm::decompose(
                glmTransformMatrix, glmGetScale, glmGetRotation, glmGetTranslation, glmSkew, glmPerspective
            );
            assert(decomposeSuccess);

            REQUIRE(Same(getTranslation, glmGetTranslation));
            REQUIRE(Same(getRotation, glmGetRotation));
            REQUIRE(Same(getScale, glmGetScale));


            getTranslation = transformMatrix.GetTranslation();
            REQUIRE(Same(getTranslation, glmGetTranslation));

            for (int i = 0; i < 3; i++)
                scale[i] = glm::length(glm::vec3(glmTransformMatrix[i]));
            const glm::mat3 rotMtx(
                glm::vec3(glmTransformMatrix[0]) / scale[0],
                glm::vec3(glmTransformMatrix[1]) / scale[1],
                glm::vec3(glmTransformMatrix[2]) / scale[2]
            );
            glm::quat glmGetRotation2 = glm::quat_cast(rotMtx);
            glm::vec3 eulerGetRotation2 = glm::eulerAngles(glmGetRotation2) * RadToDeg;
            glm::vec3 eulerGetRotation = glm::eulerAngles(glmGetRotation) * RadToDeg;
            // REQUIRE(Same(eulerGetRotation, eulerGetRotation2));
            PCOMPARE(eulerGetRotation.x, eulerGetRotation2.x);
            PCOMPARE(eulerGetRotation.y, eulerGetRotation2.y);
            PCOMPARE(eulerGetRotation.z, eulerGetRotation2.z);

            getRotation = transformMatrix.GetRotation();
            REQUIRE(Same(getRotation, glmGetRotation));

            getScale = transformMatrix.GetScale();
            REQUIRE(Same(getScale, glmGetScale));

            Mat4 projectionMatrix = Mat4::CreateProjectionMatrix(90.f, 4.f / 3.f, 0.01f, 1000.f);
            glm::mat4 glmProjectMatrix = glm::perspective(DegToRad * 90.f, 4.f / 3.f, 0.01f, 1000.f);
            REQUIRE(Same(projectionMatrix, glmProjectMatrix));

            Mat4 viewMatrix = Mat4::CreateViewMatrix(translation, euler.ToQuaternion());
            glm::mat4 glmViewMatrix = glm::translate(glm::mat4(1), translation.ToGlm()) *
                glm::mat4_cast(euler.ToQuaternion().ToGlm());
            glmViewMatrix = glm::inverse(glmViewMatrix);
            REQUIRE(Same(viewMatrix, glmViewMatrix));

            {
                Vec3f target = Vec3f::Zero();
                Vec3f pos(2, 2, 2);
                Vec3f up(0, 1, 0);
                REQUIRE(Same(Mat4::LookAtRH(pos, target, up), glm::lookAtRH(pos.ToGlm(), target.ToGlm(), up.ToGlm())));
                REQUIRE(Same(Mat4::LookAtLH(pos, target, up), glm::lookAtLH(pos.ToGlm(), target.ToGlm(), up.ToGlm())));
            }

            glm::mat4 glmOrtho = glm::ortho(-10.f, 10.f, -10.f, 10.f, 0.01f, 1000.f);
            Mat4 ortho = Mat4::CreateOrthographicMatrix(-10.f, 10.f, -10.f, 10.f, 0.01f, 1000.f);
            REQUIRE(Same(ortho, glmOrtho));

            Mat4 inverse = transformMatrix.GetInverseMatrix();
            glm::mat4 glmInverse = glm::inverse(glmTransformMatrix);
            REQUIRE(Same(inverse, glmInverse));

            Mat4 transpose = transformMatrix.GetTranspose();
            glm::mat4 glmTranspose = glm::transpose(glmTransformMatrix);
            REQUIRE(Same(transpose, glmTranspose));

            float determinant = transformMatrix.GetDeterminant();
            float glmDeterminant = glm::determinant(glmTransformMatrix);
            PCOMPARE(determinant, glmDeterminant);

            Vec3f point(1, 2, 3);
            Vec3f result = matrix.MultiplyPoint3x4(point);
            glm::vec3 glmResult = glm::vec3(matrix.ToGlm() * glm::vec4(point.ToGlm(), 1.0f));
            REQUIRE(Same(result, glmResult));
        }

        TEST(SubscriptOperators)
        {
            COMPARE(matrix2[0][1], 5.8f);
            COMPARE(matrix2[1][0], 6.3f);
            REQUIRE(Same(matrix2[0], Vec4f(1.2f, 5.8f, 3.4f, 9.1f)));
            REQUIRE(Same(matrix2[1], Vec4f(6.3f, 2.7f, 8.9f, 4.5f)));
            REQUIRE(Same(matrix2[2], Vec4f(7.2f, 3.1f, 5.6f, 2.8f)));
            REQUIRE(Same(matrix2[3], Vec4f(9.4f, 4.7f, 1.8f, 6.2f)));

            matrix[1] = Vec4f(1, 2, 3, 4);
            REQUIRE(Same(matrix[1], Vec4f(1, 2, 3, 4)));
        }
    }
#pragma endregion

#pragma region Matrix 3 Tests

    NAMESPACE(Matrix_3)
    {
        float values[9] = {
            10.35f, 147.3f, 10.35f,
            5.6f, 69.69f, 3.25f,
            10.5f, 7.8f, 71.f
        };
        Mat3 matrix = Mat3(values);

        constexpr Mat3 matrix2 = Mat3(
            Vec3f(5.8f, 3.4f, 9.1f),
            Vec3f(6.3f, 8.9f, 4.5f),
            Vec3f(9.4f, 4.7f, 1.8f)
        );

        TEST(Constructors)
        {
            REQUIRE(Same(Mat3(1), Mat3::Identity()));
            REQUIRE(Same(Mat3::Identity(), glm::mat3(1)));

            Mat4 tmp = matrix;
            Mat3 tmp2 = tmp;
            REQUIRE(Same(matrix, tmp2));
        }

        TEST(ComparisonOperators)
        {
            auto glmMatrix = glm::mat3(
                values[0], values[1], values[2],
                values[3], values[4], values[5],
                values[6], values[7], values[8]
            );

            REQUIRE(matrix != matrix2);
            REQUIRE(Same(matrix, Mat3(values)));
            REQUIRE(Same(matrix.ToGlm(), glmMatrix));
            REQUIRE(Same(matrix, matrix.ToGlm()));
        }

        TEST(ArithmeticOperators)
        {
            Mat3 multiply = matrix * matrix2;
            glm::mat3 glmMultiply = matrix.ToGlm() * matrix2.ToGlm();
            REQUIRE(Same(multiply, glmMultiply));

            Vec3f vec3Value(5, 6, 14.f);
            REQUIRE(Same(matrix * vec3Value, matrix.ToGlm() * vec3Value.ToGlm()));

            REQUIRE(Same(matrix + matrix2, matrix.ToGlm() + matrix2.ToGlm()));
        }

        TEST(TransformationMethods)
        {
            Vec3f euler(32.5f, -63.21f, 17.93f);
            Mat3 rotationMatrix = Mat3::CreateRotationMatrix(euler);
            glm::mat3 glmRotationMatrix = glm::eulerAngleZYX(
                DegToRad * euler.z, DegToRad * euler.y, DegToRad * euler.x
            );
            REQUIRE(Same(rotationMatrix, glmRotationMatrix));

            Quat eulerQuat = euler.ToQuaternion();
            Mat3 quatRotationMatrix = Mat3::CreateRotationMatrix(eulerQuat);
            glm::mat3 glmQuatRotationMatrix = glm::mat3(eulerQuat.ToGlm());
            REQUIRE(Same(quatRotationMatrix, glmQuatRotationMatrix));

            Vec3f scale(1, 2, 3);
            Mat3 scaleMatrix = Mat3::CreateScaleMatrix(scale);
            glm::mat3 glmIdentity = glm::mat3(1);
            glm::mat3 glmScaleMatrix;
            glmScaleMatrix[0] = glmIdentity[0] * scale[0];
            glmScaleMatrix[1] = glmIdentity[1] * scale[1];
            glmScaleMatrix[2] = glmIdentity[2] * scale[2];
            REQUIRE(Same(scaleMatrix, glmScaleMatrix));

            Mat3 transformMatrix = Mat3::CreateTransformMatrix(euler, scale);
            glm::mat3 glmTransformMatrix = glmRotationMatrix * glmScaleMatrix;
            REQUIRE(Same(transformMatrix, glmTransformMatrix));

            Mat3 transformQuatMatrix = Mat3::CreateTransformMatrix(eulerQuat, scale);
            glm::mat3 glmTransformQuatMatrix = glmQuatRotationMatrix * glmScaleMatrix;
            REQUIRE(Same(transformQuatMatrix, glmTransformQuatMatrix));

            glm::quat glmGetRotation = glm::quat(glmRotationMatrix);
            Quat getRotation = transformMatrix.ToRotationMatrix().GetRotation();
            REQUIRE(Same(getRotation, glmGetRotation));

            Vec3f getScale = transformMatrix.GetScale();
            glm::vec3 glmGetScale = glm::vec3(
                glm::length(glmTransformMatrix[0]),
                glm::length(glmTransformMatrix[1]),
                glm::length(glmTransformMatrix[2])
            );
            REQUIRE(Same(getScale, glmGetScale));

            Mat3 inverse = transformMatrix.GetInverseMatrix();
            glm::mat3 glmInverse = glm::inverse(glmTransformMatrix);
            REQUIRE(Same(inverse, glmInverse));

            Mat3 transpose = transformMatrix.GetTranspose();
            glm::mat3 glmTranspose = glm::transpose(glmTransformMatrix);
            REQUIRE(Same(transpose, glmTranspose));

            float determinant = transformMatrix.GetDeterminant();
            float glmDeterminant = glm::determinant(glmTransformMatrix);
            PCOMPARE(determinant, glmDeterminant);
        }

        TEST(SubscriptOperators)
        {
            COMPARE(matrix2[0][1], 3.4f);
            COMPARE(matrix2[1][0], 6.3f);
            REQUIRE(Same(matrix2[0], Vec3f(5.8f, 3.4f, 9.1f)));
            REQUIRE(Same(matrix2[1], Vec3f(6.3f, 8.9f, 4.5f)));
            REQUIRE(Same(matrix2[2], Vec3f(9.4f, 4.7f, 1.8f)));

            matrix[1] = Vec3f(1, 2, 3);
            REQUIRE(Same(matrix[1], Vec3f(1, 2, 3)));
        }
    }
#pragma endregion

#pragma region Hash Tests
    NAMESPACE(Hash)
    {
        TEST(Vec2_Hash)
        {
            std::hash<Vec2f> hasher;

            REQUIRE(Same(hasher(Vec2f(1.f, 2.f)), hasher(Vec2f(1.f, 2.f))));

            REQUIRE(hasher(Vec2f(1.f, 2.f)) != hasher(Vec2f(2.f, 1.f)));
            REQUIRE(hasher(Vec2f(1.f, 2.f)) != hasher(Vec2f(1.f, 3.f)));
            REQUIRE(hasher(Vec2f(0.f, 0.f)) != hasher(Vec2f(1.f, 0.f)));

            std::hash<Vec2i> hasherI;
            REQUIRE(Same(hasherI(Vec2i(3, 6)), hasherI(Vec2i(3, 6))));
            REQUIRE(hasherI(Vec2i(3, 6)) != hasherI(Vec2i(6, 3)));

            std::unordered_map<Vec2f, int> map;
            map[Vec2f(1.f, 2.f)] = 42;
            map[Vec2f(3.f, 4.f)] = 99;
            REQUIRE(Same(map[Vec2f(1.f, 2.f)], 42));
            REQUIRE(Same(map[Vec2f(3.f, 4.f)], 99));
            COMPARE((int)map.size(), 2);
        }

        TEST(Vec3_Hash)
        {
            std::hash<Vec3f> hasher;

            REQUIRE(Same(hasher(Vec3f(1.f, 2.f, 3.f)), hasher(Vec3f(1.f, 2.f, 3.f))));

            REQUIRE(hasher(Vec3f(1.f, 2.f, 3.f)) != hasher(Vec3f(3.f, 2.f, 1.f)));
            REQUIRE(hasher(Vec3f(1.f, 2.f, 3.f)) != hasher(Vec3f(1.f, 2.f, 4.f)));
            REQUIRE(hasher(Vec3f(0.f, 0.f, 0.f)) != hasher(Vec3f(1.f, 0.f, 0.f)));

            std::hash<Vec3i> hasherI;
            REQUIRE(Same(hasherI(Vec3i(1, 2, 3)), hasherI(Vec3i(1, 2, 3))));
            REQUIRE(hasherI(Vec3i(1, 2, 3)) != hasherI(Vec3i(3, 2, 1)));

            std::unordered_map<Vec3f, std::string> map;
            map[Vec3f(1.f, 0.f, 0.f)] = "right";
            map[Vec3f(0.f, 1.f, 0.f)] = "up";
            map[Vec3f(0.f, 0.f, -1.f)] = "forward";
            REQUIRE(Same(map[Vec3f(1.f, 0.f, 0.f)], std::string("right")));
            REQUIRE(Same(map[Vec3f(0.f, 1.f, 0.f)], std::string("up")));
            REQUIRE(Same(map[Vec3f(0.f, 0.f, -1.f)], std::string("forward")));
            COMPARE((int)map.size(), 3);
        }

        TEST(Vec4_Hash)
        {
            std::hash<Vec4f> hasher;

            REQUIRE(Same(hasher(Vec4f(1.f, 2.f, 3.f, 4.f)), hasher(Vec4f(1.f, 2.f, 3.f, 4.f))));

            REQUIRE(hasher(Vec4f(1.f, 2.f, 3.f, 4.f)) != hasher(Vec4f(4.f, 3.f, 2.f, 1.f)));
            REQUIRE(hasher(Vec4f(1.f, 2.f, 3.f, 4.f)) != hasher(Vec4f(1.f, 2.f, 3.f, 5.f)));
            REQUIRE(hasher(Vec4f(0.f, 0.f, 0.f, 0.f)) != hasher(Vec4f(0.f, 0.f, 0.f, 1.f)));

            std::hash<Vec4i> hasherI;
            REQUIRE(Same(hasherI(Vec4i(1, 2, 3, 4)), hasherI(Vec4i(1, 2, 3, 4))));
            REQUIRE(hasherI(Vec4i(1, 2, 3, 4)) != hasherI(Vec4i(4, 3, 2, 1)));

            std::unordered_map<Vec4f, int> map;
            map[Vec4f(1.f, 2.f, 3.f, 4.f)] = 1;
            map[Vec4f(4.f, 3.f, 2.f, 1.f)] = 2;
            REQUIRE(Same(map[Vec4f(1.f, 2.f, 3.f, 4.f)], 1));
            REQUIRE(Same(map[Vec4f(4.f, 3.f, 2.f, 1.f)], 2));
            COMPARE((int)map.size(), 2);
        }

        TEST(Quat_Hash)
        {
            std::hash<Quat> hasher;

            REQUIRE(Same(hasher(Quat(1.f, 2.f, 3.f, 4.f)), hasher(Quat(1.f, 2.f, 3.f, 4.f))));
            REQUIRE(Same(hasher(Quat::Identity()), hasher(Quat(0.f, 0.f, 0.f, 1.f))));

            REQUIRE(hasher(Quat(1.f, 2.f, 3.f, 4.f)) != hasher(Quat(4.f, 3.f, 2.f, 1.f)));
            REQUIRE(hasher(Quat(1.f, 0.f, 0.f, 1.f)) != hasher(Quat(0.f, 1.f, 0.f, 1.f)));

            std::unordered_map<Quat, std::string> map;
            Quat q1 = Quat::AngleAxis(90.f, Vec3f::Up());
            Quat q2 = Quat::AngleAxis(45.f, Vec3f::Right());
            map[q1] = "rotate_y_90";
            map[q2] = "rotate_x_45";
            REQUIRE(Same(map[q1], std::string("rotate_y_90")));
            REQUIRE(Same(map[q2], std::string("rotate_x_45")));
            COMPARE((int)map.size(), 2);
        }

        TEST(Mat3_Hash)
        {
            std::hash<Mat3> hasher;

            REQUIRE(Same(hasher(Mat3::Identity()), hasher(Mat3::Identity())));
            REQUIRE(Same(hasher(Mat3(1.f)), hasher(Mat3(1.f))));

            Vec3f euler(32.5f, -63.21f, 17.93f);
            Mat3 rotation = Mat3::CreateRotationMatrix(euler);
            REQUIRE(hasher(Mat3::Identity()) != hasher(rotation));
            REQUIRE(hasher(Mat3(1.f)) != hasher(Mat3(2.f)));

            std::unordered_map<Mat3, int> map;
            Vec3f scale(1.f, 2.f, 3.f);
            Mat3 scaleMatrix = Mat3::CreateScaleMatrix(scale);
            map[Mat3::Identity()] = 0;
            map[rotation] = 1;
            map[scaleMatrix] = 2;
            REQUIRE(Same(map[Mat3::Identity()], 0));
            REQUIRE(Same(map[rotation], 1));
            REQUIRE(Same(map[scaleMatrix], 2));
            COMPARE((int)map.size(), 3);
        }

        TEST(Mat4_Hash)
        {
            std::hash<Mat4> hasher;

            REQUIRE(Same(hasher(Mat4::Identity()), hasher(Mat4::Identity())));
            REQUIRE(Same(hasher(Mat4(1.f)), hasher(Mat4(1.f))));

            Vec3f translation(1.f, 2.f, 3.f);
            Vec3f euler(32.5f, -63.21f, 17.93f);
            Vec3f scale(1.f, 2.f, 3.f);
            Mat4 transform = Mat4::CreateTransformMatrix(translation, euler, scale);
            REQUIRE(hasher(Mat4::Identity()) != hasher(transform));
            REQUIRE(hasher(Mat4(1.f)) != hasher(Mat4(2.f)));

            std::unordered_map<Mat4, std::string> map;
            Mat4 translation4 = Mat4::CreateTranslationMatrix(translation);
            Mat4 rotation4 = Mat4::CreateRotationMatrix(euler);
            map[Mat4::Identity()] = "identity";
            map[translation4] = "translation";
            map[rotation4] = "rotation";
            map[transform] = "transform";
            REQUIRE(Same(map[Mat4::Identity()], std::string("identity")));
            REQUIRE(Same(map[translation4], std::string("translation")));
            REQUIRE(Same(map[rotation4], std::string("rotation")));
            REQUIRE(Same(map[transform], std::string("transform")));
            COMPARE((int)map.size(), 4);
        }

        TEST(Hash_Unordered_Set)
        {
            std::unordered_set<Vec2f> vec2Set = {Vec2f(1, 2), Vec2f(3, 4), Vec2f(1, 2)};
            std::unordered_set<Vec3f> vec3Set = {Vec3f(1, 2, 3), Vec3f(4, 5, 6), Vec3f(1, 2, 3)};
            std::unordered_set<Vec4f> vec4Set = {Vec4f(1, 2, 3, 4), Vec4f(5, 6, 7, 8), Vec4f(1, 2, 3, 4)};
            std::unordered_set<Quat> quatSet = {Quat::Identity(), Quat(1, 0, 0, 0), Quat::Identity()};
            std::unordered_set<Mat3> mat3Set = {Mat3::Identity(), Mat3(2.f), Mat3::Identity()};
            std::unordered_set<Mat4> mat4Set = {Mat4::Identity(), Mat4(2.f), Mat4::Identity()};

            COMPARE((int)vec2Set.size(), 2);
            COMPARE((int)vec3Set.size(), 2);
            COMPARE((int)vec4Set.size(), 2);
            COMPARE((int)quatSet.size(), 2);
            COMPARE((int)mat3Set.size(), 2);
            COMPARE((int)mat4Set.size(), 2);
        }
    }
#pragma endregion
}

VTEST(MATH_PROPERTIES)
{
    const Vec3f a(1.5f, -2.f, 3.25f);
    const Vec3f b(-4.f, 0.5f, 2.f);
    const Vec3f position(1.f, -2.f, 3.f);
    const Vec3f scale(2.f, 0.5f, 3.f);

    NAMESPACE(Vector)
    {
        TEST(Cross)
        {
            REQUIRE(Same(Vec3f::Right().Cross(Vec3f::Up()), Vec3f::Back()));
            REQUIRE(Near(a.Cross(b).Dot(a), 0.f));
            REQUIRE(Near(a.Cross(b).Dot(b), 0.f));
            REQUIRE(Same(a.Cross(b), -b.Cross(a)));
            REQUIRE(Same(a.Cross(a), Vec3f::Zero()));
        }
        TEST(Normalize)
        {
            REQUIRE(Near(a.Normalized().Length(), 1.f));
            REQUIRE(Near(a.Normalized() * a.Length(), a));
            REQUIRE(Near(Vec4f(1, 2, 3, 4).Normalized().Length(), 1.f));
            REQUIRE(Same(Vec2f().Normalized(), Vec2f()));
            REQUIRE(Same(Vec3f().Normalized(), Vec3f()));
            REQUIRE(Same(Vec4f().Normalized(), Vec4f()));
        }
        TEST(Lerp)
        {
            REQUIRE(Same(a.Lerp(b, 0.f), a));
            REQUIRE(Same(a.Lerp(b, 1.f), b));
            REQUIRE(Same(a.Lerp(b, -1.f), a));
            REQUIRE(Same(a.Lerp(b, 2.f), b));
            REQUIRE(Same(a.Lerp(b, 0.25f), a + (b - a) * 0.25f));
        }
        TEST(Static_Overloads)
        {
            REQUIRE(Same(Vec3f::Dot(a, b), a.Dot(b)));
            REQUIRE(Same(Vec3f::Length(a), a.Length()));
            REQUIRE(Same(Vec3f::LengthSquared(a), a.LengthSquared()));
            REQUIRE(Same(Vec3f::Distance(a, b), a.Distance(b)));
            REQUIRE(Same(Vec3f::Normalize(a), a.Normalized()));
            REQUIRE(Same(Vec2f::Dot(Vec2f(1, 2), Vec2f(3, 4)), 11.f));
            REQUIRE(Same(Vec4f::Dot(Vec4f(1, 2, 3, 4), Vec4f(5, 6, 7, 8)), 70.f));
            REQUIRE(Same(Vec4f::Distance(Vec4f(1), Vec4f(3)), 4.f));
        }
        TEST(In_Place)
        {
            Vec2f v2(3, 4);
            Vec3f v3 = a;
            Vec4f v4(1, 2, 3, 4);
            v2.Normalize();
            v3.Normalize();
            v4.Normalize();
            REQUIRE(Same(v2, Vec2f(0.6f, 0.8f)));
            REQUIRE(Same(v3, a.Normalized()));
            REQUIRE(Same(v4, Vec4f(1, 2, 3, 4).Normalized()));
        }
        TEST(String_Round_Trip)
        {
            REQUIRE(Same(Vec3f(a.ToString()), a));
            REQUIRE(Same(Quat(Quat(1, -2, 3, -4).ToString()), Quat(1, -2, 3, -4)));
        }
    }

    NAMESPACE(Quaternion)
    {
        const Quat q = Quat::FromEuler(Vec3f(32.5f, -63.21f, 17.93f));
        const Quat r = Quat::AngleAxis(70.f, Vec3f(1, 2, -1));

        TEST(AngleAxis_Handedness)
        {
            REQUIRE(Near(Quat::AngleAxis(90.f, Vec3f::Right()) * Vec3f::Up(), Vec3f::Back()));
            REQUIRE(Near(Quat::AngleAxis(90.f, Vec3f::Up()) * Vec3f::Back(), Vec3f::Right()));
            REQUIRE(Near(Quat::AngleAxis(90.f, Vec3f::Back()) * Vec3f::Right(), Vec3f::Up()));
            REQUIRE(SameRotation(Quat::AngleAxis(40.f, Vec3f::Up() * 7.f), Quat::AngleAxis(40.f, Vec3f::Up())));
        }
        TEST(Composition)
        {
            REQUIRE(Near((q * r) * a, q * (r * a)));
            REQUIRE(Near((q * a).Length(), a.Length()));
            REQUIRE(Near(Quat::Identity() * a, a));
            REQUIRE(Same((q * r).GetInverse(), r.GetInverse() * q.GetInverse()));
        }
        TEST(Inverse)
        {
            REQUIRE(Same(q * q.GetInverse(), Quat::Identity()));
            REQUIRE(Near(q.GetInverse() * (q * a), a));
            REQUIRE(Same(Quat(1, 2, 3, 4) * Quat(1, 2, 3, 4).GetInverse(), Quat::Identity()));
            REQUIRE(Same(Quat(0.f).GetInverse(), Quat(0.f)));
            REQUIRE(Same(Quat(0.f).Normalized(), Quat::Identity()));
        }
        TEST(Matrix_Equivalence)
        {
            REQUIRE(ForEachEuler([&](const Vec3f& e)
            {
                const Quat rotation = Quat::FromEuler(e);
                return Near(rotation.ToRotationMatrix3() * a, rotation * a) &&
                Near(rotation.ToRotationMatrix4().TransformDirection(a), rotation * a);
            }));
            REQUIRE(Near((q * r).ToRotationMatrix3(), q.ToRotationMatrix3() * r.ToRotationMatrix3()));
        }
        TEST(Euler_Order)
        {
            const Quat x = Quat::AngleAxis(20.f, Vec3f::Right());
            const Quat y = Quat::AngleAxis(30.f, Vec3f::Up());
            const Quat z = Quat::AngleAxis(40.f, Vec3f::Back());
            REQUIRE(SameRotation(Quat::FromEuler(Vec3f(20, 30, 40)), z * y * x));
        }
        TEST(Euler_Round_Trip)
        {
            REQUIRE(ForEachEuler([](const Vec3f& e)
            {
                const Quat rotation = Quat::FromEuler(e);
                return SameRotation(Quat::FromEuler(rotation.ToEuler()), rotation);
            }, false));
        }
        TEST(SLerp)
        {
            const Quat end = Quat::AngleAxis(90.f, Vec3f::Up());
            REQUIRE(Same(Quat::SLerp(q, r, 0.f), q));
            REQUIRE(Same(Quat::SLerp(q, r, 1.f), r));
            REQUIRE(SameRotation(Quat::SLerp(Quat(), end, 0.5f), Quat::AngleAxis(45.f, Vec3f::Up())));
            REQUIRE(SameRotation(Quat::SLerp(Quat(), end, 0.25f), Quat::AngleAxis(22.5f, Vec3f::Up())));
            // shortest path
            REQUIRE(SameRotation(Quat::SLerp(Quat(), end * -1.f, 0.5f), Quat::AngleAxis(45.f, Vec3f::Up())));
            REQUIRE(SameRotation(Quat::SLerp(q, q, 0.5f), q));
        }
        TEST(LookRotation)
        {
            const Vec3f directions[] = {
                Vec3f(1, 2, 3), Vec3f(-1, 0.5f, 2), Vec3f(1, 0, -5), Vec3f(-3, -1, -1),
                Vec3f::Right(), Vec3f::Left(), Vec3f::Forward(), Vec3f::Back()
            };
            for (const Vec3f& direction : directions)
            {
                const Quat look = Quat::LookRotation(direction, Vec3f::Up());
                REQUIRE(Near(look.Dot(look), 1.f));
                REQUIRE(Near(look * Vec3f::Forward(), direction.Normalized()));
                REQUIRE(Near((look * Vec3f::Right()).Dot(Vec3f::Up()), 0.f));
                REQUIRE((look * Vec3f::Up()).Dot(Vec3f::Up()) >= 0.f);
            }
        }
    }

    NAMESPACE(Matrix)
    {
        const Quat rotation = Quat::FromEuler(Vec3f(32.5f, -63.21f, 17.93f));
        const Mat4 transform = Mat4::CreateTransformMatrix(position, rotation, scale);

        TEST(Transform_Order)
        {
            REQUIRE(Near(transform.MultiplyPoint3x4(a), position + rotation * (a * scale)));
            REQUIRE(Near(Vec3f(transform * Vec4f(a, 1.f)), position + rotation * (a * scale)));
            REQUIRE(Near(transform.TransformDirection(a), rotation * (a * scale)));
            REQUIRE(Same(transform.GetTranslation(), position));
            REQUIRE(Near(transform.GetScale(), scale));
        }
        TEST(Inverse)
        {
            REQUIRE(Near(transform * transform.GetInverseMatrix(), Mat4::Identity()));
            REQUIRE(Near(transform.GetInverseMatrix() * transform, Mat4::Identity()));
            const Mat4 mirrored = Mat4::CreateTransformMatrix(position, rotation, Vec3f(-1, 2, 3));
            REQUIRE(Near(mirrored * mirrored.GetInverseMatrix(), Mat4::Identity()));
            const Mat4 projection = Mat4::CreateProjectionMatrix(60.f, 1.5f, 0.1f, 100.f);
            REQUIRE(Near(projection * projection.GetInverseMatrix(), Mat4::Identity()));
            const Mat3 m3(transform);
            REQUIRE(Near(m3 * m3.GetInverseMatrix(), Mat3::Identity()));
            // singular
            REQUIRE(Same(Mat4().GetInverseMatrix(), Mat4::Identity()));
            REQUIRE(Same(Mat3().GetInverseMatrix(), Mat3::Identity()));
        }
        TEST(Determinant)
        {
            REQUIRE(Near(transform.GetDeterminant(), scale.x * scale.y * scale.z));
            REQUIRE(Near(Mat3(transform).GetDeterminant(), scale.x * scale.y * scale.z));
            REQUIRE(Near(Mat4(2.f).GetDeterminant(), 16.f));
            REQUIRE(Near(Mat4::CreateScaleMatrix(Vec3f(-1, 1, 1)).GetDeterminant(), -1.f));
        }
        TEST(Transpose)
        {
            REQUIRE(Same(transform.GetTranspose().GetTranspose(), transform));
            REQUIRE(Near(rotation.ToRotationMatrix4().GetTranspose(), rotation.ToRotationMatrix4().GetInverseMatrix()));
        }
        TEST(Projection)
        {
            const Mat4 projection = Mat4::CreateProjectionMatrix(90.f, 2.f, 0.5f, 50.f);
            const Vec4f onNear = projection * Vec4f(0, 0, -0.5f, 1);
            const Vec4f onFar = projection * Vec4f(0, 0, -50.f, 1);
            const Vec4f corner = projection * Vec4f(20.f, 10.f, -10.f, 1);
            REQUIRE(Near(onNear.z / onNear.w, -1.f));
            REQUIRE(Near(onFar.z / onFar.w, 1.f));
            REQUIRE(Near(corner.x / corner.w, 1.f));
            REQUIRE(Near(corner.y / corner.w, 1.f));
        }
        TEST(Orthographic)
        {
            const Mat4 ortho = Mat4::CreateOrthographicMatrix(-2, 6, -1, 9, 1, 11);
            REQUIRE(Near(Vec3f(ortho * Vec4f(-2, -1, -1, 1)), Vec3f(-1.f)));
            REQUIRE(Near(Vec3f(ortho * Vec4f(6, 9, -11, 1)), Vec3f(1.f)));
        }
        TEST(LookAt)
        {
            const Vec3f target(-3, 4, 1);
            const float distance = position.Distance(target);
            const Mat4 rh = Mat4::LookAtRH(position, target, Vec3f::Up());
            const Mat4 lh = Mat4::LookAtLH(position, target, Vec3f::Up());
            REQUIRE(Near(rh.MultiplyPoint3x4(position), Vec3f::Zero()));
            REQUIRE(Near(lh.MultiplyPoint3x4(position), Vec3f::Zero()));
            REQUIRE(Near(rh.MultiplyPoint3x4(target), Vec3f(0, 0, -distance)));
            REQUIRE(Near(lh.MultiplyPoint3x4(target), Vec3f(0, 0, distance)));
        }
    }
}

VTEST(REGRESSIONS)
{
    const Vec3f euler(32.5f, -63.21f, 17.93f);
    const Quat rotation = Quat::FromEuler(euler);

    NAMESPACE(Vector)
    {
        TEST(Vec2_Assign_From_Vec3)
        {
            Vec2f value(1, 2);
            value = Vec3f(3, 4, 5);
            REQUIRE(Same(value, Vec2f(3, 4)));
        }
        TEST(Homogenize_Sets_W_To_One)
            REQUIRE(Same(Vec4f(2, 4, 6, 2).GetHomogenize(), Vec4f(1, 2, 3, 1)));
        TEST(Forward_Same_As_Vec3)
            REQUIRE(Same(Vec4f::Forward().ToVector3(), Vec3f::Forward()));
        TEST(Int_Lerp)
            REQUIRE(Same(Vec3i(1, 1, 1).Lerp(Vec3i(1, 1, 1), 0.5f), Vec3i(1, 1, 1)));
        TEST(Int_Euler_To_Quaternion)
        {
            REQUIRE(SameRotation(Vec3i(30, 0, 0).ToQuaternion(), Vec3f(30, 0, 0).ToQuaternion()));
            REQUIRE(SameRotation(Vec3d(30, 20, 10).ToQuaternion(), Vec3f(30, 20, 10).ToQuaternion()));
        }
        TEST(Int_Divided_By_Float)
        {
            REQUIRE(Same(Vec2i(5, 10) / 2.5f, Vec2i(2, 4)));
            REQUIRE(Same(Vec3i(5, 10, 15) / 2.5f, Vec3i(2, 4, 6)));
            REQUIRE(Same(Vec4i(5, 10, 15, 20) / 2.5f, Vec4i(2, 4, 6, 8)));
        }
        TEST(Int_Axis)
        {
            REQUIRE(SameRotation(Quat::AngleAxis(30.f, Vec3i(1, 1, 0)), Quat::AngleAxis(30.f, Vec3f(1, 1, 0))));
            REQUIRE(SameRotation(Quat::LookRotation(Vec3i(1, 0, 1), Vec3i(0, 1, 0)),
                Quat::LookRotation(Vec3f(1, 0, 1), Vec3f(0, 1, 0))));
        }
        TEST(Scalar_Product_Commutes)
            REQUIRE(Same(2.5 * Vec3i(2, 4, 6), Vec3i(2, 4, 6) * 2.5));
        TEST(Hash_Consistent_With_Equality)
        {
            REQUIRE(Vec3f(1.f, 2.f, 3.f) != Vec3f(1.000001f, 2.f, 3.f));
            REQUIRE(Vec3f(0.f) == Vec3f(-0.f));
            REQUIRE(std::hash<Vec3f>{}(Vec3f(0.f)) == std::hash<Vec3f>{}(Vec3f(-0.f)));
            REQUIRE(std::hash<Mat4>{}(Mat4(0.f)) == std::hash<Mat4>{}(Mat4(-0.f)));
            REQUIRE(Mat4(1.f) != Mat4(1.000001f));
        }
    }
    NAMESPACE(Macros)
    {
        TEST(Divide_By_DegToRad)
            REQUIRE(Near(PI / DegToRad, 180.f, 1e-2f));
        TEST(Divide_By_RadToDeg)
            REQUIRE(Near(180.f / RadToDeg, PI));
    }
    NAMESPACE(Quaternion)
    {
        TEST(SLerp_Half_Turn)
            REQUIRE(SameRotation(Quat::SLerp(Quat(), Quat(0, 1, 0, 0), 0.5f), Quat::AngleAxis(90.f, Vec3f::Up())));
        TEST(LookRotation_Parallel_To_Up)
        {
            const Quat look = Quat::LookRotation(Vec3f::Up(), Vec3f::Up());
            REQUIRE(Near(look.Dot(look), 1.f));
            REQUIRE(Near(look * Vec3f::Forward(), Vec3f::Up()));
        }
        TEST(Euler_Round_Trip_Gimbal_Lock)
            REQUIRE(ForEachEuler([](const Vec3f& e)
        {
            const Quat q = Quat::FromEuler(e);
            return SameRotation(Quat::FromEuler(q.ToEuler()), q);
        }));
        TEST(Double_Rotation_Precision)
            REQUIRE(std::abs((Quat(0, 1, 0, 0) * Vec3d(0.1, 0, 0)).x + 0.1) < 1e-12);
    }
    NAMESPACE(Matrix)
    {
        TEST(Mat4_From_Mat3)
            REQUIRE(Same(Mat4(Mat3::Identity()), Mat4::Identity()));
        TEST(Mat3_GetRotation)
            REQUIRE(SameRotation(rotation.ToRotationMatrix3().GetRotation(), rotation));
        TEST(Mat4_GetRotation)
            REQUIRE(SameRotation(rotation.ToRotationMatrix4().GetRotation(), rotation));
        TEST(Decompose_Rotation)
        {
            Vec3f p, s;
            Quat q;
            Mat4::CreateTransformMatrix(Vec3f(1, 2, 3), rotation, Vec3f(1, 2, 3)).DecomposeTransformMatrix(p, q, s);
            REQUIRE(SameRotation(q, rotation));
        }
        TEST(GetRotation_Every_Octant)
            REQUIRE(ForEachEuler([](const Vec3f& e)
        {
            const Quat q = Quat::FromEuler(e);
            const Mat4 m = Mat4::CreateTransformMatrix(Vec3f(1, 2, 3), q, Vec3f(2, 0.5f, 3));
            Vec3f p, s;
            Quat decomposed;
            m.DecomposeTransformMatrix(p, decomposed, s);
            return SameRotation(m.GetRotation(), q, 1e-3f) && SameRotation(Mat3(m).GetRotation(), q, 1e-3f) &&
            SameRotation(decomposed, q, 1e-3f) && Near(s, Vec3f(2, 0.5f, 3)) && Near(p, Vec3f(1, 2, 3));
        }));
        TEST(Euler_Matrix_Every_Octant)
            REQUIRE(ForEachEuler([](const Vec3f& e)
        {
            return Near(Mat3::CreateRotationMatrix(e), Quat::FromEuler(e).ToRotationMatrix3());
        }));
        TEST(Decompose_Recompose_Signed_Scales)
        {
            bool same = true;
            for (float x : {-1.f, 0.f, 2.f})
                for (float y : {-3.f, 0.f, 1.f})
                    for (float z : {-0.5f, 0.f, 4.f})
                    {
                        const Mat4 m = Mat4::CreateTransformMatrix(Vec3f(1, 2, 3), rotation, Vec3f(x, y, z));
                        Vec3f p, s;
                        Quat q;
                        m.DecomposeTransformMatrix(p, q, s);
                        same = same && Near(q.Dot(q), 1.f) && Near(Mat4::CreateTransformMatrix(p, q, s), m, 1e-3f);
                    }
            REQUIRE(same);
        }
        TEST(GetRotation_Mirrored)
        {
            const Quat q = Mat3::CreateTransformMatrix(rotation, Vec3f(-1, 1, 1)).GetRotation();
            REQUIRE(Near(q.Dot(q), 1.f));
        }
        TEST(GetRotation_Zero_Scale)
        {
            const Quat q = Mat3::CreateTransformMatrix(rotation, Vec3f(1, 0, 1)).GetRotation();
            REQUIRE(Near(q.Dot(q), 1.f));
        }
        TEST(Euler_Matrix_Same_As_Quaternion)
            REQUIRE(Near(Mat4::CreateRotationMatrix(euler), Mat4::CreateRotationMatrix(rotation)));
        TEST(CreateViewMatrix_Same_As_LookAtRH)
        {
            const Vec3f eye(1, 2, 3);
            REQUIRE(Near(Mat4::CreateViewMatrix(eye, rotation),
                Mat4::LookAtRH(eye, eye + rotation * Vec3f::Forward(), rotation * Vec3f::Up())));
        }
    }
}

VTEST(FEATURES)
{
    const Vec3f position(1.f, -2.f, 3.f);
    const Vec3f scale(2.f, 0.5f, 3.f);
    const Quat rotation = Quat::FromEuler(Vec3f(32.5f, -63.21f, 17.93f));
    const Mat4 transform = Mat4::CreateTransformMatrix(position, rotation, scale);

    NAMESPACE(Compile_Time)
    {
        TEST(Constexpr)
        {
            static_assert(Vec3f(1, 2, 3)[1] == 2.f);
            static_assert(Vec2i(1, 0).Cross(Vec2i(0, 1)) == 1);
            static_assert((Mat4(2.f) * Mat4(3.f))[2][2] == 6.f);
            static_assert(Mat4(2.f).GetDeterminant() == 16.f);
            static_assert(Quat::Identity() * Vec3f(1, 2, 3) == Vec3f(1, 2, 3));
            REQUIRE(true);
        }
        TEST(Explicit_Constructors)
        {
            static_assert(!std::is_convertible_v<float, Quat> && !std::is_convertible_v<Vec3f, Quat>);
            static_assert(!std::is_convertible_v<float, Mat3> && !std::is_convertible_v<float, Mat4>);
            static_assert(!std::is_convertible_v<std::string, Vec3f> && !std::is_convertible_v<std::string, Quat>);
            static_assert(std::is_same_v<decltype(std::declval<const Vec3f&>().Data()), const float*>);
            REQUIRE(true);
        }
    }
    NAMESPACE(Scalar)
    {
        TEST(AlmostEqual)
        {
            REQUIRE(AlmostEqual(1.f, 1.000001f));
            REQUIRE(!AlmostEqual(1.f, 1.001f));
            REQUIRE(AlmostEqual(10000.f, 10000.01f));
            REQUIRE(!AlmostEqual(std::nanf(""), std::nanf("")));
            REQUIRE(!AlmostEqual(Vec3f(1, 2, 3), Vec3f(1, 2, 4)));
            REQUIRE(AlmostEqual(Vec3f(1, 2, 3), Vec3f(1, 2, 4), 0.5f));
        }
        TEST(Interpolation)
        {
            REQUIRE(Same(Lerp(2.f, 4.f, 0.25f), 2.5f));
            REQUIRE(Same(InverseLerp(2.f, 4.f, 2.5f), 0.25f));
            REQUIRE(InverseLerp(2.f, 2.f, 5.f) == 0.f);
            REQUIRE(Same(Remap(5.f, 0.f, 10.f, -1.f, 1.f), 0.f));
            REQUIRE(Same(SmoothStep(0.f, 2.f, 1.f), 0.5f));
            REQUIRE(SmoothStep(0.f, 2.f, -1.f) == 0.f);
            REQUIRE(SmoothStep(0.f, 2.f, 3.f) == 1.f);
        }
        TEST(WrapAngle)
        {
            REQUIRE(Same(WrapAngle(190.f), -170.f));
            REQUIRE(Same(WrapAngle(-190.f), 170.f));
            REQUIRE(Same(WrapAngle(725.f), 5.f));
        }
    }
    NAMESPACE(Vector)
    {
        TEST(Component_Wise)
        {
            const Vec3f a(1, -5, 3), b(2, -4, -1);
            REQUIRE(Vec3f::Min(a, b) == Vec3f(1, -5, -1));
            REQUIRE(Vec3f::Max(a, b) == Vec3f(2, -4, 3));
            REQUIRE(Vec3f::Clamp(a, Vec3f(-2.f), Vec3f(2.f)) == Vec3f(1, -2, 2));
            REQUIRE(Vec3f::Abs(a) == Vec3f(1, 5, 3));
            REQUIRE(Vec4f(2, 4, 6, 8) / Vec4f(1, 2, 3, 4) == Vec4f(2.f));
            REQUIRE(Vec3u(1, 2, 3) + Vec3u(4u) == Vec3u(5, 6, 7));
        }
        TEST(Reflect_Project)
        {
            REQUIRE(Vec3f(1, -1, 0).Reflect(Vec3f::Up()) == Vec3f(1, 1, 0));
            REQUIRE(Vec3f(3, 4, 5).Project(Vec3f(0, 2, 0)) == Vec3f(0, 4, 0));
            REQUIRE(Vec3f(3, 4, 5).Project(Vec3f()) == Vec3f());
            REQUIRE(Vec2f(1, -1).Reflect(Vec2f::Up()) == Vec2f(1, 1));
        }
        TEST(Distance_Lerp)
        {
            REQUIRE(Vec2f(1, 1).Distance(Vec2f(4, 5)) == 5.f);
            REQUIRE(Vec2f(0, 2).Lerp(Vec2f(4, 4), 0.5f) == Vec2f(2, 3));
            REQUIRE(Vec4f(0.f).Lerp(Vec4f(4.f), 0.25f) == Vec4f(1.f));
        }
        TEST(Cross_2D_Is_Signed_Area)
        {
            REQUIRE(Vec2f::Right().Cross(Vec2f::Up()) == 1.f);
            REQUIRE(Vec2f::Up().Cross(Vec2f::Right()) == -1.f);
            REQUIRE(Vec2f(2, 3).Cross(Vec2f(4, 6)) == 0.f);
        }
        TEST(Compound_Operators_Chain)
        {
            Vec3f v(1, 2, 3);
            (v += Vec3f(1.f)) *= 2;
            REQUIRE(v == Vec3f(4, 6, 8));
        }
    }
    NAMESPACE(Quaternion)
    {
        TEST(FromToRotation)
        {
            const Vec3f directions[] = {
                Vec3f(1, 2, 3), Vec3f(-1, 0.5f, 2), Vec3f::Right(), Vec3f::Left(), Vec3f::Up(),
                Vec3f::Down(), Vec3f::Forward(), Vec3f::Back(), Vec3f(-1, -2, -3), Vec3f(-1, -2, -3.001f)
            };
            for (const Vec3f& from : directions)
                for (const Vec3f& to : directions)
                {
                    const Quat q = Quat::FromToRotation(from, to);
                    REQUIRE(Near(q.Dot(q), 1.f));
                    REQUIRE(Near(q * from.Normalized(), to.Normalized(), 1e-3f));
                }
            REQUIRE(Quat::FromToRotation(Vec3f(), Vec3f::Up()) == Quat::Identity());
        }
        TEST(Angle_Axis)
        {
            float angle;
            Vec3f axis;
            Quat::AngleAxis(70.f, Vec3f(1, 2, -1)).ToAngleAxis(angle, axis);
            REQUIRE(Near(angle, 70.f, 1e-3f));
            REQUIRE(Near(axis, Vec3f(1, 2, -1).Normalized()));
            Quat::AngleAxis(270.f, Vec3f::Up()).ToAngleAxis(angle, axis);
            REQUIRE(Near(angle, 90.f, 1e-3f));
            REQUIRE(Near(axis, Vec3f::Down()));
            Quat().ToAngleAxis(angle, axis);
            REQUIRE(angle == 0.f);
            REQUIRE(axis.Length() == 1.f);
        }
        TEST(Angle)
        {
            REQUIRE(Near(Quat().Angle(Quat::AngleAxis(0.01f, Vec3f::Up())), 0.01f));
            REQUIRE(Near(Quat().Angle(Quat::AngleAxis(179.f, Vec3f::Up())), 179.f, 1e-2f));
            REQUIRE(Near(Quat::Angle(rotation, -rotation), 0.f, 1e-2f));
        }
        TEST(RotateTowards)
        {
            const Quat target = Quat::AngleAxis(90.f, Vec3f::Up());
            REQUIRE(SameRotation(Quat::RotateTowards(Quat(), target, 30.f), Quat::AngleAxis(30.f, Vec3f::Up())));
            REQUIRE(Quat::RotateTowards(Quat(), target, 100.f) == target);
            REQUIRE(Quat::RotateTowards(target, target, 0.f) == target);
            REQUIRE(Quat::RotateTowards(Quat(), target, 0.f) == Quat());

            bool same = true;
            for (int i = 1; i < 360; i++)
            {
                const Quat q = Quat::AngleAxis((float)i, Vec3f(1, 2, -1));
                same = same && Quat::RotateTowards(q, q, 0.f) == q && SameRotation(Quat::RotateTowards(q, q, 10.f), q);
            }
            REQUIRE(same);
        }
    }
    NAMESPACE(Matrix)
    {
        TEST(Arbitrary_4x4_Inverse)
        {
            const Mat4 m(Vec4f(1.2f, 5.8f, 3.4f, 9.1f), Vec4f(6.3f, 2.7f, 8.9f, 4.5f), Vec4f(7.2f, 3.1f, 5.6f, 2.8f),
                         Vec4f(9.4f, 4.7f, 1.8f, 6.2f));
            REQUIRE(Same(m.GetDeterminant(), glm::determinant(m.ToGlm())));
            REQUIRE(Same(m.GetInverseMatrix(), glm::inverse(m.ToGlm())));
            REQUIRE(Near(m * m.GetInverseMatrix(), Mat4::Identity()));
        }
        TEST(TryInverse)
        {
            Mat4 out4(5.f);
            Mat3 out3(5.f);
            REQUIRE(!Mat4().TryInverse(out4));
            REQUIRE(!Mat4().TryAffineInverse(out4));
            REQUIRE(!Mat3().TryInverse(out3));
            REQUIRE(out4 == Mat4(5.f));
            REQUIRE(out3 == Mat3(5.f));
            REQUIRE(transform.TryInverse(out4));
            REQUIRE(Near(out4 * transform, Mat4::Identity()));
        }
        TEST(Affine_Inverse)
        {
            REQUIRE(Near(transform.GetAffineInverse(), transform.GetInverseMatrix()));
            REQUIRE(Near(transform * transform.GetAffineInverse(), Mat4::Identity()));
            const Mat4 mirrored = Mat4::CreateTransformMatrix(position, rotation, Vec3f(-1, 2, 3));
            REQUIRE(Near(mirrored * mirrored.GetAffineInverse(), Mat4::Identity()));
        }
        TEST(Normal_Matrix)
        {
            const Vec3f tangent(1, 1, 0), normal(1, -1, 0);
            REQUIRE(Near((transform.GetNormalMatrix() * normal).Dot(transform.TransformDirection(tangent)), 0.f));
            REQUIRE(Same(transform.GetNormalMatrix(), glm::inverseTranspose(glm::mat3(transform.ToGlm()))));
            REQUIRE(
                Same((Mat4::CreateScaleMatrix(Vec3f(1, 0, 1)).GetNormalMatrix() * Vec3f::Up()).Normalized(), Vec3f::Up()
                ));
        }
        TEST(Transform_Point_Direction)
        {
            const Vec3f p(4, 5, 6);
            REQUIRE(Near(transform.TransformPoint(p), position + rotation * (p * scale)));
            REQUIRE(Near(transform.TransformDirection(p), rotation * (p * scale)));
        }
        TEST(Projection_Zero_To_One)
        {
            const Mat4 zo = Mat4::CreateProjectionMatrixZO(60.f, 1.5f, 0.5f, 50.f);
            REQUIRE(Same(zo, glm::perspectiveRH_ZO(60.f * DegToRad, 1.5f, 0.5f, 50.f)));
            const Vec4f onNear = zo * Vec4f(0, 0, -0.5f, 1), onFar = zo * Vec4f(0, 0, -50.f, 1);
            REQUIRE(Near(onNear.z / onNear.w, 0.f));
            REQUIRE(Near(onFar.z / onFar.w, 1.f));
        }
        TEST(Projection_Reversed_Z)
        {
            const Mat4 m = Mat4::CreateProjectionMatrixReversedZ(60.f, 1.5f, 0.5f, 50.f);
            const Vec4f onNear = m * Vec4f(0, 0, -0.5f, 1), onFar = m * Vec4f(0, 0, -50.f, 1);
            REQUIRE(onNear.w > 0.f);
            REQUIRE(Near(onNear.z / onNear.w, 1.f));
            REQUIRE(Near(onFar.z / onFar.w, 0.f));
        }
        TEST(Orthographic_Depth_Ranges)
        {
            REQUIRE(
                Same(Mat4::CreateOrthographicMatrixZO(-2, 6, -1, 9, 1, 11), glm::orthoRH_ZO(-2.f, 6.f, -1.f, 9.f, 1.f,
                    11.f)));
            const Mat4 reversed = Mat4::CreateOrthographicMatrixReversedZ(-2, 6, -1, 9, 1, 11);
            REQUIRE(Near(reversed.TransformPoint(Vec3f(-2, -1, -1)), Vec3f(-1, -1, 1)));
            REQUIRE(Near(reversed.TransformPoint(Vec3f(6, 9, -11)), Vec3f(1, 1, 0)));
        }
        TEST(UnProject)
        {
            const Mat4 viewProjection = Mat4::CreateProjectionMatrixZO(60.f, 1.5f, 0.5f, 50.f) * Mat4::CreateViewMatrix(
                position, rotation);
            const Vec3f world = position + rotation * Vec3f(0.5f, 0.25f, -5.f);
            const Vec3f ndc = (viewProjection * Vec4f(world, 1.f)).GetHomogenize().ToVector3();
            REQUIRE(Near(Mat4::UnProject(ndc, viewProjection.GetInverseMatrix()), world, 1e-2f));
        }
        TEST(Operators)
        {
            Mat4 m(2.f);
            REQUIRE(m - m == Mat4(0.f));
            REQUIRE(m * 2.f == Mat4(4.f));
            REQUIRE(2.f * m == Mat4(4.f));
            REQUIRE(m / 2.f == Mat4(1.f));
            REQUIRE(-m == Mat4(-2.f));
            (m *= Mat4(3.f)) += Mat4(1.f);
            REQUIRE(m == Mat4(7.f));
        }
    }
}

int main()
{
    system("cls"); // used to clear and enable color on Windows
    runTests();
    return failed != 0;
}
