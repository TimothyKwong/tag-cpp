#pragma once

#include "lu_solver.hpp"
#include <box2d/b2_math.h>

template <typename Derived>
struct Vec2Ops 
{
    Derived operator*(float scalar) const {
        const Derived& self = static_cast<const Derived&>(*this);
        return Derived(self.x * scalar, self.y * scalar);
    }

    Derived operator+(float scalar) const {
        const Derived& self = static_cast<const Derived&>(*this);
        return Derived(self.x + scalar, self.y + scalar);
    }

    Derived operator+(const Derived& other) const {
        const Derived& self = static_cast<const Derived&>(*this);
        return Derived(self.x + other.x, self.y + other.y);
    }

    Derived operator-(const Derived& other) const {
        const Derived& self = static_cast<const Derived&>(*this);
        return Derived(self.x - other.x, self.y - other.y);
    }

    Derived operator/(float scalar) const {
        const Derived& self = static_cast<const Derived&>(*this);
        return Derived(self.x / scalar, self.y / scalar);
    }

    Derived& operator+=(const Derived& other) {
        Derived& self = static_cast<Derived&>(*this);
        self.x += other.x;
        self.y += other.y;
        return self;
    }
};

template <typename Derived>
struct Vec3Ops 
{
    Derived operator*(float scalar) const {
        const Derived& self = static_cast<const Derived&>(*this);
        return Derived(self.x * scalar, self.y * scalar, self.z * scalar);
    }

    Derived operator+(const Derived& other) const {
        const Derived& self = static_cast<const Derived&>(*this);
        return Derived(self.x + other.x, self.y + other.y, self.z + other.z);
    }

    Derived operator-(const Derived& other) const {
        const Derived& self = static_cast<const Derived&>(*this);
        return Derived(self.x - other.x, self.y - other.y, self.z - other.z);
    }

    Derived& operator+=(const Derived& other) {
        Derived& self = static_cast<Derived&>(*this);
        self.x += other.x;
        self.y += other.y;
        self.z += other.z;
        return self;
    }
};

struct Vec2 : public Vec2Ops<Vec2>
{
    float x, y;

    Vec2() = default;
    Vec2(float x, float y) : x(x), y(y) {}
    Vec2(const b2Vec2& v) : x(v.x), y(v.y) {}
    operator b2Vec2() const { return b2Vec2(x, y); }
};

struct Vec2i : public Vec2Ops<Vec2i>
{
    int x, y;

    Vec2i() = default;
    Vec2i(int x, int y) : x(x), y(y) {}
    Vec2i(const Vec2& v) : x(static_cast<int>(v.x)), y(static_cast<int>(v.y)) {}

    Vec2i& operator=(const Vec2& v) {
        x = static_cast<int>(v.x);
        y = static_cast<int>(v.y);
        return *this;
    }
};

struct Vec3 : public Vec3Ops<Vec3>
{
    float x, y, z;

    Vec3() = default;
    Vec3(float x, float y, float z) : x(x), y(y), z(z) {}
    Vec3(const b2Vec3& v) : x(v.x), y(v.y), z(v.z) {}
    operator b2Vec3() const { return b2Vec3(x, y, z); }
};

struct Mat3x3 
{
    float m[3][3];

    Mat3x3() {
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                m[i][j] = 0.0f;
    }

    explicit Mat3x3(float val) {
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                m[i][j] = val;
    }

    Mat3x3(std::initializer_list<std::initializer_list<float>> list) {
        int i = 0;
        for (auto& row : list) 
        {
            int j = 0;
            for (auto& val : row) 
            {
                m[i][j++] = val;
            }
            ++i;
        }
    }

    float operator()(int32 i, int32 j) const {
        return m[i][j];
    }

    void operator()(int32 i, int32 j, float value) {
        m[i][j] = value;
    }

    Mat3x3 operator-(const Mat3x3& other) const {
        Mat3x3 result;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                result.m[i][j] = m[i][j] - other.m[i][j];
        return result;
    }

    Mat3x3 operator+(const Mat3x3& other) const {
        Mat3x3 result;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                result.m[i][j] = m[i][j] + other.m[i][j];
        return result;
    }

    Mat3x3 operator*(const Mat3x3& other) const {
        Mat3x3 result = {};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                for (int k = 0; k < 3; ++k)
                    result.m[i][j] += m[i][k] * other.m[k][j];
        return result;
    }

    Mat3x3 operator*(float scalar) const {
        Mat3x3 result;
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                result.m[i][j] = m[i][j] * scalar;
            }
        }
        return result;
    }

    Vec3 operator*(const Vec3& v) const {
        return {
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z
        };
    }

    Mat3x3 transpose() const {
        Mat3x3 result;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                result.m[i][j] = m[j][i];
        return result;
    }

    Mat3x3 inverse() const {
        Mat3x3 inv;
        float det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
                    m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
                    m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
        
        if (det == 0) return Mat3x3::zero();

        inv.m[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) / det;
        inv.m[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / det;
        inv.m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / det;

        inv.m[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) / det;
        inv.m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / det;
        inv.m[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / det;

        inv.m[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) / det;
        inv.m[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / det;
        inv.m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / det;

        return inv;
    }

    static Mat3x3 zero() {
        Mat3x3 zero_matrix;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                zero_matrix.m[i][j] = 0.0f;
        return zero_matrix;
    }

    static Mat3x3 identity() {
        Mat3x3 I = {};
        for (int i = 0; i < 3; ++i) I.m[i][i] = 1.0f;
        return I;
    }

    static Mat3x3 SolveLinearSystem(const Mat3x3& S, const Mat3x3& B) 
    {
        Mat3x3 LU;
        int pivot[3];
        Mat3x3 K;

        if (!LUDecompose(S, LU, pivot)) { return Mat3x3::zero(); }

        for (int col = 0; col < 3; ++col) 
        {
            float b[3] = {B.m[0][col], B.m[1][col], B.m[2][col]};
            float x[3];

            LUSolve(LU, pivot, b, x);

            for (int row = 0; row < 3; ++row)
                K.m[row][col] = x[row];
        }

        return K;
    }
};