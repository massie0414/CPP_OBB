// OBB (方向付き境界ボックス) の当たり判定
#pragma once

#include <array>
#include <cmath>

namespace Collision
{
    struct Vector3
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    inline Vector3 operator+(const Vector3& a, const Vector3& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
    inline Vector3 operator-(const Vector3& a, const Vector3& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
    inline Vector3 operator*(const Vector3& v, float s) { return { v.x * s, v.y * s, v.z * s }; }

    // 内積
    inline float Dot(const Vector3& a, const Vector3& b)
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    // 外積
    inline Vector3 Cross(const Vector3& a, const Vector3& b)
    {
        return {
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x };
    }

    inline float Length(const Vector3& v)
    {
        return std::sqrt(Dot(v, v));
    }

    // ------------------------------------------------------------
    // OBB: 物体の向きに合わせて回転できる箱
    // ------------------------------------------------------------
    struct OBB
    {
        Vector3 center;
        Vector3 axisX; // 箱の向き (互いに直交する単位ベクトル)
        Vector3 axisY;
        Vector3 axisZ;
        Vector3 halfSize; // axisX、axisY、axisZ方向の大きさの半分
    };

    // ------------------------------------------------------------
    // SAT (分離軸定理)
    // ------------------------------------------------------------
    inline constexpr int kAxisCount = 15;

    // 外積の長さがこれより小さければ、辺同士がほぼ平行とみなす
    inline constexpr float kParallelEpsilon = 0.001f;

    // 浮動小数点誤差の許容値。これ以下のすき間は接触とみなす。
    inline constexpr float kContactEpsilon = 0.00001f;

    // 分離軸の候補。順番は A0～A2、B0～B2、A0×B0、A0×B1、…、A2×B2。
    // 辺同士がほぼ平行で外積から軸を作れない場合は、ゼロベクトルを入れる。
    inline std::array<Vector3, kAxisCount> MakeCandidateAxes(const OBB& a, const OBB& b)
    {
        const Vector3 axesA[3] = { a.axisX, a.axisY, a.axisZ };
        const Vector3 axesB[3] = { b.axisX, b.axisY, b.axisZ };

        std::array<Vector3, kAxisCount> axes;
        for (int i = 0; i < 3; ++i)
        {
            axes[i] = axesA[i];
            axes[3 + i] = axesB[i];
            for (int j = 0; j < 3; ++j)
            {
                const Vector3 cross = Cross(axesA[i], axesB[j]);
                const float length = Length(cross);
                axes[6 + i * 3 + j] = length < kParallelEpsilon ? Vector3{} : cross * (1.0f / length);
            }
        }
        return axes;
    }

    // 箱を軸 (単位ベクトル) に投影した区間の、長さの半分
    inline float ProjectRadius(const OBB& box, const Vector3& axis)
    {
        return box.halfSize.x * std::abs(Dot(box.axisX, axis))
             + box.halfSize.y * std::abs(Dot(box.axisY, axis))
             + box.halfSize.z * std::abs(Dot(box.axisZ, axis));
    }

    // 1本の軸に2つの箱を投影した結果
    struct AxisTest
    {
        Vector3 axis;
        bool skipped = false;  // 軸を作れないので調べない
        float distance = 0.0f; // Aの中心から見た、Bの中心の位置
        float radiusA = 0.0f;
        float radiusB = 0.0f;
        float overlap = 0.0f;  // 重なりの長さ。負ならすき間の大きさ。

        bool IsSeparated() const { return !skipped && overlap < -kContactEpsilon; }
    };

    inline AxisTest TestAxis(const OBB& a, const OBB& b, const Vector3& axis)
    {
        AxisTest test;
        test.axis = axis;
        test.skipped = Dot(axis, axis) == 0.0f;
        if (!test.skipped)
        {
            test.distance = Dot(b.center - a.center, axis);
            test.radiusA = ProjectRadius(a, axis);
            test.radiusB = ProjectRadius(b, axis);
            test.overlap = test.radiusA + test.radiusB - std::abs(test.distance);
        }
        return test;
    }

    // OBB同士の当たり判定。離れている軸が1本でもあれば衝突していない。
    // 境界がちょうど接している場合も衝突とみなす。
    inline bool Intersects(const OBB& a, const OBB& b)
    {
        for (const Vector3& axis : MakeCandidateAxes(a, b))
        {
            if (TestAxis(a, b, axis).IsSeparated())
            {
                return false; // 分離軸が見つかったので、残りの軸は調べなくてよい
            }
        }
        return true;
    }

    // ------------------------------------------------------------
    // AABB: 座標軸に平行な箱 (OBBとの比較用)
    // ------------------------------------------------------------
    struct AABB
    {
        Vector3 min;
        Vector3 max;
    };

    // OBBをちょうど囲むAABB。箱が回転すると大きさが変わる。
    inline AABB MakeBounds(const OBB& box)
    {
        const Vector3 extent = {
            ProjectRadius(box, { 1.0f, 0.0f, 0.0f }),
            ProjectRadius(box, { 0.0f, 1.0f, 0.0f }),
            ProjectRadius(box, { 0.0f, 0.0f, 1.0f }) };
        return { box.center - extent, box.center + extent };
    }

    inline bool Intersects(const AABB& a, const AABB& b)
    {
        return a.min.x <= b.max.x && a.max.x >= b.min.x &&
               a.min.y <= b.max.y && a.max.y >= b.min.y &&
               a.min.z <= b.max.z && a.max.z >= b.min.z;
    }
}
