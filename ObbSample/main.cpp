// OBB (方向付き境界ボックス) の当たり判定サンプル (Win32 + GDI+)
//
// 2つのOBBを15本の軸に投影し、離れている軸 (分離軸) が1本でもあれば
// 「衝突なし」、すべての軸で重なっていれば「衝突」と判定する様子を3Dで表示します。
// 判定の処理は Obb.h にあります。
//
// 座標はXが右、Yが上、Zが奥に向かって増える左手系です。

#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <objidl.h>
#include <dwmapi.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <format>
#include <numbers>
#include <string>

// NOMINMAXを定義するとGDI+のヘッダーがmin/maxを見つけられないため補う
namespace Gdiplus
{
    using std::max;
    using std::min;
}
#include <gdiplus.h>

#include "Obb.h"

#pragma comment(lib, "gdiplus.lib")
#pragma comment(lib, "dwmapi.lib")

using namespace Gdiplus;
using Collision::AABB;
using Collision::AxisTest;
using Collision::kAxisCount;
using Collision::OBB;
using Collision::Vector3;

namespace
{
    // 画面はこの大きさを基準に設計し、ウィンドウサイズに合わせて拡大縮小する
    constexpr float kCanvasWidth = 1280.0f;
    constexpr float kCanvasHeight = 720.0f;

    // 左側の3D表示
    constexpr float kFieldLeft = 40.0f;
    constexpr float kFieldTop = 104.0f;
    constexpr float kFieldWidth = 640.0f;
    constexpr float kFieldHeight = 548.0f;

    // 右側のパネル
    constexpr float kPanelLeft = 700.0f;
    constexpr float kPanelWidth = 540.0f;

    // 15本の軸の一覧
    constexpr float kListTop = 104.0f;
    constexpr float kListHeight = 420.0f;
    constexpr float kRowTop = 140.0f;
    constexpr float kRowHeight = 25.0f;

    // 物体の位置と向き。角度の単位は度。
    struct Pose
    {
        Vector3 position;
        float yaw = 0.0f;   // Y軸周り
        float pitch = 0.0f; // X軸周り
        float roll = 0.0f;  // Z軸周り
    };

    constexpr Pose kPoseA = { { 0.0f, 0.0f, 0.0f }, 30.0f, 0.0f, 20.0f }; // 固定
    constexpr Vector3 kHalfSizeA = { 1.1f, 0.45f, 0.6f };
    constexpr Vector3 kHalfSizeB = { 1.2f, 0.35f, 0.35f };

    // 1～4キーで呼び出す配置
    constexpr Pose kPresets[] = {
        { { 0.9f, 0.4f, -0.3f }, -40.0f, 0.0f, 30.0f },   // 衝突
        { { -1.4f, 0.3f, -1.4f }, 35.0f, 0.0f, 0.0f },  // AABBだけが重なる
        { { 0.0f, 0.9f, 1.8f }, -35.0f, -5.0f, -25.0f },  // 外積の軸だけで離れている
        { { 0.8f, 0.4f, -0.4f }, 30.0f, 0.0f, 20.0f },    // 向きが同じで、外積の軸を作れない
    };

    constexpr float kMoveStep = 0.1f;
    constexpr float kRotateStep = 5.0f;
    constexpr float kMaxMove = 2.4f; // XとZの移動範囲
    constexpr float kMinHeight = -0.3f;
    constexpr float kMaxHeight = 1.8f;
    constexpr float kFollowSpeed = 3.0f; // 自動の軌道へ戻る速さ (1秒あたり)

    // カメラ
    constexpr float kStartYaw = 25.0f;
    constexpr float kStartPitch = 24.0f;
    constexpr float kCameraDistance = 12.0f;
    constexpr float kFocalLength = 760.0f;
    constexpr Vector3 kCameraTarget = { 0.0f, -0.1f, 0.0f };
    constexpr float kFloorY = -1.7f;
    constexpr float kFloorSize = 3.0f;

    // 自動で動くときの、Bの中心の軌道
    Vector3 AutoPosition(float time)
    {
        return { 1.9f * std::sin(time * 0.55f - 1.5f), 0.6f + 0.6f * std::sin(time * 0.8f + 0.5f),
            1.5f * std::sin(time * 0.4f + 0.6f) };
    }

    Pose StartPose()
    {
        return { AutoPosition(0.0f), -20.0f, 10.0f, 15.0f };
    }

    // 状態
    float g_time = 0.0f;
    Pose g_poseB = StartPose();
    bool g_paused = false;
    int g_selectedAxis = -1; // 3Dで表示する軸。-1なら自動で選ぶ。
    bool g_showAabb = true;
    float g_yaw = kStartYaw;     // 度
    float g_pitch = kStartPitch; // 度
    bool g_dragging = false;
    POINT g_dragPosition = {};

    const Color kBackgroundColor(255, 24, 27, 36);
    const Color kTextColor(255, 235, 238, 245);
    const Color kSubTextColor(255, 160, 168, 185);
    const Color kPanelColor(255, 36, 41, 54);
    const Color kLineColor(255, 74, 82, 102);
    const Color kAColor(255, 120, 220, 130);
    const Color kBColor(255, 84, 190, 255);
    const Color kHitColor(255, 255, 122, 105);
    const Color kOverlapColor(255, 255, 214, 92);
    const Color kSeparatedColor(255, 214, 150, 255);

    Color WithAlpha(const Color& color, BYTE alpha)
    {
        return Color(alpha, color.GetR(), color.GetG(), color.GetB());
    }

    // ------------------------------------------------------------
    // 判定
    // ------------------------------------------------------------
    // Z軸、X軸、Y軸の順に回す
    Vector3 Rotate(Vector3 v, const Pose& pose)
    {
        constexpr float toRadians = std::numbers::pi_v<float> / 180.0f;
        const auto rotate = [](float& p, float& q, float degrees)
        {
            const float c = std::cos(degrees * toRadians);
            const float s = std::sin(degrees * toRadians);
            const float rotated = p * c - q * s;
            q = p * s + q * c;
            p = rotated;
        };
        rotate(v.x, v.y, pose.roll);
        rotate(v.y, v.z, pose.pitch);
        rotate(v.z, v.x, pose.yaw);
        return v;
    }

    OBB MakeObb(const Pose& pose, const Vector3& halfSize)
    {
        return { pose.position,
            Rotate({ 1.0f, 0.0f, 0.0f }, pose),
            Rotate({ 0.0f, 1.0f, 0.0f }, pose),
            Rotate({ 0.0f, 0.0f, 1.0f }, pose),
            halfSize };
    }

    struct JudgeResult
    {
        OBB a;
        OBB b;
        AABB boundsA; // AとBを囲むAABB (比較用)
        AABB boundsB;
        std::array<AxisTest, kAxisCount> tests;
        int separatedCount = 0;
        int skippedCount = 0;
        int bestAxis = 0;     // すき間が最大の軸。なければ重なりが最小の軸。
        int shownAxis = 0;    // 3Dで表示する軸
        bool hitAabb = false;
        bool hitObb = false;
    };

    JudgeResult Judge()
    {
        JudgeResult result;
        result.a = MakeObb(kPoseA, kHalfSizeA);
        result.b = MakeObb(g_poseB, kHalfSizeB);
        result.boundsA = Collision::MakeBounds(result.a);
        result.boundsB = Collision::MakeBounds(result.b);
        result.hitAabb = Collision::Intersects(result.boundsA, result.boundsB);

        // ★ ここがポイント: 分離軸が1本でも見つかれば衝突なし、なければ衝突
        result.hitObb = Collision::Intersects(result.a, result.b);

        // 判定だけなら上の1行で済むが、画面に表示するために15本すべての結果を求めておく
        const auto axes = Collision::MakeCandidateAxes(result.a, result.b);
        for (int i = 0; i < kAxisCount; ++i)
        {
            result.tests[i] = Collision::TestAxis(result.a, result.b, axes[i]);
            const AxisTest& test = result.tests[i];
            result.separatedCount += test.IsSeparated() ? 1 : 0;
            result.skippedCount += test.skipped ? 1 : 0;
            if (!test.skipped && test.overlap < result.tests[result.bestAxis].overlap)
            {
                result.bestAxis = i;
            }
        }
        result.shownAxis = g_selectedAxis >= 0 ? g_selectedAxis : result.bestAxis;
        return result;
    }

    // ------------------------------------------------------------
    // 更新
    // ------------------------------------------------------------
    float WrapDegrees(float degrees)
    {
        return std::remainder(degrees, 360.0f);
    }

    void Update(float deltaTime)
    {
        if (g_paused)
        {
            return;
        }

        g_time += deltaTime;
        g_poseB.yaw = WrapDegrees(g_poseB.yaw + 24.0f * deltaTime);
        g_poseB.pitch = WrapDegrees(g_poseB.pitch + 9.0f * deltaTime);
        g_poseB.roll = WrapDegrees(g_poseB.roll + 15.0f * deltaTime);

        // キー操作で動かした後も急に飛ばないように、軌道へ一定の速さで近づける
        const Vector3 toTarget = AutoPosition(g_time) - g_poseB.position;
        const float distance = Collision::Length(toTarget);
        const float step = kFollowSpeed * deltaTime;
        g_poseB.position = g_poseB.position + toTarget * (distance > step ? step / distance : 1.0f);
    }

    void Reset()
    {
        g_time = 0.0f;
        g_poseB = StartPose();
        g_paused = false;
        g_selectedAxis = -1;
        g_showAabb = true;
        g_yaw = kStartYaw;
        g_pitch = kStartPitch;
    }

    // キーで動かしたときは、その位置で結果を確認できるように止めておく
    void MoveB(float x, float y, float z)
    {
        Vector3& position = g_poseB.position;
        position.x = std::clamp(position.x + x, -kMaxMove, kMaxMove);
        position.y = std::clamp(position.y + y, kMinHeight, kMaxHeight);
        position.z = std::clamp(position.z + z, -kMaxMove, kMaxMove);
        g_paused = true;
    }

    void RotateB(float yaw, float roll)
    {
        g_poseB.yaw = WrapDegrees(g_poseB.yaw + yaw);
        g_poseB.roll = WrapDegrees(g_poseB.roll + roll);
        g_paused = true;
    }

    void ApplyPreset(int index)
    {
        g_poseB = kPresets[index];
        g_selectedAxis = -1;
        g_paused = true;
    }

    // 表示する軸を、自動 → A0 → … → A2×B2 → 自動 の順に切り替える
    void SelectNextAxis(int direction)
    {
        constexpr int count = kAxisCount + 1; // 自動を含む
        g_selectedAxis = (g_selectedAxis + 1 + direction + count) % count - 1;
    }

    void RotateView(float yaw, float pitch)
    {
        g_yaw = WrapDegrees(g_yaw + yaw);
        g_pitch = std::clamp(g_pitch + pitch, 0.0f, 80.0f);
    }

    void OnKeyDown(HWND hwnd, WPARAM key)
    {
        switch (key)
        {
        case VK_LEFT:   MoveB(-kMoveStep, 0.0f, 0.0f); break;
        case VK_RIGHT:  MoveB(kMoveStep, 0.0f, 0.0f); break;
        case VK_UP:     MoveB(0.0f, 0.0f, kMoveStep); break;
        case VK_DOWN:   MoveB(0.0f, 0.0f, -kMoveStep); break;
        case 'W':       MoveB(0.0f, kMoveStep, 0.0f); break;
        case 'S':       MoveB(0.0f, -kMoveStep, 0.0f); break;
        case 'Q':       RotateB(-kRotateStep, 0.0f); break;
        case 'E':       RotateB(kRotateStep, 0.0f); break;
        case 'Z':       RotateB(0.0f, kRotateStep); break;
        case 'X':       RotateB(0.0f, -kRotateStep); break;
        case '1': case '2': case '3': case '4':
            ApplyPreset(static_cast<int>(key - '1'));
            break;
        case VK_TAB:    SelectNextAxis(GetKeyState(VK_SHIFT) < 0 ? -1 : 1); break;
        case 'A':       g_selectedAxis = -1; break;
        case 'V':       g_showAabb = !g_showAabb; break;
        case VK_SPACE:  g_paused = !g_paused; break;
        case 'R':       Reset(); break;
        case VK_ESCAPE: DestroyWindow(hwnd); break;
        }
    }

    // ------------------------------------------------------------
    // 画面の拡大縮小 (縦横比を保って中央に表示)
    // ------------------------------------------------------------
    struct ViewTransform
    {
        float scale = 1.0f;
        float offsetX = 0.0f;
        float offsetY = 0.0f;

        PointF ToCanvas(POINT position) const
        {
            return PointF((position.x - offsetX) / scale, (position.y - offsetY) / scale);
        }
    };

    ViewTransform GetViewTransform(HWND hwnd)
    {
        RECT rect;
        GetClientRect(hwnd, &rect);
        const float width = static_cast<float>(rect.right);
        const float height = static_cast<float>(rect.bottom);

        ViewTransform view;
        view.scale = std::max(std::min(width / kCanvasWidth, height / kCanvasHeight), 0.001f);
        view.offsetX = (width - kCanvasWidth * view.scale) * 0.5f;
        view.offsetY = (height - kCanvasHeight * view.scale) * 0.5f;
        return view;
    }

    // 一覧の行をクリックすると、その軸を表示する。もう一度クリックすると自動に戻る。
    void OnClickList(const PointF& position)
    {
        const RectF rows(kPanelLeft, kRowTop, kPanelWidth, kRowHeight * kAxisCount);
        if (rows.Contains(position))
        {
            const int index = std::min(static_cast<int>((position.Y - kRowTop) / kRowHeight), kAxisCount - 1);
            g_selectedAxis = g_selectedAxis == index ? -1 : index;
        }
    }

    // ------------------------------------------------------------
    // カメラ (3Dの座標を画面の座標に変換する)
    // ------------------------------------------------------------
    struct Camera
    {
        Vector3 position;
        Vector3 right;
        Vector3 up;
        Vector3 forward;

        PointF Project(const Vector3& p) const
        {
            const Vector3 v = p - position;
            const float scale = kFocalLength / Collision::Dot(v, forward);
            return PointF(
                kFieldLeft + kFieldWidth * 0.5f + Collision::Dot(v, right) * scale,
                kFieldTop + kFieldHeight * 0.5f - Collision::Dot(v, up) * scale);
        }
    };

    Camera GetCamera()
    {
        constexpr float toRadians = std::numbers::pi_v<float> / 180.0f;
        const float yaw = g_yaw * toRadians;
        const float pitch = g_pitch * toRadians;
        const Vector3 back = {
            std::sin(yaw) * std::cos(pitch), std::sin(pitch), -std::cos(yaw) * std::cos(pitch) };

        Camera camera;
        camera.position = kCameraTarget + back * kCameraDistance;
        camera.forward = back * -1.0f;
        camera.right = { std::cos(yaw), 0.0f, std::sin(yaw) };
        camera.up = Collision::Cross(camera.forward, camera.right);
        return camera;
    }

    // ------------------------------------------------------------
    // 描画
    // ------------------------------------------------------------
    void DrawTextAt(Graphics& g, const std::wstring& text, float x, float y, float size,
        const Color& color, StringAlignment align = StringAlignmentNear, INT style = FontStyleRegular)
    {
        const Font font(L"Yu Gothic UI", size, style, UnitPixel);
        const SolidBrush brush(color);
        StringFormat format(StringFormat::GenericTypographic());
        format.SetAlignment(align);
        g.DrawString(text.c_str(), -1, &font, PointF(x, y), &format, &brush);
    }

    // 軸の名前。A0～A2、B0～B2、A0×B0～A2×B2。
    std::wstring AxisName(int index)
    {
        if (index < 6)
        {
            return std::format(L"{}{}", index < 3 ? L"A" : L"B", index % 3);
        }
        return std::format(L"A{} × B{}", (index - 6) / 3, (index - 6) % 3);
    }

    // 1本の軸の結果を表す文字列
    std::wstring AxisState(const AxisTest& test)
    {
        if (test.skipped)
        {
            return L"平行なので省略";
        }
        if (test.IsSeparated())
        {
            return std::format(L"すき間 {:.2f}", -test.overlap);
        }
        return std::format(L"重なり {:.2f}", std::max(test.overlap, 0.0f));
    }

    void DrawLine3D(Graphics& g, const Pen& pen, const Camera& camera, const Vector3& from, const Vector3& to)
    {
        g.DrawLine(&pen, camera.Project(from), camera.Project(to));
    }

    void FillQuad3D(Graphics& g, const Color& color, const Camera& camera, const Vector3 (&corners)[4])
    {
        const PointF points[] = {
            camera.Project(corners[0]), camera.Project(corners[1]), camera.Project(corners[2]), camera.Project(corners[3]) };
        const SolidBrush brush(color);
        g.FillPolygon(&brush, points, 4);
    }

    OBB ToOBB(const AABB& box)
    {
        return { (box.min + box.max) * 0.5f,
            { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f }, (box.max - box.min) * 0.5f };
    }

    // 箱の6面のうち、カメラに向いている面 (front = true) か、裏側の面だけを描く
    void DrawBoxFaces(Graphics& g, const Camera& camera, const OBB& box, bool front, const Color& fill, const Pen& edge)
    {
        // 中心から各面の中央までのベクトル
        const Vector3 extents[3] = {
            box.axisX * box.halfSize.x, box.axisY * box.halfSize.y, box.axisZ * box.halfSize.z };
        const Vector3 axes[3] = { box.axisX, box.axisY, box.axisZ };
        for (int i = 0; i < 6; ++i)
        {
            const int axis = i / 2;
            const float sign = i % 2 == 0 ? 1.0f : -1.0f;
            const Vector3 normal = axes[axis] * sign;
            const Vector3 center = box.center + extents[axis] * sign;
            if ((Collision::Dot(normal, camera.position - center) > 0.0f) != front)
            {
                continue;
            }

            const Vector3 u = extents[(axis + 1) % 3];
            const Vector3 v = extents[(axis + 2) % 3];
            const Vector3 corners[4] = { center + u + v, center - u + v, center - u - v, center + u - v };

            // 面の向きで明るさを少し変えて、立体に見えるようにする
            const float light = 0.72f + 0.28f * std::abs(normal.y) + 0.12f * std::abs(normal.x);
            const auto shade = [&](BYTE value) { return static_cast<BYTE>(std::min(value * light, 255.0f)); };
            FillQuad3D(g, Color(fill.GetA(), shade(fill.GetR()), shade(fill.GetG()), shade(fill.GetB())), camera, corners);
            for (int k = 0; k < 4; ++k)
            {
                DrawLine3D(g, edge, camera, corners[k], corners[(k + 1) % 4]);
            }
        }
    }

    // 床の格子
    void DrawFloor(Graphics& g, const Camera& camera)
    {
        const Pen grid(WithAlpha(kLineColor, 120), 1.0f);
        for (int i = -3; i <= 3; ++i)
        {
            const float p = static_cast<float>(i);
            DrawLine3D(g, grid, camera, { p, kFloorY, -kFloorSize }, { p, kFloorY, kFloorSize });
            DrawLine3D(g, grid, camera, { -kFloorSize, kFloorY, p }, { kFloorSize, kFloorY, p });
        }
    }

    // 箱の頂点のうち、directionの方向に最も出ているもの
    Vector3 SupportPoint(const OBB& box, const Vector3& direction)
    {
        const auto side = [&](const Vector3& axis, float halfSize)
        {
            return axis * (Collision::Dot(axis, direction) > 0.0f ? halfSize : -halfSize);
        };
        return box.center + side(box.axisX, box.halfSize.x) + side(box.axisY, box.halfSize.y) + side(box.axisZ, box.halfSize.z);
    }

    // 表示中の軸と、そこへ投影した2つの箱の区間を描く
    void DrawProjection(Graphics& g, const Camera& camera, const JudgeResult& result)
    {
        const AxisTest& test = result.tests[result.shownAxis];
        if (test.skipped)
        {
            return;
        }

        // 軸は平行移動しても投影の結果が変わらないので、箱と重ならないように画面の下側へずらす
        Vector3 down = Collision::Cross(test.axis, camera.forward);
        const float length = Collision::Length(down);
        if (length < 0.05f)
        {
            return; // 軸を真正面から見ているので、点にしか見えない
        }
        down = down * ((Collision::Dot(down, camera.up) > 0.0f ? -1.0f : 1.0f) / length);
        const Vector3 origin = result.a.center + down * 2.1f;
        const auto pointAt = [&](float value, float shift) { return origin + test.axis * value + down * shift; };

        const Pen axisPen(kSubTextColor, 1.5f);
        DrawLine3D(g, axisPen, camera, pointAt(-3.4f, 0.0f), pointAt(3.4f, 0.0f));
        const PointF label = camera.Project(pointAt(3.4f, 0.0f));
        DrawTextAt(g, AxisName(result.shownAxis), std::clamp(label.X, kFieldLeft + 40.0f, kFieldLeft + kFieldWidth - 40.0f),
            std::clamp(label.Y - 28.0f, kFieldTop + 40.0f, kFieldTop + kFieldHeight - 60.0f),
            17.0f, kTextColor, StringAlignmentCenter, FontStyleBold);

        // 箱の端の頂点から、軸へ垂線を下ろす
        const auto drawInterval = [&](const OBB& box, float center, float radius, float shift, const Color& color)
        {
            Pen dropPen(WithAlpha(color, 130), 1.2f);
            dropPen.SetDashStyle(DashStyleDot);
            DrawLine3D(g, dropPen, camera, SupportPoint(box, test.axis * -1.0f), pointAt(center - radius, shift));
            DrawLine3D(g, dropPen, camera, SupportPoint(box, test.axis), pointAt(center + radius, shift));
            DrawLine3D(g, Pen(color, 6.0f), camera, pointAt(center - radius, shift), pointAt(center + radius, shift));
        };
        drawInterval(result.a, 0.0f, test.radiusA, 0.0f, kAColor);
        drawInterval(result.b, test.distance, test.radiusB, 0.14f, kBColor);

        // 重なっている区間は黄色、すき間は紫
        const float start = std::max(-test.radiusA, test.distance - test.radiusB);
        const float end = std::min(test.radiusA, test.distance + test.radiusB);
        const Pen statePen(test.IsSeparated() ? kSeparatedColor : kOverlapColor, 7.0f);
        DrawLine3D(g, statePen, camera, pointAt(start, 0.28f), pointAt(end, 0.28f));
    }

    // 2つの箱の間を通る、分離軸に垂直な面
    void DrawSeparatingPlane(Graphics& g, const Camera& camera, const JudgeResult& result, const AxisTest& test)
    {
        const float sign = test.distance > 0.0f ? 1.0f : -1.0f;
        const float middle = sign * (test.radiusA - test.overlap * 0.5f);
        const Vector3 between = (result.b.center - result.a.center) * 0.5f;
        const Vector3 center = result.a.center + between + test.axis * (middle - Collision::Dot(between, test.axis));

        Vector3 u = Collision::Cross(test.axis, { 0.0f, 1.0f, 0.0f });
        if (Collision::Length(u) < 0.05f)
        {
            u = Collision::Cross(test.axis, { 1.0f, 0.0f, 0.0f });
        }
        u = u * (1.3f / Collision::Length(u));
        const Vector3 v = Collision::Cross(test.axis, u);
        const Vector3 corners[4] = { center + u + v, center - u + v, center - u - v, center + u - v };
        FillQuad3D(g, WithAlpha(kSeparatedColor, 46), camera, corners);
        const Pen edge(WithAlpha(kSeparatedColor, 170), 1.5f);
        for (int i = 0; i < 4; ++i)
        {
            DrawLine3D(g, edge, camera, corners[i], corners[(i + 1) % 4]);
        }
    }

    // 左側: 3D表示
    void DrawField(Graphics& g, const JudgeResult& result)
    {
        const RectF field(kFieldLeft, kFieldTop, kFieldWidth, kFieldHeight);
        const SolidBrush panel(kPanelColor);
        g.FillRectangle(&panel, field);

        const GraphicsState state = g.Save();
        g.SetClip(field);

        const Camera camera = GetCamera();
        DrawFloor(g, camera);
        DrawProjection(g, camera, result);

        const auto drawBox = [&](const OBB& box, const AABB& bounds, const Color& color)
        {
            Pen boundsPen(WithAlpha(color, 110), 1.2f);
            boundsPen.SetDashStyle(DashStyleDash);
            const Color noFill(0, 0, 0, 0);
            const Color fill = result.hitObb ? kHitColor : color;
            if (g_showAabb)
            {
                DrawBoxFaces(g, camera, ToOBB(bounds), false, noFill, boundsPen);
            }
            DrawBoxFaces(g, camera, box, false, WithAlpha(fill, 40), Pen(WithAlpha(color, 90), 1.5f));
            DrawBoxFaces(g, camera, box, true, WithAlpha(fill, 110), Pen(color, 2.5f));
            if (g_showAabb)
            {
                DrawBoxFaces(g, camera, ToOBB(bounds), true, noFill, boundsPen);
            }
        };

        // 離れているときは、2つを分ける面のどちら側にカメラがあるかで、描く順番が決まる
        const AxisTest& shown = result.tests[result.shownAxis];
        const AxisTest& dividing = shown.IsSeparated() ? shown : result.tests[result.bestAxis];
        bool isBInFront = Collision::Length(camera.position - result.b.center) < Collision::Length(camera.position - result.a.center);
        if (dividing.IsSeparated())
        {
            const float sign = dividing.distance > 0.0f ? 1.0f : -1.0f;
            const float middle = dividing.radiusA - dividing.overlap * 0.5f;
            isBInFront = Collision::Dot(camera.position - result.a.center, dividing.axis) * sign > middle;
        }

        const auto drawA = [&] { drawBox(result.a, result.boundsA, kAColor); };
        const auto drawB = [&] { drawBox(result.b, result.boundsB, kBColor); };
        isBInFront ? drawA() : drawB();
        if (shown.IsSeparated())
        {
            DrawSeparatingPlane(g, camera, result, shown);
        }
        isBInFront ? drawB() : drawA();

        const PointF nameA = camera.Project(result.a.center);
        const PointF nameB = camera.Project(result.b.center);
        DrawTextAt(g, L"A", nameA.X, nameA.Y - 14.0f, 22.0f, kTextColor, StringAlignmentCenter, FontStyleBold);
        DrawTextAt(g, L"B", nameB.X, nameB.Y - 14.0f, 22.0f, kTextColor, StringAlignmentCenter, FontStyleBold);

        g.Restore(state);

        // 凡例
        const float legendY = kFieldTop + 12.0f;
        DrawTextAt(g, L"■ A（固定）", kFieldLeft + 16.0f, legendY, 16.0f, kAColor);
        DrawTextAt(g, L"■ B（動く箱）", kFieldLeft + 116.0f, legendY, 16.0f, kBColor);
        DrawTextAt(g, L"■ 重なり", kFieldLeft + 232.0f, legendY, 16.0f, kOverlapColor);
        DrawTextAt(g, L"■ すき間・分離面", kFieldLeft + 316.0f, legendY, 16.0f, kSeparatedColor);
        if (g_showAabb)
        {
            DrawTextAt(g, L"破線：囲むAABB", kFieldLeft + kFieldWidth - 16.0f, legendY, 16.0f, kSubTextColor, StringAlignmentFar);
        }
        DrawTextAt(g, std::format(L"表示中の軸：{}（{}）　{}", AxisName(result.shownAxis),
            g_selectedAxis < 0 ? L"自動" : L"選択中", AxisState(shown)),
            kFieldLeft + 16.0f, kFieldTop + kFieldHeight - 32.0f, 16.0f, kTextColor);
    }

    // 右上: 15本の軸の一覧
    void DrawAxisList(Graphics& g, const JudgeResult& result)
    {
        constexpr float barLeft = kPanelLeft + 104.0f;
        constexpr float barWidth = 290.0f;
        constexpr float range = 4.6f; // 表示する座標の範囲 (±)
        const SolidBrush panel(kPanelColor);
        g.FillRectangle(&panel, kPanelLeft, kListTop, kPanelWidth, kListHeight);
        DrawTextAt(g, L"15本の軸に投影した、AとBの区間", kPanelLeft + 20.0f, kListTop + 9.0f, 16.0f, kTextColor);

        const auto toX = [&](float value) { return barLeft + barWidth * (value + range) / (range * 2.0f); };
        const SolidBrush brushA(kAColor);
        const SolidBrush brushB(kBColor);
        const SolidBrush overlapBrush(WithAlpha(kOverlapColor, 80));
        const SolidBrush gapBrush(WithAlpha(kSeparatedColor, 110));
        const SolidBrush selectedBrush(Color(255, 58, 66, 88));
        const Pen linePen(kLineColor, 1.0f);
        for (int i = 0; i < kAxisCount; ++i)
        {
            const AxisTest& test = result.tests[i];
            const float y = kRowTop + kRowHeight * i;
            if (i == result.shownAxis)
            {
                g.FillRectangle(&selectedBrush, kPanelLeft + 8.0f, y, kPanelWidth - 16.0f, kRowHeight);
            }
            if (i == 3 || i == 6)
            {
                g.DrawLine(&linePen, kPanelLeft + 8.0f, y, kPanelLeft + kPanelWidth - 8.0f, y);
            }

            const Color color = test.skipped ? kSubTextColor : test.IsSeparated() ? kSeparatedColor : kOverlapColor;
            DrawTextAt(g, AxisName(i), kPanelLeft + 20.0f, y + 2.0f, 16.0f, test.skipped ? kSubTextColor : kTextColor,
                StringAlignmentNear, FontStyleBold);
            DrawTextAt(g, AxisState(test), kPanelLeft + kPanelWidth - 20.0f, y + 2.0f, 16.0f, color,
                StringAlignmentFar, FontStyleBold);
            if (test.skipped)
            {
                continue;
            }

            const float left = toX(std::max(-test.radiusA, test.distance - test.radiusB));
            const float right = toX(std::min(test.radiusA, test.distance + test.radiusB));
            g.FillRectangle(test.IsSeparated() ? &gapBrush : &overlapBrush,
                std::min(left, right), y + 2.0f, std::abs(right - left), kRowHeight - 4.0f);
            g.FillRectangle(&brushA, toX(-test.radiusA), y + 5.0f, toX(test.radiusA) - toX(-test.radiusA), 6.0f);
            g.FillRectangle(&brushB, toX(test.distance - test.radiusB), y + 14.0f,
                toX(test.radiusB) - toX(-test.radiusB), 6.0f);
        }
    }

    // 右下: 判定結果
    void DrawResults(Graphics& g, const JudgeResult& result)
    {
        constexpr float top = 536.0f;
        const SolidBrush panel(kPanelColor);
        g.FillRectangle(&panel, kPanelLeft, top, kPanelWidth, 116.0f);

        const auto drawRow = [&](int row, const wchar_t* name, const std::wstring& note,
            const std::wstring& value, const Color& color)
        {
            const float y = top + 10.0f + 34.0f * row;
            DrawTextAt(g, name, kPanelLeft + 20.0f, y + 2.0f, 18.0f, kTextColor);
            DrawTextAt(g, note, kPanelLeft + 160.0f, y + 4.0f, 16.0f, kSubTextColor);
            DrawTextAt(g, value, kPanelLeft + kPanelWidth - 20.0f, y, 21.0f, color, StringAlignmentFar, FontStyleBold);
        };

        drawRow(0, L"離れている軸", L"1本でもあれば衝突なし",
            std::format(L"{} / {}", result.separatedCount, kAxisCount - result.skippedCount),
            result.separatedCount > 0 ? kSeparatedColor : kOverlapColor);
        drawRow(1, L"OBBの判定", L"SAT（分離軸定理）", result.hitObb ? L"衝突" : L"衝突なし", result.hitObb ? kHitColor : kBColor);
        drawRow(2, L"AABBの判定", L"比較用（破線の箱）", result.hitAabb ? L"重なっている" : L"離れている",
            result.hitAabb ? kOverlapColor : kBColor);
    }

    void DrawScene(Graphics& g)
    {
        const JudgeResult result = Judge();

        DrawTextAt(g, L"OBBの当たり判定サンプル", 40.0f, 18.0f, 30.0f, kTextColor, StringAlignmentNear, FontStyleBold);
        const bool isAabbOnly = result.hitAabb && !result.hitObb;
        DrawTextAt(g, isAabbOnly ? L"AABBは重なっていますが、分離軸があるのでOBBは衝突していません。"
            : result.hitObb ? L"分離軸が見つからないので、2つの箱は衝突しています。"
            : L"離れている軸（分離軸）が1本でもあれば、2つの箱は衝突していません。",
            40.0f, 62.0f, 17.0f, kSubTextColor);
        DrawTextAt(g, result.hitObb ? L"衝突" : L"衝突なし", 1240.0f, 14.0f, 36.0f,
            result.hitObb ? kHitColor : kBColor, StringAlignmentFar, FontStyleBold);
        if (g_paused)
        {
            DrawTextAt(g, L"[一時停止中]", 1240.0f, 62.0f, 17.0f, kSubTextColor, StringAlignmentFar);
        }

        DrawField(g, result);
        DrawAxisList(g, result);
        DrawResults(g, result);

        DrawTextAt(g, L"1: 衝突　　2: AABBだけ重なる　　3: 外積の軸で分離　　4: 向きが同じ　　Tab / 行をクリック: 軸を選ぶ　　A: 軸を自動で選ぶ　　V: AABBの表示",
            40.0f, 662.0f, 16.0f, kSubTextColor);
        DrawTextAt(g, L"ドラッグ: 視点　　←→: X　　↑↓: Z　　W/S: Y　　Q/E・Z/X: Bを回す　　Space: 一時停止 / 再開　　R: 最初から　　Esc: 終了",
            40.0f, 686.0f, 16.0f, kSubTextColor);
    }

    void OnPaint(HWND hwnd)
    {
        PAINTSTRUCT ps;
        const HDC hdc = BeginPaint(hwnd, &ps);

        RECT rect;
        GetClientRect(hwnd, &rect);
        const int width = rect.right;
        const int height = rect.bottom;

        if (width > 0 && height > 0)
        {
            // ちらつき防止のため、裏画面に描いてからまとめて転送する
            const HDC backDc = CreateCompatibleDC(hdc);
            const HBITMAP backBitmap = CreateCompatibleBitmap(hdc, width, height);
            const HGDIOBJ oldBitmap = SelectObject(backDc, backBitmap);
            {
                Graphics g(backDc);
                g.SetSmoothingMode(SmoothingModeAntiAlias);
                g.SetTextRenderingHint(TextRenderingHintAntiAlias);
                g.Clear(kBackgroundColor);

                const ViewTransform view = GetViewTransform(hwnd);
                g.TranslateTransform(view.offsetX, view.offsetY);
                g.ScaleTransform(view.scale, view.scale);
                DrawScene(g);
            }
            BitBlt(hdc, 0, 0, width, height, backDc, 0, 0, SRCCOPY);

            SelectObject(backDc, oldBitmap);
            DeleteObject(backBitmap);
            DeleteDC(backDc);
        }

        EndPaint(hwnd, &ps);
    }

    // ------------------------------------------------------------
    // ウィンドウ
    // ------------------------------------------------------------
    LRESULT CALLBACK WindowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam)
    {
        switch (message)
        {
        case WM_KEYDOWN:
            OnKeyDown(hwnd, wParam);
            return 0;
        case WM_LBUTTONDOWN:
        {
            const POINT position = { GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam) };
            const PointF canvasPosition = GetViewTransform(hwnd).ToCanvas(position);
            OnClickList(canvasPosition);
            if (RectF(kFieldLeft, kFieldTop, kFieldWidth, kFieldHeight).Contains(canvasPosition))
            {
                g_dragging = true;
                g_dragPosition = position;
                SetCapture(hwnd);
            }
            return 0;
        }
        case WM_MOUSEMOVE:
            if (g_dragging)
            {
                const POINT position = { GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam) };
                const float degreesPerPixel = 0.4f / GetViewTransform(hwnd).scale;
                RotateView((g_dragPosition.x - position.x) * degreesPerPixel,
                    (position.y - g_dragPosition.y) * degreesPerPixel);
                g_dragPosition = position;
            }
            return 0;
        case WM_LBUTTONUP:
            if (g_dragging)
            {
                ReleaseCapture();
            }
            return 0;
        case WM_CAPTURECHANGED:
            g_dragging = false;
            return 0;
        case WM_PAINT:
            OnPaint(hwnd);
            return 0;
        case WM_ERASEBKGND:
            return 1; // 背景も裏画面で描くので消去しない
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
        }
        return DefWindowProcW(hwnd, message, wParam, lParam);
    }

    HWND CreateMainWindow(HINSTANCE instance)
    {
        WNDCLASSEXW wc = { sizeof(wc) };
        wc.style = CS_HREDRAW | CS_VREDRAW;
        wc.lpfnWndProc = WindowProc;
        wc.hInstance = instance;
        wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
        wc.lpszClassName = L"ObbSampleWindow";
        if (!RegisterClassExW(&wc))
        {
            return nullptr;
        }

        // 描画領域が1280x720 (画面の拡大率を考慮) になるウィンドウサイズを求める
        const UINT dpi = GetDpiForSystem();
        RECT rect = { 0, 0,
            MulDiv(static_cast<int>(kCanvasWidth), dpi, 96),
            MulDiv(static_cast<int>(kCanvasHeight), dpi, 96) };
        AdjustWindowRectExForDpi(&rect, WS_OVERLAPPEDWINDOW, FALSE, 0, dpi);

        return CreateWindowExW(0, wc.lpszClassName, L"OBBの当たり判定サンプル", WS_OVERLAPPEDWINDOW,
            CW_USEDEFAULT, CW_USEDEFAULT, rect.right - rect.left, rect.bottom - rect.top,
            nullptr, nullptr, instance, nullptr);
    }

    int RunMainLoop(HWND hwnd)
    {
        using Clock = std::chrono::steady_clock;
        auto previousTime = Clock::now();

        while (true)
        {
            MSG msg;
            while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE))
            {
                if (msg.message == WM_QUIT)
                {
                    return static_cast<int>(msg.wParam);
                }
                TranslateMessage(&msg);
                DispatchMessageW(&msg);
            }

            // 前のフレームからの経過秒数。ウィンドウ移動中などで
            // 長く止まったときに値が飛ばないよう、上限を設ける。
            const auto currentTime = Clock::now();
            const float deltaTime = std::chrono::duration<float>(currentTime - previousTime).count();
            previousTime = currentTime;
            Update(std::min(deltaTime, 0.1f));

            InvalidateRect(hwnd, nullptr, FALSE);
            UpdateWindow(hwnd);

            // 画面の更新タイミングまで待つ
            if (FAILED(DwmFlush()))
            {
                Sleep(16);
            }
        }
    }
}

int WINAPI wWinMain(_In_ HINSTANCE instance, _In_opt_ HINSTANCE, _In_ PWSTR, _In_ int showCommand)
{
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);

    ULONG_PTR gdiplusToken = 0;
    const GdiplusStartupInput startupInput;
    if (GdiplusStartup(&gdiplusToken, &startupInput, nullptr) != Ok)
    {
        return 1;
    }

    int result = 1;
    if (const HWND hwnd = CreateMainWindow(instance))
    {
        ShowWindow(hwnd, showCommand);
        result = RunMainLoop(hwnd);
    }

    GdiplusShutdown(gdiplusToken);
    return result;
}
