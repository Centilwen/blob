// 桌面软体球：GLFW + GLAD + GLM + stb_image + miniaudio，单文件
// 物理：二维有限元（三角形单元 + Neo-Hookean 材料），压扁、鼓起、拉长、滚动都是算出来的
//
// 结构（从上到下）：
//   cfg            所有可调参数
//   SoftBody       物理
//   Expression     表情状态机
//   buildBallMesh  物理状态 → 网格
//   Renderer       OpenGL 绘制和贴图
//   OverlayWindow  GLFW 透明窗口与输入
//   VoiceSlider    形变 → 音调（变声滑块）
//   LaughPlayer    笑声
//   App            组装以上模块、主循环
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
#define MINIAUDIO_IMPLEMENTATION
#include "miniaudio.h"
#include <dwmapi.h>  // DwmFlush（windows.h 已由 miniaudio 引入）
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <deque>
#include <functional>
#include <thread>
#include <utility>
#include <vector>
using glm::vec2;

// ============================================================
// 可调参数
// ============================================================
namespace cfg {

// 形状与窗口
constexpr float R   = 80.0f;   // 半径（像素）
constexpr float WIN = 280.0f;  // 窗口边长，要比直径大，留出变形空间

// 材料（有限元；密度取 1，刚度单位是 像素²/秒²）
constexpr float MU      = 8.0e6f; // 剪切刚度：越小越软，越容易拉长压扁
constexpr float LAMBDA  = 6.0e7f; // 面积刚度：越大越保面积，压扁时别处鼓得越明显
constexpr float SQUASH_LIMIT = 0.6f;    // 单元面积压到静止时的这个比例以下……
constexpr float SQUASH_STIFF = 1.2e8f;  // ……就额外往回顶：防止硬挤时网格翻面、折在一起

// 物理
constexpr float GRAVITY    = 2500.0f; // 像素/秒²
constexpr float DAMP       = 0.6f;    // 空气阻尼（与帧率无关）
constexpr float WALL_E     = 0.35f;   // 墙和普通地面的弹性
constexpr float TRAMP_E    = 0.85f;   // 任务栏跳床的弹性
constexpr float TRAMP_KICK = 350.0f;  // 跳床额外向上的速度
constexpr float TRAMP_MIN  = 150.0f;  // 整个球下落快过它，跳床才弹
constexpr float VMAX       = 4500.0f; // 速度上限，防止跳床无限加速
constexpr float INNER_DAMP = 0.12f;   // 内部阻尼：吃掉形变振动的能量，越大越像面团、越不弹
constexpr float FRICTION   = 0.9f;    // 贴墙/地面时的切向摩擦
constexpr float H          = 1.0f / 480.0f; // 固定物理步长：手感不随帧率变化
constexpr int   SUBSTEP_DIV = 4;      // 每个固定步长细分 (外圈节点数 / 它) 次：显式积分的稳定性要求，调硬材料时改小
constexpr float MAX_FRAME_DT = 0.1f;  // 单帧最多模拟这么久，卡顿后不会一下子追太多步
constexpr float MAX_STRETCH = 1.5f;   // 节点离质心最远几倍半径：防止拉出窗口被裁掉

// 网格精度（最外圈节点数）：启动时按这台电脑实测的计算速度连续取值，不分档
constexpr int   DETAIL         = 0;     // 0 = 自动；想固定精度就填一个节点数
constexpr int   DETAIL_MIN     = 24;
constexpr int   DETAIL_MAX     = 64;    // 球直径只有 160 像素，再密看不出差别
constexpr float PHYSICS_BUDGET = 0.05f; // 物理最多占一个 CPU 核心的这个比例（约每帧 0.8 毫秒）

// 鼠标拖拽
constexpr float GRAB_K          = 110.0f;  // 鼠标拉力系数：越大越跟手
constexpr float GRAB_ZETA       = 0.7f;    // 相对鼠标速度的阻尼（0 = 像橡皮筋来回晃，1 = 几乎不晃）
constexpr float GRAB_MAX        = 120000.f;// 鼠标拉力上限（加速度）：越大按墙按得越狠
constexpr float GRAB_LEAD       = 0.012f;  // 按鼠标速度提前瞄准多少秒，抵消显示延迟（越大急停时冲过头越多）
constexpr float GRAB_VEL_MAX    = 6000.f;  // 鼠标速度超过它按它算（防止瞬移时猛拽）
constexpr float GRAB_VEL_WINDOW = 0.015f;  // 鼠标速度按最近这么长时间（秒）的位移算
constexpr float GRAB_DAMP_SCALE = 8.0f;    // 抓住时阻尼放大倍数
constexpr float GRAB_RADIUS     = 60.0f;   // 抓点周围多大一块被主要拉动
constexpr float GRAB_LOCAL      = 0.7f;    // 拉力有多少集中在抓点附近（0 = 整个球平移）
constexpr float GRAB_SOFTEN     = 0.35f;   // 抓住时刚度打几折，才拉得长
constexpr float STIFF_RECOVER   = 0.01f;   // 松手后每步恢复多少刚度：越大回弹越猛

// 表情
constexpr float FAST_SPEED = 1500.0f; // 超过这个速度算“飞得快”
constexpr float LAUGH_HOLD = 0.3f;    // 慢下来后狂笑再保持几秒
constexpr float DOUBT_HOLD = 1.2f;    // 笑完以后质疑脸保持几秒

// 音效
constexpr float LAUGH_IMPACT      = 2800.0f; // 撞击速度超过它才笑（节点速度比整球快，门槛相应高一些）
constexpr float LAUGH_REHIT_GAP   = 0.3f;    // 隔这么久再撞才算“又撞了一次”（一次碰撞会跨好几帧）
constexpr float LAUGH_PITCH_MIN   = 0.9f;    // 每段笑声的基础音调在 [MIN, MIN + RANGE] 里随机
constexpr float LAUGH_PITCH_RANGE = 0.25f;

// 变声滑块：球的形变实时控制音调（语速跟着一起变）。单位是半音，12 个半音 = 音调翻倍
constexpr float SQUEEZE_UP_SEMITONES   = 15.0f;  // 压到底升几个半音（2.4 倍，小孩音）
constexpr float STRETCH_DOWN_SEMITONES = 14.0f;  // 拉到底降几个半音（0.45 倍，水牛音）
constexpr float SQUEEZE_DEAD = 0.02f, SQUEEZE_FULL = 0.26f;  // 面积缩小多少开始算、多少算压到底
constexpr float STRETCH_DEAD = 0.08f, STRETCH_FULL = 0.45f;  // 最远处伸出半径多少开始算、多少算拉到底
constexpr float TOUCH_FULL   = 0.2f;     // 外圈有这么多节点贴墙，就完全按“挤压”算
constexpr float VOICE_CURVE  = 0.7f;     // 响应曲线：小于 1 时轻轻一捏就有明显变化
constexpr float VOICE_ATTACK = 0.06f;    // 音调跟上形变的时间（秒）：太小会一跳一跳的
constexpr float VOICE_RELEASE = 0.12f;   // 松开后滑回原声的时间
constexpr float AUTO_LAUGH_LEVEL = 0.35f;  // 抓着时压或拉超过这个程度……
constexpr float AUTO_LAUGH_HOLD  = 0.25f;  // ……并保持这么久，就自动笑起来（快速甩一下不算）

}  // namespace cfg

// ============================================================
// 物理：只依赖 GLM，不碰窗口、渲染和声音
// ============================================================

// 球的活动范围（屏幕坐标，y 向下）
struct Bounds {
    float left, top, right, bottom;
    bool  trampoline;  // 底边是任务栏跳床
};

// 二维有限元软体：圆面铺满三角形单元，稳定 Neo-Hookean 材料（Smith 等，2018），显式时间积分。
// 压得再扁甚至翻面也能弹回来。密度取 1，所以节点质量就是它分到的面积。
class SoftBody {
public:
    struct Node {
        vec2  x, v;
        vec2  rest;   // 静止时相对球心的位置
        float mass;
    };

    // rim：最外圈节点数，决定网格多密
    SoftBody(vec2 center, int rim) : rim_(rim), substeps_(substepsFor(rim)) {
        buildMesh(center);
        force_.resize(nodes_.size());
        grabWeight_.resize(nodes_.size());
        kicked_.resize(nodes_.size());
    }

    // 在这台电脑上试跑几毫秒，返回物理占用不超过预算的最密网格
    static int detailForThisMachine() {
        if (cfg::DETAIL > 0) return cfg::DETAIL;
        using clock = std::chrono::steady_clock;
        SoftBody probe(vec2(0), 32);
        const Bounds room{ -1000, -1000, 1000, 1000, false };
        double best = 1e9;
        for (int run = 0; run < 12; run++) {  // 取最快的一次：开头 CPU 可能还没升频
            const auto start = clock::now();
            for (int i = 0; i < 48; i++) probe.step(vec2(0), vec2(0), room);
            best = std::min(best, std::chrono::duration<double>(clock::now() - start).count());
        }
        // 算一个单元算一个细分步要多少秒，再按它推算各种密度的占用
        const double unit = best / (48.0 * probe.substeps_ * probe.elements_.size());
        int rim = cfg::DETAIL_MAX;
        while (rim > cfg::DETAIL_MIN && unit * elementCount(rim) * substepsFor(rim) / cfg::H > cfg::PHYSICS_BUDGET) rim--;
        return rim;
    }

    // 抓住球上 at 这个位置。没点在球上返回 false
    bool grab(vec2 at) {
        const int element = findElement(at, grabS_, grabU_);
        if (element < 0) return false;
        grabElement_ = element;
        float sum = 0;
        for (size_t i = 0; i < nodes_.size(); i++) {
            float d = glm::length(nodes_[i].x - at) / cfg::GRAB_RADIUS;
            grabWeight_[i] = d < 1 ? nodes_[i].mass * 0.5f * (1 + cosf(3.14159265f * d)) : 0.0f;
            sum += grabWeight_[i];
        }
        // 权重总和为 1：一部分力分给整个球，一部分集中在抓点附近
        for (size_t i = 0; i < nodes_.size(); i++) {
            float share = nodes_[i].mass / mass_;
            float local = sum > 0 ? grabWeight_[i] / sum : share;
            grabWeight_[i] = (1 - cfg::GRAB_LOCAL) * share + cfg::GRAB_LOCAL * local;
        }
        grabbed_ = true;
        return true;
    }

    void release()       { grabbed_ = false; }
    bool grabbed() const { return grabbed_; }

    // 屏幕上这一点是不是压在球身上
    bool contains(vec2 p) const { float s, u; return findElement(p, s, u) >= 0; }

    // 当前形变，给变声用
    struct Shape {
        float area;   // 面积是静止时的几倍（<1 被压缩）
        float reach;  // 外圈离质心最远处是半径的几倍（>1 被拉长）
        float touch;  // 外圈节点贴着墙的比例
    };

    Shape shape(const Bounds& b) const {
        float now = 0;
        for (auto& e : elements_) {
            vec2 o = nodes_[e.a].x;
            now += 0.5f * cross(nodes_[e.b].x - o, nodes_[e.c].x - o);
        }
        const vec2 c = centroid();
        float reach = 0;
        int touching = 0;
        for (size_t i = nodes_.size() - rim_; i < nodes_.size(); i++) {
            const vec2 p = nodes_[i].x;
            reach = std::max(reach, glm::length(p - c));
            touching += p.x <= b.left + 0.5f || p.x >= b.right - 0.5f || p.y <= b.top + 0.5f || p.y >= b.bottom - 0.5f;
        }
        return { now / mass_, reach / cfg::R, float(touching) / rim_ };  // 密度为 1，静止面积 = 总质量
    }

    // 推进一个固定步长 cfg::H。mouse（目标位置）和 mouseVel 只在抓住时有用。
    // 返回这一步里最大的撞击速度（没撞到就是 0）。
    float step(vec2 mouse, vec2 mouseVel, const Bounds& bounds) {
        // 抓住立刻变软；松手慢慢变硬，免得被压扁的球一下子弹飞
        if (grabbed_) stiff_ = cfg::GRAB_SOFTEN;
        else          stiff_ += (1 - stiff_) * cfg::STIFF_RECOVER;

        float impact = 0;
        for (int s = 0; s < substeps_; s++) {  // 显式积分要用小步长才稳定
            integrate(mouse, mouseVel, cfg::H / substeps_);
            limitStretch();
            impact = std::max(impact, collide(bounds));
        }
        dampDeformation();

        if (++stepsSinceCheck_ >= 24) {  // 每 0.05 秒查一次，连续 4 次都缠着才动手
            stepsSinceCheck_ = 0;
            woundCount_ = wound() ? woundCount_ + 1 : 0;
            if (woundCount_ >= 4) { restoreShape(bounds); woundCount_ = 0; }
        }
        return impact;
    }

    vec2 centroid() const {  // 质心
        vec2 c(0);
        for (auto& n : nodes_) c += n.x * n.mass;
        return c / mass_;
    }

    vec2 meanVelocity() const {
        vec2 v(0);
        for (auto& n : nodes_) v += n.v * n.mass;
        return v / mass_;
    }

    const std::vector<Node>&     nodes() const     { return nodes_; }
    const std::vector<unsigned>& triangles() const { return indices_; }  // 每 3 个下标一个三角形

private:
    struct Element {
        unsigned  a, b, c;
        glm::mat2 invDm;  // 静止时两条边组成的矩阵的逆
        float     area;   // 静止面积
    };

    static float cross(vec2 a, vec2 b) { return a.x * b.y - a.y * b.x; }

    static vec2 rotate(vec2 v, float angle) {
        float ca = cosf(angle), sa = sinf(angle);
        return vec2(ca * v.x - sa * v.y, sa * v.x + ca * v.y);
    }

    static int substepsFor(int rim) { return (rim + cfg::SUBSTEP_DIV - 1) / cfg::SUBSTEP_DIV; }

    // 从圆心到外圈每一环放几个节点。环距和节点间距大致相等（rim = 32 时是 1、8、14、20、26、32）
    static std::vector<int> ringCounts(int rim) {
        const int rings = std::max(3, (int)lroundf(rim / 6.2831853f));
        std::vector<int> count{ 1 };
        for (int k = 1; k <= rings; k++) count.push_back((int)lroundf(2 + (rim - 2) * (float)k / rings));
        return count;
    }

    static int elementCount(int rim) {
        const std::vector<int> count = ringCounts(rim);
        int total = count[1];
        for (size_t k = 1; k + 1 < count.size(); k++) total += count[k] + count[k + 1];
        return total;
    }

    // 同心圆环布点，相邻两环之间连成三角形。最外圈节点排在 nodes_ 末尾
    void buildMesh(vec2 center) {
        const std::vector<int> COUNT = ringCounts(rim_);
        const int RINGS = (int)COUNT.size();
        std::vector<unsigned> start(RINGS);
        for (int k = 0; k < RINGS; k++) {
            start[k] = (unsigned)nodes_.size();
            float radius = cfg::R * k / (RINGS - 1);
            for (int i = 0; i < COUNT[k]; i++) {
                float a = 6.2831853f * i / COUNT[k];
                vec2 rest = vec2(cosf(a), sinf(a)) * radius;
                nodes_.push_back({ center + rest, vec2(0), rest, 0.0f });
            }
        }
        for (int i = 0; i < COUNT[1]; i++)  // 圆心到第一圈
            addElement(start[0], start[1] + i, start[1] + (i + 1) % COUNT[1]);
        for (int k = 1; k + 1 < RINGS; k++) {
            const int ni = COUNT[k], no = COUNT[k + 1];
            auto in  = [&](int i) { return start[k] + i % ni; };
            auto out = [&](int j) { return start[k + 1] + j % no; };
            for (int i = 0, j = 0; i < ni || j < no; ) {
                // 哪一圈的下一个点角度更靠前，就先接哪一圈
                if (j >= no || (i < ni && (i + 1) * no < (j + 1) * ni)) { addElement(in(i), out(j), in(i + 1)); i++; }
                else                                                   { addElement(in(i), out(j), out(j + 1)); j++; }
            }
        }
    }

    void addElement(unsigned a, unsigned b, unsigned c) {
        vec2 ab = nodes_[b].rest - nodes_[a].rest, ac = nodes_[c].rest - nodes_[a].rest;
        if (cross(ab, ac) < 0) { std::swap(b, c); std::swap(ab, ac); }  // 统一绕向
        float area = cross(ab, ac) * 0.5f;
        elements_.push_back({ a, b, c, glm::inverse(glm::mat2(ab, ac)), area });
        indices_.insert(indices_.end(), { a, b, c });
        for (unsigned n : { a, b, c }) nodes_[n].mass += area / 3;
        mass_ += area;
    }

    // p 落在哪个单元里，s、u 是它在单元内的坐标；都不在返回 -1
    int findElement(vec2 p, float& s, float& u) const {
        for (size_t i = 0; i < elements_.size(); i++) {
            const Element& e = elements_[i];
            vec2 a = nodes_[e.a].x, b = nodes_[e.b].x - a, c = nodes_[e.c].x - a, q = p - a;
            float det = cross(b, c);
            if (std::fabs(det) < 1e-6f) continue;
            s = cross(q, c) / det;
            u = cross(b, q) / det;
            if (s >= 0 && u >= 0 && s + u <= 1) return (int)i;
        }
        return -1;
    }

    // 当前形状相对原形转过的最佳角度
    float rotation(vec2 c) const {
        float sd = 0, sc = 0;
        for (auto& n : nodes_) {
            vec2 q = n.x - c;
            sd += n.mass * glm::dot(n.rest, q);
            sc += n.mass * cross(n.rest, q);
        }
        return atan2f(sc, sd);
    }

    // 按下时点中的那一点现在的位置（传 &Node::x）或速度（传 &Node::v），跟着单元一起变形
    vec2 held(vec2 Node::* field) const {
        const Element& e = elements_[grabElement_];
        return nodes_[e.a].*field * (1 - grabS_ - grabU_) + nodes_[e.b].*field * grabS_ + nodes_[e.c].*field * grabU_;
    }

    // 每个单元：由当前形状求变形梯度 F，再按 Neo-Hookean 应力把力分给三个节点
    void addElasticForces() {
        const float mu = cfg::MU * stiff_, lambda = cfg::LAMBDA * stiff_;
        const float alpha = 1 + mu / lambda;  // 让静止形状正好不受力
        for (auto& e : elements_) {
            const vec2 x0 = nodes_[e.a].x;
            const glm::mat2 F = glm::mat2(nodes_[e.b].x - x0, nodes_[e.c].x - x0) * e.invDm;
            const float J = glm::determinant(F);                       // 面积变化比例
            const glm::mat2 dJ(F[1][1], -F[1][0], -F[0][1], F[0][0]);  // J 对 F 的导数
            float pressure = lambda * (J - alpha);
            if (J < cfg::SQUASH_LIMIT) pressure += cfg::SQUASH_STIFF * (J - cfg::SQUASH_LIMIT);
            const glm::mat2 P = F * mu + dJ * pressure;                // 第一类 Piola-Kirchhoff 应力
            const glm::mat2 f = P * glm::transpose(e.invDm) * -e.area;
            force_[e.b] += f[0];
            force_[e.c] += f[1];
            force_[e.a] -= f[0] + f[1];
        }
    }

    // 内力 + 外力，显式积分
    void integrate(vec2 mouse, vec2 mouseVel, float dt) {
        std::fill(force_.begin(), force_.end(), vec2(0));
        addElasticForces();

        vec2 pull(0);
        if (grabbed_) {   // 有上限的拉力：鼠标是牵引，不是瞬移。只主要拉抓住的那一块
            // 位置差决定往哪拉，速度差负责跟上鼠标并刹住（不看速度的话快速拖动会越甩越落后）
            pull = (mouse - held(&Node::x)) * cfg::GRAB_K * cfg::GRAB_K
                 + (mouseVel - held(&Node::v)) * (2 * cfg::GRAB_ZETA * cfg::GRAB_K);
            float m = glm::length(pull);
            if (m > cfg::GRAB_MAX) pull *= cfg::GRAB_MAX / m;
        }
        // 抓住时阻尼加大，防止绕着鼠标来回甩
        float damp = expf(-(grabbed_ ? cfg::DAMP * cfg::GRAB_DAMP_SCALE : cfg::DAMP) * dt);
        for (size_t i = 0; i < nodes_.size(); i++) {
            Node& n = nodes_[i];
            vec2 acc = vec2(0, cfg::GRAVITY) + force_[i] / n.mass;
            if (grabbed_) acc += pull * (mass_ * grabWeight_[i] / n.mass);  // 整体受到的加速度仍是 pull
            n.v = (n.v + acc * dt) * damp;
            n.x += n.v * dt;
        }
    }

    // 极端猛甩时内部节点偶尔会绕成两圈：单元都没翻面，弹性力发现不了，也就永远解不开。
    // 判断方法：内部节点周围各三角形的角加起来应该正好是一圈
    bool wound() const {
        std::vector<float> angle(nodes_.size(), 0.0f);
        for (auto& e : elements_) {
            const unsigned id[3] = { e.a, e.b, e.c };
            for (int k = 0; k < 3; k++) {
                vec2 o = nodes_[id[k]].x, u = nodes_[id[(k + 1) % 3]].x - o, v = nodes_[id[(k + 2) % 3]].x - o;
                angle[id[k]] += atan2f(cross(u, v), glm::dot(u, v));
            }
        }
        for (size_t i = 0; i + rim_ < nodes_.size(); i++)
            if (std::fabs(angle[i] - 6.2831853f) > 1.0f) return true;
        return false;
    }

    // 保持位置、朝向和整体速度，把形状复原
    void restoreShape(const Bounds& b) {
        const vec2 vc = meanVelocity();
        vec2 c = centroid();
        const float angle = rotation(c);
        c = glm::clamp(c, vec2(b.left, b.top) + cfg::R, vec2(b.right, b.bottom) - cfg::R);
        for (auto& n : nodes_) { n.x = c + rotate(n.rest, angle); n.v = vc; }
    }

    // 节点离质心太远就拦住：防止拉出窗口被裁掉
    void limitStretch() {
        const vec2 c = centroid(), vc = meanVelocity();
        const float maxR = cfg::R * cfg::MAX_STRETCH;
        for (auto& n : nodes_) {
            vec2 r = n.x - c;
            float d = glm::length(r);
            if (d <= maxR) continue;
            vec2 dir = r / d;
            n.x = c + dir * maxR;
            n.v -= dir * std::max(0.0f, glm::dot(n.v - vc, dir));  // 去掉继续往外的速度
        }
    }

    // 内部阻尼：把每个节点的速度往“整体刚体运动”靠，消耗形变能量
    void dampDeformation() {
        vec2 c = centroid();
        vec2 vc = meanVelocity();
        float angularMomentum = 0, inertia = 0;
        for (auto& n : nodes_) {
            vec2 r = n.x - c;
            angularMomentum += n.mass * cross(r, n.v);
            inertia += n.mass * glm::dot(r, r);
        }
        float w = inertia > 0 ? angularMomentum / inertia : 0;
        for (auto& n : nodes_) {
            vec2 r = n.x - c;
            n.v += (vc + vec2(-w * r.y, w * r.x) - n.v) * cfg::INNER_DAMP;
        }
    }

    // 碰撞 + 限速，返回最大撞击速度
    float collide(const Bounds& b) {
        using cfg::WALL_E;
        const float friction = powf(cfg::FRICTION, 1.0f / substeps_);
        // 跳床只弹正在下落的球（看整体速度，单个节点的抖动不算），
        // 每次落地每个节点只踢一次，否则能量会越攒越多
        const float fall = meanVelocity().y;
        const bool bounceUp = b.trampoline && fall > cfg::TRAMP_MIN;
        if (fall <= 0) std::fill(kicked_.begin(), kicked_.end(), char(0));
        float impact = 0;
        for (size_t i = 0; i < nodes_.size(); i++) {
            Node& n = nodes_[i];
            if (n.x.x < b.left)  { n.x.x = b.left;  if (n.v.x < 0) { impact = std::max(impact, -n.v.x); n.v.x *= -WALL_E; n.v.y *= friction; } }
            if (n.x.x > b.right) { n.x.x = b.right; if (n.v.x > 0) { impact = std::max(impact,  n.v.x); n.v.x *= -WALL_E; n.v.y *= friction; } }
            if (n.x.y < b.top)   { n.x.y = b.top;   if (n.v.y < 0) { impact = std::max(impact, -n.v.y); n.v.y *= -WALL_E; n.v.x *= friction; } }
            if (n.x.y > b.bottom) {
                n.x.y = b.bottom;
                if (n.v.y > 0) {
                    impact = std::max(impact, n.v.y);
                    const bool kick = bounceUp && !kicked_[i];
                    n.v.y = kick ? -(n.v.y * cfg::TRAMP_E + cfg::TRAMP_KICK) : -n.v.y * WALL_E;
                    if (kick) kicked_[i] = 1;
                    n.v.x *= friction;
                }
            }
            float m = glm::length(n.v);
            if (m > cfg::VMAX) n.v *= cfg::VMAX / m;
        }
        return impact;
    }

    std::vector<Node>     nodes_;
    std::vector<Element>  elements_;
    std::vector<unsigned> indices_;
    std::vector<vec2>     force_;
    std::vector<float>    grabWeight_;
    std::vector<char>     kicked_;  // 这次落地里哪些节点已经被跳床踢过
    int   rim_, substeps_;       // 网格密度和每步细分次数（构造时定下）
    int   grabElement_ = 0;      // 抓住的单元
    float grabS_ = 0, grabU_ = 0;  // 点中位置在该单元内的坐标
    float mass_ = 0;
    float stiff_ = 1;        // 当前刚度倍率
    int   stepsSinceCheck_ = 0, woundCount_ = 0;
    bool  grabbed_ = false;
};

// ============================================================
// 表情（从上往下第一个符合的生效）：
//   笑声在播→狂笑（抓着也一样）；被抓→质疑；飞得快→狂笑；刚笑完→质疑；否则呆
// ============================================================
enum class Mood { Idle, Laugh, Doubt };
constexpr int MOOD_COUNT = 3;

class Expression {
public:
    // 每帧调用一次：speed 是球整体速度大小
    Mood update(bool grabbed, bool soundPlaying, float speed, float frameDt) {
        const bool fast = speed > cfg::FAST_SPEED;
        fastTimer_ = fast ? cfg::LAUGH_HOLD : std::max(0.0f, fastTimer_ - frameDt);
        const bool laughing = soundPlaying || fastTimer_ > 0;
        doubtTimer_ = laughing ? cfg::DOUBT_HOLD : std::max(0.0f, doubtTimer_ - frameDt);

        if (soundPlaying)    return Mood::Laugh;
        if (grabbed)         return Mood::Doubt;
        if (laughing)        return Mood::Laugh;
        if (doubtTimer_ > 0) return Mood::Doubt;
        return Mood::Idle;
    }

private:
    float fastTimer_ = 0;
    float doubtTimer_ = 0;
};

// ============================================================
// 网格：有限元节点直接当顶点，贴图按静止位置贴上去，内部跟着真实变形
// ============================================================
struct Vertex {
    vec2 pos;  // 窗口内的 NDC
    vec2 uv;
};

// windowOrigin：窗口左上角的屏幕坐标
std::vector<Vertex> buildBallMesh(const SoftBody& body, vec2 windowOrigin) {
    auto ndc = [&](vec2 screen) {
        vec2 l = (screen - windowOrigin) / cfg::WIN;
        return vec2(l.x * 2 - 1, 1 - l.y * 2);
    };

    std::vector<Vertex> mesh;
    mesh.reserve(body.nodes().size());
    for (auto& n : body.nodes()) {
        vec2 r = n.rest / cfg::R;
        // 图片上下已翻转，屏幕 y 向下
        mesh.push_back({ ndc(n.x), vec2(0.5f + 0.5f * r.x, 0.5f - 0.5f * r.y) });
    }
    return mesh;
}

// ============================================================
// 渲染：着色器、顶点缓冲和四张表情贴图
// ============================================================
class Renderer {
public:
    // 需要当前线程已有 OpenGL 上下文。三角形下标固定不变，顶点每帧更新
    Renderer(size_t vertexCount, const std::vector<unsigned>& triangles)
        : indexCount_((GLsizei)triangles.size()) {
        prog_ = createProgram();

        glGenVertexArrays(1, &vao_);
        glGenBuffers(1, &vbo_);
        glGenBuffers(1, &ebo_);
        glBindVertexArray(vao_);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangles.size() * sizeof(unsigned), triangles.data(), GL_STATIC_DRAW);
        glBindBuffer(GL_ARRAY_BUFFER, vbo_);
        glBufferData(GL_ARRAY_BUFFER, vertexCount * sizeof(Vertex), nullptr, GL_DYNAMIC_DRAW);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, pos));
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, uv));
        glEnableVertexAttribArray(0);
        glEnableVertexAttribArray(1);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

        faces_[(int)Mood::Idle]  = loadTexture("think.png");
        faces_[(int)Mood::Laugh] = loadTexture("laugh.png");
        faces_[(int)Mood::Doubt] = loadTexture("doubt.png");
    }

    ~Renderer() {  // 要在上下文销毁之前析构
        glDeleteTextures(MOOD_COUNT, faces_);  // 值为 0 的项会被忽略
        glDeleteBuffers(1, &vbo_);
        glDeleteBuffers(1, &ebo_);
        glDeleteVertexArrays(1, &vao_);
        glDeleteProgram(prog_);
    }

    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    // 清成全透明后画出网格（不交换缓冲区）
    void draw(const std::vector<Vertex>& mesh, Mood mood) {
        glClearColor(0, 0, 0, 0);
        glClear(GL_COLOR_BUFFER_BIT);
        glUseProgram(prog_);
        glBindTexture(GL_TEXTURE_2D, faceTexture(mood));
        glBindVertexArray(vao_);
        glBindBuffer(GL_ARRAY_BUFFER, vbo_);
        glBufferSubData(GL_ARRAY_BUFFER, 0, mesh.size() * sizeof(Vertex), mesh.data());
        glDrawElements(GL_TRIANGLES, indexCount_, GL_UNSIGNED_INT, nullptr);
    }

private:
    static GLuint compileShader(GLenum type, const char* source) {
        GLuint shader = glCreateShader(type);
        glShaderSource(shader, 1, &source, nullptr);
        glCompileShader(shader);
        return shader;
    }

    static GLuint createProgram() {
        const char* vs = R"(#version 330 core
layout(location=0) in vec2 aPos; layout(location=1) in vec2 aUV;
out vec2 uv; void main(){ uv=aUV; gl_Position=vec4(aPos,0,1); })";
        const char* fs = R"(#version 330 core
in vec2 uv; out vec4 col; uniform sampler2D tex;
void main(){ vec4 c=texture(tex,uv); if(c.a<0.01) discard; col=c; })";

        GLuint v = compileShader(GL_VERTEX_SHADER, vs);
        GLuint f = compileShader(GL_FRAGMENT_SHADER, fs);
        GLuint prog = glCreateProgram();
        glAttachShader(prog, v);
        glAttachShader(prog, f);
        glLinkProgram(prog);
        glDeleteShader(v);  // 程序删除时一并释放
        glDeleteShader(f);
        return prog;
    }

    // 读取失败返回 0
    static GLuint loadTexture(const char* path) {
        int w, h, n;
        stbi_set_flip_vertically_on_load(true);
        unsigned char* d = stbi_load(path, &w, &h, &n, 4);
        if (!d) return 0;
        GLuint t; glGenTextures(1, &t); glBindTexture(GL_TEXTURE_2D, t);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, d);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        stbi_image_free(d);
        return t;
    }

    // 缺图时退回呆脸
    GLuint faceTexture(Mood mood) const {
        GLuint t = faces_[(int)mood];
        return t ? t : faces_[(int)Mood::Idle];
    }

    GLuint prog_ = 0, vao_ = 0, vbo_ = 0, ebo_ = 0;
    GLsizei indexCount_ = 0;
    GLuint faces_[MOOD_COUNT] = {};  // 按 Mood 下标
};

// ============================================================
// 透明、无边框、置顶的小窗口。GLFW 和 OpenGL 上下文的生命周期都在这里
// ============================================================
enum class CursorShape { Arrow, Hand, Move };  // 都用系统自带光标，跟随用户的光标主题

class OverlayWindow {
public:
    OverlayWindow(int size, const char* title) {
        glfwInit();
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_TRANSPARENT_FRAMEBUFFER, GLFW_TRUE);
        glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
        glfwWindowHint(GLFW_FLOATING, GLFW_TRUE);
        glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
        win_ = glfwCreateWindow(size, size, title, nullptr, nullptr);
        glfwMakeContextCurrent(win_);
        glfwSwapInterval(0);  // 节拍交给桌面合成器（见 endFrame）：这种透明窗口上垂直同步可能不生效
        gladLoadGLLoader((GLADloadproc)glfwGetProcAddress);
        hand_ = glfwCreateStandardCursor(GLFW_POINTING_HAND_CURSOR);
        move_ = glfwCreateStandardCursor(GLFW_RESIZE_ALL_CURSOR);
    }

    ~OverlayWindow() { glfwTerminate(); }  // 光标也在这里一起释放

    OverlayWindow(const OverlayWindow&) = delete;
    OverlayWindow& operator=(const OverlayWindow&) = delete;

    // 主屏工作区 = 屏幕去掉任务栏；它的底边比屏幕底边高，说明任务栏在底部且没隐藏
    Bounds screenBounds() const {
        GLFWmonitor* mon = glfwGetPrimaryMonitor();
        int mx, my, wx, wy, ww, wh;
        glfwGetMonitorPos(mon, &mx, &my);
        glfwGetMonitorWorkarea(mon, &wx, &wy, &ww, &wh);
        const GLFWvidmode* vm = glfwGetVideoMode(mon);
        return { (float)wx, (float)wy, float(wx + ww), float(wy + wh),
                 (wy + wh) < (my + vm->height) };
    }

    // 鼠标的屏幕坐标 = 窗口位置 + 窗口内坐标
    vec2 cursorPos() const {
        double cx, cy; int px, py;
        glfwGetCursorPos(win_, &cx, &cy);
        glfwGetWindowPos(win_, &px, &py);
        return vec2(px + cx, py + cy);
    }

    double time() const        { return glfwGetTime(); }
    bool   shouldClose() const { return glfwWindowShouldClose(win_) != 0; }
    void   moveTo(int x, int y) { glfwSetWindowPos(win_, x, y); }

    void setCursor(CursorShape shape) {
        if (shape == shape_) return;
        shape_ = shape;
        glfwSetCursor(win_, shape == CursorShape::Hand ? hand_ : shape == CursorShape::Move ? move_ : nullptr);
    }

    void onLeftButton(std::function<void(bool pressed)> handler) {
        leftButton_ = std::move(handler);
        glfwSetWindowUserPointer(win_, this);
        glfwSetMouseButtonCallback(win_, [](GLFWwindow* w, int button, int action, int) {
            if (button != GLFW_MOUSE_BUTTON_LEFT) return;
            auto* self = static_cast<OverlayWindow*>(glfwGetWindowUserPointer(w));
            self->leftButton_(action != GLFW_RELEASE);
        });
    }

    // 交换缓冲区、处理事件、Esc 退出
    void endFrame() {
        glfwSwapBuffers(win_);
        // 等桌面合成器刷新一次：每个屏幕刷新周期只画一帧，不空转，也不攒帧
        if (FAILED(DwmFlush())) std::this_thread::sleep_for(std::chrono::milliseconds(8));
        glfwPollEvents();
        if (glfwGetKey(win_, GLFW_KEY_ESCAPE) == GLFW_PRESS) glfwSetWindowShouldClose(win_, 1);
    }

private:
    GLFWwindow* win_ = nullptr;
    GLFWcursor* hand_ = nullptr;
    GLFWcursor* move_ = nullptr;
    CursorShape shape_ = CursorShape::Arrow;
    std::function<void(bool)> leftButton_;
};

// ============================================================
// 变声滑块：一个由形变推动的“滑动变阻器”。
// 物理上东西越小、绷得越紧，振动频率越高，所以：压扁（面积缩小）往上滑，拉长往下滑。
// 幅度是故意夸张过的。
// ============================================================
class VoiceSlider {
public:
    // 每帧调用一次，返回音调倍率（1 = 原声）
    float update(const SoftBody::Shape& s, float frameDt) {
        // 同一个椭圆可能是压出来的也可能是拉出来的，靠贴没贴墙区分
        const float onWall = std::min(s.touch / cfg::TOUCH_FULL, 1.0f);
        squeeze_ = onWall * ramp(1 - s.area, cfg::SQUEEZE_DEAD, cfg::SQUEEZE_FULL);
        stretch_ = (1 - onWall) * ramp(s.reach - 1, cfg::STRETCH_DEAD, cfg::STRETCH_FULL);

        // 按半音线性滑动（耳朵听音高就是按倍率听的），响应曲线让轻捏也听得出来
        const float target = cfg::SQUEEZE_UP_SEMITONES * powf(squeeze_, cfg::VOICE_CURVE)
                           - cfg::STRETCH_DOWN_SEMITONES * powf(stretch_, cfg::VOICE_CURVE);
        // 跟上形变要快，回到原声慢一点，听起来像滑下来
        const float tau = std::fabs(target) > std::fabs(semitones_) ? cfg::VOICE_ATTACK : cfg::VOICE_RELEASE;
        semitones_ += (target - semitones_) * (1 - expf(-frameDt / tau));
        return powf(2.0f, semitones_ / 12.0f);
    }

    // 现在压或拉得有多厉害（0~1）
    float intensity() const { return std::max(squeeze_, stretch_); }

private:
    static float ramp(float value, float dead, float full) {
        return std::min(std::max((value - dead) / (full - dead), 0.0f), 1.0f);
    }

    float squeeze_ = 0, stretch_ = 0, semitones_ = 0;
};

// ============================================================
// 撞击时的笑声：撞一次随机笑一段；还在笑的时候又撞上，就换成完整版笑个够。
// 没有声卡时静默，打不开的音频文件跳过
// ============================================================
class LaughPlayer {
public:
    LaughPlayer() {
        engineReady_ = ma_engine_init(nullptr, &engine_) == MA_SUCCESS;
        if (!engineReady_) return;
        const char* files[CLIPS] = { "laugh_a.wav", "laugh_b.wav", "laugh_c.wav", "laugh_full.wav" };
        for (int i = 0; i < CLIPS; i++)
            loaded_[i] = ma_sound_init_from_file(&engine_, files[i], 0, nullptr, nullptr, &sounds_[i]) == MA_SUCCESS;
    }

    ~LaughPlayer() {
        if (!engineReady_) return;
        for (int i = 0; i < CLIPS; i++)
            if (loaded_[i]) ma_sound_uninit(&sounds_[i]);
        ma_engine_uninit(&engine_);
    }

    LaughPlayer(const LaughPlayer&) = delete;
    LaughPlayer& operator=(const LaughPlayer&) = delete;

    // 每帧调用一次：impact 是本帧最大撞击速度
    void update(float impact, float frameDt) {
        sinceHit_ += frameDt;
        if (impact <= cfg::LAUGH_IMPACT) return;
        const bool newHit = sinceHit_ > cfg::LAUGH_REHIT_GAP;
        sinceHit_ = 0;
        if (!isPlaying()) playShort();
        else if (newHit)  playFull();
    }

    // 没在笑就起一段（捏球时用）
    void playIfSilent() {
        if (!isPlaying()) playShort();
    }

    // 实时变声：正在播的声音立刻跟着变
    void setPitch(float scale) {
        scale_ = scale;
        for (int i = 0; i < CLIPS; i++)
            if (loaded_[i]) ma_sound_set_pitch(&sounds_[i], base_[i] * scale_);
    }

    bool isPlaying() const {
        for (int i = 0; i < CLIPS; i++)
            if (loaded_[i] && ma_sound_is_playing(&sounds_[i])) return true;
        return false;
    }

private:
    static constexpr int SHORT_CLIPS = 3;                // 前几个是短段
    static constexpr int FULL = SHORT_CLIPS;             // 最后一个是完整版
    static constexpr int CLIPS = SHORT_CLIPS + 1;

    // 随机挑一段短的，尽量不和上一段重复
    void playShort() {
        int choices[SHORT_CLIPS], count = 0;
        for (int i = 0; i < SHORT_CLIPS; i++)
            if (loaded_[i] && i != last_) choices[count++] = i;
        if (count) start(last_ = choices[rand() % count]);
        else if (last_ >= 0) start(last_);               // 只有这一段能用
    }

    // 打断正在播的短段，换成完整版；完整版已经在播就不重来
    void playFull() {
        if (!loaded_[FULL] || ma_sound_is_playing(&sounds_[FULL])) return;
        for (int i = 0; i < SHORT_CLIPS; i++)
            if (loaded_[i]) ma_sound_stop(&sounds_[i]);
        start(FULL);
    }

    // 随机基础音调，从头播放
    void start(int i) {
        base_[i] = cfg::LAUGH_PITCH_MIN + cfg::LAUGH_PITCH_RANGE * (rand() / float(RAND_MAX));
        ma_sound_set_pitch(&sounds_[i], base_[i] * scale_);
        ma_sound_seek_to_pcm_frame(&sounds_[i], 0);
        ma_sound_start(&sounds_[i]);
    }

    ma_engine engine_;
    ma_sound  sounds_[CLIPS];
    bool      loaded_[CLIPS] = {};
    float     base_[CLIPS] = { 1, 1, 1, 1 };             // 每段这次播放的基础音调
    float     scale_ = 1;                                // 变声滑块给的倍率
    bool      engineReady_ = false;
    int       last_ = -1;                                // 上一次播的短段
    float     sinceHit_ = cfg::LAUGH_REHIT_GAP;          // 距上次重撞多久
};

// ============================================================
// 应用：组装各模块、跑主循环
// ============================================================
class App {
public:
    App()
        : window_((int)cfg::WIN, "blob"),
          bounds_(window_.screenBounds()),
          body_(startPosition(bounds_), SoftBody::detailForThisMachine()),
          renderer_(body_.nodes().size(), body_.triangles()) {
        window_.onLeftButton([this](bool pressed) { handleLeftButton(pressed); });
    }

    // 直到窗口关闭
    void run() {
        double last = window_.time();
        while (!window_.shouldClose()) {
            double now = window_.time();
            float frameDt = std::min(float(now - last), cfg::MAX_FRAME_DT);
            last = now;
            tick(frameDt);
        }
    }

private:
    // 初始位置：屏幕中上方
    static vec2 startPosition(const Bounds& b) {
        return vec2(b.left + (b.right - b.left) * 0.5f, b.top + (b.bottom - b.top) * 0.3f);
    }

    // 一帧
    void tick(float frameDt) {
        float impact = simulate(frameDt);
        updateVoice(impact, frameDt);
        Mood mood = expression_.update(body_.grabbed(), laugh_.isPlaying(),
                                       glm::length(body_.meanVelocity()), frameDt);
        render(mood);
        updateCursor();
        window_.endFrame();  // 鼠标回调在这里触发
    }

    // 笑声：撞击触发；抓着捏或拉得够久也会触发；音调始终跟着形变走
    void updateVoice(float impact, float frameDt) {
        const float pitch = voice_.update(body_.shape(bounds_), frameDt);
        const bool kneading = body_.grabbed() && voice_.intensity() > cfg::AUTO_LAUGH_LEVEL;
        kneadingTime_ = kneading ? kneadingTime_ + frameDt : 0;

        laugh_.setPitch(pitch);
        laugh_.update(impact, frameDt);
        if (kneadingTime_ >= cfg::AUTO_LAUGH_HOLD) laugh_.playIfSilent();
    }

    // 压在球上换成手指，抓住时换成四向移动箭头；球外的透明区域保持普通箭头
    void updateCursor() {
        if (body_.grabbed()) window_.setCursor(CursorShape::Move);
        else window_.setCursor(body_.contains(window_.cursorPos()) ? CursorShape::Hand : CursorShape::Arrow);
    }

    // 按固定步长推进物理，返回本帧最大撞击速度
    float simulate(float frameDt) {
        vec2 mouse(0), vel(0);
        if (body_.grabbed()) {
            mouse = window_.cursorPos();  // 鼠标位置每帧采样一次
            vel = mouseVelocity(window_.time(), mouse);
        }

        float impact = 0;
        for (pendingTime_ += frameDt; pendingTime_ >= cfg::H; pendingTime_ -= cfg::H) {
            // 这一步结束时离采样时刻还差多久：按鼠标速度往回推，让目标在一帧里平滑移动
            const float behind = pendingTime_ - cfg::H;
            const vec2 target = mouse + vel * (cfg::GRAB_LEAD - behind);
            impact = std::max(impact, body_.step(target, vel, bounds_));
        }
        return impact;
    }

    // 鼠标速度按最近约一帧（15 毫秒以上）的位移算：高刷新率屏幕上逐帧相减会忽大忽小
    vec2 mouseVelocity(double now, vec2 mouse) {
        trail_.push_back({ now, mouse });
        while (trail_.size() > 2 && now - trail_[1].first >= cfg::GRAB_VEL_WINDOW) trail_.pop_front();
        const float span = float(now - trail_.front().first);
        if (span <= 0) return vec2(0);
        vec2 vel = (mouse - trail_.front().second) / span;
        const float speed = glm::length(vel);
        if (speed > cfg::GRAB_VEL_MAX) vel *= cfg::GRAB_VEL_MAX / speed;
        return vel;
    }

    // 窗口跟着球走，然后画出来
    void render(Mood mood) {
        vec2 corner = body_.centroid() - vec2(cfg::WIN * 0.5f);
        int x = (int)corner.x, y = (int)corner.y;
        window_.moveTo(x, y);
        renderer_.draw(buildBallMesh(body_, vec2(x, y)), mood);
    }

    // 只有点在球上才抓得住，点哪抓哪
    void handleLeftButton(bool pressed) {
        if (pressed) {
            const vec2 mouse = window_.cursorPos();
            trail_.assign(1, { window_.time(), mouse });
            body_.grab(mouse);
        } else {
            body_.release();
        }
        updateCursor();  // 按下、松开时立刻换光标
    }

    // 按声明顺序构造、反序析构：window_ 必须排在 renderer_ 之前
    OverlayWindow window_;
    Bounds        bounds_;
    SoftBody      body_;
    Renderer      renderer_;
    LaughPlayer   laugh_;
    VoiceSlider   voice_;
    Expression    expression_;
    float kneadingTime_ = 0;  // 抓着用力捏/拉了多久

    float pendingTime_ = 0;  // 还没模拟掉的时间
    std::deque<std::pair<double, vec2>> trail_;  // 抓住时最近一小段鼠标轨迹（时间、位置）
};

int main() {
    App app;
    app.run();
}
