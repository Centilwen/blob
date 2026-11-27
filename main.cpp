// 桌面软体球：GLFW + GLAD + GLM + stb_image + miniaudio，单文件
// 物理：二维有限元（三角形单元 + Neo-Hookean 材料），压扁、鼓起、拉长、滚动都是算出来的
//
// 开着的时候再运行一次 = 多一个球。所有球在同一个进程里一起算，会互相碰撞。
// 能开几个按这台电脑实测的速度决定：球越多网格越粗，装不下了就不再生。
// 点一下任意一个球再按 Esc，全部关掉、程序结束；Alt+F4 只关当前这一个。
// 图片和声音打包在 exe 里（assets.rc），拷一个 exe 就能运行。
//
// 结构（从上到下）：
//   cfg            所有可调参数
//   loadAsset      读 exe 里打包的素材
//   SoftBody       物理（含球和球的接触）
//   Expression     表情状态机
//   buildBallMesh  物理状态 → 网格
//   Renderer       OpenGL 绘制和贴图
//   Desktop        GLFW 生命周期、光标、帧节拍
//   OverlayWindow  透明窗口与输入
//   VoiceSlider    形变 → 音调（变声滑块）
//   AudioEngine    共用的声音输出和限幅
//   LaughPlayer    一个球的笑声
//   LaughDirector  谁在什么时候笑
//   Ball           一个球身上的全部东西
//   App            组装以上模块、主循环
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
#define MINIAUDIO_IMPLEMENTATION
#include "miniaudio.h"
#include <dwmapi.h>  // DwmFlush（windows.h 已由 miniaudio 引入）
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3native.h>  // 拿窗口句柄，打包挪窗口
#include <algorithm>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <deque>
#include <functional>
#include <memory>
#include <thread>
#include <utility>
#include <vector>
using glm::vec2;

// ============================================================
// 可调参数
// ============================================================
namespace cfg {

// 形状与窗口。这里和下面所有的长度、速度都按“屏幕短边 1080 像素”给；
// 别的分辨率下整个球连同它的世界按比例缩放，在屏幕上占的大小和动起来的样子都一样
constexpr float R   = 80.0f;   // 半径
constexpr float WIN = 280.0f;  // 窗口边长，要比直径大，留出变形空间
constexpr float REF_SCREEN = 1080.0f;                 // 屏幕短边这么多像素时不缩放
constexpr float SCALE_MIN = 0.5f, SCALE_MAX = 4.0f;   // 缩放倍率的范围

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
constexpr float MAX_FRAME_DT = 0.05f; // 单帧最多模拟这么久：忙不过来时宁可放慢，也不越追越卡
constexpr float MAX_STRETCH = 1.5f;   // 节点离质心最远几倍半径：防止拉出窗口被裁掉
constexpr float SCREEN_CHECK = 0.25f; // 每隔几秒看一次分辨率、任务栏有没有变

// 网格精度（最外圈节点数）：按这台电脑实测的计算速度连续取值，不分档。速度优先：球越多每个球越粗
constexpr int   DETAIL         = 0;     // 0 = 自动；想固定精度就填一个节点数
constexpr int   DETAIL_MIN     = 24;
constexpr int   DETAIL_MAX     = 64;    // 球直径只有 160 像素，再密看不出差别
constexpr float PHYSICS_BUDGET = 0.05f; // 每个球的物理最多占一个 CPU 核心的这个比例（约每帧 0.8 毫秒）
constexpr float PHYSICS_SHARE  = 0.20f; // 所有球的物理合起来尽量不超过这个比例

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

// 能开几个球：不设固定数目。边跑边量每帧要花的时间，估计加一个球后还装得下才生成。
// 高刷新率屏幕上球多时，没抓着的球隔帧画（不低于每秒 60 帧），抓着的球始终每帧画
constexpr float FRAME_LOAD      = 0.6f;    // 按所有球都在动来估，一帧里的活最多占帧时长这么多
constexpr float OVERLOAD        = 0.85f;   // 实际忙到超过这么多、持续一秒，就把网格再调粗
constexpr float SPAWN_GAP       = 0.4f;    // 两次生球至少隔几秒，让测量跟上

// 多个球
constexpr float BALL_E         = 0.4f;    // 球撞球的弹性
constexpr float BALL_BOUNCE_MIN = 120.0f;  // 靠近速度低于它就不反弹：叠在一起时才不会抖
constexpr float BALL_MAX_PUSH   = 1.0f;    // 每个细分步最多把重叠顶开几像素，免得一下子炸开
constexpr float BALL_CORE       = 0.6f;    // 两球圆心近于半径的这么多倍：算陷进去了，整个推开

// 表情
constexpr float FAST_SPEED = 1500.0f; // 超过这个速度算“飞得快”
constexpr float LAUGH_HOLD = 0.3f;    // 慢下来后狂笑再保持几秒
constexpr float DOUBT_HOLD = 1.2f;    // 笑完以后质疑脸保持几秒

// 音效
constexpr float LAUGH_IMPACT      = 2800.0f; // 撞击速度超过它才笑（节点速度比整球快，门槛相应高一些）
constexpr float LAUGH_REHIT_GAP   = 0.3f;    // 隔这么久再撞才算“又撞了一次”（一次碰撞会跨好几帧）
constexpr float LAUGH_PITCH_MIN   = 0.9f;    // 每段笑声的基础音调在 [MIN, MIN + RANGE] 里随机
constexpr float LAUGH_PITCH_RANGE = 0.25f;

// 球多了以后的声音规矩
constexpr int   MAX_VOICES    = 2;      // 最多几个球同时出声（手里抓着的球优先）
constexpr float LAUGH_STAGGER = 0.25f;  // 两个球开口至少错开几秒
constexpr float LAUGH_WAIT    = 0.6f;   // 没轮到的球最多等几秒，过了就算了
constexpr int   LAUGH_FADE_MS = 120;    // 让位、关掉球时用这么多毫秒淡出，免得“啪”一声
constexpr float PEAK_LIMIT    = 0.95f;  // 混音峰值上限（1 = 满幅）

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

// 被手里的球压到的另一个球：尖叫一声（超过 AUTO_LAUGH_LEVEL 就笑出来），音调慢慢滑回去
constexpr float PRESS_DEAD    = 1000.0f;  // 压力（像素/秒²）超过多少开始算
constexpr float PRESS_FULL    = 8000.0f;  // 多少算压到底
constexpr float PRESS_SMOOTH  = 0.05f;    // 压力读数的平滑时间（秒）
constexpr float PRESS_RELEASE = 0.5f;     // 从压到底滑回原声要几秒

// 笑声会传染：一个球自己笑起来时，附近的球可能过一会儿跟着笑（跟着笑的不再往下传）
constexpr float CATCH_RANGE     = 3.5f * R;  // 圆心距离在这以内算附近
constexpr float CATCH_CHANCE    = 0.6f;
constexpr float CATCH_DELAY_MIN = 0.5f, CATCH_DELAY_MAX = 1.2f;  // 过几秒才跟着笑
constexpr float CATCH_COOLDOWN  = 6.0f;      // 跟着笑过一次后这么久内不再被传染

}  // namespace cfg

// ============================================================
// 打包在 exe 里的素材（清单在 assets.rc），按文件名取
// ============================================================
struct Asset {
    const void* data = nullptr;  // 一直有效，不用释放
    size_t      size = 0;
};

Asset loadAsset(const char* name) {
    const HRSRC found = FindResourceA(nullptr, name, MAKEINTRESOURCEA(10));  // 10 = RT_RCDATA
    const HGLOBAL loaded = found ? LoadResource(nullptr, found) : nullptr;
    if (!loaded) return {};
    return { LockResource(loaded), SizeofResource(nullptr, found) };
}

// ============================================================
// 物理：只依赖 GLM，不碰窗口、渲染和声音
// ============================================================

// 球的活动范围，y 向下。物理世界的坐标 = 屏幕像素 / 缩放倍率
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
        touching_.resize(nodes_.size());
    }

    // 在这台电脑上试跑几毫秒，量出“一个单元算一个细分步”要多少秒
    static double measureUnitCost() {
        using clock = std::chrono::steady_clock;
        SoftBody probe(vec2(0), 32);
        const Bounds room{ -1000, -1000, 1000, 1000, false };
        double best = 1e9;
        for (int run = 0; run < 12; run++) {  // 取最快的一次：开头 CPU 可能还没升频
            const auto start = clock::now();
            for (int i = 0; i < 48; i++) probe.step(vec2(0), vec2(0), room);
            best = std::min(best, std::chrono::duration<double>(clock::now() - start).count());
        }
        return best / (48.0 * probe.substeps_ * probe.elements_.size());
    }

    // 这种密度的一个球每个固定步要算多少个“单元 × 细分步”
    static double workPerStep(int rim) { return double(elementCount(rim)) * substepsFor(rim); }

    // 一个球的物理占一个 CPU 核心的多大比例
    static double costOf(double unit, int rim) { return unit * workPerStep(rim) / cfg::H; }

    // 一个球的物理占用不超过 budget 时最密的网格
    static int detailFor(double unit, double budget) {
        if (cfg::DETAIL > 0) return cfg::DETAIL;
        int rim = cfg::DETAIL_MAX;
        while (rim > cfg::DETAIL_MIN && costOf(unit, rim) > budget) rim--;
        return rim;
    }

    int detail() const { return rim_; }

    // 换一套网格密度（球多了变粗，少了变细）：形状、速度和抓握都保留
    void setDetail(int rim) {
        if (rim == rim_) return;
        const SoftBody old = *this;
        rim_ = rim;
        substeps_ = substepsFor(rim);
        mass_ = 0;
        nodes_.clear(); elements_.clear(); indices_.clear();
        buildMesh(vec2(0));
        force_.assign(nodes_.size(), vec2(0));
        grabWeight_.assign(nodes_.size(), 0.0f);
        kicked_.assign(nodes_.size(), char(0));
        touching_.assign(nodes_.size(), char(0));
        for (auto& n : nodes_) {  // 新节点在静止形状里落在旧网格哪里，就从那里取现在的位置和速度
            float s, u;
            const int e = old.restElement(n.rest, s, u);
            n.x = old.blend(e, s, u, &Node::x);
            n.v = old.blend(e, s, u, &Node::v);
        }
        if (grabbed_) {
            grabElement_ = restElement(old.held(&Node::rest), grabS_, grabU_);
            weighGrab(held(&Node::x));
        }
    }

    // 抓住球上 at 这个位置。没点在球上返回 false
    bool grab(vec2 at) {
        const int element = findElement(at, grabS_, grabU_);
        if (element < 0) return false;
        grabElement_ = element;
        weighGrab(at);
        grabbed_ = true;
        return true;
    }

    void release()       { grabbed_ = false; }
    bool grabbed() const { return grabbed_; }

    // 整个球搬到 centre（换分辨率时用）：形状保持，速度清零
    void teleport(vec2 centre) {
        const vec2 shift = centre - centroid();
        for (auto& n : nodes_) { n.x += shift; n.v = vec2(0); }
        std::fill(kicked_.begin(), kicked_.end(), char(0));
    }

    // 屏幕上这一点是不是压在球身上
    bool contains(vec2 p) const { float s, u; return findElement(p, s, u) >= 0; }

    // 当前形变，给变声用
    struct Shape {
        float area;   // 面积是静止时的几倍（<1 被压缩）
        float reach;  // 外圈离质心最远处是半径的几倍（>1 被拉长）
        float touch;  // 外圈节点贴着墙或别的球的比例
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
            touching += touching_[i]
                     || p.x <= b.left + 0.5f || p.x >= b.right - 0.5f || p.y <= b.top + 0.5f || p.y >= b.bottom - 0.5f;
        }
        return { now / mass_, reach / cfg::R, float(touching) / rim_ };  // 密度为 1，静止面积 = 总质量
    }

    // 上次调用以来，鼠标抓着的别的球压在它身上的力有多大（平均到整个球的加速度，像素/秒²）。
    // 球很滑，一压就挤出去，所以看力而不看形变
    float takePressure(float seconds) {
        const float pressure = seconds > 0 ? pushed_ / (mass_ * seconds) : 0.0f;
        pushed_ = 0;
        return pressure;
    }

    // 一起推进时，每个球要的输入和它这一步得到的撞击速度
    struct Pushed {
        SoftBody* body;
        vec2  mouse, mouseVel;  // 鼠标的目标位置和速度，只在这个球被抓住时有用
        float impact;           // 输出：这一步里最大的撞击速度（撞墙或撞球，没撞到是 0）
    };

    // 让这几个球一起前进一个固定步长 cfg::H（网格密度要相同）。
    // 球和球、球和墙的接触都在每个细分步里解，所以两边永远对得上
    static void stepTogether(Pushed* balls, int count, const Bounds& bounds) {
        if (count <= 0) return;
        for (int i = 0; i < count; i++) { balls[i].impact = 0; balls[i].body->beginStep(); }
        const int substeps = balls[0].body->substeps_;
        for (int s = 0; s < substeps; s++) {  // 显式积分要用小步长才稳定
            for (int i = 0; i < count; i++) {
                balls[i].body->integrate(balls[i].mouse, balls[i].mouseVel, cfg::H / substeps);
                balls[i].body->limitStretch();
                if (count > 1) balls[i].body->box_ = balls[i].body->rimBox();
            }
            for (int i = 0; i < count; i++)
                for (int j = i + 1; j < count; j++) {
                    const float hit = contact(*balls[i].body, *balls[j].body);
                    balls[i].impact = std::max(balls[i].impact, hit);
                    balls[j].impact = std::max(balls[j].impact, hit);
                }
            for (int i = 0; i < count; i++)  // 墙放最后：谁挤都不能挤出屏幕
                balls[i].impact = std::max(balls[i].impact, balls[i].body->collide(bounds));
        }
        for (int i = 0; i < count; i++) balls[i].body->endStep(bounds);
    }

    // 只有一个球时的简便写法
    float step(vec2 mouse, vec2 mouseVel, const Bounds& bounds) {
        Pushed one{ this, mouse, mouseVel, 0 };
        stepTogether(&one, 1, bounds);
        return one.impact;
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

    // 单元里坐标 s、u 处的值（传 &Node::x、&Node::v 或 &Node::rest）
    vec2 blend(int element, float s, float u, vec2 Node::* field) const {
        const Element& e = elements_[element];
        return nodes_[e.a].*field * (1 - s - u) + nodes_[e.b].*field * s + nodes_[e.c].*field * u;
    }

    // 按下时点中的那一点现在的位置或速度，跟着单元一起变形
    vec2 held(vec2 Node::* field) const { return blend(grabElement_, grabS_, grabU_, field); }

    // 静止形状里 p 所在（或最近）的单元，s、u 是它在单元内的坐标。
    // 新网格的外圈可能比旧轮廓靠外一点点，这时 s、u 略超出范围，按线性外推
    int restElement(vec2 p, float& s, float& u) const {
        int best = 0;
        float bestInside = -FLT_MAX;
        for (size_t i = 0; i < elements_.size(); i++) {
            const Element& e = elements_[i];
            const vec2 q = e.invDm * (p - nodes_[e.a].rest);
            const float inside = std::min(std::min(q.x, q.y), 1 - q.x - q.y);
            if (inside > bestInside) { bestInside = inside; best = (int)i; s = q.x; u = q.y; }
        }
        return best;
    }

    // 拉力分给哪些节点：权重总和为 1，一部分分给整个球，一部分集中在抓点 at 附近
    void weighGrab(vec2 at) {
        float sum = 0;
        for (size_t i = 0; i < nodes_.size(); i++) {
            float d = glm::length(nodes_[i].x - at) / cfg::GRAB_RADIUS;
            grabWeight_[i] = d < 1 ? nodes_[i].mass * 0.5f * (1 + cosf(3.14159265f * d)) : 0.0f;
            sum += grabWeight_[i];
        }
        for (size_t i = 0; i < nodes_.size(); i++) {
            float share = nodes_[i].mass / mass_;
            float local = sum > 0 ? grabWeight_[i] / sum : share;
            grabWeight_[i] = (1 - cfg::GRAB_LOCAL) * share + cfg::GRAB_LOCAL * local;
        }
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

    void beginStep() {
        // 抓住立刻变软；松手慢慢变硬，免得被压扁的球一下子弹飞
        if (grabbed_) stiff_ = cfg::GRAB_SOFTEN;
        else          stiff_ += (1 - stiff_) * cfg::STIFF_RECOVER;
        std::fill(touching_.begin(), touching_.end(), char(0));
    }

    void endStep(const Bounds& bounds) {
        dampDeformation();
        if (++stepsSinceCheck_ >= 24) {  // 每 0.05 秒查一次，连续 4 次都缠着才动手
            stepsSinceCheck_ = 0;
            woundCount_ = wound() ? woundCount_ + 1 : 0;
            if (woundCount_ >= 4) { restoreShape(bounds); woundCount_ = 0; }
        }
    }

    // 外圈节点排在 nodes_ 末尾，按顺序连起来就是球的轮廓
    size_t rimStart() const { return nodes_.size() - rim_; }

    struct Box {
        vec2 lo, hi;
        bool has(vec2 p) const { return p.x >= lo.x && p.x <= hi.x && p.y >= lo.y && p.y <= hi.y; }
        bool overlaps(const Box& o, float slack = 0) const {
            return lo.x <= o.hi.x + slack && o.lo.x <= hi.x + slack && lo.y <= o.hi.y + slack && o.lo.y <= hi.y + slack;
        }
    };

    Box rimBox() const {
        Box box{ nodes_[rimStart()].x, nodes_[rimStart()].x };
        for (size_t i = rimStart(); i < nodes_.size(); i++) {
            box.lo = glm::min(box.lo, nodes_[i].x);
            box.hi = glm::max(box.hi, nodes_[i].x);
        }
        return box;
    }

    vec2 rimCentre() const {
        vec2 c(0);
        for (size_t i = rimStart(); i < nodes_.size(); i++) c += nodes_[i].x;
        return c / float(rim_);
    }

    // 两个球的接触。返回撞击速度
    static float contact(SoftBody& a, SoftBody& b) {
        // 离得远的不用细看。球多的时候两两配对很多，所以先拿每个细分步算一次的盒子挡掉（留 2 像素余量）
        if (!a.box_.overlaps(b.box_, 2.0f)) return 0;
        const Box boxB = b.rimBox();
        if (!a.rimBox().overlaps(boxB)) return 0;
        // 圆心都快叠上了（正常撞不到这么深）：整个推开。这时再逐点处理只会越缠越紧
        const vec2 gap = a.rimCentre() - b.rimCentre();
        const float dist = glm::length(gap);
        if (dist < cfg::R * cfg::BALL_CORE) {
            const vec2 push = (dist > 1e-3f ? gap / dist : vec2(0, -1)) * (cfg::BALL_MAX_PUSH * 0.5f);
            for (auto& n : a.nodes_) n.x += push;
            for (auto& n : b.nodes_) n.x -= push;
            return 0;
        }
        const float hit = pushOut(a, b, boxB);
        return std::max(hit, pushOut(b, a, a.rimBox()));
    }

    // p 的外圈节点钻进了 q 的轮廓：沿最近的边顶出来，反作用分给那条边的两个端点（动量守恒）。
    // 只往 q 朝着 p 的那半边顶：陷得很深时“最近的边”可能在对面，顶过去两个球就缠在一起了
    static float pushOut(SoftBody& p, SoftBody& q, const Box& qBox) {
        const float grip = 1 - powf(cfg::FRICTION, 1.0f / p.substeps_);  // 接触面上的摩擦
        const vec2 qCentre = q.rimCentre(), towardP = p.rimCentre() - qCentre;
        float impact = 0;
        for (size_t i = p.rimStart(); i < p.nodes_.size(); i++) {
            Node& n = p.nodes_[i];
            if (!qBox.has(n.x)) continue;
            // 一圈边走下来，同时判断节点在不在里面、哪条边最近
            bool inside = false;
            float best = FLT_MAX, along = 0;
            size_t e0 = 0, e1 = 0;
            vec2 toEdge(0);
            for (size_t j = q.rimStart(), k = q.nodes_.size() - 1; j < q.nodes_.size(); k = j++) {
                const vec2 a = q.nodes_[k].x, b = q.nodes_[j].x, ab = b - a;
                if ((a.y > n.x.y) != (b.y > n.x.y) && n.x.x < a.x + (n.x.y - a.y) / ab.y * ab.x) inside = !inside;
                if (glm::dot((a + b) * 0.5f - qCentre, towardP) <= 0) continue;  // 对面的边
                const float len2 = glm::dot(ab, ab);
                const float t = len2 > 0 ? glm::clamp(glm::dot(n.x - a, ab) / len2, 0.0f, 1.0f) : 0.0f;
                const vec2 d = a + ab * t - n.x;
                if (glm::dot(d, d) < best) { best = glm::dot(d, d); along = t; toEdge = d; e0 = k; e1 = j; }
            }
            if (!inside || best < 1e-8f || best == FLT_MAX) continue;

            const float depth = std::sqrt(best);
            const vec2 dir = toEdge / depth;  // 节点往这个方向出去
            Node& u = q.nodes_[e0];
            Node& v = q.nodes_[e1];
            const float wu = 1 - along, wv = along;
            // 想让节点相对那条边改变 1，需要的冲量
            const float heft = 1 / (1 / n.mass + wu * wu / u.mass + wv * wv / v.mass);
            auto apply = [&](vec2 Node::* field, vec2 impulse) {
                n.*field += impulse / n.mass;
                u.*field -= impulse * (wu / u.mass);
                v.*field -= impulse * (wv / v.mass);
            };
            apply(&Node::x, dir * (std::min(depth, cfg::BALL_MAX_PUSH) * heft));
            const vec2 relative = n.v - (u.v * wu + v.v * wv);
            const float closing = -glm::dot(relative, dir);
            if (closing > 0) {  // 还在往里钻
                impact = std::max(impact, closing);
                const float bounce = closing > cfg::BALL_BOUNCE_MIN ? cfg::BALL_E : 0.0f;
                const vec2 sliding = relative + dir * closing;
                const vec2 impulse = (dir * (closing * (1 + bounce)) - sliding * grip) * heft;
                apply(&Node::v, impulse);
                const float strength = glm::length(impulse);  // 只记手里的球给另一个球的力
                if (q.grabbed_) p.pushed_ += strength;
                if (p.grabbed_) q.pushed_ += strength;
            }
            p.touching_[i] = q.touching_[e0] = q.touching_[e1] = 1;
        }
        return impact;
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
    std::vector<char>     touching_;  // 这一步里哪些节点碰着别的球
    Box   box_{};               // 本细分步外圈的包围盒（球多于一个时才算）
    float pushed_ = 0;          // 手里的球给过来的冲量大小累计
    int   rim_, substeps_;      // 网格密度和每步细分次数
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
//   电脑装不下更多球时，现有的球一起摆出质疑脸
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

    void doubt() { doubtTimer_ = cfg::DOUBT_HOLD; }  // 没在笑也没飞的话，质疑一会儿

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

// windowOrigin、windowSize：窗口左上角的屏幕坐标和实际边长（像素）；scale：物理坐标乘它得到像素
std::vector<Vertex> buildBallMesh(const SoftBody& body, vec2 windowOrigin, vec2 windowSize, float scale) {
    auto ndc = [&](vec2 world) {
        vec2 l = (world * scale - windowOrigin) / windowSize;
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
// 渲染：着色器、顶点缓冲和三张表情贴图。每个窗口有自己的一份
// ============================================================
class Renderer {
public:
    // 需要当前线程已有 OpenGL 上下文。三角形下标只在换网格时变，顶点每帧更新
    Renderer(size_t vertexCount, const std::vector<unsigned>& triangles) {
        prog_ = createProgram();

        glGenVertexArrays(1, &vao_);
        glGenBuffers(1, &vbo_);
        glGenBuffers(1, &ebo_);
        setMesh(vertexCount, triangles);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, pos));
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, uv));
        glEnableVertexAttribArray(0);
        glEnableVertexAttribArray(1);
        glEnable(GL_BLEND);
        glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);  // 着色器输出的是预乘过透明度的颜色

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

    // 换网格（球变粗或变细时）。要在自己的上下文里调
    void setMesh(size_t vertexCount, const std::vector<unsigned>& triangles) {
        indexCount_ = (GLsizei)triangles.size();
        glBindVertexArray(vao_);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangles.size() * sizeof(unsigned), triangles.data(), GL_STATIC_DRAW);
        glBindBuffer(GL_ARRAY_BUFFER, vbo_);
        glBufferData(GL_ARRAY_BUFFER, vertexCount * sizeof(Vertex), nullptr, GL_DYNAMIC_DRAW);
    }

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
        // 抗锯齿：球边按“离球心多远”算，在边内侧用一个屏幕像素从不透明过渡到透明，
        // 变形、缩放后都是这样，和贴图自己有没有透明边无关
        const char* fs = R"(#version 330 core
in vec2 uv; out vec4 col; uniform sampler2D tex;
void main(){
    vec2 d = uv - 0.5;
    float r = length(d) * 2.0;                      // 静止形状里离球心多远，1 = 网格外沿
    float pixel = length(vec2(dFdx(r), dFdy(r)));   // 一个屏幕像素跨多少 r
    float edge = clamp((0.995 - r) / pixel, 0.0, 1.0);
    vec4 t = texture(tex, uv, -0.5);                // 偏清晰半级
    float a = t.a * edge;
    col = vec4(t.rgb * a, a);                       // 桌面合成要预乘过透明度的颜色
})";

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

    // 圆形素材最外圈往往是透明的：沿半径把里面的颜色铺出去。球边的透明度统一由着色器算，
    // 缩小取样时也不会把透明处的杂色混进来
    static void fillRim(unsigned char* rgba, int w, int h) {
        const float inner = 0.955f;  // 这个半径以内原样保留
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++) {
                unsigned char* p = rgba + (y * w + x) * 4;
                const vec2 q((x + 0.5f) / w * 2 - 1, (y + 0.5f) / h * 2 - 1);
                const float r = glm::length(q);
                if (r <= inner + 0.01f || p[3] == 255) continue;
                const vec2 from = (q * (inner / r) + 1.0f) * 0.5f;
                const unsigned char* s = rgba + (int(from.y * h) * w + int(from.x * w)) * 4;
                std::copy(s, s + 4, p);
            }
    }

    // 读取失败返回 0
    static GLuint loadTexture(const char* name) {
        const Asset file = loadAsset(name);
        if (!file.data) return 0;
        int w, h, n;
        stbi_set_flip_vertically_on_load(true);
        unsigned char* d = stbi_load_from_memory((const stbi_uc*)file.data, (int)file.size, &w, &h, &n, 4);
        if (!d) return 0;
        if (n == 4) fillRim(d, w, h);
        GLuint t; glGenTextures(1, &t); glBindTexture(GL_TEXTURE_2D, t);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, d);
        glGenerateMipmap(GL_TEXTURE_2D);  // 贴图比球大好几倍：用多级贴图，细线和牙齿缩小后不闪
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        if (glfwExtensionSupported("GL_EXT_texture_filter_anisotropic"))  // 压扁、拉长时只有一个方向缩得多，别让另一个方向跟着糊
            glTexParameterf(GL_TEXTURE_2D, 0x84FE /* GL_TEXTURE_MAX_ANISOTROPY_EXT */, 8.0f);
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
// 所有窗口共用的东西：GLFW 的生命周期、光标、屏幕范围、帧节拍
// ============================================================
enum class CursorShape { Arrow, Hand, Move };  // 都用系统自带光标，跟随用户的光标主题

class Desktop {
public:
    Desktop() {
        glfwInit();
        hand_ = glfwCreateStandardCursor(GLFW_POINTING_HAND_CURSOR);
        move_ = glfwCreateStandardCursor(GLFW_RESIZE_ALL_CURSOR);
    }

    ~Desktop() { glfwTerminate(); }  // 光标也在这里一起释放

    Desktop(const Desktop&) = delete;
    Desktop& operator=(const Desktop&) = delete;

    struct Screen {
        Bounds area;         // 球能活动的范围（屏幕像素）
        float  scale;        // 球该放大几倍
        int    refreshRate;
    };

    // 现在的主屏。读不到（正在切换、显示器全关了）返回 false。
    // 主屏工作区 = 屏幕去掉任务栏；它的底边比屏幕底边高，说明任务栏在底部且没隐藏
    bool screen(Screen& out) const {
        GLFWmonitor* mon = glfwGetPrimaryMonitor();
        const GLFWvidmode* vm = mon ? glfwGetVideoMode(mon) : nullptr;
        if (!vm) return false;
        int mx, my, wx, wy, ww = 0, wh = 0;
        glfwGetMonitorPos(mon, &mx, &my);
        glfwGetMonitorWorkarea(mon, &wx, &wy, &ww, &wh);
        // 按短边算：横屏就是按高度，竖屏按宽度
        const float scale = glm::clamp(std::min(vm->width, vm->height) / cfg::REF_SCREEN, cfg::SCALE_MIN, cfg::SCALE_MAX);
        if (ww < 2 * cfg::R * scale || wh < 2 * cfg::R * scale) return false;
        out.area = { (float)wx, (float)wy, float(wx + ww), float(wy + wh), (wy + wh) < (my + vm->height) };
        out.scale = scale;
        out.refreshRate = vm->refreshRate > 0 ? vm->refreshRate : 60;
        return true;
    }

    double time() const { return glfwGetTime(); }

    GLFWcursor* cursor(CursorShape shape) const {
        return shape == CursorShape::Hand ? hand_ : shape == CursorShape::Move ? move_ : nullptr;
    }

    // 所有窗口都画完以后调一次：等桌面合成器刷新，再处理事件
    void nextFrame() {
        // 每个屏幕刷新周期只画一帧，不空转，也不攒帧
        if (FAILED(DwmFlush())) std::this_thread::sleep_for(std::chrono::milliseconds(8));
        glfwPollEvents();
    }

private:
    GLFWcursor* hand_ = nullptr;
    GLFWcursor* move_ = nullptr;
};

// ============================================================
// 透明、无边框、置顶的小窗口，连同它的 OpenGL 上下文
// ============================================================
class OverlayWindow {
public:
    // 造出来先不显示，画好第一帧才露面。造完时它的上下文是当前上下文
    OverlayWindow(const Desktop& desktop, int size, const char* title) : desktop_(desktop) {
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_TRANSPARENT_FRAMEBUFFER, GLFW_TRUE);
        glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
        glfwWindowHint(GLFW_FLOATING, GLFW_TRUE);
        glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        win_ = glfwCreateWindow(size, size, title, nullptr, nullptr);
        glfwMakeContextCurrent(win_);
        glfwSwapInterval(0);  // 节拍交给桌面合成器（见 Desktop::nextFrame）：这种透明窗口上垂直同步可能不生效
        gladLoadGLLoader((GLADloadproc)glfwGetProcAddress);
    }

    ~OverlayWindow() { glfwDestroyWindow(win_); }

    OverlayWindow(const OverlayWindow&) = delete;
    OverlayWindow& operator=(const OverlayWindow&) = delete;

    void makeCurrent() { glfwMakeContextCurrent(win_); }

    // 鼠标的屏幕坐标 = 窗口位置 + 窗口内坐标
    vec2 cursorPos() const {
        double cx, cy; int px, py;
        glfwGetCursorPos(win_, &cx, &cy);
        glfwGetWindowPos(win_, &px, &py);
        return vec2(px + cx, py + cy);
    }

    bool wantsClose() const { return glfwWindowShouldClose(win_) != 0; }                // Alt+F4
    bool escapeDown() const { return glfwGetKey(win_, GLFW_KEY_ESCAPE) == GLFW_PRESS; }  // 这个窗口在前台时按着 Esc

    // 窗口左上角现在的屏幕坐标
    vec2 position() const {
        int x, y;
        glfwGetWindowPos(win_, &x, &y);
        return vec2(x, y);
    }

    struct Move { OverlayWindow* window; int x, y; };

    // 一次把要挪的窗口全挪到位：打包交给系统比一个个挪快得多（十来个窗口时快两三倍）
    static void moveAll(const std::vector<Move>& moves) {
        if (moves.empty()) return;
        HDWP batch = BeginDeferWindowPos((int)moves.size());
        for (const Move& m : moves)
            if (batch) batch = DeferWindowPos(batch, glfwGetWin32Window(m.window->win_), nullptr, m.x, m.y, 0, 0,
                                              SWP_NOSIZE | SWP_NOZORDER | SWP_NOACTIVATE | SWP_NOOWNERZORDER);
        if (batch && EndDeferWindowPos(batch)) return;
        for (const Move& m : moves) glfwSetWindowPos(m.window->win_, m.x, m.y);  // 打包不成就一个个挪
    }

    // 换分辨率、换缩放比例时系统可能改动窗口大小：改回 side，画面区域跟着实际大小走。
    // 返回窗口现在的实际大小。要在它的上下文是当前上下文时调
    vec2 keepSize(int side) {
        int w = 0, h = 0, fw = 0, fh = 0;
        glfwGetWindowSize(win_, &w, &h);
        if (w > 0 && h > 0 && (w != side || h != side)) {
            glfwSetWindowSize(win_, side, side);
            glfwGetWindowSize(win_, &w, &h);
        }
        glfwGetFramebufferSize(win_, &fw, &fh);
        glViewport(0, 0, fw, fh);
        return w > 0 && h > 0 ? vec2((float)w, (float)h) : vec2((float)side);
    }

    void setCursor(CursorShape shape) {
        if (shape == shape_) return;
        shape_ = shape;
        glfwSetCursor(win_, desktop_.cursor(shape));
    }

    // 打开后整个窗口不接鼠标，点击落到后面的东西上
    void setClickThrough(bool through) {
        if (through == through_) return;
        through_ = through;
        glfwSetWindowAttrib(win_, GLFW_MOUSE_PASSTHROUGH, through ? GLFW_TRUE : GLFW_FALSE);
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

    // 把画好的一帧交出去
    void present() {
        glfwSwapBuffers(win_);
        if (!shown_) { glfwShowWindow(win_); shown_ = true; }
    }

private:
    const Desktop& desktop_;
    GLFWwindow* win_ = nullptr;
    CursorShape shape_ = CursorShape::Arrow;
    bool shown_ = false;
    bool through_ = false;
    std::function<void(bool)> leftButton_;
};

// ============================================================
// 变声滑块：一个由形变推动的“滑动变阻器”。
// 物理上东西越小、绷得越紧，振动频率越高，所以：压扁（面积缩小）往上滑，拉长往下滑。
// 幅度是故意夸张过的。
// ============================================================
class VoiceSlider {
public:
    // 每帧调用一次，返回音调倍率（1 = 原声）。pressed 是手里的球压它有多狠（0~1）
    float update(const SoftBody::Shape& s, float pressed, float frameDt) {
        // 同一个椭圆可能是压出来的也可能是拉出来的，靠有没有贴着墙或别的球区分
        const float onWall = std::min(s.touch / cfg::TOUCH_FULL, 1.0f);
        pressed_ = std::max(pressed, pressed_ - frameDt / cfg::PRESS_RELEASE);  // 压完慢慢松
        squeeze_ = std::max(onWall * ramp(1 - s.area, cfg::SQUEEZE_DEAD, cfg::SQUEEZE_FULL), pressed_);
        // 刚被压飞出去时的拉长不算数，免得尖叫完立刻变成水牛音
        stretch_ = pressed_ > 0 ? 0.0f : (1 - onWall) * ramp(s.reach - 1, cfg::STRETCH_DEAD, cfg::STRETCH_FULL);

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

    // 超过 dead 开始算，到 full 为 1
    static float ramp(float value, float dead, float full) {
        return std::min(std::max((value - dead) / (full - dead), 0.0f), 1.0f);
    }

private:
    float squeeze_ = 0, stretch_ = 0, semitones_ = 0, pressed_ = 0;
};

// ============================================================
// 声音输出：不管开几个球，声卡只打开一次。几路笑声叠起来超过上限时整体压一下，不爆音
// ============================================================
constexpr const char* LAUGH_FILES[] = { "laugh_a.wav", "laugh_b.wav", "laugh_c.wav", "laugh_full.wav" };  // 最后一个是完整版

class AudioEngine {
public:
    AudioEngine() {
        ma_engine_config config = ma_engine_config_init();
        config.onProcess = limit;
        config.pProcessUserData = this;
        ready_ = ma_engine_init(&config, &engine_) == MA_SUCCESS;
        if (ready_) registerSounds();
    }

    ~AudioEngine() { if (ready_) ma_engine_uninit(&engine_); }

    AudioEngine(const AudioEngine&) = delete;
    AudioEngine& operator=(const AudioEngine&) = delete;

    ma_engine* get() { return ready_ ? &engine_ : nullptr; }  // 没有声卡时是空

private:
    // 把打包在 exe 里的笑声按文件名登记给引擎，之后照常按名字打开
    void registerSounds() {
        for (const char* name : LAUGH_FILES) {
            const Asset file = loadAsset(name);
            if (file.data)
                ma_resource_manager_register_encoded_data(ma_engine_get_resource_manager(&engine_), name, file.data, file.size);
        }
    }

    // 混音完成后在声音线程里调用：超过上限立刻压低，之后慢慢放回来
    static void limit(void* user, float* frames, ma_uint64 count) {
        auto* self = static_cast<AudioEngine*>(user);
        const ma_uint32 channels = ma_engine_get_channels(&self->engine_);
        for (ma_uint64 i = 0; i < count; i++, frames += channels) {
            float peak = 0;
            for (ma_uint32 c = 0; c < channels; c++) peak = std::max(peak, std::fabs(frames[c]));
            self->gain_ += (1 - self->gain_) * 0.0002f;
            if (peak * self->gain_ > cfg::PEAK_LIMIT) self->gain_ = cfg::PEAK_LIMIT / peak;
            for (ma_uint32 c = 0; c < channels; c++) frames[c] *= self->gain_;
        }
    }

    ma_engine engine_;
    float gain_ = 1;  // 只有声音线程碰它
    bool  ready_ = false;
};

// ============================================================
// 一个球的笑声。什么时候笑、笑哪一段由 LaughDirector 决定。
// 没有声卡时静默，打不开的音频文件跳过
// ============================================================
class LaughPlayer {
public:
    static constexpr int SHORT_CLIPS = 3;                // 前几个是短段
    static constexpr int FULL = SHORT_CLIPS;             // 最后一个是完整版
    static constexpr int CLIPS = SHORT_CLIPS + 1;

    explicit LaughPlayer(ma_engine* engine) {
        if (!engine) return;
        static_assert(sizeof(LAUGH_FILES) / sizeof(LAUGH_FILES[0]) == CLIPS, "笑声文件数要和 CLIPS 一致");
        for (int i = 0; i < CLIPS; i++)  // 同一个文件的数据由引擎缓存，各个球共用
            loaded_[i] = ma_sound_init_from_file(engine, LAUGH_FILES[i], 0, nullptr, nullptr, &sounds_[i]) == MA_SUCCESS;
    }

    ~LaughPlayer() {
        for (int i = 0; i < CLIPS; i++)
            if (loaded_[i]) ma_sound_uninit(&sounds_[i]);
    }

    LaughPlayer(const LaughPlayer&) = delete;
    LaughPlayer& operator=(const LaughPlayer&) = delete;

    // 从头播第 i 段（自己别的段停掉），基础音调每次随机
    void play(int i) {
        if (!loaded_[i]) return;
        for (int k = 0; k < CLIPS; k++)
            if (k != i && loaded_[k]) ma_sound_stop(&sounds_[k]);
        base_[i] = cfg::LAUGH_PITCH_MIN + cfg::LAUGH_PITCH_RANGE * (rand() / float(RAND_MAX));
        ma_sound_reset_stop_time_and_fade(&sounds_[i]);  // 上次可能是淡出停的
        ma_sound_set_pitch(&sounds_[i], base_[i] * scale_);
        ma_sound_seek_to_pcm_frame(&sounds_[i], 0);
        ma_sound_start(&sounds_[i]);
        fading_ = false;
        if (i < SHORT_CLIPS) lastShort_ = i;
    }

    void fadeOut() {
        for (int i = 0; i < CLIPS; i++)
            if (loaded_[i] && ma_sound_is_playing(&sounds_[i]))
                ma_sound_stop_with_fade_in_milliseconds(&sounds_[i], cfg::LAUGH_FADE_MS);
        fading_ = true;
    }

    // 实时变声：正在播的声音立刻跟着变
    void setPitch(float scale) {
        scale_ = scale;
        for (int i = 0; i < CLIPS; i++)
            if (loaded_[i]) ma_sound_set_pitch(&sounds_[i], base_[i] * scale_);
    }

    bool isPlaying() const {  // 包括正在淡出的
        for (int i = 0; i < CLIPS; i++)
            if (loaded_[i] && ma_sound_is_playing(&sounds_[i])) return true;
        return false;
    }

    bool singing() const { return !fading_ && isPlaying(); }  // 占着一个出声名额
    bool singing(int i) const { return !fading_ && loaded_[i] && ma_sound_is_playing(&sounds_[i]); }
    bool has(int i) const { return loaded_[i]; }
    int  lastShort() const { return lastShort_; }

    // 下面是调度用的记录
    float    sinceHit = cfg::LAUGH_REHIT_GAP;  // 距上次重撞多久
    float    waiting = 0;                      // 想笑但还没轮到，还愿意等几秒
    unsigned turn = 0;                         // 第几个开口的，越小越早
    float    catching = 0;                     // 被传染了，再过几秒跟着笑
    float    immune = 0;                       // 还有几秒内不会再被传染
    bool     caught = false;                   // 这次想笑是被传染的

private:
    ma_sound sounds_[CLIPS];
    bool     loaded_[CLIPS] = {};
    float    base_[CLIPS] = { 1, 1, 1, 1 };    // 每段这次播放的基础音调
    float    scale_ = 1;                       // 变声滑块给的倍率
    int      lastShort_ = -1;                  // 上一次播的短段
    bool     fading_ = false;
};

// ============================================================
// 笑声调度：撞一下随机笑一段；还在笑的时候又撞上，就换成完整版笑个够。
// 球多了以后的规矩（免得吵成一团）：
//   同时最多 MAX_VOICES 个球出声；手里抓着的球优先，会让最早开口的球收声
//   两个球不同时开口，错开一点；尽量不放同一段，完整版同一时间只放一份
//   笑声会传染给附近的球，同样要遵守上面几条
// ============================================================
class LaughDirector {
public:
    struct Singer {
        LaughPlayer* voice;
        float impact;    // 这个球本帧最大撞击速度
        bool  kneading;  // 抓着用力捏够久了，或者正被手里的球使劲压
        bool  grabbed;
        vec2  at;        // 球心，判断传染距离用
    };

    // 每帧调用一次，singers 是现在所有的球
    void conduct(const std::vector<Singer>& singers, float frameDt) {
        sinceStart_ += frameDt;
        for (const Singer& s : singers) {
            LaughPlayer& v = *s.voice;
            v.sinceHit += frameDt;
            v.waiting = std::max(0.0f, v.waiting - frameDt);
            const bool hit = s.impact > cfg::LAUGH_IMPACT;
            const bool newHit = hit && v.sinceHit > cfg::LAUGH_REHIT_GAP;
            if (hit) v.sinceHit = 0;
            v.immune = std::max(0.0f, v.immune - frameDt);
            const bool catchNow = v.catching > 0 && (v.catching -= frameDt) <= 0;
            if (v.singing()) {
                v.waiting = 0;
                v.catching = 0;
                if (newHit && !playing(singers, LaughPlayer::FULL)) v.play(LaughPlayer::FULL);
            } else if (hit || s.kneading) {
                v.waiting = cfg::LAUGH_WAIT;
                v.caught = false;
            } else if (catchNow) {
                v.waiting = cfg::LAUGH_WAIT;
                v.caught = true;
                v.immune = cfg::CATCH_COOLDOWN;
            }
        }
        for (bool grabbedFirst : { true, false })
            for (const Singer& s : singers)
                if (s.grabbed == grabbedFirst && s.voice->waiting > 0) tryStart(singers, s);
    }

private:
    static bool playing(const std::vector<Singer>& singers, int clip) {
        for (const Singer& s : singers)
            if (s.voice->singing(clip)) return true;
        return false;
    }

    void tryStart(const std::vector<Singer>& singers, const Singer& s) {
        LaughPlayer& v = *s.voice;
        // 别的球刚开口：等一小会儿（抓着的球不用等）
        if (!s.grabbed && lastStarter_ != &v && sinceStart_ < cfg::LAUGH_STAGGER) return;
        int count = 0;
        LaughPlayer* oldest = nullptr;  // 能让位的里面开口最早的
        for (const Singer& other : singers) {
            if (!other.voice->singing()) continue;
            count++;
            if (!other.grabbed && (!oldest || other.voice->turn < oldest->turn)) oldest = other.voice;
        }
        if (count >= cfg::MAX_VOICES) {
            if (!s.grabbed || !oldest) return;
            oldest->fadeOut();
        }
        const int clip = pickClip(singers, v);
        if (clip < 0) return;
        v.play(clip);
        v.turn = ++turns_;
        v.waiting = 0;
        v.catching = 0;
        lastStarter_ = &v;
        sinceStart_ = 0;
        if (!v.caught) spread(singers, s);
    }

    // 一个球自己笑起来了：附近的球有一定机会过一会儿跟着笑
    static void spread(const std::vector<Singer>& singers, const Singer& from) {
        for (const Singer& other : singers) {
            LaughPlayer& v = *other.voice;
            if (&v == from.voice || v.singing() || v.catching > 0 || v.immune > 0) continue;
            if (glm::length(other.at - from.at) > cfg::CATCH_RANGE || random01() > cfg::CATCH_CHANCE) continue;
            v.catching = cfg::CATCH_DELAY_MIN + (cfg::CATCH_DELAY_MAX - cfg::CATCH_DELAY_MIN) * random01();
        }
    }

    static float random01() { return rand() / float(RAND_MAX); }

    // 随机挑一段短的：优先挑别的球没在放的，其次不和自己上一段重复。一段都没有返回 -1
    static int pickClip(const std::vector<Singer>& singers, const LaughPlayer& v) {
        int choices[LaughPlayer::SHORT_CLIPS], count = 0, bestScore = -1;
        for (int i = 0; i < LaughPlayer::SHORT_CLIPS; i++) {
            if (!v.has(i)) continue;
            const int score = (playing(singers, i) ? 0 : 2) + (i != v.lastShort() ? 1 : 0);
            if (score > bestScore) { bestScore = score; count = 0; }
            if (score == bestScore) choices[count++] = i;
        }
        return count ? choices[rand() % count] : -1;
    }

    const LaughPlayer* lastStarter_ = nullptr;  // 只用来比较，不解引用
    float    sinceStart_ = cfg::LAUGH_STAGGER;
    unsigned turns_ = 0;
};

// ============================================================
// 一个球身上的全部东西：窗口、身体、贴图、嗓子、表情
// ============================================================
struct Ball {
    // 缩放倍率 scale 下窗口的边长（像素）
    static int side(float scale) { return (int)lroundf(cfg::WIN * scale); }

    Ball(const Desktop& desktop, ma_engine* audio, vec2 position, int detail, float scale)
        : window(desktop, side(scale), "blob"),
          body(position, detail),
          renderer(body.nodes().size(), body.triangles()),
          laugh(std::make_unique<LaughPlayer>(audio)) {}

    ~Ball() { window.makeCurrent(); }  // 贴图和缓冲要在自己的上下文里删

    // 窗口跟着球走（球在正中）。已经在该在的位置返回 false
    bool wantsMove(OverlayWindow::Move& move, float scale) {
        const vec2 corner = body.centroid() * scale - vec2(side(scale) * 0.5f);
        move = { &window, (int)corner.x, (int)corner.y };
        const vec2 at = window.position();
        return move.x != (int)at.x || move.y != (int)at.y;
    }

    // 画到自己的窗口上。按窗口实际的位置和大小画，系统动过窗口也对得齐
    void paint(Mood mood, float scale) {
        window.makeCurrent();
        const vec2 size = window.keepSize(side(scale));
        renderer.draw(buildBallMesh(body, window.position(), size, scale), mood);
        window.present();
    }

    // 换网格密度
    void setDetail(int rim) {
        window.makeCurrent();
        body.setDetail(rim);
        renderer.setMesh(body.nodes().size(), body.triangles());
    }

    // 按声明顺序构造、反序析构：window 必须排在 renderer 之前
    OverlayWindow window;
    SoftBody      body;
    Renderer      renderer;
    std::unique_ptr<LaughPlayer> laugh;  // 球关掉后它还要活一小会儿，把声音淡出完
    VoiceSlider   voice;
    Expression    expression;
    float kneadingTime = 0;  // 抓着用力捏/拉了多久
    float impact = 0;        // 本帧最大撞击速度
    float pressure = 0;      // 手里的球压在它身上的力（平滑过的）
};

// ============================================================
// 边跑边量这台电脑算一帧要花多少时间：生新球前靠它估计装不装得下
// ============================================================
struct Meter {
    double unit  = 0;       // 物理：一个单元算一个细分步（秒）
    double move  = 0.0002;  // 打包挪窗口时每个窗口的份（秒），另有固定开销约 MOVE_FIXED 份
    double paint = 0.0004;  // 画一个球并交出画面（秒）
    static constexpr double MOVE_FIXED = 3;  // 一次打包本身相当于挪几个窗口
    // 变快时跟得快、变慢时跟得慢：偶尔卡一下的样本不该让估计跳上去（真忙不过来另有 watchLoad 兜底）
    static void mix(double& average, double sample) { average += (sample - average) * (sample < average ? 0.08 : 0.02); }
};

// ============================================================
// 应用：管理所有的球、跑主循环
// ============================================================
class App {
public:
    // newBall：再次运行程序时发来的“多生一个球”信号（可以是空）
    explicit App(HANDLE newBall = nullptr)
        : newBall_(newBall),
          unit_(SoftBody::measureUnitCost()) {
        meter_.unit = unit_;
        detail_ = detailFor(1);
        Desktop::Screen screen;
        if (desktop_.screen(screen)) useScreen(screen);
        spawn();
    }

    // 直到所有球都关掉
    void run() {
        double last = desktop_.time();
        while (!balls_.empty()) {
            double now = desktop_.time();
            float frameDt = std::min(float(now - last), cfg::MAX_FRAME_DT);
            last = now;
            tick(frameDt);
        }
    }

private:
    // 一帧
    void tick(float frameDt) {
        const double began = desktop_.time();
        simulate(frameDt);
        updateVoices(frameDt);
        drawAll(frameDt);
        const double busy = desktop_.time() - began;
        desktop_.nextFrame();  // 鼠标回调在这里触发
        for (auto& b : balls_)
            if (b->window.escapeDown()) { quitAll(); return; }
        watchLoad(busy, frameDt);
        removeClosed();
        acceptNewBalls(frameDt);
        if ((screenCheck_ -= frameDt) <= 0) {
            screenCheck_ = cfg::SCREEN_CHECK;
            followScreen();
        }
        updatePointer();
    }

    // 先把要动的窗口一起挪到位，再逐个画。球多到每帧画不过来时，
    // 手里抓着的球照样每帧画（跟手最要紧），其他球轮流画
    void drawAll(float frameDt) {
        const int every = paintEvery();
        frame_++;
        std::vector<std::pair<Ball*, Mood>> due;
        std::vector<OverlayWindow::Move> moves;
        OverlayWindow::Move move;
        for (size_t i = 0; i < balls_.size(); i++) {
            Ball& b = *balls_[i];
            const Mood mood = b.expression.update(b.body.grabbed(), b.laugh->isPlaying(),
                                                  glm::length(b.body.meanVelocity()), frameDt);
            if (!b.body.grabbed() && (frame_ + i) % every != 0) continue;
            due.push_back({ &b, mood });
            if (b.wantsMove(move, scale_)) moves.push_back(move);
        }
        const double began = desktop_.time();
        OverlayWindow::moveAll(moves);
        const double moved = desktop_.time();
        for (auto& d : due) d.first->paint(d.second, scale_);
        if (settling_ > 0) return;
        if (!moves.empty()) Meter::mix(meter_.move, (moved - began) / (moves.size() + Meter::MOVE_FIXED));
        if (!due.empty()) Meter::mix(meter_.paint, (desktop_.time() - moved) / due.size());
    }

    // 没抓着的球最多可以几帧画一次：画面仍不低于每秒 60 帧
    int slowestEvery() const { return std::max(1, (refresh_ + 5) / 60); }

    // 按所有球都在动来估：count 个球、其他球 every 帧画一次时，一帧里的活占帧时长多少
    double estimateLoad(int count, int detail, int every) const {
        const double physics = count * SoftBody::costOf(meter_.unit, detail);
        const double painted = 1 + (count - 1) / double(every);  // 抓着的那个每帧都画
        const double drawing = (painted + Meter::MOVE_FIXED) * meter_.move + painted * meter_.paint;
        return physics + drawing * refresh_;
    }

    // 现在其他球几帧画一次：装得下就每帧画
    int paintEvery() const {
        int every = 1;
        while (every < slowestEvery() && estimateLoad((int)balls_.size(), detail_, every) > cfg::FRAME_LOAD) every++;
        return every;
    }

    // count 个球时用多密的网格：每个球一份预算，球多到合起来超过总额就平分总额
    int detailFor(int count) const {
        const double budget = std::min(cfg::PHYSICS_BUDGET, cfg::PHYSICS_SHARE / std::max(count, 1));
        return SoftBody::detailFor(unit_, budget * detailScale_);
    }

    // 球数或忙闲变了：重新定网格密度，现有的球跟着换
    void retune(int count) {
        const int rim = detailFor(count);
        if (rim != detail_) {
            detail_ = rim;
            for (auto& b : balls_) b->setDetail(rim);
        }
        settling_ = SETTLE_FRAMES;  // 换网格、开窗口那几帧的耗时不算数
    }

    // 速度优先：实际忙不过来（比如别的程序抢走了电脑）持续一秒，就把网格再调粗
    void watchLoad(double busy, float frameDt) {
        if (settling_ > 0) { settling_--; return; }
        overload_ = busy * refresh_ > cfg::OVERLOAD ? overload_ + frameDt : 0;
        if (overload_ < 1 || detail_ <= cfg::DETAIL_MIN) return;
        overload_ = 0;
        detailScale_ *= 0.7f;
        retune((int)balls_.size());
    }

    // 加一个球以后还装得下吗（其他球的画面降到最低每秒 60 帧也算装得下）
    bool roomForOneMore() const {
        const int count = (int)balls_.size() + 1;
        return estimateLoad(count, detailFor(count), slowestEvery()) <= cfg::FRAME_LOAD;
    }

    // 分辨率、任务栏或主屏变了（换分辨率、远程桌面连上来……）：换成新的活动范围，球跟着搬过去
    void followScreen() {
        Desktop::Screen now;
        if (!desktop_.screen(now)) return;
        const Bounds from = bounds_;
        const float oldScale = scale_;
        useScreen(now);
        if (from.left == bounds_.left && from.top == bounds_.top && from.right == bounds_.right
            && from.bottom == bounds_.bottom && from.trampoline == bounds_.trampoline && oldScale == scale_) return;
        moveBalls(from, bounds_);
    }

    // 记下屏幕的缩放倍率和刷新率，把活动范围从像素换成物理坐标
    void useScreen(const Desktop::Screen& s) {
        scale_ = s.scale;
        refresh_ = s.refreshRate;
        bounds_ = { s.area.left / scale_, s.area.top / scale_, s.area.right / scale_, s.area.bottom / scale_, s.area.trampoline };
    }

    // 鼠标现在的物理坐标。window 随便哪个球的窗口都行
    vec2 cursorIn(const OverlayWindow& window) const { return window.cursorPos() / scale_; }

    // 每个球保持它在屏幕上的相对位置（贴地的还贴地）；缩小后挤到一起的先推开，免得一开算就炸开
    void moveBalls(const Bounds& from, const Bounds& to) {
        const vec2 fromLo = vec2(from.left, from.top) + cfg::R, fromHi = vec2(from.right, from.bottom) - cfg::R;
        const vec2 toLo = vec2(to.left, to.top) + cfg::R, toHi = glm::max(vec2(to.right, to.bottom) - cfg::R, toLo);
        std::vector<vec2> target;
        for (auto& b : balls_) {
            b->body.release();  // 屏幕一换，鼠标位置也跳了
            const vec2 relative = (b->body.centroid() - fromLo) / glm::max(fromHi - fromLo, vec2(1));
            target.push_back(glm::mix(toLo, toHi, glm::clamp(relative, vec2(0), vec2(1))));
        }
        for (int pass = 0; pass < 200; pass++) {
            bool crowded = false;
            for (size_t i = 0; i < target.size(); i++)
                for (size_t j = i + 1; j < target.size(); j++) {
                    const vec2 gap = target[i] - target[j];
                    const float d = glm::length(gap);
                    if (d >= 2 * cfg::R - 0.5f) continue;
                    const vec2 push = (d > 1e-3f ? gap / d : vec2(1, 0)) * ((2 * cfg::R - d) * 0.5f);
                    target[i] = glm::clamp(target[i] + push, toLo, toHi);
                    target[j] = glm::clamp(target[j] - push, toLo, toHi);
                    crowded = true;
                }
            if (!crowded) break;
        }
        for (size_t i = 0; i < balls_.size(); i++) balls_[i]->body.teleport(target[i]);
    }

    // 添一个球
    void spawn() {
        retune((int)balls_.size() + 1);
        balls_.push_back(std::make_unique<Ball>(desktop_, audio_.get(), spawnPosition(), detail_, scale_));
        Ball* ball = balls_.back().get();
        ball->window.onLeftButton([this, ball](bool pressed) { handleLeftButton(*ball, pressed); });
        sinceSpawn_ = 0;
    }

    // 在屏幕上半部分找个空位让新球掉下来（第一个球在正中）；挤满了就挑离别人最远的地方
    vec2 spawnPosition() const {
        const float width = bounds_.right - bounds_.left, height = bounds_.bottom - bounds_.top;
        const float gapWanted = cfg::R * 2.5f;
        vec2 best(0);
        float bestGap = -1;
        for (float y : { bounds_.top + height * 0.3f, bounds_.top + cfg::R * 1.5f })
            for (int k = 0; k * gapWanted <= width * 0.5f - cfg::R; k++)
                for (int side : { 1, -1 }) {
                    const vec2 p(bounds_.left + width * 0.5f + side * k * gapWanted, y);
                    float gap = FLT_MAX;
                    for (auto& b : balls_) gap = std::min(gap, glm::length(b->body.centroid() - p));
                    if (gap >= gapWanted) return p;
                    if (gap > bestGap) { bestGap = gap; best = p; }
                }
        return best;
    }

    // 请求排队，一次生一个，隔一会儿再生下一个，让测量跟上。
    // 电脑装不下了就不生，现有的球摆出质疑脸
    void acceptNewBalls(float frameDt) {
        while (newBall_ && WaitForSingleObject(newBall_, 0) == WAIT_OBJECT_0) waiting_++;
        sinceSpawn_ += frameDt;
        if (waiting_ == 0 || (!balls_.empty() && sinceSpawn_ < cfg::SPAWN_GAP)) return;
        if (balls_.empty() || roomForOneMore()) {
            waiting_--;
            spawn();
        } else {
            waiting_ = 0;
            for (auto& b : balls_) b->expression.doubt();
        }
    }

    // Esc：所有球一起关掉（排队等着生成的也不要了），声音淡出完程序结束
    void quitAll() {
        std::vector<std::unique_ptr<Ball>> gone;
        gone.swap(balls_);  // 先让列表空着：销毁窗口时系统可能回调进来遍历它
        for (auto& b : gone) {
            b->laugh->fadeOut();
            farewells_.push_back(std::move(b->laugh));
        }
        gone.clear();  // 窗口立刻消失
        std::this_thread::sleep_for(std::chrono::milliseconds(cfg::LAUGH_FADE_MS + 30));
    }

    void removeClosed() {
        const size_t before = balls_.size();
        for (size_t i = 0; i < balls_.size(); ) {
            if (!balls_[i]->window.wantsClose()) { i++; continue; }
            for (auto& b : balls_) b->body.release();  // 关窗时可能正按着鼠标
            // 先从列表里拿出来再销毁：销毁窗口时系统可能回调进来遍历列表
            std::unique_ptr<Ball> gone = std::move(balls_[i]);
            balls_.erase(balls_.begin() + i);
            gone->laugh->fadeOut();
            farewells_.push_back(std::move(gone->laugh));
        }
        if (balls_.size() == before || balls_.empty()) return;
        detailScale_ = 1;  // 球少了，之前因为忙调粗的网格可以重新来过
        overload_ = 0;
        retune((int)balls_.size());
    }

    // 鼠标不在球上时让那个窗口穿透，点得到后面的东西；压在球上换手指，抓住换四向箭头
    void updatePointer() {
        for (auto& b : balls_) {
            const bool held = b->body.grabbed();
            const bool over = held || b->body.contains(cursorIn(b->window));
            b->window.setClickThrough(!over);
            b->window.setCursor(held ? CursorShape::Move : over ? CursorShape::Hand : CursorShape::Arrow);
        }
    }

    // 笑声：撞击触发；抓着捏或拉得够久、被手里的球使劲压也会触发；还会传染。
    // 音调始终跟着各自受的挤压和拉扯走
    void updateVoices(float frameDt) {
        std::vector<LaughDirector::Singer> singers;
        for (auto& b : balls_) {
            const float pressed = VoiceSlider::ramp(b->pressure, cfg::PRESS_DEAD, cfg::PRESS_FULL);
            const float pitch = b->voice.update(b->body.shape(bounds_), pressed, frameDt);
            const bool kneading = b->body.grabbed() && b->voice.intensity() > cfg::AUTO_LAUGH_LEVEL;
            b->kneadingTime = kneading ? b->kneadingTime + frameDt : 0;
            b->laugh->setPitch(pitch);
            const bool squealing = !b->body.grabbed() && pressed > cfg::AUTO_LAUGH_LEVEL;  // 被压是一瞬间的事，不用等
            singers.push_back({ b->laugh.get(), b->impact, squealing || b->kneadingTime >= cfg::AUTO_LAUGH_HOLD,
                                b->body.grabbed(), b->body.centroid() });
        }
        director_.conduct(singers, frameDt);
        farewells_.erase(std::remove_if(farewells_.begin(), farewells_.end(),
                                        [](const std::unique_ptr<LaughPlayer>& v) { return !v->isPlaying(); }),
                         farewells_.end());
    }

    // 按固定步长推进所有球，本帧最大撞击速度记在各自身上
    void simulate(float frameDt) {
        Ball* held = nullptr;
        std::vector<SoftBody::Pushed> pushed;
        for (auto& b : balls_) {
            b->impact = 0;
            if (b->body.grabbed()) held = b.get();
            pushed.push_back({ &b->body, vec2(0), vec2(0), 0 });
        }
        vec2 mouse(0), vel(0);
        if (held) {
            mouse = cursorIn(held->window);  // 鼠标位置每帧采样一次
            vel = mouseVelocity(desktop_.time(), mouse);
        }

        const double began = desktop_.time();
        int steps = 0;
        for (pendingTime_ += frameDt; pendingTime_ >= cfg::H; pendingTime_ -= cfg::H, steps++) {
            // 这一步结束时离采样时刻还差多久：按鼠标速度往回推，让目标在一帧里平滑移动
            const float behind = pendingTime_ - cfg::H;
            const vec2 target = mouse + vel * (cfg::GRAB_LEAD - behind);
            for (auto& p : pushed) { p.mouse = target; p.mouseVel = vel; }
            SoftBody::stepTogether(pushed.data(), (int)pushed.size(), bounds_);
            for (size_t i = 0; i < balls_.size(); i++) balls_[i]->impact = std::max(balls_[i]->impact, pushed[i].impact);
        }
        if (settling_ == 0 && steps > 0 && !balls_.empty())
            Meter::mix(meter_.unit, (desktop_.time() - began) / (steps * balls_.size() * SoftBody::workPerStep(detail_)));
        if (steps == 0) return;
        const float simulated = steps * cfg::H, follow = 1 - expf(-simulated / cfg::PRESS_SMOOTH);
        for (auto& b : balls_) b->pressure += (b->body.takePressure(simulated) - b->pressure) * follow;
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

    // 只有点在球上才抓得住，点哪抓哪。clicked 是收到点击的那个窗口的球
    void handleLeftButton(Ball& clicked, bool pressed) {
        if (pressed) {
            const vec2 mouse = cursorIn(clicked.window);
            trail_.assign(1, { desktop_.time(), mouse });
            if (!clicked.body.grab(mouse))  // 球刚好挪开了：看看点到的是不是别的球
                for (auto& b : balls_)
                    if (b->body.grab(mouse)) break;
        } else {
            for (auto& b : balls_) b->body.release();
        }
        updatePointer();  // 按下、松开时立刻换光标
    }

    static constexpr int SETTLE_FRAMES = 10;

    // 按声明顺序构造、反序析构：desktop_ 和 audio_ 要比所有的球活得久
    Desktop     desktop_;
    AudioEngine audio_;
    HANDLE      newBall_;
    Bounds      bounds_{ 0, 0, 1920, 1080, false };  // 当前屏幕的活动范围（物理坐标）
    float       scale_ = 1;                          // 物理坐标乘它 = 屏幕像素
    int         refresh_ = 60;                       // 当前屏幕刷新率
    float       screenCheck_ = 0;                    // 过多久再看一次屏幕有没有变

    double unit_;              // 启动时测的物理单位耗时
    Meter  meter_;             // 运行中测的
    int    detail_ = 0;        // 网格密度，所有球一样
    float  detailScale_ = 1;   // 忙不过来时把网格预算打的折
    float  overload_ = 0;      // 连续忙不过来多久了
    int    settling_ = 0;      // 还有几帧的耗时不算数
    int    waiting_ = 0;       // 排队等着生成的球
    float  sinceSpawn_ = 0;
    size_t frame_ = 0;         // 轮流画时数帧用
    std::vector<std::unique_ptr<Ball>> balls_;
    std::vector<std::unique_ptr<LaughPlayer>> farewells_;  // 关掉的球留下的、还在淡出的声音
    LaughDirector director_;

    float pendingTime_ = 0;  // 还没模拟掉的时间
    std::deque<std::pair<double, vec2>> trail_;  // 抓住时最近一小段鼠标轨迹（时间、位置）
};

int main() {
    // 只让一个进程真正运行：已经开着的话，通知它多生一个球，自己退出
    HANDLE newBall = CreateSemaphoreW(nullptr, 0, 256, L"Local\\blob-new-ball");
    if (newBall && GetLastError() == ERROR_ALREADY_EXISTS) {
        AllowSetForegroundWindow(ASFW_ANY);  // 让新球的窗口能拿到焦点：不用先点它就能按 Esc
        ReleaseSemaphore(newBall, 1, nullptr);
        CloseHandle(newBall);
        return 0;
    }
    {
        App app(newBall);
        app.run();
    }
    if (newBall) CloseHandle(newBall);
    return 0;
}
