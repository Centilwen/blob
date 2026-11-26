// 桌面软体球：GLFW + GLAD + GLM + stb_image + miniaudio，单文件
// 物理：一圈质点 + 形状匹配（shape matching）+ 面积守恒，压扁、鼓起、拉长、滚动都是算出来的
//
// 结构（从上到下）：
//   cfg            所有可调参数
//   SoftBody       物理
//   Expression     表情状态机
//   buildBallMesh  物理状态 → 网格
//   Renderer       OpenGL 绘制和贴图
//   OverlayWindow  GLFW 透明窗口与输入
//   LaughPlayer    撞击笑声
//   App            组装以上模块、主循环
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
#define MINIAUDIO_IMPLEMENTATION
#include "miniaudio.h"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <functional>
#include <utility>
#include <vector>
using glm::vec2;

// ============================================================
// 可调参数
// ============================================================
namespace cfg {

// 形状与窗口
constexpr int   N   = 32;      // 圆周质点数
constexpr float R   = 80.0f;   // 半径（像素）
constexpr float WIN = 280.0f;  // 窗口边长，要比直径大，留出变形空间

// 物理
constexpr float GRAVITY    = 2500.0f; // 像素/秒²
constexpr float STIFF      = 0.06f;   // 形状刚度：越小越软
constexpr float DAMP       = 0.6f;    // 空气阻尼（与帧率无关）
constexpr float WALL_E     = 0.35f;   // 墙和普通地面的弹性
constexpr float TRAMP_E    = 1.15f;   // 任务栏跳床的弹性
constexpr float TRAMP_KICK = 350.0f;  // 跳床额外向上的速度
constexpr float VMAX       = 4500.0f; // 速度上限，防止跳床无限加速
constexpr float INNER_DAMP = 0.08f;   // 内部阻尼：吃掉形变振动的能量，越大越像面团、越不弹
constexpr float FRICTION   = 0.9f;    // 贴墙/地面时的切向摩擦
constexpr float H          = 1.0f / 480.0f; // 固定物理步长：手感不随帧率变化
constexpr float MAX_FRAME_DT = 0.1f;  // 单帧最多模拟这么久，卡顿后不会一下子追太多步
constexpr float AREA_STIFF  = 0.5f;   // 面积守恒强度（0~1）：越大，压扁时别处鼓得越明显
constexpr float MAX_STRETCH = 1.5f;   // 质点离球心最远几倍半径：防止拉出窗口被裁掉
constexpr float SMOOTH      = 0.15f;  // 抹平相邻点之间的锯齿，防止轮廓打结

// 鼠标拖拽
constexpr float GRAB_K          = 40.0f;   // 鼠标拉力系数
constexpr float GRAB_MAX        = 60000.f; // 鼠标拉力上限（加速度）
constexpr float GRAB_DAMP_SCALE = 8.0f;    // 抓住时阻尼放大倍数
constexpr float GRAB_SPREAD     = 8.0f;    // 抓点两侧各带动几个质点：越小拉出来越尖，太小会打结
constexpr float GRAB_STIFF      = 0.006f;  // 抓住时的形状刚度（比 STIFF 软，才拉得长）
constexpr float STIFF_RECOVER   = 0.01f;   // 松手后每步恢复多少刚度：越大回弹越猛

// 表情
constexpr float FAST_SPEED = 1500.0f; // 超过这个速度算“飞得快”
constexpr float LAUGH_HOLD = 0.3f;    // 慢下来后狂笑再保持几秒
constexpr float DOUBT_HOLD = 1.2f;    // 笑完以后质疑脸保持几秒
constexpr float HIT_IMPACT = 1200.0f; // 撞击速度超过它就闪一下撞击图
constexpr float HIT_HOLD   = 0.3f;    // 撞击图停留几秒

// 音效
constexpr float LAUGH_IMPACT      = 2200.0f; // 撞击速度超过它才笑
constexpr float LAUGH_REHIT_GAP   = 0.3f;    // 隔这么久再撞才算“又撞了一次”（一次碰撞会跨好几帧）
constexpr float LAUGH_PITCH_MIN   = 0.9f;    // 音调在 [MIN, MIN + RANGE] 里随机
constexpr float LAUGH_PITCH_RANGE = 0.25f;

}  // namespace cfg

// ============================================================
// 物理：只依赖 GLM，不碰窗口、渲染和声音
// ============================================================

// 球的活动范围（屏幕坐标，y 向下）
struct Bounds {
    float left, top, right, bottom;
    bool  trampoline;  // 底边是任务栏跳床
};

class SoftBody {
public:
    struct Point { vec2 x, prev, v; };

    explicit SoftBody(vec2 center) : pts_(cfg::N), rest_(cfg::N), grabWeight_(cfg::N) {
        for (int i = 0; i < cfg::N; i++) {
            float a = 6.2831853f * i / cfg::N;
            rest_[i] = vec2(cosf(a), sinf(a)) * cfg::R;
            pts_[i] = { center + rest_[i], center + rest_[i], vec2(0) };
        }
        restArea_ = area();
    }

    // 抓住球上 at 这个位置。没点在球上返回 false
    bool grab(vec2 at) {
        const vec2 c = centroid();
        for (int i = 0; i < cfg::N; i++) {
            // at 落在哪个扇形三角（球心、第 i 点、下一点）里
            vec2 a = pts_[i].x - c, b = pts_[(i + 1) % cfg::N].x - c, p = at - c;
            float det = cross(a, b);
            if (std::fabs(det) < 1e-6f) continue;
            float s = cross(p, b) / det, u = cross(a, p) / det;
            if (s < 0 || u < 0 || s + u > 1) continue;

            float depth = s + u;  // 0 = 球心，1 = 边缘
            setGrabWeights(i + (depth > 0 ? u / depth : 0.0f), depth);
            grabOffset_ = rotate(grabbedPoint() - at, -rotation(c));
            grabbed_ = true;
            return true;
        }
        return false;
    }

    void release()       { grabbed_ = false; }
    bool grabbed() const { return grabbed_; }

    // 推进一个固定步长 cfg::H。mouse 只在抓住时有用。
    // 返回这一步里最大的撞击速度（没撞到就是 0）。
    float step(vec2 mouse, const Bounds& bounds) {
        integrate(mouse);
        matchShape();
        preserveArea();
        limitStretch();
        updateVelocities();
        dampDeformation();
        return collide(bounds);
    }

    vec2 centroid() const {
        vec2 c(0);
        for (auto& p : pts_) c += p.x;
        return c / float(cfg::N);
    }

    vec2 meanVelocity() const {
        vec2 v(0);
        for (auto& p : pts_) v += p.v;
        return v / float(cfg::N);
    }

    const std::vector<Point>& points() const    { return pts_; }
    const std::vector<vec2>&  restShape() const { return rest_; }  // 静止形状（相对质心）

private:
    static float cross(vec2 a, vec2 b) { return a.x * b.y - a.y * b.x; }

    static vec2 rotate(vec2 v, float angle) {
        float ca = cosf(angle), sa = sinf(angle);
        return vec2(ca * v.x - sa * v.y, sa * v.x + ca * v.y);
    }

    // 当前形状相对原形转过的最佳角度
    float rotation(vec2 c) const {
        float sd = 0, sc = 0;
        for (int i = 0; i < cfg::N; i++) {
            vec2 q = pts_[i].x - c;
            sd += rest_[i].x * q.x + rest_[i].y * q.y;
            sc += rest_[i].x * q.y - rest_[i].y * q.x;
        }
        return atan2f(sc, sd);
    }

    // 多边形面积（有向）
    float area() const {
        const vec2 c = centroid();
        float a = 0;
        for (int i = 0; i < cfg::N; i++)
            a += cross(pts_[i].x - c, pts_[(i + 1) % cfg::N].x - c);
        return a * 0.5f;
    }

    // 抓点的权重（总和为 1）：抓得越靠边，力越集中在附近那段边缘上；抓球心就是整个球一起拖
    void setGrabWeights(float ringPos, float depth) {
        float local[cfg::N], sum = 0;
        for (int i = 0; i < cfg::N; i++) {
            float d = std::fabs(i - ringPos);
            d = std::min(d, cfg::N - d);  // 沿圆周的距离
            local[i] = d < cfg::GRAB_SPREAD ? 0.5f * (1 + cosf(3.14159265f * d / cfg::GRAB_SPREAD)) : 0.0f;
            sum += local[i];
        }
        for (int i = 0; i < cfg::N; i++)
            grabWeight_[i] = (1 - depth) / cfg::N + depth * local[i] / sum;
    }

    vec2 grabbedPoint() const {
        vec2 g(0);
        for (int i = 0; i < cfg::N; i++) g += pts_[i].x * grabWeight_[i];
        return g;
    }

    // 外力 + 位置积分
    void integrate(vec2 mouse) {
        vec2 pull(0);
        if (grabbed_) {   // 有上限的拉力：鼠标是牵引，不是瞬移。只拉抓住的那一块
            vec2 target = mouse + rotate(grabOffset_, rotation(centroid()));
            pull = (target - grabbedPoint()) * cfg::GRAB_K * cfg::GRAB_K;
            float m = glm::length(pull);
            if (m > cfg::GRAB_MAX) pull *= cfg::GRAB_MAX / m;
        }
        // 抓住时阻尼加大，防止绕着鼠标来回甩
        float damp = expf(-(grabbed_ ? cfg::DAMP * cfg::GRAB_DAMP_SCALE : cfg::DAMP) * cfg::H);
        for (int i = 0; i < cfg::N; i++) {
            Point& p = pts_[i];
            vec2 acc(0, cfg::GRAVITY);
            if (grabbed_) acc += pull * (cfg::N * grabWeight_[i]);  // 整体受到的加速度仍是 pull
            p.v = (p.v + acc * cfg::H) * damp;
            p.prev = p.x;
            p.x += p.v * cfg::H;
        }
    }

    // 形状匹配：求最佳旋转角，把每个点往“转过的原形”上拉
    void matchShape() {
        vec2 c = centroid();
        float angle = rotation(c);
        // 抓住立刻变软；松手慢慢变硬，免得被压扁的球一下子弹飞
        if (grabbed_) stiff_ = cfg::GRAB_STIFF;
        else          stiff_ += (cfg::STIFF - stiff_) * cfg::STIFF_RECOVER;
        vec2 goal[cfg::N], off[cfg::N];  // 目标位置、当前偏离目标多少
        for (int i = 0; i < cfg::N; i++) {
            goal[i] = c + rotate(rest_[i], angle);
            off[i] = pts_[i].x - goal[i];
        }
        for (int i = 0; i < cfg::N; i++) {
            // 偏离量向两个邻居看齐一点：大范围形变基本不受影响，尖刺和打结很快抹掉
            vec2 neighbors = (off[(i + cfg::N - 1) % cfg::N] + off[(i + 1) % cfg::N]) * 0.5f;
            pts_[i].x += (neighbors - off[i]) * cfg::SMOOTH;
            pts_[i].x += (goal[i] - pts_[i].x) * stiff_;
        }
    }

    // 面积守恒：沿面积梯度挪动各点，一处被压扁，别处就鼓出来
    void preserveArea() {
        vec2 grad[cfg::N];
        float sum = 0;
        for (int i = 0; i < cfg::N; i++) {
            vec2 a = pts_[(i + cfg::N - 1) % cfg::N].x, b = pts_[(i + 1) % cfg::N].x;
            grad[i] = vec2(b.y - a.y, a.x - b.x) * 0.5f;
            sum += glm::dot(grad[i], grad[i]);
        }
        if (sum <= 0) return;
        float k = cfg::AREA_STIFF * (area() - restArea_) / sum;
        for (int i = 0; i < cfg::N; i++) pts_[i].x -= grad[i] * k;
    }

    void limitStretch() {
        const vec2 c = centroid();
        const float maxR = cfg::R * cfg::MAX_STRETCH;
        for (auto& p : pts_) {
            vec2 r = p.x - c;
            float d = glm::length(r);
            if (d > maxR) p.x = c + r * (maxR / d);
        }
    }

    // 由位置差得到速度
    void updateVelocities() {
        for (auto& p : pts_) p.v = (p.x - p.prev) / cfg::H;
    }

    // 内部阻尼：把每个点的速度往“整体刚体运动”靠，消耗形变能量
    void dampDeformation() {
        vec2 c = centroid();
        vec2 vc = meanVelocity();
        float angularMomentum = 0, inertia = 0;
        for (auto& p : pts_) {
            vec2 r = p.x - c;
            angularMomentum += r.x * p.v.y - r.y * p.v.x;
            inertia += glm::dot(r, r);
        }
        float w = inertia > 0 ? angularMomentum / inertia : 0;
        for (auto& p : pts_) {
            vec2 r = p.x - c;
            p.v += (vc + vec2(-w * r.y, w * r.x) - p.v) * cfg::INNER_DAMP;
        }
    }

    // 碰撞 + 限速，返回最大撞击速度
    float collide(const Bounds& b) {
        using cfg::WALL_E;
        using cfg::FRICTION;
        float impact = 0;
        for (auto& p : pts_) {
            if (p.x.x < b.left)  { p.x.x = b.left;  if (p.v.x < 0) { impact = std::max(impact, -p.v.x); p.v.x *= -WALL_E; p.v.y *= FRICTION; } }
            if (p.x.x > b.right) { p.x.x = b.right; if (p.v.x > 0) { impact = std::max(impact,  p.v.x); p.v.x *= -WALL_E; p.v.y *= FRICTION; } }
            if (p.x.y < b.top)   { p.x.y = b.top;   if (p.v.y < 0) { impact = std::max(impact, -p.v.y); p.v.y *= -WALL_E; p.v.x *= FRICTION; } }
            if (p.x.y > b.bottom) {
                p.x.y = b.bottom;
                if (p.v.y > 0) {
                    impact = std::max(impact, p.v.y);
                    p.v.y = b.trampoline ? -(p.v.y * cfg::TRAMP_E + cfg::TRAMP_KICK) : -p.v.y * WALL_E;
                    p.v.x *= FRICTION;
                }
            }
            float m = glm::length(p.v);
            if (m > cfg::VMAX) p.v *= cfg::VMAX / m;
        }
        return impact;
    }

    std::vector<Point> pts_;
    std::vector<vec2>  rest_;
    std::vector<float> grabWeight_;
    vec2  grabOffset_{ 0 };     // 抓住时鼠标和抓取块中心的偏差（随球一起转）
    float restArea_ = 0;
    float stiff_ = cfg::STIFF;  // 当前形状刚度
    bool  grabbed_ = false;
};

// ============================================================
// 表情（从上往下第一个符合的生效）：
//   被抓→质疑；刚撞上→撞击图；笑声在播或飞得快→狂笑；刚笑完→质疑；否则呆
// ============================================================
enum class Mood { Idle, Laugh, Doubt, Hit };
constexpr int MOOD_COUNT = 4;

class Expression {
public:
    // 每帧调用一次：hit 是本帧撞得够重，speed 是球整体速度大小
    Mood update(bool grabbed, bool hit, bool soundPlaying, float speed, float frameDt) {
        const bool fast = speed > cfg::FAST_SPEED;
        fastTimer_ = fast ? cfg::LAUGH_HOLD : std::max(0.0f, fastTimer_ - frameDt);
        hitTimer_  = hit  ? cfg::HIT_HOLD   : std::max(0.0f, hitTimer_ - frameDt);
        const bool laughing = soundPlaying || fastTimer_ > 0;
        doubtTimer_ = laughing ? cfg::DOUBT_HOLD : std::max(0.0f, doubtTimer_ - frameDt);

        if (grabbed)         return Mood::Doubt;
        if (hitTimer_ > 0)   return Mood::Hit;
        if (laughing)        return Mood::Laugh;
        if (doubtTimer_ > 0) return Mood::Doubt;
        return Mood::Idle;
    }

private:
    float fastTimer_ = 0;
    float hitTimer_ = 0;
    float doubtTimer_ = 0;
};

// ============================================================
// 网格（三角扇：中心点 + 一圈 + 闭合）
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
    mesh.reserve(cfg::N + 2);
    mesh.push_back({ ndc(body.centroid()), vec2(0.5f) });
    for (int i = 0; i <= cfg::N; i++) {
        int k = i % cfg::N;
        vec2 r = body.restShape()[k] / cfg::R;
        // 图片上下已翻转，屏幕 y 向下
        mesh.push_back({ ndc(body.points()[k].x), vec2(0.5f + 0.5f * r.x, 0.5f - 0.5f * r.y) });
    }
    return mesh;
}

// ============================================================
// 渲染：着色器、顶点缓冲和四张表情贴图
// ============================================================
class Renderer {
public:
    Renderer() {  // 需要当前线程已有 OpenGL 上下文
        prog_ = createProgram();

        glGenVertexArrays(1, &vao_);
        glGenBuffers(1, &vbo_);
        glBindVertexArray(vao_);
        glBindBuffer(GL_ARRAY_BUFFER, vbo_);
        glBufferData(GL_ARRAY_BUFFER, (cfg::N + 2) * sizeof(Vertex), nullptr, GL_DYNAMIC_DRAW);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, pos));
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, uv));
        glEnableVertexAttribArray(0);
        glEnableVertexAttribArray(1);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

        faces_[(int)Mood::Idle]  = loadTexture("think.png");
        faces_[(int)Mood::Laugh] = loadTexture("laugh.png");
        faces_[(int)Mood::Doubt] = loadTexture("doubt.png");
        faces_[(int)Mood::Hit]   = loadTexture("hit.png");
    }

    // 这个表情有没有自己的图
    bool has(Mood mood) const { return faces_[(int)mood] != 0; }

    ~Renderer() {  // 要在上下文销毁之前析构
        glDeleteTextures(MOOD_COUNT, faces_);  // 值为 0 的项会被忽略
        glDeleteBuffers(1, &vbo_);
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
        glDrawArrays(GL_TRIANGLE_FAN, 0, (GLsizei)mesh.size());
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

    GLuint prog_ = 0, vao_ = 0, vbo_ = 0;
    GLuint faces_[MOOD_COUNT] = {};  // 按 Mood 下标
};

// ============================================================
// 透明、无边框、置顶的小窗口。GLFW 和 OpenGL 上下文的生命周期都在这里
// ============================================================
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
        glfwSwapInterval(1);
        gladLoadGLLoader((GLADloadproc)glfwGetProcAddress);
    }

    ~OverlayWindow() { glfwTerminate(); }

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
        glfwPollEvents();
        if (glfwGetKey(win_, GLFW_KEY_ESCAPE) == GLFW_PRESS) glfwSetWindowShouldClose(win_, 1);
    }

private:
    GLFWwindow* win_ = nullptr;
    std::function<void(bool)> leftButton_;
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

    // 随机音调从头播放
    void start(int i) {
        ma_sound_set_pitch(&sounds_[i], cfg::LAUGH_PITCH_MIN + cfg::LAUGH_PITCH_RANGE * (rand() / float(RAND_MAX)));
        ma_sound_seek_to_pcm_frame(&sounds_[i], 0);
        ma_sound_start(&sounds_[i]);
    }

    ma_engine engine_;
    ma_sound  sounds_[CLIPS];
    bool      loaded_[CLIPS] = {};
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
          body_(startPosition(bounds_)) {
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
        laugh_.update(impact, frameDt);
        const bool hit = impact > cfg::HIT_IMPACT && renderer_.has(Mood::Hit);  // 没放 hit.png 就不切
        Mood mood = expression_.update(body_.grabbed(), hit, laugh_.isPlaying(),
                                       glm::length(body_.meanVelocity()), frameDt);
        render(mood);
        window_.endFrame();  // 鼠标回调在这里触发
    }

    // 按固定步长推进物理，返回本帧最大撞击速度
    float simulate(float frameDt) {
        vec2 mouse(0);
        if (body_.grabbed()) mouse = window_.cursorPos();  // 鼠标位置每帧采样一次

        float impact = 0;
        for (pendingTime_ += frameDt; pendingTime_ >= cfg::H; pendingTime_ -= cfg::H)
            impact = std::max(impact, body_.step(mouse, bounds_));
        return impact;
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
        if (pressed) body_.grab(window_.cursorPos());
        else body_.release();
    }

    // 按声明顺序构造、反序析构：window_ 必须排在 renderer_ 之前
    OverlayWindow window_;
    Bounds        bounds_;
    SoftBody      body_;
    Renderer      renderer_;
    LaughPlayer   laugh_;
    Expression    expression_;

    float pendingTime_ = 0;  // 还没模拟掉的时间
};

int main() {
    App app;
    app.run();
}
