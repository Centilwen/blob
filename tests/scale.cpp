// 各分辨率下的大小、画面对齐和鼠标（静音；屏幕信息用假的，不改系统设置）。会在屏幕上弹出窗口
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <cstdio>
static int fakeW = 1920, fakeH = 1080, fakeTaskbar = 48, fakeHz = 60;
static double fakeX = -10000, fakeY = -10000;  // 屏幕像素
static void fakeCursorPos(GLFWwindow* w, double* x, double* y) { int px, py; glfwGetWindowPos(w, &px, &py); *x = fakeX - px; *y = fakeY - py; }
static const GLFWvidmode* fakeVideoMode(GLFWmonitor*) { static GLFWvidmode m; m = { fakeW, fakeH, 8, 8, 8, fakeHz }; return &m; }
static void fakeWorkarea(GLFWmonitor*, int* x, int* y, int* w, int* h) { *x = 0; *y = 0; *w = fakeW; *h = fakeH - fakeTaskbar; }
static void fakeMonitorPos(GLFWmonitor*, int* x, int* y) { *x = 0; *y = 0; }
#define glfwGetCursorPos fakeCursorPos
#define glfwGetVideoMode fakeVideoMode
#define glfwGetMonitorWorkarea fakeWorkarea
#define glfwGetMonitorPos fakeMonitorPos
#include "harness.h"

static int fails = 0;
static void expect(bool ok, const char* what) { fails += !ok; printf("  %s %s\n", ok ? "OK  " : "FAIL", what); }
static int inverted(const SoftBody& b) { int n = 0; for (auto& e : b.elements_) { vec2 o = b.nodes_[e.a].x; n += SoftBody::cross(b.nodes_[e.b].x - o, b.nodes_[e.c].x - o) <= 0; } return n; }

struct Run {
    App& app; double last;
    void frames(int n) { for (int i = 0; i < n; i++) { double now = app.desktop_.time(); float dt = std::min(float(now - last), cfg::MAX_FRAME_DT); last = now; app.tick(dt); } }
    void wait(double seconds) { const double until = app.desktop_.time() + seconds; while (app.desktop_.time() < until) frames(1); }
};

struct Look { float diameter, centreError, out; bool windowOk; };
// 实际画出来的球：直径（像素）、像素重心和球心的偏差
static Look look(App& app, Ball& b) {
    Look r{};
    const int side = Ball::side(app.scale_);
    b.paint(app.renderer_, Mood::Idle, app.scale_);
    RECT rect; GetWindowRect(glfwGetWin32Window(b.window.win_), &rect); r.windowOk = rect.right - rect.left == side && rect.bottom - rect.top == side;
    const vec2 origin((float)rect.left, (float)rect.top); const int W = side, H = side;
    const unsigned char* px = (const unsigned char*)b.window.canvas(side);
    double sx = 0, sy = 0, n = 0; int lo = W, hi = 0;
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) if (px[(y * W + x) * 4 + 3] > 127) { sx += x + 0.5; sy += H - y - 0.5; n++; lo = std::min(lo, x); hi = std::max(hi, x); }
    r.diameter = float(hi - lo + 1);
    vec2 area(0); float total = 0; for (auto& e : b.body.elements_) { vec2 a = b.body.nodes_[e.a].x, c = b.body.nodes_[e.b].x, d = b.body.nodes_[e.c].x; float t = SoftBody::cross(c - a, d - a) * 0.5f; area += (a + c + d) / 3.0f * t; total += t; }
    r.centreError = glm::length(origin + vec2(float(sx / n), float(sy / n)) - area / total * app.scale_);
    const Bounds& s = app.bounds_; for (auto& node : b.body.nodes_) r.out = std::max({ r.out, s.left - node.x.x, node.x.x - s.right, s.top - node.x.y, node.x.y - s.bottom });
    return r;
}

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    HANDLE signal = CreateSemaphoreW(nullptr, 0, 256, L"Local\\blob-test-only");
    {
        App app(signal); Run run{ app, app.desktop_.time() };
        ma_engine_set_volume(app.audio_.get(), 0);
        run.wait(1);
        while (app.balls_.size() < 3) { app.spawn(); run.wait(0.5); }
        run.wait(3);
        const int screens[][3] = { { 1920, 1080, 48 }, { 1280, 720, 40 }, { 2560, 1440, 64 }, { 3840, 2160, 96 }, { 1080, 1920, 48 }, { 3440, 1440, 64 }, { 800, 600, 40 }, { 640, 360, 30 }, { 1920, 1080, 48 } };
        for (auto& sz : screens) {
            fakeW = sz[0]; fakeH = sz[1]; fakeTaskbar = sz[2]; run.wait(3.5);
            const float want = glm::clamp(std::min(fakeW, fakeH) / 1080.0f, 0.5f, 4.0f);
            float err = 0, out = 0, floorGap = 0, dLo = 1e9f, dHi = 0; bool windows = true; int inv = 0;
            for (auto& b : app.balls_) { Look l = look(app, *b); err = std::max(err, l.centreError); out = std::max(out, l.out); windows &= l.windowOk; dLo = std::min(dLo, l.diameter); dHi = std::max(dHi, l.diameter); inv += inverted(b->body);
                float lowest = 0; for (auto& n : b->body.nodes_) lowest = std::max(lowest, n.x.y); floorGap = std::max(floorGap, (app.bounds_.bottom - lowest) * app.scale_); }
            printf("  %4dx%-4d 倍率 %.3f 球宽 %3.0f~%3.0f 像素 (占短边 %.1f%%) 对位偏差 %.1f 出界 %.1f 离地 %.0f 翻面 %d\n", fakeW, fakeH, app.scale_, dLo, dHi, 100 * dHi / std::min(fakeW, fakeH), err, out, floorGap, inv);
            expect(std::fabs(app.scale_ - want) < 1e-4f && windows && err < 2 && out < 1 && inv == 0 && floorGap < 3 && dHi < 168 * want && dLo > 156 * want - 2, "大小按比例、画面对齐、停在地面");

            // 鼠标：点球边缘内侧抓得住、外侧抓不住；拖动后球跟到鼠标处；穿透开关正确
            Ball& b = *app.balls_[0]; const vec2 c = b.body.centroid() * app.scale_;
            fakeX = c.x; fakeY = c.y - 70 * app.scale_; run.frames(3); const bool inside = b.body.contains(app.cursorIn(b.window));
            fakeY = c.y - 95 * app.scale_; run.frames(3); const bool outside = !b.body.contains(app.cursorIn(b.window));
            app.handleLeftButton(b, true); const bool miss = !b.body.grabbed(); app.handleLeftButton(b, false);
            fakeX = c.x; fakeY = c.y; run.frames(3); app.handleLeftButton(b, true); const bool got = b.body.grabbed();
            const vec2 from(c), to(fakeW * 0.5f, fakeH * 0.35f);
            for (int i = 1; i <= 40; i++) { vec2 p = glm::mix(from, to, i / 40.0f); fakeX = p.x; fakeY = p.y; run.frames(1); } run.wait(0.8);
            const float off = glm::length(b.body.centroid() * app.scale_ - to); const Look held = look(app, b);
            app.handleLeftButton(b, false); fakeX = fakeY = -10000;
            printf("      鼠标: 球内算点中=%d 球外不算=%d 点外面抓空=%d 抓住=%d 拖到位置偏差 %.0f 像素 (%.0f 物理单位) 拖着时对位偏差 %.1f\n", inside, outside, miss, got, off, off / app.scale_, held.centreError);
            const bool roomy = std::min(fakeW, fakeH) > 400;
            expect(inside && outside && miss && got && (!roomy || off / app.scale_ < 45) && held.centreError < 2, "鼠标命中和拖拽对得上");
            run.wait(2);
        }
        printf("== 同一套物理：不同分辨率下落地用时一样\n");
        std::vector<float> landing;
        for (auto& sz : { std::pair<int, int>{ 1280, 720 }, { 1920, 1080 }, { 3840, 2160 } }) {
            fakeW = sz.first; fakeH = sz.second; fakeTaskbar = sz.second * 48 / 1080; run.wait(1);
            while (app.balls_.size() > 1) { glfwSetWindowShouldClose(app.balls_.back()->window.win_, 1); run.frames(2); }
            SoftBody& body = app.balls_[0]->body; body.teleport(vec2(900, 300)); const double t0 = app.desktop_.time(); float when = -1;
            while (app.desktop_.time() - t0 < 2) { run.frames(1); for (auto& n : body.nodes_) if (when < 0 && n.x.y >= app.bounds_.bottom - 0.5f) when = float(app.desktop_.time() - t0); }
            printf("  %dx%d: %.3f 秒落地（活动范围 %.0fx%.0f）\n", fakeW, fakeH, when, app.bounds_.right, app.bounds_.bottom); landing.push_back(when);
        }
        expect(std::fabs(landing[0] - landing[1]) < 0.03f && std::fabs(landing[2] - landing[1]) < 0.03f, "落地用时一致");
    }
    CloseHandle(signal);
    printf("失败 %d 项\n", fails);
    return fails;
}
