// 换分辨率、按速度决定球数、轮流画、超载调粗（静音）。会弹出窗口；帧率结果受电脑忙闲影响
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <cstdio>
static int fakeW = 1920, fakeH = 1080, fakeTaskbar = 48, fakeHz = 144; static bool noScreen = false;
static double fakeX = -10000, fakeY = -10000;
static void fakeCursorPos(GLFWwindow* w, double* x, double* y) { int px, py; glfwGetWindowPos(w, &px, &py); *x = fakeX - px; *y = fakeY - py; }
static const GLFWvidmode* fakeVideoMode(GLFWmonitor*) { static GLFWvidmode m; m = { fakeW, fakeH, 8, 8, 8, fakeHz }; return noScreen ? nullptr : &m; }
static void fakeWorkarea(GLFWmonitor*, int* x, int* y, int* w, int* h) { *x = 0; *y = 0; *w = fakeW; *h = fakeH - fakeTaskbar; }
static void fakeMonitorPos(GLFWmonitor*, int* x, int* y) { *x = 0; *y = 0; }
#define glfwGetCursorPos fakeCursorPos
#define glfwGetVideoMode fakeVideoMode
#define glfwGetMonitorWorkarea fakeWorkarea
#define glfwGetMonitorPos fakeMonitorPos
#include "harness.h"

static int fails = 0;
static void expect(bool ok, const char* what) { fails += !ok; printf("  %s %s\n", ok ? "OK  " : "FAIL", what); }
static double cpuSeconds() { FILETIME c, e, k, u; GetProcessTimes(GetCurrentProcess(), &c, &e, &k, &u); auto t = [](FILETIME f) { return ((unsigned long long)f.dwHighDateTime << 32 | f.dwLowDateTime) * 1e-7; }; return t(k) + t(u); }
static int inverted(const SoftBody& b) { int n = 0; for (auto& e : b.elements_) { vec2 o = b.nodes_[e.a].x; n += SoftBody::cross(b.nodes_[e.b].x - o, b.nodes_[e.c].x - o) <= 0; } return n; }

struct Run {
    App& app; double last;
    void wait(double seconds) { const double until = app.desktop_.time() + seconds; while (app.desktop_.time() < until) frames(1); }
    void frames(int n) { for (int i = 0; i < n; i++) { double now = app.desktop_.time(); float dt = std::min(float(now - last), cfg::MAX_FRAME_DT); last = now; app.tick(dt); } }
};

// 每个球整个在屏幕内、形状完好、彼此没叠、画面和位置对得上
static vec2 windowAt(Ball& b) { RECT r; GetWindowRect(glfwGetWin32Window(b.window.win_), &r); return vec2((float)r.left, (float)r.top); }
static bool healthy(App& app, const char* label) {
    const Bounds& s = app.bounds_; float out = 0, speed = 0; int inv = 0; float near_ = 1e9f; bool drawn = true; float worstOffset = 0;
    for (auto& b : app.balls_) {
        for (auto& n : b->body.nodes_) out = std::max({ out, s.left - n.x.x, n.x.x - s.right, s.top - n.x.y, n.x.y - s.bottom });
        inv += inverted(b->body); speed = std::max(speed, glm::length(b->body.meanVelocity()));
        const int side = Ball::side(app.scale_); b->paint(app.renderer_, Mood::Idle, app.scale_);
        RECT rect; GetWindowRect(glfwGetWin32Window(b->window.win_), &rect); const vec2 origin((float)rect.left, (float)rect.top), size((float)side);
        worstOffset = std::max(worstOffset, glm::length(origin + vec2(rect.right - rect.left, rect.bottom - rect.top) * 0.5f - b->body.centroid() * app.scale_));
        const unsigned char* px = (const unsigned char*)b->window.canvas(side);
        double sx = 0, sy = 0, count = 0; for (int y = 0; y < (int)size.y; y++) for (int x = 0; x < (int)size.x; x++) if (px[(y * (int)size.x + x) * 4 + 3] > 127) { sx += x + 0.5; sy += size.y - y - 0.5; count++; }
        if (count < 10000 * app.scale_ * app.scale_) { drawn = false; continue; }
        const vec2 seen = origin + vec2(float(sx / count), float(sy / count)); vec2 area(0); float total = 0;
        for (auto& e : b->body.elements_) { vec2 a = b->body.nodes_[e.a].x, c = b->body.nodes_[e.b].x, d = b->body.nodes_[e.c].x; float t = SoftBody::cross(c - a, d - a) * 0.5f; area += (a + c + d) / 3.0f * t; total += t; }
        drawn &= glm::length(seen - area / total * app.scale_) < 2.0f;
    }
    for (size_t i = 0; i < app.balls_.size(); i++) for (size_t j = i + 1; j < app.balls_.size(); j++) near_ = std::min(near_, glm::length(app.balls_[i]->body.centroid() - app.balls_[j]->body.centroid()));
    const bool ok = out < 1 && inv == 0 && drawn && worstOffset < 3 && (app.balls_.size() < 2 || near_ > 120);
    printf("  [%s] 屏幕 %.0fx%.0f %zu 球: 出界 %.1f 翻面 %d 画面对位=%d 窗口中心偏差 %.1f 最近两球 %.0f 最快 %.0f\n", label, s.right, s.bottom, app.balls_.size(), out, inv, drawn, worstOffset, app.balls_.size() < 2 ? 0 : near_, speed);
    return ok;
}

int main(int argc, char**) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    HANDLE signal = CreateSemaphoreW(nullptr, 0, 256, L"Local\\blob-test-only");
    {
        App app(signal); Run run{ app, app.desktop_.time() };
        ma_engine_set_volume(app.audio_.get(), 0);
        run.frames(60);
        auto spawnTo = [&](int n) { while ((int)app.balls_.size() < n) { ReleaseSemaphore(signal, 1, nullptr); const size_t had = app.balls_.size(); run.wait(0.8); if (app.balls_.size() == had) break; } };
        DEVMODEW dm{}; dm.dmSize = sizeof dm; EnumDisplaySettingsW(nullptr, ENUM_CURRENT_SETTINGS, &dm); const int realHz = (int)dm.dmDisplayFrequency; fakeHz = 60; run.wait(0.5); printf("真实刷新率 %d\n", realHz);
        printf("== 中途换分辨率\n");
        spawnTo(5); run.wait(3);
        expect((int)app.balls_.size() == 5 && healthy(app, "原始"), "起始状态正常");
        const int sizes[][3] = { { 1280, 720, 40 }, { 2560, 1440, 48 }, { 1024, 768, 40 }, { 1920, 1080, 0 }, { 3840, 2160, 72 }, { 1920, 1080, 48 } };
        for (auto& sz : sizes) {
            fakeW = sz[0]; fakeH = sz[1]; fakeTaskbar = sz[2]; run.wait(0.6);
            const bool moved = std::fabs(app.bounds_.right * app.scale_ - fakeW) < 0.5f && std::fabs(app.bounds_.bottom * app.scale_ - (fakeH - fakeTaskbar)) < 0.5f && app.bounds_.trampoline == (fakeTaskbar > 0);
            const bool soon = healthy(app, "刚换"); run.wait(2.5);
            float floorGap = 0; for (auto& b : app.balls_) { float lowest = 0; for (auto& n : b->body.nodes_) lowest = std::max(lowest, n.x.y); floorGap = std::max(floorGap, app.bounds_.bottom - lowest); }
            const bool settled = healthy(app, "稳定后");
            printf("    离地最高的球底边距地面 %.0f 像素\n", floorGap);
            expect(moved && soon && settled && floorGap < 200, "换完分辨率球都跟过去、画面对齐");
        }
        printf("== 小到挤不下\n");
        fakeW = 500; fakeH = 400; fakeTaskbar = 40; run.wait(3); bool finite = true; for (auto& b : app.balls_) finite &= std::isfinite(b->body.centroid().x); expect(finite, "5 个球塞进 500x400 不崩");
        fakeW = 1920; fakeH = 1080; fakeTaskbar = 48; run.wait(3.5); expect(healthy(app, "放回"), "放回大屏后恢复正常");
        printf("== 屏幕暂时读不到\n");
        noScreen = true; run.wait(0.6); noScreen = false; run.wait(0.6); expect(healthy(app, "恢复"), "读不到时保持原样不崩");
        printf("== 系统改了窗口大小和位置（换缩放比例时会发生）\n");
        for (auto& b : app.balls_) SetWindowPos(glfwGetWin32Window(b->window.win_), nullptr, 5, 5, 350, 420, SWP_NOZORDER | SWP_NOACTIVATE);
        run.frames(6); expect(healthy(app, "下一帧画过以后"), "窗口大小和位置都恢复");

        printf("== 按速度决定能开几个（刷新率 %d）\n", fakeHz);
        while (app.balls_.size() > 1) { glfwSetWindowShouldClose(app.balls_.back()->window.win_, 1); run.frames(2); }
        run.frames(60);
        printf("  本机单位耗时 %.2f 纳秒，单球网格 %d\n", app.unit_ * 1e9, app.detail_);
        for (int hz : { realHz }) {
            fakeHz = hz;
            while (app.balls_.size() > 1) { glfwSetWindowShouldClose(app.balls_.back()->window.win_, 1); run.frames(2); }
            run.frames(60);
            std::vector<int> rims{ app.detail_ };
            for (;;) { const size_t had = app.balls_.size(); const int n = (int)had + 1; const double u0 = app.meter_.unit, p0 = app.meter_.paint; ReleaseSemaphore(signal, 1, nullptr); run.wait(0.8); const bool no = app.balls_.size() == had;
                printf("    请第 %2d 个: 单位 %.1fns 画 %.3f 毫秒 估计占帧 %.0f%% -> %s\n", n, u0 * 1e9, p0 * 1000, 100 * app.estimateLoad(n, app.detailFor(n), app.slowestEvery()), no ? "拒绝" : "生成"); if (no) break; rims.push_back(app.detail_); if (had > 150) break; }
            bool doubt = true; for (auto& b : app.balls_) doubt &= b->expression.doubtTimer_ > 0 || b->laugh->isPlaying();
            printf("  按 %d Hz: 最多开到 %zu 个球，网格随球数 ", hz, app.balls_.size()); for (size_t i = 0; i < rims.size(); i++) printf("%d%s", rims[i], i + 1 < rims.size() ? "," : "\n");
            expect(app.balls_.size() >= 2 && std::is_sorted(rims.rbegin(), rims.rend()), "球越多网格越粗");
            expect(doubt, "装不下时现有的球摆质疑脸");
            bool same = true; for (auto& b : app.balls_) same &= b->body.detail() == app.detail_; expect(same, "所有球网格一致");
            // 全部在动时实测
            int frames = 0; double busyMax = 0; const double c0 = cpuSeconds(), t0 = app.desktop_.time(); std::mt19937 rng(1); std::uniform_real_distribution<float> u(-1, 1);
            while (app.desktop_.time() - t0 < 5) { if (frames % 45 == 0) for (auto& b : app.balls_) for (auto& n : b->body.nodes_) n.v += vec2(u(rng) * 20, -900); run.frames(1); frames++; }
            const double t = app.desktop_.time() - t0;
            printf("  其他球每 %d 帧画一次；", app.paintEvery()); printf("全部弹起来跑 5 秒: %.1f 帧/秒，进程占单核 %.0f%%，实测单位 %.2f 纳秒 画 %.3f 毫秒，现在网格 %d\n", frames / t, 100 * (cpuSeconds() - c0) / t, app.meter_.unit * 1e9, app.meter_.paint * 1000, app.detail_);
            expect(frames / t > 0.95 * hz, "开满且都在动时仍接近目标帧率");
            bool fine = true; for (auto& b : app.balls_) fine &= std::isfinite(b->body.centroid().x); expect(fine, "没有数值崩溃");
            run.wait(4); expect(healthy(app, "开满静置"), "静置后正常");
        }
        printf("== 轮流画时抓着的球每帧都画\n");
        {
            fakeHz = 144; run.wait(1); const double paint = app.meter_.paint;
            while (app.balls_.size() > 4) { glfwSetWindowShouldClose(app.balls_.back()->window.win_, 1); run.frames(2); }
            while (app.balls_.size() < 4) app.spawn();
            run.wait(2); app.meter_.paint = 0.002; app.settling_ = 100000;  // 假装画一个球很贵，逼它轮流画
            Ball& held = *app.balls_[1]; fakeX = held.body.centroid().x; fakeY = held.body.centroid().y; app.handleLeftButton(held, true);
            run.wait(0.2); const int every = app.paintEvery(); int heldMoves = 0, otherMoves = 0; float lag = 0;
            for (int i = 0; i < 60; i++) {
                fakeY -= 4; for (auto& n : app.balls_[0]->body.nodes_) n.v = vec2(400, -200);
                const vec2 a = windowAt(held), b = windowAt(*app.balls_[0]); run.frames(1);
                heldMoves += windowAt(held) != a; otherMoves += windowAt(*app.balls_[0]) != b;
                lag = std::max(lag, glm::length(windowAt(held) + vec2(Ball::side(app.scale_) * 0.5f) - held.body.centroid() * app.scale_));
            }
            printf("  其他球每 %d 帧画一次；60 帧里抓着的球挪了 %d 次，别的球挪了 %d 次，抓着的窗口最大偏差 %.1f\n", every, heldMoves, otherMoves, lag);
            expect(every == 2 && heldMoves > 45 && otherMoves <= 31 && otherMoves > 15 && lag < 3, "抓着的每帧画，其他隔帧画");
            app.handleLeftButton(held, false); app.meter_.paint = paint; app.settling_ = 0; fakeX = -10000; run.wait(3);
            expect(healthy(app, "恢复后"), "恢复正常");
        }
        fakeHz = 60;
        printf("== 忙不过来时自动调粗\n");
        while (app.balls_.size() > 3) { glfwSetWindowShouldClose(app.balls_.back()->window.win_, 1); run.frames(2); }
        run.wait(1); const int before = app.detail_;
        app.settling_ = 0; for (int i = 0; i < 90; i++) app.watchLoad(0.016, 1.0f / 60);
        printf("  3 球网格 %d -> %d\n", before, app.detail_); expect(app.detail_ < before, "持续超载后网格变粗");
        glfwSetWindowShouldClose(app.balls_.back()->window.win_, 1); run.frames(3); expect(app.detail_ == app.detailFor(2) && app.detailScale_ == 1, "关掉一个后重新按正常预算定网格");
    }
    CloseHandle(signal);
    printf("失败 %d 项\n", fails);
    return fails;
}
