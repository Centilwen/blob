// 真实多窗口：生成、画面、点击穿透、拖拽、关闭（静音；鼠标位置用假的，不动光标）。会在屏幕上弹出窗口
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <cstdio>
static double fakeX = -10000, fakeY = -10000;  // 屏幕坐标
static void fakeCursorPos(GLFWwindow* w, double* x, double* y) { int px, py; glfwGetWindowPos(w, &px, &py); *x = fakeX - px; *y = fakeY - py; }
#define glfwGetCursorPos fakeCursorPos
#include "harness.h"
#include <psapi.h>
#pragma comment(lib, "psapi.lib")

static int fails = 0;
static void expect(bool ok, const char* what) { fails += !ok; printf("  %s %s\n", ok ? "OK  " : "FAIL", what); }
static double cpuSeconds() { FILETIME c, e, k, u; GetProcessTimes(GetCurrentProcess(), &c, &e, &k, &u); auto t = [](FILETIME f) { return ((unsigned long long)f.dwHighDateTime << 32 | f.dwLowDateTime) * 1e-7; }; return t(k) + t(u); }

struct Run {
    App& app; double last;
    void frames(int n) { for (int i = 0; i < n; i++) { double now = app.desktop_.time(); float dt = std::min(float(now - last), cfg::MAX_FRAME_DT); last = now; app.tick(dt); } }
    void measure(const char* label, int n) {
        const double c0 = cpuSeconds(), t0 = app.desktop_.time(); double longest = 0, prev = t0;
        for (int i = 0; i < n; i++) { frames(1); double now = app.desktop_.time(); longest = std::max(longest, now - prev); prev = now; }
        const double t = app.desktop_.time() - t0; PROCESS_MEMORY_COUNTERS m{}; GetProcessMemoryInfo(GetCurrentProcess(), &m, sizeof m);
        printf("  %s: %.1f 帧/秒，最长间隔 %.1f 毫秒，占单核 %.0f%%，内存 %.0f MB\n", label, n / t, longest * 1000, 100 * (cpuSeconds() - c0) / t, m.WorkingSetSize / 1048576.0);
    }
};

static HWND hwnd(Ball& b) { return glfwGetWin32Window(b.window.win_); }
static bool isBallWindow(App& app, HWND h) { for (auto& b : app.balls_) if (hwnd(*b) == h) return true; return false; }
static float gScale = 1;
static void cursorTo(vec2 world) { fakeX = world.x * gScale; fakeY = world.y * gScale; }

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    HANDLE signal = CreateSemaphoreW(nullptr, 0, 64, L"Local\\blob-test-only");
    {
        App app(signal); Run run{ app, app.desktop_.time() }; gScale = app.scale_;
        ma_engine_set_volume(app.audio_.get(), 0);
        run.frames(30);
        printf("== 生成\n");
        expect(app.balls_.size() == 1 && glfwGetWindowAttrib(app.balls_[0]->window.win_, GLFW_VISIBLE), "启动时一个球，窗口可见");
        run.measure("1 个球", 180);
        run.frames(90); ReleaseSemaphore(signal, 1, nullptr); double t0 = app.desktop_.time(); run.frames(1);
        printf("  生成一个球的那一帧用时 %.0f 毫秒\n", (app.desktop_.time() - t0) * 1000);
        run.frames(90); expect(app.balls_.size() == 2, "收到信号多一个球");
        run.frames(60); run.measure("2 个球", 180);
        while ((int)app.balls_.size() < 5) { const size_t had = app.balls_.size(); ReleaseSemaphore(signal, 1, nullptr); run.frames(120); if (app.balls_.size() == had) app.spawn(); }
        run.frames(480);
        run.measure("5 个球", 480);

        printf("== 画面\n");
        bool drawn = true;
        for (auto& b : app.balls_) {
            const int side = Ball::side(app.scale_); RECT r; GetWindowRect(hwnd(*b), &r);
            const unsigned char* px = (const unsigned char*)b->window.canvas(side);
            const unsigned char* mid = px + (side / 2 * side + side / 2) * 4; const unsigned char* corner = px + (3 * side + 3) * 4;
            drawn &= r.right - r.left == side && mid[3] == 255 && mid[0] + mid[1] + mid[2] > 60 && corner[3] == 0;
        }
        expect(drawn, "每个窗口的画布：中心不透明、角落全透明，窗口大小正确");
        float closest = 1e9f; for (size_t i = 0; i < app.balls_.size(); i++) for (size_t j = i + 1; j < app.balls_.size(); j++) closest = std::min(closest, glm::length(app.balls_[i]->body.centroid() - app.balls_[j]->body.centroid()));
        printf("  静下来后最近的两球圆心距 %.0f 像素（半径 80）\n", closest);
        expect(closest > 130, "球之间没有叠在一起");

        printf("== 鼠标穿透（系统按画面透明度做命中测试）\n");
        auto at = [&](vec2 world) { return WindowFromPoint(POINT{ (int)(world.x * app.scale_), (int)(world.y * app.scale_) }); };
        bool locked = false, hitOwn = true, passes = true; int samples = 0;
        { wchar_t cls[80] = L""; const HWND h = at(app.balls_[0]->body.centroid()); if (h) GetClassNameW(h, cls, 80); locked = wcscmp(cls, L"LockScreenBackstopFrame") == 0 || wcscmp(cls, L"Windows.UI.Core.CoreWindow") == 0; }
        for (auto& b : app.balls_) {
            const vec2 c = b->body.centroid(); hitOwn &= at(c) == hwnd(*b);
            for (vec2 d : { vec2(-115, -115), vec2(115, -115), vec2(0, -125), vec2(-125, 0), vec2(125, 0) }) {
                const vec2 p = c + d; bool onBall = false; for (auto& o : app.balls_) onBall |= o->body.contains(p);
                if (onBall) continue;
                samples++; passes &= !isBallWindow(app, at(p));
            }
        }
        if (locked) printf("  跳过：屏幕锁着，点到的是锁屏窗口\n");
        else { expect(hitOwn, "球心点到的是它自己的窗口"); expect(passes && samples > 10, "窗口里球以外的透明处点不到球窗口"); }

        printf("== 拖拽\n");
        { Ball& a = *app.balls_[0]; const vec2 from = a.body.centroid(); cursorTo(from); run.frames(4);
          app.handleLeftButton(a, true); expect(a.body.grabbed(), "点在球上抓得住");
          int others = 0; for (auto& b : app.balls_) others += b.get() != &a && b->body.grabbed(); expect(others == 0, "只抓住一个");
          const vec2 to(from.x, from.y - 500); app.balls_[0]->body.centroid(); for (int i = 1; i <= 40; i++) { cursorTo(glm::mix(from, to, i / 40.0f)); run.frames(1); } run.frames(30);
          expect(glm::length(a.body.centroid() - to) < 60, "球跟着鼠标走");
          app.handleLeftButton(a, false); expect(!a.body.grabbed(), "松手放开");
          Ball& b = *app.balls_[1]; cursorTo(b.body.centroid()); app.handleLeftButton(a, true);
          expect(b.body.grabbed() && !a.body.grabbed(), "收到点击的窗口不是它时，转给真正点到的球"); app.handleLeftButton(a, false);
          cursorTo(vec2(-10000)); app.handleLeftButton(a, true); bool any = false; for (auto& x : app.balls_) any |= x->body.grabbed(); expect(!any, "点空处什么也不抓"); app.handleLeftButton(a, false); }

        printf("== 关闭\n");
        glfwSetWindowShouldClose(app.balls_[2]->window.win_, 1); run.frames(2); expect(app.balls_.size() == 4, "关掉一个，少一个");
        cursorTo(app.balls_[1]->body.centroid()); app.handleLeftButton(*app.balls_[1], true); glfwSetWindowShouldClose(app.balls_[1]->window.win_, 1); run.frames(2);
        bool any = false; for (auto& x : app.balls_) any |= x->body.grabbed(); expect(app.balls_.size() == 3 && !any, "拖着的球被关掉，不会有球卡在抓住状态");
        for (auto& b : app.balls_) b->laugh->play(0); run.frames(2); glfwSetWindowShouldClose(app.balls_[0]->window.win_, 1); run.frames(1);
        expect(app.farewells_.size() >= 1, "笑着被关掉：声音留下淡出"); { const double until = app.desktop_.time() + 0.5; while (app.desktop_.time() < until) run.frames(1); } expect(app.farewells_.empty(), "淡出后清掉");
        run.frames(120); const size_t n0 = app.balls_.size(); ReleaseSemaphore(signal, 1, nullptr); run.frames(120); expect(app.balls_.size() == n0 + 1, "关过以后还能再生");
        while (app.balls_.size() > 1) { glfwSetWindowShouldClose(app.balls_.back()->window.win_, 1); run.frames(1); }
        run.frames(120); ReleaseSemaphore(signal, 1, nullptr); glfwSetWindowShouldClose(app.balls_[0]->window.win_, 1); run.frames(1);
        expect(app.balls_.size() == 1, "关最后一个的同时来了新请求：照样生成");
        glfwSetWindowShouldClose(app.balls_[0]->window.win_, 1); const double s = app.desktop_.time(); app.run();
        expect(app.balls_.empty() && app.desktop_.time() - s < 1.0, "全部关掉后程序结束");
    }
    {
        printf("== Esc\n");
        App app(signal); Run run{ app, app.desktop_.time() };
        ma_engine_set_volume(app.audio_.get(), 0);
        while (app.balls_.size() < 3) app.spawn();
        run.frames(60);
        for (auto& b : app.balls_) b->laugh->play(0);
        ReleaseSemaphore(signal, 2, nullptr);  // 还有排队的请求
        PostMessageW(hwnd(*app.balls_[1]), WM_KEYDOWN, VK_ESCAPE, 1 | (0x01 << 16));
        const double t = app.desktop_.time(); app.run();
        expect(app.balls_.empty() && app.desktop_.time() - t < 1.0, "按一下 Esc：所有球关掉，程序结束，排队的请求不再生成");
        while (WaitForSingleObject(signal, 0) == WAIT_OBJECT_0) {}
    }
    CloseHandle(signal);
    printf("失败 %d 项\n", fails);
    return fails;
}
