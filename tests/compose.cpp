// 桌面上的实际合成结果：球盖在一块纯色底板上，屏幕像素应等于“画布颜色 + 底色 × (1 - 透明度)”。
// 会弹出窗口，只截取自己底板范围内的一小块屏幕
#include "harness.h"
#pragma comment(lib, "gdi32.lib")

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    Desktop desktop; Renderer renderer;
    WNDCLASSW wc{}; wc.lpfnWndProc = DefWindowProcW; wc.hInstance = GetModuleHandleW(nullptr);
    wc.hbrBackground = CreateSolidBrush(RGB(30, 90, 200)); wc.lpszClassName = L"blob-test-bg"; RegisterClassW(&wc);
    HWND bg = CreateWindowExW(WS_EX_TOPMOST | WS_EX_TOOLWINDOW, wc.lpszClassName, L"", WS_POPUP | WS_VISIBLE, 150, 150, 380, 380, nullptr, nullptr, wc.hInstance, nullptr);
    SoftBody body(vec2(340, 340), 56);
    OverlayWindow window(desktop, 280, "blob-compose");
    const int under[3] = { 30, 90, 200 };
    int fails = 0;
    for (int mood = 0; mood < MOOD_COUNT; mood++) {
        for (int i = 0; i < 20; i++) {
            renderer.draw(buildBallMesh(body, vec2(200), vec2(280), 1), body.triangles(), (Mood)mood, 280, window.canvas(280));
            window.present(200, 200);
            if (i == 1) SetWindowPos(glfwGetWin32Window(window.win_), HWND_TOPMOST, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE | SWP_NOACTIVATE);
            desktop.nextFrame();
        }
        HDC screen = GetDC(nullptr), mem = CreateCompatibleDC(screen);
        BITMAPINFO bi{}; bi.bmiHeader = { sizeof(BITMAPINFOHEADER), 280, 280, 1, 32, BI_RGB };
        void* bits = nullptr; HBITMAP bmp = CreateDIBSection(screen, &bi, DIB_RGB_COLORS, &bits, nullptr, 0);
        HGDIOBJ old = SelectObject(mem, bmp); BitBlt(mem, 0, 0, 280, 280, screen, 200, 200, SRCCOPY | CAPTUREBLT); GdiFlush();
        const unsigned char* s = (const unsigned char*)bits;
        const unsigned char* f = (const unsigned char*)window.canvas(280);
        int edge = 0, worstEdge = 0, worstAll = 0, off = 0;
        for (int i = 0; i < 280 * 280; i++) {  // 两边都是 BGRA、从下往上
            int diff = 0;
            for (int c = 0; c < 3; c++) { const int want = std::min(255, f[i * 4 + c] + (under[2 - c] * (255 - f[i * 4 + 3]) + 127) / 255); diff = std::max(diff, std::abs(want - s[i * 4 + c])); }
            worstAll = std::max(worstAll, diff); off += diff > 3;
            if (f[i * 4 + 3] > 10 && f[i * 4 + 3] < 245) { edge++; worstEdge = std::max(worstEdge, diff); }
        }
        wchar_t top[64] = L""; GetClassNameW(GetAncestor(WindowFromPoint(POINT{ 160, 160 }), GA_ROOT), top, 64);
        if (wcscmp(top, L"LockScreenBackstopFrame") == 0 || wcscmp(top, L"Windows.UI.Core.CoreWindow") == 0) { printf("  跳过：屏幕锁着\n"); SelectObject(mem, old); DeleteObject(bmp); DeleteDC(mem); ReleaseDC(nullptr, screen); break; }
        const bool ok = edge > 300 && worstEdge <= 3 && off < 20;
        fails += !ok;
        printf("  表情 %d: 半透明边缘像素 %d 个，屏幕与应有颜色最大差 %d（全图最大 %d，差超过 3 的 %d 个）%s\n", mood, edge, worstEdge, worstAll, off, ok ? "OK" : "FAIL");
        SelectObject(mem, old); DeleteObject(bmp); DeleteDC(mem); ReleaseDC(nullptr, screen);
    }
    DestroyWindow(bg);
    printf("失败 %d 项\n", fails);
    return fails;
}
