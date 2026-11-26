// 桌面软体球：GLFW + GLAD + GLM + stb_image + miniaudio，单文件
// 物理：一圈质点 + 形状匹配（shape matching），压扁、回弹、滚动都是算出来的
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"
#define MINIAUDIO_IMPLEMENTATION
#include "miniaudio.h"
#include <vector>
#include <cmath>
#include <cstdlib>
#include <algorithm>
using glm::vec2;

// ---------- 可调参数 ----------
const int   N         = 32;      // 圆周质点数
const float R         = 80.0f;   // 半径（像素）
const float WIN       = 280.0f;  // 窗口边长，要比直径大，留出变形空间
const float GRAVITY   = 2500.0f; // 像素/秒²
const float STIFF     = 0.06f;   // 形状刚度：越小越软
const float DAMP      = 0.6f;    // 空气阻尼（与帧率无关）
const float WALL_E    = 0.35f;   // 墙和普通地面的弹性
const float TRAMP_E   = 1.15f;   // 任务栏跳床的弹性
const float TRAMP_KICK= 350.0f;  // 跳床额外向上的速度
const float VMAX      = 4500.0f; // 速度上限，防止跳床无限加速
const float INNER_DAMP= 0.08f;   // 内部阻尼：吃掉形变振动的能量，越大越像面团、越不弹
const float FRICTION  = 0.9f;    // 贴墙/地面时的切向摩擦
const float GRAB_K    = 40.0f;   // 鼠标拉力系数
const float GRAB_MAX  = 60000.f; // 鼠标拉力上限（加速度）
const float H         = 1.0f / 480.0f; // 固定物理步长：手感不随帧率变化

struct P { vec2 x, prev, v; };
std::vector<P> pts(N);
std::vector<vec2> rest(N);   // 静止形状（相对质心）
bool grabbing = false;

const char* VS = R"(#version 330 core
layout(location=0) in vec2 aPos; layout(location=1) in vec2 aUV;
out vec2 uv; void main(){ uv=aUV; gl_Position=vec4(aPos,0,1); })";
const char* FS = R"(#version 330 core
in vec2 uv; out vec4 col; uniform sampler2D tex;
void main(){ vec4 c=texture(tex,uv); if(c.a<0.01) discard; col=c; })";

GLuint loadTex(const char* path) {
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

vec2 centroid() { vec2 c(0); for (auto& p : pts) c += p.x; return c / float(N); }

int main() {
    glfwInit();
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_TRANSPARENT_FRAMEBUFFER, GLFW_TRUE);
    glfwWindowHint(GLFW_DECORATED, GLFW_FALSE);
    glfwWindowHint(GLFW_FLOATING, GLFW_TRUE);
    glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
    GLFWwindow* win = glfwCreateWindow((int)WIN, (int)WIN, "blob", nullptr, nullptr);
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    gladLoadGLLoader((GLADloadproc)glfwGetProcAddress);

    // 屏幕边界：工作区 = 屏幕去掉任务栏；它的底边比屏幕底边高，说明任务栏在底部且没隐藏
    GLFWmonitor* mon = glfwGetPrimaryMonitor();
    int mx, my, wx, wy, ww, wh;
    glfwGetMonitorPos(mon, &mx, &my);
    glfwGetMonitorWorkarea(mon, &wx, &wy, &ww, &wh);
    const GLFWvidmode* vm = glfwGetVideoMode(mon);
    const float L = (float)wx, T = (float)wy, Rt = float(wx + ww), B = float(wy + wh);
    const bool trampoline = (wy + wh) < (my + vm->height);

    // 初始化质点：屏幕中上方
    vec2 start(L + ww * 0.5f, T + wh * 0.3f);
    for (int i = 0; i < N; i++) {
        float a = 6.2831853f * i / N;
        rest[i] = vec2(cosf(a), sinf(a)) * R;
        pts[i] = { start + rest[i], start + rest[i], vec2(0) };
    }

    // 着色器 + 网格（三角扇：中心点 + 一圈 + 闭合）
    auto sh = [](GLenum t, const char* s) { GLuint o = glCreateShader(t); glShaderSource(o, 1, &s, 0); glCompileShader(o); return o; };
    GLuint prog = glCreateProgram();
    glAttachShader(prog, sh(GL_VERTEX_SHADER, VS));
    glAttachShader(prog, sh(GL_FRAGMENT_SHADER, FS));
    glLinkProgram(prog);
    GLuint vao, vbo;
    glGenVertexArrays(1, &vao); glGenBuffers(1, &vbo);
    glBindVertexArray(vao); glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, (N + 2) * 4 * sizeof(float), nullptr, GL_DYNAMIC_DRAW);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 16, (void*)0);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 16, (void*)8);
    glEnableVertexAttribArray(0); glEnableVertexAttribArray(1);
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    GLuint texIdle = loadTex("idle.png"), texLaugh = loadTex("laugh.png");
    GLuint texSmug = loadTex("smug.png"),  texThink = loadTex("think.png");
    if (!texLaugh) texLaugh = texIdle;
    if (!texSmug)  texSmug  = texIdle;
    if (!texThink) texThink = texIdle;

    ma_engine eng; ma_sound laugh;
    bool audio = ma_engine_init(nullptr, &eng) == MA_SUCCESS &&
                 ma_sound_init_from_file(&eng, "laugh_short.wav", 0, nullptr, nullptr, &laugh) == MA_SUCCESS;

    glfwSetMouseButtonCallback(win, [](GLFWwindow* w, int b, int a, int) {
        if (b != GLFW_MOUSE_BUTTON_LEFT) return;
        if (a == GLFW_RELEASE) { grabbing = false; return; }
        double cx, cy; int px, py;
        glfwGetCursorPos(w, &cx, &cy); glfwGetWindowPos(w, &px, &py);
        grabbing = glm::length(vec2(px + cx, py + cy) - centroid()) < R;   // 只有点在球上才抓得住
    });

    double last = glfwGetTime();
    float smugTimer = 0, fastTimer = 0;
    while (!glfwWindowShouldClose(win)) {
        double now = glfwGetTime();
        float frameDt = std::min(float(now - last), 0.1f);
        last = now;
        static float acc = 0;
        acc += frameDt;
        const float dt = H;

        // 鼠标的屏幕坐标 = 窗口位置 + 窗口内坐标
        double cx, cy; int px, py;
        glfwGetCursorPos(win, &cx, &cy); glfwGetWindowPos(win, &px, &py);
        vec2 mouse(px + cx, py + cy);

        float impact = 0;  // 本帧最大撞击速度
        for (; acc >= H; acc -= H) {
            vec2 c = centroid();
            vec2 g(0, GRAVITY);
            if (grabbing) {   // 有上限的拉力：鼠标是牵引，不是瞬移
                vec2 f = (mouse - c) * GRAB_K * GRAB_K;
                float m = glm::length(f);
                if (m > GRAB_MAX) f *= GRAB_MAX / m;
                g = f;   // 抓住时阻尼加大，防止绕着鼠标来回甩
            }
            float damp = expf(-(grabbing ? DAMP * 8 : DAMP) * dt);
            for (auto& p : pts) {
                p.v = (p.v + g * dt) * damp;
                p.prev = p.x;
                p.x += p.v * dt;
            }

            // 形状匹配：求最佳旋转角，把每个点往“转过的原形”上拉
            c = centroid();
            float sd = 0, sc = 0;
            for (int i = 0; i < N; i++) {
                vec2 q = pts[i].x - c;
                sd += rest[i].x * q.x + rest[i].y * q.y;
                sc += rest[i].x * q.y - rest[i].y * q.x;
            }
            float ang = atan2f(sc, sd), ca = cosf(ang), sa = sinf(ang);
            for (int i = 0; i < N; i++) {
                vec2 g = c + vec2(ca * rest[i].x - sa * rest[i].y, sa * rest[i].x + ca * rest[i].y);
                pts[i].x += (g - pts[i].x) * STIFF;
            }

            // 由位置差得到速度
            for (auto& p : pts) p.v = (p.x - p.prev) / dt;

            // 内部阻尼：把每个点的速度往“整体刚体运动”靠，消耗形变能量
            c = centroid();
            vec2 vc(0); float Lm = 0, I = 0;
            for (auto& p : pts) vc += p.v;
            vc /= float(N);
            for (auto& p : pts) { vec2 r = p.x - c; Lm += r.x * p.v.y - r.y * p.v.x; I += glm::dot(r, r); }
            float w = I > 0 ? Lm / I : 0;
            for (auto& p : pts) { vec2 r = p.x - c; p.v += (vc + vec2(-w * r.y, w * r.x) - p.v) * INNER_DAMP; }

            // 碰撞
            for (auto& p : pts) {
                if (p.x.x < L)  { p.x.x = L;  if (p.v.x < 0) { impact = std::max(impact, -p.v.x); p.v.x *= -WALL_E; p.v.y *= FRICTION; } }
                if (p.x.x > Rt) { p.x.x = Rt; if (p.v.x > 0) { impact = std::max(impact,  p.v.x); p.v.x *= -WALL_E; p.v.y *= FRICTION; } }
                if (p.x.y < T)  { p.x.y = T;  if (p.v.y < 0) { impact = std::max(impact, -p.v.y); p.v.y *= -WALL_E; p.v.x *= FRICTION; } }
                if (p.x.y > B)  { p.x.y = B;  if (p.v.y > 0) {
                    impact = std::max(impact, p.v.y);
                    p.v.y = trampoline ? -(p.v.y * TRAMP_E + TRAMP_KICK) : -p.v.y * WALL_E;
                    p.v.x *= FRICTION; } }
                float m = glm::length(p.v);
                if (m > VMAX) p.v *= VMAX / m;
            }
        }

        // 表情：被抓→思考；飞得快→狂笑；刚飞完慢下来→得意；否则呆
        vec2 c = centroid(), cv(0);
        for (auto& p : pts) cv += p.v;
        float speed = glm::length(cv / float(N));
        fastTimer = speed > 1500 ? 0.3f : std::max(0.0f, fastTimer - frameDt);
        if (speed > 1500) smugTimer = 1.5f; else smugTimer = std::max(0.0f, smugTimer - frameDt);
        GLuint tex = grabbing ? texThink : fastTimer > 0 ? texLaugh : smugTimer > 0 ? texSmug : texIdle;

        if (audio && impact > 2200 && !ma_sound_is_playing(&laugh)) {
            ma_sound_set_pitch(&laugh, 0.9f + 0.25f * (rand() / float(RAND_MAX)));
            ma_sound_seek_to_pcm_frame(&laugh, 0);
            ma_sound_start(&laugh);
        }

        // 窗口跟着质心走；顶点换成窗口内的 NDC
        vec2 o = c - vec2(WIN * 0.5f);
        glfwSetWindowPos(win, (int)o.x, (int)o.y);
        o = vec2((int)o.x, (int)o.y);
        auto ndc = [&](vec2 s) { vec2 l = (s - o) / WIN; return vec2(l.x * 2 - 1, 1 - l.y * 2); };
        std::vector<float> v;
        auto push = [&](vec2 pos, vec2 uv) { vec2 n = ndc(pos); v.insert(v.end(), { n.x, n.y, uv.x, uv.y }); };
        push(c, vec2(0.5f));
        for (int i = 0; i <= N; i++) {
            int k = i % N; vec2 r = rest[k] / R;
            push(pts[k].x, vec2(0.5f + 0.5f * r.x, 0.5f - 0.5f * r.y));   // 图片上下已翻转，屏幕 y 向下
        }

        glClearColor(0, 0, 0, 0);
        glClear(GL_COLOR_BUFFER_BIT);
        glUseProgram(prog);
        glBindTexture(GL_TEXTURE_2D, tex);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferSubData(GL_ARRAY_BUFFER, 0, v.size() * sizeof(float), v.data());
        glDrawArrays(GL_TRIANGLE_FAN, 0, N + 2);
        glfwSwapBuffers(win);
        glfwPollEvents();
        if (glfwGetKey(win, GLFW_KEY_ESCAPE) == GLFW_PRESS) glfwSetWindowShouldClose(win, 1);
    }
    if (audio) { ma_sound_uninit(&laugh); ma_engine_uninit(&eng); }
    glfwTerminate();
}
