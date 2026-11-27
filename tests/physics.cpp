// 多球物理：对撞、叠放、按压、耗时；加参数 long 再跑长时间乱拖。看输出判断（不开窗口）
#include "harness.h"

static const Bounds ROOM{ 0, 0, 1920, 1040, false }, TRAMP{ 0, 0, 1920, 1040, true };
static int RIM = 56;

static int inverted(const SoftBody& b) { int n = 0; for (auto& e : b.elements_) { vec2 o = b.nodes_[e.a].x; n += SoftBody::cross(b.nodes_[e.b].x - o, b.nodes_[e.c].x - o) <= 0; } return n; }
static float maxSpeed(const SoftBody& b) { float m = 0; for (auto& n : b.nodes_) m = std::max(m, glm::length(n.v)); return m; }
static bool inside(const SoftBody& q, vec2 p) {
    bool in = false;
    for (size_t j = q.rimStart(), k = q.nodes_.size() - 1; j < q.nodes_.size(); k = j++) {
        vec2 a = q.nodes_[k].x, b = q.nodes_[j].x;
        if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x)) in = !in;
    }
    return in;
}
// 独立于接触代码的重叠度量：p 的外圈节点陷进 q 最深多少像素
static float depth(const SoftBody& p, const SoftBody& q) {
    float worst = 0;
    for (size_t i = p.rimStart(); i < p.nodes_.size(); i++) {
        vec2 x = p.nodes_[i].x;
        if (!inside(q, x)) continue;
        float best = 1e18f;
        for (size_t j = q.rimStart(), k = q.nodes_.size() - 1; j < q.nodes_.size(); k = j++) {
            vec2 a = q.nodes_[k].x, ab = q.nodes_[j].x - a;
            float t = glm::clamp(glm::dot(x - a, ab) / std::max(glm::dot(ab, ab), 1e-9f), 0.0f, 1.0f);
            best = std::min(best, glm::length(a + ab * t - x));
        }
        worst = std::max(worst, best);
    }
    return worst;
}

struct World {
    std::vector<std::unique_ptr<SoftBody>> b;
    float pending = 0; vec2 last{ 0 }; std::vector<float> impact; std::vector<SoftBody::Pushed> pushed;
    Bounds room;
    explicit World(const Bounds& r) : room(r) {}
    SoftBody& add(vec2 at, vec2 v = vec2(0)) { b.push_back(std::make_unique<SoftBody>(at, RIM)); for (auto& n : b.back()->nodes_) n.v = v; return *b.back(); }
    void frame(vec2 mouse, float dt = 1.0f / 60) {
        vec2 vel = (mouse - last) / dt; float s = glm::length(vel); if (s > cfg::GRAB_VEL_MAX) vel *= cfg::GRAB_VEL_MAX / s; last = mouse;
        impact.assign(b.size(), 0); pushed.clear();
        for (auto& p : b) pushed.push_back({ p.get(), vec2(0), vec2(0), 0 });
        for (pending += dt; pending >= cfg::H; pending -= cfg::H) {
            for (auto& p : pushed) { p.mouse = mouse + vel * (cfg::GRAB_LEAD - (pending - cfg::H)); p.mouseVel = vel; }
            SoftBody::stepTogether(pushed.data(), (int)pushed.size(), room);
            for (size_t i = 0; i < b.size(); i++) impact[i] = std::max(impact[i], pushed[i].impact);
        }
    }
    void releaseAll() { for (auto& p : b) p->release(); }
    float worstDepth() const { float w = 0; for (size_t i = 0; i < b.size(); i++) for (size_t j = 0; j < b.size(); j++) if (i != j) w = std::max(w, depth(*b[i], *b[j])); return w; }
    int buried() const { int n = 0; for (size_t i = 0; i < b.size(); i++) for (size_t j = 0; j < b.size(); j++) if (i != j) for (size_t k = 0; k < b[i]->rimStart(); k++) n += inside(*b[j], b[i]->nodes_[k].x); return n; }
    bool finite() const { for (auto& p : b) { vec2 c = p->centroid(); if (!std::isfinite(c.x) || !std::isfinite(c.y)) return false; } return true; }
};

static void headOn() {
    printf("== 对撞（半空中，左右相向）\n");
    for (float v : { 300.f, 1000.f, 2000.f, 3000.f, 4500.f }) {
        for (int still = 0; still < 2; still++) {
            World w(ROOM); SoftBody& a = w.add(vec2(700, 300), vec2(v, 0)); SoftBody& c = w.add(vec2(900, 300), vec2(still ? 0.f : -v, 0));
            const float p0 = a.meanVelocity().x + c.meanVelocity().x; float worst = 0, hit = 0; bool crossed = false; float t = 0;
            for (int f = 0; f < 15; f++, t += 1.f / 60) { w.frame(vec2(0)); worst = std::max(worst, w.worstDepth()); crossed |= a.centroid().x >= c.centroid().x; hit = std::max({ hit, w.impact[0], w.impact[1] }); }
            const float p1 = a.meanVelocity().x + c.meanVelocity().x, expect = p0 * expf(-cfg::DAMP * t);
            const float e = (c.meanVelocity().x - a.meanVelocity().x) / (still ? v : 2 * v);
            printf("  %4.0f %s: 最深重叠 %4.1fpx 穿过去=%d 弹性 %.2f 动量 应为%6.0f 实际%6.0f | 撞击值 %4.0f%s | 翻面 %d/%d\n", v, still ? "撞静止球" : "迎面对撞", worst, crossed, e, expect, p1, hit, hit > cfg::LAUGH_IMPACT ? " (会笑)" : "", inverted(a), inverted(c));
        }
    }
}

static void stacks() {
    printf("== 叠起来 / 掉在一起（模拟 20 秒，看最后 4 秒）\n");
    for (const Bounds* room : { &ROOM, &TRAMP })
        for (int n : { 2, 3, 6 }) for (int column = 0; column < 2; column++) {
            World w(*room); std::mt19937 rng(n * 10 + column); std::uniform_real_distribution<float> u(-1, 1);
            for (int i = 0; i < n; i++) w.add(vec2(960 + (column ? u(rng) * 3 : u(rng) * 250), 1040 - 90 - i * 168.f));
            float speed = 0, deep = 0, com = 0; int laughs = 0, early = 0; std::vector<int> since(n, 999);
            for (int f = 0; f < 1200; f++) {
                w.frame(vec2(0));
                for (int i = 0; i < n; i++) { since[i]++; if (w.impact[i] > cfg::LAUGH_IMPACT) { if (since[i] > 18) (f < 960 ? early : laughs)++; since[i] = 0; } }
                if (f >= 960) { for (auto& p : w.b) { speed = std::max(speed, maxSpeed(*p)); com = std::max(com, glm::length(p->meanVelocity())); } deep = std::max(deep, w.worstDepth()); }
            }
            int inv = 0; for (auto& p : w.b) inv += inverted(*p);
            printf("  %s %d球 %s: 末段整球最快 %4.0f 节点最快 %4.0f 最深重叠 %4.1fpx 笑 前段%d/末段%d 翻面%d 嵌入%d NaN=%d\n", room->trampoline ? "跳床" : "地面", n, column ? "一根柱子" : "散着掉", com, speed, deep, early, laughs, inv, w.buried(), !w.finite());
        }
}

static void chaos(int n, int mode, int segments, unsigned seed) {
    const Bounds room = mode == 1 ? TRAMP : ROOM;
    std::mt19937 rng(seed); std::uniform_real_distribution<float> u(0, 1);
    World w(room); for (int i = 0; i < n; i++) w.add(vec2(200 + (i % 6) * 280.f, 400 - (i / 6) * 220.f));
    vec2 m(960, 400), mv(0); const float amp = mode == 2 ? 8000.0f : 4200.0f;
    long frames = 0, grabs = 0, inv = 0, d10 = 0, d25 = 0, buriedFrames = 0; float worst = 0; int rests = 0, bad = 0, stuck = 0; bool nan = false; float restDeep = 0;
    for (int seg = 0; seg < segments && !nan; seg++) {
        if (u(rng) < 0.75f) { w.releaseAll(); SoftBody& b = *w.b[rng() % n]; vec2 c = b.centroid(); vec2 at = c + (b.nodes_[b.rimStart() + rng() % RIM].x - c) * (0.95f * u(rng)); if (b.grab(at)) { grabs++; m = at; w.last = at; } } else w.releaseAll();
        mv = vec2(u(rng) - 0.5f, u(rng) - 0.5f) * amp;
        if (u(rng) < 0.5f) { vec2 to = w.b[rng() % n]->centroid() - m; if (glm::length(to) > 1) mv = glm::normalize(to) * (amp * 0.5f * u(rng)); }  // 常常故意往别的球上撞
        const int len = 6 + int(u(rng) * 90);
        for (int i = 0; i < len; i++, frames++) {
            if (mode == 2 && u(rng) < 0.02f) m = vec2(u(rng) * 2600 - 340, u(rng) * 1700 - 330);
            if (u(rng) < 0.05f) mv = vec2(u(rng) - 0.5f, u(rng) - 0.5f) * amp;
            m += mv / 60.0f;
            if (mode == 2) m = glm::clamp(m, vec2(-500), vec2(2400, 1500));
            else { vec2 lo(room.left, room.top), hi(room.right, room.bottom + (mode == 1 ? 40.0f : 0.0f)); if (m.x < lo.x || m.x > hi.x) mv.x = -mv.x; if (m.y < lo.y || m.y > hi.y) mv.y = -mv.y; m = glm::clamp(m, lo, hi); }
            w.frame(m);
            if (!w.finite()) { nan = true; break; }
            for (auto& p : w.b) inv += inverted(*p) > 0;
            if (i % 4 == 0) { const float d = w.worstDepth(); worst = std::max(worst, d); d10 += d > 10; d25 += d > 25; buriedFrames += w.buried() > 0; }
        }
        if (seg % 20 == 19) { w.releaseAll(); for (int i = 0; i < 360; i++) w.frame(m); rests++; int broken = 0; for (auto& p : w.b) broken += inverted(*p) > 0 || p->wound(); bad += broken > 0; const float d = w.worstDepth(); restDeep = std::max(restDeep, d); stuck += d > 8 || w.buried() > 0; }
    }
    const double sampled = frames / 4.0;
    printf("  %d球 %s: %.0f分钟 抓%ld次 NaN=%d | 翻面 %.3f%% | 拖动中重叠>10px %.2f%% >25px %.2f%% 内部节点陷入 %.2f%% 最深%.0fpx | 松手静置: 形状坏 %d/%d 缠在一起 %d/%d 最深%.1fpx\n",
           n, mode == 0 ? "屏幕内    " : mode == 1 ? "进任务栏  " : "屏幕外乱甩", frames / 3600.0, grabs, nan, 100.0 * inv / (frames * n), 100 * d10 / sampled, 100 * d25 / sampled, 100 * buriedFrames / sampled, worst, bad, rests, stuck, rests, restDeep);
}

static void squeeze(const char* name, vec2 pinned, vec2 start, vec2 target) {
    World w(ROOM); SoftBody& a = w.add(start); SoftBody& c = w.add(pinned);
    for (int i = 0; i < 20; i++) w.frame(vec2(0));
    const vec2 at = a.centroid(); a.grab(at); w.last = at; float deep = 0; int inv = 0, buried = 0;
    for (int i = 1; i <= 180; i++) { w.frame(glm::mix(at, target, std::min(i / 20.0f, 1.0f))); deep = std::max(deep, w.worstDepth()); inv = std::max(inv, inverted(a) + inverted(c)); buried = std::max(buried, w.buried()); }
    const float held = w.worstDepth(); const auto sa = a.shape(ROOM), sc = c.shape(ROOM);
    VoiceSlider va, vc; float pa = 1, pc = 1; for (int i = 0; i < 30; i++) { pa = va.update(sa, 0, 1.f / 60); pc = vc.update(sc, 0, 1.f / 60); }
    w.releaseAll(); for (int i = 0; i < 360; i++) w.frame(target);
    printf("  %-12s 按住时重叠 %4.1fpx (过程最深 %4.1f) 翻面%d 嵌入%d | 声音 手里球 %.2fx 被压球 %.2fx | 松手后重叠 %.1fpx 翻面%d 嵌入%d\n", name, held, deep, inv, buried, pa, pc, w.worstDepth(), inverted(a) + inverted(c), w.buried());
}

static void sameSpot() {
    World w(ROOM); w.add(vec2(900, 500)); w.add(vec2(900, 500)); w.add(vec2(903, 502)); float v = 0; int frames = -1;
    for (int f = 0; f < 600; f++) { w.frame(vec2(0)); for (auto& p : w.b) v = std::max(v, glm::length(p->meanVelocity())); if (frames < 0 && w.worstDepth() < 8 && w.buried() == 0) frames = f; }
    int inv = 0; for (auto& p : w.b) inv += inverted(*p);
    printf("== 三个球生在同一个位置: %d 帧后分开，整球最快 %.0f，10 秒后重叠 %.1fpx 嵌入%d 翻面%d NaN=%d\n", frames, v, w.worstDepth(), w.buried(), inv, !w.finite());
}

static void cost() {
    printf("== 物理耗时（外圈 %d；占一个 CPU 核心的比例）\n", RIM);
    for (int n : { 1, 2, 3, 6 }) {
        double result[2];
        for (int touching = 0; touching < 2; touching++) {
            World w(ROOM); for (int i = 0; i < n; i++) w.add(vec2(touching ? 800 + i * 158.f : 150 + i * 320.f, 955));
            for (int f = 0; f < 120; f++) w.frame(vec2(0));
            double best = 1e9; for (int run = 0; run < 5; run++) { auto t0 = std::chrono::steady_clock::now(); for (int f = 0; f < 60; f++) w.frame(vec2(0)); best = std::min(best, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count()); }
            result[touching] = best * 100;
        }
        printf("  %d 个球: 分开 %.1f%%  挨着 %.1f%%\n", n, result[0], result[1]);
    }
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    RIM = 40;
    printf("外圈节点 %d\n", RIM);
    headOn();
    stacks();
    printf("== 鼠标把一个球压到另一个上\n");
    squeeze("压在地上", vec2(960, 955), vec2(960, 600), vec2(960, 1079));
    squeeze("顶到左墙", vec2(85, 955), vec2(500, 940), vec2(0, 960));
    squeeze("顶进左下角", vec2(85, 955), vec2(450, 700), vec2(0, 1079));
    squeeze("屏幕外猛顶", vec2(85, 955), vec2(450, 700), vec2(-500, 1500));
    sameSpot();
    cost();
    if (argc < 2 || std::string(argv[1]) != "long") return 0;
    printf("== 多球乱拖\n");
    for (int n : { 2, 3, 6 }) for (int mode = 0; mode < 3; mode++) chaos(n, mode, n == 6 ? 120 : 240, n * 100 + mode);
    RIM = 24;
    printf("== 12 个最粗的球\n");
    for (int mode = 0; mode < 3; mode++) chaos(12, mode, 60, 7 + mode);
}
