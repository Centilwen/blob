// 换网格密度、被手里的球压到时变声、密度随球数（不开窗口）
#include "harness.h"

static int fails = 0;
static void expect(bool ok, const char* what) { fails += !ok; printf("  %s %s\n", ok ? "OK  " : "FAIL", what); }
static const Bounds ROOM{ 0, 0, 1920, 1032, true }, FLOOR{ 0, 0, 1920, 1032, false };
static int inverted(const SoftBody& b) { int n = 0; for (auto& e : b.elements_) { vec2 o = b.nodes_[e.a].x; n += SoftBody::cross(b.nodes_[e.b].x - o, b.nodes_[e.c].x - o) <= 0; } return n; }
static float maxSpeed(const SoftBody& b) { float m = 0; for (auto& n : b.nodes_) m = std::max(m, glm::length(n.v)); return m; }

struct World {
    Bounds room; std::vector<std::unique_ptr<SoftBody>> b; float pending = 0; vec2 last{ 0 }; std::vector<SoftBody::Pushed> p;
    std::vector<float> pressure; std::vector<VoiceSlider> voice; std::vector<float> pitch;
    explicit World(const Bounds& r = ROOM) : room(r) {}
    void add(vec2 at, int rim) { b.push_back(std::make_unique<SoftBody>(at, rim)); pressure.push_back(0); voice.emplace_back(); pitch.push_back(1); }
    void frame(vec2 mouse, float dt = 1.0f / 144) {  // 和 App 里一样的算法
        vec2 vel = (mouse - last) / dt; float s = glm::length(vel); if (s > cfg::GRAB_VEL_MAX) vel *= cfg::GRAB_VEL_MAX / s; last = mouse;
        p.clear(); for (auto& x : b) p.push_back({ x.get(), vec2(0), vec2(0), 0 }); int steps = 0;
        for (pending += dt; pending >= cfg::H; pending -= cfg::H, steps++) { for (auto& q : p) { q.mouse = mouse + vel * (cfg::GRAB_LEAD - (pending - cfg::H)); q.mouseVel = vel; } SoftBody::stepTogether(p.data(), (int)p.size(), room); }
        if (steps) { const float sim = steps * cfg::H, follow = 1 - expf(-sim / cfg::PRESS_SMOOTH); for (size_t i = 0; i < b.size(); i++) pressure[i] += (b[i]->takePressure(sim) - pressure[i]) * follow; }
        for (size_t i = 0; i < b.size(); i++) pitch[i] = voice[i].update(b[i]->shape(room), VoiceSlider::ramp(pressure[i], cfg::PRESS_DEAD, cfg::PRESS_FULL), dt);
    }
};

static void remeshBasics() {
    printf("== 换网格密度\n");
    float worstShift = 0, worstSpeed = 0, worstArea = 0, worstHeld = 0; int inv = 0;
    std::mt19937 rng(4); std::uniform_real_distribution<float> u(0, 1);
    for (int trial = 0; trial < 400; trial++) {
        const int from = 24 + rng() % 41, to = 24 + rng() % 41;
        World w; w.add(vec2(300 + 1300 * u(rng), 200 + 700 * u(rng)), from);
        vec2 m = w.b[0]->centroid(); const bool held = u(rng) < 0.6f;
        if (held) { w.b[0]->grab(m + vec2(u(rng) - 0.5f, u(rng) - 0.5f) * 90.f); w.last = m; }
        const vec2 dir = vec2(u(rng) - 0.5f, u(rng) - 0.5f) * 3000.f;
        for (int i = 0; i < 20 + int(rng() % 80); i++) { m = glm::clamp(m + dir / 144.f, vec2(0), vec2(1920, 1032)); w.frame(m); }
        SoftBody& body = *w.b[0];
        const vec2 c0 = body.centroid(), v0 = body.meanVelocity(); const float a0 = body.shape(ROOM).area; const vec2 h0 = held ? body.held(&SoftBody::Node::x) : vec2(0);
        body.setDetail(to);
        worstShift = std::max(worstShift, glm::length(body.centroid() - c0)); worstSpeed = std::max(worstSpeed, glm::length(body.meanVelocity() - v0));
        worstArea = std::max(worstArea, std::fabs(body.shape(ROOM).area - a0)); if (held && body.grabbed()) worstHeld = std::max(worstHeld, glm::length(body.held(&SoftBody::Node::x) - h0));
        for (int i = 0; i < 60; i++) { m = glm::clamp(m + dir / 144.f, vec2(0), vec2(1920, 1032)); w.frame(m); }
        body.release(); for (int i = 0; i < 144 * 4; i++) w.frame(m);
        inv += inverted(body) > 0 || body.wound() || !std::isfinite(body.centroid().x) || body.detail() != to || (int)body.nodes().size() < 1;
    }
    printf("  400 次运动中换网格: 质心最多跳 %.1f px，整体速度最多变 %.0f px/s，面积最多变 %.1f%%，抓点最多跳 %.1f px，之后坏掉 %d 次\n", worstShift, worstSpeed, worstArea * 100, worstHeld, inv);
    expect(worstShift < 4 && worstHeld < 3 && inv == 0, "换网格时看不出跳动，之后正常");
    // 静止的球反复换
    World w(FLOOR); w.add(vec2(900, 900), 56); for (int i = 0; i < 600; i++) w.frame(vec2(0));
    const vec2 c = w.b[0]->centroid(); float jump = 0, speed = 0;
    for (int k = 0; k < 60; k++) { w.b[0]->setDetail(24 + (k * 17) % 41); for (int i = 0; i < 30; i++) { w.frame(vec2(0)); speed = std::max(speed, glm::length(w.b[0]->meanVelocity())); } jump = std::max(jump, glm::length(w.b[0]->centroid() - c)); }
    printf("  静止球连换 60 次: 质心最远偏 %.1f px，整球最快 %.0f\n", jump, speed);
    expect(jump < 12 && speed < 150, "静止球换网格不会弹起来");
}

static void pressedVoice() {
    printf("== 被手里的球压（音调倍率峰值；> %.2f 会笑出声）\n", powf(2.f, cfg::SQUEEZE_UP_SEMITONES * powf(cfg::AUTO_LAUGH_LEVEL, cfg::VOICE_CURVE) / 12));
    for (int rim : { 24, 44, 56 }) {
        const struct { const char* name; vec2 pinned, start, target; float sweep; bool squeal; } cases[] = {
            { "从上面压下去", { 960, 945 }, { 960, 650 }, { 960, 1032 }, 40, true }, { "斜着顶进墙角", { 85, 945 }, { 330, 700 }, { -150, 1180 }, 50, true },
            { "往墙上顶",     { 85, 945 }, { 500, 930 }, { 0, 950 }, 50, true },     { "慢慢推着走",   { 960, 945 }, { 720, 945 }, { 960, 945 }, 200, false },
            { "轻轻靠上",     { 960, 945 }, { 960, 700 }, { 960, 800 }, 150, false } };
        printf("  外圈 %d:", rim);
        bool right = true;
        for (auto& c : cases) {
World w; w.add(c.pinned, rim); for (int i = 0; i < 300; i++) w.frame(vec2(0)); w.add(c.start, rim); const vec2 at = w.b[1]->centroid(); w.b[1]->grab(at); w.last = at; float top = 1, low = 9, level = 0;
            for (int i = 1; i <= int(c.sweep) + 150; i++) { w.frame(glm::mix(at, c.target, std::min(i / c.sweep, 1.0f))); top = std::max(top, w.pitch[0]); low = std::min(low, w.pitch[0]); level = std::max(level, VoiceSlider::ramp(w.pressure[0], cfg::PRESS_DEAD, cfg::PRESS_FULL)); }
            const bool squeals = level > cfg::AUTO_LAUGH_LEVEL;
            printf(" %s %.2fx%s(最低%.2f)", c.name, top, squeals ? "笑" : "", low); right &= squeals == c.squeal;
        }
        printf("\n"); expect(right, "使劲压会尖叫，轻推轻靠不会");
    }
    // 没拿着任何球时：叠着、撞上都不算被压
    World w(FLOOR); w.add(vec2(960, 945), 44); w.add(vec2(961, 300), 44); w.add(vec2(400, 945), 44); for (auto& n : w.b[2]->nodes_) n.v = vec2(4000, 0);
    float most = 0; for (int i = 0; i < 900; i++) { w.frame(vec2(0)); for (float p : w.pressure) most = std::max(most, p); }
    expect(most == 0, "没抓着球时，叠着和撞上都不算被压");
}

static void capacityMath() {
    printf("== 网格密度随球数\n  ");
    const double unit = SoftBody::measureUnitCost();
    int prev = 999; bool down = true; double worst = 0;
    for (int n = 1; n <= 60; n++) { const int rim = SoftBody::detailFor(unit, std::min<double>(cfg::PHYSICS_BUDGET, cfg::PHYSICS_SHARE / n)); down &= rim <= prev; prev = rim; if (rim > cfg::DETAIL_MIN) worst = std::max(worst, n * SoftBody::costOf(unit, rim)); if (n == 1 || n == 4 || n == 6 || n == 8 || n == 12 || n == 20 || n == 30 || n == 60) printf("%d球=%d(合计%.0f%%) ", n, rim, 100 * n * SoftBody::costOf(unit, rim)); }
    printf("\n"); expect(down && worst <= cfg::PHYSICS_SHARE + 0.005, "球越多越粗，到最粗之前总物理耗时不超过总额");
}

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    remeshBasics();
    pressedVoice();
    capacityMath();
    printf("失败 %d 项\n", fails);
    return fails;
}
