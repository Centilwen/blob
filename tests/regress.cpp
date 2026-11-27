// 单个球的回归：同一串鼠标动作下节点轨迹应逐位一致。改了单球物理才应该改下面的期望值。
// 浮点结果和编译器、编译选项有关，换环境后第一次不一致是正常的
#include "harness.h"

int main() {
    const unsigned long long expected = 0xb1e719687e35205bull;  // VS 2022 以上，x64 Release
    const Bounds room{ 0, 0, 1920, 1040, true };
    SoftBody b(vec2(960, 400), 56);
    std::mt19937 rng(3); std::uniform_real_distribution<float> u(0, 1);
    unsigned long long hash = 1469598103934665603ull; double hits = 0; vec2 m(960, 400), v(0);
    for (int step = 0; step < 480 * 90; step++) {
        if (step % 300 == 0) { b.release(); if (u(rng) < 0.7f) { vec2 c = b.centroid(); m = c; b.grab(c); } v = vec2(u(rng) - 0.5f, u(rng) - 0.5f) * 5000.f; }
        m = glm::clamp(m + v * cfg::H, vec2(-100), vec2(2020, 1140));
        hits += b.step(m, v, room);
        if (step % 7 == 0) for (auto& n : b.nodes()) { unsigned bits[2]; memcpy(bits, &n.x, 8); for (unsigned x : bits) hash = (hash ^ x) * 1099511628211ull; }
    }
    printf("轨迹指纹 %016llx，期望 %016llx：%s（撞击累计 %.3f，球心 %.4f, %.4f）\n", hash, expected, hash == expected ? "一致" : "不一致",
           hits, b.centroid().x, b.centroid().y);
    return hash != expected;
}
