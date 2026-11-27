// 表情切换（不开窗口）
#include "harness.h"
#include <cstdio>

static int fails = 0;
static void expect(const char* what, Mood got, Mood want) {
    const char* names[] = { "呆", "笑", "质疑" };
    const bool ok = got == want;
    fails += !ok;
    printf("  %s %s -> %s\n", ok ? "OK  " : "FAIL", what, names[(int)got]);
}

int main() {
    const float dt = 1.0f / 60, slow = 0, fast = cfg::FAST_SPEED + 500;
    Expression e;
    expect("静止没抓",           e.update(false, false, slow, dt), Mood::Idle);
    expect("抓着没出声",         e.update(true,  false, slow, dt), Mood::Doubt);
    expect("抓着快拖没出声",     e.update(true,  false, fast, dt), Mood::Doubt);
    expect("抓着在笑",           e.update(true,  true,  slow, dt), Mood::Laugh);
    expect("抓着快拖在笑",       e.update(true,  true,  fast, dt), Mood::Laugh);
    expect("抓着笑完",           e.update(true,  false, slow, 1.0f), Mood::Doubt);
    expect("松手在笑",           e.update(false, true,  slow, dt), Mood::Laugh);
    expect("松手刚笑完",         e.update(false, false, slow, 0.5f), Mood::Doubt);
    expect("笑完超过保持时间",   e.update(false, false, slow, 1.0f), Mood::Idle);
    expect("没抓飞得快没出声",   e.update(false, false, fast, dt), Mood::Laugh);
    printf("失败 %d 项\n", fails);
    return fails;
}
