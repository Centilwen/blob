// 声音调度、笑声传染、限幅（不开声卡，离线混音）
#include "harness.h"

static int fails = 0;
static void expect(bool ok, const char* what) { fails += !ok; printf("  %s %s\n", ok ? "OK  " : "FAIL", what); }

struct Stage {
    AudioEngine audio;
    LaughDirector director;
    std::vector<std::unique_ptr<LaughPlayer>> voices, farewells;
    std::vector<float> impact; std::vector<char> knead, grab; std::vector<vec2> at;
    float peak = 0; double now = 0; std::vector<float> buffer = std::vector<float>(800 * 2);
    Stage() {
        ma_engine_uninit(&audio.engine_);
        ma_engine_config c = ma_engine_config_init();
        c.noDevice = MA_TRUE; c.channels = 2; c.sampleRate = 48000; c.onProcess = AudioEngine::limit; c.pProcessUserData = &audio;
        audio.ready_ = ma_engine_init(&c, &audio.engine_) == MA_SUCCESS;
        audio.registerSounds();
    }
    ~Stage() { voices.clear(); farewells.clear(); }
    int add(float x = -1) { voices.push_back(std::make_unique<LaughPlayer>(audio.get())); impact.push_back(0); knead.push_back(0); grab.push_back(0); at.push_back(vec2(x >= 0 ? x : 5000.f * at.size(), 0)); return (int)voices.size() - 1; }
    void remove(int i) { voices[i]->fadeOut(); farewells.push_back(std::move(voices[i])); voices.erase(voices.begin() + i); impact.erase(impact.begin() + i); knead.erase(knead.begin() + i); grab.erase(grab.begin() + i); at.erase(at.begin() + i); }
    void frame() {
        std::vector<LaughDirector::Singer> s;
        for (size_t i = 0; i < voices.size(); i++) s.push_back({ voices[i].get(), impact[i], knead[i] != 0, grab[i] != 0, at[i] });
        director.conduct(s, 1.f / 60);
        farewells.erase(std::remove_if(farewells.begin(), farewells.end(), [](const std::unique_ptr<LaughPlayer>& v) { return !v->isPlaying(); }), farewells.end());
        for (auto& x : impact) x = 0;
        ma_engine_read_pcm_frames(audio.get(), buffer.data(), 800, nullptr);
        for (float x : buffer) peak = std::max(peak, std::fabs(x));
        now += 1.0 / 60;
    }
    void run(float seconds) { for (int i = 0; i < int(seconds * 60); i++) frame(); }
    int singing() const { int n = 0; for (auto& v : voices) n += v->singing(); return n; }
    int clip(int i) const { for (int k = 0; k < LaughPlayer::CLIPS; k++) if (voices[i]->singing(k)) return k; return -1; }
};

int main() {
    setvbuf(stdout, nullptr, _IONBF, 0);
    printf("== 一个球（和以前一样）\n");
    { Stage s; s.add(); expect(s.audio.ready_, "离线引擎启动");
      bool all = true; for (int i = 0; i < LaughPlayer::CLIPS; i++) all &= s.voices[0]->has(i); expect(all, "打包在程序里的四段笑声都能打开");
      s.frame(); expect(s.singing() == 0, "没撞没捏不出声");
      s.impact[0] = 3500; s.frame(); expect(s.singing() == 1 && s.clip(0) >= 0 && s.clip(0) < 3, "重撞一下立刻起一段短笑");
      s.run(0.1f); s.impact[0] = 3500; s.frame(); expect(s.clip(0) < 3, "同一次碰撞的连续帧不换段");
      s.run(0.5f); s.impact[0] = 3500; s.frame(); expect(s.clip(0) == LaughPlayer::FULL, "笑着又撞上换完整版");
      s.run(25); expect(s.singing() == 0, "放完自己停");
      s.impact[0] = 1000; s.frame(); expect(s.singing() == 0, "轻碰不笑");
      s.knead[0] = 1; s.grab[0] = 1; s.frame(); expect(s.singing() == 1, "用力捏自动笑"); }

    printf("== 六个球同时被撞\n");
    { Stage s; for (int i = 0; i < 6; i++) s.add(); for (int i = 0; i < 6; i++) s.impact[i] = 4000;
      s.frame(); expect(s.singing() == 1, "同一帧只有一个先开口");
      int second = -1, most = 0; for (int f = 1; f < 90; f++) { s.frame(); most = std::max(most, s.singing()); if (second < 0 && s.singing() == 2) second = f; }
      printf("  第二个在 %.0f 毫秒后开口\n", second * 1000 / 60.0);
      expect(most == cfg::MAX_VOICES, "最多两个同时出声");
      expect(second * 1.0f / 60 >= cfg::LAUGH_STAGGER - 0.001f && second < 30, "错开约 0.25 秒");
      int a = -1, b = -1; for (int i = 0; i < 6; i++) if (s.voices[i]->singing()) (a < 0 ? a : b) = s.clip(i);
      expect(a >= 0 && b >= 0 && a != b, "两个球放的不是同一段");
      s.run(20); expect(s.singing() == 0, "没轮到的过期作废，不会事后补笑"); }

    printf("== 手里抓着的优先\n");
    { Stage s; for (int i = 0; i < 3; i++) s.add();
      s.impact[0] = 4000; s.frame(); s.run(0.4f); s.impact[1] = 4000; s.frame(); s.run(0.4f); expect(s.singing() == 2, "两个名额已占满");
      s.impact[2] = 4000; s.frame(); s.run(1); expect(!s.voices[2]->singing(), "没抓着的第三个排不上");
      s.grab[2] = 1; s.knead[2] = 1; s.frame();
      expect(s.voices[2]->singing(), "抓着的同一帧就出声");
      expect(!s.voices[0]->singing() && s.voices[1]->singing(), "让位的是最早开口的那个");
      expect(s.voices[0]->isPlaying(), "让位时是淡出，不是掐断");
      s.run(0.2f); expect(!s.voices[0]->isPlaying() && s.singing() == 2, "0.2 秒内淡出完");
      s.knead[2] = 0; s.grab[2] = 0; s.run(30);
      s.impact[0] = 4000; s.frame(); expect(s.voices[0]->singing(), "淡出过的球以后还能正常笑"); }

    printf("== 完整版同一时间只放一份\n");
    { Stage s; s.add(); s.add(); s.impact[0] = 4000; s.frame(); s.run(0.5f); s.impact[1] = 4000; s.frame(); s.run(0.5f);
      s.impact[0] = 4000; s.impact[1] = 4000; s.frame(); expect((s.clip(0) == 3) + (s.clip(1) == 3) == 1, "两个一起又撞上，只有一个换完整版"); }

    printf("== 关掉正在笑的球\n");
    { Stage s; s.add(); s.add(); s.impact[0] = 4000; s.frame(); s.run(0.3f); s.remove(0);
      expect(s.farewells.size() == 1 && s.farewells[0]->isPlaying(), "声音留下来淡出");
      s.run(0.25f); expect(s.farewells.empty(), "淡出完释放"); }

    printf("== 笑声传染\n");
    {
        int trials = 400, caught = 0; float lo = 9, hi = 0; int chain = 0, farCaught = 0;
        for (int k = 0; k < trials; k++) {
            Stage s; srand(k * 7 + 1); s.add(0); s.add(200); s.add(420); s.add(3000);  // 1 离 0 近，2 只离 1 近，3 很远
            s.impact[0] = 3500; s.frame();
            float when = -1; for (int f = 1; f < 100; f++) { s.frame(); if (when < 0 && s.voices[1]->singing()) when = f / 60.0f; chain += s.voices[2]->singing(); farCaught += s.voices[3]->singing(); }
            if (when >= 0) { caught++; lo = std::min(lo, when); hi = std::max(hi, when); }
        }
        printf("  附近的球 %d 次里跟着笑 %d 次 (%.0f%%)，过 %.2f~%.2f 秒；隔一层的跟笑帧 %d，远处的 %d\n", trials, caught, 100.0 * caught / trials, lo, hi, chain, farCaught);
        expect(caught > trials * 0.5 && caught < trials * 0.7, "大约六成会传染");
        expect(lo >= cfg::CATCH_DELAY_MIN - 0.02f && hi <= cfg::CATCH_DELAY_MAX + 0.3f, "过半秒到一秒多才跟着笑");
        expect(chain == 0 && farCaught == 0, "跟着笑的不再往下传，远处的不受影响");
    }
    {
        int again = 0, first = 0;
        for (int k = 0; k < 200; k++) {
            Stage s; srand(k * 13 + 5); s.add(0); s.add(200);
            s.impact[0] = 3500; s.frame(); s.run(2); if (!s.voices[1]->singing()) continue; first++;
            s.voices[1]->fadeOut(); s.voices[0]->fadeOut(); s.run(0.5f); s.impact[0] = 3500; s.frame(); s.run(2); again += s.voices[1]->singing();
        }
        printf("  刚被传染过的球马上又遇到别人笑：%d/%d 次跟着笑\n", again, first);
        expect(first > 60 && again == 0, "冷却时间内不会再被传染");
    }
    {
        Stage s; s.add(0); s.add(100); s.add(200); s.add(300); s.add(400); int most = 0; srand(9);
        for (int f = 0; f < 3600; f++) { if (f % 240 == 0) s.impact[f / 240 % 5] = 4000; s.frame(); most = std::max(most, s.singing()); }
        expect(most <= cfg::MAX_VOICES, "传染也守同时出声上限");
    }
    printf("== 限幅\n");
    { std::vector<float> loud(2000); Stage s; for (int i = 0; i < 1000; i++) loud[2 * i] = loud[2 * i + 1] = 3.0f * sinf(i * 0.1f);
      AudioEngine::limit(&s.audio, loud.data(), 1000); float p = 0; for (float x : loud) p = std::max(p, std::fabs(x));
      expect(p <= cfg::PEAK_LIMIT + 1e-5f, "3 倍超载压到上限以内");
      ma_engine_set_volume(s.audio.get(), 6.0f); s.add(); s.add(); s.impact[0] = 4000; s.frame(); s.run(0.4f); s.impact[1] = 4000; s.run(4);
      printf("  放大 6 倍混两路，输出峰值 %.3f\n", s.peak); expect(s.peak <= cfg::PEAK_LIMIT + 1e-5f && s.peak > 0.9f, "引擎输出经过限幅"); }

    printf("== 随机乱来 30 分钟（球随时增减）\n");
    { Stage s; std::mt19937 rng(5); std::uniform_real_distribution<float> u(0, 1);
      s.add(600); long frames = 60 * 60 * 30; int most = 0, dupFrames = 0, fullTwice = 0, grabbedDenied = 0, held = -1, silentRun = 0, gaps = 0;
      for (long f = 0; f < frames; f++) {
          if (u(rng) < 0.004f && (int)s.voices.size() < 12) s.add(1200 * u(rng));
          if (u(rng) < 0.003f && s.voices.size() > 1) { s.remove(rng() % s.voices.size()); held = -1; for (auto& g : s.grab) g = 0; for (auto& k : s.knead) k = 0; }
          if (u(rng) < 0.01f) { for (auto& g : s.grab) g = 0; for (auto& k : s.knead) k = 0; held = u(rng) < 0.6f ? int(rng() % s.voices.size()) : -1; if (held >= 0) s.grab[held] = 1; }
          if (held >= 0) s.knead[held] = u(rng) < 0.5f;
          for (size_t i = 0; i < s.voices.size(); i++) if (u(rng) < 0.02f) s.impact[i] = 2000 + 3000 * u(rng);
          s.frame();
          const int n = s.singing(); most = std::max(most, n);
          int used[LaughPlayer::CLIPS] = {}; for (size_t i = 0; i < s.voices.size(); i++) if (s.clip((int)i) >= 0) used[s.clip((int)i)]++;
          dupFrames += used[0] > 1 || used[1] > 1 || used[2] > 1; fullTwice += used[3] > 1;
          // 一段正好在这一帧放完时，下一帧才续上；连续两帧没声才算被拒
          if (held >= 0 && s.knead[held] && !s.voices[held]->singing()) { silentRun++; gaps += silentRun == 1; grabbedDenied += silentRun >= 2; } else silentRun = 0;
      }
      printf("  同时出声最多 %d 个 | 同段重复 %d 帧 | 两份完整版 %d 帧 | 抓着捏：段尾空一帧 %d 次，连续没声 %d 帧 | 输出峰值 %.3f\n", most, dupFrames, fullTwice, gaps, grabbedDenied, s.peak);
      expect(most <= cfg::MAX_VOICES && dupFrames == 0 && fullTwice == 0 && grabbedDenied == 0 && s.peak <= cfg::PEAK_LIMIT + 1e-5f, "规矩一直成立"); }
    printf("失败 %d 项\n", fails);
    return fails;
}
