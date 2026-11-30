// 锚点测试 T1~T6 + 防御 + 回跳回归（L1 修复验证）
// 编译: g++ -std=c++17 -Wall -Wextra -Werror -Iinc test/test_twist_shaper.cpp src/twist_shaper.cpp -o /tmp/tal && /tmp/tal
#include <command/twist_shaper/twist_shaper.hpp>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

// 命名空间（2026-09-17）：全仓类型收进 lunokhod::（规则见 AGENTS.md §3）
using namespace lunokhod::twist_shaper;


static int fails = 0;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } } while (0)
static bool close(float a, float b) { return (a - b < 1e-5f) && (b - a < 1e-5f); }

static void test_t1_ramp_up() {
    // 0 → 0.5, acc=1, dt=0.1 → 0.1/0.2/0.3/0.4/0.5
    TwistShaper shaper(1.0f, 1.0f, 1.0f);
    float expect = 0.0f;
    for (int i = 0; i < 4; ++i) {            // 前 4 帧：0.1/0.2/0.3/0.4 饱和
        auto r = shaper.shape({0.5f, 0.0f, 0.0f}, 0.1f);
        expect += 0.1f;
        CHECK(close(r.out_.vx_, expect));
        CHECK(r.is_vx_lim_);
    }
    auto r5 = shaper.shape({0.5f, 0.0f, 0.0f}, 0.1f);   // 第 5 帧：0.5 到达（区间含端点）
    CHECK(close(r5.out_.vx_, 0.5f));
    CHECK(!r5.is_vx_lim_);                    // 到达后不再饱和
}

static void test_t2_ramp_down() {
    // 先到 0.5，再 cmd=0 → 0.4/0.3/0.2/0.1/0
    TwistShaper shaper(1.0f, 1.0f, 1.0f);
    for (int i = 0; i < 5; ++i) shaper.shape({0.5f, 0.0f, 0.0f}, 0.1f);
    float expect = 0.5f;
    for (int i = 0; i < 5; ++i) {
        auto r = shaper.shape({0.0f, 0.0f, 0.0f}, 0.1f);
        expect -= 0.1f;
        CHECK(close(r.out_.vx_, expect));
    }
    auto r = shaper.shape({0.0f, 0.0f, 0.0f}, 0.1f);
    CHECK(close(r.out_.vx_, 0.0f));          // 保持 0
}

static void test_t3_reverse() {
    // 方向反转：0.3 → -0.3 → 0.3/0.2/0.1/0/-0.1/-0.2/-0.3（过零平滑）
    TwistShaper shaper(1.0f, 1.0f, 1.0f);
    for (int i = 0; i < 3; ++i) shaper.shape({0.3f, 0.0f, 0.0f}, 0.1f);
    float expect = 0.3f;
    for (int i = 0; i < 6; ++i) {
        auto r = shaper.shape({-0.3f, 0.0f, 0.0f}, 0.1f);
        expect -= 0.1f;
        CHECK(close(r.out_.vx_, expect));
    }
}

static void test_t4_follow() {
    // 未饱和跟踪：0.1 → 0.15（变化 0.05 < max_step 0.1）→ 一步到位
    TwistShaper shaper(1.0f, 1.0f, 1.0f);
    auto r1 = shaper.shape({0.1f, 0.0f, 0.0f}, 0.1f);
    CHECK(close(r1.out_.vx_, 0.1f));
    auto r2 = shaper.shape({0.15f, 0.0f, 0.0f}, 0.1f);
    CHECK(close(r2.out_.vx_, 0.15f));
    CHECK(!r2.is_vx_lim_);
}

static void test_t5_channel_iso() {
    // 上报：先稳定 vy/wz，再只让 vx 跳变 → vx 饱和、vy/wz 不动（vy 不变，矢量限幅退化为单轴）
    TwistShaper shaper(1.0f, 1.0f, 1.0f);
    for (int i = 0; i < 5; ++i) shaper.shape({0.0f, 0.3f, 0.2f}, 0.1f);  // vy/wz 稳定
    auto r = shaper.shape({0.5f, 0.3f, 0.2f}, 0.1f);
    CHECK(close(r.out_.vx_, 0.1f));          // vx 被限：只走 0.1
    CHECK(close(r.out_.vy_, 0.3f));          // vy 不动
    CHECK(close(r.out_.wz_, 0.2f));          // wz 不动
    CHECK(r.is_vx_lim_ && !r.is_vy_lim_ && !r.is_wz_lim_);
}

static void test_t6_hold() {
    // 保持：目标不变 → 输出不变（稳态无漂）
    TwistShaper shaper(1.0f, 1.0f, 1.0f);
    shaper.shape({0.2f, 0.0f, 0.0f}, 0.1f);     // 0.1
    shaper.shape({0.2f, 0.0f, 0.0f}, 0.1f);     // 0.2
    auto r2 = shaper.shape({0.2f, 0.0f, 0.0f}, 0.1f);
    auto r3 = shaper.shape({0.2f, 0.0f, 0.0f}, 0.1f);
    CHECK(close(r2.out_.vx_, 0.2f) && close(r3.out_.vx_, 0.2f));
}

static void test_defense() {
    // 防御：dt<=0 直通 + 状态同步（L1 回归：下一帧不回跳）
    TwistShaper shaper(1.0f, 1.0f, 1.0f);
    for (int i = 0; i < 5; ++i) shaper.shape({0.5f, 0.0f, 0.0f}, 0.1f);  // 到 0.5
    auto bad = shaper.shape({0.3f, 0.0f, 0.0f}, 0.0f);                   // 非法 dt
    CHECK(close(bad.out_.vx_, 0.3f));        // 直通
    CHECK(!bad.is_vx_lim_);
    auto good = shaper.shape({0.3f, 0.0f, 0.0f}, 0.1f);                  // dt 恢复
    CHECK(close(good.out_.vx_, 0.3f));       // 不回跳
    CHECK(!good.is_vx_lim_);
}

static void test_reset() {
    // reset：清状态后从零重新爬坡（新加：覆盖 reset 路径）
    TwistShaper shaper(1.0f, 1.0f, 1.0f);
    for (int i = 0; i < 5; ++i) shaper.shape({0.5f, 0.0f, 0.0f}, 0.1f);  // 爬到 0.5
    shaper.reset();
    auto r = shaper.shape({0.5f, 0.0f, 0.0f}, 0.1f);
    CHECK(close(r.out_.vx_, 0.1f));          // 重新从 0 爬
    CHECK(r.is_vx_lim_);
    CHECK(!r.is_vy_lim_ && !r.is_wz_lim_);
}

// ============ Ramp migration: same bits as the previous inline ramp ============
// Independent oracle: the formula the component used before delegating to ctl::signal::ramp::Ramp.
static float oracle_ramp(float cmd, float prev, float acc, float dt, bool& is_lim) {
    const float max_step = acc * dt;
    const float lo = prev - max_step;
    const float hi = prev + max_step;
    is_lim = (cmd < lo) || (cmd > hi);
    if (cmd < lo) { return lo; }
    if (cmd > hi) { return hi; }
    return cmd;
}

static bool same_bits(float a, float b) { return std::memcmp(&a, &b, sizeof a) == 0; }

static void test_matches_inline_ramp_bits() {
    // Positive limits, varied dt (including invalid ones), boundary hits and non-finite commands.
    // With one translation axis held at zero the vector limit reduces to the scalar ramp, so the
    // moving axis and wz must keep the previous bits; this is the compatibility claim for diff drive.
    const float acc[3] = {1.0f, 0.37f, 2.5f};
    int mismatches = 0;
    for (int moving = 0; moving < 2; ++moving) {
        TwistShaper shaper(acc[0], acc[1], acc[2]);
        float prev[3] = {0.0f, 0.0f, 0.0f};
        uint32_t seed = 12345u + static_cast<uint32_t>(moving);
        auto next = [&seed]() { seed = seed * 1664525u + 1013904223u; return seed; };
        for (int i = 0; i < 20000; ++i) {
            float cmd[3] = {0.0f, 0.0f, 0.0f};
            for (int k = 0; k < 3; ++k) {
                if (k < 2 && k != moving) { continue; }
                const uint32_t pick = next() % 16u;
                if (pick == 0u) { cmd[k] = prev[k] + acc[k] * 0.01f; }        // exactly on the bound
                else if (pick == 1u) { cmd[k] = INFINITY; }
                else if (pick == 2u) { cmd[k] = -INFINITY; }
                else if (pick == 3u) { cmd[k] = NAN; }
                else { cmd[k] = (static_cast<float>(next() % 20001u) - 10000.0f) * 1e-4f; }
            }
            const uint32_t dt_pick = next() % 32u;
            const float dt = dt_pick == 0u ? 0.0f : (dt_pick == 1u ? -0.01f : 0.01f);
            const auto r = shaper.shape({cmd[0], cmd[1], cmd[2]}, dt);
            const float out[3] = {r.out_.vx_, r.out_.vy_, r.out_.wz_};
            const bool flags[3] = {r.is_vx_lim_, r.is_vy_lim_, r.is_wz_lim_};
            for (int k = 0; k < 3; ++k) {
                bool expect_lim = false;
                float expect = cmd[k];
                if (dt > 0.0f) { expect = oracle_ramp(cmd[k], prev[k], acc[k], dt, expect_lim); }
                if (!same_bits(out[k], expect) || flags[k] != expect_lim) { ++mismatches; }
                prev[k] = expect;
            }
        }
    }
    CHECK(mismatches == 0);
}

// ============ Translation is limited as one vector ============
static float length(float x, float y) { return std::sqrt(x * x + y * y); }

static void test_translation_keeps_direction() {
    // From rest towards (0.3, 0.4) with acc 1 and dt 0.1: each tick moves 0.1 along (0.6, 0.8).
    // The old per-axis limit would have moved (0.1, 0.1), a 0.141 step in a different direction.
    TwistShaper shaper(1.0f, 1.0f, 1.0f);
    for (int i = 1; i <= 4; ++i) {
        const auto r = shaper.shape({0.3f, 0.4f, 0.0f}, 0.1f);
        CHECK(close(r.out_.vx_, 0.06f * static_cast<float>(i)));
        CHECK(close(r.out_.vy_, 0.08f * static_cast<float>(i)));
        CHECK(r.is_vx_lim_ && r.is_vy_lim_ && !r.is_wz_lim_);
    }
    const auto last = shaper.shape({0.3f, 0.4f, 0.0f}, 0.1f);   // remaining 0.1 is exactly one step
    CHECK(close(last.out_.vx_, 0.3f) && close(last.out_.vy_, 0.4f));
}

static void test_translation_ellipse() {
    // Unequal limits: steps 0.1 and 0.05. The change keeps the request's direction (1, 1) and
    // lands on the ellipse (dx/0.1)^2 + (dy/0.05)^2 = 1, i.e. dx = dy = 1/sqrt(500).
    TwistShaper shaper(1.0f, 0.5f, 1.0f);
    const auto r = shaper.shape({1.0f, 1.0f, 0.0f}, 0.1f);
    const float expect = 1.0f / std::sqrt(500.0f);
    CHECK(close(r.out_.vx_, expect) && close(r.out_.vy_, expect));
    const float ex = r.out_.vx_ / 0.1f, ey = r.out_.vy_ / 0.05f;
    CHECK(close(ex * ex + ey * ey, 1.0f));
}

static void test_translation_frozen_axis() {
    // A zero limit freezes that axis, as ctlkit Ramp does, and leaves the other axis its full step.
    TwistShaper shaper(1.0f, 0.0f, 1.0f);
    const auto r = shaper.shape({0.5f, 0.5f, 0.0f}, 0.1f);
    CHECK(close(r.out_.vx_, 0.1f) && r.out_.vy_ == 0.0f);
    CHECK(r.is_vx_lim_ && r.is_vy_lim_);
}

static void test_translation_non_finite() {
    // NaN on one axis passes through without releasing the other axis from its limit.
    TwistShaper shaper(1.0f, 1.0f, 1.0f);
    const auto bad = shaper.shape({1.0f, NAN, 0.0f}, 0.1f);
    CHECK(close(bad.out_.vx_, 0.1f) && bad.is_vx_lim_);
    CHECK(std::isnan(bad.out_.vy_) && !bad.is_vy_lim_);
    const auto good = shaper.shape({1.0f, 0.0f, 0.0f}, 0.1f);    // the NaN state is not kept
    CHECK(close(good.out_.vx_, 0.2f) && good.out_.vy_ == 0.0f);

    // An infinite request keeps only its direction: a full step along it, none across it.
    TwistShaper axis(1.0f, 1.0f, 1.0f);
    const auto inf = axis.shape({INFINITY, 0.3f, 0.0f}, 0.1f);
    CHECK(close(inf.out_.vx_, 0.1f) && inf.out_.vy_ == 0.0f && inf.is_vy_lim_);
    TwistShaper diagonal(1.0f, 1.0f, 1.0f);
    const auto both = diagonal.shape({INFINITY, -INFINITY, 0.0f}, 0.1f);
    CHECK(close(length(both.out_.vx_, both.out_.vy_), 0.1f) && close(both.out_.vx_, -both.out_.vy_));
}

static void test_wz_independent_of_translation() {
    TwistShaper shaper(1.0f, 1.0f, 2.0f);
    const auto r = shaper.shape({0.3f, 0.4f, 10.0f}, 0.1f);
    CHECK(close(length(r.out_.vx_, r.out_.vy_), 0.1f));
    CHECK(close(r.out_.wz_, 0.2f) && r.is_wz_lim_);
}

static void test_unfiltered_recovers_after_nan() {
    // As before migration: a NaN command passes through and the next finite command is not poisoned.
    TwistShaper shaper(1.0f, 1.0f, 1.0f);
    const auto bad = shaper.shape({NAN, 0.0f, 0.0f}, 0.1f);
    CHECK(std::isnan(bad.out_.vx_) && !bad.is_vx_lim_);
    const auto good = shaper.shape({0.05f, 0.0f, 0.0f}, 0.1f);
    CHECK(close(good.out_.vx_, 0.05f));
}

// ============ Optional two-stage smoothing after the rate limit ============
static void test_filter_follows_ramp() {
    // dt = Tf gives alpha = 0.5; expectations recompute two first-order stages over the ramp output.
    const float dt = 0.1f;
    TwistShaper shaper(1.0f, 1.0f, 1.0f, 0.1f);
    float ramp = 0.0f, first = 0.0f, second = 0.0f, last = 0.0f;
    bool monotonic = true, bounded = true, within_rate = true;
    for (int i = 0; i < 60; ++i) {
        const auto r = shaper.shape({0.5f, 0.0f, 0.0f}, dt);
        ramp = ramp + 0.1f < 0.5f ? ramp + 0.1f : 0.5f;
        first = 0.5f * ramp + 0.5f * first;
        second = 0.5f * first + 0.5f * second;
        CHECK(close(r.out_.vx_, second));
        CHECK(r.is_vx_lim_ == (i < 4));                 // flags describe the rate limit stage
        monotonic = monotonic && r.out_.vx_ >= last;
        bounded = bounded && r.out_.vx_ <= 0.5f;        // no overshoot
        within_rate = within_rate && r.out_.vx_ - last <= 1.0f * dt + 1e-6f;  // never faster than acc
        last = r.out_.vx_;
    }
    CHECK(monotonic && bounded && within_rate);
    CHECK(close(last, 0.5f));
}

static void test_set_state_is_bumpless() {
    // Injected state continues without a jump in every stage, filtered or not.
    const float time_constants[2] = {0.0f, 0.05f};
    for (float tf : time_constants) {
        TwistShaper shaper(1.0f, 1.0f, 1.0f, tf);
        shaper.set_state({0.4f, -0.2f, 0.3f});
        const auto hold = shaper.shape({0.4f, -0.2f, 0.3f}, 0.1f);
        CHECK(same_bits(hold.out_.vx_, 0.4f) && same_bits(hold.out_.vy_, -0.2f)
              && same_bits(hold.out_.wz_, 0.3f));
        CHECK(!hold.is_vx_lim_ && !hold.is_vy_lim_ && !hold.is_wz_lim_);
        const auto rise = shaper.shape({1.0f, -0.2f, 0.3f}, 0.1f);
        CHECK(rise.is_vx_lim_ && rise.out_.vx_ > 0.4f && rise.out_.vx_ <= 0.5f + 1e-6f);
    }
}

static void test_reset_clears_filter() {
    // After reset the first sample restarts from zero in both stages: 0.1 -> 0.05 -> 0.025.
    TwistShaper shaper(1.0f, 1.0f, 1.0f, 0.1f);
    for (int i = 0; i < 30; ++i) shaper.shape({0.5f, 0.0f, 0.0f}, 0.1f);
    shaper.reset();
    const auto r = shaper.shape({0.5f, 0.0f, 0.0f}, 0.1f);
    CHECK(close(r.out_.vx_, 0.025f));
}

static void test_invalid_dt_syncs_filter() {
    // Invalid dt still passes the command through and syncs the filter, so the next tick does not jump back.
    TwistShaper shaper(1.0f, 1.0f, 1.0f, 0.1f);
    for (int i = 0; i < 30; ++i) shaper.shape({0.5f, 0.0f, 0.0f}, 0.1f);
    const auto bad = shaper.shape({0.3f, 0.0f, 0.0f}, 0.0f);
    CHECK(same_bits(bad.out_.vx_, 0.3f) && !bad.is_vx_lim_);
    const auto good = shaper.shape({0.3f, 0.0f, 0.0f}, 0.1f);
    CHECK(same_bits(good.out_.vx_, 0.3f) && !good.is_vx_lim_);
}

int main() {
    test_t1_ramp_up();
    test_t2_ramp_down();
    test_t3_reverse();
    test_t4_follow();
    test_t5_channel_iso();
    test_t6_hold();
    test_defense();
    test_reset();
    test_matches_inline_ramp_bits();
    test_translation_keeps_direction();
    test_translation_ellipse();
    test_translation_frozen_axis();
    test_translation_non_finite();
    test_wz_independent_of_translation();
    test_unfiltered_recovers_after_nan();
    test_filter_follows_ramp();
    test_set_state_is_bumpless();
    test_reset_clears_filter();
    test_invalid_dt_syncs_filter();
    if (fails == 0) printf("ALL PASS ✅\n");
    else printf("%d FAILS ❌\n", fails);
    return fails == 0 ? 0 : 1;
}
