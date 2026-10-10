// test_wheel.cpp —— 五组件锚点测试 + VelocityAxisController 集成测试
// 锚点原则：测行为不测数值实现（数值锚点全部来自手算/legacy 参考）
#include <signal/lpf/core/lpf.hpp>
#include <signal/ramp/core/ramp.hpp>
#include <planning/smooth_planner/core/smooth_planner.hpp>
#include <pid/solver/pid_solver.hpp>
#include <actuator/axis/velocity/velocity_axis_controller.hpp>

#include <cstdio>
#include <cmath>
#include <initializer_list>
#include <limits>

// 命名空间（2026-09-17）：全仓类型收进 lunokhod::（规则见 AGENTS.md §3）
using namespace lunokhod::actuator::velocity;
using namespace lunokhod;



static int g_fails = 0;
static bool close(float a, float b, float tol = 1e-3f) { return std::fabs(a - b) <= tol; }
#define CHECK(x) do { if (!(x)) { printf("FAIL %d: %s\n", __LINE__, #x); ++g_fails; } } while(0)

// ============ 1. LPF：alpha = dt/(Tf+dt) = 1/3（Tf=0.02, dt=0.01）============
static void test_lpf() {
    ctl::signal::lpf::LPF lpf(0.02f);
    CHECK(close(lpf.calc(1.0f, 0.01f), 0.333333f));   // 帧1: 1/3
    CHECK(close(lpf.calc(1.0f, 0.01f), 0.555556f));   // 帧2: 1/3 + 2/3·(1/3)
    CHECK(close(lpf.calc(1.0f, 0.01f), 0.703704f));   // 帧3: 1/3 + 2/3·(5/9)
    lpf.reset();
    CHECK(close(lpf.calc(1.0f, 0.01f), 0.333333f));   // reset 后重新从 0 滤波
}

// ============ 2. Ramp：max_rate=1500, dt=0.02 → step=30 ============
static void test_ramp() {
    ctl::signal::ramp::Ramp ramp(1500.0f);
    float out = 0.0f;
    for (int i = 0; i < 33; ++i) out = ramp.calc(1000.0f, 0.02f);
    CHECK(close(out, 990.0f));                        // 帧33: 33×30 = 990
    out = ramp.calc(1000.0f, 0.02f);
    CHECK(close(out, 1000.0f));                       // 帧34: 爬满（0.68s，锚点）
    CHECK(close(ramp.calc(1000.0f, 0.02f), 1000.0f)); // 端点直通：目标不变输出不变
    ramp.reset();
    CHECK(close(ramp.calc(500.0f, 0.02f), 30.0f));    // reset 后重新从 0 爬（每帧最多 30）
}

// ============ 3. SmoothPlanner：Ramp + 两级 LPF，200 帧收敛 1000 无超调 ============
static void test_smooth_planner() {
    ctl::planning::smooth_planner::SmoothPlanner sp(1500.0f, 0.02f);
    float out = 0.0f, max_out = 0.0f;
    for (int i = 0; i < 200; ++i) {
        out = sp.calc(1000.0f, 0.01f);
        if (out > max_out) max_out = out;
    }
    CHECK(close(out, 1000.0f, 1e-1f));   // 200 帧（2s）内收敛
    CHECK(max_out <= 1000.0f + 1e-1f);   // 无超调（S 曲线平滑性）
    sp.reset();
    // reset 后重新爬：ramp 15/帧 → LPF1 (1/3)·15=5 → LPF2 (1/3)·5=1.67（两级滤波衰减）
    CHECK(close(sp.calc(1000.0f, 0.01f), 1.6667f, 1e-2f));
}

// ============ 4. PID：8 项行为锚点 ============
static void test_pid() {
    // 4.1 纯 P：kp=1 → out = error
    const ctl::pid::Config c = ctl::pid::Config{}.kp(1.0f).out_range(1e6f);
    ctl::pid::PID p(c);
    CHECK(close(p.calc(100.0f, 0.0f, 0.01f), 100.0f));

    // 4.2 对称钳位：limit_out=50 → 100 钳到 50
    const ctl::pid::Config c2 = ctl::pid::Config{}.kp(1.0f).out_range(50.0f);
    ctl::pid::PID p2(c2);
    CHECK(close(p2.calc(100.0f, 0.0f, 0.01f), 50.0f));

    // 4.3 梯形积分：error 恒定 10, ki=1, dt=0.01
    //     帧1: 0 + 1·0.01·0.5·(10+0)  = 0.05
    //     帧2: 0.05 + 1·0.01·0.5·(10+10) = 0.15
    //     帧3: 0.15 + 0.1 = 0.25
    const ctl::pid::Config c3 = ctl::pid::Config{}.ki(1.0f).out_range(1e6f).i_range(1e6f);
    ctl::pid::PID p3(c3);
    CHECK(close(p3.calc(10.0f, 0.0f, 0.01f), 0.05f));
    CHECK(close(p3.calc(10.0f, 0.0f, 0.01f), 0.15f));
    CHECK(close(p3.calc(10.0f, 0.0f, 0.01f), 0.25f));

    // 4.4 积分分离：thresh=5, |error|=10 > 5 → 积分冻结
    const ctl::pid::Config c4 = ctl::pid::Config{}.ki(1.0f).thresh_i_sep(5.0f).out_range(1e6f).i_range(1e6f);
    ctl::pid::PID p4(c4);
    CHECK(close(p4.calc(10.0f, 0.0f, 0.01f), 0.0f));
    CHECK(close(p4.calc(10.0f, 0.0f, 0.01f), 0.0f));   // 一直冻结

    // 4.5 微分先行：目标突变但 measure 未动 → D=0（无微分冲击）
    const ctl::pid::Config c5 = ctl::pid::Config{}.kd(1.0f).out_range(1e6f);
    ctl::pid::PID p5(c5);
    CHECK(close(p5.calc(0.0f, 0.0f, 0.01f), 0.0f));   // 首拍 error=0 → 输出 0（建立 measure_prev_）
    CHECK(close(p5.calc(100.0f, 0.0f, 0.01f), 0.0f));

    // 4.6 输出斜坡开关：max_rate=0 → 直通
    const ctl::pid::Config c6 = ctl::pid::Config{}.kp(1.0f).max_rate_out(0.0f).out_range(1e6f);
    ctl::pid::PID p6(c6);
    CHECK(close(p6.calc(100.0f, 0.0f, 0.01f), 100.0f));

    // 4.7 输出斜坡：1000/s × 0.01 = 10/帧
    const ctl::pid::Config c7 = ctl::pid::Config{}.kp(1.0f).max_rate_out(1000.0f).out_range(1e6f);
    ctl::pid::PID p7(c7);
    CHECK(close(p7.calc(100.0f, 0.0f, 0.01f), 10.0f));
    CHECK(close(p7.calc(100.0f, 0.0f, 0.01f), 20.0f));

    // 4.8 reset：积分清零，重新从 0.05 爬
    ctl::pid::PID p8(c3);
    CHECK(close(p8.calc(10.0f, 0.0f, 0.01f), 0.05f));   // 预热两拍：同 4.3 算例 0.05 → 0.15
    CHECK(close(p8.calc(10.0f, 0.0f, 0.01f), 0.15f));
    p8.reset();
    CHECK(close(p8.calc(10.0f, 0.0f, 0.01f), 0.05f));
}

// ============ 5. VelocityAxisController：回调 + 组合链路 ============
static float g_measured = 0.0f;
static int16_t g_pwm_out = 0;
static int g_pwm_calls = 0;
static float fake_measure(uint8_t id, float dt) { (void)id; (void)dt; return g_measured; }
static void fake_set_pwm(uint8_t id, int16_t pwm) { (void)id; g_pwm_out = pwm; ++g_pwm_calls; }

static void test_wheel() {
    // 轮速环出厂配置（legacy 实测值）
    const ctl::pid::Config cfg = ctl::pid::Config{}
            .kp(3.0f).ki(1.0f).kd(0.0f)
            .out_range(3600.0f).i_range(1200.0f)
            .thresh_i_sep(20.0f).max_rate_out(10000.0f).d_filter_Tf(0.005f);

    SmoothPlannerConfig pc;             // 默认 1500/0.02
    VelocityAxisController w(0, pc, cfg, fake_measure, fake_set_pwm);

    // 5.1 初始：未输出、速度为 0
    CHECK(g_pwm_calls == 0);
    CHECK(w.get_speed() == 0.0f);

    // 5.2 set_cmd(1000) → 100 帧：PWM 爬坡输出（S 曲线 + PID 生效）
    w.set_cmd(1000.0f);
    float prev = -1.0f; bool ramped = false;
    for (int i = 0; i < 100; ++i) {
        w.update(0.01f);
        if (g_pwm_calls > 1 && g_pwm_out > prev) ramped = true;
        prev = g_pwm_out;
    }
    CHECK(g_pwm_calls == 100);
    CHECK(g_pwm_out > 0);
    CHECK(ramped);
    CHECK(w.effort() == g_pwm_out);          // 最近一次算出的 effort = 回调收到的值（外部观察者）

    // 5.3 测速透传：回调返回值 → get_speed()
    g_measured = 500.0f;
    w.update(0.01f);
    CHECK(w.get_speed() == 500.0f);

    // 5.4 stop：立即置 0；测速归零后再 update 输出保持 0
    w.stop();
    CHECK(g_pwm_out == 0);
    CHECK(w.effort() == 0);                  // stop() 之后归零
    CHECK(g_pwm_calls == 102);               // 101（上面那次 5.3 的 update）+ 1（stop 写 0）
    g_measured = 0.0f;
    w.update(0.01f);
    CHECK(g_pwm_out == 0);

    // 5.5 空回调保护：nullptr 不崩
    VelocityAxisController w2(1, pc, cfg, nullptr, nullptr);
    w2.set_cmd(100.0f);
    w2.update(0.01f);
    w2.stop();
    CHECK(w2.effort() == 0);                 // 空回调：不崩，且 stop 后仍是 0
}

static void test_brake_request_ownership() {
    // A transparent planner and pure P controller give output = command - measure.
    const SmoothPlannerConfig planner{1000.0f, 0.0f};
    const auto proportional = ctl::pid::Config{}.kp(1.0f).out_range(1000.0f);
    g_measured = 0.0f;
    VelocityAxisController wheel(0, planner, proportional, fake_measure, fake_set_pwm);
    CHECK(!wheel.has_brake_request());

    wheel.set_cmd(5.0f);
    CHECK(wheel.brake(ImmediateBrakeRequest{}) == BrakeRequestStatus::limit_effort_non_positive);
    CHECK(!wheel.has_brake_request());
    wheel.update(0.01f);
    CHECK(wheel.effort() == 5);

    const int calls_before_request = g_pwm_calls;
    CHECK(wheel.brake(ImmediateBrakeRequest{100.0f}) == BrakeRequestStatus::valid);
    CHECK(wheel.has_brake_request());
    CHECK(g_pwm_calls == calls_before_request);
    CHECK(wheel.effort() == 5);
    CHECK(wheel.brake(ImmediateBrakeRequest{std::numeric_limits<float>::quiet_NaN()})
          == BrakeRequestStatus::limit_effort_non_finite);
    CHECK(wheel.has_brake_request());
    CHECK(g_pwm_calls == calls_before_request);

    wheel.set_cmd(8.0f);
    wheel.update(0.01f);
    CHECK(wheel.effort() == 0);
    wheel.stop();
    CHECK(wheel.has_brake_request());

    const int calls_before_release = g_pwm_calls;
    wheel.release_brake();
    CHECK(!wheel.has_brake_request());
    CHECK(g_pwm_calls == calls_before_release);
    wheel.update(0.01f);
    CHECK(wheel.effort() == 0);

    wheel.set_cmd(7.0f);
    wheel.release_brake();
    wheel.update(0.01f);
    CHECK(wheel.effort() == 7);

    // Trapezoidal integration with e=-20000 and dt=.01: -100, -300, -500.
    // Repeating, updating or rejecting a request must not reset this history.
    const auto integral = ctl::pid::Config{}.ki(1.0f).out_range(1000.0f);
    g_measured = 20000.0f;
    VelocityAxisController integrating(1, planner, integral, fake_measure, fake_set_pwm);
    CHECK(integrating.brake(ImmediateBrakeRequest{1000.0f}) == BrakeRequestStatus::valid);
    integrating.update(0.01f);
    CHECK(close(static_cast<float>(integrating.effort()), -100.0f, 1.0f));
    CHECK(integrating.brake(ImmediateBrakeRequest{1000.0f}) == BrakeRequestStatus::valid);
    integrating.update(0.01f);
    CHECK(close(static_cast<float>(integrating.effort()), -300.0f, 1.0f));
    CHECK(integrating.brake(ImmediateBrakeRequest{900.0f}) == BrakeRequestStatus::valid);
    integrating.update(0.01f);
    CHECK(close(static_cast<float>(integrating.effort()), -500.0f, 1.0f));
    CHECK(integrating.brake(ImmediateBrakeRequest{0.0f})
          == BrakeRequestStatus::limit_effort_non_positive);
    integrating.update(0.01f);
    CHECK(close(static_cast<float>(integrating.effort()), -700.0f, 1.0f));
    CHECK(integrating.has_brake_request());
    integrating.release_brake();
    integrating.update(0.01f);
    CHECK(close(static_cast<float>(integrating.effort()), -100.0f, 1.0f));
    g_measured = 0.0f;
    // These anchors exercise request ownership; execution has separate tests.
}

static void test_immediate_brake_execution() {
    CHECK(UpdateReport{}.status_ == UpdateStatus::not_updated);
    const SmoothPlannerConfig planner{1000.0f, 0.0f};
    const auto proportional = ctl::pid::Config{}.kp(2.0f).out_range(100000.0f);
    g_measured = 0.0f;
    VelocityAxisController wheel(0, planner, proportional, fake_measure, fake_set_pwm);
    wheel.set_cmd(5.0f);
    auto report = wheel.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed);
    CHECK(!report.braking_ && report.output_callback_called_);
    CHECK(report.pid_status_.has_value());
    CHECK(wheel.effort() == 10);

    CHECK(wheel.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
    // Pure P: effort = 2 * (zero reference - measured speed).
    g_measured = 10.0f;
    report = wheel.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed && report.braking_);
    CHECK(report.output_callback_called_ && !report.brake_effort_limited_);
    CHECK(wheel.effort() == -20);
    g_measured = -10.0f;
    report = wheel.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed && wheel.effort() == 20);

    g_measured = 100.0f;
    report = wheel.update(0.01f);
    CHECK(report.brake_effort_limited_ && wheel.effort() == -30);
    g_measured = -100.0f;
    report = wheel.update(0.01f);
    CHECK(report.brake_effort_limited_ && wheel.effort() == 30);
    g_measured = 15.0f;
    report = wheel.update(0.01f);
    CHECK(!report.brake_effort_limited_ && wheel.effort() == -30);

    // A finite PID result may be constrained before integer conversion.
    g_measured = 20000.0f;
    report = wheel.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed);
    CHECK(report.brake_effort_limited_ && wheel.effort() == -30);

    wheel.set_cmd(100.0f);
    g_measured = 0.0f;
    report = wheel.update(0.01f);
    CHECK(report.braking_ && wheel.effort() == 0);
    wheel.release_brake();
    report = wheel.update(0.01f);
    CHECK(!report.braking_ && wheel.effort() == 0);

    // The brake branch does not consume planner configuration.
    VelocityAxisController bypass(1, {-1.0f, 0.0f}, proportional, fake_measure, fake_set_pwm);
    CHECK(bypass.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
    g_measured = 10.0f;
    report = bypass.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed && bypass.effort() == -20);
    bypass.release_brake();
    report = bypass.update(0.01f);
    CHECK(report.status_ == UpdateStatus::planning_failed);
    CHECK(report.planning_error_ == ctl::signal::SignalError::invalid_configuration);

    // PID and request saturation describe two distinct constraints.
    const auto limited_pid = ctl::pid::Config{}.kp(2.0f).out_range(10.0f);
    VelocityAxisController saturated(2, planner, limited_pid, fake_measure, fake_set_pwm);
    CHECK(saturated.brake(ImmediateBrakeRequest{5.0f}) == BrakeRequestStatus::valid);
    report = saturated.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed && saturated.effort() == -5);
    CHECK(report.pid_status_ && report.pid_status_->out_saturated_);
    CHECK(report.brake_effort_limited_);

    // Fractional effort bounds remain valid; integer conversion truncates.
    CHECK(saturated.brake(ImmediateBrakeRequest{0.5f}) == BrakeRequestStatus::valid);
    report = saturated.update(0.01f);
    CHECK(report.brake_effort_limited_ && saturated.effort() == 0);
    g_measured = 0.0f;
}

static void test_wheel_update_failures() {
    const SmoothPlannerConfig planner{1000.0f, 0.0f};
    const auto proportional = ctl::pid::Config{}.kp(2.0f).out_range(100000.0f);
    g_measured = 0.0f;
    VelocityAxisController wheel(0, planner, proportional, fake_measure, fake_set_pwm);
    wheel.set_cmd(5.0f);
    CHECK(wheel.update(0.01f).status_ == UpdateStatus::completed);
    const int calls_before = g_pwm_calls;

    const float invalid_periods[] = {
        0.0f, -0.01f, 1e-10f, 0.6f,
        std::nextafter(1e-9f, 0.0f), std::nextafter(0.5f, 1.0f),
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity(),
    };
    for (const float dt : invalid_periods) {
        const auto report = wheel.update(dt);
        CHECK(report.status_ == UpdateStatus::invalid_dt);
        CHECK(!report.speed_reference_);
        CHECK(!report.output_callback_called_ && !report.pid_status_);
        CHECK(g_pwm_calls == calls_before && wheel.effort() == 10);
    }

    for (const float bad_measure : {std::numeric_limits<float>::quiet_NaN(),
                                   std::numeric_limits<float>::infinity()}) {
        g_measured = bad_measure;
        const auto report = wheel.update(0.01f);
        CHECK(report.status_ == UpdateStatus::measurement_non_finite);
        CHECK(!report.speed_reference_);
        CHECK(!report.output_callback_called_ && !report.pid_status_);
        CHECK(!std::isfinite(wheel.get_speed()));
        CHECK(g_pwm_calls == calls_before && wheel.effort() == 10);
    }
    g_measured = 0.0f;
    for (const float bad_command : {std::numeric_limits<float>::quiet_NaN(),
                                   std::numeric_limits<float>::infinity()}) {
        wheel.set_cmd(bad_command);
        const auto report = wheel.update(0.01f);
        CHECK(report.status_ == UpdateStatus::planning_failed);
        CHECK(!report.speed_reference_);
        CHECK(report.planning_error_ == ctl::signal::SignalError::invalid_input);
        CHECK(!report.output_callback_called_ && !report.pid_status_);
        CHECK(g_pwm_calls == calls_before && wheel.effort() == 10);
    }
    wheel.set_cmd(5.0f);
    CHECK(wheel.update(0.01f).status_ == UpdateStatus::completed);
    CHECK(wheel.effort() == 10);

    CHECK(wheel.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
    for (const float dt : {1e-9f, 0.5f}) {
        const auto report = wheel.update(dt);
        CHECK(report.status_ == UpdateStatus::completed);
        CHECK(report.pid_status_ && !report.pid_status_->dt_rejected_);
    }

    const int calls_before_missing = g_pwm_calls;
    VelocityAxisController no_measure(1, planner, proportional, nullptr, fake_set_pwm);
    const auto missing_measure = no_measure.update(0.01f);
    CHECK(missing_measure.status_ == UpdateStatus::measurement_unavailable);
    CHECK(!missing_measure.speed_reference_);
    VelocityAxisController no_output(1, planner, proportional, fake_measure, nullptr);
    const auto missing_output = no_output.update(0.01f);
    CHECK(missing_output.status_ == UpdateStatus::output_unavailable);
    CHECK(!missing_output.speed_reference_);
    CHECK(g_pwm_calls == calls_before_missing);

    const auto invalid_pid = ctl::pid::Config{}
        .kp(std::numeric_limits<float>::quiet_NaN());
    VelocityAxisController bad_pid(1, planner, invalid_pid, fake_measure, fake_set_pwm);
    auto report = bad_pid.update(0.01f);
    CHECK(report.status_ == UpdateStatus::pid_failed);
    CHECK(report.pid_error_ == ctl::pid::Error::invalid_configuration);
    CHECK(!report.pid_status_ && !report.output_callback_called_);

    const auto overflowing_pid = ctl::pid::Config{}
        .kp(std::numeric_limits<float>::max()).out_range(ctl::pid::LimitMode::unlimited);
    VelocityAxisController numerical(1, planner, overflowing_pid, fake_measure, fake_set_pwm);
    CHECK(numerical.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
    g_measured = std::numeric_limits<float>::max();
    report = numerical.update(0.01f);
    CHECK(report.status_ == UpdateStatus::pid_failed);
    CHECK(report.pid_error_ == ctl::pid::Error::numerical_failure);
    CHECK(!report.output_callback_called_ && !report.brake_effort_limited_);
    g_measured = 0.0f;
}

static void test_wheel_speed_reference_report() {
    CHECK(!UpdateReport{}.speed_reference_);
    const auto proportional = ctl::pid::Config{}.kp(1.0f);
    VelocityAxisController wheel(0, {}, proportional, fake_measure, fake_set_pwm);
    wheel.set_cmd(1000.0f);
    g_measured = 20.0f;
    auto report = wheel.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed);
    CHECK(report.speed_reference_.has_value());
    // Independent first step: ramp=15; LPF1=5; LPF2=5/3.
    if (report.speed_reference_) CHECK(close(*report.speed_reference_, 5.0f / 3.0f));
    CHECK(wheel.get_speed() == 20.0f);
    CHECK(wheel.effort() == -18);  // P error = 5/3 - 20, truncated toward zero.

    wheel.set_cmd(std::numeric_limits<float>::quiet_NaN());
    report = wheel.update(0.01f);
    CHECK(report.status_ == UpdateStatus::planning_failed);
    CHECK(!report.speed_reference_);  // Never reuse the previous tick's reference.
    CHECK(wheel.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
    report = wheel.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed && report.braking_);
    CHECK(report.speed_reference_ && *report.speed_reference_ == 0.0f);
    CHECK(wheel.effort() == -20);
    g_measured = 0.0f;

    // A valid reference survives a downstream PID rejection, without output.
    const auto bad_config = ctl::pid::Config{}
        .kp(std::numeric_limits<float>::quiet_NaN());
    VelocityAxisController bad_pid(1, {}, bad_config, fake_measure, fake_set_pwm);
    bad_pid.set_cmd(1000.0f);
    const int before_failure = g_pwm_calls;
    report = bad_pid.update(0.01f);
    CHECK(report.status_ == UpdateStatus::pid_failed);
    CHECK(report.speed_reference_.has_value());
    if (report.speed_reference_) CHECK(close(*report.speed_reference_, 5.0f / 3.0f));
    CHECK(!report.pid_status_ && !report.output_callback_called_);
    CHECK(g_pwm_calls == before_failure && bad_pid.effort() == 0);

    CHECK(bad_pid.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
    report = bad_pid.update(0.01f);
    CHECK(report.status_ == UpdateStatus::pid_failed && report.braking_);
    CHECK(report.speed_reference_ && *report.speed_reference_ == 0.0f);
    CHECK(g_pwm_calls == before_failure);

    // Reporting a trial reference must not commit a failed planner candidate.
    VelocityAxisController overflow(2, {}, ctl::pid::Config{}.kp(1e8f), fake_measure, fake_set_pwm);
    overflow.set_cmd(1000.0f);
    for (int tick = 0; tick < 2; ++tick) {
        report = overflow.update(0.01f);
        CHECK(report.status_ == UpdateStatus::effort_out_of_range);
        CHECK(report.speed_reference_.has_value());
        if (report.speed_reference_) CHECK(close(*report.speed_reference_, 5.0f / 3.0f));
        CHECK(report.pid_status_ && !report.output_callback_called_);
        CHECK(g_pwm_calls == before_failure && overflow.effort() == 0);
    }
}

static void test_axis_failed_tick_history() {
    g_measured = 0.0f;
    const auto proportional = ctl::pid::Config{}.kp(4000.0f).out_range(100000.0f);
    VelocityAxisController planner_history(0, {1000.0f, 0.0f}, proportional, fake_measure, fake_set_pwm);
    planner_history.set_cmd(1000.0f);
    const int calls_before = g_pwm_calls;
    auto report = planner_history.update(0.01f);
    // Ramp candidate = 10; pure P output = 40000, outside int16_t.
    CHECK(report.status_ == UpdateStatus::effort_out_of_range);
    CHECK(report.pid_status_ && !report.output_callback_called_);
    CHECK(g_pwm_calls == calls_before && planner_history.effort() == 0);
    planner_history.set_cmd(0.0f);
    // A leaked ramp state of 10 would produce 9 here, not zero.
    report = planner_history.update(0.001f);
    CHECK(report.status_ == UpdateStatus::completed && planner_history.effort() == 0);

    const auto integral = ctl::pid::Config{}.ki(1000.0f).out_range(100000.0f);
    VelocityAxisController pid_history(1, {1e7f, 0.0f}, integral, fake_measure, fake_set_pwm);
    pid_history.set_cmd(10000.0f);
    report = pid_history.update(0.01f);
    // First integral candidate = 1000 * .01 * (10000 + 0) / 2 = 50000.
    CHECK(report.status_ == UpdateStatus::effort_out_of_range);
    pid_history.set_cmd(0.0f);
    report = pid_history.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed && pid_history.effort() == 0);

    const auto identity = ctl::pid::Config{}.kp(1.0f).out_range(100000.0f);
    VelocityAxisController conversion(2, {1e9f, 0.0f}, identity, fake_measure, fake_set_pwm);
    for (const float value : {32767.0f, -32768.0f}) {
        conversion.set_cmd(value);
        report = conversion.update(0.01f);
        CHECK(report.status_ == UpdateStatus::completed);
        CHECK(static_cast<float>(conversion.effort()) == value);
    }
    for (const float value : {std::nextafter(32767.0f, 40000.0f),
                             std::nextafter(-32768.0f, -40000.0f)}) {
        conversion.set_cmd(value);
        const int before = g_pwm_calls;
        report = conversion.update(0.01f);
        CHECK(report.status_ == UpdateStatus::effort_out_of_range);
        CHECK(g_pwm_calls == before && conversion.effort() == -32768);
    }
}

static void test_brake_integral_feedback() {
    const SmoothPlannerConfig planner{1e7f, 0.0f};
    const auto integral = ctl::pid::Config{}.ki(1.0f).out_range(100000.0f)
        .conditional_integration(true);
    g_measured = 10000.0f;
    VelocityAxisController wheel(0, planner, integral, fake_measure, fake_set_pwm);
    CHECK(wheel.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);

    // First I = .01 * (-10000 + 0) / 2 = -50; effort is constrained to -30.
    auto report = wheel.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed && report.pid_status_);
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(report.brake_effort_limited_ && wheel.effort() == -30);
    // Continuing negative increments are rejected, not accumulated invisibly.
    for (int i = 0; i < 10; ++i) {
        CHECK(wheel.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
        report = wheel.update(0.01f);
        CHECK(report.status_ == UpdateStatus::completed);
        CHECK(report.pid_status_ && report.pid_status_->i_blocked_);
        CHECK(report.brake_effort_limited_ && wheel.effort() == -30);
    }

    // Failed ticks and invalid requests retain the last successful direction.
    const int calls_before = g_pwm_calls;
    g_measured = std::numeric_limits<float>::quiet_NaN();
    report = wheel.update(0.01f);
    CHECK(report.status_ == UpdateStatus::measurement_non_finite);
    CHECK(!report.output_callback_called_ && g_pwm_calls == calls_before);
    CHECK(wheel.brake(ImmediateBrakeRequest{0.0f})
          == BrakeRequestStatus::limit_effort_non_positive);
    g_measured = 10000.0f;
    report = wheel.update(0.01f);
    CHECK(report.pid_status_ && report.pid_status_->i_blocked_);

    // Raising the bound clears old feedback without resetting I=-50.
    CHECK(wheel.brake(ImmediateBrakeRequest{1000.0f}) == BrakeRequestStatus::valid);
    report = wheel.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed);
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(close(static_cast<float>(wheel.effort()), -150.0f, 1.0f));

    // Changing the bound starts a new feedback observation; history is retained.
    CHECK(wheel.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
    report = wheel.update(0.01f);
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(wheel.effort() == -30);
    report = wheel.update(0.01f);
    CHECK(report.pid_status_ && report.pid_status_->i_blocked_);
    CHECK(wheel.effort() == -30);

    wheel.stop();
    CHECK(wheel.has_brake_request());
    report = wheel.update(0.01f);
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(wheel.effort() == -30);
    wheel.release_brake();
    g_measured = 0.0f;
    wheel.set_cmd(-10.0f);
    report = wheel.update(0.01f);
    CHECK(report.status_ == UpdateStatus::completed && !report.braking_);
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(wheel.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
    g_measured = 10000.0f;
    report = wheel.update(0.01f);
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(wheel.effort() == -30);
    g_measured = 0.0f;
}

static void test_brake_integral_directions() {
    const SmoothPlannerConfig planner{1e7f, 0.0f};
    // Isolate external direction feedback from PID's internal output range.
    const auto integral = ctl::pid::Config{}.ki(1.0f)
        .out_range(ctl::pid::LimitMode::unlimited).conditional_integration(true);
    for (const float ki : {1.0f, -1.0f}) {
        for (const float speed : {10000.0f, -10000.0f}) {
            auto config = integral;
            config.ki(ki);
            g_measured = speed;
            VelocityAxisController wheel(0, planner, config, fake_measure, fake_set_pwm);
            CHECK(wheel.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
            const int expected = ki * speed > 0.0f ? -30 : 30;
            auto report = wheel.update(0.01f);
            CHECK(report.status_ == UpdateStatus::completed);
            CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
            CHECK(wheel.effort() == expected);
            report = wheel.update(0.01f);
            CHECK(report.pid_status_ && report.pid_status_->i_blocked_);
            CHECK(wheel.effort() == expected);
        }
    }

    // An increment that unwinds negative I remains accepted.
    g_measured = 10000.0f;
    VelocityAxisController unwind(1, planner, integral, fake_measure, fake_set_pwm);
    CHECK(unwind.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
    CHECK(unwind.update(0.01f).status_ == UpdateStatus::completed);
    auto report = unwind.update(0.01f);
    CHECK(report.pid_status_ && report.pid_status_->i_blocked_);
    g_measured = -10000.0f;
    report = unwind.update(0.01f);
    // Trapezoidal delta is zero on the first reversed-error tick.
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(unwind.effort() == -30);
    report = unwind.update(0.01f);
    // I = -50 + .01 * (10000 + 10000) / 2 = +50.
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(unwind.effort() == 30);

    // At the exact bound no clamp occurs, but the next increment is restricted.
    g_measured = 6000.0f;
    VelocityAxisController boundary(2, planner, integral, fake_measure, fake_set_pwm);
    CHECK(boundary.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
    report = boundary.update(0.01f);
    CHECK(!report.brake_effort_limited_ && boundary.effort() == -30);
    report = boundary.update(0.01f);
    CHECK(report.pid_status_ && report.pid_status_->i_blocked_);
    CHECK(boundary.effort() == -30);

    // Caller-controlled opt-out preserves the old I sequence: -50, -150, -250.
    auto disabled = integral;
    disabled.conditional_integration(false);
    g_measured = 10000.0f;
    VelocityAxisController off(3, planner, disabled, fake_measure, fake_set_pwm);
    CHECK(off.brake(ImmediateBrakeRequest{30.0f}) == BrakeRequestStatus::valid);
    CHECK(off.update(0.01f).status_ == UpdateStatus::completed);
    report = off.update(0.01f);
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(off.brake(ImmediateBrakeRequest{1000.0f}) == BrakeRequestStatus::valid);
    report = off.update(0.01f);
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(close(static_cast<float>(off.effort()), -250.0f, 1.0f));
    g_measured = 0.0f;
}

static void test_external_brake_reference() {
    const auto proportional = ctl::pid::Config{}.kp(1.0f).out_range(1000.0f);
    g_measured = 10.0f;
    // A slow planner must be bypassed: P=(7-10)=-3, request clamp=-2.
    VelocityAxisController wheel(0, {1.0f, .02f}, proportional, fake_measure, fake_set_pwm);
    const int before = g_pwm_calls;
    CHECK(wheel.track_brake({7.0f, 2.0f}) == BrakeRequestStatus::valid);
    CHECK(wheel.has_brake_request() && g_pwm_calls == before);
    wheel.set_cmd(100.0f);
    auto report = wheel.update(.1f);
    CHECK(report.status_ == UpdateStatus::completed && report.braking_);
    CHECK(report.speed_reference_ == 7.0f && report.output_callback_called_);
    CHECK(report.brake_effort_limited_ && wheel.effort() == -2 && g_pwm_out == -2);
    report = wheel.update(.1f);  // No refresh retains the last accepted reference.
    CHECK(report.status_ == UpdateStatus::completed && report.speed_reference_ == 7.0f);

    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    const int before_rejection = g_pwm_calls;
    for (float bad : {nan, inf, -inf}) {
        CHECK(wheel.track_brake({bad, 2.0f}) == BrakeRequestStatus::speed_reference_non_finite);
    }
    CHECK(wheel.track_brake({9.0f, 0.0f}) == BrakeRequestStatus::limit_effort_non_positive);
    CHECK(wheel.track_brake({9.0f, 32768.0f}) == BrakeRequestStatus::limit_effort_out_of_range);
    CHECK(g_pwm_calls == before_rejection);
    report = wheel.update(.1f);
    CHECK(report.speed_reference_ == 7.0f && wheel.effort() == -2);

    CHECK(wheel.track_brake({-7.0f, 3.0f}) == BrakeRequestStatus::valid);
    report = wheel.update(.1f);
    CHECK(report.status_ == UpdateStatus::completed && report.speed_reference_ == -7.0f);
    CHECK(wheel.effort() == -3);
    wheel.stop();
    CHECK(wheel.has_brake_request() && wheel.effort() == 0 && g_pwm_out == 0);
    report = wheel.update(.1f);
    CHECK(report.speed_reference_ == 0.0f && wheel.effort() == -3);
    CHECK(wheel.track_brake({14.0f, 3.0f}) == BrakeRequestStatus::valid);
    report = wheel.update(.1f);
    CHECK(report.speed_reference_ == 14.0f && wheel.effort() == 3);
    const int before_release = g_pwm_calls;
    wheel.release_brake();
    CHECK(!wheel.has_brake_request() && g_pwm_calls == before_release);
    report = wheel.update(.1f);
    CHECK(!report.braking_ && report.speed_reference_ == 0.0f && wheel.effort() == -10);

    g_measured = 0.0f;
    VelocityAxisController normal(1, {1000.0f, 0.0f}, proportional, fake_measure, fake_set_pwm);
    normal.set_cmd(5.0f);
    CHECK(normal.track_brake({nan, 30.0f}) == BrakeRequestStatus::speed_reference_non_finite);
    CHECK(!normal.has_brake_request());
    CHECK(normal.update(.1f).speed_reference_ == 5.0f && normal.effort() == 5);
}

static void test_reference_brake_history_and_switches() {
    const auto integral = ctl::pid::Config{}.ki(100.0f).out_range(1000.0f);
    g_measured = 10.0f;
    VelocityAxisController wheel(0, {1.0f, .02f}, integral, fake_measure, fake_set_pwm);
    CHECK(wheel.track_brake({12.0f, 100.0f}) == BrakeRequestStatus::valid);
    // I=100*.1*(2+0)/2=10.
    CHECK(wheel.update(.1f).status_ == UpdateStatus::completed && wheel.effort() == 10);
    CHECK(wheel.track_brake({14.0f, 100.0f}) == BrakeRequestStatus::valid);
    const int before = g_pwm_calls;
    auto report = wheel.update(0.0f);
    CHECK(report.status_ == UpdateStatus::invalid_dt && !report.speed_reference_);
    g_measured = std::numeric_limits<float>::quiet_NaN();
    report = wheel.update(.1f);
    CHECK(report.status_ == UpdateStatus::measurement_non_finite && !report.speed_reference_);
    CHECK(!report.pid_status_ && !report.output_callback_called_);
    CHECK(g_pwm_calls == before && wheel.effort() == 10);
    g_measured = 10.0f;
    report = wheel.update(.1f);
    // The accepted reference remains 14, but failed ticks did not integrate.
    // I=10+100*.1*(2+4)/2=40; refreshing reference did not reset history.
    CHECK(report.status_ == UpdateStatus::completed && report.speed_reference_ == 14.0f);
    CHECK(wheel.effort() == 40);
    CHECK(wheel.brake(ImmediateBrakeRequest{0.0f}) == BrakeRequestStatus::limit_effort_non_positive);
    CHECK(wheel.update(.1f).speed_reference_ == 14.0f && wheel.effort() == 80);
    CHECK(wheel.brake(ImmediateBrakeRequest{100.0f}) == BrakeRequestStatus::valid);
    report = wheel.update(.1f);
    // Explicit reference-to-immediate switch resets: I=100*.1*(-10+0)/2=-50.
    CHECK(report.speed_reference_ == 0.0f && wheel.effort() == -50);
    CHECK(wheel.track_brake({12.0f, 100.0f}) == BrakeRequestStatus::valid);
    report = wheel.update(.1f);  // Explicit switch back resets again.
    CHECK(report.speed_reference_ == 12.0f && wheel.effort() == 10);

    g_measured = 0.0f;
    const auto huge_gain = ctl::pid::Config{}.kp(std::numeric_limits<float>::max())
        .out_range(ctl::pid::LimitMode::unlimited);
    VelocityAxisController numerical(1, {1.0f, .02f}, huge_gain, fake_measure, fake_set_pwm);
    CHECK(numerical.track_brake({2.0f, 20.0f}) == BrakeRequestStatus::valid);
    const int before_pid = g_pwm_calls;
    report = numerical.update(.1f);  // Finite reference, but P overflows.
    CHECK(report.status_ == UpdateStatus::pid_failed && report.speed_reference_ == 2.0f);
    CHECK(!report.pid_status_ && !report.output_callback_called_);
    CHECK(g_pwm_calls == before_pid && numerical.effort() == 0);
}

static void test_reference_brake_limit_feedback() {
    const auto integral = ctl::pid::Config{}.ki(1.0f)
        .out_range(ctl::pid::LimitMode::unlimited).conditional_integration(true);
    g_measured = 0.0f;
    VelocityAxisController wheel(0, {1.0f, .02f}, integral, fake_measure, fake_set_pwm);
    CHECK(wheel.track_brake({-10000.0f, 30.0f}) == BrakeRequestStatus::valid);
    auto report = wheel.update(.01f);  // I=-50, clamped to -30.
    CHECK(report.brake_effort_limited_ && wheel.effort() == -30);
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(wheel.track_brake({-12000.0f, 30.0f}) == BrakeRequestStatus::valid);
    report = wheel.update(.01f);
    CHECK(report.pid_status_ && report.pid_status_->i_blocked_ && wheel.effort() == -30);
    CHECK(wheel.track_brake({-12000.0f, 1000.0f}) == BrakeRequestStatus::valid);
    report = wheel.update(.01f);  // New bound clears feedback, not I: -50-120=-170.
    CHECK(report.pid_status_ && !report.pid_status_->i_blocked_);
    CHECK(close(static_cast<float>(wheel.effort()), -170.0f, 1.0f));
    CHECK(wheel.brake(ImmediateBrakeRequest{1000.0f}) == BrakeRequestStatus::valid);
    report = wheel.update(.01f);
    CHECK(report.speed_reference_ == 0.0f && wheel.effort() == 0);
    g_measured = 0.0f;
}

int main() {
    test_lpf();
    test_ramp();
    test_smooth_planner();
    test_pid();
    test_wheel();
    test_brake_request_ownership();
    test_immediate_brake_execution();
    test_wheel_update_failures();
    test_wheel_speed_reference_report();
    test_axis_failed_tick_history();
    test_brake_integral_feedback();
    test_brake_integral_directions();
    test_external_brake_reference();
    test_reference_brake_history_and_switches();
    test_reference_brake_limit_feedback();

    if (g_fails == 0) { printf("ALL PASS\n"); return 0; }
    printf("%d FAILED\n", g_fails);
    return g_fails;
}
