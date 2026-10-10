#pragma once

#include <actuator/axis/velocity/shared/brake_request.hpp>
#include <actuator/axis/velocity/shared/update_report.hpp>

#include <pid/solver/pid_solver.hpp>
#include <planning/smooth_planner/solver/smooth_planner_solver.hpp>

#include <cstdint>
#include <optional>

namespace lunokhod::actuator::velocity {

using MeasureSpeedFn = float (*)(uint8_t motor_id, float dt);
using SetEffortFn    = void (*)(uint8_t motor_id, int16_t effort);   // Effort range is defined by ctl::pid::Config.
using SetCoastFn     = void (*)(uint8_t motor_id);

// 规划器配置（SmoothPlanner 的参数聚合成块，默认 = legacy 实测值）
struct SmoothPlannerConfig {
    float max_rate_ = 1500.0f;   // 转速变化率上限（单位/秒，参考 rpm/s）
    float Tf_       = 0.02f;     // 滤波时间常数（秒）——与 LPF 的 Tf 同量纲
};

class VelocityAxisController {
public:
    VelocityAxisController(uint8_t motor_id,
        const SmoothPlannerConfig &sp_cfg,
        const ctl::pid::Config &pid,
        MeasureSpeedFn measure_speed,
        SetEffortFn    set_effort,
        SetCoastFn     set_coast = nullptr);

    void set_cmd(float speed_cmd);
    BrakeRequestStatus brake(const ImmediateBrakeRequest& request);
    BrakeRequestStatus track_brake(const BrakeReferenceRequest& request);
    void release_brake();
    bool has_brake_request() const;
    CoastRequestStatus coast();
    void release_coast();
    OutputMode mode() const;
    // Failures do not invoke output callbacks or commit controller history.
    UpdateReport update(float dt);
    void stop();

    float   get_speed() const;
    // Most recently issued effort, not a measured actuator output.
    int16_t effort()    const;
private:
    struct HeldBrakeRequest {
        float speed_reference_;
        float limit_effort_;
        bool immediate_;
    };

    BrakeRequestStatus hold_brake(const BrakeReferenceRequest& request,
                                 bool immediate);

    // A held brake and coasting are mutually exclusive.
    std::optional<HeldBrakeRequest> brake_request_;
    bool coasting_ = false;
    // Direction feedback from the last successful brake tick.
    bool brake_limit_pos_ = false;
    bool brake_limit_neg_ = false;
    // --- Property ---
    uint8_t motor_id_;
    float speed_cmd_;
    float speed_cur_;
    int16_t effort_;                        // 最近一次 update() 算出的 effort（P26 单轮状态）
    // --- DSP Tools ---
    ctl::planning::smooth_planner::Solver planner_;
    ctl::pid::PID pid_;
    // --- Injective Func ---
    MeasureSpeedFn measure_speed_;
    SetEffortFn    set_effort_;
    SetCoastFn     set_coast_;
};

}  // namespace lunokhod::actuator::velocity
