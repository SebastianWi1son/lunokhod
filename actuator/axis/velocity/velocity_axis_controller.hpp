#pragma once

#include <actuator/axis/velocity/shared/brake_request.hpp>
#include <actuator/axis/velocity/shared/update_report.hpp>

#include <pid/solver/pid_solver.hpp>

#include <cstdint>
#include <optional>

namespace lunokhod::actuator::velocity {

using MeasureSpeedFn = float (*)(uint8_t motor_id, float dt);
using SetEffortFn    = void (*)(uint8_t motor_id, int16_t effort);   // Effort range is defined by ctl::pid::Config.
using SetCoastFn     = void (*)(uint8_t motor_id);

// Tracks the commanded speed as given; request shaping belongs upstream.
class VelocityAxisController {
public:
    VelocityAxisController(uint8_t motor_id,
        const ctl::pid::Config &pid,
        MeasureSpeedFn measure_speed,
        SetEffortFn    set_effort,
        SetCoastFn     set_coast = nullptr);

    // Used directly as the PID reference; non-finite values fail the next update.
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
    ctl::pid::PID pid_;
    // --- Injective Func ---
    MeasureSpeedFn measure_speed_;
    SetEffortFn    set_effort_;
    SetCoastFn     set_coast_;
};

}  // namespace lunokhod::actuator::velocity
