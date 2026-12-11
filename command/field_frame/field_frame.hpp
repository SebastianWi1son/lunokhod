#pragma once

#include <cmath>

#include <command/field_frame/field_frame_types.hpp>
#include <common/check_twist_finite.hpp>

namespace lunokhod::field_frame {

// Rotates a field-frame request into the body frame: body = R(-heading) * field.
// heading: body +x measured counterclockwise from field +x, in rad; any finite value is accepted.
// Yaw rate is shared by both frames and passes through unchanged.
// Invalid input or a non-finite rotation is reported; no substitute request is produced.
inline ToBodyResult to_body(const Twist& field, float heading) {
    ToBodyResult result;
    result.field_status_ = check::check_twist_finite(field);
    result.heading_status_ = std::isfinite(heading) ? HeadingStatus::valid : HeadingStatus::non_finite;
    if (result.field_status_ != TwistFiniteStatus::valid || result.heading_status_ != HeadingStatus::valid) {
        return result;
    }

    const float c = std::cos(heading);
    const float s = std::sin(heading);
    const Twist body{
        c * field.vx_ + s * field.vy_,
        -s * field.vx_ + c * field.vy_,
        field.wz_,
    };
    result.output_status_ = check::check_twist_finite(body);
    if (*result.output_status_ == TwistFiniteStatus::valid) {
        result.body_ = body;
    }
    return result;
}

}  // namespace lunokhod::field_frame
