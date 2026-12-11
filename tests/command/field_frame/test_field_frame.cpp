// Field-frame to body-frame request rotation.
// Expectations come from the rotation-matrix definition (hand-computed literals) or from
// properties of a rotation; none are produced by the code under test.
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <limits>
#include <optional>
#include <type_traits>

#include <command/field_frame/field_frame.hpp>

using namespace lunokhod;
using namespace lunokhod::field_frame;

static int checks = 0;

static void require(bool condition, int line) {
    ++checks;
    if (!condition) {
        std::fprintf(stderr, "FAIL: line %d (check %d)\n", line, checks);
        std::exit(EXIT_FAILURE);
    }
}
#define REQUIRE(cond) require((cond), __LINE__)

static constexpr float kPi = 3.14159265358979323846f;
static constexpr float kTol = 1e-5f;
static constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
static constexpr float kInf = std::numeric_limits<float>::infinity();

static bool near(float a, float b, float tol = kTol) {
    return std::fabs(a - b) <= tol;
}

static bool near(const Twist& a, const Twist& b, float tol = kTol) {
    return near(a.vx_, b.vx_, tol) && near(a.vy_, b.vy_, tol) && near(a.wz_, b.wz_, tol);
}

// Valid inputs must deliver every stage and the body request.
static Twist body_of(const Twist& field, float heading) {
    const ToBodyResult r = to_body(field, heading);
    REQUIRE(r.field_status_ == TwistFiniteStatus::valid);
    REQUIRE(r.heading_status_ == HeadingStatus::valid);
    REQUIRE(r.output_status_.has_value());
    REQUIRE(*r.output_status_ == TwistFiniteStatus::valid);
    REQUIRE(r.body_.has_value());
    return *r.body_;
}

static void test_contract_types() {
    // A free function returning a value: no object to construct or reset.
    static_assert(std::is_same<decltype(to_body(Twist{}, 0.0f)), ToBodyResult>::value,
                  "to_body returns ToBodyResult");
    static_assert(std::is_same<decltype(ToBodyResult::body_), std::optional<Twist>>::value,
                  "body is delivered only on success");
    static_assert(std::is_same<decltype(ToBodyResult::output_status_),
                               std::optional<TwistFiniteStatus>>::value,
                  "output stage is absent when inputs are invalid");
}

static void test_zero_heading_is_identity() {
    // R(0) = I exactly: cos 0 = 1 and sin 0 = 0 are exact in float.
    const Twist field{0.7f, -1.3f, 2.1f};
    for (float heading : {0.0f, -0.0f}) {
        const Twist body = body_of(field, heading);
        REQUIRE(body.vx_ == field.vx_);
        REQUIRE(body.vy_ == field.vy_);
        REQUIRE(body.wz_ == field.wz_);
    }
}

static void test_quarter_turns() {
    // Heading is the body +x axis measured CCW from the field +x axis.
    // body = R(-heading) * field:
    //   vx_b =  cos(h) * vx_f + sin(h) * vy_f
    //   vy_b = -sin(h) * vx_f + cos(h) * vy_f

    // Robot turned left 90 deg: field +x is on the robot's right.
    REQUIRE(near(body_of({1.0f, 0.0f, 0.0f}, kPi / 2), {0.0f, -1.0f, 0.0f}));
    // Field +y (field left) is now straight ahead of the robot.
    REQUIRE(near(body_of({0.0f, 1.0f, 0.0f}, kPi / 2), {1.0f, 0.0f, 0.0f}));

    // Robot turned right 90 deg: field +x is on the robot's left.
    REQUIRE(near(body_of({1.0f, 0.0f, 0.0f}, -kPi / 2), {0.0f, 1.0f, 0.0f}));
    REQUIRE(near(body_of({0.0f, 1.0f, 0.0f}, -kPi / 2), {-1.0f, 0.0f, 0.0f}));

    // Robot facing the operator: every translation is reversed, rotation is not.
    REQUIRE(near(body_of({1.0f, 2.0f, 0.5f}, kPi), {-1.0f, -2.0f, 0.5f}));
    REQUIRE(near(body_of({1.0f, 2.0f, 0.5f}, -kPi), {-1.0f, -2.0f, 0.5f}));
}

static void test_non_axis_angles() {
    // 30 deg: cos = sqrt(3)/2 = 0.8660254, sin = 0.5.
    REQUIRE(near(body_of({1.0f, 0.0f, 0.0f}, kPi / 6), {0.8660254f, -0.5f, 0.0f}));
    REQUIRE(near(body_of({0.0f, 1.0f, 0.0f}, kPi / 6), {0.5f, 0.8660254f, 0.0f}));

    // 45 deg, field (2, 0): (2*cos45, -2*sin45) = (sqrt 2, -sqrt 2).
    REQUIRE(near(body_of({2.0f, 0.0f, 0.0f}, kPi / 4), {1.4142136f, -1.4142136f, 0.0f}));

    // -135 deg, field (1, 1): cos = sin = -sqrt(2)/2
    //   vx_b = -0.7071 - 0.7071 = -sqrt 2,  vy_b = 0.7071 - 0.7071 = 0.
    REQUIRE(near(body_of({1.0f, 1.0f, 0.0f}, -3 * kPi / 4), {-1.4142136f, 0.0f, 0.0f}));
}

static void test_rotation_properties() {
    const Twist fields[] = {
        {1.0f, 0.0f, 0.0f}, {0.0f, -2.5f, 1.0f}, {0.3f, 0.4f, -3.0f},
        {-1.7f, 0.9f, 6.0f}, {0.0f, 0.0f, 2.0f},
    };
    const float headings[] = {-3.0f, -1.2f, -0.1f, 0.25f, 1.0f, 2.2f, 3.1f};
    for (const Twist& f : fields) {
        const float field_norm = std::hypot(f.vx_, f.vy_);
        for (float h : headings) {
            const Twist b = body_of(f, h);

            // A rotation preserves translation magnitude.
            REQUIRE(near(std::hypot(b.vx_, b.vy_), field_norm));

            // Yaw rate is the same in every frame sharing the vertical axis.
            REQUIRE(b.wz_ == f.wz_);

            // Heading is periodic in 2*pi (tolerance covers float rounding of h + 2*pi).
            REQUIRE(near(body_of(f, h + 2 * kPi), b, 1e-4f));
            REQUIRE(near(body_of(f, h - 2 * kPi), b, 1e-4f));

            // Rotating by -h undoes rotating by h.
            REQUIRE(near(body_of(b, -h), f));

            // Rotations compose additively: R(-b) R(-a) = R(-(a + b)).
            const float extra = 0.7f;
            REQUIRE(near(body_of(b, extra), body_of(f, h + extra)));
        }
    }
}

static void test_non_finite_heading() {
    for (float heading : {kNaN, kInf, -kInf}) {
        const ToBodyResult r = to_body({1.0f, 0.0f, 0.0f}, heading);
        REQUIRE(r.heading_status_ == HeadingStatus::non_finite);
        REQUIRE(r.field_status_ == TwistFiniteStatus::valid);
        REQUIRE(!r.output_status_.has_value());
        REQUIRE(!r.body_.has_value());
    }
}

static void test_non_finite_field_request() {
    // Field status reports the first non-finite component in vx, vy, wz order.
    struct Case {
        Twist field;
        TwistFiniteStatus expected;
    };
    const Case cases[] = {
        {{kNaN, 0.0f, 0.0f}, TwistFiniteStatus::vx_non_finite},
        {{0.0f, kInf, 0.0f}, TwistFiniteStatus::vy_non_finite},
        {{0.0f, 0.0f, -kInf}, TwistFiniteStatus::wz_non_finite},
        {{0.0f, kNaN, kNaN}, TwistFiniteStatus::vy_non_finite},
    };
    for (const Case& c : cases) {
        const ToBodyResult r = to_body(c.field, 0.5f);
        REQUIRE(r.field_status_ == c.expected);
        REQUIRE(r.heading_status_ == HeadingStatus::valid);
        REQUIRE(!r.output_status_.has_value());
        REQUIRE(!r.body_.has_value());
    }
}

static void test_both_inputs_reported() {
    // Both input facts are reported; one failure does not hide the other.
    const ToBodyResult r = to_body({0.0f, 0.0f, kNaN}, kNaN);
    REQUIRE(r.field_status_ == TwistFiniteStatus::wz_non_finite);
    REQUIRE(r.heading_status_ == HeadingStatus::non_finite);
    REQUIRE(!r.output_status_.has_value());
    REQUIRE(!r.body_.has_value());
}

static void test_finite_inputs_can_overflow() {
    // At 45 deg, vx_b = cos45*FLT_MAX + sin45*FLT_MAX = sqrt(2)*FLT_MAX, which is not
    // representable; vy_b = -sin45*FLT_MAX + cos45*FLT_MAX stays finite.
    const ToBodyResult r = to_body({FLT_MAX, FLT_MAX, 0.0f}, kPi / 4);
    REQUIRE(r.field_status_ == TwistFiniteStatus::valid);
    REQUIRE(r.heading_status_ == HeadingStatus::valid);
    REQUIRE(r.output_status_.has_value());
    REQUIRE(*r.output_status_ == TwistFiniteStatus::vx_non_finite);
    REQUIRE(!r.body_.has_value());
}

int main() {
    test_contract_types();
    test_zero_heading_is_identity();
    test_quarter_turns();
    test_non_axis_angles();
    test_rotation_properties();
    test_non_finite_heading();
    test_non_finite_field_request();
    test_both_inputs_reported();
    test_finite_inputs_can_overflow();
    std::printf("test_field_frame: %d checks passed\n", checks);
    return EXIT_SUCCESS;
}
