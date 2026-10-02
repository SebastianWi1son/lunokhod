#include <command/twist_acc_limiter/twist_acc_limiter.hpp>

int main() {
    lunokhod::twist_acc_limiter::TwistAccLimiter limiter{1.0f, 1.0f, 1.0f};
    const auto result = limiter.limit({1.0f, 0.0f, 0.0f}, 0.5f);
    return result.out_.vx_ != 0.5f;
}
