#pragma once

// Enable only after measuring the mounted rover.
constexpr bool YAW_CALIBRATED = true;
constexpr int YAW_AXIS = 2;          // 0 = X, 1 = Y, 2 = Z
constexpr float YAW_SIGN = 1.0f;     // Positive dashboard yaw is a right turn
constexpr float YAW_BIAS_DPS = -0.065f;  // Stationary mean on the selected raw axis
constexpr float YAW_SCALE = 1.0f;   // Known turn angle / measured turn angle

static_assert(YAW_AXIS >= 0 && YAW_AXIS <= 2, "Invalid BMI270 yaw axis");
static_assert(YAW_SIGN == 1 || YAW_SIGN == -1, "Yaw sign must be +1 or -1");
static_assert(YAW_SCALE > 0, "Yaw scale must be positive");
