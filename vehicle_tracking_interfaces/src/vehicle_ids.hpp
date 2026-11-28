#pragma once
#include <cstdint>

namespace vehicle_ids {
constexpr uint8_t TR_SELF  = 0;   // 自家 TR
constexpr uint8_t TR_OTHER = 1;   // 别家 TR
constexpr uint8_t BR_OTHER = 2;   // 别家 BR
}

// 没什么额外的作用 放在其他地方也一样 不过放在这里好维护一点 作为一个统一的约定   