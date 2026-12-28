#pragma once

#include <cstdint>

namespace ma_map {

// 地图运行模式：
// - MAPPING    : 建图模式（允许按块动态扩图、越界 FREE、保存仅导出已探索三态图）
// - NAVIGATION : 导航模式（固定静态图边界、越界 OCCUPIED 虚拟墙、动态障碍仅在图内生效）
enum class MapMode : uint8_t {
    MAPPING = 0,
    NAVIGATION = 1,
};

} // namespace ma_map
