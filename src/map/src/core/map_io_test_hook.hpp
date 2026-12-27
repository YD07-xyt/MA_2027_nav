#pragma once

#include <string_view>

namespace ma_map::detail {

// 仅离线自检使用：当前线程在指定保存阶段返回 true 可模拟失败（stage="commit"/"rollback"）。空回调关闭。
using MapIOSaveFaultHook = bool (*)(std::string_view stage, std::string_view target);
auto setMapIOSaveFaultHookForTest(MapIOSaveFaultHook hook) -> MapIOSaveFaultHook;

} // namespace ma_map::detail
