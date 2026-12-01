#pragma once
#include <memory>
#include "utils/fmt_eigen.hpp"
#include <source_location>
#include <string>
#include <string_view>
#include <spdlog/common.h>
#include <spdlog/sinks/rotating_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

namespace logger {
// info 结构体（接受 logger）
template <typename... Args>
struct info {
    constexpr info(const std::shared_ptr<spdlog::logger>& log,
                   fmt::format_string<Args...> fmt,
                   Args&&... args,
                   std::source_location loc = std::source_location::current()) 
    {
        log->log(spdlog::source_loc{loc.file_name(),
                                    static_cast<int>(loc.line()),
                                    loc.function_name()},
                 spdlog::level::info,
                 fmt,
                 std::forward<Args>(args)...);
    }
};
template <typename... Args>
info(const std::shared_ptr<spdlog::logger>&,
     fmt::format_string<Args...> fmt,
     Args&&... args) -> info<Args...>;

template <typename... Args>
struct warn {
    constexpr warn(const std::shared_ptr<spdlog::logger>& log,
                   fmt::format_string<Args...> fmt,
                   Args&&... args,
                   std::source_location loc = std::source_location::current()) 
    {
        log->log(spdlog::source_loc{loc.file_name(),
                                    static_cast<int>(loc.line()),
                                    loc.function_name()},
                 spdlog::level::warn,
                 fmt,
                 std::forward<Args>(args)...);
    }
};
template <typename... Args>
warn(const std::shared_ptr<spdlog::logger>&,
     fmt::format_string<Args...> fmt,
     Args&&... args) -> warn<Args...>;


template <typename... Args>
struct error {
    constexpr error(const std::shared_ptr<spdlog::logger>& log,
                   fmt::format_string<Args...> fmt,
                   Args&&... args,
                   std::source_location loc = std::source_location::current()) 
    {
        log->log(spdlog::source_loc{loc.file_name(),
                                    static_cast<int>(loc.line()),
                                    loc.function_name()},
                 spdlog::level::err,
                 fmt,
                 std::forward<Args>(args)...);
    }
};
template <typename... Args>
error(const std::shared_ptr<spdlog::logger>&,
     fmt::format_string<Args...> fmt,
     Args&&... args) -> error<Args...>;

template <typename... Args>
struct debug {
    constexpr debug(const std::shared_ptr<spdlog::logger>& log,
                   fmt::format_string<Args...> fmt,
                   Args&&... args,
                   std::source_location loc = std::source_location::current()) 
    {
        log->log(spdlog::source_loc{loc.file_name(),
                                    static_cast<int>(loc.line()),
                                    loc.function_name()},
                 spdlog::level::debug,
                 fmt,
                 std::forward<Args>(args)...);
    }
};
template <typename... Args>
debug(const std::shared_ptr<spdlog::logger>&,
     fmt::format_string<Args...> fmt,
     Args&&... args) -> debug<Args...>;
    
#define LOG_INFO(logger, ...) SPDLOG_LOGGER_INFO(logger, __VA_ARGS__)
#define LOG_WARN(logger, ...) SPDLOG_LOGGER_WARN(logger, __VA_ARGS__)
#define LOG_ERROR(logger, ...) SPDLOG_LOGGER_ERROR(logger, __VA_ARGS__)
#define LOG_DEBUG(logger, ...) SPDLOG_LOGGER_DEBUG(logger, __VA_ARGS__)

namespace detail {
    void register_managed_logger(const std::shared_ptr<spdlog::logger>& log);
} // namespace detail

// 创建带整行颜色的 logger（终端 stdout 整行按级别着色）
inline std::shared_ptr<spdlog::logger> create_colored_logger(const std::string& name) {
    auto logger = spdlog::stdout_color_mt(name);
    //logger->set_pattern("%^ [%m-%d %H:%M:%S.%e] [%n] [%l] %v %$");
    logger->set_pattern("%^[%m-%d %H:%M:%S.%e] [%n] [%l] [%s:%#] %v%$");
    detail::register_managed_logger(logger);
    return logger;
}


inline std::shared_ptr<spdlog::logger> Parameter = create_colored_logger("Parameter");
inline std::shared_ptr<spdlog::logger> SlidingMap =create_colored_logger("SlidingMap");
inline std::shared_ptr<spdlog::logger> ProbMap =create_colored_logger("ProbMap");
inline std::shared_ptr<spdlog::logger> CounterMap = create_colored_logger("CounterMap");
inline std::shared_ptr<spdlog::logger> InfMap = create_colored_logger("InfMap");
inline std::shared_ptr<spdlog::logger> FreeCntMap = create_colored_logger("FreeCntMap");
inline std::shared_ptr<spdlog::logger> ESDFMap = create_colored_logger("ESDFMap");
inline std::shared_ptr<spdlog::logger> ROGMap = create_colored_logger("ROGMap");
inline std::shared_ptr<spdlog::logger> MaMap = create_colored_logger("MaMap");
inline std::shared_ptr<spdlog::logger> GirdMap2D = create_colored_logger("GirdMap2D");

// 使用该函数创建所有 logger
inline std::shared_ptr<spdlog::logger> bt_replan = create_colored_logger("bt_replan");
inline std::shared_ptr<spdlog::logger> fsm_replan = create_colored_logger("fsm_replan");
inline std::shared_ptr<spdlog::logger> planning = create_colored_logger("path_planning");
inline std::shared_ptr<spdlog::logger> traj_opt = create_colored_logger("traj_optimize");
inline std::shared_ptr<spdlog::logger> ros2 = create_colored_logger("plan_ros2_node");
inline std::shared_ptr<spdlog::logger> controller = create_colored_logger("controller");
inline std::shared_ptr<spdlog::logger> timer = create_colored_logger("timer");
// extern std::shared_ptr<spdlog::logger> file_logger =
// spdlog::rotating_logger_mt(
//     "file_logger", "logs/app.log", 1024 * 1024 * 5, 3);

// 同步纯文本分 logger 文件落盘配置：
// - 目录规则：<root_dir>/logYYYYMMDDHHMM/<logger_name>.log（本地时间；同分钟冲突自动追加 _01/_02）。
// - 懒创建：单个 logger 首次产生通过级别过滤的日志时才建目录并打开对应 .log，未触发 logger 不建空文件。
// - 输出格式：终端 stdout 保持整行按级别着色；.log 文件保存干净纯文本（不含 ANSI 转义码），且仅作用于 logger.hpp 纳管的 logger。
// - 并发契约：须在启动期多线程回调开始前调用一次；重复调用为幂等空操作。
// - 失败降级：目录不可写或 I/O 失败不抛未捕获异常，仅打印一次 stderr 告警并退化为仅终端输出。
struct FileLogOptions {
    bool enabled {true};
    std::string root_dir {"logs"};
    spdlog::level::level_enum console_level {spdlog::level::info};
    spdlog::level::level_enum file_level {spdlog::level::info};
    spdlog::level::level_enum flush_on_level {spdlog::level::warn};
};

// 解析日志级别字符串（不区分大小写，支持 trace/debug/info/warn/warning/err/error/critical/off）；非法值抛 invalid_argument。
spdlog::level::level_enum parse_log_level(std::string_view level_name);

// 从 planner.yaml 的 logger 节加载文件日志配置（logger 节或其子键缺失时回退默认值；字段值非法时抛 invalid_argument）。
FileLogOptions load_file_log_options(const std::string& yaml_path);

// 为 logger.hpp 创建并纳管的全部 logger 挂载同步纯文本文件 sink；成功启用返回 true，关闭或初始化失败返回 false。
bool init_file_logging(const FileLogOptions& options = {});

// 返回本次运行解析出的日志目录路径（未启用文件日志时为空字符串）。
std::string current_log_dir();

// 刷新全部日志缓冲并停止定期刷新线程（建议在进程退出前调用）。
void shutdown_logging();

} // namespace logger