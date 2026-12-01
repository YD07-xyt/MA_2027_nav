#include "utils/logger.hpp"

#include <spdlog/details/file_helper.h>
#include <spdlog/sinks/base_sink.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unistd.h>
#include <utility>
#include <vector>

namespace logger {

namespace {

    constexpr const char* kFileLogPattern = "[%m-%d %H:%M:%S.%e] [%n] [%l] [%s:%#] %v";

    struct ManagedRegistry {
        std::mutex mtx;
        std::vector<std::weak_ptr<spdlog::logger>> loggers;
    };

    ManagedRegistry& managed_registry() {
        static ManagedRegistry registry;
        return registry;
    }

    // 若日志正文中混入了 ANSI CSI 转义序列（如 \x1b[32m），剥离之以保证 .log 始终为干净纯文本。
    void strip_ansi_sequences(const spdlog::memory_buf_t& src, spdlog::memory_buf_t& dest) {
        const char* data = src.data();
        const size_t n = src.size();
        dest.reserve(n);

        size_t i = 0;
        while (i < n) {
            if (data[i] == '\x1b' && i + 1 < n && data[i + 1] == '[') {
                size_t j = i + 2;
                while (j < n && (data[j] < '@' || data[j] > '~')) {
                    ++j;
                }
                if (j < n) {
                    i = j + 1;
                    continue;
                }
            }
            dest.push_back(data[i]);
            ++i;
        }
    }

    // 同步纯文本文件 sink（懒创建；异常时降级禁用文件写，不中断主流程）。
    class LazyPlainFileSink final: public spdlog::sinks::base_sink<std::mutex> {
    public:
        explicit LazyPlainFileSink(std::filesystem::path file_path): file_path_(std::move(file_path)) {}

    protected:
        void sink_it_(const spdlog::details::log_msg& msg) override {
            if (failed_) {
                return;
            }
            if (!opened_ && !open_locked_()) {
                return;
            }

            spdlog::memory_buf_t formatted;
            this->formatter_->format(msg, formatted);

            try {
                if (std::memchr(formatted.data(), '\x1b', formatted.size()) == nullptr) {
                    file_helper_.write(formatted);
                } else {
                    spdlog::memory_buf_t cleaned;
                    strip_ansi_sequences(formatted, cleaned);
                    file_helper_.write(cleaned);
                }
            } catch (const std::exception& e) {
                handle_io_error_locked_(e.what());
            }
        }

        void flush_() override {
            if (!opened_ || failed_) {
                return;
            }
            try {
                file_helper_.flush();
            } catch (const std::exception& e) {
                handle_io_error_locked_(e.what());
            }
        }

    private:
        bool open_locked_() {
            try {
                const auto parent = file_path_.parent_path();
                if (!parent.empty()) {
                    std::error_code ec;
                    std::filesystem::create_directories(parent, ec);
                    if (ec) {
                        handle_io_error_locked_(ec.message().c_str());
                        return false;
                    }
                }
                file_helper_.open(file_path_.string(), false);
                opened_ = true;
                return true;
            } catch (const std::exception& e) {
                handle_io_error_locked_(e.what());
                return false;
            }
        }

        void handle_io_error_locked_(const char* reason) {
            failed_ = true;
            opened_ = false;
            file_helper_.close();
            std::fprintf(stderr, "[logger] File logging disabled for '%s': %s\n", file_path_.c_str(), reason);
        }

        std::filesystem::path file_path_;
        spdlog::details::file_helper file_helper_;
        bool opened_ {false};
        bool failed_ {false};
    };

    std::filesystem::path make_unique_run_dir(const std::filesystem::path& root_dir) {
        const auto now = std::chrono::system_clock::now();
        const std::time_t now_t = std::chrono::system_clock::to_time_t(now);
        std::tm local_tm {};
        ::localtime_r(&now_t, &local_tm);

        std::ostringstream oss;
        oss << "log" << std::put_time(&local_tm, "%Y%m%d%H%M");
        const std::string base_name = oss.str();

        std::error_code ec;
        std::filesystem::path candidate = root_dir / base_name;
        if (!std::filesystem::exists(candidate, ec) && !ec) {
            return candidate;
        }

        for (int idx = 1; idx <= 99; ++idx) {
            std::ostringstream suffix;
            suffix << base_name << "_" << std::setw(2) << std::setfill('0') << idx;
            candidate = root_dir / suffix.str();
            ec.clear();
            if (!std::filesystem::exists(candidate, ec) && !ec) {
                return candidate;
            }
        }

        return root_dir / (base_name + "_" + std::to_string(static_cast<long>(::getpid())));
    }

    std::mutex g_log_init_mtx;
    bool g_log_initialized = false;
    bool g_file_logging_active = false;
    std::string g_run_dir;

} // namespace

namespace detail {

    void register_managed_logger(const std::shared_ptr<spdlog::logger>& log) {
        if (!log || log->name().empty()) {
            return;
        }
        auto& reg = managed_registry();
        std::lock_guard<std::mutex> lock(reg.mtx);
        for (const auto& weak_log: reg.loggers) {
            if (auto existing = weak_log.lock(); existing && existing.get() == log.get()) {
                return;
            }
        }
        reg.loggers.emplace_back(log);
    }

} // namespace detail

spdlog::level::level_enum parse_log_level(std::string_view level_name) {
    std::string lowered;
    lowered.reserve(level_name.size());
    for (unsigned char ch: level_name) {
        lowered.push_back(static_cast<char>(std::tolower(ch)));
    }

    if (lowered == "trace") return spdlog::level::trace;
    if (lowered == "debug") return spdlog::level::debug;
    if (lowered == "info") return spdlog::level::info;
    if (lowered == "warn" || lowered == "warning") return spdlog::level::warn;
    if (lowered == "err" || lowered == "error") return spdlog::level::err;
    if (lowered == "critical") return spdlog::level::critical;
    if (lowered == "off") return spdlog::level::off;

    throw std::invalid_argument(
        "logger.level invalid: '" + std::string(level_name) + "' (expected trace/debug/info/warn/error/critical/off)"
    );
}

FileLogOptions load_file_log_options(const std::string& yaml_path) {
    FileLogOptions options;
    const YAML::Node config = YAML::LoadFile(yaml_path);
    const YAML::Node log_node = config["logger"];
    if (!log_node || !log_node.IsDefined() || log_node.IsNull()) {
        return options;
    }
    if (!log_node.IsMap()) {
        throw std::invalid_argument("logger section in YAML must be a map");
    }

    if (log_node["enable"]) {
        options.enabled = log_node["enable"].as<bool>();
    }
    if (log_node["dir"]) {
        options.root_dir = log_node["dir"].as<std::string>();
    }
    if (log_node["level"]) {
        options.file_level = parse_log_level(log_node["level"].as<std::string>());
    }
    if (options.enabled && options.root_dir.empty()) {
        throw std::invalid_argument("logger.dir must not be empty when logger.enable is true");
    }
    return options;
}

bool init_file_logging(const FileLogOptions& options) {
    std::lock_guard<std::mutex> lock(g_log_init_mtx);
    if (g_log_initialized) {
        return g_file_logging_active;
    }
    g_log_initialized = true;

    if (!options.enabled || options.file_level == spdlog::level::off) {
        g_file_logging_active = false;
        g_run_dir.clear();
        return false;
    }
    if (options.root_dir.empty()) {
        std::fprintf(stderr, "[logger] File logging disabled: empty root_dir\n");
        g_file_logging_active = false;
        g_run_dir.clear();
        return false;
    }

    try {
        const std::filesystem::path run_dir = make_unique_run_dir(std::filesystem::path(options.root_dir));
        const auto effective_level = std::min(options.console_level, options.file_level);

        std::vector<std::shared_ptr<spdlog::logger>> targets;
        {
            auto& reg = managed_registry();
            std::lock_guard<std::mutex> reg_lock(reg.mtx);
            targets.reserve(reg.loggers.size());
            for (const auto& weak_log: reg.loggers) {
                if (auto log = weak_log.lock(); log && !log->name().empty()) {
                    targets.push_back(std::move(log));
                }
            }
        }

        for (const auto& log: targets) {
            for (const auto& existing_sink: log->sinks()) {
                if (existing_sink) {
                    existing_sink->set_level(options.console_level);
                }
            }
            auto file_sink = std::make_shared<LazyPlainFileSink>(run_dir / (log->name() + ".log"));
            file_sink->set_pattern(kFileLogPattern);
            file_sink->set_level(options.file_level);
            log->sinks().push_back(std::move(file_sink));
            log->set_level(effective_level);
            log->flush_on(options.flush_on_level);
        }

        spdlog::flush_every(std::chrono::seconds(2));
        g_run_dir = run_dir.string();
        g_file_logging_active = true;
        return true;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[logger] Failed to initialize file logging: %s\n", e.what());
        g_file_logging_active = false;
        g_run_dir.clear();
        return false;
    }
}

std::string current_log_dir() {
    std::lock_guard<std::mutex> lock(g_log_init_mtx);
    return g_run_dir;
}

void shutdown_logging() {
    spdlog::shutdown();
}

} // namespace logger
