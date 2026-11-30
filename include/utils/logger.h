#pragma once

#include <fmt/format.h>
#include <cstdio>

/// @brief 输出信息级日志
#define LOG_INFO(...) do { fmt::print(stderr, "[INFO] "); fmt::print(stderr, __VA_ARGS__); fmt::print(stderr, "\n"); } while (0)
/// @brief 输出警告级日志
#define LOG_WARN(...) do { fmt::print(stderr, "[WARN] "); fmt::print(stderr, __VA_ARGS__); fmt::print(stderr, "\n"); } while (0)
/// @brief 输出错误级日志
#define LOG_ERROR(...) do { fmt::print(stderr, "[ERROR] "); fmt::print(stderr, __VA_ARGS__); fmt::print(stderr, "\n"); } while (0)
/// @brief 输出调试级日志
#define LOG_DEBUG(...) do { fmt::print(stderr, "[DEBUG] "); fmt::print(stderr, __VA_ARGS__); fmt::print(stderr, "\n"); } while (0)
