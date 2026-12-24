#pragma once
// internal/log: Tesla's logger, with the output left to the application.

namespace tesla::log {

enum class Level { ERROR, WARNING, INFO, DEBUG };
using Handler = void (*)(Level level, const char *message);

/// Messages are dropped until a handler is set. The handler runs on the worker thread.
void SetHandler(Handler handler, Level level);
bool Enabled(Level level);
void Printf(Level level, const char *format, ...) __attribute__((format(printf, 2, 3)));

}  // namespace tesla::log

// Macros, so that arguments (often hex dumps) are not built for disabled levels
#define TESLA_LOG(level, ...) \
  do { \
    if (::tesla::log::Enabled(::tesla::log::Level::level)) \
      ::tesla::log::Printf(::tesla::log::Level::level, __VA_ARGS__); \
  } while (false)
#define LOG_ERROR(...) TESLA_LOG(ERROR, __VA_ARGS__)
#define LOG_WARNING(...) TESLA_LOG(WARNING, __VA_ARGS__)
#define LOG_INFO(...) TESLA_LOG(INFO, __VA_ARGS__)
#define LOG_DEBUG(...) TESLA_LOG(DEBUG, __VA_ARGS__)
