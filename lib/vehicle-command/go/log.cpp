#include "go/log.h"

#include <cstdarg>
#include <cstdio>

namespace tesla::log {

namespace {
Handler g_handler = nullptr;
Level g_level = Level::ERROR;
}  // namespace

void SetHandler(Handler handler, Level level) {
  g_level = level;
  g_handler = handler;
}

bool Enabled(Level level) { return g_handler != nullptr && level <= g_level; }

void Printf(Level level, const char *format, ...) {
  char buffer[256];  // long hex dumps are cut
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  g_handler(level, buffer);
}

}  // namespace tesla::log
