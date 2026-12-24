#include <cstdarg>
#include <cstring>

#include "go/log.h"
#include "testing.h"

// Usage: CAR=<the simulated car> vehicle_command_test [part of a test name]. Set LOG=1 to see the library's log.
int main(int argc, char **argv) {
  setvbuf(stdout, nullptr, _IOLBF, 0);
  if (std::getenv("CAR") == nullptr) {
    std::printf("Set CAR to the simulated car. test/upstream/generate.sh builds it\n");
    return 1;
  }
  if (std::getenv("LOG") != nullptr)
    tesla::log::SetHandler([](tesla::log::Level, const char *message) { std::printf("    log: %s\n", message); },
                           tesla::log::Level::DEBUG);
  int run = 0, failed = 0;
  for (const auto &test : tesla::testing::Tests()) {
    if (argc > 1 && std::strstr(test.name, argv[1]) == nullptr)
      continue;
    const int before = tesla::testing::failures;
    const auto start = tesla::go::Now();
    test.run();
    const bool ok = tesla::testing::failures == before;
    std::printf("%s %s (%lld ms)\n", ok ? "ok  " : "FAIL", test.name,
                (long long) (tesla::go::Since(start) / tesla::go::milliseconds(1)));
    run++;
    failed += !ok;
  }
  std::printf("%d tests, %d failed\n", run, failed);
  return failed != 0 || run == 0;
}
