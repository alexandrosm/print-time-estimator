// Prints how many seconds Bambu Studio thinks that a G-code file takes, going by its own code.
#include "libslic3r/libslic3r.h"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include <cstdio>

using namespace Slic3r;

namespace Slic3r {
// Belongs to a part that isn't built here.
struct LogSinkBackend { static bool is_consuming_on_this_thread(); };
bool LogSinkBackend::is_consuming_on_this_thread() { return false; }
}

int main(int, char **argv) {
  GCodeProcessor processor;
  GCodeProcessor::s_IsBBLPrinter = true;
  processor.process_file(argv[1]);
  printf("%.6f\n", processor.get_time(PrintEstimatedStatistics::ETimeMode::Normal));
}
