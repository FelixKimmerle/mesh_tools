#pragma once
// Lightweight benchmarking: where does the time go, how much memory is used.
//
//   {
//       profile::Scope scope("assemble V");   // nested scopes give "solve/assemble V"
//       ...
//   }
//   profile::record_memory("H-matrix V", bytes);
//   std::cout << profile::report();           // table of all sections
//
// Every section records the wall time, the number of calls and the resident memory of the
// process (RSS) when it ends, so the growth of memory can be attributed to a step. Data
// structures report their own size with record_memory (matrices, H-matrices). Scopes
// opened on worker threads are not nested (they are recorded under their own name).
#include <cstddef>
#include <string>
#include <vector>

namespace mesh_tools::bem::profile
{

struct Section
{
    std::string name; // nested path, e.g. "eddy3d/assemble/EFIE"
    double seconds = 0;
    long calls = 0;
    double rss_mb_after = 0;  // resident memory when the section ended last
    double rss_growth_mb = 0; // sum over calls of (RSS at end - RSS at start)
    double rss_peak_mb = 0;   // highest RSS seen while the section ran (sampled every few ms)
};

struct MemoryRecord
{
    std::string name;
    double megabytes = 0;
};

class Scope
{
  public:
    explicit Scope(std::string name);
    ~Scope();
    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;

  private:
    std::string path_;
    double start_seconds_;
    double start_rss_mb_;
    int slot_ = -1; // entry in the sampler's table of running sections
};

void record_memory(const std::string& name, std::size_t bytes);

double current_rss_mb(); // resident set size of the process (Linux: /proc/self/status)
double peak_rss_mb();    // high water mark (VmHWM)

std::vector<Section> sections();
std::vector<MemoryRecord> memory_records();
std::string report();      // human readable table
std::string report_json(); // the same as JSON
void reset();

} // namespace mesh_tools::bem::profile
