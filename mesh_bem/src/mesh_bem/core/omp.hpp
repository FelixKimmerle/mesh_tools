#pragma once
// OpenMP runtime functions, or serial stand-ins when built without OpenMP (--no-openmp, or the
// Windows cross build, whose sysroot has no OpenMP runtime). The `#pragma omp` lines are ignored
// by the compiler then; only the direct calls need these.
#ifdef _OPENMP
#include <omp.h>
#else
inline int omp_get_max_threads()
{
    return 1;
}
inline int omp_get_thread_num()
{
    return 0;
}
inline void omp_set_num_threads(int)
{
}
#endif
