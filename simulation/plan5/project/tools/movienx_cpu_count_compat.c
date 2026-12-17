/*
 * Movie NX 15.1 starts CPU-shader workers according to the host CPU count.
 * On the 512-CPU validation host it creates hundreds of threads and crashes
 * inside libUnigine before GPU discovery.  This process-local preload shim
 * caps only the CPU-count queries seen by Movie NX; it does not change host
 * affinity, CarMaker, ROS, or GPU selection.
 */

#define _GNU_SOURCE

#include <dlfcn.h>
#include <errno.h>
#include <stdlib.h>
#include <sys/sysinfo.h>
#include <unistd.h>


static long (*real_sysconf_fn)(int);
static int (*real_get_nprocs_fn)(void);
static int (*real_get_nprocs_conf_fn)(void);
static long cpu_limit;


static long
cap_cpu_count(long value)
{
    return cpu_limit > 0 && value > cpu_limit ? cpu_limit : value;
}


__attribute__((constructor)) static void
initialize_cpu_count_compat(void)
{
    real_sysconf_fn = (long (*)(int))dlsym(RTLD_NEXT, "sysconf");
    real_get_nprocs_fn = (int (*)(void))dlsym(RTLD_NEXT, "get_nprocs");
    real_get_nprocs_conf_fn =
        (int (*)(void))dlsym(RTLD_NEXT, "get_nprocs_conf");

    const char *value = getenv("MOVIENX_CPU_LIMIT");
    if (value == NULL || value[0] == '\0') {
        return;
    }
    errno = 0;
    char *end = NULL;
    const long parsed = strtol(value, &end, 10);
    if (errno == 0 && end != value && *end == '\0' &&
        parsed >= 1 && parsed <= 256) {
        cpu_limit = parsed;
    }
}


long
sysconf(int name)
{
    if (real_sysconf_fn == NULL) {
        real_sysconf_fn = (long (*)(int))dlsym(RTLD_NEXT, "sysconf");
    }
    const long value = real_sysconf_fn != NULL ? real_sysconf_fn(name) : -1;
    if (name == _SC_NPROCESSORS_ONLN || name == _SC_NPROCESSORS_CONF) {
        return cap_cpu_count(value);
    }
    return value;
}


int
get_nprocs(void)
{
    if (real_get_nprocs_fn == NULL) {
        real_get_nprocs_fn = (int (*)(void))dlsym(RTLD_NEXT, "get_nprocs");
    }
    const int value = real_get_nprocs_fn != NULL
        ? real_get_nprocs_fn() : (int)sysconf(_SC_NPROCESSORS_ONLN);
    return (int)cap_cpu_count(value);
}


int
get_nprocs_conf(void)
{
    if (real_get_nprocs_conf_fn == NULL) {
        real_get_nprocs_conf_fn =
            (int (*)(void))dlsym(RTLD_NEXT, "get_nprocs_conf");
    }
    const int value = real_get_nprocs_conf_fn != NULL
        ? real_get_nprocs_conf_fn() : (int)sysconf(_SC_NPROCESSORS_CONF);
    return (int)cap_cpu_count(value);
}
