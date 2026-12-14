// SPDX-License-Identifier: GPL-3.0-or-later

// Host CPU topology detection and scheduling hints for heterogeneous arm64 SoCs,
// including all-big 2+6 Qualcomm Oryon (Snapdragon 8 Elite / Xiaomi 15: 6x Perf + 2x Prime)
// as well as conventional big.LITTLE layouts.
#pragma once
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <dirent.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <unistd.h>

#include <atomic>

namespace idroid::cpu_topo {

enum class ProcessTier : int {
  kBackground = -1,
  kDefault = 0,
  kRealtimeMedia = 1,
  kCompositor = 2,
};

struct Topology {
  bool all_big_2plus6 = false;  // e.g. Snapdragon 8 Elite: 2x Prime (4.32 GHz) + 6x Perf (3.53 GHz)
  bool has_p_cores = false;     // conventional big.LITTLE with >= 4 non-efficiency CPUs
  bool has_inherited = false;
  cpu_set_t inherited_mask{};
  cpu_set_t prime_mask{};       // fastest cluster (cpu6-7 on 8 Elite)
  cpu_set_t perf_mask{};        // lower cluster on 2+6 (cpu0-5 on 8 Elite)
  cpu_set_t p_mask{};           // all clusters faster than slowest on big.LITTLE
  int prime_cpus = 0;
  int perf_cpus = 0;
  int p_cpus = 0;

  static const Topology& get() {
    static const Topology topo = detect();
    return topo;
  }

 private:
  static Topology detect() {
    Topology t{};
    if (sched_getaffinity(0, sizeof t.inherited_mask, &t.inherited_mask) == 0 &&
        CPU_COUNT(&t.inherited_mask) > 0) {
      t.has_inherited = true;
    }

    struct Pol {
      long khz;
      cpu_set_t mask;
      int count;
    };
    Pol pols[16]{};
    int npol = 0;
    long min_khz = 0, max_khz = 0;

    if (DIR* d = opendir("/sys/devices/system/cpu/cpufreq")) {
      while (dirent* e = readdir(d)) {
        if (strncmp(e->d_name, "policy", 6) != 0 || npol >= 16) continue;
        char path[256], buf[256];
        snprintf(path, sizeof path, "/sys/devices/system/cpu/cpufreq/%s/cpuinfo_max_freq", e->d_name);
        FILE* f = fopen(path, "r");
        if (!f) continue;
        long khz = 0;
        if (fscanf(f, "%ld", &khz) != 1) khz = 0;
        fclose(f);
        if (khz <= 0) continue;

        snprintf(path, sizeof path, "/sys/devices/system/cpu/cpufreq/%s/related_cpus", e->d_name);
        f = fopen(path, "r");
        if (!f) continue;
        size_t n = fread(buf, 1, sizeof buf - 1, f);
        fclose(f);
        buf[n] = '\0';

        CPU_ZERO(&pols[npol].mask);
        pols[npol].khz = khz;
        const char* p = buf;
        while (*p) {
          while (*p == ' ' || *p == ',' || *p == '\t' || *p == '\n' || *p == '\r') ++p;
          if (!*p) break;
          char* end = nullptr;
          long a = strtol(p, &end, 10);
          if (end == p) break;
          p = end;
          long b = (*p == '-') ? strtol(p + 1, &end, 10) : a;
          if (*p == '-' && end > p + 1) p = end;
          for (long c = a; c <= b && c >= 0 && c < CPU_SETSIZE; ++c) {
            if (!CPU_ISSET(static_cast<int>(c), &pols[npol].mask)) {
              CPU_SET(static_cast<int>(c), &pols[npol].mask);
              ++pols[npol].count;
            }
          }
        }
        if (pols[npol].count > 0) {
          if (min_khz == 0 || khz < min_khz) min_khz = khz;
          if (khz > max_khz) max_khz = khz;
          ++npol;
        }
      }
      closedir(d);
    }

    if (npol < 2 || max_khz <= min_khz + min_khz / 10) return t;

    CPU_ZERO(&t.prime_mask);
    CPU_ZERO(&t.perf_mask);
    CPU_ZERO(&t.p_mask);
    for (int i = 0; i < npol; ++i) {
      if (pols[i].khz >= max_khz - max_khz / 20) {
        CPU_OR(&t.prime_mask, &t.prime_mask, &pols[i].mask);
      } else if (pols[i].khz <= min_khz + min_khz / 20) {
        CPU_OR(&t.perf_mask, &t.perf_mask, &pols[i].mask);
      }
      if (pols[i].khz > min_khz + min_khz / 20) {
        CPU_OR(&t.p_mask, &t.p_mask, &pols[i].mask);
      }
    }
    t.prime_cpus = CPU_COUNT(&t.prime_mask);
    t.perf_cpus = CPU_COUNT(&t.perf_mask);
    t.p_cpus = CPU_COUNT(&t.p_mask);
    // All-big 2+6 topology (Snapdragon 8 Elite / Oryon): two clusters, base cluster >= 3.0 GHz,
    // >= 2 Prime cores and >= 4 Performance cores.
    t.all_big_2plus6 = (npol == 2 && min_khz >= 3000000L && t.prime_cpus >= 2 && t.perf_cpus >= 4);
    t.has_p_cores = (t.p_cpus >= 4);
    return t;
  }
};

inline std::atomic<int>& process_tier_storage() {
  static std::atomic<int> tier{static_cast<int>(ProcessTier::kDefault)};
  return tier;
}

inline ProcessTier process_tier() {
  return static_cast<ProcessTier>(process_tier_storage().load(std::memory_order_relaxed));
}

inline void set_nice(int nice_val) {
  // Android app processes may clamp negative nice under RLIMIT_NICE; ignore EACCES cleanly.
  (void)setpriority(PRIO_PROCESS, 0, nice_val);
}

inline void apply_mask(const cpu_set_t& want) {
  const Topology& t = Topology::get();
  cpu_set_t eff{};
  if (t.has_inherited) {
    CPU_AND(&eff, &want, &t.inherited_mask);
  } else {
    cpu_set_t cur{};
    if (sched_getaffinity(0, sizeof cur, &cur) != 0) return;
    CPU_AND(&eff, &want, &cur);
  }
  if (CPU_COUNT(&eff) > 0) (void)sched_setaffinity(0, sizeof eff, &eff);
}

inline void restore_affinity() {
  const Topology& t = Topology::get();
  if (t.has_inherited) (void)sched_setaffinity(0, sizeof t.inherited_mask, &t.inherited_mask);
}

// Pin a latency-critical single-frame pipeline thread (e.g. show_swaps) to the Prime cluster
// on Oryon 2+6 or the P-cores on conventional big.LITTLE, and elevate its priority.
inline void boost_prime(int nice_val) {
  set_nice(nice_val);
  const Topology& t = Topology::get();
  if (t.all_big_2plus6) apply_mask(t.prime_mask);
  else if (t.has_p_cores) apply_mask(t.p_mask);
}

// Elevate priority for interactive I/O threads (e.g. touch_main) without starving Prime cores
// on 2+6 topologies where all 8 cores are big Oryon cores.
inline void boost_interactive(int nice_val) {
  set_nice(nice_val);
  const Topology& t = Topology::get();
  if (!t.all_big_2plus6 && t.has_p_cores) apply_mask(t.p_mask);
}

inline bool name_in(const char* name, const char* const* list) {
  for (const char* const* p = list; *p; ++p)
    if (strcmp(name, *p) == 0) return true;
  return false;
}

// Classify a freshly exec'd guest image so interactive compositor/media daemons take priority
// and noisy background indexing/analytics daemons stay off the 2x4.32 GHz Prime cluster.
inline void apply_process_profile(const char* exe_name) {
  if (!exe_name || !*exe_name) return;
  static constexpr const char* kCompositor[] = {
      "backboardd", "SpringBoard", "WindowServer", nullptr,
  };
  static constexpr const char* kRealtimeMedia[] = {
      "mediaserverd", "audiomxd", "runningboardd", "cameracaptured",
      "coreaudiod",   "CoreAudio", "CAReportingService", nullptr,
  };
  static constexpr const char* kBackground[] = {
      "mds",
      "mds_stores",
      "mdworker",
      "mdworker_shared",
      "photoanalysisd",
      "mediaanalysisd",
      "duetexpertd",
      "suggestd",
      "triald",
      "cloudd",
      "backupd",
      "analyticsd",
      "biomesyncd",
      "coreduetd",
      "intelligenceplatformd",
      "knowledge-agent",
      "parsecd",
      "siriknowledged",
      "siriinferenced",
      "proactived",
      "spotlightknowledged",
      "ReportCrash",
      "osanalyticshelper",
      "symptomsd",
      nullptr,
  };

  const Topology& t = Topology::get();
  if (name_in(exe_name, kCompositor)) {
    process_tier_storage().store(static_cast<int>(ProcessTier::kCompositor), std::memory_order_relaxed);
    restore_affinity();
    set_nice(-8);
  } else if (name_in(exe_name, kRealtimeMedia)) {
    process_tier_storage().store(static_cast<int>(ProcessTier::kRealtimeMedia), std::memory_order_relaxed);
    restore_affinity();
    set_nice(-4);
  } else if (name_in(exe_name, kBackground)) {
    process_tier_storage().store(static_cast<int>(ProcessTier::kBackground), std::memory_order_relaxed);
    set_nice(10);
    if (t.all_big_2plus6) apply_mask(t.perf_mask);
  } else {
    process_tier_storage().store(static_cast<int>(ProcessTier::kDefault), std::memory_order_relaxed);
    restore_affinity();
    set_nice(0);
  }
}

// Map Darwin workqueue/workloop QoS upcall flags onto Linux thread nice values, only issuing
// setpriority() when the target nice changes for this worker.
inline void apply_worker_qos(uint32_t upcall_flags, int& cached_nice) {
  const ProcessTier tier = process_tier();
  int want = 0;
  if (tier == ProcessTier::kBackground) {
    want = 10;
  } else if (upcall_flags & 0x00004000u /* WQ_FLAG_THREAD_PRIO_QOS */) {
    const uint32_t qos = upcall_flags & 0xfffu;
    if (qos >= 6) {  // USER_INTERACTIVE
      want = (tier == ProcessTier::kCompositor) ? -8 : -6;
    } else if (qos == 5) {  // USER_INITIATED
      want = (tier == ProcessTier::kCompositor) ? -4 : -2;
    } else if (qos == 2) {  // UTILITY
      want = 4;
    } else if (qos == 1) {  // BACKGROUND
      want = 10;
    } else {  // DEFAULT (4) / LEGACY (3)
      want = (tier == ProcessTier::kCompositor) ? -2 : 0;
    }
  } else {
    // Event manager thread (no explicit QoS bit)
    want = (tier == ProcessTier::kCompositor) ? -6 : -2;
  }
  if (want != cached_nice) {
    set_nice(want);
    cached_nice = want;
  }
}

// Brief TTAS spin helper for microsecond kernel spinlocks (replaces immediate sched_yield()).
inline void cpu_relax() {
#if defined(__aarch64__)
  asm volatile("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
  __builtin_ia32_pause();
#endif
}

inline void spin_lock_atomic(std::atomic<int>& lock) {
  if (__builtin_expect(lock.exchange(1, std::memory_order_acquire) == 0, 1)) return;
  int spins = 0;
  for (;;) {
    while (lock.load(std::memory_order_relaxed) != 0) {
      if (++spins < 64) {
        cpu_relax();
      } else {
        sched_yield();
        spins = 0;
      }
    }
    if (lock.exchange(1, std::memory_order_acquire) == 0) return;
  }
}

}  // namespace idroid::cpu_topo
