// Copyright 2026 Duatic AG
//
// Redistribution and use in source and binary forms, with or without modification, are permitted provided that
// the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice, this list of conditions, and
//    the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions, and
//    the following disclaimer in the documentation and/or other materials provided with the distribution.
//
// 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or
//    promote products derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED
// WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
// ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
// TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
// HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
// NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#pragma once

#include <dirent.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "duatic_helper_msgs/msg/system_stats.hpp"

namespace duatic::system_stats
{
/// @brief Busy and total clock ticks of one CPU line of /proc/stat.
struct CpuTicks
{
  std::uint64_t busy{ 0 };   ///< Ticks neither idle nor waiting for IO.
  std::uint64_t total{ 0 };  ///< All ticks.
};

/// @brief Memory figures of /proc/meminfo.
struct MemoryInfo
{
  std::uint64_t total_bytes{ 0 };      ///< MemTotal.
  std::uint64_t available_bytes{ 0 };  ///< MemAvailable.
};

/// @brief The fields of a /proc/<pid>/stat that a sample uses.
struct ProcessTicks
{
  std::string_view name;              ///< The kernel's name for the process, a view into the parsed text.
  std::uint64_t cpu_ticks{ 0 };       ///< User and system time.
  std::uint64_t start_ticks{ 0 };     ///< When the process started, in clock ticks after boot.
  std::uint64_t resident_pages{ 0 };  ///< Resident set size.
};

/**
 * @brief Parses the CPU lines of /proc/stat.
 * @param text Content of /proc/stat.
 * @param[out] ticks All cores together first, then each core. Cleared first; keeps its capacity.
 * @return Whether every CPU line parsed and there was at least one.
 */
bool parse_cpu_ticks(std::string_view text, std::vector<CpuTicks>& ticks);

/**
 * @brief Returns the busy share of the ticks between two readings of one CPU line.
 * @param before The earlier reading.
 * @param after The later reading.
 * @return 0 to 100; 0 when no ticks passed.
 */
float busy_percent(const CpuTicks& before, const CpuTicks& after);

/**
 * @brief Parses the "some" total of a /proc/pressure file.
 * @param text Content of /proc/pressure/cpu, memory or io.
 * @return Microseconds in which at least one task stalled, or nullopt for malformed text.
 */
std::optional<std::uint64_t> parse_pressure_us(std::string_view text);

/**
 * @brief Parses the total and available memory of /proc/meminfo.
 * @param text Content of /proc/meminfo.
 * @return The figures in bytes, or nullopt when either line is missing.
 */
std::optional<MemoryInfo> parse_meminfo(std::string_view text);

/**
 * @brief Parses a /proc/<pid>/stat.
 * @param text Content of the file. The name in it may contain spaces and parentheses.
 * @return The fields, with name viewing into text, or nullopt for malformed text.
 */
std::optional<ProcessTicks> parse_process_stat(std::string_view text);

/**
 * @brief Names a process by the ROS node it runs, else by its program, else by fallback.
 *
 * A Python program is named by its script. A program that rewrote its command line into one string with spaces is
 * named by the first word.
 * @param cmdline Content of /proc/<pid>/cmdline: arguments separated by NUL.
 * @param fallback Name for a process without a command line, such as a kernel thread.
 * @return The name.
 */
std::string process_name(std::string_view cmdline, std::string_view fallback);

/**
 * @brief Turns the kernel's cumulative counters into the load of the computer over each sample period.
 *
 * The files under /proc and /sys stay open and are read again from the start, so a sample opens only the files of
 * the processes. The figures describe the whole machine, also inside a container, except the processes: a container
 * sees only its own.
 *
 * @note Not thread safe. A sample allocates only for the name of a process reported for the first time, and while a
 * vector grows to a larger number of cores or processes than before. It never throws for what it reads: a file that
 * cannot be read leaves its figures at 0 or NaN.
 */
class SystemSampler
{
public:
  /**
   * @brief Opens the files and takes a first reading, which the first sample is measured from.
   *
   * A file that cannot be opened or read is left out, and the figures it gives stay 0 or NaN; see
   * unavailable_sources().
   * @param top_count Number of busiest processes each sample reports; 0 skips the scan of the processes.
   */
  explicit SystemSampler(std::size_t top_count);
  ~SystemSampler();
  SystemSampler(const SystemSampler&) = delete;
  SystemSampler& operator=(const SystemSampler&) = delete;
  SystemSampler(SystemSampler&&) = delete;
  SystemSampler& operator=(SystemSampler&&) = delete;

  /**
   * @brief Fills msg with the load since the previous sample.
   *
   * Pressure and throttling are NaN where the kernel does not report them, the temperature without a thermal zone.
   * @param[in,out] msg Every field but the header is overwritten; its vectors keep their capacity.
   */
  void sample(duatic_helper_msgs::msg::SystemStats& msg);

  /**
   * @brief Lists the files that every Linux system has but that could not be opened here.
   * @return Their paths; empty when the sampler has all it needs.
   */
  const std::vector<std::string>& unavailable_sources() const;

private:
  /// @brief A process seen in the current scan.
  struct Candidate
  {
    std::uint64_t used_ticks{ 0 };
    std::int32_t pid{ 0 };
    std::uint64_t resident_pages{ 0 };
    std::uint64_t start_ticks{ 0 };
    std::array<char, 16> name{};
    std::size_t name_size{ 0 };
  };

  /**
   * @brief Reads an open file from its start into buffer_.
   * @param fd The file.
   * @return The content, valid until the next read, or nullopt when the read fails.
   */
  std::optional<std::string_view> read_file(int fd);

  /**
   * @brief Scans the processes and fills msg.top_processes.
   * @param period_sec Length of the period; at 0 the scan only records the ticks.
   * @param[in,out] msg The sample.
   */
  void sample_processes(double period_sec, duatic_helper_msgs::msg::SystemStats& msg);

  /// @brief The name of a reported process, kept while it stays among the busiest.
  struct CachedName
  {
    std::int32_t pid{ 0 };
    std::uint64_t start_ticks{ 0 };
    std::string name;
  };

  /**
   * @brief Returns the name of a reported process, reading its command line only when it is not cached.
   * @param candidate The process.
   * @param proc_fd The open /proc directory.
   * @return The name, valid until the next sample.
   */
  const std::string& name_of(const Candidate& candidate, int proc_fd);

  std::size_t top_count_;
  std::vector<std::string> unavailable_sources_;
  std::int64_t ticks_per_second_;
  std::int64_t page_bytes_;
  std::vector<char> buffer_;

  int stat_fd_{ -1 };
  int meminfo_fd_{ -1 };
  std::array<int, 3> pressure_fds_{ -1, -1, -1 };
  std::vector<int> thermal_fds_;
  int throttle_fd_{ -1 };
  DIR* proc_dir_{ nullptr };

  std::optional<std::chrono::steady_clock::time_point> last_sample_;
  std::vector<CpuTicks> cpu_;
  std::vector<CpuTicks> previous_cpu_;
  std::array<std::optional<std::uint64_t>, 3> pressure_us_{};
  std::optional<std::uint64_t> throttle_ms_;
  std::vector<std::pair<std::int32_t, std::uint64_t>> process_ticks_;  ///< pid and ticks, sorted by pid.
  std::vector<std::pair<std::int32_t, std::uint64_t>> previous_process_ticks_;
  std::vector<Candidate> candidates_;
  std::vector<CachedName> names_;
  std::vector<CachedName> previous_names_;
};
}  // namespace duatic::system_stats
