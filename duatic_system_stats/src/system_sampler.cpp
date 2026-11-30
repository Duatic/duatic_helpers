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

#include "duatic_system_stats/system_sampler.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

namespace duatic::system_stats
{
namespace
{
inline constexpr std::size_t kReadBytes = 64 * 1024;
inline constexpr std::size_t kCpuFields = 8;  // user nice system idle iowait irq softirq steal
inline constexpr std::size_t kIdleField = 3;
inline constexpr std::size_t kIowaitField = 4;
// Fields of /proc/<pid>/stat counted from the one after the name (field 3 in proc(5)).
inline constexpr std::size_t kUtimeField = 11;
inline constexpr std::size_t kStimeField = 12;
inline constexpr std::size_t kStartTimeField = 19;
inline constexpr std::size_t kRssField = 21;
// Used when sysconf cannot tell: the values of every common Linux system.
inline constexpr std::int64_t kDefaultTicksPerSecond = 100;
inline constexpr std::int64_t kDefaultPageBytes = 4096;
inline constexpr std::array<const char*, 3> kPressureFiles = { "/proc/pressure/cpu", "/proc/pressure/memory",
                                                               "/proc/pressure/io" };
inline constexpr const char* kThermalDir = "/sys/class/thermal";
inline constexpr const char* kThrottleFile = "/sys/devices/system/cpu/cpu0/thermal_throttle/"
                                             "package_throttle_total_time_ms";
inline constexpr std::string_view kNodeArgument = "__node:=";
inline constexpr std::string_view kPythonPrefix = "python";
inline constexpr float kNan = std::numeric_limits<float>::quiet_NaN();

/// @brief Removes and returns the next space separated token of text.
std::string_view next_token(std::string_view& text)
{
  const std::size_t start = text.find_first_not_of(' ');
  if (start == std::string_view::npos) {
    text = {};
    return {};
  }
  text.remove_prefix(start);
  const std::size_t end = std::min(text.find(' '), text.size());
  const std::string_view token = text.substr(0, end);
  text.remove_prefix(end);
  return token;
}

/// @brief Returns the first word of text, up to a space or line end.
std::string_view first_word(std::string_view text)
{
  const std::size_t start = std::min(text.find_first_not_of(" \n"), text.size());
  text.remove_prefix(start);
  return text.substr(0, text.find_first_of(" \n"));
}

/// @brief Parses a whole token as a number.
template <typename T>
std::optional<T> to_number(std::string_view token)
{
  T value{};
  const auto [end, error] = std::from_chars(token.data(), token.data() + token.size(), value);
  if (error != std::errc{} || end != token.data() + token.size()) {
    return std::nullopt;
  }
  return value;
}

/// @brief Returns the part after the last slash.
std::string_view base_name(std::string_view path)
{
  const std::size_t slash = path.rfind('/');
  return slash == std::string_view::npos ? path : path.substr(slash + 1);
}

/// @brief Returns how much a counter grew, 0 when it went back.
std::uint64_t growth(std::uint64_t before, std::uint64_t after)
{
  return after >= before ? after - before : 0;
}

/// @brief Returns part as a percentage of whole, 0 when whole is not positive.
float share_percent(double part, double whole)
{
  return whole > 0.0 ? static_cast<float>(100.0 * part / whole) : 0.0F;
}

/// @brief Opens a file read only, or returns -1.
int open_read_only(const char* path)
{
  return ::open(path, O_RDONLY | O_CLOEXEC);
}

void close_if_open(int fd)
{
  if (fd >= 0) {
    ::close(fd);
  }
}

/// @brief Returns a sysconf value, or fallback when sysconf cannot tell.
std::int64_t sysconf_or(int name, std::int64_t fallback)
{
  const auto value = static_cast<std::int64_t>(::sysconf(name));
  return value > 0 ? value : fallback;
}
}  // namespace

bool parse_cpu_ticks(std::string_view text, std::vector<CpuTicks>& ticks)
{
  ticks.clear();
  while (text.substr(0, 3) == "cpu") {
    const std::size_t end_of_line = std::min(text.find('\n'), text.size());
    std::string_view line = text.substr(0, end_of_line);
    next_token(line);
    std::array<std::uint64_t, kCpuFields> fields{};
    for (std::uint64_t& field : fields) {
      const auto value = to_number<std::uint64_t>(next_token(line));
      if (!value) {
        return false;
      }
      field = *value;
    }
    CpuTicks cpu;
    for (const std::uint64_t field : fields) {
      cpu.total += field;
    }
    cpu.busy = cpu.total - fields[kIdleField] - fields[kIowaitField];
    ticks.push_back(cpu);
    text.remove_prefix(std::min(end_of_line + 1, text.size()));
  }
  return !ticks.empty();
}

float busy_percent(const CpuTicks& before, const CpuTicks& after)
{
  return share_percent(static_cast<double>(growth(before.busy, after.busy)),
                       static_cast<double>(growth(before.total, after.total)));
}

std::optional<std::uint64_t> parse_pressure_us(std::string_view text)
{
  const std::string_view first_line = text.substr(0, text.find('\n'));
  constexpr std::string_view kTotal = "total=";
  const std::size_t total = first_line.rfind(kTotal);
  if (first_line.substr(0, 4) != "some" || total == std::string_view::npos) {
    return std::nullopt;
  }
  std::string_view rest = first_line.substr(total + kTotal.size());
  return to_number<std::uint64_t>(next_token(rest));
}

std::optional<MemoryInfo> parse_meminfo(std::string_view text)
{
  std::optional<std::uint64_t> total_kib;
  std::optional<std::uint64_t> available_kib;
  while (!text.empty()) {
    const std::size_t end_of_line = std::min(text.find('\n'), text.size());
    const std::string_view line = text.substr(0, end_of_line);
    text.remove_prefix(std::min(end_of_line + 1, text.size()));
    const std::size_t colon = line.find(':');
    if (colon == std::string_view::npos) {
      continue;
    }
    const std::string_view key = line.substr(0, colon);
    std::string_view rest = line.substr(colon + 1);
    if (key == "MemTotal") {
      total_kib = to_number<std::uint64_t>(next_token(rest));
    } else if (key == "MemAvailable") {
      available_kib = to_number<std::uint64_t>(next_token(rest));
    }
  }
  if (!total_kib || !available_kib) {
    return std::nullopt;
  }
  return MemoryInfo{ *total_kib * 1024, *available_kib * 1024 };
}

std::optional<ProcessTicks> parse_process_stat(std::string_view text)
{
  const std::size_t open = text.find('(');
  const std::size_t close = text.rfind(')');
  if (open == std::string_view::npos || close == std::string_view::npos || close < open) {
    return std::nullopt;
  }
  ProcessTicks process;
  process.name = text.substr(open + 1, close - open - 1);
  std::string_view rest = text.substr(close + 1);
  std::uint64_t utime = 0;
  std::uint64_t stime = 0;
  std::uint64_t start = 0;
  for (std::size_t field = 0; field <= kRssField; ++field) {
    const std::string_view token = next_token(rest);
    if (token.empty()) {
      return std::nullopt;
    }
    if (field == kUtimeField || field == kStimeField || field == kStartTimeField || field == kRssField) {
      const auto value = to_number<std::int64_t>(token);
      if (!value) {
        return std::nullopt;
      }
      const auto count = static_cast<std::uint64_t>(std::max<std::int64_t>(*value, 0));
      if (field == kUtimeField) {
        utime = count;
      } else if (field == kStimeField) {
        stime = count;
      } else if (field == kStartTimeField) {
        start = count;
      } else {
        process.resident_pages = count;
      }
    }
  }
  process.cpu_ticks = utime + stime;
  process.start_ticks = start;
  return process;
}

std::string process_name(std::string_view cmdline, std::string_view fallback)
{
  std::string_view program;
  std::string_view first_argument;
  std::size_t count = 0;
  while (!cmdline.empty()) {
    const std::size_t end = std::min(cmdline.find('\0'), cmdline.size());
    const std::string_view argument = cmdline.substr(0, end);
    cmdline.remove_prefix(std::min(end + 1, cmdline.size()));
    if (argument.empty()) {
      continue;
    }
    if (argument.substr(0, kNodeArgument.size()) == kNodeArgument) {
      return std::string(argument.substr(kNodeArgument.size()));
    }
    if (count == 0) {
      program = argument;
    } else if (count == 1) {
      first_argument = argument;
    }
    ++count;
  }
  if (program.empty()) {
    return std::string(fallback);
  }
  program = base_name(program.substr(0, program.find(' ')));
  if (program.substr(0, kPythonPrefix.size()) == kPythonPrefix && !first_argument.empty() &&
      first_argument.front() != '-') {
    return std::string(base_name(first_argument));
  }
  return std::string(program);
}

SystemSampler::SystemSampler(std::size_t top_count)
  : top_count_(top_count)
  , ticks_per_second_(sysconf_or(_SC_CLK_TCK, kDefaultTicksPerSecond))
  , page_bytes_(sysconf_or(_SC_PAGESIZE, kDefaultPageBytes))
  , buffer_(kReadBytes)
{
  // A file that opens but cannot be read, as pressure with PSI disabled, is left out.
  const auto open_readable = [this](const char* path) {
    const int fd = open_read_only(path);
    if (fd >= 0 && !read_file(fd)) {
      ::close(fd);
      return -1;
    }
    return fd;
  };
  stat_fd_ = open_readable("/proc/stat");
  if (stat_fd_ < 0) {
    unavailable_sources_.emplace_back("/proc/stat");
  }
  meminfo_fd_ = open_readable("/proc/meminfo");
  if (meminfo_fd_ < 0) {
    unavailable_sources_.emplace_back("/proc/meminfo");
  }
  if (top_count_ > 0) {
    proc_dir_ = ::opendir("/proc");
    if (proc_dir_ == nullptr) {
      unavailable_sources_.emplace_back("/proc");
    }
  }
  for (std::size_t i = 0; i < kPressureFiles.size(); ++i) {
    pressure_fds_[i] = open_readable(kPressureFiles[i]);
  }
  throttle_fd_ = open_readable(kThrottleFile);
  if (DIR* thermal = ::opendir(kThermalDir)) {
    while (const dirent* entry = ::readdir(thermal)) {
      const std::string_view name = entry->d_name;
      if (name.substr(0, 12) != "thermal_zone") {
        continue;
      }
      const std::string path = std::string(kThermalDir) + "/" + std::string(name) + "/temp";
      const int fd = open_readable(path.c_str());
      if (fd >= 0) {
        thermal_fds_.push_back(fd);
      }
    }
    ::closedir(thermal);
  }

  duatic_helper_msgs::msg::SystemStats first;
  sample(first);
}

SystemSampler::~SystemSampler()
{
  close_if_open(stat_fd_);
  close_if_open(meminfo_fd_);
  for (const int fd : pressure_fds_) {
    close_if_open(fd);
  }
  for (const int fd : thermal_fds_) {
    close_if_open(fd);
  }
  close_if_open(throttle_fd_);
  if (proc_dir_ != nullptr) {
    ::closedir(proc_dir_);
  }
}

const std::vector<std::string>& SystemSampler::unavailable_sources() const
{
  return unavailable_sources_;
}

std::optional<std::string_view> SystemSampler::read_file(int fd)
{
  if (fd < 0) {
    return std::nullopt;
  }
  const ssize_t size = ::pread(fd, buffer_.data(), buffer_.size(), 0);
  if (size < 0) {
    return std::nullopt;
  }
  return std::string_view(buffer_.data(), static_cast<std::size_t>(size));
}

void SystemSampler::sample(duatic_helper_msgs::msg::SystemStats& msg)
{
  const auto now = std::chrono::steady_clock::now();
  const double period_sec = last_sample_ ? std::chrono::duration<double>(now - *last_sample_).count() : 0.0;
  last_sample_ = now;

  msg.cpu_percent = 0.0F;
  msg.core_percent.clear();
  const auto stat = read_file(stat_fd_);
  if (stat && parse_cpu_ticks(*stat, cpu_)) {
    if (previous_cpu_.size() == cpu_.size()) {
      msg.cpu_percent = busy_percent(previous_cpu_[0], cpu_[0]);
      for (std::size_t core = 1; core < cpu_.size(); ++core) {
        msg.core_percent.push_back(busy_percent(previous_cpu_[core], cpu_[core]));
      }
    }
    std::swap(cpu_, previous_cpu_);
  }

  if (const auto meminfo = read_file(meminfo_fd_)) {
    if (const auto memory = parse_meminfo(*meminfo)) {
      msg.memory_total_bytes = memory->total_bytes;
      msg.memory_available_bytes = memory->available_bytes;
    }
  }

  const std::array<float*, 3> pressure_percent = { &msg.cpu_pressure_percent, &msg.memory_pressure_percent,
                                                   &msg.io_pressure_percent };
  for (std::size_t i = 0; i < pressure_fds_.size(); ++i) {
    *pressure_percent[i] = kNan;
    if (pressure_fds_[i] < 0) {
      continue;
    }
    const auto text = read_file(pressure_fds_[i]);
    const auto stalled_us = text ? parse_pressure_us(*text) : std::nullopt;
    if (!stalled_us) {
      continue;
    }
    const std::uint64_t before = pressure_us_[i].value_or(*stalled_us);
    *pressure_percent[i] = share_percent(static_cast<double>(growth(before, *stalled_us)), period_sec * 1e6);
    pressure_us_[i] = stalled_us;
  }

  msg.max_temperature_celsius = kNan;
  for (const int fd : thermal_fds_) {
    const auto text = read_file(fd);
    if (const auto millicelsius = to_number<std::int64_t>(first_word(text.value_or(std::string_view{})))) {
      const float celsius = static_cast<float>(*millicelsius) / 1000.0F;
      if (std::isnan(msg.max_temperature_celsius) || celsius > msg.max_temperature_celsius) {
        msg.max_temperature_celsius = celsius;
      }
    }
  }

  msg.throttle_percent = kNan;
  if (throttle_fd_ >= 0) {
    const auto text = read_file(throttle_fd_);
    if (const auto throttled_ms = to_number<std::uint64_t>(first_word(text.value_or(std::string_view{})))) {
      const std::uint64_t before = throttle_ms_.value_or(*throttled_ms);
      msg.throttle_percent = share_percent(static_cast<double>(growth(before, *throttled_ms)), period_sec * 1e3);
      throttle_ms_ = throttled_ms;
    }
  }

  msg.top_processes.clear();
  if (top_count_ > 0 && proc_dir_ != nullptr) {
    sample_processes(period_sec, msg);
  }
}

void SystemSampler::sample_processes(double period_sec, duatic_helper_msgs::msg::SystemStats& msg)
{
  process_ticks_.clear();
  candidates_.clear();
  ::rewinddir(proc_dir_);
  const int proc_fd = ::dirfd(proc_dir_);
  std::array<char, 32> path{};
  std::array<char, 1024> stat{};
  while (const dirent* entry = ::readdir(proc_dir_)) {
    const auto pid = to_number<std::int32_t>(entry->d_name);
    if (!pid) {
      continue;
    }
    std::snprintf(path.data(), path.size(), "%d/stat", *pid);
    const int fd = ::openat(proc_fd, path.data(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
      continue;
    }
    const ssize_t size = ::read(fd, stat.data(), stat.size());
    ::close(fd);
    if (size <= 0) {
      continue;
    }
    const auto process = parse_process_stat(std::string_view(stat.data(), static_cast<std::size_t>(size)));
    if (!process) {
      continue;
    }
    process_ticks_.emplace_back(*pid, process->cpu_ticks);

    // A process that started in the period has used all its ticks in it.
    const auto previous = std::lower_bound(previous_process_ticks_.begin(), previous_process_ticks_.end(),
                                           std::make_pair(*pid, std::uint64_t{ 0 }));
    const std::uint64_t before =
        previous != previous_process_ticks_.end() && previous->first == *pid ? previous->second : 0;
    Candidate candidate;
    candidate.used_ticks = growth(before, process->cpu_ticks);
    candidate.pid = *pid;
    candidate.resident_pages = process->resident_pages;
    candidate.start_ticks = process->start_ticks;
    candidate.name_size = std::min(process->name.size(), candidate.name.size());
    std::copy_n(process->name.data(), candidate.name_size, candidate.name.data());
    candidates_.push_back(candidate);
  }
  std::sort(process_ticks_.begin(), process_ticks_.end());
  std::swap(process_ticks_, previous_process_ticks_);
  if (period_sec <= 0.0) {
    return;
  }

  const std::size_t count = std::min(top_count_, candidates_.size());
  std::partial_sort(candidates_.begin(), candidates_.begin() + static_cast<std::ptrdiff_t>(count), candidates_.end(),
                    [](const Candidate& a, const Candidate& b) { return a.used_ticks > b.used_ticks; });
  msg.top_processes.resize(count);
  names_.clear();
  for (std::size_t i = 0; i < count; ++i) {
    const Candidate& candidate = candidates_[i];
    auto& process = msg.top_processes[i];
    process.pid = candidate.pid;
    process.cpu_percent =
        share_percent(static_cast<double>(candidate.used_ticks), static_cast<double>(ticks_per_second_) * period_sec);
    process.resident_bytes = candidate.resident_pages * static_cast<std::uint64_t>(page_bytes_);
    process.name = name_of(candidate, proc_fd);
  }
  std::swap(names_, previous_names_);
}

const std::string& SystemSampler::name_of(const Candidate& candidate, int proc_fd)
{
  // Reading a command line waits for the process's memory map, which a process stuck in IO can hold for long, so
  // it is read once per process. The start time tells a reused pid apart.
  const auto cached = std::find_if(previous_names_.begin(), previous_names_.end(), [&](const CachedName& entry) {
    return entry.pid == candidate.pid && entry.start_ticks == candidate.start_ticks;
  });
  if (cached != previous_names_.end()) {
    names_.push_back(std::move(*cached));
    return names_.back().name;
  }
  const std::string_view kernel_name(candidate.name.data(), candidate.name_size);
  std::array<char, 32> path{};
  std::snprintf(path.data(), path.size(), "%d/cmdline", candidate.pid);
  const int fd = ::openat(proc_fd, path.data(), O_RDONLY | O_CLOEXEC);
  const ssize_t size = fd >= 0 ? ::read(fd, buffer_.data(), buffer_.size()) : -1;
  close_if_open(fd);
  names_.push_back({ candidate.pid, candidate.start_ticks,
                     size > 0 ?
                         process_name(std::string_view(buffer_.data(), static_cast<std::size_t>(size)), kernel_name) :
                         std::string(kernel_name) });
  return names_.back().name;
}
}  // namespace duatic::system_stats
