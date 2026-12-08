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

#include <gtest/gtest.h>

#include <chrono>
#include <initializer_list>
#include <random>
#include <cmath>
#include <string>
#include <string_view>
#include <vector>

#include "duatic_system_stats/system_sampler.hpp"

using duatic::system_stats::busy_percent;
using duatic::system_stats::CpuTicks;
using duatic::system_stats::parse_cpu_ticks;
using duatic::system_stats::parse_meminfo;
using duatic::system_stats::parse_pressure_us;
using duatic::system_stats::parse_process_stat;
using duatic::system_stats::process_name;
using duatic::system_stats::SystemSampler;

namespace
{
/// @brief Joins arguments the way /proc/<pid>/cmdline does, each ended by NUL.
std::string cmdline(std::initializer_list<std::string_view> arguments)
{
  std::string text;
  for (const std::string_view argument : arguments) {
    text.append(argument);
    text.push_back('\0');
  }
  return text;
}

constexpr std::string_view kProcStat = "cpu  100 0 50 800 50 0 0 0 0 0\n"
                                       "cpu0 60 0 20 400 20 0 0 0 0 0\n"
                                       "cpu1 40 0 30 400 30 0 0 0 0 0\n"
                                       "intr 12345\n";
}  // namespace

TEST(ParseCpuTicks, LeavesOutIdleAndIowait)
{
  std::vector<CpuTicks> ticks;
  ASSERT_TRUE(parse_cpu_ticks(kProcStat, ticks));
  ASSERT_EQ(ticks.size(), 3U);
  EXPECT_EQ(ticks[0].busy, 150U);
  EXPECT_EQ(ticks[0].total, 1000U);
  EXPECT_EQ(ticks[1].busy, 80U);
  EXPECT_EQ(ticks[2].busy, 70U);
}

TEST(ParseCpuTicks, RejectsTruncatedLine)
{
  std::vector<CpuTicks> ticks;
  EXPECT_FALSE(parse_cpu_ticks("cpu  100 0 50\n", ticks));
}

TEST(BusyPercent, IsTheBusyShareOfTheTicksInBetween)
{
  EXPECT_FLOAT_EQ(busy_percent({ 100, 1000 }, { 150, 1100 }), 50.0F);
}

TEST(BusyPercent, IsZeroWithoutTicksInBetween)
{
  EXPECT_FLOAT_EQ(busy_percent({ 100, 1000 }, { 100, 1000 }), 0.0F);
}

TEST(ParsePressure, ReadsTheSomeTotal)
{
  const auto total = parse_pressure_us("some avg10=0.00 avg60=0.00 avg300=0.00 total=44105944\n"
                                       "full avg10=0.00 avg60=0.00 avg300=0.00 total=0\n");
  ASSERT_TRUE(total);
  EXPECT_EQ(*total, 44105944U);
}

TEST(ParsePressure, RejectsOtherText)
{
  EXPECT_FALSE(parse_pressure_us("full avg10=0.00 total=1\n"));
}

TEST(ParseMeminfo, ReturnsBytes)
{
  const auto memory = parse_meminfo("MemTotal:       2048 kB\nMemFree:        512 kB\nMemAvailable:   1024 kB\n");
  ASSERT_TRUE(memory);
  EXPECT_EQ(memory->total_bytes, 2048U * 1024U);
  EXPECT_EQ(memory->available_bytes, 1024U * 1024U);
}

TEST(ParseMeminfo, NeedsBothLines)
{
  EXPECT_FALSE(parse_meminfo("MemTotal:       2048 kB\n"));
}

TEST(ParseProcessStat, HandlesSpacesAndParenthesesInTheName)
{
  std::string fields = "S";
  for (int field = 4; field <= 26; ++field) {
    fields += field == 14 ? " 7" : field == 15 ? " 3" : field == 24 ? " 42" : " 0";
  }
  const std::string text = "123 (a (b) c) " + fields + "\n";
  const auto process = parse_process_stat(text);
  ASSERT_TRUE(process);
  EXPECT_EQ(process->name, "a (b) c");
  EXPECT_EQ(process->cpu_ticks, 10U);
  EXPECT_EQ(process->resident_pages, 42U);
}

TEST(ParseProcessStat, RejectsTruncatedText)
{
  EXPECT_FALSE(parse_process_stat("123 (name) S 1 2"));
}

TEST(ProcessName, IsTheRosNodeName)
{
  EXPECT_EQ(process_name(
                cmdline({ "/usr/bin/python3", "/ws/lib/pkg/node", "--ros-args", "-r", "__node:=estop_monitor" }), "pyth"
                                                                                                                  "on"
                                                                                                                  "3"),
            "estop_monitor");
}

TEST(ProcessName, IsThePythonScript)
{
  EXPECT_EQ(process_name(cmdline({ "/usr/bin/python3", "/opt/ros/jazzy/bin/ros2", "bag" }), "python3"), "ros2");
}

TEST(ProcessName, IsTheInterpreterForPythonWithOptions)
{
  EXPECT_EQ(process_name(cmdline({ "/usr/bin/python3", "-c", "print(1)" }), "python3"), "python3");
}

TEST(ProcessName, IsTheProgram)
{
  EXPECT_EQ(process_name(cmdline({ "/usr/bin/dockerd", "-H", "fd://" }), "dockerd"), "dockerd");
}

TEST(ProcessName, IsTheFirstWordOfARewrittenCommandLine)
{
  EXPECT_EQ(process_name(cmdline({ "/usr/lib/electron/electron app.asar --flag" }), "electron"), "electron");
}

TEST(ProcessName, IsTheKernelNameWithoutCommandLine)
{
  EXPECT_EQ(process_name("", "kworker/0:1"), "kworker/0:1");
}

TEST(Parsers, NeverThrowOnArbitraryInput)
{
  // Characters the kernel's files are made of, so that the input gets past the first checks.
  const std::string kAlphabet = std::string("cpu0123456789 ()\n:=-_/abcdefghijklmnopqrstuvwxyz") + '\0';
  std::mt19937 random(42);
  std::uniform_int_distribution<std::size_t> length(0, 300);
  std::uniform_int_distribution<std::size_t> character(0, kAlphabet.size() - 1);
  std::vector<CpuTicks> ticks;
  std::string text;
  for (int i = 0; i < 20000; ++i) {
    text.clear();
    for (std::size_t n = length(random); n > 0; --n) {
      text.push_back(kAlphabet[character(random)]);
    }
    EXPECT_NO_THROW({
      parse_cpu_ticks(text, ticks);
      parse_pressure_us(text);
      parse_meminfo(text);
      parse_process_stat(text);
      process_name(text, "fallback");
    }) << text;
  }
}

TEST(SystemSampler, ReportsTheLoadOfThisMachine)
{
  SystemSampler sampler(3);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
  while (std::chrono::steady_clock::now() < deadline) {
  }
  duatic_helper_msgs::msg::SystemStats msg;
  sampler.sample(msg);

  EXPECT_GE(msg.cpu_percent, 0.0F);
  EXPECT_LE(msg.cpu_percent, 100.0F);
  EXPECT_FALSE(msg.core_percent.empty());
  EXPECT_GT(msg.memory_available_bytes, 0U);
  EXPECT_LE(msg.memory_available_bytes, msg.memory_total_bytes);
  for (const float pressure : { msg.cpu_pressure_percent, msg.memory_pressure_percent, msg.io_pressure_percent }) {
    EXPECT_TRUE(std::isnan(pressure) || (pressure >= 0.0F && pressure <= 100.0F));
  }
  // This test kept a core busy, so it is among the busiest processes.
  ASSERT_FALSE(msg.top_processes.empty());
  EXPECT_LE(msg.top_processes.size(), 3U);
  EXPECT_GT(msg.top_processes.front().cpu_percent, 0.0F);
}
