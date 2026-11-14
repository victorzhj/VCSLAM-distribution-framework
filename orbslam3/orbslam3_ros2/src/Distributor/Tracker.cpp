#include "./Tracker.hpp"

#include "../slam/slam-wrapper-node.hpp"

#include "stdio.h"
#include "string.h"
#include "sys/sysinfo.h"
#include "sys/times.h"
#include "sys/types.h"

Tracker::Tracker() {
  FILE *file;
  struct tms time_sample;
  char line[128];

  // Capture baseline process CPU counters.
  last_cpu_ = times(&time_sample);
  last_sys_cpu_ = time_sample.tms_stime;
  last_user_cpu_ = time_sample.tms_utime;

  // Count available processors to normalize process CPU usage.
  file = fopen("/proc/cpuinfo", "r");
  num_processors_ = 0;
  while (fgets(line, 128, file) != NULL) {
    if (strncmp(line, "processor", 9) == 0)
      num_processors_++;
  }
  fclose(file);

  // Capture baseline system CPU counters.
  file = fopen("/proc/stat", "r");
  fscanf(file, "cpu %llu %llu %llu %llu", &last_total_user_,
         &last_total_user_low_, &last_total_sys_, &last_total_idle_);
  fclose(file);
}

Tracker::~Tracker() {}

void Tracker::Run() {
  is_finished_ = false;
  std::cout << "System Tracker Thread has been started." << std::endl;

  while (1) {
    // Append every metric once per cycle so vector indexes stay aligned.
    cpu_process_utilization_pct_.push_back(GetCurrentProcessCPU());
    cpu_total_utilization_pct_.push_back(GetTotalCPU());

    virtual_ram_usage_process_kb_.push_back(GetCurrentProcessVMemory());
    current_virtual_ram_kb_.push_back(GetCurrentVMemory());
    total_virtual_ram_kb_.push_back(GetTotalVMemory());

    ram_usage_process_kb_.push_back(GetCurrentProcessPMemory());
    current_ram_kb_.push_back(GetCurrentPMemory());
    total_ram_kb_.push_back(GetTotalPMemory());

    start_timestamps_.push_back((double)(dslam_node_->now().seconds()));

    // Sample every 50 ms, then check whether shutdown was requested.
    usleep(50000);
    if (CheckFinish())
      break;
  }

  SetFinish();
}

double Tracker::GetCurrentProcessCPU() {
  struct tms time_sample;
  clock_t now;
  double percent;

  now = times(&time_sample);
  if (now <= last_cpu_ || time_sample.tms_stime < last_sys_cpu_ ||
      time_sample.tms_utime < last_user_cpu_) {
    // Overflow detection. Just skip this value.
    percent = -1.0;
  } else {
    percent = (time_sample.tms_stime - last_sys_cpu_) +
              (time_sample.tms_utime - last_user_cpu_);
    percent /= (now - last_cpu_);
    percent /= num_processors_;
    percent *= 100;
  }
  last_cpu_ = now;
  last_sys_cpu_ = time_sample.tms_stime;
  last_user_cpu_ = time_sample.tms_utime;

  return percent;
}

double Tracker::GetTotalCPU() {
  double percent;
  FILE *file;
  unsigned long long total_user, total_user_low, total_system, total_idle,
      total;

  file = fopen("/proc/stat", "r");
  fscanf(file, "cpu %llu %llu %llu %llu", &total_user, &total_user_low,
         &total_system, &total_idle);
  fclose(file);

  if (total_user < last_total_user_ || total_user_low < last_total_user_low_ ||
      total_system < last_total_sys_ || total_idle < last_total_idle_) {
    // Overflow detection. Just skip this value.
    percent = -1.0;
  } else {
    total = (total_user - last_total_user_) +
            (total_user_low - last_total_user_low_) +
            (total_system - last_total_sys_);
    percent = total;
    total += (total_idle - last_total_idle_);
    percent /= total;
    percent *= 100;
  }

  last_total_user_ = total_user;
  last_total_user_low_ = total_user_low;
  last_total_sys_ = total_system;
  last_total_idle_ = total_idle;

  return percent;
}

int parseLine(char *line) {
  // Procfs memory fields contain a number followed by the " kB" suffix.
  int line_length = strlen(line);
  const char *value_start = line;
  while (*value_start < '0' || *value_start > '9')
    value_start++;
  line[line_length - 3] = '\0';
  return atoi(value_start);
}

int Tracker::GetCurrentProcessVMemory() {
  FILE *file = fopen("/proc/self/status", "r");
  int result = -1;
  char line[128];

  while (fgets(line, 128, file) != NULL) {
    if (strncmp(line, "VmSize:", 7) == 0) {
      result = parseLine(line);
      break;
    }
  }
  fclose(file);
  return result;
}

int Tracker::GetCurrentProcessPMemory() {
  FILE *file = fopen("/proc/self/status", "r");
  int result = -1;
  char line[128];

  while (fgets(line, 128, file) != NULL) {
    if (strncmp(line, "VmRSS:", 6) == 0) {
      result = parseLine(line);
      break;
    }
  }
  fclose(file);
  return result;
}

long long Tracker::GetTotalVMemory() {
  struct sysinfo mem_info;

  sysinfo(&mem_info);
  long long total_virtual_memory = mem_info.totalram;
  // Add swap before converting the sysinfo units to bytes.
  total_virtual_memory += mem_info.totalswap;
  total_virtual_memory *= mem_info.mem_unit;
  return total_virtual_memory;
}

long long Tracker::GetCurrentVMemory() {
  struct sysinfo mem_info;

  sysinfo(&mem_info);
  long long virtual_memory_used = mem_info.totalram - mem_info.freeram;
  // Add used swap before converting the sysinfo units to bytes.
  virtual_memory_used += mem_info.totalswap - mem_info.freeswap;
  virtual_memory_used *= mem_info.mem_unit;
  return virtual_memory_used;
}

long long Tracker::GetTotalPMemory() {
  struct sysinfo mem_info;

  sysinfo(&mem_info);
  long long total_physical_memory = mem_info.totalram;
  // Convert from sysinfo units to bytes.
  total_physical_memory *= mem_info.mem_unit;
  return total_physical_memory;
}

long long Tracker::GetCurrentPMemory() {
  struct sysinfo mem_info;

  sysinfo(&mem_info);
  long long physical_memory_used = mem_info.totalram - mem_info.freeram;
  // Convert from sysinfo units to bytes.
  physical_memory_used *= mem_info.mem_unit;
  return physical_memory_used;
}

void Tracker::RequestFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  is_finish_requested_ = true;
}

bool Tracker::CheckFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  return is_finish_requested_;
}

void Tracker::SetFinish() {
  unique_lock<mutex> lock(finish_mutex_);
  is_finished_ = true;
}

bool Tracker::IsFinished() {
  unique_lock<mutex> lock(finish_mutex_);
  return is_finished_;
}

void Tracker::AttachSLAMNode(std::shared_ptr<SlamWrapperNode> dslam_node) {
  dslam_node_ = dslam_node;
}
