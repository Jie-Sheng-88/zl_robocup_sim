# System monitoring status.
# Collected and published periodically by the robot_monitor node for logs, dashboards or upper-level safety logic.
# Unit convention: memory in MB, disk in GB.

# Standard header; stamp is the collection timestamp.
std_msgs/Header header

# CPU usage (%), range 0.0 ~ 100.0.
float32 cpu_usage_percent
# CPU temperature (degrees Celsius); negative when unavailable.
float32 cpu_temperature

# Memory usage (%), range 0.0 ~ 100.0.
float32 memory_usage_percent
# Total physical memory (MB).
uint64 memory_total_mb
# Available physical memory (MB).
uint64 memory_available_mb

# Disk usage (%), range 0.0 ~ 100.0.
float32 disk_usage_percent
# Total disk capacity (GB).
uint64 disk_total_gb
# Available disk capacity (GB).
uint64 disk_available_gb

# Battery voltage (volts), taken from battery/info or a compatible legacy battery topic.
float32 battery_voltage
# Battery current (amperes).
float32 battery_current
# Battery state of charge (%), range 0.0 ~ 100.0.
float32 battery_soc
# Battery MOS temperature (degrees Celsius); -1 when data is unavailable.
float32 battery_mos_temp
# Whether battery data is available.
bool battery_available

# Current system output volume (%); -1 when unavailable.
float32 audio_volume_percent
# Whether the system is currently muted.
bool audio_muted

# The following alarm flags are set automatically by robot_monitor based on thresholds.
# CPU usage exceeds the cpu_usage_max threshold.
bool cpu_usage_over_threshold
# CPU temperature exceeds the cpu_temperature_max threshold.
bool cpu_temperature_over_threshold
# Memory usage exceeds the memory_usage_max threshold.
bool memory_usage_over_threshold
# Disk usage exceeds the disk_usage_max threshold.
bool disk_usage_over_threshold
# Battery SOC is below the battery_soc_min threshold.
bool battery_soc_low_warning
# Battery voltage is below the battery_voltage_min threshold.
bool battery_voltage_low_warning
# Battery MOS temperature exceeds the mos_temp_max threshold.
bool battery_mos_temp_over_threshold
