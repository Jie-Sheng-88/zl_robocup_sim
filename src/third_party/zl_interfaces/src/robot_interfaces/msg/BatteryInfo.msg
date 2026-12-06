# BMS battery status message

# 1. Summary
uint16 total_volt         # Total voltage, 0.1V units -> actual = total_volt * 0.1
int16 current             # Current, 0.1A units -> actual = current * 0.1
uint16 soc                # Remaining capacity, 0.1%
uint8 life                # Lifetime 0~100%

# 2. Power / temperature / heating
uint16 power              # Power, W
uint16 energy             # Total energy, Wh
int8 mos_temp             # MOS temperature, ℃
int8 board_temp           # Main board temperature, ℃
int8 heat_temp            # Heating film temperature, ℃
uint8 heat_current        # Heating current, A

# 3. Voltage statistics
uint16 max_volt           # Highest cell voltage, mV
uint8 max_volt_no         # Cell number with the highest voltage
uint16 min_volt           # Lowest cell voltage, mV
uint8 min_volt_no         # Cell number with the lowest voltage
uint16 diff_volt          # Voltage difference, mV

# 4. Temperature statistics
int8 max_temp             # Highest temperature, ℃
uint8 max_temp_no         # Sensor number with the highest temperature
int8 min_temp             # Lowest temperature, ℃
uint8 min_temp_no         # Sensor number with the lowest temperature
uint8 diff_temp           # Temperature difference, ℃

# 5. MOS state
uint8 chg_mos             # Charge MOS 0/1
uint8 dis_mos             # Discharge MOS 0/1
uint8 pre_mos             # Pre-charge MOS 0/1
uint8 heat_mos            # Heating MOS 0/1
uint8 fan_mos             # Fan MOS 0/1

# 6. Operating state
uint8 bat_state           # 0 idle, 1 charging, 2 discharging
uint8 chg_detect          # Charger connected 0/1
uint8 load_detect         # Load connected 0/1
uint8 do_state            # Output state
uint8 di_state            # Input state

# 7. System configuration
uint8 cell_num            # Number of cells in series
uint8 ntc_num             # Number of NTCs
uint32 remain_capacity    # Remaining capacity, mAh
uint16 cycle_count        # Cycle count

# 8. Charging info
uint16 rest_charge_time   # Remaining charge time, min
uint8 wake_source         # Wake-up source

# 9. Current limiting / protection
uint8 limit_state         # Current-limit state
int16 limit_current       # Current-limit value, 0.1A
uint16 soh                # State of health, 0.1%
uint16 pwm                # PWM duty cycle
