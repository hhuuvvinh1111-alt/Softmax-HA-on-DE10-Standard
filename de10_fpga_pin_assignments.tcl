# ==============================================================================
# Script: de10_fpga_pin_assignments.tcl
# Description: FPGA Fabric pin assignments for DE10-Standard (soc_top - Softmax)
# ==============================================================================

puts "DANG THUC THI: Gan chan FPGA Fabric cho module soc_top..."

# ------------------------------------------------------------------------------
# 1. CLOCK INPUTS (50 MHz Oscillator)
# ------------------------------------------------------------------------------
set_location_assignment PIN_AF14 -to CLOCK_50
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to CLOCK_50

# ------------------------------------------------------------------------------
# 2. KEY / RESET INPUTS (Active-Low Push Button)
# KEY[0]: PIN_AJ4 (Noi vao logic Reset gop trong soc_top)
# ------------------------------------------------------------------------------
set_location_assignment PIN_AJ4 -to KEY[0]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to KEY[0]

# ------------------------------------------------------------------------------
# 3. LEDR OUTPUTS (10 Red LEDs - LEDR[0] lam den bao nhip tim Heartbeat)
# ------------------------------------------------------------------------------
set_location_assignment PIN_AA24 -to LEDR[0]
set_location_assignment PIN_AB23 -to LEDR[1]
set_location_assignment PIN_AC23 -to LEDR[2]
set_location_assignment PIN_AD24 -to LEDR[3]
set_location_assignment PIN_AG25 -to LEDR[4]
set_location_assignment PIN_AF25 -to LEDR[5]
set_location_assignment PIN_AE24 -to LEDR[6]
set_location_assignment PIN_AF24 -to LEDR[7]
set_location_assignment PIN_AB22 -to LEDR[8]
set_location_assignment PIN_AC22 -to LEDR[9]

set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to LEDR[0]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to LEDR[1]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to LEDR[2]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to LEDR[3]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to LEDR[4]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to LEDR[5]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to LEDR[6]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to LEDR[7]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to LEDR[8]
set_instance_assignment -name IO_STANDARD "3.3-V LVTTL" -to LEDR[9]

# ------------------------------------------------------------------------------
# 4. HPS DDR3 & HPS IO PINS
# Luu y: Cac chan HPS_DDR3_* duoc gan tu dong boi script:
#        soc_softmax/synthesis/submodules/hps_sdram_p0_pin_assignments.tcl
#        (Chay script do SAU KHI chay Analysis & Synthesis)
# ------------------------------------------------------------------------------

# Luu toan bo gan chan vao file .qsf
export_assignments

puts "THANH CONG: Da gan chan FPGA Fabric (CLOCK_50, KEY[0], LEDR[9:0]) vao file .qsf."
