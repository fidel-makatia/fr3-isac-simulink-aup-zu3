# ==============================================================================
# Vivado 2026.1 Synthesis, Place & Route, Bitstream, and XSA Hardware Export
# Target: Real Digital AUP-ZU3 (xczu3eg-sfvc784-2-e) — 6G FR3 ISAC Co-Processor
# ==============================================================================

set_param general.maxThreads 4

set script_dir [file normalize [file dirname [info script]]]
set proj_root  [file normalize "$script_dir/.."]
set hdl_dir    [file normalize "$proj_root/03_simulink_rtl/hdlsrc/isac_6g_ofdm_radar"]
set export_dir [file normalize "$script_dir/export"]
file mkdir $export_dir

set build_dir  [file normalize "$::env(TEMP)/vivado_isac_zu3_build"]
if {[file exists $build_dir]} {
    file delete -force $build_dir
}
file mkdir $build_dir

set part_name "xczu3eg-sfvc784-2-e"
create_project isac_zu3_proj $build_dir -part $part_name -force
set_property target_language Verilog [current_project]

set rtl_files [glob -nocomplain "$hdl_dir/*.v"]
if {[llength $rtl_files] == 0} {
    error "No Simulink HDL Coder Verilog files found in $hdl_dir"
}
add_files -norecurse $rtl_files
add_files -norecurse "$script_dir/rtl/isac_axi_hil_top.v"
add_files -fileset constrs_1 -norecurse "$script_dir/constraints/aup_zu3_isac.xdc"
update_compile_order -fileset sources_1

create_bd_design "sys"

set psu [create_bd_cell -type ip -vlnv xilinx.com:ip:zynq_ultra_ps_e:3.5 psu]
set_property -dict [list \
    CONFIG.PSU__DDRC__ENABLE {0} \
    CONFIG.PSU__FPGA_PL0_ENABLE {1} \
    CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ {200} \
    CONFIG.PSU__NUM_FABRIC_RESETS {1} \
    CONFIG.PSU__UART1__PERIPHERAL__ENABLE {1} \
    CONFIG.PSU__UART1__PERIPHERAL__IO {MIO 32 .. 33} \
    CONFIG.PSU__UART1__BAUD_RATE {115200} \
    CONFIG.PSU__USE__M_AXI_GP0 {0} \
    CONFIG.PSU__USE__M_AXI_GP1 {0} \
    CONFIG.PSU__USE__M_AXI_GP2 {1} \
] $psu

set act_fclk_mhz [get_property CONFIG.PSU__CRL_APB__PL0_REF_CTRL__ACT_FREQMHZ $psu]
puts "\[VIVADO-ISAC\] Actual ZynqMP PL0 Clock Frequency = $act_fclk_mhz MHz"
set fp_clk [open "$export_dir/pl_clock_mhz.txt" "w"]
puts $fp_clk $act_fclk_mhz
close $fp_clk

set rst0 [create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 rst0]
set smc0 [create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 smc0]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1}] $smc0

set isac_hil [create_bd_cell -type module -reference isac_axi_hil_top isac_hil]
set led_port [create_bd_port -dir O -from 3 -to 0 pl_led]

connect_bd_net [get_bd_pins psu/pl_clk0] \
    [get_bd_pins psu/maxihpm0_lpd_aclk] \
    [get_bd_pins rst0/slowest_sync_clk] \
    [get_bd_pins smc0/aclk] \
    [get_bd_pins isac_hil/S_AXI_ACLK]

connect_bd_net [get_bd_pins psu/pl_resetn0] [get_bd_pins rst0/ext_reset_in]
connect_bd_net [get_bd_pins rst0/peripheral_aresetn] \
    [get_bd_pins smc0/aresetn] \
    [get_bd_pins isac_hil/S_AXI_ARESETN]

connect_bd_intf_net [get_bd_intf_pins psu/M_AXI_HPM0_LPD] [get_bd_intf_pins smc0/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins smc0/M00_AXI] [get_bd_intf_pins isac_hil/S_AXI]
connect_bd_net [get_bd_pins isac_hil/pl_led] $led_port

assign_bd_address -offset 0x80000000 -range 0x00010000 \
    -target_address_space [get_bd_addr_spaces psu/Data] \
    [get_bd_addr_segs isac_hil/S_AXI/reg0] -force

validate_bd_design
save_bd_design

make_wrapper -files [get_files "$build_dir/isac_zu3_proj.srcs/sources_1/bd/sys/sys.bd"] -top
add_files -norecurse "$build_dir/isac_zu3_proj.gen/sources_1/bd/sys/hdl/sys_wrapper.v"
set_property top sys_wrapper [current_fileset]
update_compile_order -fileset sources_1

launch_runs synth_1 -jobs 4
wait_on_run synth_1
if {[get_property PROGRESS [get_runs synth_1]] != "100%"} {
    error "Synthesis failed!"
}

launch_runs impl_1 -to_step write_bitstream -jobs 4
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] != "100%"} {
    error "Implementation / Bitstream failed!"
}

open_run impl_1
report_utilization -file "$export_dir/utilization_post_impl.rpt"
report_utilization -hierarchical -file "$export_dir/utilization_hier_post_impl.rpt"
report_timing_summary -file "$export_dir/timing_post_impl.rpt"
report_power -file "$export_dir/power_post_impl.rpt"

set bit_src "$build_dir/isac_zu3_proj.runs/impl_1/sys_wrapper.bit"
file copy -force $bit_src "$export_dir/isac_zu3.bit"
write_hw_platform -fixed -include_bit -force -file "$export_dir/isac_zu3.xsa"

close_project
file delete -force $build_dir
puts "\[VIVADO-ISAC\] Build complete & temp build folder purged! Exports at $export_dir"
