# p3_build.tcl -- Vivado block design and implementation of the array on the TQ15EG with the AD9361 card.
# PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

set NODE_MHZ $::env(NODE_MHZ)
set DCLK_MHZ 150
set P   $::env(PROJ_DIR)
set S   $::env(SRC_DIR)
set OUT $::env(OUT_DIR)
set_param general.maxThreads 8
file mkdir $OUT
cd $P
open_project fmcomms2_zcu102.xpr
puts "P3B_OPENED part=[get_property PART [current_project]] node=${NODE_MHZ}MHz"
set_property ip_repo_paths [list [file normalize [file join $P .. .. .. library]]] [current_project]
update_ip_catalog
puts "P3B_IPREPO [get_property ip_repo_paths [current_project]]"
set xmd5 [lindex [exec md5sum $P/system_constr.xdc] 0]
puts "P3B_XDC_MD5 $xmd5"
if {$xmd5 ne "59b5a55ec74062030070403b0677f2fa"} { puts "P3B_XDC_NOT_J2"; exit 1 }

update_ip_catalog -rebuild
set bdf [get_files system.bd]
open_bd_design $bdf
if {[catch {upgrade_ip [get_ips -all]} e]} { puts "P3B_UPGRADE_NOTE $e" }
if {[llength [get_bd_cells -quiet ila_0]]} {
    delete_bd_objs [get_bd_cells ila_0]
    puts "P3B_ILA_REMOVED"
}

set rtl [glob $S/*.v]
set hex [glob $S/*.hex]
add_files -norecurse [concat $rtl [list $S/p3_defs.vh] $hex]
set_property file_type {Verilog Header} [get_files $S/p3_defs.vh]
set_property include_dirs [list $S] [get_filesets sources_1]
set_property top system_top [current_fileset]
update_compile_order -fileset sources_1

proc pins {c} { return [lsort [get_bd_pins -of_objects [get_bd_cells $c]]] }

set fin [format %.6f [expr {[get_property CONFIG.FREQ_HZ [get_bd_pins sys_ps8/pl_clk0]] / 1.0e6}]]
puts "P3B_PLCLK0_MHZ $fin"
foreach {cw f} [list p3_nclkgen $NODE_MHZ p3_dclkgen $DCLK_MHZ] {
    create_bd_cell -type ip -vlnv xilinx.com:ip:clk_wiz $cw
    set_property -dict [list CONFIG.PRIM_IN_FREQ $fin CONFIG.CLKOUT1_REQUESTED_OUT_FREQ $f \
        CONFIG.USE_LOCKED {true} CONFIG.USE_RESET {true} CONFIG.RESET_TYPE {ACTIVE_LOW}] [get_bd_cells $cw]
    connect_bd_net [get_bd_pins sys_ps8/pl_clk0]    [get_bd_pins $cw/clk_in1]
    connect_bd_net [get_bd_pins sys_ps8/pl_resetn0] [get_bd_pins $cw/resetn]
}
foreach {rg cw} {p3_nrst p3_nclkgen p3_drst p3_dclkgen} {
    create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset $rg
    connect_bd_net [get_bd_pins $cw/clk_out1]       [get_bd_pins $rg/slowest_sync_clk]
    connect_bd_net [get_bd_pins sys_ps8/pl_resetn0] [get_bd_pins $rg/ext_reset_in]
    connect_bd_net [get_bd_pins $cw/locked]         [get_bd_pins $rg/dcm_locked]
}
set nclk  [get_bd_pins p3_nclkgen/clk_out1]
set nrstn [get_bd_pins p3_nrst/peripheral_aresetn]
set dclk  [get_bd_pins p3_dclkgen/clk_out1]
set drstn [get_bd_pins p3_drst/peripheral_aresetn]

create_bd_cell -type module -reference p3_hw_wrap p3hw
puts "P3B_P3HW_PINS [pins p3hw]"
connect_bd_net $nclk  [get_bd_pins p3hw/clk]
connect_bd_net $nrstn [get_bd_pins p3hw/rstn]
connect_bd_net $dclk  [get_bd_pins p3hw/dclk]
connect_bd_net $drstn [get_bd_pins p3hw/drstn]
connect_bd_net [get_bd_pins axi_ad9361/l_clk]        [get_bd_pins p3hw/adc_clk]
connect_bd_net [get_bd_pins axi_ad9361/rst]          [get_bd_pins p3hw/adc_rst]
connect_bd_net [get_bd_pins axi_ad9361/adc_valid_i0] [get_bd_pins p3hw/adc_valid]
connect_bd_net [get_bd_pins axi_ad9361/adc_data_i0]  [get_bd_pins p3hw/adc_i]
connect_bd_net [get_bd_pins axi_ad9361/adc_data_q0]  [get_bd_pins p3hw/adc_q]
create_bd_port -dir I -from 7 -to 0 p3_ctrl_out
connect_bd_net [get_bd_ports p3_ctrl_out] [get_bd_pins p3hw/ctrl_out]

create_bd_cell -type ip -vlnv analog.com:user:axi_dmac:1.0 p3_rep_dma
set_property -dict [list CONFIG.DMA_TYPE_SRC {0} CONFIG.DMA_TYPE_DEST {1} \
    CONFIG.CYCLIC {1} CONFIG.DMA_DATA_WIDTH_SRC {64} CONFIG.DMA_DATA_WIDTH_DEST {64} \
    CONFIG.DMA_2D_TRANSFER {0} CONFIG.AXI_SLICE_SRC {1} CONFIG.AXI_SLICE_DEST {1} \
    CONFIG.ASYNC_CLK_REQ_SRC {0} CONFIG.ASYNC_CLK_SRC_DEST {0} CONFIG.ASYNC_CLK_DEST_REQ {0}] \
    [get_bd_cells p3_rep_dma]
puts "P3B_REPDMA_PINS [pins p3_rep_dma]"
foreach p {s_axi_aclk m_src_axi_aclk m_axis_aclk} { connect_bd_net $dclk [get_bd_pins p3_rep_dma/$p] }
foreach p {s_axi_aresetn m_src_axi_aresetn} { connect_bd_net $drstn [get_bd_pins p3_rep_dma/$p] }
connect_bd_net [get_bd_pins p3_rep_dma/m_axis_data]  [get_bd_pins p3hw/s_axis_rep_tdata]
connect_bd_net [get_bd_pins p3_rep_dma/m_axis_valid] [get_bd_pins p3hw/s_axis_rep_tvalid]
connect_bd_net [get_bd_pins p3_rep_dma/m_axis_ready] [get_bd_pins p3hw/s_axis_rep_tready]

create_bd_cell -type ip -vlnv analog.com:user:axi_dmac:1.0 p3_rec_dma
set_property -dict [list CONFIG.DMA_TYPE_SRC {1} CONFIG.DMA_TYPE_DEST {0} \
    CONFIG.CYCLIC {0} CONFIG.DMA_DATA_WIDTH_SRC {64} CONFIG.DMA_DATA_WIDTH_DEST {64} \
    CONFIG.DMA_2D_TRANSFER {0} CONFIG.AXI_SLICE_SRC {1} CONFIG.AXI_SLICE_DEST {1} \
    CONFIG.ASYNC_CLK_REQ_SRC {0} CONFIG.ASYNC_CLK_SRC_DEST {0} CONFIG.ASYNC_CLK_DEST_REQ {0}] \
    [get_bd_cells p3_rec_dma]
puts "P3B_RECDMA_PINS [pins p3_rec_dma]"
foreach p {s_axi_aclk m_dest_axi_aclk s_axis_aclk} { connect_bd_net $dclk [get_bd_pins p3_rec_dma/$p] }
foreach p {s_axi_aresetn m_dest_axi_aresetn} { connect_bd_net $drstn [get_bd_pins p3_rec_dma/$p] }
connect_bd_net [get_bd_pins p3hw/m_axis_rec_tdata]  [get_bd_pins p3_rec_dma/s_axis_data]
connect_bd_net [get_bd_pins p3hw/m_axis_rec_tvalid] [get_bd_pins p3_rec_dma/s_axis_valid]
connect_bd_net [get_bd_pins p3hw/m_axis_rec_tready] [get_bd_pins p3_rec_dma/s_axis_ready]
create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant p3_zero
set_property -dict [list CONFIG.CONST_VAL {0} CONFIG.CONST_WIDTH {1}] [get_bd_cells p3_zero]
foreach p {s_axis_last s_axis_user} {
    if {[llength [get_bd_pins -quiet p3_rec_dma/$p]]} {
        connect_bd_net [get_bd_pins p3_zero/dout] [get_bd_pins p3_rec_dma/$p]
    }
}

set_property -dict [list CONFIG.PSU__USE__S_AXI_GP2 {1} CONFIG.PSU__SAXIGP2__DATA_WIDTH {128}] \
    [get_bd_cells sys_ps8]
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect p3_hp_sc
set_property -dict [list CONFIG.NUM_SI {2} CONFIG.NUM_MI {1}] [get_bd_cells p3_hp_sc]
connect_bd_net $dclk  [get_bd_pins p3_hp_sc/aclk]
connect_bd_net $drstn [get_bd_pins p3_hp_sc/aresetn]
connect_bd_net $dclk  [get_bd_pins sys_ps8/saxihp0_fpd_aclk]
connect_bd_intf_net [get_bd_intf_pins p3_rep_dma/m_src_axi]  [get_bd_intf_pins p3_hp_sc/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins p3_rec_dma/m_dest_axi] [get_bd_intf_pins p3_hp_sc/S01_AXI]
connect_bd_intf_net [get_bd_intf_pins p3_hp_sc/M00_AXI]      [get_bd_intf_pins sys_ps8/S_AXI_HP0_FPD]

set ic [get_bd_cells axi_cpu_interconnect]
set nmi [get_property CONFIG.NUM_MI $ic]
puts "P3B_CPU_IC NUM_MI=$nmi"
set_property CONFIG.NUM_MI [expr {$nmi + 3}] $ic
set k $nmi
foreach {cc tgt ck rs} [list p3_cc_wrap p3hw/s_axi $nclk $nrstn \
                             p3_cc_rep p3_rep_dma/s_axi $dclk $drstn \
                             p3_cc_rec p3_rec_dma/s_axi $dclk $drstn] {
    create_bd_cell -type ip -vlnv xilinx.com:ip:axi_clock_converter $cc
    set mi [format "M%02d" $k]
    connect_bd_intf_net [get_bd_intf_pins $ic/${mi}_AXI] [get_bd_intf_pins $cc/S_AXI]
    connect_bd_net [get_bd_pins sys_ps8/pl_clk0] [get_bd_pins $ic/${mi}_ACLK]
    connect_bd_net [get_bd_pins sys_rstgen/peripheral_aresetn] [get_bd_pins $ic/${mi}_ARESETN]
    connect_bd_net [get_bd_pins sys_ps8/pl_clk0] [get_bd_pins $cc/s_axi_aclk]
    connect_bd_net [get_bd_pins sys_rstgen/peripheral_aresetn] [get_bd_pins $cc/s_axi_aresetn]
    connect_bd_net $ck [get_bd_pins $cc/m_axi_aclk]
    connect_bd_net $rs [get_bd_pins $cc/m_axi_aresetn]
    connect_bd_intf_net [get_bd_intf_pins $cc/M_AXI] [get_bd_intf_pins $tgt]
    incr k
}

foreach {intf base rng} {p3hw/s_axi 0x9C440000 4K p3_rep_dma/s_axi 0x9C460000 64K \
                         p3_rec_dma/s_axi 0x9C470000 64K} {
    set seg [get_bd_addr_segs $intf/*]
    if {[catch {assign_bd_address -offset $base -range $rng $seg} e]} { puts "P3B_ADDR_ERR $intf $e" }
}
assign_bd_address
puts "P3B_ADDRMAP"
foreach s [get_bd_addr_segs -quiet -of_objects [get_bd_addr_spaces sys_ps8/Data]] {
    puts "  [get_property OFFSET $s] [get_property RANGE $s] $s"
}
foreach sp {p3_rep_dma/m_src_axi p3_rec_dma/m_dest_axi} {
    foreach s [get_bd_addr_segs -quiet -of_objects [get_bd_addr_spaces $sp]] {
        puts "  $sp -> [get_property OFFSET $s] [get_property RANGE $s] $s"
    }
}
catch { set_property CONFIG.PATH_TO_FILE "$P/mem_init_sys.txt" [get_bd_cells rom_sys_0] }

if {[catch {validate_bd_design} e]} { puts "P3B_VALIDATE_ERR $e"; exit 1 }
puts "P3B_VALIDATE_OK"
save_bd_design
foreach cw {p3_nclkgen p3_dclkgen} {
    puts "P3B_CLK $cw [get_property CONFIG.FREQ_HZ [get_bd_pins $cw/clk_out1]] Hz"
}
puts "P3B_NODE_CLK_ACTUAL [get_property CONFIG.FREQ_HZ [get_bd_pins p3_nclkgen/clk_out1]]"

set_property synth_checkpoint_mode None [get_files system.bd]

set wrap [make_wrapper -files [get_files system.bd] -top -force]
foreach f [get_files -quiet *system_wrapper.v] {
    if {[string match "*imports*" $f]} { remove_files $f; puts "P3B_WRAPPER_REMOVED $f" }
}
if {[llength [get_files -quiet $wrap]] == 0} { add_files -norecurse $wrap }
update_compile_order -fileset sources_1

set top [get_files system_top.v]
set fh [open $top r]; set src [read $fh]; close $fh
if {![string match "*p3_ctrl_out*" $src]} {
    set src [string map {".enable (enable)," ".enable (enable),\n    .p3_ctrl_out (gpio_status),"} $src]
    set fh [open $top w]; puts -nonewline $fh $src; close $fh
}
puts "P3B_TOP_PATCHED [string match "*p3_ctrl_out*" $src]"

set nper [format %.3f [expr {1000.0 / $NODE_MHZ}]]
set dper [format %.3f [expr {1000.0 / $DCLK_MHZ}]]
set xper [expr {$nper < 4.0 ? $nper : 4.000}]
set xdc $P/p3_constr.xdc
set fh [open $xdc w]
puts $fh "set_clock_groups -asynchronous -group \[get_clocks -include_generated_clocks clk_pl_0\] -group \[get_clocks -include_generated_clocks rx_clk\]"
puts $fh "set p3n \[get_clocks -of_objects \[get_pins -hier -filter {NAME =~ */p3_nclkgen/inst/mmcme4_adv_inst/CLKOUT0}\]\]"
puts $fh "set p3d \[get_clocks -of_objects \[get_pins -hier -filter {NAME =~ */p3_dclkgen/inst/mmcme4_adv_inst/CLKOUT0}\]\]"
puts $fh "if {\[llength \$p3n\] != 1 || \[llength \$p3d\] != 1} { error \"P3 clocks not found: n=\$p3n d=\$p3d\" }"
puts $fh "set rxc \[get_clocks -include_generated_clocks rx_clk\]"
puts $fh "set_max_delay -datapath_only -from \$p3n -to \$p3d $nper"
puts $fh "set_max_delay -datapath_only -from \$p3d -to \$p3n $nper"
puts $fh "set_max_delay -datapath_only -from \$rxc -to \$p3n $xper"
puts $fh "set_max_delay -datapath_only -from \$p3n -to \$rxc $xper"
puts $fh "set_false_path -to \[get_cells -hier -filter {NAME =~ *p3hw/inst/*_cs1_reg*}\]"
close $fh
add_files -fileset constrs_1 -norecurse $xdc
set_property PROCESSING_ORDER LATE [get_files $xdc]
set_property USED_IN_SYNTHESIS false [get_files $xdc]

generate_target all [get_files system.bd]
if {[info exists ::env(IMPL_STRATEGY)] && $::env(IMPL_STRATEGY) ne ""} {
    set_property strategy $::env(IMPL_STRATEGY) [get_runs impl_1]
}
puts "P3B_IMPL_STRATEGY [get_property strategy [get_runs impl_1]]"
reset_run synth_1
launch_runs synth_1 -jobs 1
wait_on_run synth_1
puts "P3B_SYNTH [get_property STATUS [get_runs synth_1]]"
if {[get_property PROGRESS [get_runs synth_1]] != "100%"} { puts "P3B_SYNTH_FAILED"; exit 1 }
launch_runs impl_1 -to_step write_bitstream -jobs 1
wait_on_run impl_1
puts "P3B_IMPL [get_property STATUS [get_runs impl_1]]"
open_run impl_1
report_timing_summary -file $OUT/timing_summary.rpt -max_paths 20
report_utilization    -file $OUT/utilization.rpt
report_utilization -hierarchical -hierarchical_depth 4 -file $OUT/util_hier.rpt
report_clocks         -file $OUT/clocks.rpt
report_clock_interaction -file $OUT/clock_interaction.rpt
report_drc            -file $OUT/drc.rpt
report_io             -file $OUT/io.rpt
report_route_status   -file $OUT/route_status.rpt
set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
puts "P3B_WNS $wns WHS $whs"
foreach {nm cw} {node p3_nclkgen dma p3_dclkgen} {
    set c [get_clocks -of_objects [get_pins -hier -filter "NAME =~ */$cw/inst/mmcme4_adv_inst/CLKOUT0"]]
    set tp [get_timing_paths -quiet -max_paths 1 -nworst 1 -setup -to $c]
    if {[llength $tp]} { puts "P3B_CLK_WNS $nm $c [get_property SLACK $tp] period [get_property PERIOD $c]" }
}
foreach c [get_clocks] {
    set tp [get_timing_paths -quiet -max_paths 1 -nworst 1 -setup -group $c]
    if {[llength $tp]} { puts "P3B_GROUP_WNS $c [get_property SLACK $tp]" }
}
set ndrc [llength [get_drc_violations -quiet -filter {SEVERITY == ERROR || SEVERITY == "Critical Warning"}]]
puts "P3B_DRC_ERRORS $ndrc"
set met [expr {$wns >= 0 && $whs >= 0}]
puts "P3B_TIMING_MET $met"

set radio_expect {
    rx_clk_in_p AE5  rx_clk_in_n AF5  rx_frame_in_p AJ6  rx_frame_in_n AJ5
    rx_data_in_p[0] AD2  rx_data_in_n[0] AD1  rx_data_in_p[1] AH1  rx_data_in_n[1] AJ1
    rx_data_in_p[2] AF2  rx_data_in_n[2] AF1  rx_data_in_p[3] AG3  rx_data_in_n[3] AH3
    rx_data_in_p[4] AH2  rx_data_in_n[4] AJ2  rx_data_in_p[5] AD4  rx_data_in_n[5] AE4
    tx_clk_out_p AE3  tx_clk_out_n AF3  tx_frame_out_p AE2  tx_frame_out_n AE1
    tx_data_out_p[0] AE8  tx_data_out_n[0] AF8  tx_data_out_p[1] AD7  tx_data_out_n[1] AD6
    tx_data_out_p[2] AG8  tx_data_out_n[2] AH8  tx_data_out_p[3] AH4  tx_data_out_n[3] AJ4
    tx_data_out_p[4] AH7  tx_data_out_n[4] AH6  tx_data_out_p[5] AD10 tx_data_out_n[5] AE9
    enable AG10  txnrx AG9
    gpio_status[0] AB11  gpio_status[1] AB10  gpio_status[2] AC12  gpio_status[3] AC11
    gpio_status[4] AF11  gpio_status[5] AG11  gpio_status[6] AE12  gpio_status[7] AF12
    gpio_ctl[0] AH12  gpio_ctl[1] AH11  gpio_ctl[2] AE10  gpio_ctl[3] AF10
    gpio_en_agc AA11  gpio_sync AA10  gpio_resetb T13
    spi_csn T12  spi_clk R12  spi_mosi U10  spi_miso T10
}
set nbad 0
set fh [open $OUT/p3hw_${NODE_MHZ}_radio_pins.txt w]
puts $fh "# port | expected pin (vendor build whose bitstream == ad9361_pl.bit.bin) | placed pin | verdict"
foreach {p want} $radio_expect {
    set got [string toupper [get_property -quiet PACKAGE_PIN [get_ports -quiet $p]]]
    set ok [expr {$got eq $want}]
    if {!$ok} { incr nbad }
    puts $fh "$p | $want | $got | [expr {$ok ? {OK} : {MISMATCH}}]"
}
puts $fh "RADIO_PIN_MISMATCHES $nbad of [expr {[llength $radio_expect] / 2}]"
close $fh
puts "P3B_RADIO_PINS mismatches=$nbad of [expr {[llength $radio_expect] / 2}]"
if {$nbad > 0} { puts "P3B_RADIO_PINS_FAIL" }
set bit [glob -nocomplain $P/fmcomms2_zcu102.runs/impl_1/*.bit]
if {$bit ne ""} {
    set tag [expr {$nbad > 0 ? "_PINFAIL" : ($met ? "" : "_TIMINGFAIL")}]
    file copy -force $bit $OUT/p3hw_${NODE_MHZ}${tag}.bit
    write_hw_platform -fixed -include_bit -force $OUT/p3hw_${NODE_MHZ}${tag}.xsa
    puts "P3B_BITSTREAM $OUT/p3hw_${NODE_MHZ}${tag}.bit"
} else { puts "P3B_NO_BITSTREAM" }
puts "P3B_DONE"
