# ============================================================================
# csm_flow.tcl - Quartus Prime Pro flow for the CSM IP (Agilex 5E 065B).
#
#   quartus_sh -t csm_flow.tcl [-root DIR] [-device PART] [-lanes N]
#                              [-stage syn|fit|sta|all] [-seed N] [-reuse]
#   -reuse  open the existing project and skip synthesis (fit / sta only)
#
#   syn  Analysis & Synthesis (quartus_syn): resource use, inferred RAM/DSP
#   fit  + Fitter (place and route), all top-level I/O are virtual pins
#   sta  + Timing Analyzer (quartus_sta) at the 300 MHz SDC
# Run from the project directory (scripts/quartus.sh creates it).
# ============================================================================
package require ::quartus::project
package require ::quartus::flow

set root   [file normalize [file join [file dirname [info script]] ..]]
set device "A5ED065BB32AE6S"
set lanes  16
set stage  "syn"
set seed   1
set reuse  0
for {set i 0} {$i < [llength $argv]} {incr i} {
  set a [lindex $argv $i]
  switch -- $a {
    -root   { incr i; set root   [file normalize [lindex $argv $i]] }
    -device { incr i; set device [lindex $argv $i] }
    -lanes  { incr i; set lanes  [lindex $argv $i] }
    -stage  { incr i; set stage  [lindex $argv $i] }
    -seed   { incr i; set seed   [lindex $argv $i] }
    -reuse  { set reuse 1 }
    default { puts "unknown option $a"; exit 2 }
  }
}
set rom [file join $root build tools trig_q.hex]
if {![file exists $rom]} { puts "missing $rom: run 'make -C tools' first"; exit 2 }

if {$reuse} {
  project_open csm_top
  # the placement seed must be set here too: a reused project keeps the old one
  set_global_assignment -name SEED $seed
  export_assignments
  set ok 1
  if {$stage eq "fit" || $stage eq "sta" || $stage eq "all"} {
    if {[catch {execute_module -tool fit} r]} { puts "FIT FAILED: $r"; set ok 0 }
  }
  if {$ok && ($stage eq "sta" || $stage eq "all")} {
    if {[catch {execute_module -tool sta} r]} { puts "STA FAILED: $r"; set ok 0 }
  }
  project_close
  exit [expr {$ok ? 0 : 1}]
}
project_new -overwrite -revision csm_top csm_top
set_global_assignment -name FAMILY "Agilex 5"
set_global_assignment -name DEVICE $device
set_global_assignment -name TOP_LEVEL_ENTITY csm_top
set fh [open [file join $root scripts rtl_files.txt] r]
foreach f [split [string trim [read $fh]] "\n"] {
  set_global_assignment -name SYSTEMVERILOG_FILE [file join $root $f]
}
close $fh
set_global_assignment -name SDC_FILE [file join $root quartus csm.sdc]
set_parameter -name LANES $lanes
set_parameter -name TRIG_ROM "\"$rom\""
set_global_assignment -name OPTIMIZATION_MODE "HIGH PERFORMANCE EFFORT"
set_global_assignment -name SEED $seed
# IP-level evaluation: no clock-domain crossings in the IP, so no register is a
# synchronizer (the default chain detection blocked Hyper-Retiming)
set_global_assignment -name SYNCHRONIZATION_REGISTER_CHAIN_LENGTH 1
# Fast Forward: report of the gain of further pipelining, per critical chain
set_global_assignment -name HYPER_RETIMER_FAST_FORWARD ON
# FSMs: plain encoding (no 'safe' recovery logic, which blocks Hyper-Retiming);
# every FSM has an explicit default branch back to its idle state in the RTL
set_global_assignment -name SAFE_STATE_MACHINE OFF
set_global_assignment -name NUM_PARALLEL_PROCESSORS ALL
# stand-alone IP compile: every port except the clock is a virtual pin
foreach p {rst avs_address avs_write avs_writedata avs_read avs_readdata avs_readdatavalid
           s_valid s_ready s_sop s_slot s_pose_x s_pose_y s_pose_th s_range irq} {
  set_instance_assignment -name VIRTUAL_PIN ON -to "${p}*"
}
export_assignments

set ok 1
if {[catch {execute_module -tool syn} r]} { puts "SYNTHESIS FAILED: $r"; set ok 0 }
if {$ok && ($stage eq "fit" || $stage eq "sta" || $stage eq "all")} {
  if {[catch {execute_module -tool fit} r]} { puts "FIT FAILED: $r"; set ok 0 }
}
if {$ok && ($stage eq "sta" || $stage eq "all")} {
  if {[catch {execute_module -tool sta} r]} { puts "STA FAILED: $r"; set ok 0 }
}
project_close
exit [expr {$ok ? 0 : 1}]
