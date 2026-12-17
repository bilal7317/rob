# quartus_sta -t csm_timing_report.tcl  (run in build/quartus after a fit)
# Writes timing_paths.txt: worst setup paths and minimum-pulse-width nodes.
project_open csm_top
create_timing_netlist
read_sdc
update_timing_netlist
report_timing -setup -npaths 400 -detail summary -file timing_paths.txt -panel_name "worst setup"
report_timing -setup -npaths 60000 -nworst 1 -less_than_slack 0 -detail summary -file timing_endpoints.txt -panel_name "failing endpoints"
report_min_pulse_width -nworst 40 -file min_pulse.txt -panel_name "mpw"
delete_timing_netlist
project_close
