# CSM IP timing constraints. Target: 300 MHz single clock domain.
create_clock -name clk -period 3.333 [get_ports clk]
derive_clock_uncertainty
# The IP is compiled stand-alone with virtual I/O pins (no board pin-out).
# Its reset is synchronous and registered twice inside the IP (csm_top), so
# no exception is needed (an exception would also block Hyper-Retiming).
