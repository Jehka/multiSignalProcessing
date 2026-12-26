# Simulation with Icarus Verilog:  make test
RTL := rtl/spi_adc_master_v2.v rtl/channel_mux_fsm.v rtl/axil_master_ch.v rtl/axi_moving_avg.v \
       rtl/thresh_comparator.v rtl/dsp_core.v rtl/top.v
TESTS := tb_sample_rate tb_axil_master_ch tb_dsp_core tb_top

.PHONY: test $(TESTS) clean
test: $(TESTS)
$(TESTS):
	@mkdir -p build
	@iverilog -g2012 -o build/$@.out -s $@ $(RTL) tb/clk_wiz_0_sim.v tb/$@.sv
	@echo "== $@"
	@vvp build/$@.out | tee build/$@.log
	@grep -q 'Results:' build/$@.log
	@! grep -qE 'FAIL|TIMEOUT|ERROR' build/$@.log
clean:
	rm -rf build *.vcd
