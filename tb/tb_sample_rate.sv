`timescale 1ns/1ps
// Checks that each channel is sampled once per millisecond with the default settings,
// and that a divider too short for a round runs back to back without losing samples.
module tb_sample_rate;
    logic clk = 0, rst_n = 0;
    always #5 clk = ~clk;   // 100 MHz

    int pass_count = 0, fail_count = 0;
    task automatic check(input string name, input logic cond);
        if (cond) begin $display("[PASS] %s", name); pass_count++; end
        else      begin $display("[FAIL] %s", name); fail_count++; end
    endtask

    int at [0:1][0:2][0:3];
    int seen [0:1][0:2];
    int now = 0;
    always @(posedge clk) now++;

    genvar g;
    generate for (g = 0; g < 2; g++) begin : u
        wire start, valid, done, sclk, convst_n;
        wire [1:0] sel, ch, cur;
        wire [15:0] data, d0, d1, d2;
        wire [2:0] cs_n, v;
        channel_mux_fsm #(.SAMPLE_DIV(g == 0 ? 100_000 : 500)) mux (
            .clk(clk), .rst_n(rst_n), .enable(1'b1), .spi_start(start), .spi_ch_sel(sel),
            .spi_sample_data(data), .spi_sample_ch(ch), .spi_sample_valid(valid), .spi_done(done),
            .cs_n(cs_n), .ch0_data(d0), .ch0_valid(v[0]), .ch1_data(d1), .ch1_valid(v[1]),
            .ch2_data(d2), .ch2_valid(v[2]), .current_ch(cur));
        spi_adc_master_v2 spi (
            .clk(clk), .rst_n(rst_n), .start(start), .ch_sel(sel), .sclk(sclk), .convst_n(convst_n),
            .miso(1'b0), .busy(1'b0), .sample_data(data), .sample_ch(ch), .sample_valid(valid), .done(done));
        for (genvar c = 0; c < 3; c++) begin : chan
            initial seen[g][c] = 0;
            always @(posedge clk) if (v[c] && seen[g][c] < 4) begin
                at[g][c][seen[g][c]] = now; seen[g][c]++;
            end
        end
    end endgenerate

    logic even;
    initial begin
        repeat (5) @(posedge clk);
        rst_n = 1;
        #3_200_000;
        for (int c = 0; c < 3; c++) begin
            even = seen[0][c] == 4;
            for (int k = 1; k < 4; k++) even = even && (at[0][c][k] - at[0][c][k-1] == 100_000);
            check($sformatf("CH%0d sampled every 100,000 clocks (1 kHz)", c), even);
        end
        check("Short divider still samples all three channels", seen[1][0] == 4 && seen[1][1] == 4 && seen[1][2] == 4);
        $display("Results: %0d/%0d passed", pass_count, pass_count + fail_count);
        $finish;
    end
endmodule
