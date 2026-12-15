`timescale 1ns / 1ps
// ============================================================================
//  tb_isac_controller.sv — Cycle-Accurate Vivado XSim Verification of
//  Simulink HDL Coder `ISAC_CFAR_Classifier_DUT.v` across all 32 CPIs
//  (131,072 Range-Doppler cells) against Sionna RT + Simulink Golden Reference
// ============================================================================

module tb_isac_controller;

    localparam int N_CELLS = 32 * 64 * 64; // 131,072

    logic        clk = 1'b0;
    always #2.5 clk = ~clk; // 200 MHz sim clock

    logic        reset;
    logic        valid_in;
    logic [15:0] rd_pwr_u16;
    logic [5:0]  range_idx_u6;
    logic [5:0]  doppler_idx_u6;

    wire         ce_out;
    wire         valid_out;
    wire         cfar_hit;
    wire  [1:0]  class_id_u2;
    wire  [15:0] cut_pwr_u16;
    wire  [5:0]  range_out_u6;
    wire  [5:0]  doppler_out_u6;

    ISAC_CFAR_Classifier_DUT dut (
        .clk            (clk),
        .reset          (reset),
        .clk_enable     (1'b1),
        .valid_in       (valid_in),
        .rd_pwr_u16     (rd_pwr_u16),
        .range_idx_u6   (range_idx_u6),
        .doppler_idx_u6 (doppler_idx_u6),
        .ce_out         (ce_out),
        .valid_out      (valid_out),
        .cfar_hit       (cfar_hit),
        .class_id_u2    (class_id_u2),
        .cut_pwr_u16    (cut_pwr_u16),
        .range_out_u6   (range_out_u6),
        .doppler_out_u6 (doppler_out_u6)
    );

    byte unsigned stim_bytes   [0 : 2*N_CELLS - 1];
    byte unsigned golden_bytes [0 : N_CELLS - 1];

    int fd_stim, fd_gold, n_read;
    int out_idx = 0;
    int err_cnt = 0;
    int uav_hits = 0;
    int veh_hits = 0;

    initial begin
        fd_stim = $fopen("../02_sionna_isac/export/rd_stimulus_32x64x64_u16.bin", "rb");
        if (fd_stim == 0) begin
            $display("FATAL: Cannot open rd_stimulus_32x64x64_u16.bin");
            $finish(1);
        end
        n_read = $fread(stim_bytes, fd_stim);
        $fclose(fd_stim);

        fd_gold = $fopen("../02_sionna_isac/export/rd_golden_hits_32x64x64_u8.bin", "rb");
        if (fd_gold == 0) begin
            $display("FATAL: Cannot open rd_golden_hits_32x64x64_u8.bin");
            $finish(1);
        end
        n_read = $fread(golden_bytes, fd_gold);
        $fclose(fd_gold);

        reset          = 1'b1;
        valid_in       = 1'b0;
        rd_pwr_u16     = 16'd0;
        range_idx_u6   = 6'd0;
        doppler_idx_u6 = 6'd0;

        repeat (6) @(posedge clk);
        @(negedge clk);
        reset = 1'b0;

        for (int i = 0; i < N_CELLS; i++) begin
            @(negedge clk);
            valid_in       = 1'b1;
            rd_pwr_u16     = {stim_bytes[2*i + 1], stim_bytes[2*i]};
            range_idx_u6   = (i >> 6) & 6'h3F;
            doppler_idx_u6 = i & 6'h3F;
        end

        @(negedge clk);
        valid_in   = 1'b0;
        rd_pwr_u16 = 16'd0;

        repeat (40) @(posedge clk);

        $display("[XSIM-ISAC] Verified %0d / %0d cells | Bit Mismatches = %0d | UAV cells = %0d | Vehicle cells = %0d",
                 out_idx, N_CELLS, err_cnt, uav_hits, veh_hits);
        if (out_idx != N_CELLS || err_cnt != 0) begin
            $display("FAIL: XSIM bit-exact check failed!");
            $finish(1);
        end
        $display("PASS: 100.00%% BIT-EXACT RTL MATCH!");
        $finish(0);
    end

    always @(posedge clk) begin
        if (!reset && valid_out) begin
            if (out_idx < N_CELLS) begin
                if (class_id_u2 !== golden_bytes[out_idx][1:0]) begin
                    if (err_cnt < 10)
                        $display("MISMATCH @ idx=%0d: got=%0d exp=%0d", out_idx, class_id_u2, golden_bytes[out_idx]);
                    err_cnt++;
                end
                if (class_id_u2 == 2'd2) uav_hits++;
                if (class_id_u2 == 2'd1) veh_hits++;
            end
            out_idx++;
        end
    end

endmodule
