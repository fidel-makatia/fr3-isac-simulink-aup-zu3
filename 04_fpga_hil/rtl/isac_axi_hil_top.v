`timescale 1ns / 1ps
// ============================================================================
//  isac_axi_hil_top.v — AXI4-Lite Hardware-in-the-Loop Wrapper for Simulink
//  HDL Coder `ISAC_CFAR_Classifier_DUT` on Live Real Digital AUP-ZU3 (XCZU3EG)
// ============================================================================
//  AXI4-Lite Memory Map (Base 0x8000_0000, 16 KB aperture):
//    0x0000 : CTRL_REG      [W/R] bit[0] = start_pulse (self-clearing), bit[1] = soft_rst
//    0x0004 : STATUS_REG    [R]   bit[0] = busy, bit[1] = done_latched
//    0x0008 : CYCLES_REG    [R]   32-bit exact PL clock cycle count for 4,096-cell CPI
//    0x000C : HIT_CNT_REG   [R]   {16'd0, uav_hit_cnt[7:0], veh_hit_cnt[7:0]}
//    0x0010 : UAV_PEAK_REG  [R]   {best_uav_pwr[15:0], 2'b0, best_uav_r[5:0], 2'b0, best_uav_d[5:0]}
//    0x0014 : VEH_PEAK_REG  [R]   {best_veh_pwr[15:0], 2'b0, best_veh_r[5:0], 2'b0, best_veh_d[5:0]}
//    0x0018 : SIGNATURE_REG [R]   32'h6G15_AC03 -> 32'h6615_AC03 hardware ID
//
//    0x1000 .. 0x13FC : CLASS_BITMAP_RAM [R] 256 x 32-bit words packing 2-bit class_id_u2
//                       for all 4,096 Range-Doppler cells (16 cells per 32-bit word).
//    0x2000 .. 0x3FFC : STIM_RD_BRAM     [W] 2,048 x 32-bit words packing 4,096 x uint16
//                       Range-Doppler power cells {cell[2k+1], cell[2k]}.
// ============================================================================

module isac_axi_hil_top #(
    parameter integer C_S_AXI_DATA_WIDTH = 32,
    parameter integer C_S_AXI_ADDR_WIDTH = 14
)(
    input  wire                                S_AXI_ACLK,
    input  wire                                S_AXI_ARESETN,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]       S_AXI_AWADDR,
    input  wire [2:0]                          S_AXI_AWPROT,
    input  wire                                S_AXI_AWVALID,
    output reg                                 S_AXI_AWREADY,
    input  wire [C_S_AXI_DATA_WIDTH-1:0]       S_AXI_WDATA,
    input  wire [(C_S_AXI_DATA_WIDTH/8)-1:0]   S_AXI_WSTRB,
    input  wire                                S_AXI_WVALID,
    output reg                                 S_AXI_WREADY,
    output reg  [1:0]                          S_AXI_BRESP,
    output reg                                 S_AXI_BVALID,
    input  wire                                S_AXI_BREADY,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0]       S_AXI_ARADDR,
    input  wire [2:0]                          S_AXI_ARPROT,
    input  wire                                S_AXI_ARVALID,
    output reg                                 S_AXI_ARREADY,
    output reg  [C_S_AXI_DATA_WIDTH-1:0]       S_AXI_RDATA,
    output reg  [1:0]                          S_AXI_RRESP,
    output reg                                 S_AXI_RVALID,
    input  wire                                S_AXI_RREADY,
    output wire [3:0]                          pl_led
);

    // Dual-packed stimulus BRAM: 2048 x 32-bit = 4096 x 16-bit cells
    (* ram_style = "block" *) reg [31:0] stim_bram [0:2047];
    // Packed 2-bit class output RAM: 256 x 32-bit = 4096 x 2-bit classes
    (* ram_style = "distributed" *) reg [31:0] class_ram [0:255];

    // AXI4-Lite Write Channel
    reg [C_S_AXI_ADDR_WIDTH-1:0] awaddr_lat;
    reg aw_captured, w_captured;
    reg [31:0] wdata_lat;
    reg start_pulse;
    reg soft_rst;

    wire rst_sync = (~S_AXI_ARESETN) | soft_rst;

    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            S_AXI_AWREADY <= 1'b0;
            S_AXI_WREADY  <= 1'b0;
            S_AXI_BVALID  <= 1'b0;
            S_AXI_BRESP   <= 2'b00;
            aw_captured   <= 1'b0;
            w_captured    <= 1'b0;
            awaddr_lat    <= {C_S_AXI_ADDR_WIDTH{1'b0}};
            wdata_lat     <= 32'd0;
            start_pulse   <= 1'b0;
            soft_rst      <= 1'b0;
        end else begin
            start_pulse   <= 1'b0;
            soft_rst      <= 1'b0;
            S_AXI_AWREADY <= 1'b0;
            S_AXI_WREADY  <= 1'b0;

            if (!aw_captured && S_AXI_AWVALID && !S_AXI_BVALID) begin
                S_AXI_AWREADY <= 1'b1;
                awaddr_lat    <= S_AXI_AWADDR;
                aw_captured   <= 1'b1;
            end
            if (!w_captured && S_AXI_WVALID && !S_AXI_BVALID) begin
                S_AXI_WREADY <= 1'b1;
                wdata_lat    <= S_AXI_WDATA;
                w_captured   <= 1'b1;
            end

            if (aw_captured && w_captured && !S_AXI_BVALID) begin
                if (awaddr_lat[13] == 1'b1) begin
                    // 0x2000..0x3FFC -> Stimulus BRAM write
                    stim_bram[awaddr_lat[12:2]] <= wdata_lat;
                end else if (awaddr_lat[13:2] == 12'h000) begin
                    start_pulse <= wdata_lat[0];
                    soft_rst    <= wdata_lat[1];
                end
                S_AXI_BVALID <= 1'b1;
                S_AXI_BRESP  <= 2'b00;
                aw_captured  <= 1'b0;
                w_captured   <= 1'b0;
            end else if (S_AXI_BVALID && S_AXI_BREADY) begin
                S_AXI_BVALID <= 1'b0;
            end
        end
    end

    // Streaming Engine State Machine feeding Simulink HDL Coder DUT
    localparam ST_IDLE  = 2'd0,
               ST_PRIME = 2'd1,
               ST_RUN   = 2'd2,
               ST_FLUSH = 2'd3;

    reg [1:0]  state;
    reg        busy_reg, done_reg, hb_tog;
    reg [12:0] feed_cnt;   // 0..4095
    reg [12:0] out_cnt;    // 0..4095 valid outputs collected
    reg [31:0] cycle_cnt;
    reg [31:0] bram_word_rd;

    // Fetch 32-bit word from BRAM 1 cycle ahead
    wire [10:0] next_word_addr = (state == ST_IDLE) ? 11'd0 :
                                 (state == ST_PRIME) ? 11'd0 :
                                 ((feed_cnt + 13'd1) >> 1);

    always @(posedge S_AXI_ACLK) begin
        bram_word_rd <= stim_bram[next_word_addr];
    end

    reg         dut_valid_in;
    reg  [15:0] dut_pwr_u16;
    reg  [5:0]  dut_r_u6;
    reg  [5:0]  dut_d_u6;
    reg         dut_rst;

    wire        dut_ce_out;
    wire        dut_valid_out;
    wire        dut_cfar_hit;
    wire [1:0]  dut_class_u2;
    wire [15:0] dut_cut_u16;
    wire [5:0]  dut_r_out_u6;
    wire [5:0]  dut_d_out_u6;

    ISAC_CFAR_Classifier_DUT u_simulink_isac_dut (
        .clk            (S_AXI_ACLK),
        .reset          (dut_rst),
        .clk_enable     (1'b1),
        .valid_in       (dut_valid_in),
        .rd_pwr_u16     (dut_pwr_u16),
        .range_idx_u6   (dut_r_u6),
        .doppler_idx_u6 (dut_d_u6),
        .ce_out         (dut_ce_out),
        .valid_out      (dut_valid_out),
        .cfar_hit       (dut_cfar_hit),
        .class_id_u2    (dut_class_u2),
        .cut_pwr_u16    (dut_cut_u16),
        .range_out_u6   (dut_r_out_u6),
        .doppler_out_u6 (dut_d_out_u6)
    );

    reg [7:0]  uav_hit_cnt, veh_hit_cnt;
    reg [15:0] best_uav_pwr, best_veh_pwr;
    reg [5:0]  best_uav_r, best_uav_d;
    reg [5:0]  best_veh_r, best_veh_d;
    reg [31:0] pack_shift_reg;

    always @(posedge S_AXI_ACLK) begin
        if (rst_sync) begin
            state        <= ST_IDLE;
            busy_reg     <= 1'b0;
            done_reg     <= 1'b0;
            hb_tog       <= 1'b0;
            feed_cnt     <= 13'd0;
            out_cnt      <= 13'd0;
            cycle_cnt    <= 32'd0;
            dut_valid_in <= 1'b0;
            dut_pwr_u16  <= 16'd0;
            dut_r_u6     <= 6'd0;
            dut_d_u6     <= 6'd0;
            dut_rst      <= 1'b1;
            uav_hit_cnt  <= 8'd0;
            veh_hit_cnt  <= 8'd0;
            best_uav_pwr <= 16'd0;
            best_veh_pwr <= 16'd0;
            best_uav_r   <= 6'd0;
            best_uav_d   <= 6'd0;
            best_veh_r   <= 6'd0;
            best_veh_d   <= 6'd0;
            pack_shift_reg <= 32'd0;
        end else begin
            case (state)
                ST_IDLE: begin
                    dut_valid_in <= 1'b0;
                    dut_rst      <= 1'b1;
                    if (start_pulse) begin
                        busy_reg     <= 1'b1;
                        done_reg     <= 1'b0;
                        feed_cnt     <= 13'd0;
                        out_cnt      <= 13'd0;
                        cycle_cnt    <= 32'd0;
                        uav_hit_cnt  <= 8'd0;
                        veh_hit_cnt  <= 8'd0;
                        best_uav_pwr <= 16'd0;
                        best_veh_pwr <= 16'd0;
                        best_uav_r   <= 6'd0;
                        best_uav_d   <= 6'd0;
                        best_veh_r   <= 6'd0;
                        best_veh_d   <= 6'd0;
                        pack_shift_reg <= 32'd0;
                        dut_rst      <= 1'b0;
                        state        <= ST_PRIME;
                    end
                end

                ST_PRIME: begin
                    // bram_word_rd now holds stim_bram[0] on next clock edge
                    state <= ST_RUN;
                end

                ST_RUN: begin
                    cycle_cnt    <= cycle_cnt + 32'd1;
                    dut_valid_in <= 1'b1;
                    dut_pwr_u16  <= feed_cnt[0] ? bram_word_rd[31:16] : bram_word_rd[15:0];
                    dut_r_u6     <= feed_cnt[11:6];
                    dut_d_u6     <= feed_cnt[5:0];

                    if (feed_cnt == 13'd4095) begin
                        state <= ST_FLUSH;
                    end else begin
                        feed_cnt <= feed_cnt + 13'd1;
                    end
                end

                ST_FLUSH: begin
                    cycle_cnt    <= cycle_cnt + 32'd1;
                    dut_valid_in <= 1'b0;
                    dut_pwr_u16  <= 16'd0;
                    if (out_cnt == 13'd4096) begin
                        busy_reg <= 1'b0;
                        done_reg <= 1'b1;
                        hb_tog   <= ~hb_tog;
                        state    <= ST_IDLE;
                    end
                end
            endcase

            // Capture streaming valid outputs from Simulink HDL Coder DUT
            if (state != ST_IDLE && dut_valid_out && (out_cnt < 13'd4096)) begin
                // Pack 16 cells (2 bits each) little-endian into 32-bit word
                pack_shift_reg <= {dut_class_u2, pack_shift_reg[31:2]};
                if (out_cnt[3:0] == 4'd15) begin
                    class_ram[out_cnt[11:4]] <= {dut_class_u2, pack_shift_reg[31:2]};
                end

                if (dut_class_u2 == 2'd2) begin
                    if (uav_hit_cnt != 8'hFF) uav_hit_cnt <= uav_hit_cnt + 8'd1;
                    if (dut_cut_u16 > best_uav_pwr) begin
                        best_uav_pwr <= dut_cut_u16;
                        best_uav_r   <= dut_r_out_u6;
                        best_uav_d   <= dut_d_out_u6;
                    end
                end else if (dut_class_u2 == 2'd1) begin
                    if (veh_hit_cnt != 8'hFF) veh_hit_cnt <= veh_hit_cnt + 8'd1;
                    if (dut_cut_u16 > best_veh_pwr) begin
                        best_veh_pwr <= dut_cut_u16;
                        best_veh_r   <= dut_r_out_u6;
                        best_veh_d   <= dut_d_out_u6;
                    end
                end
                out_cnt <= out_cnt + 13'd1;
            end
        end
    end

    // AXI4-Lite Read Channel
    always @(posedge S_AXI_ACLK) begin
        if (!S_AXI_ARESETN) begin
            S_AXI_ARREADY <= 1'b0;
            S_AXI_RVALID  <= 1'b0;
            S_AXI_RRESP   <= 2'b00;
            S_AXI_RDATA   <= 32'd0;
        end else begin
            S_AXI_ARREADY <= 1'b0;
            if (S_AXI_ARVALID && !S_AXI_RVALID) begin
                S_AXI_ARREADY <= 1'b1;
                S_AXI_RVALID  <= 1'b1;
                S_AXI_RRESP   <= 2'b00;
                if (S_AXI_ARADDR[13:12] == 2'b01) begin
                    // 0x1000..0x13FC -> 256-word packed 2-bit class bitmap RAM
                    S_AXI_RDATA <= class_ram[S_AXI_ARADDR[9:2]];
                end else begin
                    case (S_AXI_ARADDR[7:2])
                        6'h00: S_AXI_RDATA <= 32'd0;
                        6'h01: S_AXI_RDATA <= {30'd0, done_reg, busy_reg};
                        6'h02: S_AXI_RDATA <= cycle_cnt;
                        6'h03: S_AXI_RDATA <= {16'd0, uav_hit_cnt, veh_hit_cnt};
                        6'h04: S_AXI_RDATA <= {best_uav_pwr, 2'b00, best_uav_r, 2'b00, best_uav_d};
                        6'h05: S_AXI_RDATA <= {best_veh_pwr, 2'b00, best_veh_r, 2'b00, best_veh_d};
                        6'h06: S_AXI_RDATA <= 32'h6615_AC03;
                        default: S_AXI_RDATA <= 32'hDEAD_C0DE;
                    endcase
                end
            end else if (S_AXI_RVALID && S_AXI_RREADY) begin
                S_AXI_RVALID <= 1'b0;
            end
        end
    end

    assign pl_led = {hb_tog, (uav_hit_cnt > 8'd0), (veh_hit_cnt > 8'd0), done_reg};

endmodule
