`timescale 1ns / 1ps
//=====================================================================
// adxl345_spi_master
//---------------------------------------------------------------------
// 4-wire SPI master for the Analog Devices ADXL345 accelerometer.
//
// Configures the device on power-up, then performs a multi-byte burst
// read of DATAX0..DATAZ1 (0x32..0x37) at SAMPLE_HZ.
//
// SPI mode 3 (CPOL=1, CPHA=1) as required by the ADXL345 datasheet:
//   - SCLK idles high
//   - MOSI is driven on the falling edge
//   - MISO is sampled on the rising edge
//
// Command byte format is [R/W][MB][A5:A0]:
//   R/W = 1 -> read, MB = 1 -> multi-byte
//   burst read of 0x32  ->  0x80 | 0x40 | 0x32 = 0xF2
//
// Replaces the original adxl_spi.v, which never drove MOSI, never
// deasserted CS, and clocked its FSM off a divided register output.
//=====================================================================
module adxl345_spi_master #(
    parameter integer CLK_HZ    = 50_000_000,  // DE10-Standard CLOCK_50
    parameter integer SPI_HZ    = 1_000_000,   // 1 MHz SCLK (ADXL345 max 5 MHz)
    parameter integer SAMPLE_HZ = 100          // 100 Hz burst-read rate
)(
    input  wire               clk,
    input  wire               reset,        // synchronous, active high

    // --- SPI bus to ADXL345 ---
    output reg                sclk,
    output reg                mosi,
    input  wire               miso,
    output reg                cs_n,

    // --- sample output ---
    output reg signed [15:0]  accel_x,
    output reg signed [15:0]  accel_y,
    output reg signed [15:0]  accel_z,
    output reg                data_valid,   // 1-cycle strobe, new sample ready
    output reg                sensor_ready  // high once configuration completes
);

    // -----------------------------------------------------------------
    // Timing constants
    // -----------------------------------------------------------------
    localparam integer HALF_DIV   = CLK_HZ / (2 * SPI_HZ); // 25  -> 1 MHz SCLK
    localparam integer SAMPLE_DIV = CLK_HZ / SAMPLE_HZ;    // 500_000 -> 100 Hz

    localparam integer HALF_W = $clog2(HALF_DIV);
    localparam integer SAMP_W = $clog2(SAMPLE_DIV);

    // -----------------------------------------------------------------
    // ADXL345 register map / configuration payload
    //   0x2C BW_RATE     = 0x0A -> output data rate 100 Hz
    //   0x2D POWER_CTL   = 0x08 -> MEASURE bit set
    //   0x31 DATA_FORMAT = 0x0B -> FULL_RES = 1, range = +/-16 g
    //                              => 3.9 mg/LSB, so 4 g == 1026 LSB
    // -----------------------------------------------------------------
    localparam [7:0] REG_BW_RATE     = 8'h2C;
    localparam [7:0] REG_POWER_CTL   = 8'h2D;
    localparam [7:0] REG_DATA_FORMAT = 8'h31;
    localparam [7:0] CMD_BURST_READ  = 8'hF2; // read | multi-byte | 0x32

    localparam integer CFG_BYTES = 6;         // 3 register writes, 2 bytes each

    function [7:0] cfg_byte;
        input [2:0] idx;
        begin
            case (idx)
                3'd0: cfg_byte = REG_DATA_FORMAT;
                3'd1: cfg_byte = 8'h0B;
                3'd2: cfg_byte = REG_BW_RATE;
                3'd3: cfg_byte = 8'h0A;
                3'd4: cfg_byte = REG_POWER_CTL;
                3'd5: cfg_byte = 8'h08;
                default: cfg_byte = 8'h00;
            endcase
        end
    endfunction

    // =================================================================
    // Byte-level SPI shift engine
    // Owns: sclk, mosi, tx_sh, rx_sh, bit_cnt, half_cnt, byte_busy,
    //       byte_done, sclk_ph
    // =================================================================
    reg  [7:0]          tx_sh, rx_sh;
    reg  [2:0]          bit_cnt;
    reg  [HALF_W-1:0]   half_cnt;
    reg                 sclk_ph;    // 0 -> next edge is falling, 1 -> rising
    reg                 byte_busy;
    reg                 byte_done;  // 1-cycle strobe

    reg                 byte_start; // driven by sequencer
    reg  [7:0]          byte_tx;    // driven by sequencer

    always @(posedge clk) begin
        byte_done <= 1'b0;

        if (reset) begin
            sclk      <= 1'b1;      // CPOL = 1, idle high
            mosi      <= 1'b0;
            tx_sh     <= 8'h00;
            rx_sh     <= 8'h00;
            bit_cnt   <= 3'd0;
            half_cnt  <= {HALF_W{1'b0}};
            sclk_ph   <= 1'b0;
            byte_busy <= 1'b0;
        end
        else if (byte_busy) begin
            if (half_cnt == HALF_DIV[HALF_W-1:0] - 1'b1) begin
                half_cnt <= {HALF_W{1'b0}};

                if (sclk_ph == 1'b0) begin
                    // ---- falling edge: present the next MOSI bit ----
                    sclk    <= 1'b0;
                    mosi    <= tx_sh[7];
                    sclk_ph <= 1'b1;
                end
                else begin
                    // ---- rising edge: sample MISO ----
                    sclk    <= 1'b1;
                    rx_sh   <= {rx_sh[6:0], miso};
                    tx_sh   <= {tx_sh[6:0], 1'b0};
                    sclk_ph <= 1'b0;
                    bit_cnt <= bit_cnt + 3'd1;
                    if (bit_cnt == 3'd7) begin
                        byte_busy <= 1'b0;
                        byte_done <= 1'b1;
                    end
                end
            end
            else begin
                half_cnt <= half_cnt + 1'b1;
            end
        end
        else if (byte_start) begin
            tx_sh     <= byte_tx;
            bit_cnt   <= 3'd0;
            half_cnt  <= {HALF_W{1'b0}};
            sclk_ph   <= 1'b0;
            byte_busy <= 1'b1;
        end
    end

    // =================================================================
    // Transaction sequencer
    // Owns: cs_n, byte_start, byte_tx, state, accel_*, data_valid,
    //       sensor_ready, cfg_idx, rd_idx, samp_cnt, rx buffer
    // =================================================================
    localparam [2:0] S_CFG_ASSERT = 3'd0,
                     S_CFG_SEND   = 3'd1,
                     S_CFG_WAIT   = 3'd2,
                     S_CFG_GAP    = 3'd3,
                     S_IDLE       = 3'd4,
                     S_RD_SEND    = 3'd5,
                     S_RD_WAIT    = 3'd6,
                     S_RD_END     = 3'd7;

    reg [2:0]        state;
    reg [2:0]        cfg_idx;
    reg [2:0]        rd_idx;     // 0 = command byte, 1..6 = data bytes
    reg [SAMP_W-1:0] samp_cnt;
    reg [7:0]        d0, d1, d2, d3, d4, d5;

    always @(posedge clk) begin
        data_valid <= 1'b0;
        byte_start <= 1'b0;

        if (reset) begin
            state        <= S_CFG_ASSERT;
            cs_n         <= 1'b1;
            cfg_idx      <= 3'd0;
            rd_idx       <= 3'd0;
            samp_cnt     <= {SAMP_W{1'b0}};
            sensor_ready <= 1'b0;
            accel_x      <= 16'sd0;
            accel_y      <= 16'sd0;
            accel_z      <= 16'sd0;
            byte_tx      <= 8'h00;
            {d0,d1,d2,d3,d4,d5} <= 48'd0;
        end
        else begin
            // free-running 100 Hz sample tick
            if (samp_cnt == SAMPLE_DIV[SAMP_W-1:0] - 1'b1)
                samp_cnt <= {SAMP_W{1'b0}};
            else
                samp_cnt <= samp_cnt + 1'b1;

            case (state)

            // ---------------- configuration writes ----------------
            S_CFG_ASSERT: begin
                cs_n  <= 1'b0;              // frame each register write
                state <= S_CFG_SEND;
            end

            S_CFG_SEND: begin
                byte_tx    <= cfg_byte(cfg_idx);
                byte_start <= 1'b1;
                state      <= S_CFG_WAIT;
            end

            S_CFG_WAIT: begin
                if (byte_done) begin
                    if (cfg_idx[0] == 1'b0) begin
                        // just sent the address byte, data byte follows
                        cfg_idx <= cfg_idx + 3'd1;
                        state   <= S_CFG_SEND;
                    end
                    else begin
                        // pair complete -> release CS
                        cs_n  <= 1'b1;
                        state <= S_CFG_GAP;
                    end
                end
            end

            S_CFG_GAP: begin
                if (cfg_idx == CFG_BYTES[2:0] - 1'b1) begin
                    sensor_ready <= 1'b1;
                    state        <= S_IDLE;
                end
                else begin
                    cfg_idx <= cfg_idx + 3'd1;
                    state   <= S_CFG_ASSERT;
                end
            end

            // ---------------- wait for next sample ----------------
            S_IDLE: begin
                cs_n <= 1'b1;
                if (samp_cnt == {SAMP_W{1'b0}}) begin
                    rd_idx <= 3'd0;
                    cs_n   <= 1'b0;         // one CS frame for the whole burst
                    state  <= S_RD_SEND;
                end
            end

            // ---------------- burst read ----------------
            S_RD_SEND: begin
                byte_tx    <= (rd_idx == 3'd0) ? CMD_BURST_READ : 8'h00;
                byte_start <= 1'b1;
                state      <= S_RD_WAIT;
            end

            S_RD_WAIT: begin
                if (byte_done) begin
                    case (rd_idx)
                        3'd1: d0 <= rx_sh;  // DATAX0
                        3'd2: d1 <= rx_sh;  // DATAX1
                        3'd3: d2 <= rx_sh;  // DATAY0
                        3'd4: d3 <= rx_sh;  // DATAY1
                        3'd5: d4 <= rx_sh;  // DATAZ0
                        3'd6: d5 <= rx_sh;  // DATAZ1
                        default: ;          // rd_idx==0 is the command byte
                    endcase

                    if (rd_idx == 3'd6) begin
                        cs_n  <= 1'b1;
                        state <= S_RD_END;
                    end
                    else begin
                        rd_idx <= rd_idx + 3'd1;
                        state  <= S_RD_SEND;
                    end
                end
            end

            S_RD_END: begin
                // ADXL345 returns little-endian pairs: LSB first
                accel_x    <= {d1, d0};
                accel_y    <= {d3, d2};
                accel_z    <= {d5, d4};
                data_valid <= 1'b1;
                state      <= S_IDLE;
            end

            default: state <= S_IDLE;
            endcase
        end
    end

endmodule
