`timescale 1ns / 1ps
//=====================================================================
// adxl345_model  --  simulation only, NOT synthesisable
//---------------------------------------------------------------------
// Behavioural SPI slave standing in for the ADXL345.
//
// Implements enough of the device to exercise the master:
//   - SPI mode 3: samples MOSI on the rising edge, drives MISO on the
//     falling edge
//   - decodes the command byte [R/W][MB][A5:A0]
//   - accepts register writes and records them so the testbench can
//     assert that the master configured the part correctly
//   - answers a multi-byte read of 0x32 with six little-endian bytes
//     taken from the force_* backdoor inputs
//
// force_x/y/z are driven by the testbench in ADXL345 LSBs
// (3.9 mg/LSB in FULL_RES mode, so 1 g = 256 LSB, 4 g = 1026 LSB).
//=====================================================================
module adxl345_model (
    input  wire        sclk,
    input  wire        mosi,
    output reg         miso,
    input  wire        cs_n,

    // backdoor stimulus, in LSBs
    input  wire signed [15:0] force_x,
    input  wire signed [15:0] force_y,
    input  wire signed [15:0] force_z
);

    reg  [7:0]  rx;
    reg  [3:0]  bitc;
    reg  [3:0]  bytec;
    reg         is_read;
    reg  [5:0]  addr;
    reg  [47:0] out_stream;
    reg         streaming;

    // observable configuration registers, checked by the testbench
    reg [7:0] reg_bw_rate;
    reg [7:0] reg_power_ctl;
    reg [7:0] reg_data_format;

    initial begin
        miso            = 1'b0;
        rx              = 8'h00;
        bitc            = 4'd0;
        bytec           = 4'd0;
        is_read         = 1'b0;
        addr            = 6'd0;
        out_stream      = 48'd0;
        streaming       = 1'b0;
        reg_bw_rate     = 8'h00;
        reg_power_ctl   = 8'h00;
        reg_data_format = 8'h00;
    end

    // ---- CS framing ----
    always @(negedge cs_n) begin
        bitc      <= 4'd0;
        bytec     <= 4'd0;
        is_read   <= 1'b0;
        streaming <= 1'b0;
    end

    // ---- sample MOSI on the rising edge ----
    always @(posedge sclk) begin
        if (!cs_n) begin
            rx <= {rx[6:0], mosi};

            if (bitc == 4'd7) begin
                bitc <= 4'd0;

                if (bytec == 4'd0) begin
                    // command byte just completed
                    is_read <= {rx[6:0], mosi} >> 7;
                    addr    <= {rx[6:0], mosi} & 8'h3F;

                    if (({rx[6:0], mosi} >> 7) == 1'b1) begin
                        // latch a coherent sample for the burst
                        out_stream <= { force_x[7:0],  force_x[15:8],
                                        force_y[7:0],  force_y[15:8],
                                        force_z[7:0],  force_z[15:8] };
                        streaming  <= 1'b1;
                    end
                end
                else if (!is_read) begin
                    // register write: byte 1 is the data for `addr`
                    case (addr)
                        6'h2C: reg_bw_rate     <= {rx[6:0], mosi};
                        6'h2D: reg_power_ctl   <= {rx[6:0], mosi};
                        6'h31: reg_data_format <= {rx[6:0], mosi};
                        default: ;
                    endcase
                end

                bytec <= bytec + 4'd1;
            end
            else begin
                bitc <= bitc + 4'd1;
            end
        end
    end

    // ---- drive MISO on the falling edge ----
    always @(negedge sclk) begin
        if (!cs_n && streaming) begin
            miso       <= out_stream[47];
            out_stream <= {out_stream[46:0], 1'b0};
        end
    end

    always @(posedge cs_n) miso <= 1'b0;

endmodule
