`timescale 1ns / 1ps
//=====================================================================
// accident_detector_tb
//---------------------------------------------------------------------
// Self-checking testbench: 8 directed test vectors.
//
// Replaces the original crash_detector_tb.v, which drove the removed
// `ip` port, left spi_miso floating, contained 3 stimulus blocks rather
// than 8, and had no $display, no assertions and no pass/fail result --
// it could only be judged by eyeballing a 61 MB VCD.
//
// This bench instantiates the real top level against a behavioural
// ADXL345 slave, decodes the UART line at 115200 8N1, and measures
// impact-to-alert latency directly.
//
// Scale: FULL_RES / +/-16 g  =>  3.9 mg/LSB, 1 g = 256 LSB,
//                                4 g threshold = 1026 LSB.
//=====================================================================
module accident_detector_tb;

    // ---------------- parameters ----------------
    localparam integer CLK_HZ    = 50_000_000;
    localparam real    CLK_HALF  = 10.0;                  // ns, 50 MHz
    localparam real    BIT_TIME  = 1_000_000_000.0/115200.0; // ns per UART bit

    localparam integer G1        = 256;    // 1 g in LSB
    localparam integer THRESHOLD = 1026;   // 4 g in LSB

    // ---------------- DUT nets ----------------
    reg         clk = 1'b0;
    reg         rst_n = 1'b0;

    wire        adxl_miso, adxl_mosi, adxl_sclk, adxl_cs_n;
    wire        uart_tx_pin;
    wire        crash_led, ready_led;
    wire [1:0]  fsm_state;

    reg signed [15:0] force_x = 16'sd0;
    reg signed [15:0] force_y = 16'sd0;
    reg signed [15:0] force_z = G1;   // resting: 1 g on Z

    // ---------------- bookkeeping ----------------
    integer pass_count = 0;
    integer fail_count = 0;
    integer vector_num = 0;

    real    t_impact  = 0.0;
    real    t_alert   = 0.0;
    real    lat_first = 0.0;
    real    lat_last  = 0.0;
    real    v4_lat_frame = 0.0;   // frozen copy: later vectors reuse lat_last

    // UART capture
    reg  [7:0] frame [0:63];
    integer    frame_len = 0;
    reg        capture_en = 1'b0;

    // ---------------- clock ----------------
    always #CLK_HALF clk = ~clk;

    // ---------------- DUT ----------------
    accident_detector_top #(
        .CLK_HZ        (CLK_HZ),
        .SPI_HZ        (1_000_000),
        .SAMPLE_HZ     (100),
        .BAUD          (115200),
        .THRESHOLD_LSB (THRESHOLD),
        .PERSIST_MS    (20)
    ) uut (
        .clk         (clk),
        .rst_n       (rst_n),
        .adxl_miso   (adxl_miso),
        .adxl_mosi   (adxl_mosi),
        .adxl_sclk   (adxl_sclk),
        .adxl_cs_n   (adxl_cs_n),
        .uart_tx_pin (uart_tx_pin),
        .crash_led   (crash_led),
        .ready_led   (ready_led),
        .fsm_state   (fsm_state)
    );

    adxl345_model sensor (
        .sclk    (adxl_sclk),
        .mosi    (adxl_mosi),
        .miso    (adxl_miso),
        .cs_n    (adxl_cs_n),
        .force_x (force_x),
        .force_y (force_y),
        .force_z (force_z)
    );

    // ---------------- helpers ----------------
    task check;
        input        cond;
        input [8*64:1] msg;
        begin
            if (cond) begin
                pass_count = pass_count + 1;
                $display("    [PASS] %0s", msg);
            end
            else begin
                fail_count = fail_count + 1;
                $display("    [FAIL] %0s", msg);
            end
        end
    endtask

    task banner;
        input [8*64:1] name;
        begin
            vector_num = vector_num + 1;
            $display("");
            $display("--- Vector %0d: %0s", vector_num, name);
        end
    endtask

    // Wait for crash_led with a bounded timeout.
    // Written as a poll rather than fork/join_any so the bench stays
    // Verilog-2001 clean and runs unmodified on Icarus and ModelSim.
    task wait_alert;
        input integer timeout_ns;
        integer waited;
        begin
            waited = 0;
            while (crash_led !== 1'b1 && waited < timeout_ns) begin
                #1000;
                waited = waited + 1000;
            end
        end
    endtask

    // settle back to rest and wait for the FSM to re-arm in MONITOR
    task rearm;
        begin
            force_x = 16'sd0;
            force_y = 16'sd0;
            force_z = G1;
            wait (crash_led == 1'b0);
            wait (fsm_state == 2'b01);
            #1_000_000;   // 1 ms
        end
    endtask

    // ---------------- UART receiver: 115200 8N1 ----------------
    reg [7:0] rx_byte;
    integer   b;
    initial begin
        forever begin
            @(negedge uart_tx_pin);              // start bit
            #(BIT_TIME * 1.5);                   // centre of bit 0
            for (b = 0; b < 8; b = b + 1) begin
                rx_byte[b] = uart_tx_pin;
                #(BIT_TIME);
            end
            if (capture_en && frame_len < 64) begin
                frame[frame_len] = rx_byte;
                frame_len = frame_len + 1;
                if (rx_byte == 8'h0A) begin      // LF terminates the frame
                    lat_last = ($realtime - t_impact) / 1_000_000.0;
                end
            end
        end
    end

    task dump_frame;
        integer i;
        begin
            $write("    frame (%0d bytes): \"", frame_len);
            for (i = 0; i < frame_len; i = i + 1) begin
                if (frame[i] == 8'h0D)      $write("\\r");
                else if (frame[i] == 8'h0A) $write("\\n");
                else                        $write("%0s", frame[i]);
            end
            $write("\"\n");
        end
    endtask

    // ---------------- stimulus ----------------
    initial begin
        // Waveform dumping is opt-in: `vvp sim/accident_sim +dump`, or
        // `make wave`. A full dump of this run is ~900 MB, because the
        // bench simulates 292 ms of real time at 50 MHz. The regression
        // is self-checking, so the VCD is only needed when debugging.
        if ($test$plusargs("dump")) begin
            $dumpfile("sim/wave.vcd");
            $dumpvars(0, accident_detector_tb);
        end

        $display("=========================================================");
        $display(" FPGA Accident Detector -- directed vector regression");
        $display(" 50 MHz clk | SPI 1 MHz | 100 Hz sample | 115200 baud");
        $display(" threshold %0d LSB (4 g) | persistence 20 ms", THRESHOLD);
        $display("=========================================================");

        // ============ V1: reset and sensor configuration ============
        banner("reset, ADXL345 configuration, IDLE -> MONITOR");
        #200;
        rst_n = 1'b1;

        check(fsm_state == 2'b00, "FSM held in IDLE before sensor_ready");

        wait (ready_led == 1'b1);
        // %t formats in the 1 ps global precision, not ns -- use $realtime
        $display("    sensor_ready at %0.2f us (6 config bytes @ 1 MHz)",
                 $realtime / 1000.0);

        check(sensor.reg_data_format == 8'h0B,
              "DATA_FORMAT (0x31) written 0x0B: FULL_RES, +/-16g");
        check(sensor.reg_bw_rate == 8'h0A,
              "BW_RATE (0x2C) written 0x0A: 100 Hz output data rate");
        check(sensor.reg_power_ctl == 8'h08,
              "POWER_CTL (0x2D) written 0x08: MEASURE enabled");

        #500_000;
        check(fsm_state == 2'b01, "FSM advanced to MONITOR once armed");

        // ============ V2: quiescent 1 g ============
        banner("quiescent 1 g on Z -- must not alert");
        force_x = 0; force_y = 0; force_z = G1;
        #40_000_000;                             // 40 ms
        check(crash_led == 1'b0, "no alert while stationary at 1 g");
        check(uut.ax == G1 || uut.az == G1,
              "SPI master recovered the 1 g Z reading over the bus");

        // ============ V3: sub-threshold bump ============
        banner("sub-threshold 900 LSB (3.5 g) held 40 ms -- must not alert");
        rearm;
        force_x = 16'sd900;
        #40_000_000;
        check(crash_led == 1'b0, "900 LSB stays below the 1026 LSB threshold");

        // ============ V4: genuine crash ============
        banner("sustained 1500 LSB (5.9 g) -- must alert, measure latency");
        rearm;
        capture_en = 1'b1;
        frame_len  = 0;
        t_impact   = $realtime;
        force_x    = 16'sd1500;

        wait_alert(80_000_000);                  // timeout 80 ms
        lat_first = ($realtime - t_impact) / 1_000_000.0;

        check(crash_led == 1'b1, "crash confirmed on sustained 5.9 g impact");
        $display("    impact -> alert asserted : %0.3f ms", lat_first);

        #5_000_000;                              // let the frame finish
        capture_en   = 1'b0;
        v4_lat_frame = lat_last;
        $display("    impact -> UART frame sent: %0.3f ms", v4_lat_frame);
        dump_frame;
        check(frame_len == 31, "alert frame is 31 bytes");
        check(frame[0]=="A" && frame[1]=="L" && frame[2]=="E" &&
              frame[3]=="R" && frame[4]=="T", "frame begins with ALERT");
        check(frame[29]==8'h0D && frame[30]==8'h0A, "frame ends with CRLF");
        check(frame[8]=="+" && frame[9]=="1" && frame[10]=="5" &&
              frame[11]=="0" && frame[12]=="0", "frame reports X=+1500");

        // ============ V5: pothole transient ============
        banner("5 ms spike at 2000 LSB -- transient, must be rejected");
        rearm;
        force_x = 16'sd2000;
        #5_000_000;                              // 5 ms
        force_x = 16'sd0;
        #40_000_000;
        check(crash_led == 1'b0, "5 ms transient rejected by persistence filter");

        // ============ V6: persistence boundary ============
        banner("18 ms above threshold -- just under 20 ms, must be rejected");
        rearm;
        force_x = 16'sd1500;
        #18_000_000;                             // 18 ms
        force_x = 16'sd0;
        #40_000_000;
        check(crash_led == 1'b0, "18 ms impact does not satisfy 20 ms window");

        // ============ V7: negative axis ============
        banner("sustained -2000 LSB on Y -- signed/abs path must alert");
        rearm;
        capture_en = 1'b1;
        frame_len  = 0;
        force_y    = -16'sd2000;

        wait_alert(80_000_000);

        check(crash_led == 1'b1, "negative-going impact detected (abs value)");
        #5_000_000;
        capture_en = 1'b0;
        dump_frame;
        check(frame[16]=="-", "frame reports Y as negative");

        // ============ V8: re-arm and detect a second crash ============
        banner("second crash after the first clears -- FSM must re-arm");
        rearm;
        check(fsm_state == 2'b01, "FSM returned to MONITOR, not stuck in CONFIRM");

        force_z = 16'sd1800;
        wait_alert(80_000_000);
        check(crash_led == 1'b1, "second independent crash detected");

        // ---------------- summary ----------------
        #2_000_000;
        $display("");
        $display("=========================================================");
        $display(" RESULT: %0d passed, %0d failed, across %0d vectors",
                 pass_count, fail_count, vector_num);
        $display(" impact -> alert latency  : %0.3f ms", lat_first);
        $display(" impact -> frame complete : %0.3f ms", v4_lat_frame);
        $display("=========================================================");
        if (fail_count == 0) $display(" ALL VECTORS PASSED");
        else                 $display(" REGRESSION FAILED");
        $finish;
    end

    // global watchdog
    initial begin
        #2_000_000_000;                          // 2 s
        $display("ERROR: testbench watchdog expired");
        $finish;
    end

endmodule
