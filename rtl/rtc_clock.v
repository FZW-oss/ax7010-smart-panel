`timescale 1ns/1ps
// Board clock is 50 MHz. set_bcd and time_bcd are packed HH:MM:SS in 24-hour BCD.
module rtc_clock #(
    parameter integer HALF_CYCLES = 64,
    parameter integer POLL_MS = 100
) (
    input wire clk, rst, tick_ms,
    input wire set_valid,
    input wire [23:0] set_bcd,
    input wire set_full,
    input wire [31:0] set_calendar,
    output wire set_allowed,
    output reg [63:0] raw_snapshot,
    output reg [7:0] read_count,
    output reg [23:0] time_bcd,
    output reg time_valid, sample_valid,
    output wire rtc_ce, rtc_sclk,
    inout wire rtc_io
);
    function bcd_ok;
        input [7:0] value, maximum;
        begin
            bcd_ok = (value[3:0] < 10) && (value <= maximum);
        end
    endfunction

    reg [31:0] queued_calendar;
    reg queued_full, verify_full;
    reg [23:0] queued_time, write_time;
    reg queued;
    reg launch, reading, short_write;
    reg [7:0] command;
    reg [63:0] payload;
    wire done;
    wire [63:0] received;
    ds1302_transfer #(.HALF_CYCLES(HALF_CYCLES)) serial (
        .clk(clk), .rst(rst), .launch(launch), .reading(reading), .short_write(short_write),
        .command(command), .payload(payload), .received(received), .done(done),
        .ce(rtc_ce), .sclk(rtc_sclk), .io(rtc_io)
    );

    wire [7:0] sec = received[7:0], minute = received[15:8], hour = received[23:16];
    wire [7:0] hour12 = {3'b000, hour[4:0]};
    wire hour12_ok = !hour[6] && hour12 != 0 && bcd_ok(hour12,8'h12);
    wire hour_ok = hour[7] ? hour12_ok : bcd_ok(hour,8'h23);
    // Add 12 in packed BCD; 08 and 09 cross a decimal carry.
    wire [7:0] pm_hour = hour12 + ((hour12[3:0] >= 8) ? 8'h18 : 8'h12);
    wire [7:0] normalized_hour = !hour[7] ? hour :
                                 (hour12 == 8'h12) ? (hour[5] ? 8'h12 : 8'h00) :
                                 (hour[5] ? pm_hour : hour12);
    wire [23:0] normalized_time = {normalized_hour, minute, sec};

    // (10 * tens + units) modulo 4 uses just three BCD bits. Calendar range is 2000..2099.
    function date_ok;
        input [31:0] date_data;
        reg [7:0] year, weekday, month, day, last_day;
        reg leap;
        begin
            {year,weekday,month,day}=date_data;
            leap=year[1:0] == (year[4] ? 2'd2 : 2'd0);
            case (month)
                8'h02: last_day = leap ? 8'h29 : 8'h28;
                8'h04,8'h06,8'h09,8'h11: last_day = 8'h30;
                default: last_day = 8'h31;
            endcase
            date_ok=month!=0 && bcd_ok(month,8'h12) && day!=0 && bcd_ok(day,last_day)
                    && weekday>=1 && weekday<=7 && bcd_ok(year,8'h99);
        end
    endfunction
    wire calendar_ok = date_ok(received[55:24]);
    assign set_allowed = bcd_ok(set_bcd[23:16],8'h23) && bcd_ok(set_bcd[15:8],8'h59)
                      && bcd_ok(set_bcd[7:0],8'h59) && (!set_full || date_ok(set_calendar));
    wire set_ok = set_valid && set_allowed;
    wire snapshot_ok = calendar_ok && hour_ok && bcd_ok(minute,8'h59) && bcd_ok(sec,8'h59);
    // The seconds check also rejects CH=1. Calendar checks reject a stuck-low serial input.
    localparam [2:0] IDLE=0, WAIT_READ=1, WAIT_UNLOCK=2, WAIT_WRITE=3, WAIT_VERIFY=4;
    reg [2:0] state;
    localparam POLL_W = (POLL_MS <= 1) ? 1 : $clog2(POLL_MS);
    reg [POLL_W-1:0] poll_count;
    reg poll_due;
    reg [31:0] calendar;
    wire verified=snapshot_ok && normalized_time==write_time && !queued &&
                  (!verify_full || (received[63:24]=={8'h80,calendar} && received[23:0]==write_time));

    always @(posedge clk) begin
        if (rst) begin
            launch <= 0; reading <= 0; short_write <= 0;
            command <= 0; payload <= 0; state <= IDLE;
            queued <= 0; queued_time <= 0; write_time <= 0;
            queued_calendar <= 0; queued_full <= 0; verify_full <= 0;
            raw_snapshot <= 0; read_count <= 0;
            calendar <= 32'h00070101;
            poll_count <= 0; poll_due <= 1;
            time_bcd <= 0; time_valid <= 0; sample_valid <= 0;
        end else begin
            launch <= 0;
            sample_valid <= 0;
            // Only completed clock burst reads are observable, including CH=1.
            if (done && (state==WAIT_READ || state==WAIT_VERIFY)) begin
                raw_snapshot <= received;
                read_count <= read_count + 1'b1;
            end
            if (tick_ms) begin
                if (poll_count == POLL_MS-1) begin
                    poll_due <= 1;
                    poll_count <= 0;
                end else poll_count <= poll_count + 1'b1;
            end
            case (state)
                IDLE: if (poll_due || queued) begin
                    launch <= 1; reading <= 1; short_write <= 0; command <= 8'hbf;
                    poll_due <= 0; state <= WAIT_READ;
                end
                WAIT_READ: if (done) begin
                    if (queued) begin
                        // Re-read calendar immediately before writing. Preserve a valid date,
                        // or initialize an unprogrammed part to Saturday, 2000-01-01 (Sun=1).
                        calendar <= queued_full ? queued_calendar :
                                    (calendar_ok ? received[55:24] : 32'h00070101);
                        verify_full <= queued_full;
                        write_time <= queued_time;
                        queued <= 0;
                        launch <= 1; reading <= 0; short_write <= 1;
                        command <= 8'h8e; payload <= 0; state <= WAIT_UNLOCK;
                    end else begin
                        time_valid <= snapshot_ok;
                        if (snapshot_ok) begin
                            time_bcd <= normalized_time; sample_valid <= 1;
                        end
                        state <= IDLE;
                    end
                end
                WAIT_UNLOCK: if (done) begin
                    // Full eight-byte clock burst. The last byte restores write protection.
                    launch <= 1; reading <= 0; short_write <= 0;
                    command <= 8'hbe; payload <= {8'h80,calendar,write_time};
                    state <= WAIT_WRITE;
                end
                WAIT_WRITE: if (done) begin
                    launch <= 1; reading <= 1; short_write <= 0;
                    command <= 8'hbf; state <= WAIT_VERIFY;
                end
                WAIT_VERIFY: if (done) begin
                    time_valid <= verified;
                    if (verified) begin
                        time_bcd <= normalized_time; sample_valid <= 1;
                    end
                    state <= IDLE;
                end
                default: state <= IDLE;
            endcase
            // Latest valid set request wins, even if a previous request is being transferred.
            if (set_ok) begin
                queued <= 1; queued_time <= set_bcd;
                queued_calendar <= set_calendar;
                queued_full <= set_full;
                time_valid <= 0; sample_valid <= 0;
            end
        end
    end
endmodule

// Complete command with its CE envelope on a single fabric clock. Shift LSB first.
module ds1302_transfer #(parameter integer HALF_CYCLES=64) (
    input wire clk, rst, launch, reading, short_write,
    input wire [7:0] command,
    input wire [63:0] payload,
    output reg [63:0] received,
    output reg done, ce, sclk,
    inout wire io
);
    localparam [2:0] IDLE=0, SETUP=1, RISE=2, FALL=3, HOLD=4, GAP=5;
    localparam DIV_W = (HALF_CYCLES <= 1) ? 1 : $clog2(HALF_CYCLES);
    reg [2:0] phase, guard_units;
    reg [DIV_W-1:0] divider;
    reg [6:0] bit_index, last_index;
    reg [71:0] transmit;
    reg read_mode, drive;
    (* ASYNC_REG = "TRUE" *) reg io_meta, io_sync;
    assign io = drive ? transmit[0] : 1'bz;
    always @(posedge clk) begin
        io_meta <= io;
        io_sync <= io_meta;
        if (rst) begin
            phase <= IDLE; guard_units <= 0; divider <= 0; bit_index <= 0; last_index <= 0;
            transmit <= 0; received <= 0; read_mode <= 0; drive <= 0;
            done <= 0; ce <= 0; sclk <= 0;
        end else begin
            done <= 0;
            if (phase == IDLE) begin
                if (launch) begin
                    bit_index <= 0; last_index <= short_write ? 15 : 71;
                    read_mode <= reading; transmit <= {payload,command};
                    ce <= 1; drive <= 1; divider <= 0; guard_units <= 3;
                    phase <= SETUP;
                end
            end else begin
                // Release after the final command bit's hold time and before the first
                // data-launch falling edge. DS1302 is push-pull while sending.
                if (phase == FALL && read_mode && bit_index == 7 && divider == HALF_CYCLES/2)
                    drive <= 0;
                if (divider == HALF_CYCLES-1) begin
                    divider <= 0;
                    case (phase)
                        SETUP: if (guard_units == 0) phase <= RISE;
                               else guard_units <= guard_units - 1'b1;
                        RISE: begin
                            if (read_mode && bit_index >= 8) received <= {io_sync,received[63:1]};
                            sclk <= 1; phase <= FALL;
                        end
                        FALL: begin
                            sclk <= 0;
                            if (bit_index == last_index) phase <= HOLD;
                            else begin
                                transmit <= {1'b0,transmit[71:1]};
                                bit_index <= bit_index + 1'b1; phase <= RISE;
                            end
                        end
                        HOLD: begin
                            ce <= 0; drive <= 0; guard_units <= 3; phase <= GAP;
                        end
                        GAP: if (guard_units == 0) begin done <= 1; phase <= IDLE; end
                             else guard_units <= guard_units - 1'b1;
                        default: phase <= IDLE;
                    endcase
                end else divider <= divider + 1'b1;
            end
        end
    end
endmodule
