`timescale 1ns/1ps
// DVI-compatible monochrome video on the AX7010's single HDMI connector.
module video_link (
    input wire clk50, rst, ink,
    output wire pixel_clk,
    output reg [9:0] x, y,
    output wire active,
    output wire [2:0] hdmi_p, hdmi_n,
    output wire hdmi_clk_p, hdmi_clk_n, hdmi_en
);
    wire feedback_unbuf, feedback, serial_unbuf, pixel_unbuf, serial_clk, locked;
    MMCME2_BASE #(.CLKIN1_PERIOD(20.0), .DIVCLK_DIVIDE(1), .CLKFBOUT_MULT_F(20.0),
                  .CLKOUT0_DIVIDE_F(8.0), .CLKOUT1_DIVIDE(40)) clock_gen (
        .CLKIN1(clk50), .RST(rst), .PWRDWN(1'b0), .CLKFBIN(feedback),
        .CLKFBOUT(feedback_unbuf), .CLKOUT0(serial_unbuf), .CLKOUT1(pixel_unbuf), .LOCKED(locked)
    );
    BUFG fb_buf (.I(feedback_unbuf), .O(feedback));
    BUFG serial_buf (.I(serial_unbuf), .O(serial_clk));
    BUFG pixel_buf (.I(pixel_unbuf), .O(pixel_clk));

    (* ASYNC_REG = "TRUE" *) reg [2:0] lock_sync = 3'b111;
    always @(posedge pixel_clk or negedge locked) begin
        if (!locked) lock_sync <= 3'b111;
        else lock_sync <= {lock_sync[1:0],1'b0};
    end
    wire pix_reset = lock_sync[2];
    // 800 x 525 total, negative sync, 59.524 Hz at the 25 MHz pixel clock.
    assign active = x < 640 && y < 480;
    wire hsync = !(x >= 656 && x < 752);
    wire vsync = !(y >= 490 && y < 492);
    reg hsync_d, vsync_d, active_d;
    always @(posedge pixel_clk) begin
        if (pix_reset) begin
            x <= 0; y <= 0;
            active_d <= 0; hsync_d <= 1; vsync_d <= 1;
        end else begin
            if (x == 799) begin
                x <= 0;
                y <= y == 524 ? 0 : y+1'b1;
            end else x <= x+1'b1;
            // The glyph ROM outputs ink one pixel after its coordinate input.
            active_d <= active; hsync_d <= hsync; vsync_d <= vsync;
        end
    end

    function [9:0] control_symbol;
        input [1:0] syncs;
        begin
            case(syncs)
                2'b00: control_symbol=10'b1101010100;
                2'b01: control_symbol=10'b0010101011;
                2'b10: control_symbol=10'b0101010100;
                2'b11: control_symbol=10'b1010101011;
            endcase
        end
    endfunction
    // Specialization of TMDS for the only two active data bytes, 00 and FF.
    // RGB channels have identical running disparity throughout each active interval.
    reg signed [4:0] disparity;
    reg [9:0] blue, red_green;
    wire [9:0] dark_word = disparity < 0 ? 10'b1111111111 : 10'b0100000000;
    wire [9:0] light_word = disparity < 0 ? 10'b0011111111 : 10'b1000000000;
    wire [9:0] data_word = ink ? light_word : dark_word;
    always @(posedge pixel_clk) begin
        if (pix_reset || !active_d) begin
            disparity <= 0;
            blue <= control_symbol({vsync_d,hsync_d});
            red_green <= control_symbol(2'b00);
        end else begin
            blue <= data_word; red_green <= data_word;
            if (disparity < 0) disparity <= disparity + (ink ? 5'sd6 : 5'sd10);
            else disparity <= disparity - 5'sd8;
        end
    end
    assign hdmi_en = 1'b1;
    video_tmds_lane lane_b (.clk5(serial_clk),.clk1(pixel_clk),.rst(pix_reset),.word(blue),.p(hdmi_p[0]),.n(hdmi_n[0]));
    video_tmds_lane lane_g (.clk5(serial_clk),.clk1(pixel_clk),.rst(pix_reset),.word(red_green),.p(hdmi_p[1]),.n(hdmi_n[1]));
    video_tmds_lane lane_r (.clk5(serial_clk),.clk1(pixel_clk),.rst(pix_reset),.word(red_green),.p(hdmi_p[2]),.n(hdmi_n[2]));
    video_tmds_lane lane_c (.clk5(serial_clk),.clk1(pixel_clk),.rst(pix_reset),.word(10'b0000011111),.p(hdmi_clk_p),.n(hdmi_clk_n));
endmodule

module video_tmds_lane (
    input wire clk5, clk1, rst,
    input wire [9:0] word,
    output wire p, n
);
    wire cascade1, cascade2, serial_data;
    // Red and green carry identical data but must retain separate I/O serializers.
    (* DONT_TOUCH = "TRUE" *) OSERDESE2 #(.DATA_RATE_OQ("DDR"),.DATA_RATE_TQ("SDR"),.DATA_WIDTH(10),.SERDES_MODE("SLAVE"),
                .TRISTATE_WIDTH(1)) extend (
        .CLK(clk5),.CLKDIV(clk1),.OCE(1'b1),.RST(rst),
        .D1(1'b0),.D2(1'b0),.D3(word[8]),.D4(word[9]),.D5(1'b0),.D6(1'b0),.D7(1'b0),.D8(1'b0),
        .SHIFTIN1(1'b0),.SHIFTIN2(1'b0),.SHIFTOUT1(cascade1),.SHIFTOUT2(cascade2),
        .T1(1'b0),.T2(1'b0),.T3(1'b0),.T4(1'b0),.TBYTEIN(1'b0),.TCE(1'b0)
    );
    (* DONT_TOUCH = "TRUE" *) OSERDESE2 #(.DATA_RATE_OQ("DDR"),.DATA_RATE_TQ("SDR"),.DATA_WIDTH(10),.SERDES_MODE("MASTER"),
                .TRISTATE_WIDTH(1)) serializer (
        .CLK(clk5),.CLKDIV(clk1),.OCE(1'b1),.RST(rst),.OQ(serial_data),
        .D1(word[0]),.D2(word[1]),.D3(word[2]),.D4(word[3]),.D5(word[4]),.D6(word[5]),.D7(word[6]),.D8(word[7]),
        .SHIFTIN1(cascade1),.SHIFTIN2(cascade2),
        .T1(1'b0),.T2(1'b0),.T3(1'b0),.T4(1'b0),.TBYTEIN(1'b0),.TCE(1'b0)
    );
    OBUFDS #(.IOSTANDARD("TMDS_33")) driver (.I(serial_data),.O(p),.OB(n));
endmodule
