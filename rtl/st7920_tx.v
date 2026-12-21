// Present one byte until "sent" pulses. The LCD reset and instruction delays
// run on a us enable. Keep SID and SCLK still for the entire CS-low interval.
module st7920_tx #(parameter integer CLK_PER_US = 50) (
    input wire clk, valid, is_data,
    input wire [7:0] data,
    output reg sent = 0, rst_n = 0, cs = 0, sid = 0, sclk = 0
);
    localparam RESET=0, WAIT_BYTE=1, SET_DATA=2, RISE=3, FALL=4, RELEASE_CS=5;
    reg [2:0] state = RESET;
    reg [7:0] div = 0;
    reg [16:0] delay_us = 17'd99999;
    reg [23:0] shift = 0;
    reg [4:0] left = 0;
    reg slow = 0;
    always @(posedge clk) begin
        sent <= 0;
        if (div != CLK_PER_US-1) div <= div + 1'b1;
        else begin
            div <= 0;
            if (delay_us != 0) delay_us <= delay_us - 1'b1;
            else case (state)
                RESET: begin
                    rst_n <= 1;
                    delay_us <= 99999;
                    state <= WAIT_BYTE;
                end
                WAIT_BYTE: if (valid) begin
                    cs <= 1;
                    shift <= {5'b11111,1'b0,is_data,1'b0,data[7:4],4'b0,data[3:0],4'b0};
                    left <= 24;
                    slow <= !is_data && (data == 8'h01 || data == 8'h02 || data == 8'h30);
                    state <= SET_DATA;
                end
                SET_DATA: begin
                    sid <= shift[23];
                    delay_us <= 4;
                    state <= RISE;
                end
                RISE: begin
                    sclk <= 1;
                    delay_us <= 4;
                    state <= FALL;
                end
                FALL: begin
                    sclk <= 0;
                    delay_us <= 4;
                    if (left == 1) state <= RELEASE_CS;
                    else begin
                        shift <= {shift[22:0],1'b0};
                        sid <= shift[22];
                        left <= left - 1'b1;
                        state <= RISE;
                    end
                end
                RELEASE_CS: begin
                    cs <= 0;
                    sent <= 1;
                    delay_us <= slow ? 17'd4999 : 17'd249;
                    state <= WAIT_BYTE;
                end
                default: begin
                    cs <= 0;
                    sclk <= 0;
                    sid <= 0;
                    rst_n <= 0;
                    delay_us <= 99999;
                    state <= RESET;
                end
            endcase
        end
    end
endmodule
