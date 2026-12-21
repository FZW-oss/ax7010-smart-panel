// OF06. The matrix supplies one debounced event per press, S1 = index 0.
// A draft never changes the running alarm. Only an explicit S16 on a
// confirmation screen produces a write, including a same-cycle cancellation.
module timer_menu #(
    parameter integer IDLE_MS=10000, NOTE_MS=2500
) (
    input wire clk, rst, tick_ms,
    input wire key_valid, input wire [3:0] key_index,
    input wire rtc_ok, input wire [23:0] now_bcd,
    input wire alarm_on, busy, fired, blocked, invalidated,
    output wire write, arm,
    output reg [2:0] page,
    output reg [15:0] hm,
    output reg [1:0] scene,
    output reg once,
    output wire [3:0] note,
    output wire timeout_exit
);
    localparam MAIN=0, LIST=1, TIME_ENTRY=2, SCENE=3, REPEAT_MODE=4,
               SAVE=5, REMOVE=6;
    localparam BAD_TIME=1, BAD_CLOCK=2, CURRENT=3, SAVED=4, REMOVED=5,
               EMPTY=6, FIRED=7, SKIPPED=8, WAITING=9, EXPIRED=10, LOST=11;
    localparam BACK=10, EXIT_MENU=11, CONFIRM=15;
    reg [15:0] idle_ms;
    reg [11:0] note_ms;
    reg [3:0] message;
    reg [2:0] digits;
    assign note=note_ms!=0 ? message : 4'd0;
    wire [3:0] digit=key_index==9 ? 4'd0 : key_index+4'd1;
    wire bad_digit=(digits==0 && digit>2) ||
                   (digits==1 && hm[15:12]==2 && digit>3) ||
                   (digits==2 && digit>5);
    wire valid_hm=hm[15:8]<=8'h23 && hm[11:8]<10 && hm[7:4]<6 && hm[3:0]<10;
    wire [3:0] error=!rtc_ok ? BAD_CLOCK : !valid_hm ? BAD_TIME :
                     now_bcd[23:8]==hm ? CURRENT : busy ? WAITING : 0;
    wire confirm=key_valid && key_index==CONFIRM && !rst;
    // Give a simultaneous key press priority on the old page. Otherwise
    // start the top-level keypad inhibit on the exact edge leaving the menu.
    assign timeout_exit=!rst && page!=MAIN && !key_valid && tick_ms && idle_ms==IDLE_MS-1;
    assign arm=page==SAVE && error==0;
    assign write=confirm && (arm || (page==REMOVE && (alarm_on || fired)));

    task tell;
        input [3:0] msg;
        begin message<=msg; note_ms<=NOTE_MS; end
    endtask
    task discard;
        begin hm<=16'hffff; digits<=0; scene<=2; once<=1; end
    endtask
    task erase_digit;
        begin
            if(digits!=0) begin
                digits<=digits-1'b1;
                case(digits)
                    1: hm<=16'hffff;
                    2: hm[11:0]<=12'hfff;
                    3: hm[7:0]<=8'hff;
                    4: hm[3:0]<=4'hf;
                endcase
            end else page<=LIST;
        end
    endtask

    always @(posedge clk) begin
        if(rst) begin
            page<=MAIN; discard();
            idle_ms<=0; note_ms<=0; message<=0;
        end else begin
            if(tick_ms && note_ms!=0) note_ms<=note_ms-1'b1;
            if(key_valid || page==MAIN || timeout_exit) idle_ms<=0;
            else if(tick_ms) idle_ms<=idle_ms+1'b1;
            if(key_valid) begin
                note_ms<=0;
                if(page==MAIN) begin
                    if(key_index==BACK) page<=LIST;
                end else if(key_index==EXIT_MENU) begin
                    page<=MAIN; discard();
                end else case(page)
                    LIST: case(key_index)
                        0: if(rtc_ok) begin page<=TIME_ENTRY; discard(); end
                           else tell(BAD_CLOCK);
                        1: if(alarm_on) page<=REMOVE; else tell(EMPTY);
                        BACK: page<=MAIN;
                        default: ;
                    endcase
                    TIME_ENTRY: begin
                        if(key_index==BACK) erase_digit();
                        else if(key_index<10) begin
                            if(bad_digit) tell(BAD_TIME);
                            else begin
                                case(digits)
                                    0: hm[15:12]<=digit;
                                    1: hm[11:8]<=digit;
                                    2: hm[7:4]<=digit;
                                    3: begin hm[3:0]<=digit; page<=SCENE; end
                                endcase
                                digits<=digits+1'b1;
                            end
                        end else tell(BAD_TIME);
                    end
                    SCENE: if(key_index==BACK) begin
                        page<=TIME_ENTRY; erase_digit();
                    end else if(key_index<=2) begin
                        scene<=key_index[1:0]; page<=REPEAT_MODE;
                    end
                    REPEAT_MODE: if(key_index==BACK) page<=SCENE;
                    else if(key_index<=1) begin once<=key_index==0; page<=SAVE; end
                    SAVE: if(key_index==BACK) page<=REPEAT_MODE;
                    else if(confirm) begin
                        if(write) begin page<=MAIN; discard(); tell(SAVED); end
                        else tell(error);
                    end
                    REMOVE: if(key_index==BACK) page<=LIST;
                    else if(confirm) begin
                        if(write) begin page<=MAIN; tell(REMOVED); end
                        else begin page<=LIST; tell(EMPTY); end
                    end
                    default: page<=LIST;
                endcase
            end else if(timeout_exit) begin
                page<=MAIN; discard(); tell(EXPIRED);
            end
            if(!write) begin
                if(invalidated) tell(LOST);
                else if(blocked) tell(SKIPPED);
                else if(fired) tell(FIRED);
            end
        end
    end
endmodule
