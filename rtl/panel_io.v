// Both input devices share the same row-major command layout.
module panel_command(input [3:0] position,output [4:0] command);
    function [4:0] lookup;
        input [3:0] n;
        begin
            case(n)
                0:lookup=1; 1:lookup=2; 2:lookup=3; 3:lookup=4;
                4:lookup=5; 5:lookup=6; 6:lookup=7; 7:lookup=8;
                8:lookup=9; 9:lookup=10; 10:lookup=18; 11:lookup=14;
                12:lookup=11; 13:lookup=12; 14:lookup=13; 15:lookup=16;
            endcase
        end
    endfunction
    assign command=lookup(position);
endmodule

// Four physical keys form a two-stroke 4 x 4 command menu.
module panel_keys(input clk, rst, tick_ms, input [3:0] key_n,
                  output reg valid, output reg [4:0] cmd,
                  output reg row_pending, output reg [1:0] menu_row);
    (* ASYNC_REG="TRUE" *) reg [3:0] sync1, sync2;
    reg [3:0] candidate, stable;
    reg [2:0] samples;
    reg [13:0] remaining;
    reg armed;
    wire single = candidate==1 || candidate==2 || candidate==4 || candidate==8;
    wire [1:0] index = candidate[3] ? 3 : candidate[2] ? 2 : candidate[1] ? 1 : 0;
    wire [4:0] choice;
    panel_command layout({menu_row,index},choice);
    always @(posedge clk) begin
        sync1 <= ~key_n;
        sync2 <= sync1;
        valid <= 0;
        if(rst) begin
            sync1<=0; sync2<=0; candidate<=0; stable<=0; samples<=0;
            remaining<=0; row_pending<=0; menu_row<=0; cmd<=0; armed<=1;
        end else if(tick_ms) begin
            if(remaining!=0) remaining<=remaining-1'b1;
            if(remaining==1) row_pending<=0;
            if(sync2!=candidate) begin candidate<=sync2; samples<=1; end
            else if(samples < 4) begin
                samples<=samples+1'b1;
                if(samples==3 && stable!=candidate) begin
                    stable<=candidate;
                    if(candidate==0) armed<=1;
                    else begin
                        armed<=0;
                        if(armed && single) begin
                            if(row_pending && remaining>1) begin
                                valid<=1; cmd<=choice; row_pending<=0;
                            end else begin
                                menu_row<=index; row_pending<=1; remaining<=10000;
                            end
                        end
                    end
                end
            end
        end
    end
endmodule

module panel_pwm(input clk,rst,input [1:0] lamp,fan,output lamp_pwm,fan_pwm);
    // 50 MHz / 2000 = 25 kHz. A zero/maximum duty is fully off/on.
    reg [10:0] phase;
    always @(posedge clk)
        if(rst || phase==1999) phase<=0; else phase<=phase+1'b1;
    assign lamp_pwm = lamp==3 || (lamp==2 && phase<1200) || (lamp==1 && phase<500);
    assign fan_pwm  = fan==2 || (fan==1 && phase<1000);
endmodule

module daily_alarm #(parameter integer STALE_CYCLES=100000000)(
                   input clk,rst,input sample_valid,input [23:0] time_bcd,
                   input configure,input [23:0] requested_time,input [1:0] requested_scene,
                   input requested_enable,output reg [23:0] alarm_bcd,output reg [1:0] alarm_scene,
                   output reg enabled,output reg fire,warn,
                   input one_shot,output reg countdown);
    // Schedule is expressed as HH:MM:00. Compare BCD directly, including midnight.
    wire [7:0] hh=alarm_bcd[23:16], mm=alarm_bcd[15:8];
    function [7:0] previous_bcd;
        input [7:0] val;
        begin previous_bcd = val[3:0]==0 ? val-8'h07 : val-1'b1; end
    endfunction
    wire [7:0] warn_hh=mm!=0 ? hh : hh==0 ? 8'h23 : previous_bcd(hh);
    wire [7:0] warn_mm=mm==0 ? 8'h59 : previous_bcd(mm);
    wire [23:0] warning_time={warn_hh,warn_mm,8'h50};
    function valid_time;
        input [23:0] value;
        begin
            valid_time=value[23:16]<=8'h23 && value[19:16]<10 &&
                       value[15:12]<6 && value[11:8]<10 &&
                       value[7:4]<6 && value[3:0]<10;
        end
    endfunction
    reg [23:0] previous_sample;
    reg single_run;
    wire valid_config=valid_time(requested_time) && requested_time[7:0]==0 && requested_scene<3;
    // Without a date input, a lower HH:MM denotes a new day even if midnight
    // was not sampled. Ignore backward seconds within one minute so neither
    // edge can replay. Disarm before a deliberate clock adjustment.
    wire new_day=time_bcd[23:8]<previous_sample[23:8];
    wire changed=sample_valid && valid_time(time_bcd) && (new_day || time_bcd>previous_sample);
    wire in_window=time_bcd[23:8]==warning_time[23:8] && time_bcd[7:0]>=8'h50;
    wire passed=new_day ? (previous_sample<alarm_bcd || time_bcd>=alarm_bcd) :
                          (previous_sample<alarm_bcd && time_bcd>=alarm_bcd);
    // At 50 MHz, drop the indication after two seconds without clock progress.
    // Repeated reads of a frozen RTC must not refresh this counter.
    localparam integer AGE_W=STALE_CYCLES>1 ? $clog2(STALE_CYCLES) : 1;
    reg [AGE_W-1:0] age;
    always @(posedge clk) begin
        fire<=0; warn<=0;
        if(rst) begin
            enabled<=0; alarm_bcd<=24'h220000; alarm_scene<=1; previous_sample<=0;
            single_run<=0; countdown<=0; age<=0;
        end else if(configure && (!requested_enable || valid_config)) begin
            enabled<=requested_enable;
            single_run<=requested_enable && one_shot;
            if(valid_config) begin
                alarm_bcd<=requested_time;
                alarm_scene<=requested_scene;
            end
            // Arming while the RTC already shows the target is not a clock edge.
            previous_sample<=time_bcd;
            countdown<=0; age<=0;
        end else if(enabled && changed) begin
            previous_sample<=time_bcd;
            age<=0;
            countdown<=in_window && !(single_run && passed);
            warn<=time_bcd==warning_time && !(single_run && passed);
            fire<=time_bcd==alarm_bcd;
            // A one-shot also expires if the RTC skips over the target second.
            if(single_run && passed) enabled<=0;
        end else if(countdown) begin
            if(age==STALE_CYCLES-1) begin countdown<=0; age<=0; end
            else age<=age+1'b1;
        end
    end
endmodule
