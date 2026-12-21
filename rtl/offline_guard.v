// OF01. Only power-on can enter RUN without a local acknowledgement.
// Inputs are synchronous except key_n. A soft stop cannot re-arm by timeout.
module offline_guard (
    input wire clk, rst, tick_ms, input wire [3:0] key_n,
    input wire keys_idle, hw_good, speech_good, at_rest, stop_request,
    output wire running, retry, local_ready, output wire [2:0] hint
);
    localparam BOOT=0, RUN=1, LOCKED=2, WAIT_KEY=3, RELEASE=4;
    reg [2:0] state=BOOT;
    reg [11:0] count=0;
    reg [12:0] lost_ms=0;
    (* ASYNC_REG="TRUE" *) reg [3:0] meta=0, keys=0;
    always @(posedge clk) begin
        meta<=key_n;
        keys<=meta;
    end
    wire all_free=keys_idle && (&keys);
    wire key4_only=keys_idle && keys==4'b0111;
    wire stop_now=!keys[0] || stop_request;
    wire ready=hw_good && speech_good && at_rest;
    wire stale=(lost_ms==8000);
    assign running=state==RUN && !stop_now && hw_good && !rst;
    assign retry=!keys[0];
    assign local_ready=state==WAIT_KEY;
    // Display hints: checking / release all / hold KEY4 / release / fault.
    assign hint=running ? 0 : (stale || (!hw_good && state!=BOOT)) ? 5 :
                state==RELEASE ? 4 : state==WAIT_KEY ? 3 :
                (state==LOCKED || !all_free) ? 2 : 1;
    always @(posedge clk) begin
        if(rst || (hw_good && speech_good) || retry) lost_ms<=0;
        else if(tick_ms && !stale) lost_ms<=lost_ms+1'b1;
        if(rst) begin state<=BOOT; count<=0; end
        else if(stop_request || stale || ((!keys[0] || !hw_good) && state!=BOOT)) begin
            state<=LOCKED; count<=0;
        end else case(state)
            BOOT,LOCKED: begin
                if(!ready || !all_free) count<=0;
                else if(tick_ms) begin
                    if(count==499) begin
                        state<=state==BOOT ? RUN : WAIT_KEY;
                        count<=0;
                    end else count<=count+1'b1;
                end
            end
            WAIT_KEY: begin
                if(!ready || !(all_free || key4_only)) begin state<=LOCKED; count<=0; end
                else if(!key4_only) count<=0;
                else if(tick_ms) begin
                    if(count==1999) begin state<=RELEASE; count<=0; end
                    else count<=count+1'b1;
                end
            end
            RELEASE: begin
                if(!ready || !(all_free || key4_only)) begin state<=LOCKED; count<=0; end
                else if(key4_only) count<=0;
                else if(tick_ms) begin
                    if(count==49) begin state<=RUN; count<=0; end
                    else count<=count+1'b1;
                end
            end
            RUN: count<=0;
            default: begin state<=LOCKED; count<=0; end
        endcase
    end
endmodule
