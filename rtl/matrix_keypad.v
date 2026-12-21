// Passive 4x4 keypad, arbitrary ordering of the eight switch wires.
// Scan every contact in both directions. No pin is ever driven high.
module matrix_keypad #(parameter FIXED_ORDER=0)(input clk,rst,tick_slot, inout [7:0] pins,
    output reg [4:0] count, output reg fault,valid,
    output reg [3:0] number, output [23:0] map_bits, output wire all_released);
    reg [7:0] drive_low;
    (* ASYNC_REG="TRUE" *) reg [7:0] meta, samples;
    genvar p;
    generate for(p=0;p<8;p=p+1) begin: contact
        assign pins[p]=drive_low[p] ? 1'b0 : 1'bz;
    end endgenerate
    always @(posedge clk) begin
        meta<=~pins;
        samples<=meta;
    end
    reg [7:0] sources,sinks,frame_src,frame_dst;
    reg frame_done;
    wire [7:0] others=samples & ~drive_low;
    wire [7:0] src_now=sources | ((|others) ? drive_low : 8'b0);
    wire [7:0] dst_now=sinks | others;
    always @(posedge clk) begin
        frame_done<=0;
        if(rst) begin
            drive_low<=1; sources<=0; sinks<=0; frame_src<=0; frame_dst<=0;
        end else if(tick_slot) begin
            drive_low<={drive_low[6:0],drive_low[7]};
            if(drive_low[7]) begin
                frame_src<=src_now; frame_dst<=dst_now; frame_done<=1;
                sources<=0; sinks<=0;
            end else begin
                sources<=src_now; sinks<=dst_now;
            end
        end
    end

    // Four full matching 800 us frames. Reject torn scans, multiple closures
    // and phantom paths. After a chord require a fully debounced release.
    function one;
        input [7:0] mask;
        begin one=mask!=0 && (mask & (mask-8'd1))==0; end
    endfunction
    wire [7:0] fewer=frame_src & (frame_src-8'd1);
    wire single=(frame_src==frame_dst) && one(fewer);
    wire idle=(frame_src|frame_dst)==0;
    reg [7:0] trial;
    reg [2:0] repeats;
    reg released,press;
    // A quiet cycle between two key events does not imply a released matrix.
    assign all_released=released && repeats==4 && idle && !(|sources) &&
                        !(|sinks) && !press && !valid;
    always @(posedge clk) begin
        press<=0;
        if(rst) begin
            trial<=0; repeats<=0; released<=0;
        end else if(frame_done) begin
            if(!single && !idle) begin
                repeats<=0;
                if(fewer!=0 && !one(fewer)) released<=0;
            end else if(frame_src!=trial) begin
                trial<=frame_src; repeats<=1;
            end else if(repeats<4) begin
                repeats<=repeats+1'b1;
                if(repeats==3) begin
                    press<=released && single;
                    released<=idle;
                end
            end
        end
    end

    // Learn the row/column graph using the printed order S1..S16.
    // The first two switches share R1. Each subsequent first-row or
    // first-column switch adds one new wire. Check all nine intersections.
    reg [7:0] rows [0:3];
    reg [7:0] cols [0:3];
    reg [7:0] used,first;
    function [2:0] enc;
        input [7:0] m;
        begin enc={|(m&8'hf0),|(m&8'hcc),|(m&8'haa)}; end
    endfunction
    generate for(p=0;p<4;p=p+1) begin: mapping
        assign map_bits[3*p+:3]=enc(rows[p]);
        assign map_bits[12+3*p+:3]=enc(cols[p]);
    end endgenerate
    wire [7:0] common=first & trial;
    wire [7:0] fresh=trial & ~used;
    wire [7:0] target=rows[count[3:2]] | cols[count[1:0]];
    wire [3:0] r_hit,c_hit;
    generate for(p=0;p<4;p=p+1) begin: decode
        assign r_hit[p]=|(rows[p]&trial);
        assign c_hit[p]=|(cols[p]&trial);
    end endgenerate
    integer k;
    always @(posedge clk) begin
        valid<=0;
        if(rst) begin
            count<=FIXED_ORDER ? 16 : 0; fault<=0; first<=0; used<=0; number<=0;
            for(k=0;k<4;k=k+1) begin
                rows[k]<=FIXED_ORDER ? (8'h01<<k) : 0;
                cols[k]<=FIXED_ORDER ? (8'h10<<k) : 0;
            end
        end else if(press && !fault) begin
            if(count==16) begin
                if((|r_hit) && (|c_hit)) begin
                    number<={|r_hit[3:2],r_hit[3]|r_hit[1],|c_hit[3:2],c_hit[3]|c_hit[1]};
                    valid<=1;
                end
            end else begin
                used<=used|trial;
                count<=count+1'b1;
                case(count)
                    0: first<=trial;
                    1: begin
                        if(!one(common)) fault<=1;
                        rows[0]<=common; cols[0]<=first & ~common; cols[1]<=fresh;
                    end
                    2,3: begin
                        if((trial & used)!=rows[0] || !one(fresh)) fault<=1;
                        cols[count[1:0]]<=fresh;
                    end
                    4,8,12: begin
                        if((trial & used)!=cols[0] || !one(fresh)) fault<=1;
                        rows[count[3:2]]<=fresh;
                    end
                    default: if(trial!=target) fault<=1;
                endcase
            end
        end
    end
endmodule
