// LD3320 SPI transaction format: MSB first, 04 writes, 05 reads.
// Keep the original internal model's timing. Physical LD3320 uses mode 2.
module spi_reg24 #(parameter HALF_CYCLES=25, MODE2=0)(
    input clk,rst,start,input [23:0] frame,input miso,
    output reg cs_n,sclk,mosi,done,output reg [7:0] result);
    reg [7:0] div_cnt;
    reg [4:0] bits_left;
    reg [23:0] shift;
    reg finish;
    always @(posedge clk) begin
        done<=0;
        if(rst) begin
            cs_n<=1; sclk<=1; mosi<=0; div_cnt<=0; bits_left<=0;
            shift<=0; result<=0; finish<=0;
        end else if(cs_n) begin
            if(start) begin
                cs_n<=0; div_cnt<=0; bits_left<=24; finish<=0;
                shift<=MODE2 ? {frame[22:0],1'b0} : frame;
                if(MODE2) mosi<=frame[23];
            end
        end else if(div_cnt==HALF_CYCLES-1) begin
            div_cnt<=0;
            if(finish) begin cs_n<=1; done<=1; finish<=0; end
            else if(sclk) begin
                sclk<=0;
                if(MODE2) result<={result[6:0],miso};
                else begin mosi<=shift[23]; shift<={shift[22:0],1'b0}; end
            end else begin
                sclk<=1;
                if(MODE2) begin mosi<=shift[23]; shift<={shift[22:0],1'b0}; end
                else result<={result[6:0],miso};
                bits_left<=bits_left-1'b1;
                if(bits_left==1) finish<=1;
            end
        end else div_cnt<=div_cnt+1'b1;
    end
endmodule

module asr_driver #(parameter HALF_CYCLES=25, PHYSICAL=0, SWITCHES_ONLY=0, LEVELS=0, CHOICES=0)(
    input clk,rst,tick_ms,irq,miso,input wire number_mode,output cs_n,sclk,mosi,
    output reg chip_reset,voice_valid,output reg [4:0] voice_cmd,
    output ready,output reg [1:0] retries,
    output reg [55:0] probe_bytes, output reg [47:0] asr_bytes,
    output reg probe_ok, output reg [7:0] init_b2,init_bf, input wire choice_mode);
    reg [23:0] program_rom[0:1023];
    reg [9:0] pc;
    reg [23:0] command_op,frame;
    wire [23:0] op;
    reg number_active,choice_active;
    // The S16 pulse resets this driver. A chip retry or automatic reload
    // must keep the same vocabulary even if the UI changes in the meantime.
    always @(posedge clk) if(rst) number_active<=PHYSICAL && LEVELS && !SWITCHES_ONLY && number_mode;
    always @(posedge clk) if(rst) choice_active<=CHOICES && choice_mode;
    always @(posedge clk) command_op<=program_rom[pc];
    generate if(PHYSICAL && SWITCHES_ONLY) begin: switch_rom
        initial $readmemh("ld3320_switches.mem",program_rom);
    end else if(PHYSICAL && LEVELS) begin: levels_rom
        initial $readmemh("ld3320_levels.mem",program_rom);
    end else if(PHYSICAL) begin: hardware_rom
        initial $readmemh("ld3320.mem",program_rom);
    end else begin: demo_rom
        initial $readmemh("asr.mem",program_rom);
    end endgenerate
    generate if(PHYSICAL && LEVELS && !SWITCHES_ONLY) begin: number_rom
        reg [23:0] words[0:1023];
        reg [23:0] number_op;
        initial $readmemh("ld3320_number.mem",words);
        always @(posedge clk) number_op<=words[pc];
        if(CHOICES) begin: confirmation
            reg [23:0] options[0:1023];
            reg [23:0] choice_op;
            initial $readmemh("ld3320_choice.mem",options);
            always @(posedge clk) choice_op<=options[pc];
            assign op=choice_active ? choice_op : number_active ? number_op : command_op;
        end else assign op=number_active ? number_op : command_op;
    end else begin: single_rom
        assign op=command_op;
    end endgenerate
    reg start;
    wire done;
    wire [7:0] data_in;
    // Validate all eight bits before narrowing C5 to a panel command.
    // ID 15 asks which device to turn off. ID 25 is the invalid fan level.
    wire command_id=(data_in>=8'd1 && data_in<=8'd14) ||
                    data_in==8'd15 || data_in==8'd19 || data_in==8'd20 || data_in==8'd25 ||
                    (data_in>=8'd27 && data_in<=8'd32);
    wire number_id=data_in==8'd2 || data_in==8'd6 || data_in==8'd10 ||
                   data_in==8'd17 || (data_in>=8'd21 && data_in<=8'd24);
    wire choice_id=data_in==8'd2 || data_in==8'd6 || data_in==8'd10 ||
                   (data_in>=8'd16 && data_in<=8'd18);
    wire levels_id=choice_active ? choice_id : number_active ? number_id : command_id;
    wire bus_cs_n;
    spi_reg24 #(.HALF_CYCLES(HALF_CYCLES),.MODE2(PHYSICAL))
        bus(clk,rst,start,frame,miso,bus_cs_n,sclk,mosi,done,data_in);
    localparam RESET_CHIP=0,FETCH=1,DECODE=2,CONFIG_BUS=3,DELAY=4,LISTEN=5,
               READ_REQ=6,READ_DONE=7,RESET_GUARD=8,POWER_UP=9,WAKE=10,
               WAKE_GUARD=11,PROBE_REQ=12,PROBE_DONE=13,PROBE_FAILED=14;
    reg [3:0] state;
    reg [3:0] probe_step;
    reg [3:0] polls;
    reg [15:0] listen_ms;
    // Assert CS without clocks after each physical reset to wake the DSP.
    assign cs_n=bus_cs_n && !(PHYSICAL && state==WAKE);
    function [23:0] probe_frame;
        input [3:0] step;
        begin case(step)
            0,1: probe_frame=24'h050600;
            2,7: probe_frame=24'h053500;
            3,9: probe_frame=24'h05b300;
            4:   probe_frame=24'h043533;
            5:   probe_frame=24'h041b55;
            6:   probe_frame=24'h04b3aa;
            default: probe_frame=24'h051b00;
        endcase end
    endfunction
    reg [7:0] remaining,first_result;
    reg [2:0] field;
    assign ready=state==LISTEN;
    function [7:0] result_address;
        input [2:0] n;
        begin case(n)
            0:result_address=8'h2b; 1:result_address=8'hb2;
            2:result_address=8'hbf; 3:result_address=8'hba;
            default:result_address=8'hc5;
        endcase end
    endfunction
    task restart_chip;
        begin state<=RESET_CHIP; chip_reset<=1; remaining<=5; pc<=0; end
    endtask
    always @(posedge clk) begin
        start<=0; voice_valid<=0;
        if(rst) begin
            restart_chip; voice_cmd<=0; retries<=0; field<=0; frame<=0; first_result<=0;
            if(PHYSICAL) begin state<=POWER_UP; chip_reset<=0; end
            probe_ok<=0; probe_bytes<=0; probe_step<=0; asr_bytes<=0;
            init_b2<=0; init_bf<=0; polls<=0; listen_ms<=0;
        end else case(state)
            POWER_UP: if(tick_ms) begin
                if(remaining==1) restart_chip; else remaining<=remaining-1'b1;
            end
            RESET_CHIP: if(tick_ms) begin
                if(remaining==1) begin chip_reset<=0; remaining<=5; state<=RESET_GUARD; end
                else remaining<=remaining-1'b1;
            end
            RESET_GUARD,DELAY: if(tick_ms) begin
                if(remaining==1) begin
                    if(PHYSICAL && state==RESET_GUARD) begin state<=WAKE; remaining<=2; end
                    else state<=FETCH;
                end else remaining<=remaining-1'b1;
            end
            WAKE,WAKE_GUARD: if(tick_ms) begin
                if(remaining==1) begin
                    if(state==WAKE) begin remaining<=2; state<=WAKE_GUARD; end
                    else state<=probe_ok ? FETCH : PROBE_REQ;
                end else remaining<=remaining-1'b1;
            end
            PROBE_REQ: begin
                start<=1; frame<=probe_frame(probe_step); state<=PROBE_DONE;
            end
            PROBE_DONE: if(done) begin
                if(frame[23:16]==5) probe_bytes<={probe_bytes[47:0],data_in};
                if(probe_step==9) begin
                    if({probe_bytes[39:0],data_in}==48'h8780ff3355aa) begin
                        probe_ok<=1; restart_chip;
                    end else begin chip_reset<=1; state<=PROBE_FAILED; end
                end else begin probe_step<=probe_step+1'b1; state<=PROBE_REQ; end
            end
            PROBE_FAILED: chip_reset<=1;
            FETCH: state<=DECODE;
            DECODE: case(op[23:16])
                8'hff: begin state<=LISTEN; listen_ms<=0; end
                1: begin pc<=pc+1'b1; remaining<=op[7:0]; state<=DELAY; end
                default: begin
                    frame<={op[23:16]==0 ? 8'h04 : 8'h05,op[15:8],op[23:16]==0 ? op[7:0] : 8'h00};
                    start<=1; state<=CONFIG_BUS;
                end
            endcase
            CONFIG_BUS: if(done) begin
                if(op[23:16]==2) init_b2<=data_in;
                if(op[23:8]==16'h03bf) init_bf<=data_in;
                if(op[23:16]==2 && data_in!=op[7:0]) begin
                    if(polls==(PHYSICAL ? 9 : 2)) begin
                        voice_valid<=1;voice_cmd<=26;retries<=0;polls<=0;restart_chip;
                    end else begin
                        polls<=polls+1'b1; retries<=retries+1'b1;
                        remaining<=PHYSICAL ? 10 : 20; state<=DELAY;
                    end
                end else begin polls<=0; retries<=0; pc<=pc+1'b1; state<=FETCH; end
            end
            LISTEN: if(irq) begin
                retries<=0; field<=0; state<=READ_REQ; asr_bytes<=0;
            end else if(PHYSICAL && tick_ms) begin
                if(listen_ms==62999) restart_chip;
                else listen_ms<=listen_ms+1'b1;
            end
            READ_REQ: begin
                frame<={8'h05,result_address(field),8'h00}; start<=1; state<=READ_DONE;
            end
            READ_DONE: if(done) begin
                case(field)
                    0: asr_bytes[47:40]<=data_in;
                    1: asr_bytes[39:32]<=data_in;
                    2: asr_bytes[31:24]<=data_in;
                    3: asr_bytes[23:16]<=data_in;
                    4: asr_bytes[15:8]<=data_in;
                    5: asr_bytes[7:0]<=data_in;
                    default:;
                endcase
                if((field==0 && !data_in[4]) || (field==1 && data_in!=8'h21) ||
                   (field==2 && data_in!=8'h35) || (field==3 && (data_in==0 || data_in>4))) begin
                    voice_valid<=1;voice_cmd<=0; restart_chip;
                end else if(field==5) begin
                    if(data_in==first_result) begin
                        voice_valid<=1;
                        if(SWITCHES_ONLY && data_in!=1 && data_in!=2 && data_in!=5 && data_in!=6)
                            voice_cmd<=0;
                        else if(LEVELS)
                            // Decode the full eight-bit C5 value before mapping
                            // the alternate fan-stop phrase to controller ID 6.
                            voice_cmd<=!levels_id ? 5'd0 : (data_in==8'd32 ? 5'd6 : data_in[4:0]);
                        else voice_cmd<=(data_in<=25) ? data_in[4:0] : 0;
                        restart_chip;
                    end else if(retries==2) begin
                        voice_valid<=1; voice_cmd<=26; retries<=3; restart_chip;
                    end else begin retries<=retries+1'b1; field<=4; state<=READ_REQ; end
                end else begin
                    if(field==4) first_result<=data_in;
                    field<=field+1'b1; state<=READ_REQ;
                end
            end
            default: restart_chip;
        endcase
    end
endmodule

// Register-level test endpoint, with no acoustic classifier. Decodes the actual
// serial MOSI bit stream and accepts only IDs loaded through the keyword FIFO.
module asr_endpoint(input clk,rst,chip_reset,inject,input [4:0] inject_id,
    input [1:0] corrupt_pairs,input cs_n,sclk,mosi,output miso,output reg irq);
    reg last_sclk;
    reg [4:0] count;
    reg [23:0] rx;
    reg [7:0] reply,code,length,declared_length,fault_left;
    reg [31:0] loaded;
    reg [4:0] result_id;
    reg second, armed;
    wire [23:0] incoming={rx[22:0],mosi};
    assign miso = !cs_n && count>=16 && count<24 ? reply[7-count[2:0]] : 1'b0;
    always @(posedge clk) begin
        last_sclk<=sclk;
        if(rst || chip_reset) begin
            irq<=0; count<=0; rx<=0; reply<=0; loaded<=0;
            code<=0; length<=0; declared_length<=0; result_id<=0;
            second<=0; fault_left<=0; armed<=0;
        end else begin
            if(inject && armed && !irq) begin
                result_id<=inject_id; irq<=1; fault_left<={6'b0,corrupt_pairs}; second<=0;
            end
            if(cs_n) count<=0;
            else if(sclk && !last_sclk) begin
                count<=count+1'b1; rx<=incoming;
                if(count==15 && incoming[15:8]==8'h05) begin
                    case(incoming[7:0])
                        8'h2b:reply<=irq ? 8'h10 : 0;
                        8'hb2:reply<=8'h21;
                        8'hbf:reply<=8'h35;
                        8'hba:reply<=loaded[result_id] ? 1 : 0;
                        8'hc5:begin
                            reply<={3'b0,result_id} ^ ((second && fault_left!=0) ? 8'h80 : 8'h00);
                            if(second && fault_left!=0) fault_left<=fault_left-1'b1;
                            second<=~second;
                        end
                        default:reply<=0;
                    endcase
                end
                if(count==23 && incoming[23:16]==8'h04) begin
                    case(incoming[15:8])
                        8'hc1:code<=incoming[7:0];
                        8'h08:if(incoming[7:0]==4) length<=0;
                        8'h05:length<=length+1'b1;
                        8'hb9:declared_length<=incoming[7:0];
                        8'h37:if(incoming[7:0]==4 && code<32 && length!=0 && length==declared_length)
                                loaded[code[4:0]]<=1;
                        8'h29:armed<=incoming[4];
                        default:;
                    endcase
                end
            end
        end
    end
endmodule
