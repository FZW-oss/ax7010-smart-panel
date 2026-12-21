// ST7920 with simplified Chinese CGROM. Each DDRAM word holds one GB2312
// character or two ASCII bytes. Commit a snapshot between complete frames.
module lcd_status #(parameter integer CLK_PER_US=50) (
    input wire clk,
`ifdef J10_OFFLINE
    input wire [2:0] boot_hint,
    input wire [1:0] candidate,
    input wire [2:0] edit_page,
    input wire [15:0] edit_hm,
    input wire [1:0] edit_scene,
    input wire edit_once,
    input wire [5:0] edit_profile,
    input wire [3:0] edit_note,
`endif
    input wire [1:0] scene, lamp, fan,
    input wire outlet, mute, rtc_ok,
    input wire [23:0] time_bcd,
    input wire [4:0] last_voice,
    input wire [3:0] view,
    input wire listen, enabled, preparing, window_open,
    input wire alarm_on, input wire [23:0] alarm_bcd,
    input wire [1:0] alarm_scene, input wire countdown, demo,
    output wire cs, sid, sclk, rst_n
);
    wire [28:0] timer_state=alarm_on ? {alarm_on,alarm_bcd,alarm_scene,countdown,demo} : 29'd0;
`ifdef J10_OFFLINE
    wire [3:0] shown_view=enabled ? view : {1'b0,boot_hint};
    // The draft and committed task must describe the same display frame.
    wire [33:0] editor={candidate,edit_page,edit_hm,edit_scene,edit_once,edit_profile,edit_note};
`else
    wire [3:0] shown_view=view;
    wire [33:0] editor=0;
`endif
    wire [108:0] live = {editor,scene,lamp,fan,outlet,mute,rtc_ok,time_bcd,last_voice,shown_view,
                        listen,enabled,preparing,window_open,timer_state};
    reg [108:0] snapshot=0;
    wire [1:0] sc,lt,fn;
    wire out,muted,valid_time,armed,active,busy,hearing;
    wire [23:0] t;
    wire [4:0] word_id;
    wire [3:0] page;
    wire scheduled, warning, once;
    wire [1:0] target;
    wire [23:0] target_bcd;
    assign {sc,lt,fn,out,muted,valid_time,t,word_id,page,armed,active,busy,hearing,
            scheduled,target_bcd,target,warning,once}=snapshot[74:0];
    function [31:0] scene_text(input [1:0] code);
        scene_text=code==1 ? 32'hcbafc3df : code==2 ? 32'hc0ebbcd2 : 32'hc6d5cda8;
    endfunction
    function [63:0] clock_text(input [23:0] bcd);
        clock_text={4'h3,bcd[23:20],4'h3,bcd[19:16],8'h3a,4'h3,bcd[15:12],4'h3,bcd[11:8],
                    8'h3a,4'h3,bcd[7:4],4'h3,bcd[3:0]};
    endfunction
    wire [63:0] scene_name = {scene_text(sc),32'hc4a3cabd};
    wire [63:0] stamp = valid_time ? clock_text(t) : "--:--:--";
    wire [63:0] due = clock_text(target_bcd);
    function [127:0] loads(input [1:0] light_level, fan_level, input relay);
        reg [15:0] light_name, fan_name;
        begin
            light_name = light_level==3 ? 16'hb8df : light_level==2 ? 16'hd6d0 :
                         light_level==1 ? 16'hb5cd : 16'hb9d8;
            fan_name = fan_level==2 ? 16'hb8df : fan_level==1 ? 16'hb5cd : 16'hcda3;
            loads={16'hb5c6,light_name,32'hb7e7c9c8,fan_name,32'hb2e5d7f9,relay ? 16'hbfaa : 16'hb9d8};
        end
    endfunction
    wire [31:0] mode = active ? 32'hd4cbd0d0 : !armed ? 32'hcbf8b6a8 :
                       scheduled && once ? 32'hd1ddcabe : 32'hd4a4d1dd;
    // Six GB2312 characters fit after the two-character voice label. Only
    // the shorter phrases have room for the usual two ASCII spaces.
    reg [95:0] phrase;
    reg [95:0] prompt;
    always @* begin
        case (word_id)
            1: phrase={"  ",48'hb4f2bfaab5c6,"    "};
            2: phrase={"  ",48'hb9d8b1d5b5c6,"    "};
            3: phrase={"  ",80'hb5c6b5f7c1c1d2bbb5e3};
            4: phrase={"  ",64'hbdb5b5cdc1c1b6c8,"  "};
            5: phrase={"  ",64'hc6f4b6afb7e7c9c8,"  "};
            6: phrase={"  ",64'hcda3d6b9cbcdb7e7,"  "};
            7: phrase={"  ",64'hb7e7c9c8bcd3cbd9,"  "};
            8: phrase={"  ",64'hbcf5d0a1b7e7c1a6,"  "};
            9: phrase={"  ",64'hb4f2bfaab2e5d7f9,"  "};
           10: phrase={"  ",64'hb9d8b1d5b2e5d7f9,"  "};
           11: phrase=96'hbbd8b5bdc6d5cda8c4a3cabd;
           12: phrase=96'hbdf8c8ebcbafc3dfc4a3cabd;
           13: phrase=96'hbdf8c8ebc0ebbcd2c4a3cabd;
`ifdef J10_OFFLINE
           15: phrase={"  ",32'hb9d8b1d5,"      "};
           16: phrase={"  ",32'hc8b7c8cf,"      "};
           18: phrase={"  ",48'hcfc2d2bbb8f6,"    "};
           25: phrase=96'hb7e7c9c8c9e8ceaac8fdb5b5;
           26: phrase={"  ",64'hcab6b1f0d2ecb3a3,"  "};
`else
           15: phrase=96'hb7e7c9c8c9e8ceaac8fdb5b5;
`endif
           17: phrase={"  ",32'hc8a1cffb,"      "};
           19: phrase={"  ",48'hb5c6c9e8ceaa,"    "};
           20: phrase={"  ",64'hb7e7c9c8c9e8ceaa,"  "};
           21: phrase={"  ",16'hc1e3,"        "};
           22: phrase={"  ",16'hd2bb,"        "};
           23: phrase={"  ",16'hb6fe,"        "};
           24: phrase={"  ",16'hc8fd,"        "};
           27: phrase={"  ",80'hb5c6c9e8ceaad2bbb5b5};
           28: phrase={"  ",80'hb5c6c9e8ceaab6feb5b5};
           29: phrase={"  ",80'hb5c6c9e8ceaac8fdb5b5};
           30: phrase=96'hb7e7c9c8c9e8ceaad2bbb5b5;
           31: phrase=96'hb7e7c9c8c9e8ceaab6feb5b5;
`ifdef J10_OFFLINE
            default: phrase=page==3 && armed ? {"  ",48'hceb4cab6b1f0,"    "} :
                                                 {"  ",32'hd4ddcede,"  OF06"};
`else
            default: phrase={"  ",32'hd4ddcede,"      "};
`endif
        endcase
`ifdef J10_OFFLINE
        if (!armed) begin
            case(page)
                2: prompt=96'hcbc9bfaac8abb2bfb0b4bcfc; // Release all keys
                3: prompt={32'hb3a4b0b4,"K4",32'hc1bdc3eb,"  "};
                4: prompt={"  ",64'hcbc9bfaac6f4b6af,"  "};
                5: prompt={32'hb9cad5cf," K1 ",32'hd7d4bcec};
                default: prompt={"  ",64'hcfb5cdb3d7d4bcec,"  "};
            endcase
        end
`else
        if (!armed) prompt={"  ",64'hcae4b3f6cbf8b6a8,"  "};
`endif
        else if (busy) prompt={"  ",48'hd7bcb1b8d6d0,"    "};
        else if (hearing) prompt={"  ",48'hc7ebcbb5bbb0,"    "};
`ifdef J10_OFFLINE
        else if (page==2) prompt={"  ",64'hcad6b6afc4a3cabd,"  "};
        else if (page==4) prompt={64'hd3efd2f4beb2c4ac," 5",16'hc3eb};
`else
        else if (page==2) prompt={"  ",64'hcad6b6afd3c5cfc8,"  "};
`endif
        else if (page==10) prompt={"  ",64'hb3a1beb0c7d0bbbb,"  "};
        else if (page==11) prompt=96'hc7ebcfc8c6f4b6afb7e7c9c8; // Ask for the explicit fan-on phrase.
        else if (page==8) prompt={"  ",64'hcab6b1f0d2ecb3a3,"  "};
        else if (page==3) prompt={"  ",48'hceb4cab6b1f0,"    "};
        // The preceding row names the device. Keep ASCII pairs aligned.
        else if (page==6) prompt={64'hc7ebcbb5cafdd7d6,word_id==20 ? "0-2 " : "0-3 "};
        else if (page==7) prompt={"  ",64'hb5b5cebbb4edcef3,"  "};
        else if (page==9) prompt={"  ",48'hd2d1c8a1cffb,"    "};
        else if (scheduled && !valid_time) prompt={"  ",64'hcab1d6d3d2ecb3a3,"  "};
        else if (scheduled && warning) prompt={"  ",32'hbcb4bdab,scene_text(target),"  "};
        else if (scheduled) prompt={"  ",scene_text(target)," ",due[63:24]};
        else if (muted && active) prompt={32'hbeb2d2f4,64'hd0a1c8efcdacd1a7};
        else prompt={"  ",80'hcbb5d0a1c8efcdacd1a7};
    end

    reg [2:0] init_step=0;
    reg [1:0] row=0;
    reg [4:0] column=0;
    reg writing=0, fresh=1;
    wire init=init_step<6;
    wire is_data=!init && column!=0;
    wire sent;
    reg [127:0] line;
    reg [7:0] address, payload;
    wire [3:0] index=column[3:0]-4'd1;
`ifdef J10_OFFLINE
    wire [1:0] chosen=snapshot[108:107];
    // The current target and both instructions must stay together when a
    // second utterance arrives while an LCD frame is being transmitted.
    wire [127:0] choices={chosen==0 ? "> " : "  ",16'hb5c6,
                         chosen==1 ? "> " : "  ",32'hb7e7c9c8,
                         chosen==2 ? "> " : "  ",32'hb2e5d7f9};
    wire [2:0] menu;
    wire [15:0] hm;
    wire [1:0] draft_scene;
    wire draft_once;
    wire [5:0] profile;
    wire [3:0] note;
    assign {menu,hm,draft_scene,draft_once,profile,note}=snapshot[106:75];
    function [7:0] digit(input [3:0] d);
        digit=(d<10) ? {4'h3,d} : 8'h5f;
    endfunction
    wire [39:0] draft_time={digit(hm[15:12]),digit(hm[11:8]),":",digit(hm[7:4]),digit(hm[3:0])};
    // Single or daily, scene and HH:MM. Keep the three ASCII separators
    // with their adjacent ASCII fields to avoid splitting a CGROM character.
    wire [127:0] current_task={once ? 32'hb5a5b4ce : 32'hc3bfccec,"  ",scene_text(target)," ",due[63:24]};
    wire [127:0] draft_task={draft_once ? 32'hb5a5b4ce : 32'hc3bfccec,"  ",scene_text(draft_scene)," ",draft_time};
    wire [127:0] upcoming={32'hbcb4bdab,scene_text(target),"  ",due[63:24]," "};
    wire [127:0] back_exit={"S11 ",32'hb7b5bbd8,"S12 ",32'hcdcbb3f6};
    wire [127:0] clock_error={64'hcab1d6d3ceded0a7,"--:--:--"};
    wire [127:0] same_minute={112'hb2bbc4dcd1a1b5b1c7b0b7d6d6d3,"  "};
    reg [127:0] notice;
    always @* begin
        case(note)
            1: notice={64'hcab1bce4d3d0cef3,stamp};              // Invalid digit
            2: notice=clock_error;
            3: notice=same_minute;
            4: notice={80'hb6a8cab1d2d1b1a3b4e6,"      "};       // Saved
            5: notice={80'hb6a8cab1d2d1c9beb3fd,"      "};       // Deleted
            6: notice={64'hd4ddcedeb6a8cab1,"        "};         // No task
            7: notice={64'hb6a8cab1d2d1b5bd,stamp};              // Due
            8: notice={112'hcad6b6afd3c5cfc8d2d1ccf8b9fd,"  "}; // Manual priority
            9: notice={112'hb2d9d7f7b7b1c3a6c7ebc9d4baf3,"  "};
           10: notice={64'hcae4c8ebb3accab1,"        "};         // Timeout
           11: notice={80'hb6a8cab1d2d1caa7d0a7,"      "};       // Expired
           default: notice={16{8'h20}};
        endcase
    end
    reg [127:0] menu_line;
    always @* begin
        menu_line=back_exit;
        case(menu)
            1: case(row)
                0: menu_line={64'hb6a8cab1d7dcc0c0,stamp};
                1: menu_line=scheduled ? current_task : {64'hd4ddcedeb6a8cab1,"        "};
                2: menu_line={"S1",32'hc9e8d6c3,"  S2",32'hc9beb3fd,"  "};
                3: menu_line={"S12 ",32'hcdcbb3f6,"        "};
            endcase
            2: case(row)
                0: menu_line={64'hcae4c8ebcab1bce4,stamp};
                1: menu_line={32'hcab1bce4,"  ",draft_time,"     "};
                2: menu_line={"S1-9",32'hcafdd7d6,"S10 ",16'hc1e3,"  "};
                3: menu_line={"S11 ",32'hcdcbb8f1,"S12 ",32'hcdcbb3f6};
            endcase
            3: case(row)
                0: menu_line={64'hd1a1d4f1b3a1beb0,"  ",draft_time," "};
                1: menu_line={"S1",scene_text(0),"  S2",scene_text(1),"  "};
                2: menu_line={"S3",scene_text(2),"          "};
                3: menu_line=back_exit;
            endcase
            4: case(row)
                0: menu_line={64'hd6d8b8b4b7bdcabd,"  ",draft_time," "};
                1: menu_line={"S1",32'hb5a5b4ce,"  S2",32'hc3bfccec,"  "};
                2: menu_line={32'hb3a1beb0,"  ",scene_text(draft_scene),"      "};
                3: menu_line=back_exit;
            endcase
            5: case(row)
                0: menu_line=hm==t[23:8] ? same_minute :
                    {hm<t[23:8] ? 32'hc3f7ccec : 32'hbdf1ccec,32'hbfaacabc,"S11 ",32'hb7b5bbd8};
                1: menu_line=draft_task;
                2: menu_line=loads(profile[1:0],profile[3:2],profile[4]);
                3: menu_line={"S16 ",32'hb1a3b4e6,"S12 ",32'hcdcbb3f6};
            endcase
            6: case(row)
                0: menu_line={64'hc9beb3fdb6a8cab1,stamp};
                1: menu_line=scheduled ? current_task : {64'hd4ddcedeb6a8cab1,"        "};
                2: menu_line={"S11 ",32'hb7b5bbd8,"        "};
                3: menu_line={"S16 ",32'hc9beb3fd,"S12 ",32'hcdcbb3f6};
            endcase
            default: menu_line={16{8'h20}};
        endcase
        if(row==0) begin
            if(note!=0) menu_line=notice;
            else if(!valid_time) menu_line=clock_error;
            else if(warning) menu_line=upcoming;
        end
    end
`endif
    always @* begin
        case (row)
            0: begin address=8'h80; line={scene_name,stamp}; end
            1: begin
                address=8'h90;
                line=loads(lt,fn,out);
            end
            2: begin address=8'h88; line={32'hd3efd2f4,phrase}; end
            default: begin address=8'h98; line={mode,prompt}; end
        endcase
`ifdef J10_OFFLINE
        if(armed) begin
            if(menu!=0) line=menu_line;
            else if(page==5) begin
                if(row==0) line={32'hb9d8b1d5,"    ",64'hcbb5cfc2d2bbb8f6};
                if(row==2) line=choices;
                if(row==3 && !busy && !hearing)
                    line={48'hcbb5c8b7c8cf,"  ",64'hbbf2cbb5c8a1cffb};
            end
            else if(page==4 && row==2)
                line={112'hc1acd0f8c8fdb4ceceb4cab6b1f0,"  "};
            else if(row==3 && !busy && !hearing) begin
                if(page==0 || page==1) begin
                    if(note!=0) line=notice;
                    else if(scheduled && warning) line=upcoming;
                    else if(scheduled) line=valid_time ? current_task : clock_error;
                    else if(!muted) line={80'hcbb5d0a1c8efcdacd1a7," / S16"};
                end
            end
            // Keep the alert visible without hiding a prompt or a refusal.
            if(menu==0 && row==0 && (busy || hearing || (page!=0 && page!=1))) begin
                if(note!=0) line=notice;
                else if(scheduled && warning) line=upcoming;
            end
        end
`endif
        case (init_step)
            0,1: payload=8'h30;
            2: payload=8'h08;
            3: payload=8'h01;
            4: payload=8'h06;
            5: payload=8'h0c;
            default: payload=is_data ? line[127-index*8 -: 8] : address;
        endcase
    end

    always @(posedge clk) begin
        if (!init && !writing && (fresh || live!=snapshot)) begin
            snapshot <= live;
            fresh <= 0;
            writing <= 1;
        end
        if (sent) begin
            if (init) init_step <= init_step + 1'b1;
            else if (column<16) column <= column + 1'b1;
            else begin
                column <= 0;
                row <= row + 1'b1;
                if (row==3) writing <= 0;
            end
        end
    end
    st7920_tx #(.CLK_PER_US(CLK_PER_US)) tx (
        .clk(clk),.valid(init || writing),.is_data(is_data),.data(payload),.sent(sent),
        .rst_n(rst_n),.cs(cs),.sid(sid),.sclk(sclk)
    );
endmodule
