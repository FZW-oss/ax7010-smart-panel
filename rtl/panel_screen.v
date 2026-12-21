// 128 x 64 monochrome logical panel in a 512 x 256 window of the HDMI raster.
module panel_screen(input pixel_clk,input [9:0] x,y,input [4:0] last_voice,
    input [3:0] view,input [1:0] scene,lamp,fan,candidate,menu_row,
    input outlet,mute,row_pending,nv_fault,rtc_valid,input [23:0] time_bcd,output ink);
    reg [47:0] frame_state=0;
    // The pixel clock is generated from the same 50 MHz oscillator. Snapshot the
    // full state during blanking so a scene/second cannot tear across a frame.
    wire [47:0] live={last_voice,view,scene,lamp,fan,candidate,menu_row,outlet,mute,
                      row_pending,nv_fault,rtc_valid,time_bcd};
    always @(posedge pixel_clk) if(x==0 && y==480) frame_state<=live;
    wire [4:0] word_id;
    wire [3:0] page;
    wire [1:0] mode,light,speed,choice,menu;
    wire socket,muted,pending,storage_error,clock_valid;
    wire [23:0] now_bcd;
    assign {word_id,page,mode,light,speed,choice,menu,socket,muted,pending,storage_error,clock_valid,now_bcd}=frame_state;
    wire [9:0] dx=x-64, dy=y-112;
    wire [6:0] sx=dx[8:2];
    wire [5:0] sy=dy[7:2];
    wire [6:0] label_glyph;
    panel_labels labels(word_id,page,mode,light,speed,choice,menu,socket,muted,pending,
                        storage_error,clock_valid,{2'b0,sy[5:4]},sx[6:4],label_glyph);
    reg [6:0] clock_glyph;
    // ASCII glyphs 1..10 are 0..9; 11 is colon and 12 is dash.
    always @* case(sx[5:3])
        2,5: clock_glyph=11;
        0: clock_glyph=clock_valid ? now_bcd[23:20]+1 : 12;
        1: clock_glyph=clock_valid ? now_bcd[19:16]+1 : 12;
        3: clock_glyph=clock_valid ? now_bcd[15:12]+1 : 12;
        4: clock_glyph=clock_valid ? now_bcd[11:8]+1 : 12;
        6: clock_glyph=clock_valid ? now_bcd[7:4]+1 : 12;
        default: clock_glyph=clock_valid ? now_bcd[3:0]+1 : 12;
    endcase
    wire is_clock=sy[5:4]==0 && sx[6];
    wire [6:0] id=is_clock ? clock_glyph : label_glyph;
    reg [15:0] glyph_rom[0:2047],line_bits;
    reg [3:0] bit_x;
    reg visible;
    initial $readmemh("glyphs.mem",glyph_rom);
    always @(posedge pixel_clk) begin
        line_bits<=glyph_rom[{id,sy[3:0]}];
        bit_x<=is_clock ? {1'b0,sx[2:0]} : sx[3:0];
        visible<=x>=64 && x<576 && y>=112 && y<368;
    end
    assign ink=visible && line_bits[15-bit_x];
endmodule
