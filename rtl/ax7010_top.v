module ax7010_top(input clk50,input [3:0] key_n,output [3:0] led_n,
    output rtc_ce,rtc_sclk,inout rtc_io,ee_scl,ee_sda,
    output [2:0] hdmi_p,hdmi_n,output hdmi_clk_p,hdmi_clk_n,hdmi_en
`ifdef J10_FAN_TEST
    ,output j10_lamp_pwm,j10_pwma,j10_ain1,j10_ain2
`endif
`ifdef J10_KEYPAD_TEST
    ,inout [7:0] j10_keys
`endif
`ifdef J10_VOICE_TEST
    ,output ld_cs_n,ld_sck,ld_mo,ld_rst_n,input ld_mi,ld_irq_n
`endif
`ifdef J10_LEVELS_TEST
    ,output j10_lcd_cs,j10_lcd_sid,j10_lcd_sclk,j10_lcd_rst_n,j10_buzzer,j10_relay
`endif
);
    reg [5:0] por=0;
    always @(posedge clk50) if(!(&por)) por<=por+1'b1;
    wire rst=!(&por);
    reg [15:0] divider=0;
    wire tick_ms=divider==49999;
    always @(posedge clk50) if(rst || tick_ms) divider<=0; else divider<=divider+1'b1;

    wire [31:0] host_bus;
    wire [95:0] status_bus;
    panel_vio host(.clk(clk50),.probe_in0(status_bus),.probe_out0(host_bus));
    reg previous_toggle=0;
    wire [2:0] action=host_bus[30:28];
`ifdef J10_OFFLINE
    // Read pages, stop, service clock and explicit timer setup only.
    // The ILA rate selector has no path to control loads.
    wire svc_page=action==7 && host_bus[27:0]>=8 && host_bus[27:0]<=20;
    wire submit=previous_toggle!=host_bus[31] &&
        (svc_page || (action==7 && !host_bus[27:0]) || action==2 ||
         (action==5 && host_bus[27:1]==0) || (action==3 && !host_bus[27]));
    wire local_run,local_ready,local_retry;
    wire [2:0] boot_hint;
    wire [2:0] edit_page;
    wire [15:0] edit_hm;
    wire [1:0] edit_scene;
    wire [3:0] edit_note;
    wire edit_write,edit_arm,edit_once;
    wire menu_timeout;
    reg [9:0] menu_guard=0;
    reg boot_restore_present=0,boot_restore_applied=0,boot_once=1;
    reg scheduled_once=0;
`else
    wire submit=previous_toggle!=host_bus[31];
`endif
    wire [4:0] argument=host_bus[4:0];
    wire [3:0] view,manual_mask;
    wire number_prompt,quiet;
    wire keyboard_valid,row_pending;
    wire [4:0] keyboard_cmd;
    wire [1:0] menu_row;
`ifdef J10_KEYPAD_TEST
    reg [12:0] slot_div=0;
    wire tick_slot=slot_div==4999;
    always @(posedge clk50) slot_div<=rst || tick_slot ? 0 : slot_div+1'b1;
`ifdef J10_OFFLINE
    wire keypad_enabled=local_run;
    reg run_prev=0;
    always @(posedge clk50) run_prev<=local_run;
    wire restart_keys=submit && action==7 && !host_bus[27:0];
    // Re-scan from scratch after release. A contact straddling the
    // transition cannot be consumed as the first user command.
    wire rescan=restart_keys || (local_run && !run_prev);
`else
    reg keypad_enabled=0;
    (* ASYNC_REG="TRUE" *) reg [1:0] learn_again=0;
    always @(posedge clk50) learn_again<={learn_again[0],~key_n[0]};
    wire restart_keys=(submit && action==7 && host_bus[27:0]==0) ||
                      (!keypad_enabled && learn_again[1]);
    wire rescan=restart_keys;
`endif
    wire keys_idle;
    wire [4:0] learn_count;
    wire [23:0] wire_map;
    wire matrix_fault,matrix_valid,pl_valid;
    wire [3:0] matrix_number;
    wire [4:0] matrix_cmd,pl_cmd;
`ifdef J10_OFFLINE
    // Do not interpret a digit straddling the inactivity deadline as a
    // fresh load command. Require a full release and 500 ms of idle first.
    always @(posedge clk50) begin
        if(rst || !local_run) menu_guard<=0;
        else if(menu_timeout || (menu_guard!=0 && !keys_idle)) menu_guard<=500;
        else if(menu_guard!=0 && tick_ms) menu_guard<=menu_guard-1'b1;
    end
    wire in_editor=edit_page!=0 || menu_guard!=0 || (matrix_valid && matrix_number==10);
`else
    wire in_editor=1'b0;
`endif
`ifdef J10_VOICE_TEST
    // Ribbon mapping R1..R4 on J10-12..15, C1..C4 on J10-16..19.
    localparam FIXED_KEY_ORDER=1;
`else
    localparam FIXED_KEY_ORDER=0;
`endif
    matrix_keypad #(.FIXED_ORDER(FIXED_KEY_ORDER)) matrix(clk50,rst || rescan,tick_slot,j10_keys,
                         learn_count,matrix_fault,matrix_valid,matrix_number,wire_map,keys_idle);
    panel_command direct_key(matrix_number,matrix_cmd);
`ifdef J10_OFFLINE
    // The PL keys belong solely to the local stop and restart controls.
    assign pl_valid=0;
    assign pl_cmd=0;
    assign row_pending=0;
    assign menu_row=0;
`else
    panel_keys keys(clk50,rst || !keypad_enabled,tick_ms,key_n,pl_valid,pl_cmd,row_pending,menu_row);
`endif
`ifdef J10_GUARDED_TEST
    // Keep the stop keys available. S16 is reserved for a single utterance.
    assign keyboard_valid=keypad_enabled && !in_editor && (pl_valid || (matrix_valid && matrix_number!=15));
`else
    assign keyboard_valid=keypad_enabled && (pl_valid || matrix_valid);
`endif
    assign keyboard_cmd=pl_valid ? pl_cmd : matrix_cmd;
    reg [4:0] press_total=0;
    reg [8:0] blink_count=0;
    always @(posedge clk50) begin
        if(rst || restart_keys) press_total<=0;
        else if(matrix_valid) press_total<=press_total+1'b1;
        if(tick_ms) blink_count<=blink_count+1'b1;
    end
    wire [3:0] learn_leds=matrix_fault ? {4{blink_count[8]}} :
                          learn_count==16 ? 4'hf : learn_count==0 ? 4'h0 :
                          4'b0001 << (learn_count[1:0]-2'd1);
`else
    panel_keys keys(clk50,rst,tick_ms,key_n,keyboard_valid,keyboard_cmd,row_pending,menu_row);
`endif

    wire restore_valid,nv_ready,nv_busy,nv_fault,scene_commit;
    wire [1:0] restore_scene,committed_scene;
    wire [17:0] scene_profiles;
    // Service latch for read-only commissioning; power-up uses normal persistence.
`ifdef J10_OFFLINE
    wire inhibit_store=1'b0;
`elsif J10_VOICE_TEST
    wire inhibit_store=1'b1;
`else
    reg inhibit_store=0;
    always @(posedge clk50) if(submit && action==6) inhibit_store<=host_bus[0];
`endif
    wire profiles_ok=host_bus[3:2]!=3 && host_bus[9:8]!=3 && host_bus[15:14]!=3;
`ifdef J10_OFFLINE
    scene_store #(.VALID_RECORD_ONLY(1)) storage(
`else
    scene_store storage(
`endif
        .clk(clk50),.rst(rst),.tick_ms(tick_ms),
        .scene_commit(scene_commit && !inhibit_store),.committed_scene(committed_scene),
        .profile_write(submit && action==4 && nv_ready && profiles_ok && !inhibit_store),.new_profiles(host_bus[17:0]),
        .scene_profiles(scene_profiles),.restore_valid(restore_valid),.restore_scene(restore_scene),
        .ready(nv_ready),.busy(nv_busy),.fault(nv_fault),.ee_scl(ee_scl),.ee_sda(ee_sda));

    wire [23:0] time_bcd,alarm_bcd;
    wire rtc_ok,rtc_sample,fire,warn,alarm_on,countdown;
    wire [1:0] alarm_scene;
    wire bcd_ok=host_bus[23:16]<=8'h23 && host_bus[19:16]<10 &&
                host_bus[15:12]<6 && host_bus[11:8]<10 && host_bus[7:4]<6 && host_bus[3:0]<10;
    wire valid_target=bcd_ok && host_bus[7:0]==0 && host_bus[25:24]!=3;
    wire schedule_ok,alarm_write,alarm_arm,alarm_once,timer_fire,timer_warn;
    wire [63:0] rtc_raw;
    wire [7:0] rtc_count;
    wire [31:0] rtc_calendar;
    wire rtc_write,rtc_full,rtc_allowed,rtc_accept;
    rtc_clock clock_chip(.clk(clk50),.rst(rst),.tick_ms(tick_ms),
        .set_valid(rtc_write),.set_bcd(host_bus[23:0]),.set_full(rtc_full),
        .set_calendar(rtc_calendar),.set_allowed(rtc_allowed),
        .raw_snapshot(rtc_raw),.read_count(rtc_count),
        .time_bcd(time_bcd),.time_valid(rtc_ok),.sample_valid(rtc_sample),
        .rtc_ce(rtc_ce),.rtc_sclk(rtc_sclk),.rtc_io(rtc_io));
`ifdef J10_OFFLINE
    wire [23:0] requested_bcd=edit_write ? {edit_hm,8'h00} : host_bus[23:0];
    wire [1:0] requested_scene=edit_write ? edit_scene : host_bus[25:24];
`else
    wire [23:0] requested_bcd=host_bus[23:0];
    wire [1:0] requested_scene=host_bus[25:24];
`endif
    daily_alarm alarm(clk50,rst,rtc_sample && rtc_ok,time_bcd,alarm_write,
        requested_bcd,requested_scene,alarm_arm,alarm_bcd,alarm_scene,alarm_on,fire,warn,
        alarm_once,countdown);

    wire speech_ready,irq,chip_reset,spi_cs_n,spi_clk,mosi,miso,voice_valid;
    wire [4:0] voice_cmd;
    wire [1:0] retries;
`ifdef J10_VOICE_TEST
    wire inject=1'b0;
    (* ASYNC_REG="TRUE" *) reg [1:0] ld_data_sync=0,ld_irq_sync=0;
    always @(posedge clk50) begin
        ld_data_sync<={ld_data_sync[0],ld_mi};
        ld_irq_sync<={ld_irq_sync[0],!ld_irq_n};
    end
    assign miso=ld_data_sync[1];
    assign irq=ld_irq_sync[1];
    assign ld_rst_n=~chip_reset;
    assign ld_cs_n=spi_cs_n;
    assign ld_sck=spi_clk;
    assign ld_mo=mosi;
    wire [55:0] probe_bytes;
    wire [47:0] asr_bytes;
    wire [7:0] init_b2,init_bf;
    wire probe_ok,ld_valid;
    reg [3:0] page=0;
    reg [63:0] clock_snapshot=0;
    reg [7:0] clock_seq=0;
    reg [7:0] hits=0,misses=0,errors=0;
    reg [19:0] history=0;
`ifdef J10_OFFLINE
    wire listen_enabled=local_run;
    wire reset_asr=rst || local_retry;
`else
    reg listen_enabled=0;
    wire reset_asr=rst;
`endif
`ifdef J10_LEVELS_TEST
    localparam LEVELS=1'b1;
`else
    localparam LEVELS=1'b0;
`endif
`ifdef J10_SWITCH_TEST
    localparam SWITCHES_ONLY=1'b1;
`else
    localparam SWITCHES_ONLY=1'b0;
`endif
    reg [47:0] matched_bytes=0;
`ifdef J10_GUARDED_TEST
    localparam GUARDED=1'b1;
    wire request_speech;
    reg [11:0] window_ms=0;
    reg preparing=0;
    reg [11:0] prepare_left=0;
    reg number_round=0;
    // Sample the same choice as the physical driver on the S16 reset edge.
    wire number_mode=LEVELS && !rst && number_prompt;
    reg [7:0] attempts=0;
    wire window_open=window_ms!=0 && !preparing;
`ifdef J10_OFFLINE
    assign request_speech=matrix_valid && matrix_number==15 && listen_enabled &&
                          !in_editor && !quiet && !preparing && !window_open;
    // Keep the follow-up dictionary until an S16 round in flight finishes.
    wire follow_bank=number_mode || (number_round && (preparing || window_open) && !request_speech);
    wire choice_mode=follow_bank && view==5;
    wire [3:0] speech_context={local_run,quiet || in_editor,choice_mode,follow_bank};
    reg [3:0] last_context=0;
    always @(posedge clk50) last_context<=speech_context;
    wire refresh_asr=last_context!=speech_context;
    wire [4:0] raw_cmd;
    // The LD3320 restarts after each IRQ. Idle detections may only wake
    // or switch off. Never forward wake ID 14 to the keyboard mute path.
    reg [13:0] awake_ms=0;
    wire awake=awake_ms!=0;
    wire off_word=raw_cmd==2 || raw_cmd==6 || raw_cmd==10;
    wire rx_allowed=listen_enabled && !quiet && !in_editor && !keyboard_valid &&
                    !restart_keys && !request_speech && !refresh_asr && !matrix_fault;
    wire hands_free=rx_allowed && !window_open && !preparing && !scene_busy &&
                    !boot_once && nv_ready && !restore_valid;
    wire wake_hit=rx_allowed && !preparing && !scene_busy && !follow_bank &&
                  ld_valid && raw_cmd==14 && nv_ready && !boot_once;
    wire auto_result=hands_free && ld_valid && raw_cmd!=14 &&
                     (off_word || raw_cmd==26 || ((awake || follow_bank) && raw_cmd!=0));
    always @(posedge clk50) begin
        if(rst || !listen_enabled || restart_keys || in_editor || quiet ||
           keyboard_valid || matrix_fault) awake_ms<=0;
        else if(wake_hit || (auto_result && awake && raw_cmd!=26)) awake_ms<=10000;
        else if(tick_ms && awake) awake_ms<=awake_ms-1'b1;
    end
    wire receive_result=window_open && ld_valid;
    wire prepare_fault=preparing && ((ld_valid && raw_cmd==26) ||
                       (tick_ms && prepare_left<=1 && !(speech_ready && !irq)));
    wire no_reply=window_open && tick_ms && window_ms==1 && !ld_valid;
    assign voice_cmd=prepare_fault ? 5'd26 : (no_reply || raw_cmd==14) ? 5'd0 : raw_cmd;
`else
    assign request_speech=matrix_valid && matrix_number==15 && listen_enabled && !in_editor;
`endif
    always @(posedge clk50) begin
        if(rst || !listen_enabled || restart_keys || keyboard_valid || in_editor ||
           (submit && action==7 && host_bus[27:0]<=1)) begin
            window_ms<=0; preparing<=0; prepare_left<=0; number_round<=0;
        end else if(request_speech) begin
            // A fresh recognizer round prevents an old pending IRQ from passing.
            window_ms<=0; preparing<=1; attempts<=attempts+1'b1;
            number_round<=number_mode;
            prepare_left<=4000;
`ifdef J10_OFFLINE
        end else if(prepare_fault || receive_result) begin
            window_ms<=0; preparing<=0; prepare_left<=0;
`endif
        end else if(preparing && speech_ready && !irq) begin
            window_ms<=4000; preparing<=0;
        end else if(preparing && tick_ms && LEVELS) begin
            // A stalled module must not keep a stale numeric request alive.
            if(prepare_left<=1) begin preparing<=0; prepare_left<=0; end
            else prepare_left<=prepare_left-1'b1;
        end else if(ld_valid && voice_cmd!=0) begin
            window_ms<=0; preparing<=0;
        end else if(tick_ms && window_ms!=0) window_ms<=window_ms-1'b1;
    end
`else
    localparam GUARDED=1'b0;
    wire request_speech=1'b0,window_open=1'b1,preparing=1'b0;
    wire number_round=1'b0,number_mode=1'b0;
    wire [7:0] attempts=0;
`endif
`ifdef J10_OFFLINE
    asr_driver #(.PHYSICAL(1),.HALF_CYCLES(50),.SWITCHES_ONLY(SWITCHES_ONLY),
                 .LEVELS(LEVELS),.CHOICES(1)) speech(
        .clk(clk50),.rst(reset_asr || request_speech || refresh_asr),.number_mode(follow_bank && !choice_mode),
        .choice_mode(choice_mode),.tick_ms(tick_ms),.irq(irq),.miso(miso),
        .cs_n(spi_cs_n),.sclk(spi_clk),.mosi(mosi),.chip_reset(chip_reset),
        .voice_valid(ld_valid),.voice_cmd(raw_cmd),.ready(speech_ready),.retries(retries),
        .probe_bytes(probe_bytes),.asr_bytes(asr_bytes),.probe_ok(probe_ok),
        .init_b2(init_b2),.init_bf(init_bf));
    // Silence outside an explicit S16 window does not generate a timeout.
    assign voice_valid=auto_result || (rx_allowed && (prepare_fault || no_reply ||
                       (receive_result && raw_cmd!=14)));
`else
    asr_driver #(.PHYSICAL(1),.HALF_CYCLES(50),.SWITCHES_ONLY(SWITCHES_ONLY),
                 .LEVELS(LEVELS)) speech(
        .clk(clk50),.rst(reset_asr || request_speech),.number_mode(number_mode),.tick_ms(tick_ms),.irq(irq),.miso(miso),
        .cs_n(spi_cs_n),.sclk(spi_clk),.mosi(mosi),.chip_reset(chip_reset),
        .voice_valid(ld_valid),.voice_cmd(voice_cmd),.ready(speech_ready),.retries(retries),
        .probe_bytes(probe_bytes),.asr_bytes(asr_bytes),.probe_ok(probe_ok),
        .init_b2(init_b2),.init_bf(init_bf));
    wire stop_id=voice_cmd==2 || voice_cmd==6 || voice_cmd==10;
    wire valid_main_id=(voice_cmd>=1 && voice_cmd<=13) || voice_cmd==15 ||
                       voice_cmd==19 || voice_cmd==20 || voice_cmd>=27;
    wire valid_number_id=voice_cmd==17 || (voice_cmd>=21 && voice_cmd<=24);
    wire valid_level_id=stop_id || (number_round ? (view==6 && valid_number_id) :
                                                   (view!=6 && valid_main_id));
    assign voice_valid=ld_valid && listen_enabled && window_open && !request_speech && !in_editor &&
                       !keyboard_valid && !restart_keys && voice_cmd!=0 &&
                       (LEVELS ? valid_level_id : voice_cmd<=25);
`endif
    wire page_select=host_bus[27:0]>=8 && host_bus[27:0]<=(LEVELS ? 20 : 14);
    always @(posedge clk50) begin
        if(submit && action==7 && page_select) begin
            page<=host_bus[3:0]-4'd8;
            if(host_bus[27:0]==15) begin
                clock_snapshot<=rtc_raw;
                clock_seq<=rtc_count;
            end
        end
`ifndef J10_OFFLINE
        if(rst || (submit && action==7 && host_bus[27:0]==0)) listen_enabled<=0;
        else if(submit && action==7 && host_bus[27:0]==2 && probe_ok && nv_ready)
            listen_enabled<=1;
`endif
        if(LEVELS && restart_keys) history<=0;
        if(voice_valid) begin
            if(voice_cmd==26) errors<=errors+1'b1;
            else if(!voice_cmd) misses<=misses+1'b1;
            else if(voice_valid) begin
                matched_bytes<=asr_bytes;
                hits<=hits+1'b1; history<={history[14:0],voice_cmd};
            end
        end
    end
`else
    wire inject=submit && action==0 && speech_ready && nv_ready && !restore_valid && argument<=25;
    asr_driver speech(.clk(clk50),.number_mode(1'b0),.rst(rst),.tick_ms(tick_ms),.irq(irq),.miso(miso),
        .cs_n(spi_cs_n),.sclk(spi_clk),.mosi(mosi),.chip_reset(chip_reset),
        .voice_valid(voice_valid),.voice_cmd(voice_cmd),.ready(speech_ready),.retries(retries));
    asr_endpoint result_model(clk50,rst,chip_reset,inject,argument,host_bus[6:5],
                             spi_cs_n,spi_clk,mosi,miso,irq);
`endif

    wire key_valid=(keyboard_valid || (submit && action==1 && argument!=0 && argument<=25)) && nv_ready && !restore_valid;
    wire [4:0] key_cmd=keyboard_valid ? keyboard_cmd : argument;
    wire [1:0] lamp,fan,scene,candidate;
    wire outlet,mute,scene_busy,beep,core_beep;
    wire [4:0] last_voice;
`ifdef J10_LEVELS_TEST
    // Action 2 is a two-message operation in this image. Stage YYMMDD, then
    // commit weekday + HHMMSS before the five-second deadline. Page reads
    // cannot write the RTC. Ignore legacy time-only packets in this profile.
    reg [23:0] staged_date=0;
    reg [12:0] stage_ttl=0;
    wire rtc_idle=!keypad_enabled && !alarm_on && nv_ready && !scene_busy && !restore_valid &&
                  !window_open && !preparing && !request_speech && !restart_keys;
    wire rtc_stage=host_bus[27:24]==4'hc;
    wire rtc_commit=host_bus[27:24]>=1 && host_bus[27:24]<=7 &&
                    stage_ttl!=0 && rtc_allowed;
    assign rtc_full=1'b1;
    assign rtc_calendar={staged_date[23:16],4'b0,host_bus[27:24],staged_date[15:0]};
    assign rtc_accept=rtc_idle && (rtc_stage || rtc_commit);
    assign rtc_write=submit && action==2 && rtc_idle && rtc_commit;
    always @(posedge clk50) begin
        if(rst || !rtc_idle) stage_ttl<=0;
        else if(submit && action==2) begin
            staged_date<=host_bus[23:0];
            stage_ttl<=rtc_stage ? 13'd5000 : 0;
        end else if(tick_ms && stage_ttl!=0) stage_ttl<=stage_ttl-1'b1;
    end
`else
    assign rtc_calendar=0;
    assign rtc_full=1'b0;
    assign rtc_accept=bcd_ok;
    assign rtc_write=submit && action==2 && rtc_accept;
`endif
`ifdef J10_LEVELS_TEST
    // The dry run must exercise each adjustment and both relay transitions.
    // DC[36:32] also records completion of the three spoken scene changes.
    reg [3:0] adjust_seen=0;
    reg [4:0] extra_seen=0, pending_adjust=0;
    reg [1:0] prev_lamp=0,prev_fan=0;
    reg prev_outlet=0;
    reg [2:0] spoken_scene=0;
    always @(posedge clk50) begin
        prev_lamp<=lamp;
        prev_fan<=fan;
        prev_outlet<=outlet;
        pending_adjust<=0;
        if(rst || restart_keys || !listen_enabled) begin
            adjust_seen<=0;
            extra_seen<=0;
            spoken_scene<=0;
        end
        else if(!keypad_enabled) begin
            // A manual interruption or restore cancels an outstanding scene.
            // Merely recognizing a blocked phrase does not qualify the output.
            if(key_valid || restore_valid || !scene_busy) spoken_scene<=0;
            if(scene_commit) begin
                case (committed_scene)
                    0: if(spoken_scene[0]) extra_seen[2]<=1;
                    1: if(spoken_scene[1]) extra_seen[3]<=1;
                    2: if(spoken_scene[2]) extra_seen[4]<=1;
                    default: ;
                endcase
            end
            if(voice_valid && nv_ready && !key_valid && !restore_valid && !scene_busy && !quiet) begin
                pending_adjust<=voice_cmd;
                if(!(|manual_mask)) begin
                    case(voice_cmd)
                        11: spoken_scene<=3'b001;
                        12: spoken_scene<=3'b010;
                        13: spoken_scene<=3'b100;
                        default: ;
                    endcase
                end
            end
            case(pending_adjust)
                3: if(lamp>prev_lamp) adjust_seen[0]<=1;
                4: if(lamp<prev_lamp) adjust_seen[1]<=1;
                7: if(fan>prev_fan)   adjust_seen[2]<=1;
                8: if(fan<prev_fan)   adjust_seen[3]<=1;
                9: if(outlet && !prev_outlet) extra_seen[0]<=1;
               10: if(!outlet && prev_outlet) extra_seen[1]<=1;
                default: ;
            endcase
        end
    end
    wire dry_run_ok=(&adjust_seen) && (&extra_seen) && history=={5'd1,5'd2,5'd5,5'd6};
`elsif J10_VOICE_TEST
    wire [3:0] adjust_seen=0;
    wire [4:0] extra_seen=0;
    wire dry_run_ok=1'b1;
`endif
`ifdef J10_LEVELS_TEST
    // Action 3: [27] explicitly requested, buzzer-only one-shot demonstration,
    // [26] arm, [25:24] scene, [23:0] HHMM00. No write can enable output pads.
    wire timer_stop=restart_keys || !rtc_ok || !listen_enabled || matrix_fault;
    wire timer_set=submit && action==3;
    wire demo_allowed=!keypad_enabled && host_bus[25:24]==1 &&
                      lamp==0 && fan==0 && !outlet && !beep;
`ifdef J10_OFFLINE
    assign schedule_ok=!in_editor && (!host_bus[26] || (valid_target && !timer_stop &&
        !alarm_on && nv_ready && !scene_busy && !restore_valid && !preparing &&
        !window_open && !request_speech && !key_valid && stage_ttl==0));
    assign alarm_write=edit_write || (timer_set && schedule_ok) || (alarm_on && timer_stop);
    assign alarm_arm=!timer_stop && (edit_write ? edit_arm : host_bus[26]);
    assign alarm_once=edit_write && edit_once;
    always @(posedge clk50) begin
        if(rst || timer_stop) scheduled_once<=0;
        else if(alarm_write) scheduled_once<=alarm_arm && alarm_once;
        else if(!alarm_on) scheduled_once<=0;
    end
`else
    assign schedule_ok=!host_bus[26] || (valid_target && !timer_stop && !alarm_on &&
          nv_ready && !scene_busy && !restore_valid && !preparing && !window_open &&
          !request_speech && !key_valid && stage_ttl==0 && (!host_bus[27] || demo_allowed));
    assign alarm_write=(timer_set && schedule_ok) || (alarm_on && timer_stop);
    assign alarm_arm=host_bus[26] && !timer_stop;
    assign alarm_once=host_bus[27];
`endif
    assign timer_fire=fire && !timer_stop && !alarm_write && nv_ready;
    assign timer_warn=warn && !timer_stop && !alarm_write && nv_ready;
    reg demo_mode=0;
`ifdef J10_OFFLINE
    wire demo_active=1'b0;
`else
    wire demo_active=demo_mode && alarm_on;
`endif
    reg [6:0] demo_ms=0;
    reg [7:0] warn_count=0,fire_count=0,complete_count=0;
    reg timer_pending=0,alarm_blocked=0;
    wire alarm_conflict=key_valid || restore_valid || voice_valid || scene_busy || (|manual_mask);
`ifdef J10_OFFLINE
    wire [5:0] edit_profile=edit_scene==0 ? scene_profiles[5:0] :
                            edit_scene==1 ? scene_profiles[11:6] : scene_profiles[17:12];
    timer_menu timer_editor(
        .clk(clk50),.rst(rst || !local_run),.tick_ms(tick_ms),
        .key_valid(matrix_valid && menu_guard==0),.key_index(matrix_number),
        .timeout_exit(menu_timeout),
        .rtc_ok(rtc_ok),.now_bcd(time_bcd),.alarm_on(alarm_on),
        .busy(scene_busy || timer_pending || !nv_ready || matrix_fault),
        .fired(fire && !timer_stop),.blocked(timer_fire && alarm_conflict),
        .invalidated(alarm_on && !rtc_ok),
        .write(edit_write),.arm(edit_arm),.page(edit_page),.hm(edit_hm),
        .scene(edit_scene),.once(edit_once),.note(edit_note));
`endif
    always @(posedge clk50) begin
        if(rst || timer_stop || alarm_write) begin
            demo_mode<=!rst && alarm_write && alarm_arm && alarm_once;
            demo_ms<=0;
            alarm_blocked<=0;
            timer_pending<=0;
        end else begin
            if(timer_warn && demo_active) demo_ms<=80;
            else if(tick_ms && demo_ms!=0) demo_ms<=demo_ms-1'b1;
            if(timer_fire) begin
                timer_pending<=!alarm_conflict;
                alarm_blocked<=alarm_conflict;
            end else if(timer_pending) begin
                if(scene_commit) timer_pending<=0;
                else if(key_valid || restore_valid || !scene_busy) begin
                    timer_pending<=0;
                    alarm_blocked<=1;
                end
            end
        end
        if(rst) begin
            warn_count<=0; fire_count<=0; complete_count<=0;
        end else begin
            if(timer_warn) warn_count<=warn_count+1'b1;
            if(timer_fire) fire_count<=fire_count+1'b1;
            if(timer_pending && scene_commit && committed_scene==alarm_scene)
                complete_count<=complete_count+1'b1;
        end
    end
    wire core_warn=timer_warn && !demo_active;
`else
    assign schedule_ok=valid_target;
    assign alarm_write=submit && action==3 && schedule_ok;
    assign alarm_arm=host_bus[26];
    assign alarm_once=1'b0;
    assign timer_fire=fire && nv_ready;
    assign timer_warn=warn && nv_ready;
    wire core_warn=timer_warn;
`endif
`ifdef J10_LEVELS_TEST
    localparam LEVEL_MODE=1'b1;
    wire clear_prompt=restart_keys || !listen_enabled || matrix_fault || in_editor;
    wire number_in_flight=number_round && (preparing || window_open) && !request_speech;
`else
    localparam LEVEL_MODE=1'b0;
    wire clear_prompt=1'b0,number_in_flight=1'b0;
`endif
`ifdef J10_OFFLINE
    wire speech_checked=speech_ready && probe_ok && !irq && init_b2==8'h21 &&
                         init_bf>=8'h32 && init_bf<=8'h3a;
    // A verified background EEPROM save is not a loss of hardware readiness.
    wire hardware_checked=nv_ready && !nv_fault && !restore_valid &&
                          learn_count==16 && !matrix_fault;
    wire at_rest=!nv_busy && !lamp && !fan && !outlet && !beep && !scene_busy && !alarm_on &&
                 !timer_pending && !fire && !preparing && !window_open && stage_ttl==0;
    offline_guard startup(.clk(clk50),.rst(rst),.tick_ms(tick_ms),.key_n(key_n),
        .keys_idle(keys_idle),.hw_good(hardware_checked),.speech_good(speech_checked),
        .at_rest(at_rest),.stop_request(restart_keys),.running(local_run),
        .local_ready(local_ready),.retry(local_retry),.hint(boot_hint));
    wire core_reset=rst || !local_run;
    // Apply a CRC-checked record exactly once, after self-test and release.
    // Stop during boot cancels replay. KEY4 only resumes from all-off.
    wire restore_action=boot_once && boot_restore_present && local_run;
    always @(posedge clk50) begin
        if(rst) begin
            boot_once<=1; boot_restore_present<=0; boot_restore_applied<=0;
        end else begin
            if(restore_valid) boot_restore_present<=1;
            if(local_run || restart_keys || local_retry || local_ready) boot_once<=0;
            if(!local_run) boot_restore_applied<=0;
            else if(restore_action) boot_restore_applied<=1;
        end
    end
    panel_keytone tone(.clk(clk50),.rst(core_reset),.tick_ms(tick_ms),
        .key_pulse(wake_hit || (matrix_valid && local_run && menu_guard==0 && !(quiet && matrix_number==15 && edit_page==0))),
        .muted(mute),.beep_in(core_beep),.beep(beep));
    localparam IS_OF06=1'b1;
`else
    wire core_reset=rst;
    wire restore_action=restore_valid;
    assign beep=core_beep;
    localparam IS_OF06=1'b0;
`endif
    panel_core #(.STAGE_CLOCKS_PER_MS(50000),.LEVEL_MODE(LEVEL_MODE),.OF03(IS_OF06)) control(
        .clk(clk50),.rst(core_reset),.tick_ms(tick_ms),.clear_prompt(clear_prompt),
        .number_in_flight(number_in_flight),.number_prompt(number_prompt),
        .key_valid(key_valid),.key_cmd(key_cmd),.voice_valid(voice_valid && nv_ready),.voice_cmd(voice_cmd),
        .schedule_valid(timer_fire),.schedule_scene(alarm_scene),.prewarn(core_warn),
        .restore_valid(restore_action),.restore_scene(restore_scene),.scene_profiles(scene_profiles),
        .lamp(lamp),.fan(fan),.scene(scene),.outlet(outlet),.mute(mute),.view(view),.last_voice(last_voice),
        .candidate(candidate),.scene_busy(scene_busy),.scene_commit(scene_commit),.committed_scene(committed_scene),
        .beep(core_beep),.quiet_active(quiet),.manual_mask(manual_mask));
    wire lamp_pwm,fan_pwm;
    panel_pwm pwm(clk50,rst,lamp,fan,lamp_pwm,fan_pwm);
    wire [3:0] indicators={beep,outlet,fan_pwm,lamp_pwm};
`ifdef J10_VOICE_TEST
    assign led_n=~{beep,speech_ready && listen_enabled && (window_open || awake || follow_bank),fan_pwm,lamp_pwm};
`elsif J10_KEYPAD_TEST
    assign led_n=keypad_enabled ? ~indicators : ~learn_leds;
`else
    assign led_n=~indicators;
`endif
`ifdef J10_FAN_TEST
`ifdef J10_OFFLINE
    wire can_enable=1'b0;
    wire pads_enabled=local_run;
    wire fan_armed=local_run;
`else
    // The bench motor stays idle through EEPROM restore until a stop is acknowledged.
    reg fan_armed=0;
    always @(posedge clk50) begin
        if(rst) fan_armed<=0;
        else if(key_valid && key_cmd==5'd6) fan_armed<=1;
    end
`ifdef J10_KEYPAD_TEST
    wire can_enable=learn_count==16 && !matrix_fault && nv_ready &&
`ifdef J10_LEVELS_TEST
                    !outlet && !beep && !fire && !timer_pending && demo_ms==0 &&
`endif
`ifdef J10_VOICE_TEST
                    GUARDED && dry_run_ok && probe_ok && listen_enabled && speech_ready && !irq &&
                    !window_open && !preparing && !matrix_valid &&
`endif
                    !restore_valid && !scene_busy && !alarm_on && fan_armed &&
                    lamp==0 && fan==0 && !keyboard_valid && !voice_valid && !learn_again[1];
    always @(posedge clk50) begin
        if(rst || restart_keys || matrix_fault) keypad_enabled<=0;
        else if(submit && action==7 && host_bus[27:0]==1 && can_enable) keypad_enabled<=1;
    end
    wire pads_enabled=keypad_enabled;
`else
    wire pads_enabled=1'b1;
`endif
`endif
    assign j10_lamp_pwm=pads_enabled && lamp_pwm;
    assign j10_pwma=pads_enabled && fan_armed && fan_pwm;
    assign j10_ain1=pads_enabled && fan_armed && fan!=0;
    assign j10_ain2=1'b0;
`endif
`ifdef J10_LEVELS_TEST
    assign j10_relay=pads_enabled && outlet;
`ifdef J10_OFFLINE
    assign j10_buzzer=pads_enabled && beep;
`else
    assign j10_buzzer=pads_enabled ? beep : (demo_active && demo_ms!=0);
`endif
    lcd_status display(.clk(clk50),.scene(scene),.lamp(lamp),.fan(fan),.outlet(outlet),
`ifdef J10_OFFLINE
        .candidate(candidate),.boot_hint(boot_hint),.edit_page(edit_page),.edit_hm(edit_hm),
        .edit_scene(edit_scene),.edit_once(edit_once),.edit_profile(edit_profile),.edit_note(edit_note),
        .demo(scheduled_once),
`else
        .demo(demo_active),
`endif
        .mute(mute),.rtc_ok(rtc_ok),.time_bcd(time_bcd),.last_voice(last_voice),.view(view),
        .listen(listen_enabled),.enabled(pads_enabled),
        .preparing(preparing || ((!speech_ready || irq) && (awake || follow_bank) && view!=4 && view!=8)),
        .window_open(window_open || (awake && speech_ready && (view==0 || view==1))),
        .alarm_on(alarm_on),.alarm_bcd(alarm_bcd),.alarm_scene(alarm_scene),
        .countdown(countdown),
        .cs(j10_lcd_cs),.sid(j10_lcd_sid),.sclk(j10_lcd_sclk),.rst_n(j10_lcd_rst_n));
`endif

    reg [7:0] submissions=0;
    reg rejected=0,fast_capture=0;
    reg [1:0] last_retries=0;
    reg [3:0] sample_phase=0;
    reg [13:0] millis=0;
    always @(posedge clk50) begin
        previous_toggle<=host_bus[31];
        if(submit) begin
            submissions<=submissions+1'b1;
            case(action)
                0: rejected<=!inject;
                1: rejected<=!key_valid || keyboard_valid;
                2: rejected<=!rtc_accept;
                3: rejected<=!schedule_ok;
                4: rejected<=!nv_ready || !profiles_ok || inhibit_store;
                5: begin rejected<=0;fast_capture<=host_bus[0];end
                6: rejected<=0;
`ifdef J10_VOICE_TEST
                7: rejected<=!(page_select || host_bus[27:0]==0 ||
                               (host_bus[27:0]==1 && can_enable) ||
                               (host_bus[27:0]==2 && probe_ok && nv_ready));
`elsif J10_KEYPAD_TEST
                7: rejected<=host_bus[27:0]!=0 && (host_bus[27:0]!=1 || !can_enable);
`endif
                default: rejected<=1;
            endcase
        end
        if(voice_valid) last_retries<=retries;
        if(tick_ms) millis<=millis+1'b1;
        if(sample_phase==9) sample_phase<=0; else sample_phase<=sample_phase+1'b1;
    end
`ifdef J10_VOICE_TEST
    // DD = target and event counters. DE = live time, successful commits, flags.
    wire [47:0] status_detail=page==1 ? {8'hd4,probe_bytes[55:24],init_b2} :
                              page==2 ? {8'hd5,probe_bytes[23:0],init_bf,errors} :
                              page==3 ? {8'hd6,asr_bytes[47:8]} :
                              page==4 ? {8'hd7,asr_bytes[7:0],misses,press_total,matrix_number,3'd0,
                                        attempts,preparing,window_open,GUARDED,SWITCHES_ONLY} :
                              page==5 ? {8'hd8,matched_bytes[47:8]} :
                              page==6 ? {8'hd9,matched_bytes[7:0],hits,history,adjust_seen} :
                              page==7 ? {8'hda,clock_snapshot[63:56],clock_seq,clock_snapshot[23:0]} :
                              page==8 ? {8'hdb,clock_seq,clock_snapshot[55:24]} :
`ifdef J10_OFFLINE
                              page==9 ? {8'hdc,32'h4f463036,boot_hint,keys_idle,speech_checked,local_ready,hardware_checked,local_run} :
                              page==12 ? {8'hdf,18'd0,boot_restore_applied,boot_restore_present,restore_scene,scene_profiles} :
`else
                              page==9 ? {8'hdc,32'h4c563034,3'b0,extra_seen} :
`endif
`ifdef J10_LEVELS_TEST
                              page==10 ? {8'hdd,alarm_bcd,warn_count,fire_count} :
                              page==11 ? {8'hde,time_bcd,complete_count,3'b0,alarm_blocked,
                                           timer_pending,j10_buzzer,
`ifdef J10_OFFLINE
                                           scheduled_once,countdown} :
`else
                                           demo_active,countdown} :
`endif
`endif
                              {8'hd3,probe_ok,listen_enabled,keypad_enabled,irq,hits,(LEVELS ? attempts : misses),history};
`elsif J10_KEYPAD_TEST
    // Use the clock display fields only in this bench VIO. The RTC itself
    // and the HDMI clock continue to operate normally.
    wire [47:0] status_detail={8'hca,press_total,matrix_number,keypad_enabled,
                               matrix_fault,learn_count,wire_map};
`else
    wire [47:0] status_detail={alarm_bcd,time_bcd};
`endif
    assign status_bus={submissions,rejected,last_retries,menu_row,alarm_on,alarm_scene,status_detail,
                       row_pending,beep,speech_ready,nv_fault,nv_busy,nv_ready,rtc_ok,quiet,
                       manual_mask,candidate,scene_busy,scene,mute,outlet,fan,lamp,view,last_voice};
`ifdef J10_OFFLINE
    // Slow ILA: preserve the 1ms time base and capture a full PWM cycle
    // after each changed setpoint without filling the buffer with idle PWM.
    reg [4:0] trace_previous=0;
    reg [1:0] trace_levels=0;
    reg [10:0] trace_left=0;
    wire trace_change=trace_previous!={lamp,fan,j10_relay};
    wire trace_edge=trace_levels!={j10_lamp_pwm,j10_pwma};
    always @(posedge clk50) begin
        trace_previous<={lamp,fan,j10_relay};
        trace_levels<={j10_lamp_pwm,j10_pwma};
        if(trace_change) trace_left<=2000;
        else if(trace_left!=0) trace_left<=trace_left-1'b1;
    end
    wire [39:0] trace_bus={millis,restore_action,fire,warn,key_valid,voice_valid,key_valid?key_cmd:voice_cmd,
                           scene_busy,scene,lamp,fan,j10_relay,mute,j10_lamp_pwm,j10_pwma,j10_buzzer,view};
    wire trace_enable=fast_capture ? sample_phase==0 : (tick_ms||restore_action||fire||warn||
                       key_valid||voice_valid||scene_commit||trace_change||(trace_left!=0 && trace_edge));
`else
    wire [39:0] trace_bus={millis,restore_valid,fire,warn,key_valid,voice_valid,key_valid?key_cmd:voice_cmd,
                           scene_busy,scene,lamp,fan,outlet,mute,lamp_pwm,fan_pwm,beep,view};
    wire trace_enable=fast_capture ? sample_phase==0 : (tick_ms||restore_valid||fire||warn||key_valid||voice_valid||scene_commit);
`endif
`ifdef J10_FAN_TEST
    (* DONT_TOUCH = "true" *)
`endif
    panel_ila scope(.clk(clk50),.probe0(trace_bus),.probe1(trace_enable));

    wire pixel_clk,ink,active;
    wire [9:0] x,y;
    video_link hdmi(clk50,rst,ink,pixel_clk,x,y,active,hdmi_p,hdmi_n,hdmi_clk_p,hdmi_clk_n,hdmi_en);
    panel_screen screen(pixel_clk,x,y,last_voice,view,scene,lamp,fan,candidate,menu_row,
                        outlet,mute,row_pending,nv_fault,rtc_ok,time_bcd,ink);
endmodule
