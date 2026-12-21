`timescale 1ns/1ps
// Single-clock command arbiter. tick_ms is a one-cycle clock enable.
// Profiles are packed {away, sleep, normal}, each {mute, outlet, fan[1:0], lamp[1:0]}.
module panel_core #(
    parameter integer STAGE_CLOCKS_PER_MS = 0,
    parameter LEVEL_MODE = 1'b0,
    parameter OF03 = 1'b0,
    parameter VOICE_SLEEP_START = OF03
) (
    input wire clk, input wire rst, input wire tick_ms,
    input wire clear_prompt, input wire number_in_flight, output wire number_prompt,
    input wire key_valid, input wire [4:0] key_cmd,
    input wire voice_valid, input wire [4:0] voice_cmd,
    input wire schedule_valid, input wire [1:0] schedule_scene,
    input wire prewarn, input wire restore_valid, input wire [1:0] restore_scene,
    input wire [17:0] scene_profiles,
    output reg [1:0] lamp, output reg [1:0] fan, output reg [1:0] scene,
    output reg outlet, output reg mute,
    output reg [3:0] view, output reg [4:0] last_voice,
    output reg [1:0] candidate, output reg scene_busy,
    output reg scene_commit, output reg [1:0] committed_scene,
    output wire beep, output wire quiet_active, output wire [3:0] manual_mask
);
    localparam CMD_UNKNOWN = 5'd0, CMD_LIGHT_ON = 5'd1, CMD_LIGHT_OFF = 5'd2,
        CMD_LIGHT_UP = 5'd3, CMD_LIGHT_DOWN = 5'd4, CMD_FAN_ON = 5'd5,
        CMD_FAN_OFF = 5'd6, CMD_FAN_UP = 5'd7, CMD_FAN_DOWN = 5'd8,
        CMD_OUTLET_ON = 5'd9, CMD_OUTLET_OFF = 5'd10, CMD_NORMAL = 5'd11,
        CMD_SLEEP = 5'd12, CMD_AWAY = 5'd13, CMD_MUTE = 5'd14,
        CMD_CLOSE = 5'd15, CMD_CONFIRM = 5'd16, CMD_CANCEL = 5'd17,
        CMD_NEXT = 5'd18, CMD_SET_LIGHT = 5'd19, CMD_SET_FAN = 5'd20,
        CMD_N0 = 5'd21, CMD_N1 = 5'd22, CMD_N2 = 5'd23, CMD_N3 = 5'd24,
        CMD_TOGGLE_OUTLET = 5'd25, CMD_LINK_FAULT = 5'd26;
    localparam HOME = 4'd0, SUCCESS = 4'd1, MANUAL = 4'd2, UNKNOWN = 4'd3,
        SILENT = 4'd4, CHOICE = 4'd5, NUMBER = 4'd6, BAD_NUMBER = 4'd7,
        LINK_FAULT = 4'd8, CANCELLED = 4'd9, SWITCHING = 4'd10,
        FAN_OFF_HINT = 4'd11;
    localparam LAMP_BIT = 4'b0001, FAN_BIT = 4'b0010, OUTLET_BIT = 4'b0100,
        MUTE_BIT = 4'b1000, ALL_BITS = 4'b1111;

    reg [13:0] hold_ms [0:3];
    reg [13:0] page_ms;
    reg [12:0] quiet_ms;
    reg [1:0] unknown_streak;
    reg [7:0] beep_ms;
    reg number_for_fan;
    reg [7:0] stage_ms;
    reg fan_stage, restoring, keyed_scene;
    reg [1:0] target_scene;
    reg [5:0] target_profile;
    assign manual_mask = {|hold_ms[3], |hold_ms[2], |hold_ms[1], |hold_ms[0]};
    assign quiet_active = |quiet_ms;
    // 80 ms ON for success. 80 ms ON / 80 ms OFF / 80 ms ON for failure.
    assign beep = !mute && ((beep_ms > 8'd160) || ((beep_ms != 0) && (beep_ms <= 8'd80)));

    wire from_key = key_valid;
    wire from_restore = !from_key && restore_valid;
    wire from_voice = !from_key && !from_restore && voice_valid &&
                      (!quiet_active || (!OF03 && voice_cmd == CMD_LINK_FAULT));
    wire from_schedule = !from_key && !from_restore && !from_voice && schedule_valid;
    wire dispatch = from_key || from_restore || from_voice || from_schedule;
    wire [4:0] cmd = from_key ? key_cmd : voice_cmd;

    reg [3:0] affects, reply;
    reg [1:0] new_lamp, new_fan, new_scene, new_candidate;
    reg new_outlet, new_mute, new_number_for_fan, invalid_word, failed;
    reg [5:0] profile;
    // OF03 restores "close" (15) and moves the invalid fan level to 25.
    // Key codes retain their original meanings, even in a levels image.
    localparam [4:0] FAN_THREE = OF03 ? 5'd25 : 5'd15;
    wire whole = LEVEL_MODE && from_voice && (cmd >= 5'd27 || cmd == FAN_THREE);
    wire target_fan = whole ? (cmd >= 5'd30 || cmd == FAN_THREE) : number_for_fan;
    wire numeric = (cmd >= CMD_N0 && cmd <= CMD_N3);
    wire [1:0] digit = !whole ? cmd[1:0] - CMD_N0[1:0] :
                       (cmd==27 || cmd==30) ? 2'd1 :
                       (cmd==28 || cmd==31) ? 2'd2 : 2'd3;
    // Start the response within 10 s. A round already in progress can finish,
    // but does not renew the deadline for starting another round.
    // In OF03 the shared prompt signals cover both response vocabularies.
    // The parent selects the right bank/context from view (5 or 6).
    wire followup = view == NUMBER || (OF03 && view == CHOICE);
    assign number_prompt = followup && !clear_prompt && page_ms!=0 &&
                           !(tick_ms && page_ms==1);
    wire answering = number_prompt || (!clear_prompt && number_in_flight);
    wire waiting_digit = view == NUMBER && answering;
    wire waiting_choice = view == CHOICE && (!OF03 || answering);
    wire prefix = cmd == CMD_SET_LIGHT || cmd == CMD_SET_FAN;
    wire stop_cmd = cmd == CMD_LIGHT_OFF || cmd == CMD_FAN_OFF || cmd == CMD_OUTLET_OFF;
    always @* begin
        affects = 0;
        reply = SUCCESS;
        new_lamp = lamp;
        new_fan = fan;
        new_outlet = outlet;
        new_mute = mute;
        new_scene = 0;
        new_candidate = candidate;
        new_number_for_fan = number_for_fan;
        invalid_word = 0;
        failed = 0;
        if (from_restore || from_schedule) begin
            new_scene = from_restore ? restore_scene : schedule_scene;
            if (new_scene < 3)
                affects = ALL_BITS;
            else begin
                reply = BAD_NUMBER;
                failed = 1;
            end
        end else if (OF03 && from_voice && waiting_choice && !stop_cmd &&
                     cmd!=CMD_CONFIRM && cmd!=CMD_NEXT && cmd!=CMD_CANCEL &&
                     cmd!=CMD_LINK_FAULT) begin
            // A wrong-bank result must never bypass confirmation or start a load.
            reply = UNKNOWN;
            failed = 1;
            invalid_word = 1;
        end else if (whole || numeric) begin
            if ((!whole && !waiting_digit) || (target_fan && digit > 2)) begin
                reply = BAD_NUMBER;
                failed = 1;
            end else if (target_fan) begin affects = FAN_BIT; new_fan = digit; end
            else begin affects = LAMP_BIT; new_lamp = digit; end
        end else if (LEVEL_MODE && from_voice && waiting_digit && !prefix && !stop_cmd &&
                     cmd!=CMD_CANCEL && cmd!=CMD_LINK_FAULT && !(OF03 && cmd==CMD_UNKNOWN)) begin
            // A stray command during a numeric response cannot start a load.
            reply = BAD_NUMBER;
            failed = 1;
        end else begin
            case (cmd)
                CMD_LIGHT_ON: begin affects = LAMP_BIT; new_lamp = 2'd3; end
                CMD_LIGHT_OFF: begin affects = LAMP_BIT; new_lamp = 0; end
                CMD_LIGHT_UP: begin affects = LAMP_BIT; new_lamp = lamp == 3 ? lamp : lamp + 1'b1; end
                CMD_LIGHT_DOWN: begin affects = LAMP_BIT; new_lamp = lamp == 0 ? lamp : lamp - 1'b1; end
                CMD_FAN_ON: begin affects = FAN_BIT; new_fan = 1; end
                CMD_FAN_OFF: begin affects = FAN_BIT; new_fan = 0; end
                CMD_FAN_UP: begin affects = FAN_BIT; new_fan = fan == 2 ? fan : fan + 1'b1; end
                CMD_FAN_DOWN: begin affects = FAN_BIT; new_fan = fan == 0 ? fan : fan - 1'b1; end
                CMD_OUTLET_ON: begin affects = OUTLET_BIT; new_outlet = 1; end
                CMD_OUTLET_OFF: begin affects = OUTLET_BIT; new_outlet = 0; end
                CMD_TOGGLE_OUTLET: begin affects = OUTLET_BIT; new_outlet = !outlet; end
                CMD_MUTE: begin affects = MUTE_BIT; new_mute = !mute; end
                CMD_NORMAL, CMD_SLEEP, CMD_AWAY: begin
                    affects = ALL_BITS;
                    new_scene = cmd[1:0] - CMD_NORMAL[1:0];
                end
                CMD_CLOSE: begin reply = CHOICE; new_candidate = 0; end
                CMD_NEXT: begin
                    if (waiting_choice) begin
                        reply = CHOICE;
                        new_candidate = candidate == 2 ? 0 : candidate + 1'b1;
                    end else begin reply = UNKNOWN; failed = 1; end
                end
                CMD_CONFIRM: begin
                    if (waiting_choice) begin
                        case (candidate)
                            0: begin affects = LAMP_BIT; new_lamp = 0; end
                            1: begin affects = FAN_BIT; new_fan = 0; end
                            default: begin affects = OUTLET_BIT; new_outlet = 0; end
                        endcase
                    end else begin reply = UNKNOWN; failed = 1; end
                end
                CMD_CANCEL: reply = CANCELLED;
                CMD_SET_LIGHT, CMD_SET_FAN: begin
                    reply = NUMBER;
                    new_number_for_fan = cmd == CMD_SET_FAN;
                end
                CMD_LINK_FAULT: begin reply = LINK_FAULT; failed = 1; end
                default: begin reply = UNKNOWN; failed = 1; invalid_word = 1; end
            endcase
        end
        case (new_scene)
            0: profile = scene_profiles[5:0];
            1: profile = scene_profiles[11:6];
            default: profile = scene_profiles[17:12];
        endcase
        // Capture the spoken-scene policy before the 200 ms delayed stage.
        // OF03 permits an explicit sleep command to run the sleep profile.
        if (LEVEL_MODE && from_voice && fan == 0 && !(VOICE_SLEEP_START && cmd==CMD_SLEEP))
            profile[3:2] = 2'd0;
    end

    // Check the complete write set before any actuator changes. Manual operations
    // preempt outstanding scene stages, including on a 200 ms boundary.
    wire blocked = dispatch && !from_key && !from_restore && (|(manual_mask & affects));
    wire busy_reject = dispatch && scene_busy && !from_key && !from_restore &&
                       ((|affects) || (LEVEL_MODE && from_voice && prefix));
    // Check the decoded action, including whole and split numeric requests.
    // Keep the write mask for manual priority, and report invalid digits first.
    wire fan_start_denied = LEVEL_MODE && from_voice && fan == 0 &&
                            affects == FAN_BIT && new_fan != 0 && cmd != CMD_FAN_ON;
    wire execute = dispatch && (|affects) && !blocked && !busy_reject && !fan_start_denied;
    function integer phase_width(input integer period);
        integer top;
        begin
            phase_width=1;
            for (top=period-1; top>1; top=top>>1) phase_width=phase_width+1;
        end
    endfunction
    wire stage_tick;
    generate
        if (STAGE_CLOCKS_PER_MS > 0) begin : g_precise_stage
            reg [phase_width(STAGE_CLOCKS_PER_MS)-1:0] phase;
            assign stage_tick = phase == STAGE_CLOCKS_PER_MS - 1;
            // Rephase on the exact command edge, independent of the UI/RTC ms tick.
            always @(posedge clk) begin
                if (rst || !scene_busy || (execute && affects==ALL_BITS) || stage_tick)
                    phase <= 0;
                else phase <= phase + 1'b1;
            end
        end else begin : g_external_stage_tick
            assign stage_tick = tick_ms;
        end
    endgenerate
    integer i;
    always @(posedge clk) begin
        if (rst) begin
            lamp <= 0; fan <= 0; outlet <= 0; mute <= 0; scene <= 0;
            view <= HOME; last_voice <= 0; candidate <= 0; number_for_fan <= 0;
            scene_busy <= 0; scene_commit <= 0; committed_scene <= 0;
            target_profile <= 0; target_scene <= 0; restoring <= 0; keyed_scene <= 0;
            stage_ms <= 0; fan_stage <= 0;
            page_ms <= 0; quiet_ms <= 0; unknown_streak <= 0; beep_ms <= 0;
            for (i = 0; i < 4; i = i + 1) hold_ms[i] <= 0;
        end else begin
            scene_commit <= 0;
            if (followup && (clear_prompt || (page_ms==0 && !number_in_flight))) begin
                view <= HOME;
                page_ms <= 0;
                number_for_fan <= 0;
                if (OF03) candidate <= 0;
            end
            if (voice_valid && !(OF03 && quiet_active)) last_voice <= voice_cmd;
            if (tick_ms) begin
                for (i = 0; i < 4; i = i + 1)
                    if (hold_ms[i] != 0) hold_ms[i] <= hold_ms[i] - 1'b1;
                if (page_ms != 0) begin
                    page_ms <= page_ms - 1'b1;
                    if (page_ms == 1 && !(followup && number_in_flight)) begin
                        view <= HOME;
                        if (OF03) candidate <= 0;
                    end
                end
                if (quiet_ms != 0) begin
                    quiet_ms <= quiet_ms - 1'b1;
                    if (quiet_ms == 1 && view == SILENT) view <= HOME;
                end
                if (beep_ms != 0) beep_ms <= beep_ms - 1'b1;
            end
            if (prewarn) beep_ms <= 8'd80;
            if (stage_tick && scene_busy && !execute) begin
                if (stage_ms > 1) stage_ms <= stage_ms - 1'b1;
                else if (fan_stage) begin
                    fan <= target_profile[3:2] == 3 ? 2 : target_profile[3:2];
                    fan_stage <= 0;
                    stage_ms <= 8'd200;
                end else begin
                    outlet <= target_profile[4];
                    scene <= target_scene;
                    scene_busy <= 0;
                    if (view == SWITCHING) view <= SUCCESS;
                    if (!restoring) begin
                        scene_commit <= 1;
                        committed_scene <= target_scene;
                        if (!keyed_scene) beep_ms <= 8'd80;
                    end
                end
            end
            if (dispatch) begin
                page_ms <= 14'd10000;
                if (from_voice && !invalid_word) unknown_streak <= 0;
                if (blocked) begin view <= MANUAL; beep_ms <= 8'd240; end
                else if (busy_reject) begin view <= SWITCHING; beep_ms <= 8'd240; end
                else if (fan_start_denied) begin
                    view <= FAN_OFF_HINT;
                    number_for_fan <= 0;
                    beep_ms <= 8'd240;
                end
                else begin
                    view <= reply;
                    candidate <= (OF03 && reply!=CHOICE) ? 0 : new_candidate;
                    number_for_fan <= new_number_for_fan;
                    if (from_voice && invalid_word) begin
                        if (unknown_streak == 2) begin
                            unknown_streak <= 0; quiet_ms <= 13'd5000; view <= SILENT;
                        end else unknown_streak <= unknown_streak + 1'b1;
                    end
                    // Matrix presses have a separate short tone, including
                    // menu keys and S16. Do not erase a playing error pattern.
                    if (affects != ALL_BITS && !(OF03 && from_key))
                        beep_ms <= failed ? 8'd240 : 8'd80;
                    if (execute) begin
                        if (from_key) begin
                            for (i = 0; i < 4; i = i + 1)
                                if (affects[i]) hold_ms[i] <= 14'd10000;
                            if (OF03 && mute!=(affects==ALL_BITS ? profile[5] : new_mute))
                                beep_ms <= 0;
                        end
                        if (affects == ALL_BITS) begin
                            lamp <= profile[1:0]; mute <= profile[5];
                            target_scene <= new_scene; target_profile <= profile;
                            fan_stage <= 1; stage_ms <= 8'd200; scene_busy <= 1;
                            restoring <= from_restore; view <= SWITCHING;
                            keyed_scene <= OF03 && from_key;
                            if (!(OF03 && from_key)) beep_ms <= 0;
                        end else begin
                            scene_busy <= 0;
                            lamp <= new_lamp; fan <= new_fan;
                            outlet <= new_outlet; mute <= new_mute;
                        end
                    end
                end
            end
        end
    end
endmodule

// A physical matrix press can be consumed by the timer or by S16 before
// panel_core sees a command. Take its single debounced pulse at that boundary.
// The one-cycle delay samples the resulting mute state (S12, sleep or away).
// Keep an 80 ms reservation after every core tone so that no keypad click
// can occupy the gap between the two halves of an error indication.
module panel_keytone (
    input wire clk, rst, tick_ms, key_pulse, muted, beep_in,
    output wire beep
);
    reg pressed;
    reg [6:0] reserved_ms;
    reg [4:0] click_ms;
    reg [3:0] pending;
    wire start_click = !beep_in && reserved_ms==0 && click_ms==0 &&
                       (pressed || pending!=0);
    // 16 ms of sound followed by at least 8 ms of separation.
    assign beep = !muted && (beep_in || click_ms>8);
    always @(posedge clk) begin
        pressed <= !rst && key_pulse;
        if (rst || muted) begin
            reserved_ms <= 0;
            click_ms <= 0;
            pending <= 0;
        end else begin
            if (beep_in) reserved_ms <= 80;
            else if (tick_ms && reserved_ms!=0) reserved_ms <= reserved_ms-1'b1;
            if (beep_in) click_ms <= 0;
            else if (start_click) click_ms <= 24;
            else if (tick_ms && click_ms!=0) click_ms <= click_ms-1'b1;

            // Simultaneous enqueue and dequeue leave the depth unchanged.
            if (pressed && !start_click && pending!=15) pending <= pending+1'b1;
            else if (!pressed && start_click) pending <= pending-1'b1;
        end
    end
endmodule
