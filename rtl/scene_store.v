`timescale 1ns/1ps
// AX7010 24LC04: two 9-byte records in the upper 256-byte block.
// The I2C engine performs independent random reads / byte writes. Byte writes
// avoid page wrapping. Only the inactive, blank or owned slot may be changed.
module scene_store #(
    parameter integer I2C_QUARTER_CYCLES = 125,
    parameter integer WRITE_WAIT_MS = 6,
    parameter integer VALID_RECORD_ONLY = 0
) (
    input wire clk, rst, tick_ms,
    input wire scene_commit,
    input wire [1:0] committed_scene,
    input wire profile_write,
    input wire [17:0] new_profiles,
    output reg [17:0] scene_profiles,
    output reg restore_valid,
    output reg [1:0] restore_scene,
    output reg ready, busy, fault,
    inout wire ee_scl, ee_sda
);
    localparam [17:0] DEFAULT_PROFILES = {6'b000000,6'b100100,6'b010010};
    localparam [3:0] POWER_WAIT=0, CLEAR_BUS=1, CLEAR_DONE=2, START_READ=3,
        READ_DONE=4, SELECT_RECORD=5, IDLE=6, START_WRITE=7, WRITE_DONE=8,
        WRITE_WAIT=9, VERIFY_START=10, VERIFY_DONE=11, BUS_ERROR=12;
    reg [3:0] state;
    reg [3:0] index;
    reg slot, active_slot, have_active;
    reg [1:0] available, valid_record, corrupt_record;
    reg [71:0] read_buffer, first_record, snapshot;
    reg [7:0] active_seq;
    reg [17:0] saved_profiles;
    reg [1:0] desired_scene, saved_scene;
    reg pending, verifying_commit;
    reg [3:0] wait_ticks;
    reg [1:0] boot_retries;
    reg start_i2c, clear_i2c, write_i2c;
    reg [7:0] addr_i2c, tx_i2c;
    wire done_i2c, failed_i2c;
    wire [7:0] rx_i2c;

    // Bytes 0..6 = magic ('P','N'), version, sequence, profile low/high,
    // {reserved[3:0], last scene[1:0], profile[17:16]}. Byte 7 = CRC-8/ATM,
    // byte 8 = commit marker. Sequence arithmetic is modulo 256.
    function [7:0] crc_body;
        input [55:0] body;
        reg [7:0] crc;
        integer b, k;
        begin
            crc = 0;
            for (b=0; b<7; b=b+1) begin
                crc = crc ^ body[b*8 +: 8];
                for (k=0; k<8; k=k+1)
                    crc = crc[7] ? ((crc << 1) ^ 8'h07) : (crc << 1);
            end
            crc_body = crc;
        end
    endfunction
    function profiles_ok;
        input [17:0] profiles;
        begin
            profiles_ok = profiles[3:2]!=3 && profiles[9:8]!=3 &&
                          profiles[15:14]!=3;
        end
    endfunction
    function record_ok;
        input [71:0] rec;
        begin
            record_ok = rec[23:0]==24'h014e50 && rec[71:64]==8'ha5 &&
                        rec[55:52]==0 && rec[51:50]<3 &&
                        profiles_ok({rec[49:48],rec[47:32]}) &&
                        crc_body(rec[55:0])==rec[63:56];
        end
    endfunction
    function may_write;
        input [71:0] rec;
        begin
            may_write = (&rec) || rec[23:0]==24'h014e50 ||
                        (rec[71:64]==0 && (&rec[63:0]));
        end
    endfunction
    wire [7:0] seq_delta = read_buffer[31:24] - first_record[31:24];
    wire choose_second = valid_record[1] &&
        (!valid_record[0] || (seq_delta!=0 && !seq_delta[7]));
    wire [71:0] chosen = choose_second ? read_buffer : first_record;
    wire save_slot = have_active ? !active_slot : !available[0];
    wire [55:0] next_body = {4'b0,desired_scene,scene_profiles[17:16],
        scene_profiles[15:0],active_seq+8'd1,24'h014e50};
    wire [7:0] base_addr = slot ? 8'he0 : 8'hc0;

    eeprom_i2c_byte #(.QUARTER_CYCLES(I2C_QUARTER_CYCLES)) bus (
        .clk(clk),.rst(rst),.start(start_i2c),.clear_bus(clear_i2c),
        .write_byte(write_i2c),.address(addr_i2c),.write_data(tx_i2c),
        .done(done_i2c),.failed(failed_i2c),.read_data(rx_i2c),
        .scl(ee_scl),.sda(ee_sda));

    always @(posedge clk) begin
        if (rst) begin
            state<=POWER_WAIT; wait_ticks<=0; boot_retries<=0;
            index<=0; slot<=0; active_slot<=0; have_active<=0;
            available<=0; valid_record<=0; corrupt_record<=0;
            read_buffer<=0; first_record<=0;
            snapshot<=0; active_seq<=8'hff; saved_profiles<=DEFAULT_PROFILES;
            saved_scene<=0; desired_scene<=0; scene_profiles<=DEFAULT_PROFILES;
            restore_valid<=0; restore_scene<=0; ready<=0; busy<=1; fault<=0;
            pending<=0; verifying_commit<=0; start_i2c<=0; clear_i2c<=0;
            write_i2c<=0; addr_i2c<=0; tx_i2c<=0;
        end else begin
            start_i2c<=0;
            restore_valid<=0;
            case (state)
                POWER_WAIT: if (tick_ms) begin
                    if (wait_ticks==WRITE_WAIT_MS) begin
                        wait_ticks<=0; state<=CLEAR_BUS;
                    end else wait_ticks<=wait_ticks+1'b1;
                end
                CLEAR_BUS: begin
                    clear_i2c<=1; start_i2c<=1; state<=CLEAR_DONE;
                end
                CLEAR_DONE: if (done_i2c) begin
                    clear_i2c<=0; slot<=0; index<=0;
                    state<=failed_i2c ? BUS_ERROR : START_READ;
                end
                START_READ: begin
                    addr_i2c<=base_addr+index; write_i2c<=0; start_i2c<=1;
                    state<=READ_DONE;
                end
                READ_DONE: if (done_i2c) begin
                    if (failed_i2c) state<=BUS_ERROR;
                    else begin
                        read_buffer[index*8 +: 8]<=rx_i2c;
                        if (index==8) begin
                            available[slot]<=may_write({rx_i2c,read_buffer[63:0]});
                            valid_record[slot]<=record_ok({rx_i2c,read_buffer[63:0]});
                            corrupt_record[slot]<=rx_i2c==8'ha5 &&
                                read_buffer[23:0]==24'h014e50 &&
                                !record_ok({rx_i2c,read_buffer[63:0]});
                            if (slot) state<=SELECT_RECORD;
                            else begin
                                first_record<={rx_i2c,read_buffer[63:0]};
                                slot<=1; index<=0; state<=START_READ;
                            end
                        end else begin index<=index+1'b1; state<=START_READ; end
                    end
                end
                SELECT_RECORD: begin
                    if (|valid_record) begin
                        have_active<=1; active_slot<=choose_second;
                        active_seq<=chosen[31:24]; saved_scene<=chosen[51:50];
                        saved_profiles<={chosen[49:48],chosen[47:32]};
                        desired_scene<=chosen[51:50]; restore_scene<=chosen[51:50];
                        scene_profiles<={chosen[49:48],chosen[47:32]};
                    end
                    // A blank chip has defaults but no user-selected scene.
                    restore_valid<=!VALID_RECORD_ONLY || (|valid_record);
                    // Foreign contents are never erased. A single occupied slot
                    // permits a first save in the other slot, but no overwrite
                    // of the only valid record on subsequent saves.
                    fault<=!(|available) || (|corrupt_record);
                    ready<=1; busy<=0; state<=IDLE;
                end
                IDLE: if (pending) begin
                    pending<=0;
                    if (have_active && saved_scene==desired_scene &&
                        saved_profiles==scene_profiles) begin
                        busy<=0;
                    end else if (available[save_slot]) begin
                        snapshot<={8'ha5,crc_body(next_body),next_body};
                        slot<=save_slot; index<=8; verifying_commit<=0;
                        busy<=1; state<=START_WRITE;
                    end else begin fault<=1; busy<=0; end
                end
                START_WRITE: begin
                    addr_i2c<=base_addr+index; write_i2c<=1; start_i2c<=1;
                    tx_i2c<=(index==8 && !verifying_commit) ? 8'h00 :
                            snapshot[index*8 +: 8];
                    state<=WRITE_DONE;
                end
                WRITE_DONE: if (done_i2c) begin
                    if (failed_i2c) state<=BUS_ERROR;
                    else begin wait_ticks<=0; state<=WRITE_WAIT; end
                end
                WRITE_WAIT: if (tick_ms) begin
                    if (wait_ticks==WRITE_WAIT_MS) begin
                        wait_ticks<=0; state<=VERIFY_START;
                    end else wait_ticks<=wait_ticks+1'b1;
                end
                VERIFY_START: begin
                    addr_i2c<=base_addr+index; write_i2c<=0; start_i2c<=1;
                    state<=VERIFY_DONE;
                end
                VERIFY_DONE: if (done_i2c) begin
                    if (failed_i2c || rx_i2c!=((index==8 && !verifying_commit) ?
                        8'h00 : snapshot[index*8 +: 8])) state<=BUS_ERROR;
                    else if (verifying_commit) begin
                        active_slot<=slot; have_active<=1;
                        active_seq<=snapshot[31:24]; saved_scene<=snapshot[51:50];
                        saved_profiles<={snapshot[49:48],snapshot[47:32]};
                        fault<=0; busy<=pending; state<=IDLE;
                    end else begin
                        if (index==8) index<=0; // Previous commit marker invalidated.
                        else if (index==7) begin index<=8; verifying_commit<=1; end
                        else index<=index+1'b1;
                        state<=START_WRITE;
                    end
                end
                BUS_ERROR: begin
                    if (!ready && boot_retries!=2) begin
                        boot_retries<=boot_retries+1'b1; wait_ticks<=0;
                        available<=0; valid_record<=0; corrupt_record<=0;
                        state<=POWER_WAIT;
                    end else begin
                        if (!ready) begin
                            available<=0; restore_valid<=!VALID_RECORD_ONLY;
                        end
                        fault<=1; ready<=1; busy<=pending; state<=IDLE;
                    end
                end
                default: state<=BUS_ERROR;
            endcase
            // Only accept requests after the initial read. Inputs are independent
            // one-cycle strobes. New requests during an in-progress save coalesce.
            if (ready && scene_commit && committed_scene<3) begin
                desired_scene<=committed_scene; pending<=1; busy<=1;
            end
            if (ready && profile_write && profiles_ok(new_profiles)) begin
                scene_profiles<=new_profiles; pending<=1; busy<=1;
            end
            if (ready && ((profile_write && !profiles_ok(new_profiles)) ||
                         (scene_commit && committed_scene==3))) fault<=1;
        end
    end
endmodule

// Quarter-cycle I2C master, clock-stretch aware. Both IO pins only drive zero.
// SLA+W: A2, SLA+R: A3 select the upper 256-byte block of the 24LC04.
module eeprom_i2c_byte #(parameter integer QUARTER_CYCLES=125) (
    input wire clk,rst,start,clear_bus,write_byte,
    input wire [7:0] address,write_data,
    output reg done,failed,
    output reg [7:0] read_data,
    inout wire scl,sda
);
    localparam [4:0] IDLE=0, START_FREE=1, START_SDA=2, START_LOW=3,
        BIT_SET=4, BIT_RISE=5, BIT_SAMPLE=6, BIT_FALL=7,
        ACK_SET=8, ACK_RISE=9, ACK_SAMPLE=10, ACK_FALL=11,
        RESTART_LOW=12, STOP_SET=13, STOP_RISE=14, STOP_RELEASE=15,
        STOP_CHECK=16, CLEAR_LOW=17, CLEAR_HIGH=18, CLEAR_CHECK=19;
    reg [4:0] st;
    reg scl_low,sda_low;
    assign scl = scl_low ? 1'b0 : 1'bz;
    assign sda = sda_low ? 1'b0 : 1'bz;
    (* ASYNC_REG="TRUE" *) reg [1:0] scl_sync,sda_sync;
    reg [15:0] divider;
    reg [7:0] shift, saved_addr, saved_data;
    reg [2:0] bit_number; reg [3:0] clear_count;
    reg [1:0] stage;
    reg sending,writing;
    reg [10:0] stall;
    wire expect_high = st==START_FREE || st==BIT_SAMPLE || st==ACK_SAMPLE ||
                       st==STOP_RELEASE || st==CLEAR_CHECK;
    always @(posedge clk) begin
        if (rst) begin
            scl_sync<=3; sda_sync<=3; scl_low<=0; sda_low<=0; done<=0; failed<=0;
            st<=IDLE; divider<=0; stall<=0; clear_count<=0; read_data<=0;
            stage<=0; shift<=0; saved_addr<=0; saved_data<=0; writing<=0;
            sending<=1; bit_number<=7;
        end else begin
            scl_sync<={scl_sync[0],scl}; sda_sync<={sda_sync[0],sda};
            done<=0;
            if (st==IDLE) begin
                divider<=0; stall<=0;
                if (start) begin
                    failed<=0; writing<=write_byte; saved_addr<=address;
                    saved_data<=write_data; stage<=0; sending<=1; shift<=8'ha2;
                    bit_number<=7; clear_count<=0;
                    st<=clear_bus ? CLEAR_LOW : START_FREE;
                end
            end else if (divider==QUARTER_CYCLES-1) begin
                divider<=0;
                if (expect_high && !scl_sync[1]) begin
                    if (&stall) begin
                        failed<=1; done<=1; scl_low<=0; sda_low<=0; st<=IDLE;
                    end else stall<=stall+1'b1;
                end else begin
                    stall<=0;
                    case (st)
                        CLEAR_LOW: begin scl_low<=1; sda_low<=0; st<=CLEAR_HIGH; end
                        CLEAR_HIGH: begin scl_low<=0; st<=CLEAR_CHECK; end
                        CLEAR_CHECK: begin
                            scl_low<=1; clear_count<=clear_count+1'b1;
                            st<=(clear_count==8) ? STOP_SET : CLEAR_LOW;
                        end
                        START_FREE: begin
                            if (!sda_sync[1]) begin failed<=1; done<=1; st<=IDLE; end
                            else st<=START_SDA;
                        end
                        START_SDA: begin sda_low<=1; st<=START_LOW; end
                        START_LOW: begin scl_low<=1; st<=BIT_SET; end
                        BIT_SET: begin sda_low<=sending && !shift[bit_number]; st<=BIT_RISE; end
                        BIT_RISE: begin scl_low<=0; st<=BIT_SAMPLE; end
                        BIT_SAMPLE: begin
                            if (!sending) read_data[bit_number]<=sda_sync[1];
                            st<=BIT_FALL;
                        end
                        BIT_FALL: begin
                            scl_low<=1;
                            if (bit_number==0) st<=ACK_SET;
                            else begin bit_number<=bit_number-1'b1; st<=BIT_SET; end
                        end
                        ACK_SET: begin sda_low<=0; st<=ACK_RISE; end
                        ACK_RISE: begin scl_low<=0; st<=ACK_SAMPLE; end
                        ACK_SAMPLE: begin
                            if (sending && sda_sync[1]) failed<=1;
                            st<=ACK_FALL;
                        end
                        ACK_FALL: begin
                            scl_low<=1; bit_number<=7;
                            if (failed || stage==3) st<=STOP_SET;
                            else case (stage)
                                0: begin stage<=1; shift<=saved_addr; st<=BIT_SET; end
                                1: if (writing) begin stage<=3; shift<=saved_data; st<=BIT_SET; end
                                   else begin stage<=2; shift<=8'ha3; st<=RESTART_LOW; end
                                2: begin stage<=3; sending<=0; st<=BIT_SET; end
                                default: st<=STOP_SET;
                            endcase
                        end
                        RESTART_LOW: begin sda_low<=0; scl_low<=0; st<=START_FREE; end
                        STOP_SET: begin sda_low<=1; st<=STOP_RISE; end
                        STOP_RISE: begin scl_low<=0; st<=STOP_RELEASE; end
                        STOP_RELEASE: begin sda_low<=0; st<=STOP_CHECK; end
                        STOP_CHECK: begin
                            if (!sda_sync[1]) failed<=1;
                            done<=1; st<=IDLE;
                        end
                        default: begin failed<=1; done<=1; scl_low<=0; sda_low<=0; st<=IDLE; end
                    endcase
                end
            end else divider<=divider+1'b1;
        end
    end
endmodule
