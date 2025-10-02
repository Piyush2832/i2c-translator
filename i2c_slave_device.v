// Simple behavioral I2C slave device (synth-friendly style).
// - Listens on sda/scl
// - Parameterizable 7-bit address
// - Simple single-byte register memory (16 bytes)
// - Implements write (master->slave) and read (slave->master)
// Note: This is a simulation-friendly model (not exhaustive)
`timescale 1ns/1ps
module i2c_slave_device #(
    parameter ADDR = 7'h50,
    parameter RAM_DEPTH = 16
)(
    input  wire clk,         // system clock for internal FSM
    input  wire rst_n,
    inout  wire sda,         // open-drain SDA
    inout  wire scl          // open-drain SCL
);
    // internal tri-state drives
    reg sda_drive; // drive low when 1, otherwise release
    reg scl_drive; // normally 0 (not used), slaves shouldn't drive SCL except clock-stretch (not used here)
    assign sda = sda_drive ? 1'b0 : 1'bz;
    assign scl = scl_drive ? 1'b0 : 1'bz;

    // internal nets to read line states
    wire sda_i = sda;
    wire scl_i = scl;

    // START/STOP detection (sampling scl/sda in clock domain)
    reg [1:0] sda_sync, scl_sync;
    reg sda_prev;
    reg scl_prev;

    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            sda_sync <= 2'b11;
            scl_sync <= 2'b11;
            sda_prev <= 1'b1;
            scl_prev <= 1'b1;
        end else begin
            sda_sync <= {sda_sync[0], sda_i};
            scl_sync <= {scl_sync[0], scl_i};
            sda_prev <= sda_sync[1];
            scl_prev <= scl_sync[1];
        end
    end

    wire start_cond = (sda_prev==1'b1 && sda_sync[1]==1'b0 && scl_sync[1]==1'b1);
    wire stop_cond  = (sda_prev==1'b0 && sda_sync[1]==1'b1 && scl_sync[1]==1'b1);

    // Shift register for incoming/outgoing bits sampled at scl rising edges
    reg [7:0] shift;
    reg [3:0] bit_cnt;

    // FSM states for the slave
    typedef enum reg [2:0] {
        S_IDLE,
        S_ADDR,
        S_ACK_ADDR,
        S_RX_DATA,
        S_ACK_RX,
        S_TX_DATA,
        S_WAIT_MASTER_ACK
    } state_t;
    state_t state, next_state;

    // internal RAM
    reg [7:0] mem [0:RAM_DEPTH-1];
    integer i;
    initial begin
        for(i=0;i<RAM_DEPTH;i=i+1) mem[i] = 8'hA0 + i; // sample init data
    end

    reg [3:0] mem_ptr;
    reg rw_flag; // 0=write (master->slave), 1=read (slave->master)

    // detect scl rising edges (in clk domain)
    reg scl_r_last, scl_r_now;
    wire scl_rising = (scl_r_now && !scl_r_last);

    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            scl_r_last <= 1'b1;
            scl_r_now  <= 1'b1;
        end else begin
            scl_r_last <= scl_r_now;
            scl_r_now  <= scl_i;
        end
    end

    // main sequential FSM
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            state <= S_IDLE;
            bit_cnt <= 0;
            shift <= 8'd0;
            sda_drive <= 1'b0;
            mem_ptr <= 0;
            rw_flag <= 0;
        end else begin
            state <= next_state;

            // sample bits on rising scl (used in several states)
            if (scl_rising) begin
                case (state)
                    S_ADDR, S_RX_DATA: begin
                        shift <= {shift[6:0], sda_i};
                        bit_cnt <= bit_cnt + 1;
                    end
                    default: ;
                endcase
            end

            // On STOP, return to IDLE
            if (stop_cond) begin
                bit_cnt <= 0;
                sda_drive <= 1'b0;
                mem_ptr <= 0;
                rw_flag <= 0;
            end
        end
    end

    // combinational next-state and outputs
    always @(*) begin
        next_state = state;
        // default release SDA
        // sda_drive is set in sequential block (for simpler code), so do not assign here
        case (state)
            S_IDLE: begin
                if (start_cond) begin
                    next_state = S_ADDR;
                    bit_cnt = 0;
                    shift = 8'd0;
                end
            end

            S_ADDR: begin
                // wait until 8 bits sampled
                if (bit_cnt == 4'd8 && scl_rising) begin
                    // shift now contains address+R/W (MSB first)
                    // address is shift[7:1]
                    // R/W = shift[0]
                    if (shift[7:1] == ADDR) begin
                        rw_flag = shift[0];
                        next_state = S_ACK_ADDR;
                    end else begin
                        // Not for me: go idle, release lines
                        next_state = S_IDLE;
                    end
                end
            end

            S_ACK_ADDR: begin
                // Drive ACK low during ACK bit. Implementation: assert sda_drive at proper time.
                // After ack, transition to RX or TX depending on R/W
                if (rw_flag == 1'b0) next_state = S_RX_DATA; else next_state = S_TX_DATA;
                bit_cnt = 0;
                shift = 8'd0;
            end

            S_RX_DATA: begin
                if (bit_cnt == 4'd8 && scl_rising) begin
                    // store byte
                    next_state = S_ACK_RX;
                end
            end

            S_ACK_RX: begin
                // ack then go back to RX_DATA
                next_state = S_RX_DATA;
                // increment mem_ptr (wrap)
            end

            S_TX_DATA: begin
                // drive mem[mem_ptr] MSB first during the master's 8 scl pulses
                // after 8 bits, go to WAIT_MASTER_ACK to observe master's ack bit
                if (bit_cnt == 4'd8 && scl_rising) begin
                    next_state = S_WAIT_MASTER_ACK;
                end
            end

            S_WAIT_MASTER_ACK: begin
                // check master's ack/nack (the master will drive SDA during this bit)
                // if master ack low -> continue TX_DATA with next byte, else STOP/wrap
                // In this simplified model we return to TX_DATA or IDLE
                // For simulation simplicity, move back to TX_DATA when master ack=0
                // else go to IDLE
                if (!sda_i) begin
                    next_state = S_TX_DATA;
                    mem_ptr = mem_ptr + 1;
                    bit_cnt = 0;
                end else begin
                    next_state = S_IDLE;
                end
            end

            default: next_state = S_IDLE;
        endcase
    end

    // To keep this behavioral model concise and robust in simulation,
    // we implement the actual SDA drive behavior (ACK, TX bits) below:
    // This block uses events of scl_rising and state to control sda_drive.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sda_drive <= 1'b0;
            bit_cnt <= 0;
            shift <= 8'd0;
            mem_ptr <= 0;
        end else begin
            // default: release SDA
            sda_drive <= 1'b0;

            // Detect START -> reset counters
            if (start_cond) begin
                bit_cnt <= 0;
                shift <= 8'd0;
            end

            case (state)
                S_IDLE: begin
                    // nothing
                end

                S_ADDR: begin
                    if (scl_rising) begin
                        bit_cnt <= bit_cnt + 1;
                        shift <= {shift[6:0], sda_i};
                    end
                end

                S_ACK_ADDR: begin
                    // drive ACK low during the ack bit (we assume translator coordinates timing)
                    sda_drive <= 1'b1;
                    bit_cnt <= 0;
                    shift <= 8'd0;
                end

                S_RX_DATA: begin
                    if (scl_rising) begin
                        bit_cnt <= bit_cnt + 1;
                        shift <= {shift[6:0], sda_i};
                        if (bit_cnt == 4'd7) begin
                            // on completion (after 8th rising), store byte
                            mem[mem_ptr] <= {shift[6:0], sda_i};
                            mem_ptr <= mem_ptr + 1;
                        end
                    end
                end

                S_ACK_RX: begin
                    // drive ack low for the byte just received
                    sda_drive <= 1'b1;
                    bit_cnt <= 0;
                    shift <= 8'd0;
                end

                S_TX_DATA: begin
                    // drive bits of mem[mem_ptr] on SDA during data transfer
                    // master toggles SCL; we should change SDA before SCL rising
                    // to approximate this we change SDA on SCL falling (not implemented),
                    // but for simplicity update SDA on negative edge of sampled scl.
                    // Here: if scl is low (not rising), drive next bit according to bit_cnt
                    if (!scl_i) begin
                        // bit to present is mem[mem_ptr][7-bit_cnt]
                        sda_drive <= ( (mem[mem_ptr][7-bit_cnt]) == 1'b0 ) ? 1'b1 : 1'b0;
                    end
                    // When scl_rising increments bit_cnt
                    if (scl_rising) begin
                        bit_cnt <= bit_cnt + 1;
                        if (bit_cnt == 4'd7) begin
                            // done with byte: prepare to read master's ack next
                        end
                    end
                end

                S_WAIT_MASTER_ACK: begin
                    // release SDA to let master ACK/NACK
                    sda_drive <= 1'b0;
                end

                default: ;
            endcase

            // STOP resets counters
            if (stop_cond) begin
                bit_cnt <= 0;
                shift <= 8'd0;
                sda_drive <= 1'b0;
            end
        end
    end
endmodule
