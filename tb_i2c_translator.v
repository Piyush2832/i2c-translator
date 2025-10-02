`timescale 1ns/1ps

module tb_i2c_translator;

    // -----------------------------
    // Clock + Reset
    // -----------------------------
    reg clk;
    reg rst;   // active-high

    always #5 clk = ~clk;  // 100 MHz

    // -----------------------------
    // I2C lines (open-drain model)
    // -----------------------------
    tri1 sda;
    tri1 scl;
    reg sda_drv, scl_drv;

    assign sda = (sda_drv) ? 1'b0 : 1'bz;
    assign scl = (scl_drv) ? 1'b0 : 1'bz;

    // -----------------------------
    // DUT: Address Translator
    // -----------------------------
    i2c_translator dut (
        .clk(clk),
        .rst_n(~rst),           // DUT expects active-low
        .bus_sda(sda),
        .bus_scl(scl),
        .virtual_addr(7'h50),   // Master sees 0x50
        .target_addr(7'h60)     // Actually maps to 0x60
    );

    // -----------------------------
    // Dummy I2C Slave (memory at 0x60)
    // -----------------------------
    reg [7:0] mem [0:255];
    reg [7:0] addr_ptr;
    reg [7:0] shift_reg;
    reg [3:0] bit_cnt;
    reg rw_flag;        // 0=write, 1=read
    reg slave_active;

    initial begin
        mem[8'h00] = 8'hAB;
        mem[8'h01] = 8'hCD;
    end

    // Simple behavioral FSM for slave
    always @(negedge scl) begin
        if (slave_active) begin
            if (rw_flag == 0) begin
                // Writing data to slave
                if (bit_cnt < 8) begin
                    shift_reg[bit_cnt] <= sda;
                    bit_cnt <= bit_cnt + 1;
                end else begin
                    mem[addr_ptr] <= shift_reg;
                    addr_ptr <= addr_ptr + 1;
                    bit_cnt <= 0;
                end
            end
        end
    end

    always @(posedge scl) begin
        if (slave_active && rw_flag == 1) begin
            // Reading data from slave
            if (bit_cnt < 8) begin
                sda_drv <= mem[addr_ptr][7-bit_cnt];
                bit_cnt <= bit_cnt + 1;
            end else begin
                sda_drv <= 1; // release line after byte
                addr_ptr <= addr_ptr + 1;
                bit_cnt <= 0;
            end
        end
    end

    // For simplicity: assume start activates slave, stop deactivates
    always @(negedge sda) if (scl) begin
        slave_active <= 1;
        bit_cnt <= 0;
        rw_flag <= 0;
    end
    always @(posedge sda) if (scl) begin
        slave_active <= 0;
    end

    // -----------------------------
    // I2C Master Tasks
    // -----------------------------
    task i2c_start;
        begin
            sda_drv = 0; scl_drv = 0;
            #200;
        end
    endtask

    task i2c_stop;
        begin
            sda_drv = 0;
            #100;
            scl_drv = 1;
            #100;
            sda_drv = 1;
            #200;
        end
    endtask

    task i2c_write_byte(input [7:0] data);
        integer i;
        begin
            for (i = 7; i >= 0; i = i - 1) begin
                sda_drv = data[i];
                #100;
                scl_drv = 1;
                #200;
                scl_drv = 0;
            end
            sda_drv = 1; // release for ACK
            #100;
            scl_drv = 1;
            #200;
            scl_drv = 0;
        end
    endtask

    task i2c_read_byte(output reg [7:0] data);
        integer i;
        begin
            data = 0;
            for (i = 7; i >= 0; i = i - 1) begin
                sda_drv = 1;
                #100;
                scl_drv = 1;
                #100;
                data[i] = sda;
                #100;
                scl_drv = 0;
            end
            // Send ACK
            sda_drv = 0;
            #100;
            scl_drv = 1;
            #200;
            scl_drv = 0;
            sda_drv = 1;
        end
    endtask

    // -----------------------------
    // Test Sequence
    // -----------------------------
    reg [7:0] rx;

    initial begin
        clk = 0;
        rst = 1;
        sda_drv = 1;
        scl_drv = 1;

        $dumpfile("dump.vcd");
        $dumpvars(0, tb_i2c_translator);

        #500;
        rst = 0;

        // Write sequence to virtual address (0x50)
        i2c_start();
        i2c_write_byte(8'hA0);  // 0x50 << 1 | W
        i2c_write_byte(8'h55);  // store 0x55 into slave
        i2c_stop();

        #2000;

        // Read sequence from virtual address (0x50)
        i2c_start();
        i2c_write_byte(8'hA1);  // 0x50 << 1 | R
        i2c_read_byte(rx);
        $display("Master read 0x%0h from virtual addr 0x50", rx);
        i2c_stop();

        #5000;
        $finish;
    end

endmodule
