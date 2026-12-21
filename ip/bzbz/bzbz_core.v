`timescale 1ns / 1ps
`default_nettype none
`include "bzbz_defs.vh"

// BZBZ: in-order, 6-stage RV32IM pipeline  (IF -> ID -> EX -> MEM1 -> MEM2 -> WB)
//
//  * full forwarding from MEM1, MEM2 and WB into EX; a load followed by a use costs two bubbles
//  * MEM2 only registers the RAM output: load alignment happens in WB, off the RAM's clock-to-out
//  * branches and jumps resolve in EX (predict not-taken, 2-cycle penalty when taken)
//  * multiply is single cycle, divide stalls EX for 32 cycles
//  * ecall / ebreak / illegal instructions stop the core precisely: nothing younger commits
//
// Both buses have a fixed one-cycle read latency (synchronous block RAM):
//   imem: address in cycle t, instruction in t+1
//   dmem: request in MEM1, read data back in MEM2
module bzbz_core #(
    parameter [31:0] RESET_PC = 32'h0000_0000
) (
    input  wire        clk,
    input  wire        rst,

    output wire [31:0] imem_addr,
    input  wire [31:0] imem_rdata,

    output wire [31:0] dmem_addr,
    output wire [31:0] dmem_wdata,
    output wire [3:0]  dmem_wstrb,
    output wire        dmem_re,
    input  wire [31:0] dmem_rdata,

    output reg         halted,
    output reg         trap,          // stopped on an illegal instruction
    output reg  [63:0] cycles,
    output reg  [63:0] instret
);
    // ---------------------------------------------------------------- hazard wiring
    wire stall_ex;        // divider busy: freeze IF/ID/EX
    wire stall_id;        // load-use: freeze IF/ID, bubble into EX (twice per load)
    wire flush;           // taken branch / jump / stop in EX: squash IF and ID
    wire [31:0] redirect_pc;
    reg  stopping;        // ecall or trap is on its way to WB; fetch nothing new

    wire freeze_front = stall_ex | stall_id | stopping | halted;

    // ================================================================= IF
    reg  [31:0] pc_f;     // next address to fetch
    reg  [31:0] pc_d;
    reg         valid_d;

    // while frozen, re-read the instruction already in ID so the RAM output keeps showing it
    assign imem_addr = freeze_front ? pc_d : pc_f;

    always @(posedge clk) begin
        if (rst) begin
            pc_f    <= RESET_PC;
            pc_d    <= RESET_PC;
            valid_d <= 1'b0;
        end else if (flush) begin
            pc_f    <= redirect_pc;
            valid_d <= 1'b0;
        end else if (!freeze_front) begin
            pc_d    <= pc_f;
            pc_f    <= pc_f + 32'd4;
            valid_d <= 1'b1;
        end
    end

    // ================================================================= ID
    wire [31:0] instr_d = imem_rdata;

    wire [4:0]  rd_d, rs1_d, rs2_d;
    wire [2:0]  funct3_d;
    wire [31:0] imm_d;
    wire [3:0]  alu_op_d;
    wire [1:0]  a_sel_d, wb_sel_d;
    wire        b_imm_d, reg_we_d, mem_re_d, mem_we_d, branch_d, jal_d, jalr_d, muldiv_d;
    wire        uses_rs1_d, uses_rs2_d, halt_d, illegal_d;

    bzbz_decode decode (
        .instr(instr_d), .rd(rd_d), .rs1(rs1_d), .rs2(rs2_d), .funct3(funct3_d), .imm(imm_d),
        .alu_op(alu_op_d), .a_sel(a_sel_d), .b_imm(b_imm_d), .wb_sel(wb_sel_d), .reg_we(reg_we_d),
        .mem_re(mem_re_d), .mem_we(mem_we_d), .branch(branch_d), .jal(jal_d), .jalr(jalr_d),
        .muldiv(muldiv_d), .uses_rs1(uses_rs1_d), .uses_rs2(uses_rs2_d), .halt(halt_d),
        .illegal(illegal_d)
    );

    wire        wb_we;
    wire [4:0]  rd_w;
    wire [31:0] wb_data;
    wire [31:0] rs1_val_d, rs2_val_d;

    bzbz_regfile regfile (
        .clk(clk), .we(wb_we), .waddr(rd_w), .wdata(wb_data),
        .raddr1(rs1_d), .raddr2(rs2_d), .rdata1(rs1_val_d), .rdata2(rs2_val_d)
    );

    // ================================================================= ID/EX
    reg         valid_e;
    reg  [31:0] pc_e, imm_e, rs1_val_e, rs2_val_e;
    reg  [4:0]  rd_e, rs1_e, rs2_e;
    reg  [2:0]  funct3_e;
    reg  [3:0]  alu_op_e;
    reg  [1:0]  a_sel_e, wb_sel_e;
    reg         b_imm_e, reg_we_e, mem_re_e, mem_we_e, branch_e, jal_e, jalr_e, muldiv_e;
    reg         halt_e, illegal_e;
    reg  [11:0] csr_e;

    // EX/MEM1 registers, declared here because the load-use check below reads them
    reg         valid_m, reg_we_m, mem_re_m, mem_we_m, halt_m, illegal_m;
    reg  [31:0] result_m, store_m;
    reg  [4:0]  rd_m;
    reg  [2:0]  funct3_m;

    // a load in EX or MEM1 whose result the instruction in ID needs: load data can only be
    // forwarded from WB, so the consumer waits until the load is two stages ahead of EX
    wire load_hit_e = valid_e && mem_re_e && rd_e != 5'd0 &&
                      ((uses_rs1_d && rs1_d == rd_e) || (uses_rs2_d && rs2_d == rd_e));
    wire load_hit_m = valid_m && mem_re_m && rd_m != 5'd0 &&
                      ((uses_rs1_d && rs1_d == rd_m) || (uses_rs2_d && rs2_d == rd_m));
    assign stall_id = valid_d && (load_hit_e || load_hit_m);

    always @(posedge clk) begin
        if (rst) begin
            valid_e <= 1'b0;
        end else if (!stall_ex) begin
            valid_e   <= valid_d && !flush && !stall_id && !stopping && !halted;
            pc_e      <= pc_d;
            imm_e     <= imm_d;
            rs1_val_e <= rs1_val_d;
            rs2_val_e <= rs2_val_d;
            rd_e      <= rd_d;
            rs1_e     <= rs1_d;
            rs2_e     <= rs2_d;
            funct3_e  <= funct3_d;
            alu_op_e  <= alu_op_d;
            a_sel_e   <= a_sel_d;
            wb_sel_e  <= wb_sel_d;
            b_imm_e   <= b_imm_d;
            reg_we_e  <= reg_we_d;
            mem_re_e  <= mem_re_d;
            mem_we_e  <= mem_we_d;
            branch_e  <= branch_d;
            jal_e     <= jal_d;
            jalr_e    <= jalr_d;
            muldiv_e  <= muldiv_d;
            halt_e    <= halt_d;
            illegal_e <= illegal_d;
            csr_e     <= instr_d[31:20];
        end
    end

    // ================================================================= EX

    // forwarding: newest value wins (MEM1, then MEM2, then WB). A load in MEM1 or MEM2 has no
    // value yet; the load-use stall guarantees no consumer is in EX while it is there.
    reg         valid_m2, reg_we_m2;
    reg  [31:0] result_m2;
    reg  [4:0]  rd_m2;

    wire fwd_a_m  = valid_m && reg_we_m && rd_m != 5'd0 && rd_m == rs1_e;
    wire fwd_b_m  = valid_m && reg_we_m && rd_m != 5'd0 && rd_m == rs2_e;
    wire fwd_a_m2 = valid_m2 && reg_we_m2 && rd_m2 != 5'd0 && rd_m2 == rs1_e;
    wire fwd_b_m2 = valid_m2 && reg_we_m2 && rd_m2 != 5'd0 && rd_m2 == rs2_e;
    wire fwd_a_w  = wb_we && rd_w != 5'd0 && rd_w == rs1_e;
    wire fwd_b_w  = wb_we && rd_w != 5'd0 && rd_w == rs2_e;

    wire [31:0] rs1_e_val = fwd_a_m ? result_m : fwd_a_m2 ? result_m2 : fwd_a_w ? wb_data : rs1_val_e;
    wire [31:0] rs2_e_val = fwd_b_m ? result_m : fwd_b_m2 ? result_m2 : fwd_b_w ? wb_data : rs2_val_e;

    wire [31:0] alu_a = (a_sel_e == `A_PC) ? pc_e : (a_sel_e == `A_ZERO) ? 32'd0 : rs1_e_val;
    wire [31:0] alu_b = b_imm_e ? imm_e : rs2_e_val;
    wire [31:0] alu_y;

    bzbz_alu alu (.op(alu_op_e), .a(alu_a), .b(alu_b), .y(alu_y));

    wire [31:0] muldiv_y;
    wire        muldiv_stall;

    bzbz_muldiv muldiv (
        .clk(clk), .rst(rst), .valid(valid_e && muldiv_e), .op(funct3_e),
        .a(rs1_e_val), .b(rs2_e_val), .result(muldiv_y), .stall(muldiv_stall)
    );
    assign stall_ex = muldiv_stall;

    reg taken;
    always @(*) begin
        case (funct3_e)
            3'b000:  taken = rs1_e_val == rs2_e_val;
            3'b001:  taken = rs1_e_val != rs2_e_val;
            3'b100:  taken = $signed(rs1_e_val) <  $signed(rs2_e_val);
            3'b101:  taken = $signed(rs1_e_val) >= $signed(rs2_e_val);
            3'b110:  taken = rs1_e_val <  rs2_e_val;
            default: taken = rs1_e_val >= rs2_e_val;
        endcase
    end

    wire stop_e    = valid_e && (halt_e || illegal_e);
    wire jump_e    = valid_e && (jal_e || jalr_e || (branch_e && taken));
    assign flush       = (jump_e || stop_e) && !stall_ex;
    assign redirect_pc = jalr_e ? ((rs1_e_val + imm_e) & ~32'd1) : pc_e + imm_e;

    reg [31:0] csr_val;
    always @(*) begin
        case (csr_e)
            12'hC00, 12'hB00: csr_val = cycles[31:0];     // cycle / mcycle
            12'hC80, 12'hB80: csr_val = cycles[63:32];
            12'hC02, 12'hB02: csr_val = instret[31:0];    // instret / minstret
            12'hC82, 12'hB82: csr_val = instret[63:32];
            default:          csr_val = 32'd0;
        endcase
    end

    wire [31:0] result_e = muldiv_e              ? muldiv_y :
                           (wb_sel_e == `WB_PC4) ? pc_e + 32'd4 :
                           (wb_sel_e == `WB_CSR) ? csr_val : alu_y;

    always @(posedge clk) begin
        if (rst) begin
            valid_m <= 1'b0;
        end else begin
            valid_m   <= valid_e && !stall_ex;
            result_m  <= result_e;
            store_m   <= rs2_e_val;
            rd_m      <= rd_e;
            funct3_m  <= funct3_e;
            reg_we_m  <= reg_we_e;
            mem_re_m  <= mem_re_e;
            mem_we_m  <= mem_we_e;
            halt_m    <= halt_e;
            illegal_m <= illegal_e;
        end
    end

    always @(posedge clk) begin
        if (rst)
            stopping <= 1'b0;
        else if (stop_e && !stall_ex)
            stopping <= 1'b1;
    end

    // ================================================================= MEM1
    wire [1:0] byte_off = result_m[1:0];
    reg  [3:0] strb;
    always @(*) begin
        case (funct3_m[1:0])
            2'b00:   strb = 4'b0001 << byte_off;
            2'b01:   strb = 4'b0011 << byte_off;
            default: strb = 4'b1111;
        endcase
    end

    assign dmem_addr  = result_m;
    assign dmem_wdata = store_m << {byte_off, 3'b000};
    assign dmem_wstrb = (valid_m && mem_we_m) ? strb : 4'b0000;
    assign dmem_re    = valid_m && mem_re_m;

    // ================================================================= MEM1/MEM2
    reg         mem_re_m2, halt_m2, illegal_m2;
    reg  [2:0]  funct3_m2;
    reg  [1:0]  off_m2;

    always @(posedge clk) begin
        if (rst) begin
            valid_m2 <= 1'b0;
        end else begin
            valid_m2   <= valid_m;
            result_m2  <= result_m;
            rd_m2      <= rd_m;
            funct3_m2  <= funct3_m;
            off_m2     <= byte_off;
            reg_we_m2  <= reg_we_m;
            mem_re_m2  <= mem_re_m;
            halt_m2    <= halt_m;
            illegal_m2 <= illegal_m;
        end
    end

    // ================================================================= MEM2/WB
    reg         valid_w, reg_we_w, mem_re_w, halt_w, illegal_w;
    reg  [31:0] result_w, rdata_w;
    reg  [4:0]  rd_w_q;
    reg  [2:0]  funct3_w;
    reg  [1:0]  off_w;

    always @(posedge clk) begin
        if (rst) begin
            valid_w <= 1'b0;
        end else begin
            valid_w   <= valid_m2;
            result_w  <= result_m2;
            rdata_w   <= dmem_rdata;    // raw RAM word: nothing but a register after the RAM
            rd_w_q    <= rd_m2;
            funct3_w  <= funct3_m2;
            off_w     <= off_m2;
            reg_we_w  <= reg_we_m2;
            mem_re_w  <= mem_re_m2;
            halt_w    <= halt_m2;
            illegal_w <= illegal_m2;
        end
    end

    // ================================================================= WB
    wire [31:0] shifted_load = rdata_w >> {off_w, 3'b000};
    reg  [31:0] load_val;
    always @(*) begin
        case (funct3_w)
            3'b000:  load_val = {{24{shifted_load[7]}},  shifted_load[7:0]};    // LB
            3'b001:  load_val = {{16{shifted_load[15]}}, shifted_load[15:0]};   // LH
            3'b100:  load_val = {24'd0, shifted_load[7:0]};                     // LBU
            3'b101:  load_val = {16'd0, shifted_load[15:0]};                    // LHU
            default: load_val = rdata_w;                                        // LW
        endcase
    end

    assign rd_w    = rd_w_q;
    assign wb_data = mem_re_w ? load_val : result_w;
    assign wb_we   = valid_w && reg_we_w;

    always @(posedge clk) begin
        if (rst) begin
            halted  <= 1'b0;
            trap    <= 1'b0;
            cycles  <= 64'd0;
            instret <= 64'd0;
        end else begin
            if (!halted)
                cycles <= cycles + 64'd1;
            if (valid_w) begin
                instret <= instret + 64'd1;
                if (halt_w || illegal_w) halted <= 1'b1;
                if (illegal_w) trap <= 1'b1;
            end
        end
    end
endmodule

`default_nettype wire
