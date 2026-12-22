`timescale 1ns / 1ps
`default_nettype none
`include "bzbz_defs.vh"

// BZBZ: in-order, 6-stage RV32IM pipeline  (IF -> ID -> EX -> MEM1 -> MEM2 -> WB)
//
//  * full forwarding from MEM1, MEM2 and WB into EX; a load followed by a use costs two bubbles
//  * MEM2 only registers the RAM output: load alignment happens in WB, off the RAM's clock-to-out
//  * branches and jumps resolve in EX (predict not-taken, 2-cycle penalty when taken)
//  * multiply is single cycle, divide stalls EX for 32 cycles
//  * machine-mode traps, taken precisely in EX: illegal instruction, ecall, ebreak, misaligned
//    load / store / jump target, timer and external interrupts; Zicsr and mret
//  * with mtvec = 0 (no handler installed) a trap stops the core instead: ecall / ebreak halt it,
//    anything else halts it with trap = 1. The test programs end that way.
//
// imem has a fixed one-cycle read latency (synchronous block RAM): address in t, instruction in t+1.
// dmem is a pipelined Wishbone-style port with one request outstanding:
//   MEM1 drives dmem_stb with the address/strobes; the request is taken when stb && !dmem_stall.
//   The slave answers with dmem_ack (and dmem_rdata for a read) one or more cycles later.
//   Until the request is taken and answered the whole pipeline holds still (ce = 0). A slave that
//   never stalls and acks in the next cycle (block RAM) costs nothing extra.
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
    output wire        dmem_stb,
    input  wire        dmem_stall,
    input  wire        dmem_ack,
    input  wire [31:0] dmem_rdata,

    input  wire        irq_timer,     // mtime >= mtimecmp; both irq inputs must be synchronous to clk
    input  wire        irq_external,

    output reg         halted,
    output reg         trap,          // stopped on a trap with no handler installed
    output reg  [63:0] cycles,
    output reg  [63:0] instret
`ifdef RISCV_FORMAL
    ,
    `RVFI_OUTPUTS
`endif
);
    // ---------------------------------------------------------------- hazard wiring
    wire stall_ex;        // divider busy: freeze IF/ID/EX
    wire stall_id;        // load-use: freeze IF/ID, bubble into EX (twice per load)
    wire flush;           // taken branch / jump / stop in EX: squash IF and ID
    wire [31:0] redirect_pc;
    reg  stopping;        // ecall or trap is on its way to WB; fetch nothing new

    wire ce;              // whole pipeline advances (data bus not waiting)
    wire freeze_front = stall_ex | stall_id | stopping | halted | !ce;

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
        end else if (ce && flush) begin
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
    wire        uses_rs1_d, uses_rs2_d, halt_d, csr_d, mret_d, illegal_d;

    bzbz_decode decode (
        .instr(instr_d), .rd(rd_d), .rs1(rs1_d), .rs2(rs2_d), .funct3(funct3_d), .imm(imm_d),
        .alu_op(alu_op_d), .a_sel(a_sel_d), .b_imm(b_imm_d), .wb_sel(wb_sel_d), .reg_we(reg_we_d),
        .mem_re(mem_re_d), .mem_we(mem_we_d), .branch(branch_d), .jal(jal_d), .jalr(jalr_d),
        .muldiv(muldiv_d), .uses_rs1(uses_rs1_d), .uses_rs2(uses_rs2_d), .halt(halt_d), .csr(csr_d), .mret(mret_d),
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
    reg         halt_e, csr_op_e, mret_e, illegal_e, uses_rs1_e, uses_rs2_e;
    reg  [31:0] instr_e;
    wire [11:0] csr_e = instr_e[31:20];

    wire [31:0] rs1_e_val, rs2_e_val;     // forwarded EX operands (driven in EX below)
    // EX/MEM1 registers, declared here because the load-use check below reads them
    reg         valid_m, reg_we_m, mem_re_m, mem_we_m, halt_m, illegal_m, xret_m;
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
        end else if (ce && !stall_ex) begin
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
            csr_op_e  <= csr_d;
            uses_rs1_e <= uses_rs1_d;
            uses_rs2_e <= uses_rs2_d;
            mret_e    <= mret_d;
            instr_e   <= instr_d;
        end else if (ce) begin
            // held in EX by the divider: keep the operands current, because the instructions they
            // were forwarded from retire meanwhile and the forwarding paths go away
            rs1_val_e <= rs1_e_val;
            rs2_val_e <= rs2_e_val;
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

    assign rs1_e_val = fwd_a_m ? result_m : fwd_a_m2 ? result_m2 : fwd_a_w ? wb_data : rs1_val_e;
    assign rs2_e_val = fwd_b_m ? result_m : fwd_b_m2 ? result_m2 : fwd_b_w ? wb_data : rs2_val_e;

    wire [31:0] alu_a = (a_sel_e == `A_PC) ? pc_e : (a_sel_e == `A_ZERO) ? 32'd0 : rs1_e_val;
    wire [31:0] alu_b = b_imm_e ? imm_e : rs2_e_val;
    wire [31:0] alu_y;

    bzbz_alu alu (.op(alu_op_e), .a(alu_a), .b(alu_b), .y(alu_y));

    wire [31:0] muldiv_y;
    wire        muldiv_stall;

    bzbz_muldiv muldiv (
        .clk(clk), .rst(rst), .ce(ce), .valid(valid_e && muldiv_e), .op(funct3_e),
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

    wire jump_e   = valid_e && (jal_e || jalr_e || (branch_e && taken));
    wire [31:0] jump_pc = jalr_e ? ((rs1_e_val + imm_e) & ~32'd1) : pc_e + imm_e;

    // ---------------------------------------------------------------- machine-mode CSRs
    reg         m_ie, m_pie, m_tie, m_eie;     // mstatus.MIE/MPIE, mie.MTIE/MEIE
    reg  [31:2] m_tvec, m_epc;
    reg  [31:0] m_scratch, m_cause, m_tval;
    wire        handler = m_tvec != 30'd0;

    reg [31:0] csr_val;
    always @(*) begin
        case (csr_e)
            12'h300:          csr_val = {19'd0, 2'b11, 3'd0, m_pie, 3'd0, m_ie, 3'd0};  // MPP = M
            12'h301:          csr_val = 32'h4000_1100;                                  // misa: RV32IM
            12'h304:          csr_val = {20'd0, m_eie, 3'd0, m_tie, 7'd0};
            12'h305:          csr_val = {m_tvec, 2'b00};                                // direct mode
            12'h340:          csr_val = m_scratch;
            12'h341:          csr_val = {m_epc, 2'b00};
            12'h342:          csr_val = m_cause;
            12'h343:          csr_val = m_tval;
            12'h344:          csr_val = {20'd0, irq_external, 3'd0, irq_timer, 7'd0};
            12'hC00, 12'hB00: csr_val = cycles[31:0];     // cycle / mcycle
            12'hC80, 12'hB80: csr_val = cycles[63:32];
            12'hC02, 12'hB02: csr_val = instret[31:0];    // instret / minstret
            12'hC82, 12'hB82: csr_val = instret[63:32];
            default:          csr_val = 32'd0;            // mhartid; unknown CSRs are illegal in decode
        endcase
    end

    wire [31:0] csr_src = funct3_e[2] ? {27'd0, rs1_e} : rs1_e_val;
    wire        csr_we  = valid_e && csr_op_e && (funct3_e[1:0] == 2'b01 || rs1_e != 5'd0);
    reg  [31:0] csr_new;
    always @(*) begin
        case (funct3_e[1:0])
            2'b01:   csr_new = csr_src;
            2'b10:   csr_new = csr_val | csr_src;
            default: csr_new = csr_val & ~csr_src;
        endcase
    end

    // ---------------------------------------------------------------- traps
    wire half_e   = funct3_e[1:0] == 2'b01;
    wire word_e   = funct3_e[1:0] == 2'b10;
    wire misalign = (half_e && alu_y[0]) || (word_e && alu_y[1:0] != 2'b00);
    wire bad_jump = jump_e && jump_pc[1];
    wire ecall_e  = halt_e && !instr_e[20];
    wire exc_e    = valid_e && (illegal_e || halt_e || ((mem_re_e || mem_we_e) && misalign) || bad_jump);
    reg  [31:0] exc_cause, exc_tval;
    always @(*) begin
        if (illegal_e)    begin exc_cause = 32'd2;  exc_tval = instr_e; end
        else if (ecall_e) begin exc_cause = 32'd11; exc_tval = 32'd0;   end
        else if (halt_e)  begin exc_cause = 32'd3;  exc_tval = 32'd0;   end
        else if (mem_re_e && misalign) begin exc_cause = 32'd4; exc_tval = alu_y; end
        else if (mem_we_e && misalign) begin exc_cause = 32'd6; exc_tval = alu_y; end
        else              begin exc_cause = 32'd0;  exc_tval = jump_pc; end
    end

    // Interrupts are taken on the instruction in EX, which then does not execute. Not while it
    // is a multiply/divide: the divider has already started on it.
    wire irq_ext  = m_eie && irq_external;
    wire irq_tmr  = m_tie && irq_timer;
    wire irq_e    = valid_e && handler && m_ie && (irq_ext || irq_tmr) && !muldiv_e;
    wire trap_e   = (irq_e || (exc_e && handler)) && !stall_ex;
    wire stop_e   = exc_e && !handler;
    wire mret_go  = valid_e && mret_e && !trap_e;

    assign flush       = (jump_e || stop_e || trap_e || mret_go) && !stall_ex;
    assign redirect_pc = trap_e ? {m_tvec, 2'b00} : mret_go ? {m_epc, 2'b00} : jump_pc;

    always @(posedge clk) begin
        if (rst) begin
            m_ie  <= 1'b0;
            m_pie <= 1'b0;
            m_tie <= 1'b0;
            m_eie <= 1'b0;
            m_tvec    <= 30'd0;
            m_epc     <= 30'd0;
            m_scratch <= 32'd0;
            m_cause   <= 32'd0;
            m_tval    <= 32'd0;
        end else if (!ce) begin
            // the pipeline is waiting for the data bus: nothing in EX happens yet
        end else if (trap_e) begin
            m_epc   <= pc_e[31:2];
            m_cause <= irq_e ? (irq_ext ? 32'h8000_000B : 32'h8000_0007) : exc_cause;
            m_tval  <= irq_e ? 32'd0 : exc_tval;
            m_pie   <= m_ie;
            m_ie    <= 1'b0;
        end else if (mret_go && !stall_ex) begin
            m_ie  <= m_pie;
            m_pie <= 1'b1;
        end else if (csr_we && !stall_ex) begin
            case (csr_e)
                12'h300: begin m_ie <= csr_new[3]; m_pie <= csr_new[7]; end
                12'h304: begin m_tie <= csr_new[7]; m_eie <= csr_new[11]; end
                12'h305: m_tvec    <= csr_new[31:2];
                12'h340: m_scratch <= csr_new;
                12'h341: m_epc     <= csr_new[31:2];
                12'h342: m_cause   <= csr_new;
                12'h343: m_tval    <= csr_new;
                // shortcut: mcycle/minstret writes are ignored, upgrade when software needs to preset them
                default: ;
            endcase
        end
    end

    wire [31:0] result_e = muldiv_e              ? muldiv_y :
                           (wb_sel_e == `WB_PC4) ? pc_e + 32'd4 :
                           (wb_sel_e == `WB_CSR) ? csr_val : alu_y;

    always @(posedge clk) begin
        if (rst) begin
            valid_m <= 1'b0;
        end else if (ce) begin
            // an exception taken to the handler still travels to WB, with no effects, so it is
            // reported as a retired trapping instruction; an interrupted instruction is dropped
            valid_m   <= valid_e && !stall_ex && !irq_e;
            result_m  <= result_e;
            store_m   <= rs2_e_val;
            rd_m      <= rd_e;
            funct3_m  <= funct3_e;
            reg_we_m  <= reg_we_e && !exc_e;          // a stopping instruction has no effects
            mem_re_m  <= mem_re_e && !exc_e;
            mem_we_m  <= mem_we_e && !exc_e;
            halt_m    <= halt_e && !handler;
            illegal_m <= exc_e && !halt_e && !handler;
            xret_m    <= exc_e && handler;
        end
    end

    always @(posedge clk) begin
        if (rst)
            stopping <= 1'b0;
        else if (ce && stop_e && !stall_ex)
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

    // ---------------------------------------------------------------- data bus handshake
    wire        mem_req_m = valid_m && (mem_re_m || mem_we_m);
    reg         m2_wait;                       // MEM2 holds a taken request with no ack yet
    reg  [31:0] rdata_hold;                    // an ack that came while the pipeline was held
    wire        resp_wait = m2_wait && !dmem_ack;
    assign dmem_stb   = mem_req_m && !resp_wait;
    assign ce         = !resp_wait && !(mem_req_m && dmem_stall);
    wire [31:0] m2_rdata = (m2_wait && dmem_ack) ? dmem_rdata : rdata_hold;

    always @(posedge clk) begin
        if (dmem_ack) rdata_hold <= dmem_rdata;
        if (rst)            m2_wait <= 1'b0;
        else if (ce)        m2_wait <= mem_req_m;   // with ce high, a request in MEM1 was taken
        else if (dmem_ack)  m2_wait <= 1'b0;
    end

    assign dmem_addr  = result_m;
    assign dmem_wdata = store_m << {byte_off, 3'b000};
    assign dmem_wstrb = (dmem_stb && mem_we_m) ? strb : 4'b0000;
    assign dmem_re    = dmem_stb && mem_re_m;

    // ================================================================= MEM1/MEM2
    reg         mem_re_m2, halt_m2, illegal_m2, xret_m2;
    reg  [2:0]  funct3_m2;
    reg  [1:0]  off_m2;

    always @(posedge clk) begin
        if (rst) begin
            valid_m2 <= 1'b0;
        end else if (ce) begin
            valid_m2   <= valid_m;
            result_m2  <= result_m;
            rd_m2      <= rd_m;
            funct3_m2  <= funct3_m;
            off_m2     <= byte_off;
            reg_we_m2  <= reg_we_m;
            mem_re_m2  <= mem_re_m;
            halt_m2    <= halt_m;
            illegal_m2 <= illegal_m;
            xret_m2    <= xret_m;
        end
    end

    // ================================================================= MEM2/WB
    reg         valid_w, reg_we_w, mem_re_w, halt_w, illegal_w, xret_w;
    reg  [31:0] result_w, rdata_w;
    reg  [4:0]  rd_w_q;
    reg  [2:0]  funct3_w;
    reg  [1:0]  off_w;

    always @(posedge clk) begin
        if (rst) begin
            valid_w <= 1'b0;
        end else if (ce) begin
            valid_w   <= valid_m2;
            result_w  <= result_m2;
            rdata_w   <= m2_rdata;      // raw bus word: nothing but a register after the slave
            rd_w_q    <= rd_m2;
            funct3_w  <= funct3_m2;
            off_w     <= off_m2;
            reg_we_w  <= reg_we_m2;
            mem_re_w  <= mem_re_m2;
            halt_w    <= halt_m2;
            illegal_w <= illegal_m2;
            xret_w    <= xret_m2;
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
            if (ce && valid_w) begin
                if (!xret_w) instret <= instret + 64'd1;   // a trapping instruction does not retire
                if (halt_w || illegal_w) halted <= 1'b1;
                if (illegal_w) trap <= 1'b1;
            end
        end
    end

`ifdef RISCV_FORMAL
    // ================================================================= RVFI (riscv-formal)
    // EX-stage facts ride along the pipeline next to the instruction and come out at WB.
    reg  intr_next;      // the next instruction to enter EX is the first of a trap handler
    reg  intr_e;
    always @(posedge clk) begin
        if (rst)
            intr_next <= 1'b0;
        else if (ce && trap_e)
            intr_next <= 1'b1;
        else if (ce && !stall_ex && valid_d && !flush && !stall_id && !stopping && !halted)
            intr_next <= 1'b0;
        if (ce && !stall_ex) intr_e <= intr_next && !trap_e;
    end

    wire [31:0] pc_next_e = (exc_e && handler) ? {m_tvec, 2'b00} :
                            mret_go            ? {m_epc, 2'b00}  :
                            (jump_e && !bad_jump) ? jump_pc : pc_e + 32'd4;

    reg [31:0] f_insn_m, f_pc_m, f_pcn_m, f_rs1v_m, f_rs2v_m;
    reg [4:0]  f_rs1_m, f_rs2_m;
    reg        f_intr_m;
    reg [31:0] f_insn_m2, f_pc_m2, f_pcn_m2, f_rs1v_m2, f_rs2v_m2, f_maddr_m2, f_mwdata_m2;
    reg [4:0]  f_rs1_m2, f_rs2_m2;
    reg [3:0]  f_rmask_m2, f_wmask_m2;
    reg        f_intr_m2;
    reg [31:0] f_insn_w, f_pc_w, f_pcn_w, f_rs1v_w, f_rs2v_w, f_maddr_w, f_mwdata_w;
    reg [4:0]  f_rs1_w, f_rs2_w;
    reg [3:0]  f_rmask_w, f_wmask_w;
    reg        f_intr_w;

    wire [3:0] rmask_m = (valid_m && mem_re_m) ? strb : 4'd0;

    always @(posedge clk) if (ce) begin
        f_insn_m <= instr_e;    f_pc_m <= pc_e;     f_pcn_m <= pc_next_e;  f_intr_m <= intr_e;
        f_rs1_m  <= uses_rs1_e ? rs1_e : 5'd0;      f_rs1v_m <= uses_rs1_e ? rs1_e_val : 32'd0;
        f_rs2_m  <= uses_rs2_e ? rs2_e : 5'd0;      f_rs2v_m <= uses_rs2_e ? rs2_e_val : 32'd0;

        f_insn_m2 <= f_insn_m;  f_pc_m2 <= f_pc_m;  f_pcn_m2 <= f_pcn_m;   f_intr_m2 <= f_intr_m;
        f_rs1_m2  <= f_rs1_m;   f_rs1v_m2 <= f_rs1v_m;  f_rs2_m2 <= f_rs2_m;  f_rs2v_m2 <= f_rs2v_m;
        f_maddr_m2 <= {dmem_addr[31:2], 2'b00};
        f_rmask_m2 <= rmask_m;  f_wmask_m2 <= (valid_m && mem_we_m) ? strb : 4'd0;  f_mwdata_m2 <= dmem_wdata;

        f_insn_w <= f_insn_m2;  f_pc_w <= f_pc_m2;  f_pcn_w <= f_pcn_m2;   f_intr_w <= f_intr_m2;
        f_rs1_w  <= f_rs1_m2;   f_rs1v_w <= f_rs1v_m2;  f_rs2_w <= f_rs2_m2;  f_rs2v_w <= f_rs2v_m2;
        f_maddr_w <= f_maddr_m2; f_rmask_w <= f_rmask_m2; f_wmask_w <= f_wmask_m2; f_mwdata_w <= f_mwdata_m2;
    end

    reg  q_valid;
    reg  [63:0] q_order;
    reg  [31:0] q_insn;
    reg  q_trap;
    reg  q_halt;
    reg  q_intr;
    reg  [1:0] q_mode;
    reg  [1:0] q_ixl;
    reg  [4:0] q_rs1_addr;
    reg  [4:0] q_rs2_addr;
    reg  [31:0] q_rs1_rdata;
    reg  [31:0] q_rs2_rdata;
    reg  [4:0] q_rd_addr;
    reg  [31:0] q_rd_wdata;
    reg  [31:0] q_pc_rdata;
    reg  [31:0] q_pc_wdata;
    reg  [31:0] q_mem_addr;
    reg  [3:0] q_mem_rmask;
    reg  [3:0] q_mem_wmask;
    reg  [31:0] q_mem_rdata;
    reg  [31:0] q_mem_wdata;
    wire rd_valid = wb_we && rd_w != 5'd0;
    always @(posedge clk) begin
        if (rst) begin
            q_valid <= 1'b0;
            q_order <= 64'd0;
        end else begin
            q_valid <= ce && valid_w && !halted;
            if (q_valid) q_order <= q_order + 64'd1;
        end
        q_insn      <= f_insn_w;
        q_trap      <= xret_w || halt_w || illegal_w;
        q_halt      <= halt_w || illegal_w;
        q_intr      <= f_intr_w;
        q_mode      <= 2'd3;
        q_ixl       <= 2'd1;
        q_rs1_addr  <= f_rs1_w;
        q_rs2_addr  <= f_rs2_w;
        q_rs1_rdata <= f_rs1v_w;
        q_rs2_rdata <= f_rs2v_w;
        q_rd_addr   <= rd_valid ? rd_w : 5'd0;
        q_rd_wdata  <= rd_valid ? wb_data : 32'd0;
        q_pc_rdata  <= f_pc_w;
        q_pc_wdata  <= f_pcn_w;
        q_mem_addr  <= f_maddr_w;
        q_mem_rmask <= f_rmask_w;
        q_mem_wmask <= f_wmask_w;
        q_mem_rdata <= rdata_w;
        q_mem_wdata <= f_mwdata_w;
    end
    assign rvfi_valid = q_valid;
    assign rvfi_order = q_order;
    assign rvfi_insn = q_insn;
    assign rvfi_trap = q_trap;
    assign rvfi_halt = q_halt;
    assign rvfi_intr = q_intr;
    assign rvfi_mode = q_mode;
    assign rvfi_ixl = q_ixl;
    assign rvfi_rs1_addr = q_rs1_addr;
    assign rvfi_rs2_addr = q_rs2_addr;
    assign rvfi_rs1_rdata = q_rs1_rdata;
    assign rvfi_rs2_rdata = q_rs2_rdata;
    assign rvfi_rd_addr = q_rd_addr;
    assign rvfi_rd_wdata = q_rd_wdata;
    assign rvfi_pc_rdata = q_pc_rdata;
    assign rvfi_pc_wdata = q_pc_wdata;
    assign rvfi_mem_addr = q_mem_addr;
    assign rvfi_mem_rmask = q_mem_rmask;
    assign rvfi_mem_wmask = q_mem_wmask;
    assign rvfi_mem_rdata = q_mem_rdata;
    assign rvfi_mem_wdata = q_mem_wdata;
`endif
endmodule

`default_nettype wire
