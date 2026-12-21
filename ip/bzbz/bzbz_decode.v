`timescale 1ns / 1ps
`default_nettype none
`include "bzbz_defs.vh"

// Turns one RV32IM instruction into the control signals the rest of the pipeline uses.
module bzbz_decode (
    input  wire [31:0] instr,

    output wire [4:0]  rd,
    output wire [4:0]  rs1,
    output wire [4:0]  rs2,
    output wire [2:0]  funct3,
    output reg  [31:0] imm,

    output reg  [3:0]  alu_op,
    output reg  [1:0]  a_sel,
    output reg         b_imm,       // second ALU operand is the immediate
    output reg  [1:0]  wb_sel,
    output reg         reg_we,
    output reg         mem_re,
    output reg         mem_we,
    output reg         branch,
    output reg         jal,
    output reg         jalr,
    output reg         muldiv,
    output reg         uses_rs1,
    output reg         uses_rs2,
    output reg         halt,        // ecall / ebreak
    output reg         csr,         // Zicsr instruction
    output reg         mret,
    output reg         illegal
);
    wire [6:0] opcode = instr[6:0];
    wire [6:0] funct7 = instr[31:25];

    assign rd     = instr[11:7];
    assign rs1    = instr[19:15];
    assign rs2    = instr[24:20];
    assign funct3 = instr[14:12];

    wire [31:0] imm_i = {{20{instr[31]}}, instr[31:20]};
    wire [31:0] imm_s = {{20{instr[31]}}, instr[31:25], instr[11:7]};
    wire [31:0] imm_b = {{19{instr[31]}}, instr[31], instr[7], instr[30:25], instr[11:8], 1'b0};
    wire [31:0] imm_u = {instr[31:12], 12'd0};
    wire [31:0] imm_j = {{11{instr[31]}}, instr[31], instr[19:12], instr[20], instr[30:21], 1'b0};

    reg csr_known;
    always @(*) begin
        case (instr[31:20])
            12'h300, 12'h301, 12'h304, 12'h305, 12'h340, 12'h341, 12'h342, 12'h343, 12'h344, 12'hF14,
            12'hC00, 12'hC80, 12'hC02, 12'hC82, 12'hB00, 12'hB80, 12'hB02, 12'hB82:
                     csr_known = 1'b1;
            default: csr_known = 1'b0;
        endcase
    end

    // funct3 -> ALU op for OP / OP-IMM (funct7[5] picks SUB and SRA)
    reg [3:0] arith_op;
    always @(*) begin
        case (funct3)
            3'b000: arith_op = `ALU_ADD;
            3'b001: arith_op = `ALU_SLL;
            3'b010: arith_op = `ALU_SLT;
            3'b011: arith_op = `ALU_SLTU;
            3'b100: arith_op = `ALU_XOR;
            3'b101: arith_op = funct7[5] ? `ALU_SRA : `ALU_SRL;
            3'b110: arith_op = `ALU_OR;
            default: arith_op = `ALU_AND;
        endcase
    end

    always @(*) begin
        imm      = imm_i;
        alu_op   = `ALU_ADD;
        a_sel    = `A_RS1;
        b_imm    = 1'b1;
        wb_sel   = `WB_ALU;
        reg_we   = 1'b0;
        mem_re   = 1'b0;
        mem_we   = 1'b0;
        branch   = 1'b0;
        jal      = 1'b0;
        jalr     = 1'b0;
        muldiv   = 1'b0;
        uses_rs1 = 1'b0;
        uses_rs2 = 1'b0;
        halt     = 1'b0;
        csr      = 1'b0;
        mret     = 1'b0;
        illegal  = 1'b0;

        case (opcode)
            `OPC_LUI: begin
                imm = imm_u; a_sel = `A_ZERO; reg_we = 1'b1;
            end
            `OPC_AUIPC: begin
                imm = imm_u; a_sel = `A_PC; reg_we = 1'b1;
            end
            `OPC_JAL: begin
                imm = imm_j; jal = 1'b1; wb_sel = `WB_PC4; reg_we = 1'b1;
            end
            `OPC_JALR: begin
                jalr = 1'b1; wb_sel = `WB_PC4; reg_we = 1'b1; uses_rs1 = 1'b1;
                illegal = (funct3 != 3'b000);
            end
            `OPC_BRANCH: begin
                imm = imm_b; branch = 1'b1; b_imm = 1'b0; uses_rs1 = 1'b1; uses_rs2 = 1'b1;
                illegal = (funct3 == 3'b010) || (funct3 == 3'b011);
            end
            `OPC_LOAD: begin
                mem_re = 1'b1; wb_sel = `WB_MEM; reg_we = 1'b1; uses_rs1 = 1'b1;
                illegal = (funct3 == 3'b011) || (funct3 == 3'b110) || (funct3 == 3'b111);
            end
            `OPC_STORE: begin
                imm = imm_s; mem_we = 1'b1; uses_rs1 = 1'b1; uses_rs2 = 1'b1;
                illegal = (funct3 > 3'b010);
            end
            `OPC_OPIMM: begin
                alu_op = arith_op; reg_we = 1'b1; uses_rs1 = 1'b1;
                // shifts: only SRAI may set funct7[5], the rest of funct7 must be clear
                if (funct3 == 3'b001) illegal = (funct7 != 7'd0);
                if (funct3 == 3'b101) illegal = (funct7 != 7'd0) && (funct7 != 7'b0100000);
            end
            `OPC_OP: begin
                b_imm = 1'b0; reg_we = 1'b1; uses_rs1 = 1'b1; uses_rs2 = 1'b1;
                if (funct7 == 7'b0000001) begin
                    muldiv = 1'b1;
                end else begin
                    alu_op = arith_op;
                    illegal = !(funct7 == 7'd0 ||
                                (funct7 == 7'b0100000 && (funct3 == 3'b000 || funct3 == 3'b101)));
                    if (funct3 == 3'b000 && funct7[5]) alu_op = `ALU_SUB;
                end
            end
            `OPC_FENCE: begin
                // single hart, in-order memory: fence has nothing to wait for
            end
            `OPC_SYSTEM: begin
                if (funct3 == 3'b000) begin
                    halt = (instr[31:7] == 25'd0) || (instr[31:7] == 25'h2000);  // ecall / ebreak
                    mret = (instr[31:7] == 25'h604000);
                    // wfi (0x10500073) waits for nothing: a nop is a legal implementation
                    illegal = !halt && !mret && (instr[31:7] != 25'h20A000);
                end else begin
                    wb_sel = `WB_CSR; reg_we = 1'b1; csr = 1'b1; uses_rs1 = !funct3[2];
                    // csrrs/csrrc with rs1 = x0 (or a zero immediate) only read, so they may
                    // touch the read-only CSRs (address bits 11:10 = 11); everything else writes
                    illegal = (funct3 == 3'b100) || !csr_known ||
                              ((funct3[1:0] == 2'b01 || rs1 != 5'd0) && instr[31:30] == 2'b11);
                end
            end
            default: illegal = 1'b1;
        endcase

        if (illegal) begin
            reg_we = 1'b0; mem_re = 1'b0; mem_we = 1'b0;
            branch = 1'b0; jal = 1'b0; jalr = 1'b0; muldiv = 1'b0; csr = 1'b0;
        end
    end
endmodule

`default_nettype wire
