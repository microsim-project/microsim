// Hazard3 as the RP2350 configures it, with the debug module and its
// clock gating tied off, for hazard3-trace.
//
// The parameters are those of RP2350 datasheet f6dffdf503a8, table 387. The
// hardwired PMP regions 8 to 10 take their addresses and configuration from
// the reset values in tables 408 and 411 to 413.
//
// Besides the two AHB ports it brings out what the tracer needs from inside
// the core: whether stage X holds an instruction and its PC, when one
// leaves X, whether stage M stalls or an exception enters its trap from
// there, and the register file.
`default_nettype none

module top (
	input  wire         clk,
	input  wire         rst_n,

	output wire [31:0]  i_haddr,
	output wire [1:0]   i_htrans,
	output wire [2:0]   i_hsize,
	input  wire         i_hready,
	input  wire         i_hresp,
	input  wire [31:0]  i_hrdata,

	output wire [31:0]  d_haddr,
	output wire         d_hwrite,
	output wire [1:0]   d_htrans,
	output wire [2:0]   d_hsize,
	output wire         d_hexcl,
	input  wire         d_hready,
	input  wire         d_hresp,
	input  wire         d_hexokay,
	output wire [31:0]  d_hwdata,
	input  wire [31:0]  d_hrdata,

	input  wire [51:0]  irq,
	input  wire         soft_irq,
	input  wire         timer_irq,

	output wire         in_x,
	output wire         finish,
	output wire         m_stall,
	output wire         excepting,
	output wire         uop_failed,
	output wire [31:0]  pc,
	output wire [1023:0] regs
);

localparam NUM_IRQS = 52;
localparam PMP_REGIONS = 11;

wire pwrup_req;
reg  pwrup_ack;
wire unblock_out;

// Power-up requests are granted on the next cycle.
always @ (posedge clk or negedge rst_n) begin
	if (!rst_n) begin
		pwrup_ack <= 1'b1;
	end else begin
		pwrup_ack <= pwrup_req;
	end
end

hazard3_cpu_2port #(
	.RESET_VECTOR        (32'h00000000),
	.MTVEC_INIT          (32'h00007ffc),
	.EXTENSION_A         (1),
	.EXTENSION_C         (1),
	.EXTENSION_M         (1),
	.EXTENSION_ZBA       (1),
	.EXTENSION_ZBB       (1),
	.EXTENSION_ZBC       (0),
	.EXTENSION_ZBS       (1),
	.EXTENSION_ZBKB      (1),
	.EXTENSION_ZCB       (1),
	.EXTENSION_ZCMP      (1),
	.EXTENSION_ZIFENCEI  (1),
	.EXTENSION_XH3BEXTM  (1),
	.EXTENSION_XH3IRQ    (1),
	.EXTENSION_XH3PMPM   (1),
	.EXTENSION_XH3POWER  (1),
	.CSR_M_MANDATORY     (1),
	.CSR_M_TRAP          (1),
	.CSR_COUNTER         (1),
	.U_MODE              (1),
	.PMP_REGIONS         (PMP_REGIONS),
	.PMP_GRAIN           (3),
	.PMP_HARDWIRED       (11'h700),
	.PMP_HARDWIRED_ADDR  ({32'h35ffffff, 32'h13ffffff, 32'h01ffffff, {8{32'h0}}}),
	.PMP_HARDWIRED_CFG   ({8'h1f, 8'h1f, 8'h1f, {8{8'h00}}}),
	.DEBUG_SUPPORT       (1),
	.BREAKPOINT_TRIGGERS (4),
	.NUM_IRQS            (NUM_IRQS),
	.IRQ_PRIORITY_BITS   (4),
	.IRQ_INPUT_BYPASS    ({NUM_IRQS{1'b1}}),
	.MVENDORID_VAL       (32'h00000493),
	.MIMPID_VAL          (32'h86fc4e3f),
	.MHARTID_VAL         (32'h0),
	.MCONFIGPTR_VAL      (32'h0),
	.REDUCED_BYPASS      (0),
	.MULDIV_UNROLL       (2),
	.MUL_FAST            (1),
	.MUL_FASTER          (1),
	.MULH_FAST           (1),
	.FAST_BRANCHCMP      (1),
	.RESET_REGFILE       (1),
	.BRANCH_PREDICTOR    (1),
	.MTVEC_WMASK         (32'hfffffffd)
) cpu (
	.clk                        (clk),
	.clk_always_on              (clk),
	.rst_n                      (rst_n),
	.pwrup_req                  (pwrup_req),
	.pwrup_ack                  (pwrup_ack),
	.clk_en                     (),
	.unblock_out                (unblock_out),
	.unblock_in                 (unblock_out),

	.i_haddr                    (i_haddr),
	.i_hwrite                   (),
	.i_htrans                   (i_htrans),
	.i_hsize                    (i_hsize),
	.i_hburst                   (),
	.i_hprot                    (),
	.i_hmastlock                (),
	.i_hmaster                  (),
	.i_hready                   (i_hready),
	.i_hresp                    (i_hresp),
	.i_hwdata                   (),
	.i_hrdata                   (i_hrdata),

	.d_haddr                    (d_haddr),
	.d_hexcl                    (d_hexcl),
	.d_hwrite                   (d_hwrite),
	.d_htrans                   (d_htrans),
	.d_hsize                    (d_hsize),
	.d_hburst                   (),
	.d_hprot                    (),
	.d_hmastlock                (),
	.d_hmaster                  (),
	.d_hready                   (d_hready),
	.d_hresp                    (d_hresp),
	.d_hexokay                  (d_hexokay),
	.d_hwdata                   (d_hwdata),
	.d_hrdata                   (d_hrdata),

	.dbg_req_halt               (1'b0),
	.dbg_req_halt_on_reset      (1'b0),
	.dbg_req_resume             (1'b0),
	.dbg_halted                 (),
	.dbg_running                (),
	.dbg_data0_rdata            (32'h0),
	.dbg_data0_wdata            (),
	.dbg_data0_wen              (),
	.dbg_instr_data             (32'h0),
	.dbg_instr_data_vld         (1'b0),
	.dbg_instr_data_rdy         (),
	.dbg_instr_caught_exception (),
	.dbg_instr_caught_ebreak    (),
	.dbg_sbus_addr              (32'h0),
	.dbg_sbus_write             (1'b0),
	.dbg_sbus_size              (2'h0),
	.dbg_sbus_vld               (1'b0),
	.dbg_sbus_rdy               (),
	.dbg_sbus_err               (),
	.dbg_sbus_wdata             (32'h0),
	.dbg_sbus_rdata             (),

	.irq                        (irq),
	.soft_irq                   (soft_irq),
	.timer_irq                  (timer_irq)
);

// Stage 2, X, holds an instruction, which no trap entry squashes.
assign in_x = !cpu.core.d_starved && !cpu.core.m_trap_enter_soon;

// An instruction leaves X, as it retires or raises an exception: its last
// micro-op consumes it, or an earlier one of Zcmp raises an exception, which
// passes to M as hazard3_core.v's pipe register lets it. One that a trap
// entry from M squashes is not consumed, though df_cir_use says so:
// hazard3_core.v turns it into a bubble on m_trap_enter_soon.
wire excepts = cpu.core.x_except != 4'hf && !cpu.core.x_stall && !cpu.core.m_stall &&
	!cpu.core.d_starved;
assign finish = (|cpu.core.df_cir_use || excepts) && !cpu.core.m_trap_enter_soon;
// The PC of the instruction in X. Zcmp's cm.popret and cm.popretz jump
// before their last micro-op, which sees the target here.
assign pc = cpu.core.d_pc;
assign m_stall = cpu.core.m_stall;
// An exception's trap enters from M, and squashes the instruction in X. After
// a bus error that one has been there since the cycle before.
assign excepting = cpu.core.m_trap_enter_soon && !cpu.core.m_trap_is_irq;
// The trap of a Zcmp instruction's load or store that failed on the bus
// enters. The instruction never leaves X with a use of its halfwords.
assign uop_failed = cpu.core.m_trap_enter_vld && cpu.core.m_trap_enter_rdy &&
	!cpu.core.m_trap_is_irq && cpu.core.xm_no_pc_increment &&
	cpu.core.m_dphase_in_flight;

genvar i;
generate
for (i = 0; i < 32; i = i + 1) begin: regfile
	assign regs[32 * i +: 32] = cpu.core.regs.real_dualport_reset.mem[i];
end
endgenerate

endmodule
