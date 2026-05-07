/*
** Definitions for Hexagon CPUs.
** Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
** Released under the MIT license. See Copyright Notice in luajit.h
*/

#ifndef _LJ_TARGET_HEXAGON_H
#define _LJ_TARGET_HEXAGON_H

/* -- Registers IDs ------------------------------------------------------- */

#define GPRDEF(_) \
  _(R0) _(R1) _(R2) _(R3) _(R4) _(R5) _(R6) _(R7) \
  _(R8) _(R9) _(R10) _(R11) _(R12) _(R13) _(R14) _(R15) \
  _(R16) _(R17) _(R18) _(R19) _(R20) _(R21) _(R22) _(R23) \
  _(R24) _(R25) _(R26) _(R27) _(R28) _(SP) _(FP) _(LR)
/* Hexagon has no dedicated FPR file. FP values use GPR/register pairs. */
#define FPRDEF(_)
#define VRIDDEF(_)

#define RIDENUM(name)	RID_##name,

enum {
  GPRDEF(RIDENUM)		/* General-purpose registers (GPRs). */
  FPRDEF(RIDENUM)		/* Floating-point registers (FPRs). */
  RID_MAX,
  RID_TMP = RID_R28,

  /* Predicate registers (not part of GPR/FPR allocation). */
  RID_P0 = RID_MAX,
  RID_P1,
  RID_P2,
  RID_P3,

  /* Calling conventions. */
  RID_RET = RID_R0,
  RID_RETHI = RID_R1,
  RID_RETLO = RID_R0,
  RID_FPRET = RID_R0,		/* Softfp: FP results in R1:R0. */
  RID_CFUNCADDR = RID_R6,

  /* These definitions must match with the *.dasc file(s): */
  RID_BASE = RID_R16,		/* Interpreter BASE. */
  RID_LPC = RID_R18,		/* Interpreter PC (bytecode PC). */
  RID_DISPATCH = RID_R19,	/* Interpreter DISPATCH table. */
  RID_LREG = RID_R20,		/* Interpreter lua_State. */
  RID_JGL = RID_FP,		/* On-trace: global_State + 32768 (repurposes FP). */

  /* Register ranges [min, max) and number of registers. */
  RID_MIN_GPR = RID_R0,
  RID_MAX_GPR = RID_LR+1,
  RID_MIN_FPR = RID_MAX_GPR,
  RID_MAX_FPR = RID_MIN_FPR,	/* No FPRs. */
  RID_NUM_GPR = RID_MAX_GPR - RID_MIN_GPR,
  RID_NUM_FPR = RID_MAX_FPR - RID_MIN_FPR
};

#define RID_NUM_KREF		RID_NUM_GPR
#define RID_MIN_KREF		RID_R0

/* -- Register sets ------------------------------------------------------- */

/* Make use of all registers, except SP, JGL/FP, LR, and TMP.
** RID_JGL == RID_FP so only 4 registers are fixed: R28, R29, R30, R31. */
#define RSET_FIXED \
  (RID2RSET(RID_TMP)|RID2RSET(RID_SP)|RID2RSET(RID_JGL)|RID2RSET(RID_LR))
#define RSET_GPR	(0xFFFFFFFFu & ~RSET_FIXED)
#define RSET_FPR	0
#define RSET_ALL	(RSET_GPR|RSET_FPR)
#define RSET_INIT	RSET_ALL

/* Even register sets for register pairs (64-bit values). */
#define RSET_GPREVEN \
  (RID2RSET(RID_R0)|RID2RSET(RID_R2)|RID2RSET(RID_R4)|RID2RSET(RID_R6)|\
   RID2RSET(RID_R8)|RID2RSET(RID_R10)|RID2RSET(RID_R12)|RID2RSET(RID_R14)|\
   RID2RSET(RID_R16)|RID2RSET(RID_R18)|RID2RSET(RID_R20)|RID2RSET(RID_R22)|\
   RID2RSET(RID_R24)|RID2RSET(RID_R26))
#define RSET_GPRODD \
  (RID2RSET(RID_R1)|RID2RSET(RID_R3)|RID2RSET(RID_R5)|RID2RSET(RID_R7)|\
   RID2RSET(RID_R9)|RID2RSET(RID_R11)|RID2RSET(RID_R13)|RID2RSET(RID_R15)|\
   RID2RSET(RID_R17)|RID2RSET(RID_R19)|RID2RSET(RID_R21)|RID2RSET(RID_R23)|\
   RID2RSET(RID_R25)|RID2RSET(RID_R27))

/* Hexagon ABI: R0-R5 caller-saved args, R6-R15 caller-saved scratch,
** R16-R27 callee-saved, R28 caller-saved, R29=SP, R30=FP, R31=LR.
** R28 is RSET_FIXED (RID_TMP), so exclude from SCRATCH to avoid eviction. */
#define RSET_SCRATCH_GPR \
  RSET_RANGE(RID_R0, RID_R15+1)
#define RSET_SCRATCH_FPR	0
#define RSET_SCRATCH	(RSET_SCRATCH_GPR|RSET_SCRATCH_FPR)
#define REGARG_FIRSTGPR		RID_R0
#define REGARG_LASTGPR		RID_R5
#define REGARG_NUMGPR		6
#define REGARG_FIRSTFPR		0
#define REGARG_LASTFPR		0
#define REGARG_NUMFPR		0

/* -- Spill slots --------------------------------------------------------- */

/* Spill slots are 32 bit wide. An even/odd pair is used for 64-bit values.
**
** SPS_FIXED: Available fixed spill slots in interpreter frame.
** This definition must match with the *.dasc file(s).
**
** SPS_FIRST: First spill slot for general use. Reserve min. two 32 bit slots.
*/
#define SPS_FIXED	2
#define SPS_FIRST	2

#define SPOFS_TMP	0

#define sps_scale(slot)		(4 * (int32_t)(slot))
#define sps_align(slot)		(((slot) - SPS_FIXED + 1) & ~1)

/* -- Exit state ---------------------------------------------------------- */

/* This definition must match with the *.dasc file(s). */
typedef struct {
  int32_t gpr[RID_NUM_GPR];	/* General-purpose registers. */
  int32_t spill[256];		/* Spill slots. */
} ExitState;

/* Highest exit + 1 indicates stack check. */
#define EXITSTATE_CHECKEXIT	1

/* Shared exit stub at end of each trace (no per-group exit stubs). */

/* Return the address of a per-trace exit stub. */
static LJ_AINLINE uint32_t *exitstub_trace_addr_(uint32_t *p)
{
  while (*p == 0x7f00c000u) p++;  /* Skip NOP padding (HEXI_NOP|HEXF_PARSE_END). */
  return p;
}
/* Avoid dependence on lj_jit.h if only including lj_target.h. */
#define exitstub_trace_addr(T, exitno) \
  exitstub_trace_addr_((MCode *)((char *)(T)->mcode + (T)->szmcode))

/* -- Instructions -------------------------------------------------------- */

/* Hexagon packet parse bits [15:14].
** See https://docs.qualcomm.com/doc/80-N2040-60/ section 10.2. */
#define HEXF_PARSE_END		0x0000c000u
#define HEXF_PARSE_MID		0x00004000u
#define HEXF_PARSE_DUPLEX	0x00000000u

/* Instruction field helpers. */
#define HEXF_D(r)		((r) << 0)
#define HEXF_S(r)		((r) << 16)
#define HEXF_T(r)		((r) << 8)
#define HEXF_U(r)		(((uint32_t)(r) - RID_P0) & 0x3u)

typedef enum HEXIns {
  /* -- ALU instructions -------------------------------------------------- */

  HEXI_TFR_RI = 0x78000000u,	/* A2_tfrsi */
  HEXI_TFR_RR = 0x70600000u,	/* A2_tfr */

  HEXI_ADD_RR = 0xf3000000u,	/* A2_add */
  HEXI_ADD_RI = 0xb0000000u,	/* A2_addi */
  HEXI_SUB_RR = 0xf3200000u,	/* A2_sub (reversed source order) */
  HEXI_SUBRI = 0x76400000u,	/* A2_subri */

  HEXI_AND_RR = 0xf1000000u,	/* A2_and */
  HEXI_OR_RR = 0xf1200000u,	/* A2_or */
  HEXI_XOR_RR = 0xf1600000u,	/* A2_xor */
  HEXI_AND_RI = 0x76000000u,	/* A2_andir */
  HEXI_OR_RI = 0x76800000u,	/* A2_orir */

  HEXI_NEG = 0x76400000u,	/* A2_subri with #0 */

  HEXI_ASL_RR = 0xc6400080u,	/* S2_asl_r_r */
  HEXI_LSR_RR = 0xc6400040u,	/* S2_lsr_r_r */
  HEXI_ASR_RR = 0xc6400000u,	/* S2_asr_r_r */
  HEXI_ASL_RI = 0x8c000040u,	/* S2_asl_i_r */
  HEXI_LSR_RI = 0x8c000020u,	/* S2_lsr_i_r */
  HEXI_ASR_RI = 0x8c000000u,	/* S2_asr_i_r */

  HEXI_MPYI_RR = 0xed000000u,	/* M2_mpyi */
  HEXI_MPY_RR64 = 0xe5000000u,	/* M2_dpmpyss_s0 */

  /* -- Compare instructions ---------------------------------------------- */

  HEXI_CMP_EQ_RR = 0xf2000000u,	/* C2_cmpeq */
  HEXI_CMP_GT_RR = 0xf2400000u,	/* C2_cmpgt */
  HEXI_CMP_GTU_RR = 0xf2600000u,	/* C2_cmpgtu */
  HEXI_CMP_EQ_RI = 0x75000000u,	/* C2_cmpeqi */
  HEXI_CMP_GT_RI = 0x75400000u,	/* C2_cmpgti */
  HEXI_CMP_GTU_RI = 0x75800000u,	/* C2_cmpgtui */

  /* -- Load instructions ------------------------------------------------- */

  HEXI_LDW = 0x91800000u,	/* L2_loadri_io */
  HEXI_LDD = 0x91c00000u,	/* L2_loadrd_io */
  HEXI_LDB = 0x91000000u,	/* L2_loadrb_io */
  HEXI_LDUB = 0x91200000u,	/* L2_loadrub_io */
  HEXI_LDH = 0x91400000u,	/* L2_loadrh_io */
  HEXI_LDUH = 0x91600000u,	/* L2_loadruh_io */

  /* -- Store instructions ------------------------------------------------ */

  HEXI_STW = 0xa1800000u,	/* S2_storeri_io */
  HEXI_STD = 0xa1c00000u,	/* S2_storerd_io */
  HEXI_STB = 0xa1000000u,	/* S2_storerb_io */
  HEXI_STH = 0xa1400000u,	/* S2_storerh_io */

  /* -- Branch instructions ----------------------------------------------- */

  HEXI_J = 0x58000000u,	/* J2_jump */
  HEXI_CALL = 0x5a000000u,	/* J2_call */
  HEXI_JR = 0x52800000u,	/* J2_jumpr */
  HEXI_CALLR = 0x50a00000u,	/* J2_callr */

  HEXI_JT = 0x5c000000u,	/* J2_jumpt */
  HEXI_JF = 0x5c200000u,	/* J2_jumpf */

  /* -- Constant extender ------------------------------------------------- */

  HEXI_EXT = 0x00000000u,	/* A4_ext */

  /* -- System/misc ------------------------------------------------------- */

  HEXI_NOP = 0x7f000000u,	/* A2_nop */

  HEXI_SWIZ = 0x8c8000e0u,	/* A2_swiz */

#if LJ_ARCH_VERSION >= 68
  /* -- Scalar FP instructions (v68+) ------------------------------------- */

  HEXI_SFADD = 0xeb000000u,	/* F2_sfadd */
  HEXI_SFSUB = 0xeb000020u,	/* F2_sfsub */
  HEXI_SFMPY = 0xeb400000u,	/* F2_sfmpy */

  HEXI_DFADD = 0xe8000060u,	/* F2_dfadd */
  HEXI_DFSUB = 0xe8800060u,	/* F2_dfsub */
  HEXI_DFMPYLL = 0xe8a00060u,	/* F2_dfmpyll */

  HEXI_SFCMP_GE = 0xc7e00000u,	/* F2_sfcmpge */
  HEXI_SFCMP_EQ = 0xc7e00060u,	/* F2_sfcmpeq */
  HEXI_SFCMP_GT = 0xc7e00080u,	/* F2_sfcmpgt */
  HEXI_DFCMP_EQ = 0xd2e00000u,	/* F2_dfcmpeq */
  HEXI_DFCMP_GT = 0xd2e00020u,	/* F2_dfcmpgt */
  HEXI_DFCMP_GE = 0xd2e00040u,	/* F2_dfcmpge */

  HEXI_CONVERT_SF2DF = 0x84800000u,	/* F2_conv_sf2df */
  HEXI_CONVERT_DF2SF = 0x88000020u,	/* F2_conv_df2sf */
  HEXI_CONVERT_W2SF = 0x8b400000u,	/* F2_conv_w2sf */
  HEXI_CONVERT_W2DF = 0x84800040u,	/* F2_conv_w2df */
  HEXI_CONVERT_SF2W = 0x8b800000u,	/* F2_conv_sf2w_chop */
  HEXI_CONVERT_DF2W = 0x88800020u,	/* F2_conv_df2w_chop */
#endif

} HEXIns;

#endif
