/*
** Hexagon instruction emitter.
** Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
** Released under the MIT license. See Copyright Notice in luajit.h
*/

/* -- Immediate bit-scatter helpers --------------------------------------- */

/* A4_ext constant extender. */
static LJ_AINLINE uint32_t hex_scat_ext(uint32_t u)
{
  return (((u >> 20) & 0xfffu) << 16) | ((u >> 6) & 0x3fffu);
}

/* A2_tfrsi s16. */
static LJ_AINLINE uint32_t hex_scat_s16_tfr(uint32_t u)
{
  return (((u >> 14) & 0x3u) << 22) | (((u >> 9) & 0x1fu) << 16) |
	 ((u & 0x1ffu) << 5);
}

/* A2_addi s16. */
static LJ_AINLINE uint32_t hex_scat_s16_add(uint32_t u)
{
  return (((u >> 9) & 0x7fu) << 21) | ((u & 0x1ffu) << 5);
}

/* s10 (cmpeqi, cmpgti, subri, andir, orir). */
static LJ_AINLINE uint32_t hex_scat_s10(uint32_t u)
{
  return (((u >> 9) & 0x1u) << 21) | ((u & 0x1ffu) << 5);
}

/* u5 shift immediate. */
static LJ_AINLINE uint32_t hex_scat_u5_shift(uint32_t u)
{
  return (u & 0x1fu) << 8;
}

/* J2_jump/J2_call offset scatter (word delta). */
static LJ_AINLINE uint32_t hex_scat_j22(int32_t d)
{
  uint32_t u = (uint32_t)d;
  return (((u >> 13) & 0x1ffu) << 16) | ((u & 0x1fffu) << 1);
}

/* J2_jumpt/J2_jumpf offset scatter (word delta) + predicate register. */
static LJ_AINLINE uint32_t hex_scat_j15(int32_t d, Reg pu)
{
  uint32_t u = (uint32_t)d;
  return (((u >> 13) & 0x3u) << 22) | (((u >> 8) & 0x1fu) << 16) |
	 (((u >> 7) & 0x1u) << 13) | ((u & 0x7fu) << 1) |
	 (((uint32_t)pu & 0x3u) << 8);
}

/* -- Emit basic instructions --------------------------------------------- */

/* Emit a single instruction as a 1-instruction packet. */
static LJ_AINLINE void emit_insn(ASMState *as, uint32_t insn)
{
  *--as->mcp = insn | HEXF_PARSE_END;
}

/* Emit Rd = op(Rs, Rt) */
static void emit_dst(ASMState *as, HEXIns ai, Reg rd, Reg rs, Reg rt)
{
  emit_insn(as, ai | HEXF_D(rd) | HEXF_S(rs) | HEXF_T(rt));
}

/* Emit Rd = op(Rs) */
static void emit_ds(ASMState *as, HEXIns ai, Reg rd, Reg rs)
{
  emit_insn(as, ai | HEXF_D(rd) | HEXF_S(rs));
}

/* Emit shift immediate: Rd = op(Rs, #u5). */
static void emit_shift_ri(ASMState *as, HEXIns ai, Reg rd, Reg rs, int32_t k)
{
  emit_insn(as, ai | HEXF_D(rd) | HEXF_S(rs) | hex_scat_u5_shift(k));
}

/* Emit s10-immediate operation: Rd = op(Rs, #s10) or Pd = cmp.xx(Rs, #s10).
** Used for AND_RI, OR_RI, SUBRI, and compare-immediate instructions. */
static void emit_s10_ri(ASMState *as, HEXIns ai, Reg rd, Reg rs, int32_t k)
{
  emit_insn(as, ai | HEXF_D(rd) | HEXF_S(rs) | hex_scat_s10((uint32_t)k));
}

/* -- Constant loading ---------------------------------------------------- */

/* Check if immediate fits in s16 range. */
static LJ_AINLINE int emit_isk16(int32_t i)
{
  return (i >= -32768 && i <= 32767);
}

/* Check if immediate fits in s10 range (for AND/OR/SUB/CMP immediate). */
static LJ_AINLINE int emit_isk10(int32_t i)
{
  return (i >= -512 && i <= 511);
}

/* Check if immediate fits in u9 range (for CMP_GTU immediate). */
static LJ_AINLINE int emit_isu9(int32_t i)
{
  return (i >= 0 && i <= 511);
}

/* Load a 32-bit constant into a GPR. Uses constant extender for large values. */
static void emit_loadi(ASMState *as, Reg rd, int32_t i)
{
  lua_assert(rset_test(as->freeset, rd) || rd == RID_TMP);
  if (emit_isk16(i)) {
    /* Rd = #s16 — fits in one instruction. */
    emit_insn(as, HEXI_TFR_RI | HEXF_D(rd) | hex_scat_s16_tfr((uint32_t)i));
  } else {
    /* Need constant extender for 32-bit value. */
    uint32_t u = (uint32_t)i;
    *--as->mcp = (HEXI_TFR_RI | HEXF_D(rd) | ((u & 0x3fu) << 5)) |
		 HEXF_PARSE_END;
    *--as->mcp = HEXI_EXT | hex_scat_ext(u) | HEXF_PARSE_MID;
  }
}

#define emit_loada(as, rd, addr)  emit_loadi(as, (rd), i32ptr((addr)))

/* Load FP constant (stored in memory) into GPR pair via two word loads.
** Hexagon has no dedicated FPR file; FP values reside in GPR pairs. */
/* -- Emit loads/stores --------------------------------------------------- */

/* Allow rematerialization of L from global state.
** BASE is NOT rematerializable: this ensures it is spilled (not just
** reloaded from jit_base) so side traces can reliably restore it from
** the parent's spill slot via asm_head_side. */
#define emit_canremat(ref)	((ref) < REF_BASE)

static Reg ra_allock(ASMState *as, intptr_t k, RegSet allow);

/* Check if instruction is a store (vs load). */
static LJ_AINLINE int hex_isstore(HEXIns ai)
{
  return (ai == HEXI_STW || ai == HEXI_STD || ai == HEXI_STB || ai == HEXI_STH);
}

/* Scatter immediate bits for load instructions. */
static LJ_AINLINE uint32_t hex_load_ofs(uint32_t imm11)
{
  return ((imm11 >> 9) << 25) | ((imm11 & 0x1ffu) << 5);
}

/* Scatter immediate bits for store instructions. */
static LJ_AINLINE uint32_t hex_store_ofs(uint32_t imm11)
{
  return ((imm11 >> 9) << 25) | (((imm11 >> 8) & 1u) << 13) | (imm11 & 0xffu);
}

/* Emit load/store with offset. */
static void emit_lso(ASMState *as, HEXIns ai, Reg rd, Reg rn, int32_t ofs)
{
  int is_store = hex_isstore(ai);
  uint32_t rfield = is_store ? HEXF_T(rd) : HEXF_D(rd);

  if (ai == HEXI_LDW || ai == HEXI_STW) {
    if (ofs >= -4096 && ofs <= 4092 && (ofs & 3) == 0) {
      uint32_t imm = ((uint32_t)(ofs >> 2)) & 0x7ffu;
      emit_insn(as, ai | rfield | HEXF_S(rn) |
		(is_store ? hex_store_ofs(imm) : hex_load_ofs(imm)));
      return;
    }
  } else if (ai == HEXI_LDD || ai == HEXI_STD) {
    if (ofs >= -8192 && ofs <= 8184 && (ofs & 7) == 0) {
      uint32_t imm = ((uint32_t)(ofs >> 3)) & 0x7ffu;
      emit_insn(as, ai | rfield | HEXF_S(rn) |
		(is_store ? hex_store_ofs(imm) : hex_load_ofs(imm)));
      return;
    }
  } else if (ai == HEXI_LDUB || ai == HEXI_LDB || ai == HEXI_STB) {
    if (ofs >= -1024 && ofs <= 1023) {
      uint32_t imm = ((uint32_t)ofs) & 0x7ffu;
      emit_insn(as, ai | rfield | HEXF_S(rn) |
		(is_store ? hex_store_ofs(imm) : hex_load_ofs(imm)));
      return;
    }
  } else if (ai == HEXI_LDUH || ai == HEXI_LDH || ai == HEXI_STH) {
    if (ofs >= -2048 && ofs <= 2046 && (ofs & 1) == 0) {
      uint32_t imm = ((uint32_t)(ofs >> 1)) & 0x7ffu;
      emit_insn(as, ai | rfield | HEXF_S(rn) |
		(is_store ? hex_store_ofs(imm) : hex_load_ofs(imm)));
      return;
    }
  }
  /* Use constant extender for out-of-range offsets. */
  {
    uint32_t u = (uint32_t)ofs;
    uint32_t lo6 = u & 0x3fu;
    uint32_t imm_enc = is_store ? (lo6) : (lo6 << 5);
    *--as->mcp = (ai | rfield | HEXF_S(rn) | imm_enc) | HEXF_PARSE_END;
    *--as->mcp = HEXI_EXT | hex_scat_ext(u) | HEXF_PARSE_MID;
  }
}

/* Get/set from constant pointer. */
/* Get/set global_State fields using RID_JGL (no register allocation needed). */
static void emit_lsglptr(ASMState *as, HEXIns ai, Reg r, int32_t ofs)
{
  emit_lso(as, ai, r, RID_JGL, ofs - 32768);
}

#define emit_getgl(as, r, field) \
  emit_lsglptr(as, HEXI_LDW, (r), \
	       (int32_t)offsetof(global_State, field))
#define emit_setgl(as, r, field) \
  emit_lsglptr(as, HEXI_STW, (r), \
	       (int32_t)offsetof(global_State, field))

/* Trace number is determined from pc of exit instruction. */
#define emit_setvmstate(as, i)		UNUSED(i)

/* -- Emit control-flow instructions -------------------------------------- */

/* Label for internal jumps. */
typedef MCode *MCLabel;

/* Return label pointing to current PC. */
#define emit_label(as)		((as)->mcp)

/* Emit unconditional branch. */
static void emit_branch(ASMState *as, MCode *target)
{
  MCode *p = --as->mcp;  /* Decrement first: p is the branch position. */
  ptrdiff_t delta = target - p;  /* Word offset from branch to target. */
  lua_assert(((delta + 0x00200000) >> 22) == 0);
  *p = (HEXI_J | hex_scat_j22((int32_t)delta)) | HEXF_PARSE_END;
}

#define emit_jmp(as, target)	emit_branch(as, (target))

/* Emit conditional branch: if (Pu) jump #target or if (!Pu) jump #target. */
static void emit_condbranch(ASMState *as, HEXIns ai, Reg pu, MCode *target)
{
  MCode *p = --as->mcp;  /* Decrement first: p is the branch position. */
  ptrdiff_t delta = target - p;  /* Word offset from branch to target. */
  lua_assert(((delta + 0x00004000) >> 15) == 0);
  *p = (ai | hex_scat_j15((int32_t)delta, pu)) | HEXF_PARSE_END;
}

/* Emit function call. */
static void emit_call(ASMState *as, void *target)
{
  MCode *p = --as->mcp;
  ptrdiff_t delta = ((char *)target - (char *)p);
  int32_t wdelta = (int32_t)(delta >> 2);  /* Convert to words. */
  if (((wdelta + 0x00200000) >> 22) == 0) {
    *p = (HEXI_CALL | hex_scat_j22(wdelta)) | HEXF_PARSE_END;
  } else {
    /* Target out of range: use indirect call via register. */
    Reg r = ra_allock(as, i32ptr(target), RSET_RANGE(RID_R6, RID_R15+1));
    *p = (HEXI_CALLR | HEXF_S(r)) | HEXF_PARSE_END;
  }
}

/* -- Emit generic operations --------------------------------------------- */

/* Generic move between two regs. */
static void emit_movrr(ASMState *as, IRIns *ir, Reg dst, Reg src)
{
  lua_assert(!irt_isnum(ir->t)); UNUSED(ir);
  emit_ds(as, HEXI_TFR_RR, dst, src);
}

/* Spill load: load register from spill slot. */
static void emit_spload(ASMState *as, IRIns *ir, Reg r, int32_t ofs)
{
  lua_assert(!irt_isnum(ir->t)); UNUSED(ir);
  emit_lso(as, HEXI_LDW, r, RID_SP, ofs);
}

/* Spill store: store register to spill slot. */
static void emit_spstore(ASMState *as, IRIns *ir, Reg r, int32_t ofs)
{
  lua_assert(!irt_isnum(ir->t)); UNUSED(ir);
  emit_lso(as, HEXI_STW, r, RID_SP, ofs);
}

/* Emit an arithmetic operation with a constant operand. */
static void emit_opk(ASMState *as, HEXIns ai, HEXIns aik, Reg dest, Reg src,
		     int32_t i, RegSet allow)
{
  if (aik && emit_isk16(i)) {
    emit_insn(as, aik | HEXF_D(dest) | HEXF_S(src) |
	      hex_scat_s16_add((uint32_t)i));
  } else {
    emit_dst(as, ai, dest, src, ra_allock(as, i, allow));
  }
}

/* Add offset to pointer. */
static void emit_addptr(ASMState *as, Reg r, int32_t ofs)
{
  if (ofs)
    emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, r, r, ofs,
	     rset_exclude(RSET_GPR, r));
}

#define emit_spsub(as, ofs)	emit_addptr(as, RID_SP, -(ofs))

/* Emit Rd = mux(Pu, #1, #0) — convert predicate to integer 0/1. */
static void emit_pred_to_reg(ASMState *as, Reg rd, Reg pu)
{
  uint32_t pu_idx = (uint32_t)(pu - RID_P0) & 0x3u;
  /* r0 = mux(p0, #1, #0) encodes as 0x7a00c020 (verified via llvm-mc). */
  emit_insn(as, 0x7a000020u | HEXF_D(rd) | (pu_idx << 23));
}

/* Compare and branch helpers. */
static void emit_cmp(ASMState *as, HEXIns ai, Reg pu, Reg rs, Reg rt)
{
  emit_insn(as, ai | HEXF_U(pu) | HEXF_S(rs) | HEXF_T(rt));
}

/* Emit compare-immediate instruction. */
static void emit_cmpi(ASMState *as, HEXIns ai, Reg pu, Reg rs, int32_t imm)
{
  int inrange = (ai == HEXI_CMP_GTU_RI) ? emit_isu9(imm) : emit_isk10(imm);
  if (inrange) {
    emit_insn(as, ai | HEXF_U(pu) | HEXF_S(rs) |
	      hex_scat_s10((uint32_t)imm));
  } else {
    /* Use constant extender for large immediate comparisons. */
    uint32_t u = (uint32_t)imm;
    *--as->mcp = (ai | HEXF_U(pu) | HEXF_S(rs) | ((u & 0x3fu) << 5)) |
		 HEXF_PARSE_END;
    *--as->mcp = HEXI_EXT | hex_scat_ext(u) | HEXF_PARSE_MID;
  }
}
