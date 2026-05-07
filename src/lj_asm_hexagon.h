/*
** Hexagon IR assembler (SSA IR -> machine code).
** Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
** Released under the MIT license. See Copyright Notice in luajit.h
*/

/* -- Register allocator extensions --------------------------------------- */

/* Allocate a scratch register pair (even-odd pair for 64-bit values). */
static Reg ra_scratchpair(ASMState *as, RegSet allow)
{
  RegSet pick1 = as->freeset & allow;
  RegSet pick2 = pick1 & (pick1 >> 1) & RSET_GPREVEN;
  Reg r;
  if (pick2) {
    r = rset_picktop(pick2);
  } else {
    RegSet pick = pick1 & (allow >> 1) & RSET_GPREVEN;
    if (pick) {
      r = rset_picktop(pick);
      ra_restore(as, regcost_ref(as->cost[r+1]));
    } else {
      pick = pick1 & (allow << 1) & RSET_GPRODD;
      if (pick) {
        r = ra_restore(as, regcost_ref(as->cost[rset_picktop(pick)-1]));
      } else {
        r = ra_evict(as, allow & (allow >> 1) & RSET_GPREVEN);
        ra_restore(as, regcost_ref(as->cost[r+1]));
      }
    }
  }
  lua_assert(rset_test(RSET_GPREVEN, r));
  ra_modified(as, r);
  ra_modified(as, r+1);
  RA_DBGX((as, "scratchpair    $r $r", r, r+1));
  return r;
}

/* -- Guard handling ------------------------------------------------------ */

/* Setup exit stub after the end of each trace (shared stub).
**
** Execution order (guard branches here after loading exit# into TMP):
**   1. Save exit number to stack
**   2. Load trace number into TMP
**   3. Jump to vm_exit_handler
**
** Emitted backward (code grows downward, highest address first).
*/
static void asm_exitstub_setup(ASMState *as)
{
  MCode *mxp = as->mctop;
  MCode *target = (MCode *)(void *)lj_vm_exit_handler;

  /* 3. Jump to vm_exit_handler (last executed, first emitted). */
  {
    MCode *jpos = mxp - 1;  /* Position where J will be placed. */
    ptrdiff_t delta = target - jpos;
    if (((delta + 0x00200000) >> 22) == 0) {
      *--mxp = (HEXI_J | hex_scat_j22((int32_t)delta)) | HEXF_PARSE_END;
    } else {
      /* Out of range: use indirect jump via LR (a fixed reg, not used by
      ** the register allocator, so clobbering it won't corrupt ExitState). */
      uint32_t u = (uint32_t)(uintptr_t)target;
      *--mxp = (HEXI_JR | HEXF_S(RID_LR)) | HEXF_PARSE_END;
      *--mxp = (HEXI_TFR_RI | HEXF_D(RID_LR) |
		((u & 0x3fu) << 5)) | HEXF_PARSE_END;
      *--mxp = HEXI_EXT | hex_scat_ext(u) | HEXF_PARSE_MID;
    }
  }

  /* 2. Load trace number into TMP (r28 = #traceno). */
  {
    uint32_t tn = as->T->traceno;
    if (emit_isk16((int32_t)tn)) {
      *--mxp = (HEXI_TFR_RI | HEXF_D(RID_TMP) |
		hex_scat_s16_tfr(tn)) | HEXF_PARSE_END;
    } else {
      *--mxp = (HEXI_TFR_RI | HEXF_D(RID_TMP) |
		((tn & 0x3fu) << 5)) | HEXF_PARSE_END;
      *--mxp = HEXI_EXT | hex_scat_ext(tn) | HEXF_PARSE_MID;
    }
  }

  /* 1. Store exit number (already in TMP from guard) to stack slot 0. */
  *--mxp = (HEXI_STW | HEXF_T(RID_TMP) | HEXF_S(RID_SP)) | HEXF_PARSE_END;

  as->mctop = mxp;
}

/* Address of shared exit stub (at mctop). */
#define asm_exitstub_addr(as)	((as)->mctop)

/* Emit guard: load exit number into TMP and conditional branch to exit stub.
** cc=0: exit when predicate is false (JF). cc=1: exit when predicate is true (JT).
*/
static void asm_guardcc(ASMState *as, int cc)
{
  MCode *target = asm_exitstub_addr(as);
  MCode *p = as->mcp;
  if (LJ_UNLIKELY(p == as->invmcp)) {
    as->invmcp = NULL;
    as->loopinv = 1;
    /* Inverted loop branch: write inverted conditional branch at the
    ** placeholder position p. If loop condition holds, branch to loop head
    ** (target patched later by asm_loop_fixup). Otherwise fall through to
    ** the tail area which links to exit_interp or the next trace.
    ** Offset is 0 as placeholder, patched by asm_loop_fixup.
    */
    *p = (uint32_t)(cc ? HEXI_JF : HEXI_JT) |
	 hex_scat_j15(0, RID_P0) | HEXF_PARSE_END;
    /* Emit exit number load below p (always executes, harmless if not exiting). */
    emit_loadi(as, RID_TMP, as->snapno);
    return;
  }
  /* Normal guard: load exit number, then conditional branch. */
  emit_condbranch(as, cc ? HEXI_JT : HEXI_JF, RID_P0, target);
  emit_loadi(as, RID_TMP, as->snapno);
}

/* -- Operand fusion ------------------------------------------------------ */

/* Limit linear search to this distance. Avoids O(n^2) behavior. */
#define CONFLICT_SEARCH_LIM	31

/* Check if there's no conflicting instruction between curins and ref. */
static int noconflict(ASMState *as, IRRef ref, IROp conflict)
{
  IRIns *ir = as->ir;
  IRRef i = as->curins;
  if (i > ref + CONFLICT_SEARCH_LIM)
    return 0;  /* Give up, ref is too far away. */
  while (--i > ref)
    if (ir[i].o == conflict)
      return 0;  /* Conflict found. */
  return 1;  /* Ok, no conflict. */
}

/* Fuse the array base of colocated arrays. */
static int32_t asm_fuseabase(ASMState *as, IRRef ref)
{
  IRIns *ir = IR(ref);
  if (ir->o == IR_TNEW && ir->op1 <= LJ_MAX_COLOSIZE &&
      !neverfuse(as) && noconflict(as, ref, IR_NEWREF))
    return (int32_t)sizeof(GCtab);
  return 0;
}

/* Fuse array/hash/upvalue reference into register+offset operand. */
static Reg asm_fuseahuref(ASMState *as, IRRef ref, int32_t *ofsp, RegSet allow,
			  int lim)
{
  IRIns *ir = IR(ref);
  if (ra_noreg(ir->r)) {
    if (ir->o == IR_AREF) {
      if (mayfuse(as, ref)) {
	if (irref_isk(ir->op2)) {
	  IRRef tab = IR(ir->op1)->op1;
	  int32_t ofs = asm_fuseabase(as, tab);
	  IRRef refa = ofs ? tab : ir->op1;
	  ofs += 8*IR(ir->op2)->i;
	  if (ofs > -lim && ofs < lim) {
	    *ofsp = ofs;
	    return ra_alloc1(as, refa, allow);
	  }
	}
      }
    } else if (ir->o == IR_HREFK) {
      if (mayfuse(as, ref)) {
	int32_t ofs = (int32_t)(IR(ir->op2)->op2 * sizeof(Node));
	if (ofs < lim) {
	  *ofsp = ofs;
	  return ra_alloc1(as, ir->op1, allow);
	}
      }
    } else if (ir->o == IR_UREFC) {
      if (irref_isk(ir->op1)) {
	GCfunc *fn = ir_kfunc(IR(ir->op1));
	int32_t ofs = i32ptr(&gcref(fn->l.uvptr[(ir->op2 >> 8)])->uv.tv);
	*ofsp = (ofs & 255);
	return ra_allock(as, (ofs & ~255), allow);
      }
    }
  }
  *ofsp = 0;
  return ra_alloc1(as, ref, allow);
}

/* Fuse XLOAD/XSTORE reference into load/store operand. */
static void asm_fusexref(ASMState *as, HEXIns ai, Reg rd, IRRef ref,
			 RegSet allow, int32_t ofs)
{
  IRIns *ir = IR(ref);
  Reg base;
  if (ra_noreg(ir->r) && canfuse(as, ir)) {
    int32_t lim = 4096;
    if (ir->o == IR_ADD) {
      int32_t ofs2;
      if (irref_isk(ir->op2) &&
	  (ofs2 = ofs + IR(ir->op2)->i) > -lim && ofs2 < lim) {
	ofs = ofs2;
	ref = ir->op1;
      }
    } else if (ir->o == IR_STRREF) {
      lua_assert(ofs == 0);
      ofs = (int32_t)sizeof(GCstr);
      if (irref_isk(ir->op2)) {
	ofs += IR(ir->op2)->i;
	ref = ir->op1;
      } else if (irref_isk(ir->op1)) {
	ofs += IR(ir->op1)->i;
	ref = ir->op2;
      } else {
	/* Can't fuse variable offset; compute address in scratch reg.
	** Must not use rd as address temp for stores (rd holds store data). */
	Reg rn = ra_alloc1(as, ir->op1, allow);
	Reg rm = ra_alloc1(as, ir->op2, rset_exclude(allow, rn));
	Reg addr = ra_scratch(as, rset_exclude(rset_exclude(allow, rn), rm));
	emit_lso(as, ai, rd, addr, ofs);
	emit_dst(as, HEXI_ADD_RR, addr, rn, rm);
	return;
      }
      if (ofs <= -lim || ofs >= lim) {
	Reg rn = ra_alloc1(as, ref, allow);
	Reg rm = ra_allock(as, ofs, rset_exclude(allow, rn));
	Reg addr = ra_scratch(as, rset_exclude(rset_exclude(allow, rn), rm));
	emit_lso(as, ai, rd, addr, 0);
	emit_dst(as, HEXI_ADD_RR, addr, rn, rm);
	return;
      }
    }
  }
  base = ra_alloc1(as, ref, allow);
  emit_lso(as, ai, rd, base, ofs);
}

/* -- Calls --------------------------------------------------------------- */

/* Generate a call to a C function. */
static void asm_gencall(ASMState *as, const CCallInfo *ci, IRRef *args)
{
  uint32_t n, nargs = CCI_NARGS(ci);
  int32_t ofs = 0;
  Reg gpr = REGARG_FIRSTGPR;
  if ((void *)ci->func)
    emit_call(as, (void *)ci->func);
  for (n = 0; n < nargs; n++) {  /* Setup args. */
    IRRef ref = args[n];
    if (ref) {
      IRIns *ir = IR(ref);
      if (irt_isnum(ir->t)) {
	/* Softfp: pass FP values in GPR pairs. */
	gpr = (gpr+1) & ~1u;  /* Align to even register pair. */
	if (gpr+1 <= REGARG_LASTGPR) {
	  lua_assert(rset_test(as->freeset, gpr+1));
	  ra_leftov(as, gpr, ref);
	  ra_leftov(as, gpr+1, (ir+1)->op1);
	  gpr += 2;
	} else {
	  Reg r = ra_alloc1(as, ref, RSET_GPR);
	  emit_lso(as, HEXI_STW, r, RID_SP, ofs);
	  r = ra_alloc1(as, (ir+1)->op1, RSET_GPR);
	  emit_lso(as, HEXI_STW, r, RID_SP, ofs+4);
	  ofs += 8;
	}
      } else {
	if (gpr <= REGARG_LASTGPR) {
	  lua_assert(rset_test(as->freeset, gpr));
	  ra_leftov(as, gpr, ref);
	  gpr++;
	} else {
	  Reg r = ra_alloc1(as, ref, RSET_GPR);
	  emit_lso(as, HEXI_STW, r, RID_SP, ofs);
	  ofs += 4;
	}
      }
    } else {
      if (gpr <= REGARG_LASTGPR)
	gpr++;
      else
	ofs += 4;
    }
  }
}

/* Setup result reg/sp for call. Evict scratch regs. */
static void asm_setupresult(ASMState *as, IRIns *ir, const CCallInfo *ci)
{
  RegSet drop = RSET_SCRATCH;
  int hiop = ((ir+1)->o == IR_HIOP && !irt_isnil((ir+1)->t));
  if (ra_hasreg(ir->r))
    rset_clear(drop, ir->r);  /* Dest reg handled below. */
  if (hiop && ra_hasreg((ir+1)->r))
    rset_clear(drop, (ir+1)->r);
  ra_evictset(as, drop);  /* Evictions must be performed first. */
  if (ra_used(ir)) {
    lua_assert(!irt_ispri(ir->t));
    if (hiop) {
      ra_destpair(as, ir);
    } else {
      ra_destreg(as, ir, RID_RET);
    }
  }
  UNUSED(ci);
}

static void asm_call(ASMState *as, IRIns *ir)
{
  IRRef args[CCI_NARGS_MAX];
  const CCallInfo *ci = &lj_ir_callinfo[ir->op2];
  asm_collectargs(as, ir, ci, args);
  asm_setupresult(as, ir, ci);
  asm_gencall(as, ci, args);
}

static void asm_callid(ASMState *as, IRIns *ir, IRCallID id)
{
  const CCallInfo *ci = &lj_ir_callinfo[id];
  IRRef args[2];
  args[0] = ir->op1;
  args[1] = ir->op2;
  asm_setupresult(as, ir, ci);
  asm_gencall(as, ci, args);
}

/* -- Memory references --------------------------------------------------- */

/* Get pointer to TValue. */
static void asm_tvptr(ASMState *as, Reg dest, IRRef ref)
{
  IRIns *ir = IR(ref);
  if (irt_isnum(ir->t)) {
    if (irref_isk(ref)) {
      /* Use the number constant itself as a TValue. */
      ra_allockreg(as, i32ptr(ir_knum(ir)), dest);
    } else {
      /* SOFTFP: unsplit FP op should not happen. */
      lua_assert(0);
    }
  } else {
    /* Otherwise use g->tmptv to hold the TValue. */
    RegSet allow = rset_exclude(RSET_GPR, dest);
    Reg type;
    int32_t tmpofs = (int32_t)(offsetof(global_State, tmptv) - 32768);
    emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, dest, RID_JGL, tmpofs,
	     rset_exclude(RSET_GPR, dest));
    if (!irt_ispri(ir->t)) {
      Reg src = ra_alloc1(as, ref, allow);
      emit_setgl(as, src, tmptv.gcr);
    }
    if ((ir+1)->o == IR_HIOP)
      type = ra_alloc1(as, ref+1, allow);
    else
      type = ra_allock(as, irt_toitype(ir->t), allow);
    emit_setgl(as, type, tmptv.it);
  }
}

static void asm_tostr(ASMState *as, IRIns *ir)
{
  IRRef args[2];
  args[0] = ASMREF_L;
  as->gcsteps++;
  if (irt_isnum(IR(ir->op1)->t) || (ir+1)->o == IR_HIOP) {
    const CCallInfo *ci = &lj_ir_callinfo[IRCALL_lj_str_fromnum];
    args[1] = ASMREF_TMP1;  /* const lua_Number * */
    asm_setupresult(as, ir, ci);  /* GCstr * */
    asm_gencall(as, ci, args);
    asm_tvptr(as, ra_releasetmp(as, ASMREF_TMP1), ir->op1);
  } else {
    const CCallInfo *ci = &lj_ir_callinfo[IRCALL_lj_str_fromint];
    args[1] = ir->op1;  /* int32_t k */
    asm_setupresult(as, ir, ci);  /* GCstr * */
    asm_gencall(as, ci, args);
  }
}

static void asm_newref(ASMState *as, IRIns *ir)
{
  if (ir->r != RID_SINK) {
    const CCallInfo *ci = &lj_ir_callinfo[IRCALL_lj_tab_newkey];
    IRRef args[3];
    args[0] = ASMREF_L;     /* lua_State *L */
    args[1] = ir->op1;      /* GCtab *t     */
    args[2] = ASMREF_TMP1;  /* cTValue *key */
    asm_setupresult(as, ir, ci);  /* TValue * */
    asm_gencall(as, ci, args);
    asm_tvptr(as, ra_releasetmp(as, ASMREF_TMP1), ir->op2);
  }
}

/* -- Memory references --------------------------------------------------- */

static void asm_aref(ASMState *as, IRIns *ir)
{
  Reg dest = ra_dest(as, ir, RSET_GPR);
  Reg idx, base;
  if (irref_isk(ir->op2)) {
    IRRef tab = IR(ir->op1)->op1;
    int32_t ofs = asm_fuseabase(as, tab);
    IRRef refa = ofs ? tab : ir->op1;
    ofs += 8*IR(ir->op2)->i;
    base = ra_alloc1(as, refa, RSET_GPR);
    emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, dest, base, ofs,
	     rset_exclude(RSET_GPR, base));
  } else {
    base = ra_alloc1(as, ir->op1, RSET_GPR);
    idx = ra_alloc1(as, ir->op2, rset_exclude(RSET_GPR, base));
    emit_dst(as, HEXI_ADD_RR, dest, base, RID_TMP);
    emit_dst(as, HEXI_ASL_RR, RID_TMP, idx, RID_TMP);
    emit_loadi(as, RID_TMP, 3);
  }
}

static void asm_href(ASMState *as, IRIns *ir, IROp merge)
{
  RegSet allow = RSET_GPR;
  int destused = ra_used(ir);
  Reg dest = ra_dest(as, ir, allow);
  Reg tab = ra_alloc1(as, ir->op1, rset_clear(allow, dest));
  Reg key = RID_NONE, tmp1 = RID_TMP, tmp2;
  Reg tisnum = RID_NONE;
  IRRef refkey = ir->op2;
  IRIns *irkey = IR(refkey);
  int isk = irref_isk(refkey);
  IRType1 kt = irkey->t;
  int keynumhi = 0;  /* True if key is a SOFTFP number (has HIOP). */
  uint32_t khash;
  MCLabel l_end, l_loop, l_next;
  int32_t kofs = (int32_t)offsetof(Node, key);

  rset_clear(allow, tab);
  tmp1 = ra_scratch(as, allow);
  rset_clear(allow, tmp1);
  tmp2 = ra_scratch(as, allow);
  rset_clear(allow, tmp2);

  if (!isk) {
    key = ra_alloc1(as, refkey, allow);
    rset_clear(allow, key);
    if (!irt_ispri(kt)) {
      if (irkey[1].o == IR_HIOP) {
	keynumhi = 1;  /* SOFTFP number key: tisnum = hi word of double. */
	if (ra_hasreg((irkey+1)->r)) {
	  tisnum = (irkey+1)->r;
	  ra_noweak(as, tisnum);
	} else {
	  tisnum = ra_allocref(as, refkey+1, allow);
	}
      } else {
	tisnum = ra_allock(as, (int32_t)irt_toitype(kt), allow);
      }
      rset_clear(allow, tisnum);
    }
  }

  /* Key not found in chain: jump to exit (if merged) or fallback. */
  l_end = emit_label(as);
  as->invmcp = NULL;
  if (merge == IR_NE)
    asm_guardcc(as, 1);  /* P0 = (dest==NULL), exit when true (key not found). */
  else if (destused)
    emit_loada(as, dest, niltvg(J2G(as->J)));

  /* Follow hash chain: load next, NULL check. */
  l_loop = --as->mcp;  /* Reserve slot for conditional back-branch. */
  emit_cmpi(as, HEXI_CMP_EQ_RI, RID_P0, dest, 0);  /* P0 = (dest == NULL). */
  emit_lso(as, HEXI_LDW, dest, dest, (int32_t)offsetof(Node, next));
  l_next = emit_label(as);  /* Inner mismatches jump here (chain follow). */

  /* Key match: branch to l_end or guard exit. */
  if (merge == IR_EQ)
    asm_guardcc(as, 1);  /* P0 = (key match), exit when true (key found). */
  else
    emit_condbranch(as, HEXI_JT, RID_P0, l_end);

  /* Type and value comparison.  dest = node ptr, loads from dest+kofs. */
  if (isk) {
    if (irt_ispri(kt)) {
      emit_cmpi(as, HEXI_CMP_EQ_RI, RID_P0, tmp1,
		~((int32_t)~irt_toitype(kt)));
      emit_lso(as, HEXI_LDW, tmp1, dest, kofs+4);
    } else if (irt_isnum(kt)) {
      /* Compare both words of number constant. */
      emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, tmp2, tmp1);
      emit_lso(as, HEXI_LDW, tmp2, dest, kofs+4);
      emit_loadi(as, tmp1, (int32_t)ir_knum(irkey)->u32.hi);
      emit_condbranch(as, HEXI_JF, RID_P0, l_next);
      emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, tmp2, tmp1);
      emit_lso(as, HEXI_LDW, tmp2, dest, kofs);
      emit_loadi(as, tmp1, (int32_t)ir_knum(irkey)->u32.lo);
    } else {
      /* Compare addr + type (constant string or other GC object). */
      emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, tmp2, tmp1);
      emit_lso(as, HEXI_LDW, tmp2, dest, kofs+4);
      if (irt_isstr(kt))
	emit_loadi(as, tmp1, (int32_t)irt_toitype(kt));
      else
	emit_loadi(as, tmp1, ~((int32_t)~irt_toitype(kt)));
      emit_condbranch(as, HEXI_JF, RID_P0, l_next);
      emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, tmp2, tmp1);
      emit_lso(as, HEXI_LDW, tmp2, dest, kofs);
      emit_loadi(as, tmp1, irkey->i);
    }
  } else {
    if (irt_ispri(kt)) {
      emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, tmp1, tmp2);
      emit_lso(as, HEXI_LDW, tmp1, dest, kofs+4);
      emit_loadi(as, tmp2, ~((int32_t)~irt_toitype(kt)));
    } else {
      /* Compare type (hi word) first, then value (lo word) if type matches.
      ** For strings: tisnum = irt_toitype(kt), key = GCobj addr.
      ** For softfp numbers: tisnum = hi word (from HIOP), key = lo word. */
      emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, tmp2, tmp1);
      emit_lso(as, HEXI_LDW, tmp2, dest, kofs);
      emit_ds(as, HEXI_TFR_RR, tmp1, key);
      emit_condbranch(as, HEXI_JF, RID_P0, l_next);
      emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, tmp2, tmp1);
      emit_lso(as, HEXI_LDW, tmp2, dest, kofs+4);
      emit_ds(as, HEXI_TFR_RR, tmp1, tisnum);
    }
  }
  /* Patch loop branch: JF P0 (jump if dest != NULL) back to key comparison. */
  *l_loop = (HEXI_JF | hex_scat_j15((int32_t)(as->mcp - l_loop), RID_P0)) |
	    HEXF_PARSE_END;

  /* Load main position relative to tab->node into dest. */
  khash = isk ? ir_khash(irkey) : 1;
  if (khash == 0) {
    emit_lso(as, HEXI_LDW, dest, tab, (int32_t)offsetof(GCtab, node));
  } else {
    lua_assert(sizeof(Node) == 24);
    emit_dst(as, HEXI_ADD_RR, dest, dest, tmp1);
    /* idx*24 = idx*32 - idx*8 = (idx<<5) - (idx<<3).
    ** SUB has reversed operand order, so swap Rs/Rt. */
    emit_dst(as, HEXI_SUB_RR, tmp1, tmp1, tmp2);
    emit_shift_ri(as, HEXI_ASL_RI, tmp1, tmp1, 3);
    emit_shift_ri(as, HEXI_ASL_RI, tmp2, tmp1, 5);
    emit_dst(as, HEXI_AND_RR, tmp1, tmp2, tmp1);
    emit_lso(as, HEXI_LDW, tmp2, tab, (int32_t)offsetof(GCtab, hmask));
    emit_lso(as, HEXI_LDW, dest, tab, (int32_t)offsetof(GCtab, node));
    if (isk) {
      emit_loadi(as, tmp1, (int32_t)khash);
    } else if (irt_ispri(kt)) {
      emit_loadi(as, tmp1, ~((int32_t)~irt_toitype(kt)));
    } else if (irt_isstr(kt)) {
      emit_lso(as, HEXI_LDW, tmp1, key, (int32_t)offsetof(GCstr, hash));
    } else {
      /* hashrot(lo, hi) for non-x86:
      **   lo ^= hi;                       (step 1)
      **   lo = lo - lj_rol(hi, 14);       (step 2)
      **   hi = lo ^ lj_rol(hi, 19);       (step 3: 14+5)
      **   hi = hi - lj_rol(lo, 13);       (step 4)
      **   return hi;
      ** Result (hi) → tmp1.  Working lo → tmp2.  Scratch → RID_TMP.
      ** For numbers: lo = key, hi_init = tisnum+tisnum (hi<<1 per hashnum).
      **   rol(hi_init, k) = rol(tisnum<<1, k) = (tisnum<<(k+1))|(tisnum>>(31-k))
      ** For GC types: lo = key, hi_init = key + HASH_BIAS.
      ** Emitted backward (last instruction first):
      **
      ** Note: In SOFTFP mode, irt_isnum(kt) is false for number keys
      ** because the split pass changes the type to IRT_INT.  We detect
      ** SOFTFP number keys via the keynumhi flag (irkey[1].o == IR_HIOP).
      */
      int isnum = irt_isnum(kt) || keynumhi;

      /* Step 4 (last executed): tmp1 = tmp1 - rol(tmp2, 13) */
      emit_dst(as, HEXI_SUB_RR, tmp1, RID_TMP, tmp1);
      emit_dst(as, HEXI_OR_RR, RID_TMP, RID_TMP, tmp2);
      emit_shift_ri(as, HEXI_LSR_RI, tmp2, tmp2, 19);
      emit_shift_ri(as, HEXI_ASL_RI, RID_TMP, tmp2, 13);

      /* Step 3: tmp1 = tmp2 ^ rol(hi_init, 19) */
      emit_dst(as, HEXI_XOR_RR, tmp1, tmp2, RID_TMP);
      if (isnum) {
	/* rol(tisnum<<1, 19) = (tisnum << 20) | (tisnum >> 12) */
	emit_dst(as, HEXI_OR_RR, RID_TMP, RID_TMP, tmp1);
	emit_shift_ri(as, HEXI_LSR_RI, tmp1, tisnum, 12);
	emit_shift_ri(as, HEXI_ASL_RI, RID_TMP, tisnum, 20);
      } else {
	/* For GC: recompute hi_init = key + HASH_BIAS. */
	emit_dst(as, HEXI_OR_RR, RID_TMP, RID_TMP, tmp1);
	emit_shift_ri(as, HEXI_LSR_RI, tmp1, tmp1, 13);
	emit_shift_ri(as, HEXI_ASL_RI, RID_TMP, tmp1, 19);
	emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, tmp1, key,
		 (int32_t)HASH_BIAS, rset_exclude(RSET_GPR, key));
      }

      /* Step 2: tmp2 = tmp2 - rol(hi_init, 14) */
      emit_dst(as, HEXI_SUB_RR, tmp2, RID_TMP, tmp2);
      if (isnum) {
	/* rol(tisnum<<1, 14) = (tisnum << 15) | (tisnum >> 17) */
	emit_dst(as, HEXI_OR_RR, RID_TMP, RID_TMP, tmp1);
	emit_shift_ri(as, HEXI_LSR_RI, tmp1, tisnum, 17);
	emit_shift_ri(as, HEXI_ASL_RI, RID_TMP, tisnum, 15);
      } else {
	emit_dst(as, HEXI_OR_RR, RID_TMP, RID_TMP, tmp1);
	emit_shift_ri(as, HEXI_LSR_RI, tmp1, tmp1, 18);
	emit_shift_ri(as, HEXI_ASL_RI, RID_TMP, tmp1, 14);
	emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, tmp1, key,
		 (int32_t)HASH_BIAS, rset_exclude(RSET_GPR, key));
      }

      /* Step 1: tmp2 = lo ^ hi_init
      ** For numbers: hi_init = tisnum<<1. Use tmp1 as temp.
      ** For GC: hi_init = key + HASH_BIAS. */
      if (isnum) {
	emit_dst(as, HEXI_XOR_RR, tmp2, key, tmp1);
	emit_shift_ri(as, HEXI_ASL_RI, tmp1, tisnum, 1);
      } else {
	emit_dst(as, HEXI_XOR_RR, tmp2, key, tmp1);
	emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, tmp1, key,
		 (int32_t)HASH_BIAS, rset_exclude(RSET_GPR, key));
      }
    }
  }
}

static void asm_hrefk(ASMState *as, IRIns *ir)
{
  IRIns *kslot = IR(ir->op2);
  IRIns *irkey = IR(kslot->op1);
  int32_t ofs = (int32_t)(kslot->op2 * sizeof(Node));
  int32_t kofs = ofs + (int32_t)offsetof(Node, key);
  Reg dest = (ra_used(ir) || ofs > 32736) ? ra_dest(as, ir, RSET_GPR) : RID_NONE;
  Reg node = ra_alloc1(as, ir->op1, RSET_GPR);
  Reg key = RID_NONE, type = RID_TMP, idx = node;
  RegSet allow = rset_exclude(RSET_GPR, node);
  int32_t lo, hi;

  lua_assert(ofs % sizeof(Node) == 0);
  if (ofs > 32736) {
    idx = dest;
    rset_clear(allow, dest);
    kofs = (int32_t)offsetof(Node, key);
  } else if (ra_hasreg(dest)) {
    emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, dest, node, ofs, allow);
  }
  if (!irt_ispri(irkey->t)) {
    key = ra_scratch(as, allow);
    rset_clear(allow, key);
  }
  if (irt_isnum(irkey->t)) {
    lo = (int32_t)ir_knum(irkey)->u32.lo;
    hi = (int32_t)ir_knum(irkey)->u32.hi;
  } else {
    lo = irkey->i;
    hi = irt_toitype(irkey->t);
    if (!ra_hasreg(key))
      goto nolo;
  }
  asm_guardcc(as, 0);
  emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, key, ra_allock(as, lo, allow));
nolo:
  asm_guardcc(as, 0);
  emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, type, ra_allock(as, hi, allow));
  if (ra_hasreg(key)) emit_lso(as, HEXI_LDW, key, idx, kofs);
  emit_lso(as, HEXI_LDW, type, idx, kofs+4);
  if (ofs > 32736)
    emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, idx, node,
	     ofs, rset_exclude(RSET_GPR, node));
}

static void asm_uref(ASMState *as, IRIns *ir)
{
  Reg dest = ra_dest(as, ir, RSET_GPR);
  int guarded = (irt_t(ir->t) & (IRT_GUARD|IRT_TYPE)) == (IRT_GUARD|IRT_P32);
  if (irref_isk(ir->op1) && !guarded) {
    GCfunc *fn = ir_kfunc(IR(ir->op1));
    MRef *v = &gcref(fn->l.uvptr[(ir->op2 >> 8)])->uv.v;
    emit_loadi(as, dest, i32ptr(v));
  } else {
    if (guarded) {
      asm_guardcc(as, ir->o == IR_UREFC ? 0 : 1);
      emit_cmpi(as, HEXI_CMP_EQ_RI, RID_P0, RID_TMP, 1);
    }
    if (ir->o == IR_UREFC)
      emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, dest, dest,
	       (int32_t)offsetof(GCupval, tv), RSET_GPR);
    else
      emit_lso(as, HEXI_LDW, dest, dest, (int32_t)offsetof(GCupval, v));
    if (guarded)
      emit_lso(as, HEXI_LDB, RID_TMP, dest,
	       (int32_t)offsetof(GCupval, closed));
    if (irref_isk(ir->op1)) {
      GCfunc *fn = ir_kfunc(IR(ir->op1));
      int32_t k = (int32_t)gcrefu(fn->l.uvptr[(ir->op2 >> 8)]);
      emit_loadi(as, dest, k);
    } else {
      emit_lso(as, HEXI_LDW, dest, ra_alloc1(as, ir->op1, RSET_GPR),
	       (int32_t)offsetof(GCfuncL, uvptr) +
	       (int32_t)sizeof(MRef) * (int32_t)(ir->op2 >> 8));
    }
  }
}

static void asm_fref(ASMState *as, IRIns *ir)
{
  UNUSED(as); UNUSED(ir);
  lua_assert(!ra_used(ir));
}

static void asm_strref(ASMState *as, IRIns *ir)
{
  Reg dest = ra_dest(as, ir, RSET_GPR);
  IRRef ref = ir->op2;
  IRIns *irr = IR(ref);
  int32_t ofs = (int32_t)sizeof(GCstr);
  if (irref_isk(ref)) {
    emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, dest,
	     ra_alloc1(as, ir->op1, RSET_GPR), ofs + irr->i,
	     rset_exclude(RSET_GPR, dest));
  } else {
    Reg right, left = ra_alloc1(as, ir->op1, RSET_GPR);
    RegSet allow2 = rset_exclude(RSET_GPR, left);
    right = ra_alloc1(as, ref, allow2);
    emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, dest, dest, ofs,
	     rset_exclude(allow2, right));
    emit_dst(as, HEXI_ADD_RR, dest, left, right);
  }
}

/* -- Loads and stores ---------------------------------------------------- */

/* Select load instruction based on IR type. */
static HEXIns asm_fxloadins(IRIns *ir)
{
  switch (irt_type(ir->t)) {
  case IRT_I8: return HEXI_LDB;
  case IRT_U8: return HEXI_LDUB;
  case IRT_I16: return HEXI_LDH;
  case IRT_U16: return HEXI_LDUH;
  default: return HEXI_LDW;
  }
}

/* Select store instruction based on IR type. */
static HEXIns asm_fxstoreins(IRIns *ir)
{
  switch (irt_type(ir->t)) {
  case IRT_I8: case IRT_U8: return HEXI_STB;
  case IRT_I16: case IRT_U16: return HEXI_STH;
  default: return HEXI_STW;
  }
}

static void asm_fload(ASMState *as, IRIns *ir)
{
  Reg dest = ra_dest(as, ir, RSET_GPR);
  Reg idx;
  int32_t ofs;
  if (ir->op1 == REF_NIL) {  /* FLOAD from GG_State with offset. */
    idx = RID_JGL;
    ofs = (ir->op2 << 2) - 32768 - GG_OFS(g);
  } else {
    idx = ra_alloc1(as, ir->op1, RSET_GPR);
    ofs = field_ofs[ir->op2];
  }
  lua_assert(!irt_isnum(ir->t));
  emit_lso(as, asm_fxloadins(ir), dest, idx, ofs);
}

static void asm_fstore(ASMState *as, IRIns *ir)
{
  if (ir->r != RID_SINK) {
    Reg src = ra_alloc1(as, ir->op2, RSET_GPR);
    IRIns *irf = IR(ir->op1);
    Reg idx = ra_alloc1(as, irf->op1, rset_exclude(RSET_GPR, src));
    int32_t ofs = field_ofs[irf->op2];
    emit_lso(as, asm_fxstoreins(ir), src, idx, ofs);
  }
}

static void asm_xload(ASMState *as, IRIns *ir)
{
  Reg dest = ra_dest(as, ir, RSET_GPR);
  lua_assert(!irt_isnum(ir->t));
  asm_fusexref(as, irt_isu8(ir->t) ? HEXI_LDUB :
	       (irt_isi8(ir->t) ? HEXI_LDB :
		(irt_isu16(ir->t) ? HEXI_LDUH :
		 (irt_isi16(ir->t) ? HEXI_LDH : HEXI_LDW))),
	       dest, ir->op1, RSET_GPR, 0);
}

static void asm_xstore_(ASMState *as, IRIns *ir, int32_t ofs)
{
  if (ir->r != RID_SINK) {
    Reg src = ra_alloc1(as, ir->op2, RSET_GPR);
    asm_fusexref(as, (irt_isu8(ir->t) || irt_isi8(ir->t)) ? HEXI_STB :
		 ((irt_isu16(ir->t) || irt_isi16(ir->t)) ? HEXI_STH : HEXI_STW),
		 src, ir->op1, rset_exclude(RSET_GPR, src), ofs);
  }
}

static void asm_xstore(ASMState *as, IRIns *ir)
{
  asm_xstore_(as, ir, 0);
}

static void asm_ahuvload(ASMState *as, IRIns *ir)
{
  int hiop = (LJ_SOFTFP && (ir+1)->o == IR_HIOP);
  IRType t = hiop ? IRT_NUM : irt_type(ir->t);
  Reg dest = RID_NONE, type = RID_TMP, tmp = RID_TMP, idx;
  RegSet allow = RSET_GPR;
  int32_t ofs = 0;
  if (hiop && ra_used(ir+1)) {
    type = ra_dest(as, ir+1, allow);
    rset_clear(allow, type);
  }
  if (ra_used(ir)) {
    lua_assert((t==IRT_NUM) || (t==IRT_INT) || (t>=IRT_LIGHTUD));
    dest = ra_dest(as, ir, allow);
    rset_clear(allow, dest);
    if (t == IRT_NUM)
      tmp = ra_scratch(as, allow);
  }
  idx = asm_fuseahuref(as, ir->op1, &ofs, allow,
		       t == IRT_NUM ? 8192 : 4096);
  if (ir->o == IR_VLOAD) ofs += 8 * ir->op2;
  rset_clear(allow, idx);
  if (t == IRT_NUM) {
    asm_guardcc(as, 1);  /* Exit when P0 is true (type >= LJ_TISNUM unsigned). */
    emit_cmpi(as, HEXI_CMP_GTU_RI, RID_P0, tmp, (int32_t)(LJ_TISNUM - 1));
    if (ra_hasreg(type)) emit_ds(as, HEXI_TFR_RR, type, tmp);
    emit_lso(as, HEXI_LDW, tmp, idx, ofs+4);
    if (ra_hasreg(dest)) emit_lso(as, HEXI_LDW, dest, idx, ofs);
  } else {
    /* INT or GC type: exact itype match. */
    lua_assert(!hiop || t != IRT_INT);
    asm_guardcc(as, 0);
    emit_cmpi(as, HEXI_CMP_EQ_RI, RID_P0, type, (int32_t)irt_toitype_(t));
    emit_lso(as, HEXI_LDW, type, idx, ofs+4);
    if (ra_hasreg(dest)) emit_lso(as, HEXI_LDW, dest, idx, ofs);
  }
}

static void asm_ahustore(ASMState *as, IRIns *ir)
{
  RegSet allow = RSET_GPR;
  Reg idx, src = RID_NONE, type = RID_NONE;
  int32_t ofs = 0;
  if (ir->r == RID_SINK)
    return;
  if (irt_isnum(ir->t)) {
    src = ra_alloc1(as, ir->op2, allow);
    rset_clear(allow, src);
    type = ra_alloc1(as, (ir+1)->op2, allow);
    rset_clear(allow, type);
  } else {
    int hiop = (LJ_SOFTFP && (ir+1)->o == IR_HIOP);
    if (!irt_ispri(ir->t)) {
      src = ra_alloc1(as, ir->op2, allow);
      rset_clear(allow, src);
    }
    if (hiop)
      type = ra_alloc1(as, (ir+1)->op2, allow);
    else
      type = ra_allock(as, ~((int32_t)~irt_toitype(ir->t)), allow);
    rset_clear(allow, type);
  }
  idx = asm_fuseahuref(as, ir->op1, &ofs, allow,
		       irt_isnum(ir->t) ? 8192 : 4096);
  if (irt_isnum(ir->t)) {
    emit_lso(as, HEXI_STW, src, idx, ofs);
    emit_lso(as, HEXI_STW, type, idx, ofs+4);
  } else {
    if (!irt_ispri(ir->t))
      emit_lso(as, HEXI_STW, src, idx, ofs);
    emit_lso(as, HEXI_STW, type, idx, ofs+4);
  }
}

static void asm_sload(ASMState *as, IRIns *ir)
{
  int hiop = (LJ_SOFTFP && (ir+1)->o == IR_HIOP);
  int32_t ofs = 8*((int32_t)ir->op1-1) + ((ir->op2 & IRSLOAD_FRAME) ? 4 : 0);
  IRType t = hiop ? IRT_NUM : irt_type(ir->t);
  Reg dest = RID_NONE, type = RID_NONE, base;
  RegSet allow = RSET_GPR;
  lua_assert(!(ir->op2 & IRSLOAD_PARENT));
  lua_assert(irt_isguard(ir->t) || !(ir->op2 & IRSLOAD_TYPECHECK));
  if (hiop && ra_used(ir+1)) {
    type = ra_dest(as, ir+1, allow);
    rset_clear(allow, type);
  }
  lua_assert(!(ir->op2 & IRSLOAD_CONVERT));
  if (ra_used(ir)) {
    /* Primitive types (IRT_NIL etc.) are valid for typecheck-only SLOADs. */
    lua_assert(!irt_ispri(ir->t) ? (irt_isint(ir->t) || irt_isaddr(ir->t)) : 1);
    dest = ra_dest(as, ir, allow);
    rset_clear(allow, dest);
  }
  base = ra_alloc1(as, REF_BASE, allow);
  rset_clear(allow, base);
  if ((ir->op2 & IRSLOAD_TYPECHECK)) {
    if (ra_noreg(type)) {
      type = ra_scratch(as, allow);
      rset_clear(allow, type);
    }
    if (t == IRT_NUM) {
      /* NUM: exit when type >= LJ_TISNUM (not a double). */
      asm_guardcc(as, 1);
      emit_cmpi(as, HEXI_CMP_GTU_RI, RID_P0, type, (int32_t)(LJ_TISNUM - 1));
    } else {
      /* INT or GC type: exact itype match.
      ** irt_toitype_ returns LJ_TISNUM for INT (DUALNUM), ~t for GC types.
      */
      asm_guardcc(as, 0);
      emit_cmpi(as, HEXI_CMP_EQ_RI, RID_P0, type, (int32_t)irt_toitype_(t));
    }
  }
  if (ra_hasreg(type)) emit_lso(as, HEXI_LDW, type, base, ofs+4);
  if (ra_hasreg(dest)) emit_lso(as, HEXI_LDW, dest, base, ofs);
}

/* -- Allocations --------------------------------------------------------- */

static void asm_cnew(ASMState *as, IRIns *ir)
{
  CTState *cts = ctype_ctsG(J2G(as->J));
  CTypeID ctypeid = (CTypeID)IR(ir->op1)->i;
  CTSize sz = (ir->o == IR_CNEWI || ir->op2 == REF_NIL) ?
	      lj_ctype_size(cts, ctypeid) : (CTSize)IR(ir->op2)->i;
  const CCallInfo *ci = &lj_ir_callinfo[IRCALL_lj_mem_newgco];
  IRRef args[2];
  RegSet allow = (RSET_GPR & ~RSET_SCRATCH);
  RegSet drop = RSET_SCRATCH;
  lua_assert(sz != CTSIZE_INVALID);

  args[0] = ASMREF_L;     /* lua_State *L */
  args[1] = ASMREF_TMP1;  /* MSize size   */
  as->gcsteps++;

  if (ra_hasreg(ir->r))
    rset_clear(drop, ir->r);  /* Dest reg handled below. */
  ra_evictset(as, drop);
  if (ra_used(ir))
    ra_destreg(as, ir, RID_RET);  /* GCcdata * */

  /* Initialize immutable cdata object. */
  if (ir->o == IR_CNEWI) {
    int32_t ofs = sizeof(GCcdata);
    lua_assert(sz == 4 || sz == 8);
    if (sz == 8) {
      ofs += 4; ir++;
      lua_assert(ir->o == IR_HIOP);
    }
    for (;;) {
      Reg r = ra_alloc1(as, ir->op2, allow);
      emit_lso(as, HEXI_STW, r, RID_RET, ofs);
      rset_clear(allow, r);
      if (ofs == (int32_t)sizeof(GCcdata)) break;
      ofs -= 4; ir--;
    }
  }
  /* Initialize gct and ctypeid. lj_mem_newgco() already sets marked. */
  {
    Reg r = ra_allock(as, ctypeid, allow);
    emit_lso(as, HEXI_STB, RID_TMP, RID_RET, offsetof(GCcdata, gct));
    emit_lso(as, HEXI_STH, r, RID_RET, offsetof(GCcdata, ctypeid));
    emit_loadi(as, RID_TMP, ~LJ_TCDATA);
  }
  asm_gencall(as, ci, args);
  ra_allockreg(as, (int32_t)(sz+sizeof(GCcdata)),
	       ra_releasetmp(as, ASMREF_TMP1));
}

/* -- Write barriers ------------------------------------------------------ */

static void asm_tbar(ASMState *as, IRIns *ir)
{
  Reg tab = ra_alloc1(as, ir->op1, RSET_GPR);
  Reg mark = ra_scratch(as, rset_exclude(RSET_GPR, tab));
  Reg link = RID_TMP;
  MCLabel l_end = emit_label(as);
  /* Backward emission: first emit = last instruction in forward order. */
  emit_lso(as, HEXI_STW, link, tab, (int32_t)offsetof(GCtab, gclist));
  emit_lso(as, HEXI_STB, mark, tab, (int32_t)offsetof(GCtab, marked));
  emit_setgl(as, tab, gc.grayagain);
  emit_s10_ri(as, HEXI_AND_RI, mark, mark, (int32_t)~LJ_GC_BLACK);
  emit_getgl(as, link, gc.grayagain);
  emit_condbranch(as, HEXI_JT, RID_P0, l_end); /* Skip if p0 true (not black). */
  emit_cmpi(as, HEXI_CMP_EQ_RI, RID_P0, link, 0); /* p0 = (tmp == 0). */
  emit_s10_ri(as, HEXI_AND_RI, link, mark, LJ_GC_BLACK); /* tmp = mark & BLACK. */
  emit_lso(as, HEXI_LDUB, mark, tab, (int32_t)offsetof(GCtab, marked));
}

static void asm_obar(ASMState *as, IRIns *ir)
{
  const CCallInfo *ci = &lj_ir_callinfo[IRCALL_lj_gc_barrieruv];
  IRRef args[2];
  MCLabel l_end;
  Reg obj, val, tmp;
  ra_evictset(as, RSET_SCRATCH);  /* lj_gc_barrieruv is a C call. */
  /* Must allocate obj and val regs before emitting code that uses them. */
  obj = ra_alloc1(as, ir->op1, RSET_GPR);
  val = ra_alloc1(as, ir->op2, rset_exclude(RSET_GPR, obj));
  args[0] = ASMREF_TMP1;  /* global_State *g */
  args[1] = ir->op1;      /* TValue *tv      */
  asm_gencall(as, ci, args);
  emit_loadi(as, ra_releasetmp(as, ASMREF_TMP1), i32ptr(J2G(as->J)));
  l_end = emit_label(as);
  tmp = ra_scratch(as, rset_exclude(rset_exclude(RSET_GPR, obj), val));
  emit_condbranch(as, HEXI_JF, RID_P0, l_end);
  emit_cmpi(as, HEXI_CMP_GTU_RI, RID_P0, tmp, 0);
  emit_dst(as, HEXI_AND_RR, tmp, tmp, RID_TMP);
  emit_loadi(as, RID_TMP, LJ_GC_BLACK);
  emit_lso(as, HEXI_LDB, tmp, obj,
	   (int32_t)offsetof(GCupval, marked)-(int32_t)offsetof(GCupval, tv));
  emit_condbranch(as, HEXI_JF, RID_P0, l_end);
  emit_cmpi(as, HEXI_CMP_GTU_RI, RID_P0, tmp, 0);
  emit_dst(as, HEXI_AND_RR, tmp, tmp, RID_TMP);
  emit_loadi(as, RID_TMP, LJ_GC_WHITES);
  emit_lso(as, HEXI_LDB, tmp, val, (int32_t)offsetof(GChead, marked));
}

/* -- Arithmetic and logic operations ------------------------------------- */

static void asm_fparith(ASMState *as, IRIns *ir, IRCallID id)
{
  const CCallInfo *ci = &lj_ir_callinfo[id];
  IRRef args[2];
  args[0] = ir->op1;
  args[1] = ir->op2;
  asm_setupresult(as, ir, ci);
  asm_gencall(as, ci, args);
}

static void asm_intop(ASMState *as, IRIns *ir, HEXIns ai)
{
  IRRef lref = ir->op1, rref = ir->op2;
  Reg dest, left, right;
  if (irref_isk(rref) && (ai == HEXI_ADD_RR || ai == HEXI_SUB_RR)) {
    int32_t k = IR(rref)->i;
    dest = ra_dest(as, ir, RSET_GPR);
    left = ra_alloc1(as, lref, RSET_GPR);
    if (ai == HEXI_SUB_RR) k = -k;
    emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, dest, left, k,
	     rset_exclude(RSET_GPR, left));
  } else {
    dest = ra_dest(as, ir, RSET_GPR);
    right = ra_alloc1(as, rref, RSET_GPR);
    left = ra_alloc1(as, lref, rset_exclude(RSET_GPR, right));
    /* SUB has reversed operand order, so swap operands to get
    ** dest = left - right. */
    if (ai == HEXI_SUB_RR)
      emit_dst(as, ai, dest, right, left);
    else
      emit_dst(as, ai, dest, left, right);
  }
}

static void asm_intneg(ASMState *as, IRIns *ir)
{
  Reg dest = ra_dest(as, ir, RSET_GPR);
  Reg left = ra_alloc1(as, ir->op1, RSET_GPR);
  emit_ds(as, HEXI_NEG, dest, left);
}

static void asm_add(ASMState *as, IRIns *ir)
{
  if (irt_isnum(ir->t))
    asm_fparith(as, ir, IRCALL_softfp_add);
  else
    asm_intop(as, ir, HEXI_ADD_RR);
}

static void asm_sub(ASMState *as, IRIns *ir)
{
  if (irt_isnum(ir->t))
    asm_fparith(as, ir, IRCALL_softfp_sub);
  else
    asm_intop(as, ir, HEXI_SUB_RR);
}

static void asm_mul(ASMState *as, IRIns *ir)
{
  if (irt_isnum(ir->t))
    asm_fparith(as, ir, IRCALL_softfp_mul);
  else
    asm_intop(as, ir, HEXI_MPYI_RR);
}

/* Integer add/sub with overflow check.
** Overflow test: ((dest ^ left) & (dest ^ right)) < 0 for add.
** For sub: dest = left - right, overflow when signs of left and right differ
** and the sign of the result differs from left:
**   ((dest ^ left) & ~(dest ^ right)) < 0
** which is equivalent to ((dest ^ left) & (left ^ right)) < 0.
*/
static void asm_arithov(ASMState *as, IRIns *ir)
{
  Reg right, left, tmp, dest = ra_dest(as, ir, RSET_GPR);
  lua_assert(!irt_is64(ir->t));
  left = ra_alloc1(as, ir->op1, RSET_GPR);
  right = ra_alloc1(as, ir->op2, rset_exclude(RSET_GPR, left));
  tmp = ra_scratch(as, rset_exclude(rset_exclude(rset_exclude(RSET_GPR, left),
						 right), dest));
  /* Emit guard: exit if overflow (P0 = no overflow, exit if !P0). */
  asm_guardcc(as, 0);  /* Exit when P0 is false (overflow detected). */
  /* P0=true when TMP >= 0 (no overflow). */
  emit_cmpi(as, HEXI_CMP_GT_RI, RID_P0, RID_TMP, -1);
  emit_dst(as, HEXI_AND_RR, RID_TMP, RID_TMP, tmp);
  if (ir->o == IR_ADDOV) {  /* ((dest^left) & (dest^right)) < 0 */
    emit_dst(as, HEXI_XOR_RR, RID_TMP, dest,
	     dest == right ? RID_TMP : right);
    emit_dst(as, HEXI_XOR_RR, tmp, dest,
	     dest == left ? RID_TMP : left);
  } else {  /* IR_SUBOV: ((dest^left) & (left^right)) < 0 */
    /* NB: When dest==left or dest==right, the original value was saved to
    ** RID_TMP before the SUB instruction. Use it instead of the clobbered reg.
    */
    emit_dst(as, HEXI_XOR_RR, RID_TMP,
	     dest == left ? RID_TMP : left,
	     dest == right ? RID_TMP : right);
    emit_dst(as, HEXI_XOR_RR, tmp, dest,
	     dest == left ? RID_TMP : left);
  }
  if (ir->o == IR_ADDOV)
    emit_dst(as, HEXI_ADD_RR, dest, left, right);
  else
    emit_dst(as, HEXI_SUB_RR, dest, right, left);  /* Reversed operand order. */
  if (dest == left || dest == right)
    emit_ds(as, HEXI_TFR_RR, RID_TMP, dest == left ? left : right);
}

/* Integer multiply with overflow check.
** Use 32x32->64 signed multiply (M2_dpmpyss_s0).
** Overflow if hi 32 bits != sign extension of lo 32 bits.
*/
static void asm_mulov(ASMState *as, IRIns *ir)
{
  Reg dest = ra_dest(as, ir, RSET_GPR);
  Reg right = ra_alloc1(as, ir->op2, RSET_GPR);
  Reg left = ra_alloc1(as, ir->op1, rset_exclude(RSET_GPR, right));
  RegSet exclude = rset_exclude(rset_exclude(rset_exclude(RSET_GPR, left),
					     right), dest);
  /* Need an even register for the 64-bit multiply result pair. */
  Reg pair = ra_scratchpair(as, exclude);
  /* Emit guard: exit if overflow. */
  asm_guardcc(as, 0);  /* Exit when P0 is false (overflow). */
  /* No overflow if hi == sign(lo). */
  emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, (Reg)(pair+1), RID_TMP);
  /* Sign extension of lo result. */
  emit_shift_ri(as, HEXI_ASR_RI, RID_TMP, pair, 31);
  /* dest = pair (copy lo result to destination). */
  if (dest != pair)
    emit_ds(as, HEXI_TFR_RR, dest, pair);
  /* 32x32->64 multiply into pair. */
  emit_dst(as, HEXI_MPY_RR64, pair, left, right);
}

static void asm_neg(ASMState *as, IRIns *ir)
{
  /* FP NEG is handled by SPLIT for LJ_SOFTFP32. */
  lua_assert(!irt_isnum(ir->t));
  asm_intneg(as, ir);
}

static void asm_bitop(ASMState *as, IRIns *ir, HEXIns ai, HEXIns aik)
{
  Reg dest, left, right;
  IRRef rref = ir->op2;
  if (irref_isk(rref) && aik) {
    int32_t k = IR(rref)->i;
    if (k >= -512 && k <= 511) {
      dest = ra_dest(as, ir, RSET_GPR);
      left = ra_alloc1(as, ir->op1, RSET_GPR);
      emit_s10_ri(as, aik, dest, left, k);
      return;
    }
  }
  dest = ra_dest(as, ir, RSET_GPR);
  right = ra_alloc1(as, rref, RSET_GPR);
  left = ra_alloc1(as, ir->op1, rset_exclude(RSET_GPR, right));
  emit_dst(as, ai, dest, left, right);
}

static void asm_bswap(ASMState *as, IRIns *ir)
{
  Reg dest = ra_dest(as, ir, RSET_GPR);
  Reg left = ra_alloc1(as, ir->op1, RSET_GPR);
  emit_ds(as, HEXI_SWIZ, dest, left);
}

static void asm_bitshift(ASMState *as, IRIns *ir, HEXIns ai, HEXIns aik)
{
  Reg dest, left, right;
  IRRef rref = ir->op2;
  if (irref_isk(rref)) {
    int32_t k = IR(rref)->i & 31;
    dest = ra_dest(as, ir, RSET_GPR);
    left = ra_alloc1(as, ir->op1, RSET_GPR);
    emit_shift_ri(as, aik, dest, left, k);
  } else {
    dest = ra_dest(as, ir, RSET_GPR);
    right = ra_alloc1(as, rref, RSET_GPR);
    left = ra_alloc1(as, ir->op1, rset_exclude(RSET_GPR, right));
    emit_dst(as, ai, dest, left, right);
  }
}

static void asm_bror(ASMState *as, IRIns *ir)
{
  /* Hexagon doesn't have ROR, so emulate: ror(x,n) = (x >> n) | (x << (32-n)). */
  Reg dest = ra_dest(as, ir, RSET_GPR);
  /* Exclude dest: in forward execution, the LSR writes dest before ASL reads left. */
  Reg left = ra_alloc1(as, ir->op1, rset_exclude(RSET_GPR, dest));
  Reg tmp = ra_scratch(as, rset_exclude(rset_exclude(RSET_GPR, dest), left));
  if (irref_isk(ir->op2)) {
    int32_t k = IR(ir->op2)->i & 31;
    if (k == 0) {
      /* Rotate by 0 is identity. */
      if (dest != left) emit_dst(as, HEXI_TFR_RR, dest, left, 0);
    } else {
      emit_dst(as, HEXI_OR_RR, dest, dest, tmp);
      emit_shift_ri(as, HEXI_ASL_RI, tmp, left, 32-k);
      emit_shift_ri(as, HEXI_LSR_RI, dest, left, k);
    }
  } else {
    Reg right = ra_alloc1(as, ir->op2, rset_exclude(rset_exclude(RSET_GPR, dest), left));
    emit_dst(as, HEXI_OR_RR, dest, dest, tmp);
    emit_dst(as, HEXI_ASL_RR, tmp, left, tmp);
    /* SUB has reversed operand order.
    ** Want tmp = RID_TMP - right, so: emit_dst(SUB, tmp, right, RID_TMP). */
    emit_dst(as, HEXI_SUB_RR, tmp, right, RID_TMP);
    emit_loadi(as, RID_TMP, 32);
    emit_dst(as, HEXI_LSR_RR, dest, left, right);
  }
}

static void asm_bnot(ASMState *as, IRIns *ir)
{
  Reg dest = ra_dest(as, ir, RSET_GPR);
  Reg left = ra_alloc1(as, ir->op1, RSET_GPR);
  /* Hexagon NOT is sub(#-1, Rs) = A2_subri with immediate -1. */
  emit_s10_ri(as, HEXI_SUBRI, dest, left, -1);
}

/* Softfp 64-bit MIN/MAX via comparison call.
** Calls __gedf2(left, right): returns >0 if left>right, 0 if eq, <0 if lt.
** Then conditionally selects the appropriate pair. */
static void asm_sfpmin_max(ASMState *as, IRIns *ir, int ismax)
{
  const CCallInfo *ci = &lj_ir_callinfo[IRCALL_softfp_cmp];
  RegSet drop = RSET_SCRATCH;
  Reg r;
  IRRef args[4];
  Reg destlo, desthi, leftlo, lefthi, rightlo, righthi;
  MCLabel l_end;
  RegSet allow;
  args[0] = ir->op1; args[1] = (ir+1)->op1;
  args[2] = ir->op2; args[3] = (ir+1)->op2;

  ra_evictset(as, drop);

  /* Allocate dest pair (must not overlap with RID_RET used by cmp result). */
  desthi = ra_dest(as, ir+1, rset_exclude(RSET_GPR, RID_RET));
  destlo = ra_dest(as, ir, rset_exclude(rset_exclude(RSET_GPR, desthi), RID_RET));

  /* Allocate operands in callee-saved regs only (must survive the call).
  ** RSET_SCRATCH (R0-R15) is clobbered by the __gedf2 call. */
  allow = (RSET_GPR & ~RSET_SCRATCH);
  allow = rset_exclude(rset_exclude(rset_exclude(allow, destlo), desthi),
		       RID_RET);
  leftlo = ra_alloc1(as, ir->op1, allow);
  allow = rset_exclude(allow, leftlo);
  lefthi = ra_alloc1(as, (ir+1)->op1, allow);
  allow = rset_exclude(allow, lefthi);
  rightlo = ra_alloc1(as, ir->op2, allow);
  allow = rset_exclude(allow, rightlo);
  righthi = ra_alloc1(as, (ir+1)->op2, allow);

  /* Emit conditional select (backward: emitted first, executed last).
  ** Forward execution order:
  **   compare left > right -> p0
  **   dest = A                  // default assignment
  **   if (p0) skip             // skip override if left > right
  **   dest = B                  // override
  ** For min: A=right (keep if left>right), B=left (keep if left<=right).
  ** For max: A=left (keep if left>right), B=right (keep if left<=right). */
  l_end = emit_label(as);
  if (ismax) {
    emit_ds(as, HEXI_TFR_RR, desthi, righthi);
    emit_ds(as, HEXI_TFR_RR, destlo, rightlo);
  } else {
    emit_ds(as, HEXI_TFR_RR, desthi, lefthi);
    emit_ds(as, HEXI_TFR_RR, destlo, leftlo);
  }
  emit_condbranch(as, HEXI_JT, RID_P0, l_end);
  if (ismax) {
    emit_ds(as, HEXI_TFR_RR, desthi, lefthi);
    emit_ds(as, HEXI_TFR_RR, destlo, leftlo);
  } else {
    emit_ds(as, HEXI_TFR_RR, desthi, righthi);
    emit_ds(as, HEXI_TFR_RR, destlo, rightlo);
  }
  emit_cmpi(as, HEXI_CMP_GT_RI, RID_P0, RID_RET, 0);

  /* Emit call to __gedf2. */
  emit_call(as, (void *)ci->func);

  /* Place args in R0-R3 (emitted last = executed first). */
  for (r = RID_R0; r <= RID_R3; r++)
    ra_leftov(as, r, args[r-RID_R0]);
}

static void asm_min_max(ASMState *as, IRIns *ir, int ismax)
{
  /* Integer MIN/MAX only. FP MIN/MAX uses asm_sfpmin_max via HIOP. */
  lua_assert(!irt_isnum(ir->t));
  {
    Reg dest = ra_dest(as, ir, RSET_GPR);
    Reg left = ra_alloc1(as, ir->op1, rset_exclude(RSET_GPR, dest));
    Reg right = ra_alloc1(as, ir->op2,
		rset_exclude(rset_exclude(RSET_GPR, left), dest));
    /* Execution order: cmp, dest=right, cond-branch, dest=left.
    ** dest must differ from left and right to avoid clobbering issues. */
    MCLabel l_end = emit_label(as);
    emit_ds(as, HEXI_TFR_RR, dest, left);
    emit_condbranch(as, HEXI_JT, RID_P0, l_end);
    emit_ds(as, HEXI_TFR_RR, dest, right);
    /* For min: P0 = left > right → keep right (smaller). Else keep left.
    ** For max: P0 = right > left → keep left (larger). Else keep right.
    */
    if (ismax)
      emit_cmp(as, HEXI_CMP_GT_RR, RID_P0, right, left);
    else
      emit_cmp(as, HEXI_CMP_GT_RR, RID_P0, left, right);
  }
}

/* -- Comparisons --------------------------------------------------------- */

/* Only EQ, GT, GTU compare forms are available (no LT/LE/GE).
** For LT/LE/GE we swap operands or invert the guard condition.
**
** cc=0: guard exits when P0 is false (JF).
** cc=1: guard exits when P0 is true (JT).
*/
static void asm_intcomp(ASMState *as, IRIns *ir)
{
  IRRef lref = ir->op1, rref = ir->op2;
  Reg left;
  int cc;

  if (irref_isk(rref)) {
    int32_t k = IR(rref)->i;
    HEXIns ai;
    /* Avoid underflow when converting < k to > (k-1). */
    if (((ir->o == IR_LT || ir->o == IR_GE) && k == (int32_t)0x80000000) ||
	((ir->o == IR_ULT || ir->o == IR_UGE) && (uint32_t)k == 0))
      goto intcomp_reg;
    left = ra_alloc1(as, lref, RSET_GPR);
    switch (ir->o) {
    case IR_LT:  ai = HEXI_CMP_GT_RI;  k = k-1; cc = 1; break;
    case IR_GE:  ai = HEXI_CMP_GT_RI;  k = k-1; cc = 0; break;
    case IR_LE:  ai = HEXI_CMP_GT_RI;  cc = 1; break;
    case IR_GT:  ai = HEXI_CMP_GT_RI;  cc = 0; break;
    case IR_ULT: ai = HEXI_CMP_GTU_RI; k = k-1; cc = 1; break;
    case IR_UGE: ai = HEXI_CMP_GTU_RI; k = k-1; cc = 0; break;
    case IR_ULE: ai = HEXI_CMP_GTU_RI; cc = 1; break;
    case IR_UGT: ai = HEXI_CMP_GTU_RI; cc = 0; break;
    /* ABC: exit when key >= asize. */
    case IR_ABC: ai = HEXI_CMP_GTU_RI; cc = 0; break;
    case IR_EQ:  ai = HEXI_CMP_EQ_RI;  cc = 0; break;
    case IR_NE:  ai = HEXI_CMP_EQ_RI;  cc = 1; break;
    default:     ai = HEXI_CMP_EQ_RI;  cc = 0; break;
    }
    asm_guardcc(as, cc);
    emit_cmpi(as, ai, RID_P0, left, k);
    return;
  }
intcomp_reg:
  {
    Reg right;
    HEXIns ai;
    Reg cmpleft, cmpright;
    right = ra_alloc1(as, rref, RSET_GPR);
    left = ra_alloc1(as, lref, rset_exclude(RSET_GPR, right));
    switch (ir->o) {
    /* For LT/GE: swap operands so GT(right,left) tests left < right. */
    case IR_LT:  ai = HEXI_CMP_GT_RR;  cmpleft = right; cmpright = left; cc = 0; break;
    case IR_GE:  ai = HEXI_CMP_GT_RR;  cmpleft = right; cmpright = left; cc = 1; break;
    case IR_LE:  ai = HEXI_CMP_GT_RR;  cmpleft = left; cmpright = right; cc = 1; break;
    case IR_GT:  ai = HEXI_CMP_GT_RR;  cmpleft = left; cmpright = right; cc = 0; break;
    case IR_ULT: ai = HEXI_CMP_GTU_RR; cmpleft = right; cmpright = left; cc = 0; break;
    case IR_UGE: ai = HEXI_CMP_GTU_RR; cmpleft = right; cmpright = left; cc = 1; break;
    case IR_ULE: ai = HEXI_CMP_GTU_RR; cmpleft = left; cmpright = right; cc = 1; break;
    case IR_UGT: ai = HEXI_CMP_GTU_RR; cmpleft = left; cmpright = right; cc = 0; break;
    /* ABC: exit when key >= asize. */
    case IR_ABC: ai = HEXI_CMP_GTU_RR; cmpleft = left; cmpright = right; cc = 0; break;
    case IR_EQ:  ai = HEXI_CMP_EQ_RR;  cmpleft = left; cmpright = right; cc = 0; break;
    case IR_NE:  ai = HEXI_CMP_EQ_RR;  cmpleft = left; cmpright = right; cc = 1; break;
    default:     ai = HEXI_CMP_EQ_RR;  cmpleft = left; cmpright = right; cc = 0; break;
    }
    asm_guardcc(as, cc);
    emit_cmp(as, ai, RID_P0, cmpleft, cmpright);
  }
}

static void asm_comp(ASMState *as, IRIns *ir)
{
  /* FP comparisons are handled by SPLIT for LJ_SOFTFP32. */
  lua_assert(!irt_isnum(ir->t));
  asm_intcomp(as, ir);
}

#define asm_equal(as, ir)	asm_comp(as, ir)

static void asm_fpcomp(ASMState *as, IRIns *ir)
{
  const CCallInfo *ci = &lj_ir_callinfo[IRCALL_softfp_cmp];
  RegSet drop = RSET_SCRATCH;
  Reg r;
  IRRef args[4];
  /* __gedf2(a,b): returns +1 if a>b, 0 if a==b, -1 if a<b or NaN.
  ** Swap operands to normalize: for LT/LE call gedf2(b,a), for UGE/UGT same.
  ** Ordered ops (LT/GE/LE/GT): NaN causes guard exit (correct, NaN fails test).
  ** Unordered ops (ULT/UGE/ULE/UGT): NaN does NOT exit (NaN satisfies test).
  */
  int swp = (ir->o == IR_LT || ir->o == IR_LE ||
	     ir->o == IR_UGE || ir->o == IR_UGT) ? 2 : 0;
  args[swp^0] = ir->op1; args[swp^1] = (ir+1)->op1;
  args[swp^2] = ir->op2; args[swp^3] = (ir+1)->op2;

  /* Unlike ARM's __aeabi_cdcmple which preserves r0-r3, Hexagon's __gedf2
  ** is a normal function call that clobbers all scratch registers.
  ** Must evict everything so live values (e.g., loop PHI vars) are spilled. */
  ra_evictset(as, drop);

  /* Emit guard. cc=0: exit when P0 false (JF). cc=1: exit when P0 true (JT).
  **
  ** Ordered (exit for NaN):     | Unordered (continue for NaN):
  **   LT: gedf2(b,a)>0, cc=0   |   ULT: gedf2(a,b)>-1, cc=1
  **   GE: gedf2(a,b)>-1, cc=0  |   UGE: gedf2(b,a)>0, cc=1
  **   LE: gedf2(b,a)>-1, cc=0  |   ULE: gedf2(a,b)>0, cc=1
  **   GT: gedf2(a,b)>0, cc=0   |   UGT: gedf2(b,a)>-1, cc=1
  */
  if (ir->o == IR_EQ) {
    asm_guardcc(as, 0);  /* Exit when R0 != 0. */
    emit_cmpi(as, HEXI_CMP_EQ_RI, RID_P0, RID_RET, 0);
  } else if (ir->o == IR_NE) {
    asm_guardcc(as, 1);  /* Exit when R0 == 0. */
    emit_cmpi(as, HEXI_CMP_EQ_RI, RID_P0, RID_RET, 0);
  } else if (ir->o == IR_LT || ir->o == IR_GT ||
	     ir->o == IR_UGE || ir->o == IR_ULE) {
    /* P0 = (R0 > 0). Ordered: exit when false. Unordered: exit when true. */
    asm_guardcc(as, (ir->o >= IR_ULT) ? 1 : 0);
    emit_cmpi(as, HEXI_CMP_GT_RI, RID_P0, RID_RET, 0);
  } else { /* IR_GE, IR_LE, IR_ULT, IR_UGT */
    /* P0 = (R0 > -1). Ordered: exit when false. Unordered: exit when true. */
    asm_guardcc(as, (ir->o >= IR_ULT) ? 1 : 0);
    emit_cmpi(as, HEXI_CMP_GT_RI, RID_P0, RID_RET, -1);
  }

  /* Emit call. */
  emit_call(as, (void *)ci->func);

  /* Place args in R0-R3. */
  for (r = RID_R0; r <= RID_R3; r++)
    ra_leftov(as, r, args[r-RID_R0]);
}

/* -- Split register ops -------------------------------------------------- */

static void asm_hiop(ASMState *as, IRIns *ir)
{
  /* HIOP is marked as a store because it needs its own DCE logic. */
  int uselo = ra_used(ir-1), usehi = ra_used(ir);  /* Loword/hiword used? */
  if (LJ_UNLIKELY(!(as->flags & JIT_F_OPT_DCE))) uselo = usehi = 1;
  if ((ir-1)->o <= IR_NE) {  /* 64 bit integer or FP comparisons. ORDER IR. */
    as->curins--;  /* Always skip the loword comparison. */
    if (!irt_isint(ir->t)) {  /* HIOP type is IRT_SOFTFP for FP comparisons. */
      asm_fpcomp(as, ir-1);
      return;
    }
    /* 64-bit integer comparison.
    ** Uses two-level approach: compare hi words first, then lo words if equal.
    ** op&2 controls operand swap, ((op^(op>>1))&1) controls guard direction.
    */
    if ((ir-1)->o == IR_EQ || (ir-1)->o == IR_NE) {
      /* 64-bit equality: XOR both halves, OR results, check if zero. */
      Reg leftlo, lefthi, rightlo, righthi, tmp;
      lefthi = ra_alloc1(as, ir->op1, RSET_GPR);
      righthi = ra_alloc1(as, ir->op2, rset_exclude(RSET_GPR, lefthi));
      leftlo = ra_alloc1(as, (ir-1)->op1,
		rset_exclude(rset_exclude(RSET_GPR, lefthi), righthi));
      rightlo = ra_alloc1(as, (ir-1)->op2,
		rset_exclude(rset_exclude(rset_exclude(RSET_GPR,
		  lefthi), righthi), leftlo));
      tmp = ra_scratch(as, rset_exclude(rset_exclude(rset_exclude(
		rset_exclude(RSET_GPR, lefthi), righthi), leftlo), rightlo));
      /* EQ: exit when not equal (P0=0). NE: exit when equal (P0=1). */
      asm_guardcc(as, ((ir-1)->o == IR_NE) ? 1 : 0);
      emit_cmpi(as, HEXI_CMP_EQ_RI, RID_P0, RID_TMP, 0);
      emit_dst(as, HEXI_OR_RR, RID_TMP, RID_TMP, tmp);
      emit_dst(as, HEXI_XOR_RR, tmp, lefthi, righthi);
      emit_dst(as, HEXI_XOR_RR, RID_TMP, leftlo, rightlo);
    } else {
      /* 64-bit ordering comparison (LT/GE/LE/GT/ULT/UGE/ULE/UGT). */
      IROp op = (ir-1)->o;
      int is_unsigned = (op >= IR_ULT);
      int swap = (op & 2);  /* Swap operands for LE/GT/ULE/UGT. */
      int cc = ((op ^ (op >> 1)) & 1);  /* Guard exit direction. */
      HEXIns hi_cmp = is_unsigned ? HEXI_CMP_GTU_RR : HEXI_CMP_GT_RR;
      Reg leftlo, lefthi, rightlo, righthi;
      Reg cmpA_hi, cmpB_hi, cmpA_lo, cmpB_lo;
      MCLabel l_around;
      lefthi = ra_alloc1(as, ir->op1, RSET_GPR);
      righthi = ra_alloc1(as, ir->op2, rset_exclude(RSET_GPR, lefthi));
      leftlo = ra_alloc1(as, (ir-1)->op1,
		rset_exclude(rset_exclude(RSET_GPR, lefthi), righthi));
      rightlo = ra_alloc1(as, (ir-1)->op2,
		rset_exclude(rset_exclude(rset_exclude(RSET_GPR,
		  lefthi), righthi), leftlo));
      /* GT(A,B): P0=1 if A>B (swap gives LT). */
      cmpA_hi = swap ? lefthi : righthi;
      cmpB_hi = swap ? righthi : lefthi;
      cmpA_lo = swap ? leftlo : rightlo;
      cmpB_lo = swap ? rightlo : leftlo;
      l_around = emit_label(as);
      /* Lo word guard (unsigned, only when hi words equal). */
      asm_guardcc(as, cc);
      emit_cmp(as, HEXI_CMP_GTU_RR, RID_P0, cmpA_lo, cmpB_lo);
      /* Skip lo comparison if hi words differ (result already determined). */
      emit_condbranch(as, HEXI_JF, RID_P0, l_around);
      emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, lefthi, righthi);
      /* Hi word guard: must use STRICT comparison to avoid exiting when
      ** hi words are equal (which requires lo-word comparison to decide).
      ** When cc=0 (exit on P0=false), swap operands and flip to cc=1
      ** (exit on P0=true) to get strict semantics. cc=1 is already strict. */
      if (cc == 0) {
	asm_guardcc(as, 1);
	emit_cmp(as, hi_cmp, RID_P0, cmpB_hi, cmpA_hi);
      } else {
	asm_guardcc(as, cc);
	emit_cmp(as, hi_cmp, RID_P0, cmpA_hi, cmpB_hi);
      }
    }
    return;
  } else if ((ir-1)->o == IR_MIN || (ir-1)->o == IR_MAX) {
    as->curins--;
    if (uselo || usehi)
      asm_sfpmin_max(as, ir-1, (ir-1)->o == IR_MIN ? 0 : 1);
    return;
  } else if ((ir-1)->o == IR_XSTORE) {
    if ((ir-1)->r != RID_SINK)
      asm_xstore_(as, ir, 4);
    return;
  }
  if (!usehi) return;  /* Skip unused hiword op for all remaining ops. */
  switch ((ir-1)->o) {
  case IR_ADD: {
    /* 64-bit add with carry: result = a + b.
    ** result_lo = a_lo + b_lo
    ** carry = (a_lo > result_lo) ? 1 : 0  (unsigned overflow)
    ** result_hi = a_hi + b_hi + carry
    */
    Reg desthi = ra_dest(as, ir, RSET_GPR);
    Reg destlo, lefthi, righthi, leftlo, rightlo, carry;
    as->curins--;
    destlo = ra_dest(as, ir-1, RSET_GPR);
    /* Exclude destlo from hi-word operand allocation: in forward execution,
    ** destlo is written by the lo-word ADD before lefthi/righthi are read
    ** by the hi-word ADD.  Also exclude destlo from leftlo: the carry
    ** detection reads leftlo AFTER destlo is written by the ADD. */
    lefthi = ra_alloc1(as, ir->op1, rset_exclude(RSET_GPR, destlo));
    righthi = ra_alloc1(as, ir->op2,
	      rset_exclude(rset_exclude(RSET_GPR, lefthi), destlo));
    leftlo = ra_alloc1(as, (ir-1)->op1,
	      rset_exclude(rset_exclude(rset_exclude(RSET_GPR,
		lefthi), righthi), destlo));
    rightlo = ra_alloc1(as, (ir-1)->op2,
	      rset_exclude(rset_exclude(rset_exclude(RSET_GPR,
		lefthi), righthi), leftlo));
    carry = ra_scratch(as, rset_exclude(rset_exclude(rset_exclude(
	      rset_exclude(rset_exclude(RSET_GPR,
		desthi), destlo), lefthi), righthi), leftlo));
    /* Emitted backward: last instruction first.
    ** Forward order:
    **   destlo = leftlo + rightlo
    **   carry = (leftlo > destlo) ? 1 : 0  (unsigned overflow detect)
    **   desthi = lefthi + righthi + carry
    */
    emit_dst(as, HEXI_ADD_RR, desthi, desthi, carry);
    emit_dst(as, HEXI_ADD_RR, desthi, lefthi, righthi);
    emit_pred_to_reg(as, carry, RID_P0);
    emit_cmp(as, HEXI_CMP_GTU_RR, RID_P0, leftlo, destlo);
    emit_dst(as, HEXI_ADD_RR, destlo, leftlo, rightlo);
    break;
  }
  case IR_SUB: {
    /* 64-bit sub with borrow: result = a - b.
    ** result_lo = a_lo - b_lo
    ** borrow = (b_lo > a_lo) ? 1 : 0  (unsigned)
    ** result_hi = a_hi - b_hi - borrow
    */
    Reg desthi = ra_dest(as, ir, RSET_GPR);
    Reg destlo, lefthi, righthi, leftlo, rightlo, borrow;
    as->curins--;
    destlo = ra_dest(as, ir-1, RSET_GPR);
    /* Exclude destlo from hi-word operand allocation: in forward execution,
    ** destlo is written by the lo-word SUB before lefthi/righthi are read
    ** by the hi-word SUB. */
    lefthi = ra_alloc1(as, ir->op1, rset_exclude(RSET_GPR, destlo));
    righthi = ra_alloc1(as, ir->op2,
	      rset_exclude(rset_exclude(RSET_GPR, lefthi), destlo));
    leftlo = ra_alloc1(as, (ir-1)->op1,
	      rset_exclude(rset_exclude(RSET_GPR, lefthi), righthi));
    rightlo = ra_alloc1(as, (ir-1)->op2,
	      rset_exclude(rset_exclude(rset_exclude(RSET_GPR,
		lefthi), righthi), leftlo));
    borrow = ra_scratch(as, rset_exclude(rset_exclude(rset_exclude(
	      rset_exclude(rset_exclude(RSET_GPR,
		desthi), destlo), lefthi), righthi), leftlo));
    /* Forward order:
    **   borrow = (rightlo > leftlo) ? 1 : 0
    **   destlo = leftlo - rightlo  (SUB has reversed operand order)
    **   desthi = lefthi - righthi  (SUB has reversed operand order)
    **   desthi = desthi - borrow   (SUB has reversed operand order)
    */
    emit_dst(as, HEXI_SUB_RR, desthi, borrow, desthi);
    emit_dst(as, HEXI_SUB_RR, desthi, righthi, lefthi);
    emit_dst(as, HEXI_SUB_RR, destlo, rightlo, leftlo);
    emit_pred_to_reg(as, borrow, RID_P0);
    emit_cmp(as, HEXI_CMP_GTU_RR, RID_P0, rightlo, leftlo);
    break;
  }
  case IR_NEG: {
    /* 64-bit negate: result = -val = 0 - val.
    ** result_lo = -val_lo
    ** borrow = (val_lo != 0) ? 1 : 0
    ** result_hi = -val_hi - borrow
    */
    Reg desthi = ra_dest(as, ir, RSET_GPR);
    Reg destlo, lefthi, leftlo, borrow;
    as->curins--;
    destlo = ra_dest(as, ir-1, RSET_GPR);
    /* Exclude destlo: in forward execution, destlo is written by NEG(leftlo)
    ** before lefthi is read by NEG(lefthi). */
    lefthi = ra_alloc1(as, ir->op1, rset_exclude(RSET_GPR, destlo));
    leftlo = ra_alloc1(as, (ir-1)->op1,
	      rset_exclude(RSET_GPR, lefthi));
    borrow = ra_scratch(as, rset_exclude(rset_exclude(rset_exclude(
	      RSET_GPR, desthi), destlo), lefthi));
    /* Forward order:
    **   destlo = -leftlo
    **   borrow = (leftlo != 0) ? 1 : 0
    **   desthi = -lefthi
    **   desthi = desthi - borrow  (SUB has reversed operand order)
    */
    emit_dst(as, HEXI_SUB_RR, desthi, borrow, desthi);
    emit_ds(as, HEXI_NEG, desthi, lefthi);
    emit_pred_to_reg(as, borrow, RID_P0);
    emit_cmpi(as, HEXI_CMP_GTU_RI, RID_P0, leftlo, 0);
    emit_ds(as, HEXI_NEG, destlo, leftlo);
    break;
  }
  case IR_CNEWI:
    break;
  case IR_SLOAD: case IR_ALOAD: case IR_HLOAD: case IR_ULOAD: case IR_VLOAD:
  case IR_STRTO:
    if (!uselo)
      ra_allocref(as, ir->op1, RSET_GPR);  /* Mark lo op as used. */
    break;
  case IR_ASTORE: case IR_HSTORE: case IR_USTORE: case IR_TOSTR:
    break;
  case IR_CALLN: case IR_CALLL: case IR_CALLS: case IR_CALLXS:
    if (!uselo)
      ra_allocref(as, ir->op1, RID2RSET(RID_RETLO));  /* Mark lo op as used. */
    break;
  default: lua_assert(0); break;
  }
}

/* -- Stack handling ------------------------------------------------------ */

static void asm_stack_check(ASMState *as, BCReg topslot,
			    IRIns *irp, RegSet allow, ExitNo exitno)
{
  Reg pbase, tmp;
  int savereg = 0;
  if (irp) {
    if (!ra_hasspill(irp->s)) {
      pbase = irp->r;
      lua_assert(ra_hasreg(pbase));
    } else if (allow) {
      pbase = rset_pickbot(allow);
    } else {
      pbase = RID_RET;
      savereg = 1;
    }
  } else {
    pbase = RID_BASE;
  }
  tmp = RID_TMP;
  /* Use shared exit stub: load exit number, then conditional branch.
  ** Exit when (maxstack - base) <= 8*topslot, i.e. not enough stack space.
  ** Guard exits when P0 is false (not enough space). */
  emit_condbranch(as, HEXI_JF, RID_P0, asm_exitstub_addr(as));
  emit_loadi(as, RID_TMP, (int32_t)exitno);
  if (savereg)
    emit_lso(as, HEXI_LDW, RID_RET, RID_SP, 0);
  emit_cmpi(as, HEXI_CMP_GTU_RI, RID_P0, tmp, (int32_t)(8*topslot));
  /* SUB has reversed operand order.
  ** Want tmp = tmp - pbase, so: emit_dst(SUB, tmp, pbase, tmp). */
  emit_dst(as, HEXI_SUB_RR, tmp, pbase, tmp);
  emit_lso(as, HEXI_LDW, tmp, tmp, (int32_t)offsetof(lua_State, maxstack));
  if (irp) {
    int32_t i = i32ptr(&J2G(as->J)->jit_L);
    if (ra_hasspill(irp->s))
      emit_lso(as, HEXI_LDW, pbase, RID_SP, sps_scale(irp->s));
    emit_lso(as, HEXI_LDW, tmp, RID_TMP, (i & 4095));
    if (savereg)
      emit_lso(as, HEXI_STW, RID_RET, RID_SP, 0);
    emit_loadi(as, RID_TMP, (i & ~4095));
  } else {
    emit_getgl(as, tmp, jit_L);
  }
}

static void asm_stack_restore(ASMState *as, SnapShot *snap)
{
  SnapEntry *map = &as->T->snapmap[snap->mapofs];
  SnapEntry *flinks = &as->T->snapmap[snap_nextofs(as->T, snap)-1];
  MSize n, nent = snap->nent;
  /* Store the value of all modified slots to the Lua stack. */
  for (n = 0; n < nent; n++) {
    SnapEntry sn = map[n];
    BCReg s = snap_slot(sn);
    int32_t ofs = 8*((int32_t)s-1);
    IRRef ref = snap_ref(sn);
    IRIns *ir = IR(ref);
    if ((sn & SNAP_NORESTORE))
      continue;
    if (irt_isnum(ir->t)) {
      RegSet allow = rset_exclude(RSET_GPR, RID_BASE);
      Reg tlo, thi;
      /* LJ_SOFTFP: must be a number constant. */
      lua_assert(irref_isk(ref));
      tlo = ra_allock(as, (int32_t)ir_knum(ir)->u32.lo, allow);
      rset_clear(allow, tlo);
      emit_lso(as, HEXI_STW, tlo, RID_BASE, ofs);
      thi = ra_allock(as, (int32_t)ir_knum(ir)->u32.hi, allow);
      emit_lso(as, HEXI_STW, thi, RID_BASE, ofs+4);
    } else {
      RegSet allow = rset_exclude(RSET_GPR, RID_BASE);
      Reg type;
      lua_assert(irt_ispri(ir->t) || irt_isaddr(ir->t) || irt_isinteger(ir->t));
      if (!irt_ispri(ir->t)) {
	Reg src = ra_alloc1(as, ref, allow);
	rset_clear(allow, src);
	emit_lso(as, HEXI_STW, src, RID_BASE, ofs);
      }
      if ((sn & (SNAP_CONT|SNAP_FRAME))) {
	if (s == 0) continue;  /* Do not overwrite link to previous frame. */
	type = ra_allock(as, (int32_t)(*flinks--), allow);
      } else if ((sn & SNAP_SOFTFPNUM)) {
	type = ra_alloc1(as, ref+1, rset_exclude(RSET_GPR, RID_BASE));
      } else {
	type = ra_allock(as, (int32_t)irt_toitype(ir->t), allow);
      }
      emit_lso(as, HEXI_STW, type, RID_BASE, ofs+4);
    }
  }
  lua_assert(map + nent == flinks);
}

/* -- GC handling --------------------------------------------------------- */

static void asm_gc_check(ASMState *as)
{
  const CCallInfo *ci = &lj_ir_callinfo[IRCALL_lj_gc_step_jit];
  IRRef args[2];
  MCLabel l_end;
  Reg tmp;
  ra_evictset(as, RSET_SCRATCH);
  l_end = emit_label(as);
  /* Exit trace if in GCSatomic or GCSfinalize. Avoids syncing GC objects. */
  asm_guardcc(as, 0);
  emit_cmpi(as, HEXI_CMP_EQ_RI, RID_P0, RID_RET, 0);
  args[0] = ASMREF_TMP1;  /* global_State *g */
  args[1] = ASMREF_TMP2;  /* MSize steps     */
  asm_gencall(as, ci, args);
  tmp = ra_releasetmp(as, ASMREF_TMP2);
  {
    /* Compute g = RID_JGL - 32768 (RID_JGL points to global_State + 32768). */
    Reg tmp1 = ra_releasetmp(as, ASMREF_TMP1);
    emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI, tmp1, RID_JGL, -32768,
	     rset_exclude(RSET_GPR, tmp1));
  }
  emit_loadi(as, tmp, as->gcsteps);
  /* Jump around GC step if gc.total <= gc.threshold. */
  emit_condbranch(as, HEXI_JF, RID_P0, l_end);
  emit_cmp(as, HEXI_CMP_GTU_RR, RID_P0, RID_TMP, tmp);
  emit_getgl(as, tmp, gc.threshold);
  emit_getgl(as, RID_TMP, gc.total);
  as->gcsteps = 0;
}

/* -- Loop handling ------------------------------------------------------- */

static void asm_loop_fixup(ASMState *as)
{
  MCode *p = as->mctail;
  MCode *target = as->mcp;
  if (as->loopinv) {  /* Inverted loop branch? */
    /* Patch the inverted conditional branch at p with the correct target.
    ** The branch was written by asm_guardcc with offset=0 as placeholder.
    ** Preserve opcode (JT/JF distinction at bit [21]) and reconstruct with
    ** proper J15 scattered offset encoding.
    */
    ptrdiff_t delta = target - p;
    uint32_t opcode = *p & 0xff200000u;  /* Preserve opcode + JT/JF bit. */
    lua_assert(((delta + 0x00004000) >> 15) == 0);
    *p = opcode | hex_scat_j15((int32_t)delta, RID_P0) | HEXF_PARSE_END;
  } else {
    /* Non-inverted: replace NOP placeholder with unconditional branch. */
    ptrdiff_t delta = target - p;
    lua_assert(((delta + 0x00200000) >> 22) == 0);
    *p = (HEXI_J | hex_scat_j22((int32_t)delta)) | HEXF_PARSE_END;
  }
}

/* -- Head of trace ------------------------------------------------------- */

static void asm_head_lreg(ASMState *as)
{
  IRIns *ir = IR(ASMREF_L);
  if (ra_used(ir)) {
    Reg r = ra_dest(as, ir, RSET_GPR);
    emit_getgl(as, r, jit_L);
    ra_evictk(as);
  }
}

static void asm_head_root_base(ASMState *as)
{
  IRIns *ir;
  asm_head_lreg(as);
  ir = IR(REF_BASE);
  if (ra_hasreg(ir->r) && (rset_test(as->modset, ir->r) || irt_ismarked(ir->t)))
    ra_spill(as, ir);
  ra_destreg(as, ir, RID_BASE);
}

/* Coalesce BASE register for a side trace. */
static Reg asm_head_side_base(ASMState *as, IRIns *irp)
{
  IRIns *ir;
  asm_head_lreg(as);
  ir = IR(REF_BASE);
  if (ra_hasreg(ir->r) && (rset_test(as->modset, ir->r) || irt_ismarked(ir->t)))
    ra_spill(as, ir);
  if (ra_hasspill(irp->s)) {
    return ra_dest(as, ir, RSET_GPR);
  } else {
    Reg r = irp->r;
    lua_assert(ra_hasreg(r));
    if (r != ir->r && !rset_test(as->freeset, r))
      ra_restore(as, regcost_ref(as->cost[r]));
    ra_destreg(as, ir, r);
    return r;
  }
}

static void asm_tail_fixup(ASMState *as, TraceNo lnk)
{
  MCode *target = lnk ? traceref(as->J, lnk)->mcode :
		  (MCode *)(void *)lj_vm_exit_interp;
  MCode *p = as->mctail;
  int32_t spadj = as->T->spadjust;
  if (spadj) {
    *p++ = (HEXI_ADD_RI | HEXF_D(RID_SP) | HEXF_S(RID_SP) |
	    hex_scat_s16_add(spadj)) | HEXF_PARSE_END;
  }
  {
    ptrdiff_t delta = target - p;
    if (((delta + 0x00200000) >> 22) == 0) {
      *p = (HEXI_J | hex_scat_j22((int32_t)delta)) | HEXF_PARSE_END;
    } else {
      /* Out of range: use indirect jump via LR.
      ** EXT + TFR_RI form a 2-insn packet, JR is a separate packet. */
      uint32_t u = (uint32_t)(uintptr_t)target;
      p[0] = HEXI_EXT | hex_scat_ext(u) | HEXF_PARSE_MID;
      p[1] = (HEXI_TFR_RI | HEXF_D(RID_LR) |
	      ((u & 0x3fu) << 5)) | HEXF_PARSE_END;
      p[2] = (HEXI_JR | HEXF_S(RID_LR)) | HEXF_PARSE_END;
    }
  }
}

static void asm_tail_prep(ASMState *as)
{
  MCode *p = as->mctop;
  /* Reserve space below exit stubs for tail/loop code.
  ** Do NOT modify as->mctop — exit stub address must remain correct.
  */
  if (as->loopref) {
    p--;  /* NOP slot (patched by patchexit for inverted loop exit). */
    *p = HEXI_NOP | HEXF_PARSE_END;
    p--;  /* 1 slot for loop branch (patched by asm_loop_fixup). */
    as->invmcp = as->mcp = p;
  } else {
    /* Always reserve space for indirect jump (EXT+TFR+JR) since we don't
    ** know the link target yet. This wastes at most 2 words if direct. */
    p -= 2;  /* Extra slots for EXT+TFR in indirect jump. */
    p--;  /* At least 1 slot for direct J (or JR for indirect). */
    p--;  /* Leave room for stack pointer adjustment. */
    as->mcp = p;
    as->invmcp = NULL;
  }
  *p = 0;  /* Prevent merging. */
  as->mctail = p;
}

static void asm_setup_target(ASMState *as)
{
  asm_exitstub_setup(as);
}

/* -- Trace setup --------------------------------------------------------- */

/* Ensure there are enough stack slots for call arguments. */
static Reg asm_setup_call_slots(ASMState *as, IRIns *ir, const CCallInfo *ci)
{
  IRRef args[CCI_NARGS_MAX*2];
  uint32_t i, nargs = CCI_NARGS(ci);
  int nslots = 0, ngpr = REGARG_NUMGPR;
  asm_collectargs(as, ir, ci, args);
  for (i = 0; i < nargs; i++) {
    if (args[i] && irt_isnum(IR(args[i])->t)) {
      /* Softfp: FP values use two GPR slots. */
      ngpr &= ~1;  /* Align down to even register pair. */
      if (ngpr > 0) ngpr -= 2; else nslots += 2;
    } else {
      if (ngpr > 0) ngpr--; else nslots++;
    }
  }
  if (nslots > as->evenspill)  /* Leave room for args in stack slots. */
    as->evenspill = nslots;
  return REGSP_HINT(RID_RET);
}

/* -- Returns ------------------------------------------------------------- */

/* Return to lower frame. Guard that it goes to the right spot. */
static void asm_retf(ASMState *as, IRIns *ir)
{
  Reg base = ra_alloc1(as, REF_BASE, RSET_GPR);
  void *pc = ir_kptr(IR(ir->op2));
  int32_t delta = 1+bc_a(*((const BCIns *)pc - 1));
  as->topslot -= (BCReg)delta;
  if ((int32_t)as->topslot < 0) as->topslot = 0;
  irt_setmark(IR(REF_BASE)->t);  /* Children must not coalesce with BASE reg. */
  /* Need to force a spill on REF_BASE now to update the stack slot. */
  emit_lso(as, HEXI_STW, base, RID_SP, ra_spill(as, IR(REF_BASE)));
  emit_setgl(as, base, jit_base);
  emit_addptr(as, base, -8*delta);
  asm_guardcc(as, 0);
  emit_cmp(as, HEXI_CMP_EQ_RR, RID_P0, RID_TMP,
	   ra_allock(as, i32ptr(pc), rset_exclude(RSET_GPR, base)));
  emit_lso(as, HEXI_LDW, RID_TMP, base, -4);
}

/* -- Type conversions ---------------------------------------------------- */

static void asm_conv(ASMState *as, IRIns *ir)
{
  IRType st = (IRType)(ir->op2 & IRCONV_SRCMASK);
  IRRef lref = ir->op1;
  /* 64 bit integer conversions are handled by SPLIT. */
  lua_assert(!irt_isint64(ir->t) && !(st == IRT_I64 || st == IRT_U64));
  /* FP conversions are handled by SPLIT for LJ_SOFTFP32. */
  lua_assert(!irt_isfp(ir->t) && !(st == IRT_NUM || st == IRT_FLOAT));
  /* Can't check for same types: SPLIT uses CONV int.int + BXOR for sfp NEG. */
  {
    Reg dest = ra_dest(as, ir, RSET_GPR);
    if (st >= IRT_I8 && st <= IRT_U16) {  /* Extend to 32 bit integer. */
      Reg left = ra_alloc1(as, lref, RSET_GPR);
      lua_assert(irt_isint(ir->t) || irt_isu32(ir->t));
      if (st == IRT_U8) {
	emit_s10_ri(as, HEXI_AND_RI, dest, left, 255);
      } else {
	/* Sign/zero extend via shift pairs. */
	int32_t shift = (st == IRT_I8 || st == IRT_U8) ? 24 : 16;
	HEXIns shrins = (st == IRT_I8 || st == IRT_I16) ? HEXI_ASR_RI : HEXI_LSR_RI;
	emit_shift_ri(as, shrins, dest, RID_TMP, shift);
	emit_shift_ri(as, HEXI_ASL_RI, RID_TMP, left, shift);
      }
    } else {  /* Handle 32/32 bit no-op (cast). */
      ra_leftov(as, dest, lref);  /* Do nothing, but may need to move regs. */
    }
  }
}

static void asm_strto(ASMState *as, IRIns *ir)
{
  const CCallInfo *ci = &lj_ir_callinfo[IRCALL_lj_strscan_num];
  IRRef args[2];
  int32_t ofs = 0;
  ra_evictset(as, RSET_SCRATCH);
  if (ra_used(ir)) {
    if (ra_hasspill(ir->s) && ra_hasspill((ir+1)->s) &&
	(ir->s & 1) == 0 && ir->s + 1 == (ir+1)->s) {
      int i;
      for (i = 0; i < 2; i++) {
	Reg r = (ir+i)->r;
	if (ra_hasreg(r)) {
	  ra_free(as, r);
	  ra_modified(as, r);
	  emit_spload(as, ir+i, r, sps_scale((ir+i)->s));
	}
      }
      ofs = sps_scale(ir->s);
    } else {
      Reg rhi = ra_dest(as, ir+1, RSET_GPR);
      Reg rlo = ra_dest(as, ir, rset_exclude(RSET_GPR, rhi));
      emit_lso(as, HEXI_LDW, rhi, RID_SP, ofs+4);
      emit_lso(as, HEXI_LDW, rlo, RID_SP, ofs);
    }
  }
  asm_guardcc(as, 0);
  emit_cmpi(as, HEXI_CMP_EQ_RI, RID_P0, RID_RET, 0);
  args[0] = ir->op1;      /* GCstr *str */
  args[1] = ASMREF_TMP1;  /* TValue *n  */
  asm_gencall(as, ci, args);
  emit_opk(as, HEXI_ADD_RR, HEXI_ADD_RI,
	   ra_releasetmp(as, ASMREF_TMP1), RID_SP, ofs,
	   rset_exclude(RSET_GPR, RID_SP));
}

/* -- Calls --------------------------------------------------------------- */

static void asm_callx(ASMState *as, IRIns *ir)
{
  IRRef args[CCI_NARGS_MAX*2];
  CCallInfo ci;
  IRRef func;
  IRIns *irf;
  ci.flags = asm_callx_flags(as, ir);
  asm_collectargs(as, ir, &ci, args);
  asm_setupresult(as, ir, &ci);
  func = ir->op2; irf = IR(func);
  if (irf->o == IR_CARG) { func = irf->op1; irf = IR(func); }
  if (irref_isk(func)) {  /* Call to constant address. */
    ci.func = (ASMFunction)(void *)(irf->i);
  } else {  /* Need a non-argument register for indirect calls. */
    Reg freg = ra_alloc1(as, func, RSET_RANGE(RID_R6, RID_R15+1));
    *--as->mcp = (HEXI_CALLR | HEXF_S(freg)) | HEXF_PARSE_END;
    ci.func = (ASMFunction)(void *)0;
  }
  asm_gencall(as, &ci, args);
}

/* -- Instruction aliases ------------------------------------------------- */

#define asm_band(as, ir)	asm_bitop(as, ir, HEXI_AND_RR, HEXI_AND_RI)
#define asm_bor(as, ir)		asm_bitop(as, ir, HEXI_OR_RR, HEXI_OR_RI)
#define asm_bxor(as, ir)	asm_bitop(as, ir, HEXI_XOR_RR, (HEXIns)0)
#define asm_bshl(as, ir)	asm_bitshift(as, ir, HEXI_ASL_RR, HEXI_ASL_RI)
#define asm_bshr(as, ir)	asm_bitshift(as, ir, HEXI_LSR_RR, HEXI_LSR_RI)
#define asm_bsar(as, ir)	asm_bitshift(as, ir, HEXI_ASR_RR, HEXI_ASR_RI)
#define asm_brol(as, ir)	lua_assert(0)
#define asm_min(as, ir)		asm_min_max(as, ir, 0)
#define asm_max(as, ir)		asm_min_max(as, ir, 1)
#define asm_addov(as, ir)	asm_arithov(as, ir)
#define asm_subov(as, ir)	asm_arithov(as, ir)
/* asm_mulov is a full function defined above. */

/* -- IR instruction dispatch --------------------------------------------- */

static void asm_ir(ASMState *as, IRIns *ir)
{
  switch ((IROp)ir->o) {
  /* Miscellaneous ops. */
  case IR_LOOP: asm_loop(as); break;
  case IR_NOP: case IR_XBAR: lua_assert(!ra_used(ir)); break;
  case IR_USE:
    ra_alloc1(as, ir->op1, RSET_GPR); break;
  case IR_PHI: asm_phi(as, ir); break;
  case IR_HIOP: asm_hiop(as, ir); break;
  case IR_GCSTEP: asm_gcstep(as, ir); break;

  /* Guarded assertions. */
  case IR_LT: case IR_GE: case IR_LE: case IR_GT:
  case IR_ULT: case IR_UGE: case IR_ULE: case IR_UGT:
  case IR_ABC:
    asm_comp(as, ir);
    break;
  case IR_EQ: case IR_NE: asm_equal(as, ir); break;

  case IR_RETF: asm_retf(as, ir); break;

  /* Bit ops. */
  case IR_BNOT: asm_bnot(as, ir); break;
  case IR_BSWAP: asm_bswap(as, ir); break;
  case IR_BAND: asm_band(as, ir); break;
  case IR_BOR: asm_bor(as, ir); break;
  case IR_BXOR: asm_bxor(as, ir); break;
  case IR_BSHL: asm_bshl(as, ir); break;
  case IR_BSHR: asm_bshr(as, ir); break;
  case IR_BSAR: asm_bsar(as, ir); break;
  case IR_BROL: asm_brol(as, ir); break;
  case IR_BROR: asm_bror(as, ir); break;

  /* Arithmetic ops. */
  case IR_ADD: asm_add(as, ir); break;
  case IR_SUB: asm_sub(as, ir); break;
  case IR_MUL: asm_mul(as, ir); break;
  case IR_MOD: asm_callid(as, ir, IRCALL_lj_vm_modi); break;
  case IR_NEG: asm_neg(as, ir); break;

  case IR_DIV: case IR_POW: case IR_ABS:
  case IR_ATAN2: case IR_LDEXP: case IR_FPMATH: case IR_TOBIT:
    lua_assert(0);  /* Unused for LJ_SOFTFP. */
    break;

  case IR_MIN: asm_min(as, ir); break;
  case IR_MAX: asm_max(as, ir); break;

  /* Overflow-checking arithmetic ops. */
  case IR_ADDOV: asm_addov(as, ir); break;
  case IR_SUBOV: asm_subov(as, ir); break;
  case IR_MULOV: asm_mulov(as, ir); break;

  /* Memory references. */
  case IR_AREF: asm_aref(as, ir); break;
  case IR_HREF: asm_href(as, ir, 0); break;
  case IR_HREFK: asm_hrefk(as, ir); break;
  case IR_NEWREF: asm_newref(as, ir); break;
  case IR_UREFO: case IR_UREFC: asm_uref(as, ir); break;
  case IR_FREF: asm_fref(as, ir); break;
  case IR_STRREF: asm_strref(as, ir); break;

  /* Loads and stores. */
  case IR_ALOAD: case IR_HLOAD: case IR_ULOAD: case IR_VLOAD:
    asm_ahuvload(as, ir);
    break;
  case IR_FLOAD: asm_fload(as, ir); break;
  case IR_XLOAD: asm_xload(as, ir); break;
  case IR_SLOAD: asm_sload(as, ir); break;

  case IR_ASTORE: case IR_HSTORE: case IR_USTORE: asm_ahustore(as, ir); break;
  case IR_FSTORE: asm_fstore(as, ir); break;
  case IR_XSTORE: asm_xstore(as, ir); break;

  /* Allocations. */
  case IR_SNEW: case IR_XSNEW: asm_snew(as, ir); break;
  case IR_TNEW: asm_tnew(as, ir); break;
  case IR_TDUP: asm_tdup(as, ir); break;
  case IR_CNEW: case IR_CNEWI: asm_cnew(as, ir); break;

  /* Write barriers. */
  case IR_TBAR: asm_tbar(as, ir); break;
  case IR_OBAR: asm_obar(as, ir); break;

  /* Type conversions. */
  case IR_CONV: asm_conv(as, ir); break;
  case IR_TOSTR: asm_tostr(as, ir); break;
  case IR_STRTO: asm_strto(as, ir); break;

  /* Calls. */
  case IR_CALLN: case IR_CALLL: case IR_CALLS: asm_call(as, ir); break;
  case IR_CALLXS: asm_callx(as, ir); break;
  case IR_CARG: break;

  default:
    setintV(&as->J->errinfo, ir->o);
    lj_trace_err_info(as->J, LJ_TRERR_NYIIR);
    break;
  }
}

/* -- Trace patching ------------------------------------------------------ */

/* Decode J15 scattered branch offset (word delta) from a JT/JF instruction. */
static LJ_AINLINE int32_t hex_unscat_j15(uint32_t ins)
{
  uint32_t raw = (((ins >> 22) & 0x3u) << 13) | (((ins >> 16) & 0x1fu) << 8) |
		 (((ins >> 13) & 0x1u) << 7)  | ((ins >> 1) & 0x7fu);
  /* Sign-extend from 15 bits. */
  if (raw & 0x4000u) raw |= 0xffff8000u;
  return (int32_t)raw;
}

/* Patch exit jumps of existing machine code to a new target. */
void lj_asm_patchexit(jit_State *J, GCtrace *T, ExitNo exitno, MCode *target)
{
  MCode *p = T->mcode;
  MCode *pe = (MCode *)((char *)p + T->szmcode);
  MCode *px = exitstub_trace_addr(T, exitno);
  MCode *cstart = NULL, *cend = p;
  MCode *mcarea = lj_mcode_patch(J, p, 0);
  /* Pattern: TFR_RI to RID_TMP with exitno, followed by conditional branch
  ** to the shared exit stub.
  ** The exitno is encoded using emit_loadi → hex_scat_s16_tfr for the
  ** TFR_RI instruction. */
  uint32_t exitload = (HEXI_TFR_RI | HEXF_D(RID_TMP) |
		       hex_scat_s16_tfr((int32_t)exitno)) | HEXF_PARSE_END;
  for (; p < pe; p++) {
    if (*p == exitload) {
      /* Found exit number load. Check next instruction for cond branch. */
      MCode *bp = p + 1;
      uint32_t ins = *bp;
      /* Check for JT/JF instruction. */
      if ((ins & 0xfe000000u) == 0x5c000000u) {
	/* Decode branch target and verify it points to the exit stub.
	** This avoids patching the inverted loop branch, which uses the
	** same exit number but branches to the loop head, not the stub. */
	int32_t bofs = hex_unscat_j15(ins);
	MCode *btarget = bp + bofs;
	if (btarget == px) {
	  /* Branch targets the exit stub — safe to patch. */
	  ptrdiff_t delta = target - bp;
	  if (((delta + 0x00004000) >> 15) == 0) {
	    uint32_t base_ai = ins & 0xFF200000u;  /* JT/JF opcode + sense. */
	    Reg pu = (Reg)((ins >> 8) & 0x3u);
	    *bp = (base_ai | hex_scat_j15((int32_t)delta, pu)) | HEXF_PARSE_END;
	    *p = HEXI_NOP | HEXF_PARSE_END;
	    cend = bp+1;
	    if (!cstart) cstart = p;
	  }
	} else {
	  /* Inverted loop branch — don't patch the branch itself.
	  ** Instead, patch the NOP slot after the branch (reserved by
	  ** asm_tail_prep) with a jump to the side trace. */
	  MCode *nop = bp + 1;
	  lua_assert((*nop & ~0xc000u) == HEXI_NOP);
	  ptrdiff_t delta = target - nop;
	  if (((delta + 0x00200000) >> 22) == 0) {
	    *nop = (HEXI_J | hex_scat_j22((int32_t)delta)) | HEXF_PARSE_END;
	    cend = nop+1;
	  } else {
	    /* Out of range: use indirect jump. */
	    uint32_t u = (uint32_t)(uintptr_t)target;
	    *nop = (HEXI_TFR_RI | HEXF_D(RID_TMP) |
		    ((u & 0x3fu) << 5)) | HEXF_PARSE_END;
	    *(nop-1) = HEXI_EXT | hex_scat_ext(u) | HEXF_PARSE_MID;
	    /* The inverted branch slot (bp) still holds the loop branch, but
	    ** now falls through to the TFR_RI + JR sequence. However, we
	    ** need a JR too, which requires another slot. For now, assert
	    ** direct jump is in range. */
	    lua_assert(0);
	  }
	  *p = HEXI_NOP | HEXF_PARSE_END;
	  if (!cstart) cstart = p;
	}
      }
    }
  }
  if (cstart) lj_mcode_sync(cstart, cend);
  lj_mcode_patch(J, mcarea, 1);
}
