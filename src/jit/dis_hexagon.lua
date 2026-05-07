----------------------------------------------------------------------------
-- LuaJIT Hexagon disassembler module.
--
-- Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
-- Released under the MIT license. See Copyright Notice in luajit.h
----------------------------------------------------------------------------
-- This is a helper module used by the LuaJIT machine code dumper module.
--
-- It disassembles Hexagon v65+ instructions (single-instruction packets).
------------------------------------------------------------------------------

local byte, format = string.byte, string.format
local bit = require("bit")
local band, bor, tohex = bit.band, bit.bor, bit.tohex
local lshift, rshift = bit.lshift, bit.rshift

------------------------------------------------------------------------------
-- Register names
------------------------------------------------------------------------------

local map_gpr = {
  [0] = "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7",
  "r8", "r9", "r10", "r11", "r12", "r13", "r14", "r15",
  "r16", "r17", "r18", "r19", "r20", "r21", "r22", "r23",
  "r24", "r25", "r26", "r27", "r28", "sp", "fp", "lr",
}

local map_pred = { [0] = "p0", "p1", "p2", "p3" }

------------------------------------------------------------------------------
-- Helper functions
------------------------------------------------------------------------------

local function gpr(n)
  return map_gpr[band(n, 31)] or ("r"..band(n, 31))
end

local function gpr_pair(n)
  local lo = band(n, 0x1e)  -- Even register
  return gpr(lo+1)..":"..gpr(lo)
end

local function pred(n)
  return map_pred[band(n, 3)] or ("p"..band(n, 3))
end

------------------------------------------------------------------------------
-- Instruction decoder
------------------------------------------------------------------------------

local function decode_insn(ctx, insn)
  local iclass = band(rshift(insn, 24), 0xff)

  -- Constant extender (A4_ext)
  if iclass == 0x00 then
    local imm = lshift(band(insn, 0x03ffffff), 6)
    return format("immext(#0x%x)", imm)
  end

  -- NOP
  if band(insn, 0xff000000) == 0x7f000000 then
    return "nop"
  end

  -- Transfer immediate (class 0x78)
  if band(iclass, 0xfe) == 0x78 then
    local rd = band(insn, 31)
    local imm = band(rshift(insn, 5), 0xffff)
    if band(imm, 0x8000) ~= 0 then imm = imm - 0x10000 end
    return format("%s = #%d", gpr(rd), imm)
  end

  -- Transfer register (class 0x70)
  if band(iclass, 0xfe) == 0x70 then
    local rd = band(insn, 31)
    local rs = band(rshift(insn, 16), 31)
    return format("%s = %s", gpr(rd), gpr(rs))
  end

  -- ALU register operations (class 0xf3: add/sub)
  if iclass == 0xf3 then
    local rd = band(insn, 31)
    local rs = band(rshift(insn, 16), 31)
    local rt = band(rshift(insn, 8), 31)
    local func = band(rshift(insn, 5), 7)
    if func == 0 then
      return format("%s = add(%s, %s)", gpr(rd), gpr(rs), gpr(rt))
    elseif func == 1 then
      return format("%s = sub(%s, %s)", gpr(rd), gpr(rt), gpr(rs))
    end
    return format("alu_rr_%d %s, %s, %s", func, gpr(rd), gpr(rs), gpr(rt))
  end

  -- ALU register operations (class 0xf1: and/or/xor)
  if iclass == 0xf1 then
    local rd = band(insn, 31)
    local rs = band(rshift(insn, 16), 31)
    local rt = band(rshift(insn, 8), 31)
    local func = band(rshift(insn, 5), 7)
    local ops = { [0] = "and", [1] = "or", [2] = "xor", [3] = "not" }
    local opname = ops[func] or ("logic_"..func)
    if func == 3 then
      return format("%s = not(%s)", gpr(rd), gpr(rs))
    end
    return format("%s = %s(%s, %s)", gpr(rd), opname, gpr(rs), gpr(rt))
  end

  -- Add immediate (class 0xb0)
  if band(iclass, 0xfe) == 0xb0 then
    local rd = band(insn, 31)
    local rs = band(rshift(insn, 16), 31)
    local imm = band(rshift(insn, 5), 0xffff)
    if band(imm, 0x8000) ~= 0 then imm = imm - 0x10000 end
    return format("%s = add(%s, #%d)", gpr(rd), gpr(rs), imm)
  end

  -- Compare register (class 0xf2)
  if iclass == 0xf2 then
    local pd = band(insn, 3)
    local rs = band(rshift(insn, 16), 31)
    local rt = band(rshift(insn, 8), 31)
    local func = band(rshift(insn, 2), 7)
    local ops = { [0] = "eq", [1] = "gt", [2] = "gtu" }
    local opname = ops[func] or ("cmp_"..func)
    return format("%s = cmp.%s(%s, %s)", pred(pd), opname, gpr(rs), gpr(rt))
  end

  -- Compare immediate (class 0x75)
  if iclass == 0x75 then
    local pd = band(insn, 3)
    local rs = band(rshift(insn, 16), 31)
    local imm = band(rshift(insn, 5), 0x3ff)
    if band(imm, 0x200) ~= 0 then imm = imm - 0x400 end
    local func = band(rshift(insn, 2), 7)
    local ops = { [0] = "eq", [1] = "gt", [2] = "gtu" }
    local opname = ops[func] or ("cmp_"..func)
    return format("%s = cmp.%s(%s, #%d)", pred(pd), opname, gpr(rs), imm)
  end

  -- Load instructions.
  local class5 = band(rshift(insn, 27), 0x1f)
  if class5 == 0x12 then
    local rd = band(insn, 31)
    local rs = band(rshift(insn, 16), 31)
    local subop = band(rshift(insn, 21), 0xf)
    -- Extract scattered load immediate.
    local imm_hi = band(rshift(insn, 25), 3)
    local imm_lo = band(rshift(insn, 5), 0x1ff)
    local ofs = bor(lshift(imm_hi, 9), imm_lo)
    if band(ofs, 0x400) ~= 0 then ofs = ofs - 0x800 end  -- sign extend 11-bit
    local memops = {
      [0xc] = { "memw", 2, false },
      [0xe] = { "memd", 3, true },
      [0x8] = { "memb", 0, false },
      [0x9] = { "memub", 0, false },
      [0xa] = { "memh", 1, false },
      [0xb] = { "memuh", 1, false },
    }
    local info = memops[subop]
    if info then
      local scaled_ofs = lshift(ofs, info[2])
      if info[3] then  -- memd loads into pair
        return format("%s = %s(%s+#%d)", gpr_pair(rd), info[1], gpr(rs), scaled_ofs)
      end
      return format("%s = %s(%s+#%d)", gpr(rd), info[1], gpr(rs), scaled_ofs)
    end
    return format("load_%d %s, [%s+#%d]", subop, gpr(rd), gpr(rs), ofs)
  end

  -- Store instructions.
  if class5 == 0x14 then
    local rt = band(rshift(insn, 8), 31)
    local rs = band(rshift(insn, 16), 31)
    local subop = band(rshift(insn, 21), 0xf)
    -- Extract scattered store immediate.
    local imm_hi = band(rshift(insn, 25), 3)
    local imm_mid = band(rshift(insn, 13), 1)
    local imm_lo = band(insn, 0xff)
    local ofs = bor(lshift(imm_hi, 9), lshift(imm_mid, 8), imm_lo)
    if band(ofs, 0x400) ~= 0 then ofs = ofs - 0x800 end  -- sign extend 11-bit
    local memops = {
      [0xc] = { "memw", 2 },
      [0xe] = { "memd", 3 },
      [0x8] = { "memb", 0 },
      [0xa] = { "memh", 1 },
    }
    local info = memops[subop]
    if info then
      local scaled_ofs = lshift(ofs, info[2])
      return format("%s(%s+#%d) = %s", info[1], gpr(rs), scaled_ofs, gpr(rt))
    end
    return format("store_%d [%s+#%d], %s", subop, gpr(rs), ofs, gpr(rt))
  end

  -- Shift operations (class 0xc6: register shifts, 0x8c: immediate shifts)
  if iclass == 0xc6 then
    local rd = band(insn, 31)
    local rs = band(rshift(insn, 16), 31)
    local rt = band(rshift(insn, 8), 31)
    local func = band(rshift(insn, 5), 3)
    local ops = { [0] = "asl", [1] = "lsr", [2] = "asr" }
    local opname = ops[func] or ("shift_"..func)
    return format("%s = %s(%s, %s)", gpr(rd), opname, gpr(rs), gpr(rt))
  end
  if iclass == 0x8c then
    local rd = band(insn, 31)
    local rs = band(rshift(insn, 16), 31)
    local imm = band(rshift(insn, 8), 31)
    local func = band(rshift(insn, 5), 3)
    local ops = { [0] = "asl", [1] = "lsr", [2] = "asr" }
    local opname = ops[func] or ("shift_"..func)
    return format("%s = %s(%s, #%d)", gpr(rd), opname, gpr(rs), imm)
  end

  -- Multiply (class 0xed)
  if iclass == 0xed then
    local rd = band(insn, 31)
    local rs = band(rshift(insn, 16), 31)
    local rt = band(rshift(insn, 8), 31)
    return format("%s = mpyi(%s, %s)", gpr(rd), gpr(rs), gpr(rt))
  end

  -- Jump unconditional (class 0x58)
  if iclass == 0x58 then
    local off = band(rshift(insn, 1), 0x3fffff)
    if band(off, 0x200000) ~= 0 then off = off - 0x400000 end
    off = off * 4  -- Word-aligned
    return format("jump 0x%x", ctx.addr + ctx.pos + off)
  end

  -- Call (class 0x5a)
  if iclass == 0x5a then
    local off = band(rshift(insn, 1), 0x3fffff)
    if band(off, 0x200000) ~= 0 then off = off - 0x400000 end
    off = off * 4
    return format("call 0x%x", ctx.addr + ctx.pos + off)
  end

  -- Jump register (class 0x52)
  if band(iclass, 0xfe) == 0x52 then
    local rs = band(rshift(insn, 16), 31)
    return format("jumpr %s", gpr(rs))
  end

  -- Call register (class 0x50)
  if band(iclass, 0xfe) == 0x50 then
    local rs = band(rshift(insn, 16), 31)
    return format("callr %s", gpr(rs))
  end

  -- Conditional jump (class 0x5c)
  if iclass == 0x5c then
    local pu = band(insn, 3)
    local sense = band(rshift(insn, 21), 1)
    local off = band(rshift(insn, 1), 0x7fff)
    if band(off, 0x4000) ~= 0 then off = off - 0x8000 end
    off = off * 4
    local prefix = sense == 0 and "" or "!"
    return format("if (%s%s) jump:nt 0x%x", prefix, pred(pu),
		  ctx.addr + ctx.pos + off)
  end

  -- 64-bit pair operations (class 0xd3)
  if iclass == 0xd3 then
    local rd = band(insn, 31)
    local rs = band(rshift(insn, 16), 31)
    local rt = band(rshift(insn, 8), 31)
    local func = band(rshift(insn, 5), 7)
    local ops = { [0] = "add", [1] = "sub", [2] = "and", [3] = "or", [4] = "xor" }
    local opname = ops[func] or ("pairop_"..func)
    return format("%s = %sp(%s, %s)", gpr_pair(rd), opname, gpr_pair(rs), gpr_pair(rt))
  end

  -- Combine (class 0xf5)
  if iclass == 0xf5 then
    local rd = band(insn, 31)
    local rs = band(rshift(insn, 16), 31)
    local rt = band(rshift(insn, 8), 31)
    return format("%s = combine(%s, %s)", gpr_pair(rd), gpr(rs), gpr(rt))
  end

  -- Allocframe (class 0xa0, subop 0x80)
  if band(insn, 0xff800000) == 0xa0800000 then
    local imm = band(insn, 0x7ff)
    return format("allocframe(#%d)", lshift(imm, 3))
  end

  -- Deallocframe
  if band(insn, 0xff000000) == 0x90000000 and band(insn, 0x00e00000) == 0 then
    return "deallocframe"
  end

  -- Default: unknown instruction
  return format(".word 0x%08x", insn)
end

------------------------------------------------------------------------------
-- Disassembly engine
------------------------------------------------------------------------------

local function disass_ins(ctx)
  local pos = ctx.pos
  local b0, b1, b2, b3 = byte(ctx.code, pos+1, pos+4)
  if not (b0 and b1 and b2 and b3) then
    ctx.pos = pos + 4
    return
  end
  local insn = bor(b0, lshift(b1, 8), lshift(b2, 16), lshift(b3, 24))
  local result = decode_insn(ctx, insn)

  local hex = tohex(insn, 8)
  local addr = format("%08x", ctx.addr + pos)

  -- Check for symbol
  if ctx.symtab and ctx.symtab[ctx.addr + pos] then
    ctx.out(format("%s <%s>:\n", addr, ctx.symtab[ctx.addr + pos]))
  end

  ctx.out(format("%s  %s  %s\n", addr, hex, result))
  ctx.pos = pos + 4
end

------------------------------------------------------------------------------
-- Public interface
------------------------------------------------------------------------------

-- Disassemble a block of code.
local function disass_block(ctx, ofs, len)
  if not ofs then ofs = 0 end
  local stop = len and ofs+len or #ctx.code
  ctx.pos = ofs
  ctx.rel = nil
  while ctx.pos < stop do disass_ins(ctx) end
end

-- Extended API: create a disassembler context. Then call ctx:disass(ofs, len).
local function create_(code, addr, out)
  local ctx = {}
  ctx.code = code
  ctx.addr = addr or 0
  ctx.out = out or io.write
  ctx.symtab = {}
  ctx.disass = disass_block
  ctx.hexdump = 8
  return ctx
end

-- Simple API: disassemble code (a string) at address and output via out.
local function disass_(code, addr, out)
  create_(code, addr, out):disass()
end

-- Return register name for RID.
local function regname_(r)
  if r < 32 then return map_gpr[r] end
  if r < 36 then return map_pred[r - 32] end
  return "r"..r
end

-- Public module functions.
module(...)

create = create_
disass = disass_
regname = regname_
