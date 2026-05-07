------------------------------------------------------------------------------
-- DynASM Hexagon module.
--
-- Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
-- Released under the MIT license. See dynasm.lua for full copyright notice.
------------------------------------------------------------------------------

-- Module information:
local _info = {
  arch =	"hexagon",
  description =	"DynASM Hexagon module",
  version =	"1.3.0",
  vernum =	 10300,
  release =	"2025-05-02",
  author =	"Qualcomm Technologies, Inc.",
  license =	"MIT",
}

-- Exported glue functions for the arch-specific module.
local _M = { _info = _info }

-- Cache library functions.
local tonumber, pairs, ipairs = tonumber, pairs, ipairs
local assert, setmetatable = assert, setmetatable
local _s = string
local sub, format = _s.sub, _s.format
local match, gmatch = _s.match, _s.gmatch
local concat, sort = table.concat, table.sort
local bit = bit or require("bit")
local band, shl, shr, sar = bit.band, bit.lshift, bit.rshift, bit.arshift
local bor, bxor, tohex = bit.bor, bit.bxor, bit.tohex

-- Inherited tables and callbacks.
local g_opt, g_arch
local wline, werror, wfatal, wwarn

-- Action name list.
-- CHECK: Keep this in sync with the C code!
local action_names = {
  "STOP", "SECTION", "ESC", "REL_EXT",
  "ALIGN", "REL_LG", "LABEL_LG",
  "REL_PC", "LABEL_PC",
  "IMM", "IMMEXT",
}

-- Maximum number of section buffer positions for dasm_put().
-- CHECK: Keep this in sync with the C code!
local maxsecpos = 25 -- Keep this low, to avoid excessively long C lines.

-- Action name -> action number.
local map_action = {}
for n,name in ipairs(action_names) do
  map_action[name] = n-1
end

-- Action list buffer.
local actlist = {}

-- Argument list for next dasm_put(). Start with offset 0 into action list.
local actargs = { 0 }

-- Current number of section buffer positions for dasm_put().
local secpos = 1

------------------------------------------------------------------------------

-- Dump action names and numbers.
local function dumpactions(out)
  out:write("DynASM encoding engine action codes:\n")
  for n,name in ipairs(action_names) do
    local num = map_action[name]
    out:write(format("  %-10s %02X  %d\n", name, num, num))
  end
  out:write("\n")
end

-- Write action list buffer as a huge static C array.
local function writeactions(out, name)
  local nn = #actlist
  if nn == 0 then nn = 1; actlist[0] = map_action.STOP end
  out:write("static const unsigned int ", name, "[", nn, "] = {\n")
  for i = 1,nn-1 do
    assert(out:write("0x", tohex(actlist[i]), ",\n"))
  end
  assert(out:write("0x", tohex(actlist[nn]), "\n};\n\n"))
end

------------------------------------------------------------------------------

-- Add word to action list.
local function wputxw(n)
  assert(n >= 0 and n <= 0xffffffff and n % 1 == 0, "word out of range")
  actlist[#actlist+1] = n
end

-- Add action to list with optional arg. Advance buffer pos, too.
local function waction(action, val, a, num)
  local w = assert(map_action[action], "bad action name `"..action.."'")
  wputxw(0xff000000 + w * 0x10000 + (val or 0))
  if a then actargs[#actargs+1] = a end
  if a or num then secpos = secpos + (num or 1) end
end

-- Flush action list (intervening C code or buffer pos overflow).
local function wflush(term)
  if #actlist == actargs[1] then return end -- Nothing to flush.
  if not term then waction("STOP") end -- Terminate action list.
  wline(format("dasm_put(Dst, %s);", concat(actargs, ", ")), true)
  actargs = { #actlist } -- Actionlist offset is 1st arg to next dasm_put().
  secpos = 1 -- The actionlist offset occupies a buffer position, too.
end

-- Put escaped word.
local function wputw(n)
  if n >= 0xff000000 then waction("ESC") end
  wputxw(n)
end

-- Reserve position for word.
local function wpos()
  local pos = #actlist+1
  actlist[pos] = ""
  return pos
end

-- Store word to reserved position.
local function wputpos(pos, n)
  assert(n >= 0 and n <= 0xffffffff and n % 1 == 0, "word out of range")
  actlist[pos] = n
end

------------------------------------------------------------------------------

-- Global label name -> global label number. With auto assignment on 1st use.
local next_global = 20
local map_global = setmetatable({}, { __index = function(t, name)
  if not match(name, "^[%a_][%w_]*$") then werror("bad global label") end
  local n = next_global
  if n > 2047 then werror("too many global labels") end
  next_global = n + 1
  t[name] = n
  return n
end})

-- Dump global labels.
local function dumpglobals(out, lvl)
  local t = {}
  for name, n in pairs(map_global) do t[n] = name end
  out:write("Global labels:\n")
  for i=20,next_global-1 do
    out:write(format("  %s\n", t[i]))
  end
  out:write("\n")
end

-- Write global label enum.
local function writeglobals(out, prefix)
  local t = {}
  for name, n in pairs(map_global) do t[n] = name end
  out:write("enum {\n")
  for i=20,next_global-1 do
    out:write("  ", prefix, t[i], ",\n")
  end
  out:write("  ", prefix, "_MAX\n};\n")
end

-- Write global label names.
local function writeglobalnames(out, name)
  local t = {}
  for name, n in pairs(map_global) do t[n] = name end
  out:write("static const char *const ", name, "[] = {\n")
  for i=20,next_global-1 do
    out:write("  \"", t[i], "\",\n")
  end
  out:write("  (const char *)0\n};\n")
end

------------------------------------------------------------------------------

-- Extern label name -> extern label number. With auto assignment on 1st use.
local next_extern = 0
local map_extern_ = {}
local map_extern = setmetatable({}, { __index = function(t, name)
  -- No restrictions on the name for now.
  local n = next_extern
  if n > 2047 then werror("too many extern labels") end
  next_extern = n + 1
  t[name] = n
  map_extern_[n] = name
  return n
end})

-- Dump extern labels.
local function dumpexterns(out, lvl)
  out:write("Extern labels:\n")
  for i=0,next_extern-1 do
    out:write(format("  %s\n", map_extern_[i]))
  end
  out:write("\n")
end

-- Write extern label names.
local function writeexternnames(out, name)
  out:write("static const char *const ", name, "[] = {\n")
  for i=0,next_extern-1 do
    out:write("  \"", map_extern_[i], "\",\n")
  end
  out:write("  (const char *)0\n};\n")
end

------------------------------------------------------------------------------

-- Arch-specific maps.

-- Ext. register name -> int. name.
local map_archdef = {
  sp = "r29", fp = "r30", lr = "r31",
}

-- Int. register name -> ext. name.
local map_reg_rev = { r29 = "sp", r30 = "fp", r31 = "lr" }

local map_type = {}		-- Type name -> { ctype, reg }
local ctypenum = 0		-- Type number (for Dt... macros).

-- Reverse defines for registers.
function _M.revdef(s)
  return map_reg_rev[s] or s
end

------------------------------------------------------------------------------

-- Hexagon instruction encoding helpers.
-- See https://docs.qualcomm.com/doc/80-N2040-60/ for encoding details.
--
-- Immediate scatter class IDs (encoded in low 5 bits of IMM action value).
local SCATTER_CONTIG   = 0
local SCATTER_CB9321   = 1  -- A2_addi
local SCATTER_5E87CE   = 2  -- A2_tfrsi
local SCATTER_140C83   = 3  -- andir/orir/subri/cmpeqi/cmpgti
local SCATTER_C0CDDE   = 4  -- cmpgtui
local SCATTER_LOAD     = 5  -- load instructions
local SCATTER_STORE    = 6  -- store instructions

------------------------------------------------------------------------------

-- Template strings for Hexagon instructions.
--
-- Format: 8-char hex opcode (with packet parse bits pre-set) + template chars.
--
-- Template characters for operand parsing:
--   D = Rd destination GPR
--   S = Rs source GPR
--   T = Rt source GPR
--   d = Rdd destination register pair
--   s = Rss source register pair
--   t = Rtt source register pair
--   P = Pd destination predicate
--   Q = Pu source predicate
--   I = signed 16-bit immediate (A2_addi)
--   J = signed 16-bit immediate (A2_tfrsi)
--   i = signed 10-bit immediate (andir/orir/subri/cmpeqi/cmpgti)
--   U = unsigned 9-bit immediate (cmpgtui)
--   B = PC-relative branch label (unconditional, 22-bit)
--   K = PC-relative branch label (conditional, 15-bit)
--   E = constant extender immediate (26-bit, scaled by 64)
--   A = allocframe immediate (11-bit unsigned, scaled by 8)
--   1 = load byte displacement (scale=0, signed 11-bit)
--   2 = load half displacement (scale=1, signed 12-bit)
--   3 = load word displacement (scale=2, signed 13-bit)
--   4 = load double displacement (scale=3, signed 14-bit)
--   5 = store byte displacement (scale=0, signed 11-bit)
--   6 = store half displacement (scale=1, signed 12-bit)
--   7 = store word displacement (scale=2, signed 13-bit)
--   8 = store double displacement (scale=3, signed 14-bit)
--   = = re-use previous parameter

local map_op = {
  -- ALU32 3-operand register-register.
  add_3 =	"f300c000DST",	-- A2_add
  sub_3 =	"f320c000DTS",	-- A2_sub (reversed source order)
  and_3 =	"f100c000DST",	-- A2_and
  or_3 =	"f120c000DST",	-- A2_or
  xor_3 =	"f160c000DST",	-- A2_xor

  -- Multiply.
  mpyi_3 =	"ed00c000DST",	-- M2_mpyi
  mpy_3 =	"e500c000dST",	-- M2_dpmpyss_s0

  -- ALU32 register-immediate.
  addi_3 =	"b000c000DSI",	-- A2_addi
  andir_3 =	"7600c000DSi",	-- A2_andir
  orir_3 =	"7680c000DSi",	-- A2_orir
  subri_3 =	"7640c000DSi",	-- A2_subri

  -- ALU32 2-operand.
  tfr_2 =	"7060c000DS",	-- A2_tfr
  tfrsi_2 =	"7800c000DJ",	-- A2_tfrsi
  tfrsi32_2 =	"7800c000DL",	-- A2_tfrsi + mandatory constant extender
  nop_0 =	"7f00c000",	-- A2_nop

  -- Compare register-register.
  cmpeq_3 =	"f200c000PST",	-- C2_cmpeq
  cmpgt_3 =	"f240c000PST",	-- C2_cmpgt
  cmpgtu_3 =	"f260c000PST",	-- C2_cmpgtu

  -- Compare register-immediate.
  cmpeqi_3 =	"7500c000PSi",	-- C2_cmpeqi
  cmpgti_3 =	"7540c000PSi",	-- C2_cmpgti
  cmpgtui_3 =	"7580c000PSU",	-- C2_cmpgtui

  -- Load instructions.
  loadri_2 =	"9180c000D3",	-- L2_loadri_io
  loadrd_2 =	"91c0c000d4",	-- L2_loadrd_io
  loadrb_2 =	"9100c000D1",	-- L2_loadrb_io
  loadrub_2 =	"9120c000D1",	-- L2_loadrub_io
  loadrh_2 =	"9140c000D2",	-- L2_loadrh_io
  loadruh_2 =	"9160c000D2",	-- L2_loadruh_io

  -- Store instructions.
  storeri_2 =	"a180c0007T",	-- S2_storeri_io
  storerd_2 =	"a1c0c0008t",	-- S2_storerd_io
  storerb_2 =	"a100c0005T",	-- S2_storerb_io
  storerh_2 =	"a140c0006T",	-- S2_storerh_io

  -- Branch instructions.
  jump_1 =	"5800c000B",	-- J2_jump
  call_1 =	"5a00c000B",	-- J2_call
  jumpr_1 =	"5280c000S",	-- J2_jumpr
  callr_1 =	"50a0c000S",	-- J2_callr
  jumpt_2 =	"5c00c000QK",	-- J2_jumpt
  jumpf_2 =	"5c20c000QK",	-- J2_jumpf

  -- Constant extender.
  immext_1 =	"0000c000E",	-- A4_ext

  -- Register pair operations.
  combinew_3 =	"f500c000dST",	-- A2_combinew
  dfadd_3 =	"e800c060dst",	-- F2_dfadd

  -- Frame operations.
  allocframe_2 =	"a080c000SA",	-- S2_allocframe
  deallocframe_2 =	"9000c000dS",	-- L2_deallocframe

  -- Shift register-register.
  asl_3 =	"c640c080DST",	-- S2_asl_r_r
  asr_3 =	"c640c000DST",	-- S2_asr_r_r
  lsr_3 =	"c640c040DST",	-- S2_lsr_r_r

  -- Shift register-immediate.
  asli_3 =	"8c00c040DSF",	-- S2_asl_i_r
  asri_3 =	"8c00c000DSF",	-- S2_asr_i_r
  lsri_3 =	"8c00c020DSF",	-- S2_lsr_i_r
}

------------------------------------------------------------------------------

-- Parse a GPR name (r0-r31) and return the register number.
local function parse_gpr(expr)
  local tname, ovreg = match(expr, "^([%w_]+):(r[1-3]?[0-9])$")
  local tp = map_type[tname or expr]
  if tp then
    local reg = ovreg or tp.reg
    if not reg then
      werror("type `"..(tname or expr).."' needs a register override")
    end
    expr = reg
  end
  local r = match(expr, "^r([1-3]?[0-9])$")
  if r then
    r = tonumber(r)
    if r <= 31 then return r, tp end
  end
  werror("bad register name `"..expr.."'")
end

-- Parse a register pair name and return the even register number.
-- Accepts: d0-d15 or r1:r0 ... r31:r30
local function parse_regpair(expr)
  -- Try d0-d15 form.
  local d = match(expr, "^d([0-9]+)$")
  if d then
    d = tonumber(d)
    if d <= 15 then return d * 2 end	-- Return even reg number.
  end
  -- Try r(2n+1):r(2n) form.
  local rhi, rlo = match(expr, "^r([1-3]?[0-9]):r([1-3]?[0-9])$")
  if rhi and rlo then
    rhi = tonumber(rhi)
    rlo = tonumber(rlo)
    if rlo <= 30 and rhi == rlo + 1 and rlo % 2 == 0 then
      return rlo	-- Return even reg number.
    end
  end
  werror("bad register pair name `"..expr.."'")
end

-- Parse a predicate register name (p0-p3).
local function parse_predreg(expr)
  local p = match(expr, "^p([0-3])$")
  if p then return tonumber(p) end
  werror("bad predicate register name `"..expr.."'")
end

-- Parse an immediate operand, stripping the optional # prefix.
-- Returns the immediate value shifted into position, or 0 if an action was
-- emitted for a symbolic expression.

local function parse_imm(imm, bits, shift, scale, signed, scatter)
  imm = match(imm, "^#(.*)$") or imm
  local n = tonumber(imm)
  if n then
    local m = sar(n, scale)
    if shl(m, scale) == n then
      if signed then
	local s = sar(m, bits-1)
	if s == 0 then return shl(m, shift)
	elseif s == -1 then return shl(m + shl(1, bits), shift) end
      else
	if sar(m, bits) == 0 then return shl(m, shift) end
      end
    end
    werror("out of range immediate `"..imm.."'")
  elseif match(imm, "^[rpd]([1-3]?[0-9])$") or
	 match(imm, "^([%w_]+):([rpd][1-3]?[0-9])$") then
    werror("expected immediate operand, got register")
  else
    waction("IMM",
	    (signed and 32768 or 0)+shl(scale, 10)+shl(bits, 5)+(scatter or 0),
	    imm)
    return 0
  end
end

-- Hexagon immediate bit scattering.
-- See https://docs.qualcomm.com/doc/80-N2040-60/ for encoding details.

-- SCATTER_CB9321 (class 1): A2_addi
local function scatter_cb9321(n)
  local lo9 = band(n, 0x1ff)
  local hi7 = band(shr(n, 9), 0x7f)
  return shl(hi7, 21) + shl(lo9, 5)
end

-- SCATTER_5E87CE (class 2): A2_tfrsi
local function scatter_5e87ce(n)
  local lo9 = band(n, 0x1ff)
  local mid5 = band(shr(n, 9), 0x1f)
  local hi2 = band(shr(n, 14), 0x3)
  return shl(hi2, 22) + shl(mid5, 16) + shl(lo9, 5)
end

-- SCATTER_140C83 (class 3): andir/orir/subri/cmpeqi/cmpgti
local function scatter_140c83(n)
  local lo9 = band(n, 0x1ff)
  local hi1 = band(shr(n, 9), 0x1)
  return shl(hi1, 21) + shl(lo9, 5)
end

-- SCATTER_C0CDDE (class 4): cmpgtui
local function scatter_c0cdde(n)
  return shl(band(n, 0x1ff), 5)
end

-- SCATTER_LOAD (class 5): all load instructions.
local function scatter_load(n)
  local lo9 = band(n, 0x1ff)
  local hi2 = band(shr(n, 9), 0x3)
  return shl(hi2, 25) + shl(lo9, 5)
end

-- SCATTER_STORE (class 6): all store instructions.
local function scatter_store(n)
  local lo8 = band(n, 0xff)
  local mid1 = band(shr(n, 8), 0x1)
  local hi2 = band(shr(n, 9), 0x3)
  return shl(hi2, 25) + shl(mid1, 13) + lo8
end

-- Pending constant extender state for auto-extension.
-- When a compile-time constant is too large for the instruction's immediate
-- field, we auto-emit a constant extender (A4_ext).  The extender word is
-- stored here and inserted before the instruction by the template handler.
local pending_ext = false
local pending_ext_word = 0
-- Pending IMMEXT action for runtime values that need a constant extender.
-- Set by parse_imm_scattered when the immediate is a C expression.
local pending_immext = false
local pending_immext_val = 0
local pending_immext_expr = nil
-- Trampoline state for far conditional branches to global labels.
-- Hexagon conditional branches only have +-64KB range, but global labels
-- may be farther.  We emit: inverted_cond_branch +8; jump ->target.
local pending_trampoline = false
local pending_trampoline_m = 0
local pending_trampoline_s = nil

-- Build a constant extender word for value n (already 32-bit).
local function build_ext_word(n)
  local upper = band(n, 0xFFFFFFC0)
  local hi12 = band(shr(upper, 20), 0xFFF)
  local lo14 = band(shr(upper, 6), 0x3FFF)
  return bor(shl(hi12, 16) + lo14, 0x4000)
end

-- Helper: parse, range-check, sign-extend, and scatter an immediate.
-- Auto-emits a constant extender when the value exceeds the field width.
local function parse_imm_scattered(imm, bits, scale, signed, scatter_fn, scatter_id)
  imm = match(imm, "^#(.*)$") or imm
  local n = tonumber(imm)
  if n then
    local m = sar(n, scale)
    if shl(m, scale) ~= n then
      werror("misaligned immediate `"..imm.."'")
    end
    -- Check if the value fits in the instruction's immediate field.
    local in_range
    if signed then
      local s = sar(m, bits-1)
      in_range = (s == 0 or s == -1)
    else
      in_range = (sar(m, bits) == 0)
    end
    if in_range then
      -- Value fits: scatter directly into instruction field.
      if signed and sar(m, bits-1) == -1 then
	return scatter_fn(band(m, shl(1, bits)-1))
      else
	return scatter_fn(m)
      end
    else
      -- Value does not fit: auto-emit constant extender.
      -- With an extender, the instruction's field provides only the lower
      -- 6 bits of the final value (regardless of the field's normal width).
      pending_ext = true
      pending_ext_word = build_ext_word(n)
      local lo6 = band(n, 0x3F)
      return scatter_fn(lo6)
    end
  elseif match(imm, "^[rpd]([1-3]?[0-9])$") or
	 match(imm, "^([%w_]+):([rpd][1-3]?[0-9])$") then
    werror("expected immediate operand, got register")
  else
    waction("IMM",
	    (signed and 32768 or 0)+shl(scale, 10)+shl(bits, 5)+scatter_id,
	    imm)
    return 0
  end
end

-- Convenience wrappers for each instruction class.

local function parse_imm_s16_cb9321(imm)
  return parse_imm_scattered(imm, 16, 0, true, scatter_cb9321, SCATTER_CB9321)
end

local function parse_imm_s16_5e87ce(imm)
  return parse_imm_scattered(imm, 16, 0, true, scatter_5e87ce, SCATTER_5E87CE)
end

local function parse_imm_s10_140c83(imm)
  return parse_imm_scattered(imm, 10, 0, true, scatter_140c83, SCATTER_140C83)
end

local function parse_imm_u9_c0cdde(imm)
  return parse_imm_scattered(imm, 9, 0, false, scatter_c0cdde, SCATTER_C0CDDE)
end

-- Parse a load/store displacement: #imm(Rs) or (Rs) or Rs
local function parse_disp(disp, is_store, scale, bits)
  local scatter_fn = is_store and scatter_store or scatter_load
  local scatter_id = is_store and SCATTER_STORE or SCATTER_LOAD
  local imm, reg = match(disp, "^(.*)%(([%w_:]+)%)$")
  if imm then
    local r = shl(parse_gpr(reg), 16)
    if imm == "" or imm == "#" then
      return r -- Zero offset.
    end
    imm = match(imm, "^#(.*)$") or imm
    local extname = match(imm, "^extern%s+(%S+)$")
    if extname then
      waction("REL_EXT", map_extern[extname], nil, 1)
      return r
    else
      return r + parse_imm_scattered(imm, bits, scale, true,
				     scatter_fn, scatter_id)
    end
  end
  -- Try plain register (zero offset).
  local reg, tailr = match(disp, "^([%w_:]+)%s*(.*)$")
  if reg then
    if tailr == "" then
      local r, tp = parse_gpr(reg)
      if tp then
	return shl(r, 16)
      end
      return shl(r, 16) -- Plain register, zero offset.
    else
      local r, tp = parse_gpr(reg)
      if tp then
	waction("IMM",
		32768+shl(scale, 10)+shl(bits, 5)+scatter_id,
		format(tp.ctypefmt, tailr))
	return shl(r, 16)
      end
    end
  end
  werror("bad displacement `"..disp.."'")
end

local function parse_label(label, def)
  local prefix = sub(label, 1, 2)
  -- =>label (pc label reference)
  if prefix == "=>" then
    return "PC", 0, sub(label, 3)
  end
  -- ->name (global label reference)
  if prefix == "->" then
    return "LG", map_global[sub(label, 3)]
  end
  if def then
    -- [1-9] (local label definition)
    if match(label, "^[1-9]$") then
      return "LG", 10+tonumber(label)
    end
  else
    -- [<>][1-9] (local label reference)
    local dir, lnum = match(label, "^([<>])([1-9])$")
    if dir then -- Fwd: 1-9, Bkwd: 11-19.
      return "LG", lnum + (dir == ">" and 0 or 10)
    end
    -- extern label (extern label reference)
    local extname = match(label, "^extern%s+(%S+)$")
    if extname then
      return "EXT", map_extern[extname]
    end
  end
  werror("bad label `"..label.."'")
end

------------------------------------------------------------------------------

-- Handle opcodes defined with template strings.
map_op[".template__"] = function(params, template, nparams)
  if not params then return sub(template, 9) end
  local op = tonumber(sub(template, 1, 8), 16)
  local n = 1

  -- Limit number of section buffer positions used by a single dasm_put().
  -- A single opcode needs a maximum of 3 positions (ins + extender + imm).
  if secpos+3 > maxsecpos then wflush() end
  local pos = wpos()

  -- Process each character.
  for p in gmatch(sub(template, 9), ".") do
    local q = params[n]
    if p == "D" then
      op = op + parse_gpr(q); n = n + 1
    elseif p == "S" then
      op = op + shl(parse_gpr(q), 16); n = n + 1
    elseif p == "T" then
      op = op + shl(parse_gpr(q), 8); n = n + 1
    elseif p == "d" then
      op = op + parse_regpair(q); n = n + 1
    elseif p == "s" then
      op = op + shl(parse_regpair(q), 16); n = n + 1
    elseif p == "t" then
      op = op + shl(parse_regpair(q), 8); n = n + 1
    elseif p == "P" then
      op = op + parse_predreg(q); n = n + 1
    elseif p == "Q" then
      op = op + shl(parse_predreg(q), 8); n = n + 1
    elseif p == "I" then
      op = op + parse_imm_s16_cb9321(q); n = n + 1
    elseif p == "J" then
      op = op + parse_imm_s16_5e87ce(q); n = n + 1
    elseif p == "L" then
      local imm = match(q, "^#(.*)$") or q
      local n_val = tonumber(imm)
      if n_val then
	-- Compile-time constant: use pending_ext mechanism.
	pending_ext = true
	pending_ext_word = build_ext_word(n_val)
	op = op + scatter_5e87ce(band(n_val, 0x3F))
      else
	-- Runtime C expression: use pending_ext + pending_immext.
	pending_ext = true
	pending_ext_word = 0x00004000	-- Parse bits 01 (non-end, non-duplex).
	pending_immext = true
	pending_immext_val = 0x0800 + shl(16, 5) + SCATTER_5E87CE
	pending_immext_expr = imm
      end
      n = n + 1
    elseif p == "i" then
      op = op + parse_imm_s10_140c83(q); n = n + 1
    elseif p == "U" then
      op = op + parse_imm_u9_c0cdde(q); n = n + 1
    elseif p == "1" then
      op = op + parse_disp(q, false, 0, 11); n = n + 1
    elseif p == "2" then
      op = op + parse_disp(q, false, 1, 11); n = n + 1
    elseif p == "3" then
      op = op + parse_disp(q, false, 2, 11); n = n + 1
    elseif p == "4" then
      op = op + parse_disp(q, false, 3, 11); n = n + 1
    elseif p == "5" then
      op = op + parse_disp(q, true, 0, 11); n = n + 1
    elseif p == "6" then
      op = op + parse_disp(q, true, 1, 11); n = n + 1
    elseif p == "7" then
      op = op + parse_disp(q, true, 2, 11); n = n + 1
    elseif p == "8" then
      op = op + parse_disp(q, true, 3, 11); n = n + 1
    elseif p == "B" then
      local mode, m, s = parse_label(q, false)
      waction("REL_"..mode, m, s, 1)
      n = n + 1
    elseif p == "K" then
      local mode, m, s = parse_label(q, false)
      if mode == "LG" and m >= 20 then
	-- Global label: use trampoline (inverted branch + unconditional jump).
	op = bxor(op, 0x00200000)
	op = bor(op, 0x04)
	pending_trampoline = true
	pending_trampoline_m = m
	pending_trampoline_s = s
      else
	waction("REL_"..mode, m + 0x0800, s, 1)
      end
      n = n + 1
    elseif p == "E" then
      op = op + parse_imm(q, 26, 0, 6, false, SCATTER_CONTIG); n = n + 1
    elseif p == "F" then
      op = op + parse_imm(q, 5, 8, 0, false, SCATTER_CONTIG); n = n + 1
    elseif p == "A" then
      op = op + parse_imm(q, 11, 0, 3, false, SCATTER_CONTIG); n = n + 1
    elseif p == "=" then
      n = n - 1 -- Re-use previous parameter for next template char.
    else
      assert(false, "bad template char `"..p.."'")
    end
  end
  if pending_trampoline then
    -- Far conditional branch trampoline: inverted branch + unconditional jump.
    wputpos(pos, op)			-- Inverted cond branch (+8, skip next).
    wputxw(0x5800c000)			-- Unconditional jump template.
    waction("REL_LG", pending_trampoline_m, pending_trampoline_s, 1)
    pending_trampoline = false
  elseif pending_ext then
    -- Auto-emitted constant extender: insert extender word before the
    -- instruction word.  Swap the reserved position (which will hold the
    -- instruction) with the extender, and append the instruction after it.
    wputpos(pos, pending_ext_word)	-- Extender goes at reserved pos.
    wputxw(op)				-- Instruction goes after extender.
    pending_ext = false
    if pending_immext then
      -- Deferred IMMEXT action for runtime values: emit after both
      -- instruction words so the C encoder can patch cp[-2] and cp[-1].
      waction("IMMEXT", pending_immext_val, pending_immext_expr)
      pending_immext = false
    end
  else
    wputpos(pos, op)
  end
end

------------------------------------------------------------------------------

-- Pseudo-opcode to mark the position where the action list is to be emitted.
map_op[".actionlist_1"] = function(params)
  if not params then return "cvar" end
  local name = params[1] -- No syntax check. You get to keep the pieces.
  wline(function(out) writeactions(out, name) end)
end

-- Pseudo-opcode to mark the position where the global enum is to be emitted.
map_op[".globals_1"] = function(params)
  if not params then return "prefix" end
  local prefix = params[1] -- No syntax check. You get to keep the pieces.
  wline(function(out) writeglobals(out, prefix) end)
end

-- Pseudo-opcode to mark the position where the global names are to be emitted.
map_op[".globalnames_1"] = function(params)
  if not params then return "cvar" end
  local name = params[1] -- No syntax check. You get to keep the pieces.
  wline(function(out) writeglobalnames(out, name) end)
end

-- Pseudo-opcode to mark the position where the extern names are to be emitted.
map_op[".externnames_1"] = function(params)
  if not params then return "cvar" end
  local name = params[1] -- No syntax check. You get to keep the pieces.
  wline(function(out) writeexternnames(out, name) end)
end

------------------------------------------------------------------------------

-- Label pseudo-opcode (converted from trailing colon form).
map_op[".label_1"] = function(params)
  if not params then return "[1-9] | ->global | =>pcexpr" end
  if secpos+1 > maxsecpos then wflush() end
  local mode, n, s = parse_label(params[1], true)
  if mode == "EXT" then werror("bad label definition") end
  waction("LABEL_"..mode, n, s, 1)
end

------------------------------------------------------------------------------

-- Pseudo-opcodes for data storage.
map_op[".long_*"] = function(params)
  if not params then return "imm..." end
  for _,p in ipairs(params) do
    local n = tonumber(p)
    if not n then werror("bad immediate `"..p.."'") end
    if n < 0 then n = n + 2^32 end
    wputw(n)
    if secpos+2 > maxsecpos then wflush() end
  end
end

-- Alignment pseudo-opcode.
map_op[".align_1"] = function(params)
  if not params then return "numpow2" end
  if secpos+1 > maxsecpos then wflush() end
  local align = tonumber(params[1])
  if align then
    local x = align
    -- Must be a power of 2 in the range (2 ... 256).
    for i=1,8 do
      x = x / 2
      if x == 1 then
	waction("ALIGN", align-1, nil, 1) -- Action byte is 2**n-1.
	return
      end
    end
  end
  werror("bad alignment")
end

------------------------------------------------------------------------------

-- Pseudo-opcode for (primitive) type definitions (map to C types).
map_op[".type_3"] = function(params, nparams)
  if not params then
    return nparams == 2 and "name, ctype" or "name, ctype, reg"
  end
  local name, ctype, reg = params[1], params[2], params[3]
  if not match(name, "^[%a_][%w_]*$") then
    werror("bad type name `"..name.."'")
  end
  local tp = map_type[name]
  if tp then
    werror("duplicate type `"..name.."'")
  end
  -- Add #type to defines. A bit unclean to put it in map_archdef.
  map_archdef["#"..name] = "sizeof("..ctype..")"
  -- Add new type and emit shortcut define.
  local num = ctypenum + 1
  map_type[name] = {
    ctype = ctype,
    ctypefmt = format("Dt%X(%%s)", num),
    reg = reg,
  }
  wline(format("#define Dt%X(_V) (int)(ptrdiff_t)&(((%s *)0)_V)", num, ctype))
  ctypenum = num
end
map_op[".type_2"] = map_op[".type_3"]

-- Dump type definitions.
local function dumptypes(out, lvl)
  local t = {}
  for name in pairs(map_type) do t[#t+1] = name end
  sort(t)
  out:write("Type definitions:\n")
  for _,name in ipairs(t) do
    local tp = map_type[name]
    local reg = tp.reg or ""
    out:write(format("  %-20s %-20s %s\n", name, tp.ctype, reg))
  end
  out:write("\n")
end

------------------------------------------------------------------------------

-- Set the current section.
function _M.section(num)
  waction("SECTION", num)
  wflush(true) -- SECTION is a terminal action.
end

------------------------------------------------------------------------------

-- Dump architecture description.
function _M.dumparch(out)
  out:write(format("DynASM %s version %s, released %s\n\n",
    _info.arch, _info.version, _info.release))
  dumpactions(out)
end

-- Dump all user defined elements.
function _M.dumpdef(out, lvl)
  dumptypes(out, lvl)
  dumpglobals(out, lvl)
  dumpexterns(out, lvl)
end

------------------------------------------------------------------------------

-- Pass callbacks from/to the DynASM core.
function _M.passcb(wl, we, wf, ww)
  wline, werror, wfatal, wwarn = wl, we, wf, ww
  return wflush
end

-- Setup the arch-specific module.
function _M.setup(arch, opt)
  g_arch, g_opt = arch, opt
end

-- Merge the core maps and the arch-specific maps.
function _M.mergemaps(map_coreop, map_def)
  setmetatable(map_op, { __index = map_coreop })
  setmetatable(map_def, { __index = map_archdef })
  return map_op, map_def
end

return _M

------------------------------------------------------------------------------
