# IMP80 Code Generator Status

## Current State (2026-11-03): x86-64 backend

`imp80c --target x86` emits host assembly that `as` and `gcc` turn into a working
executable. Every declaration is a cell in one `.data` blob at `.Limp80_base`, so a 2900
address is a byte offset from that base, and routine cells are saved and restored around a
call (which is what makes recursion work). The runtime is emitted with the code: `WRITE`,
`NEWLINE`, `PRINTSTRING`, `SPACES`, `READSYMBOL`, `READLINE` and `LPUT`, documented under
"Runtime routines (x86 backend)" below.

`scripts/run-x86-tests.sh`: **103 of 103 checks pass**. `run-routine-tests.sh` (the 2900 path
through the emulator) is at 114 of 114, and `make check` is at exit 0. `string_assign` used to
assert the emulator's absolute `ADDR(S)` (1562) where an x86 address is an offset from
`.Limp80_base` (12); it now checks the stored length and the first four characters, which is
the property the check is for, so both targets assert the same thing.

## Earlier state (2026-10-12, 2900 output) — historical

The code generator in `src/imp80/codegen.c` can now compile IMP80 programs to ICL 2900 assembly language. It generates output that can be assembled by `src/asm2900/asm2900`.

## What Works

### Statements
- **Assignment**: `I = 5` → `LW X'00000005'` / `ST I`
- **Expression assignment**: `J = I + 3` → evaluates constant expr at compile time
- **IF/ELSE**: `%IF cond %THEN ... %ELSE ... %FINISH` → generates conditional jumps
- **WHILE loops**: `%WHILE cond %CYCLE ... %REPEAT` → generates loop with conditional exit
- **UNTIL loops**: `%UNTIL cond %CYCLE ... %REPEAT` tests *after* the body, so the body always
  runs once and the iteration that satisfies the test is part of its work — imp8004's line reader
  stores its terminating NL that way. `check until_prefix` pins the difference from the pre-test
  form on both backends.
- **STOP**: `%STOP` → `STOP`
- **CALL**: `NAME(...)` → emits `! call NAME (not yet emitted)` comment

### Expressions
- Integer literals: `5`, `10`, `X'10'` → `LW X'value'`
- Simple variable references: `I`, `J` → `LW I`
- Constant folding: `I + 3` where I=5 → `LW X'00000008'` (computed at compile time)
- Note: only constant folding for integer literals; variable expressions not yet supported

### Program Structure
- Skips `%ROUTINE` headers (just parses the body)
- Handles `%END` as routine end
- Skips declarations (`%INTEGER`, `%RECORD`, etc.)

## What Doesn't Work Yet

### Missing Features
1. **No real instruction encoding**: We emit pseudo-instructions (LW, ST, J, JNZ, STOP) that asm2900 doesn't recognize. Need to backport encoders from asm2900.
2. **No symbol table**: Variable names are passed through as-is to assembly, but they need to be defined as labels or EQUs.
3. **No type handling**: All variables are assumed to be integers stored at labels.
4. **No scope handling**: All variables are global.
5. **No parameter passing**: Routine calls are just comments.
6. **No record/array support**: Can't handle `RECORD` or `ARRAY` types.
7. **Conditional expressions**: `J > 0` in `%IF` is not evaluated; just generates unconditional jump logic.

### Known Limitations
- The `LW` pseudo-instruction needs to be replaced with real `LDA`/`LDB`/`LSS` instructions
- The `ST` pseudo-instruction needs to be replaced with real `ST`/ `STB`/ etc.
- The `J`/`JNZ` pseudo-instructions need to use real `JCC`/`JAT`/`JAF` encoding
- `STOP` is not a real 2900 instruction (should be `IDLE` or similar)

## Testing

### Simple Test
```
I = 5
J = I + 3
K = 10
%STOP
```

Generates:
```
       CODE
       LW      X'00000005'
       ST     I
       LW     I
       ST     J
       LW      X'0000000a'
       ST     K
       STOP   
       END
```

### IF Test
```
I = 5
J = I + 3
%IF J > 0 %THEN
  K = 10
%ELSE
  K = 0
%FINISH
%STOP
```

Note: The IF condition `J > 0` is not evaluated; the generated code always takes the THEN branch. This is a placeholder until expression evaluation is implemented.

### Real Program Test
The compiler successfully processes `cfix7as.imp` (941 lines, 693 statements) and generates assembly. Most statements are routine calls that generate `! call NAME (not yet emitted)` comments.

## Next Steps

1. **Backport instruction encoders** from `src/asm2900/optab.c` and `src/asm2900/operand.c`
   - Replace LW with LDA/LDB/LSS instructions
   - Replace ST with ST/STB instructions  
   - Replace J/JNZ with JCC/JAT/JAF instructions
   - Add proper label definitions

2. **Add symbol table**
   - Track variable declarations
   - Generate labels for variables
   - Handle scopes (routine-local vs global)

3. **Add type system**
   - Handle INTEGER, REAL, LONGREAL types
   - Generate appropriate instructions for each type
   - Handle record and array descriptors

4. **Add parameter passing**
   - Implement CALL statement codegen
   - Handle argument passing conventions

5. **Verify against asm2900**
   - Compile a test program
   - Assemble with asm2900
   - Verify the binary output

## `%RESULT` leaves the function (both backends)

`%RESULT = e` stores `e` in the function's result and then returns, like `%RETURN`. The
x86 emitter does this in `case ST_RESULT` (store, then `ret`); the 2900 emitter stores and
then jumps to the routine's `<name>_EXIT` label, which is where its `EXIT` instruction sits.

This matters because EMAS' own message table is an `%IF` chain of `%RESULT` with the
default last (`emas_message.imp`, and `message_table.imp` taken from it): each `%IF …
%THEN %RESULT="…"` must leave the function, otherwise the trailing `%RESULT=""` overwrites
the message that was chosen and every call returns an empty string. That was exactly the
2900 behaviour until the return was added; the x86 backend already returned.

`%RESULT` outside a function still reports `%RESULT outside an INTEGERFN routine` and emits
no store, so no return is taken from that error path.

## Exponentiation (`**`, `****`)

Both backends compile power; only the loop differs.

- `**` (and the long-real spelling `****`) has its own precedence level, tighter than `*`
  and `/`, and is right-associative, so `2**3**2` is `2**(3**2)`. An exponent of zero or
  below gives 1.
- A constant exponent is folded while parsing (`apply_op`), so a `%CONST` value may use it.
- **x86**: square-and-multiply. The result accumulates in `%edx`, the base is squared in
  place and the exponent loses one bit per pass, so `2**40` costs six multiplications. A
  zero or negative exponent leaves through the `jle` before the first pass.
- **2900**: a countdown loop (`compile_pow`). The base and the running product sit in
  `IMPTMP` cells reserved past the current `temp_depth` (a 64-bit value takes a pair of
  adjacent words) and the count is the exponent's low word; the loop multiplies, decrements
  and repeats until the count is zero. A zero or negative count skips the loop, leaving 1.
  The cells are registered with `add_known` because `compile_load_expr` checks that a name
  was declared.
- A 32-bit constant whose sign bit is set (`-2`, `X'FFFFFFFE'`) is widened with `cltq`
  after the `movl` that loads it (x86). Without that, `movl` cleared the upper half of
  `%rax` and the value became +4294967294 in a 64-bit context, which turned `5 ** -2` into
  an exponent of about four billion.

`pow64` is a check in both suites: `387420616 / 256`.

## Runtime routines (x86 backend)

### Storage model these routines rely on

- `.Limp80_base` is the start of one `.data` blob; a 2900 address is a byte offset from it
  (`ADDR(x)` is a label difference). Words are stored big-endian, as the 2900 stores them,
  so byte access and `INTEGER(addr)` agree with the emulator.
- `%STRING(n)` is inline: the header word (length in its top byte) at +0 and the characters
  from +4.
- The `IMP…` cells below (command line, `LPUT` buffer and descriptor) are reached by label
  only, never by a 2900 address, so adding them moved no program cell.

These are emitted as assembly by `xg_emit_runtime` / `xg_emit_lput` in
`src/imp80/codegen.c`, next to the generated code, so a compiled program needs no
library. Names beginning `IMP` are the runtime's own cells and are reached by label,
never by a 2900 address, so they do not shift any program cell.

### WRITE, NEWLINE, PRINTSTRING, SPACES

| Native | Arguments | Behaviour |
|---|---|---|
| `WRITE(value, width)` | value in `%edi`, field width in `%esi` | Writes the value in decimal, right-justified in `width` positions: signed, the sign counting as one of them, padded on the left with spaces, no trailing newline. A value needing more positions than the field uses them all, and `width` 0 pads nothing — the form the test harness appends, so its expected output stays minimal. |
| `NEWLINE` | none | Writes one `\n` (byte 10). |
| `PRINTSTRING(addr)` | a 2900 address in `%edi` | Reads the descriptor header word at `base+addr`, takes its length as the second byte (`>> 8 & 0xFF`), and writes exactly that many bytes from `addr+4`. No newline; the length stored in the descriptor decides, not the literal's length. |
| `SPACES(n)` | n in `%edi` | Writes n space bytes, one `write` syscall per space. `n <= 0` writes nothing. |
| `READSYMBOL(dst)` | descriptor address in `%edi`, capacity in `%esi` | Skips blanks, tabs, CR and newline, then copies characters up to the next blank/newline, keeping at most `cap` of them, and sets the descriptor's length. When the buffer fills, the rest of the symbol is read and dropped, so the next read starts after the symbol rather than inside it. |
| `READLINE(dst)` | descriptor address in `%edi`, capacity in `%esi` | Copies the rest of the line, dropping the newline (and a CR before it), at most `cap` characters, and sets the length. With a full buffer it keeps reading to the newline so the next read starts on the following line. |
| `CPUTIME` | none | Process CPU time in centiseconds (10 ms), from `clock_gettime(CLOCK_PROCESS_CPUTIME_ID)`. Monotonic, and 0 if the syscall fails. Written without parentheses in most sources, so a bare name is compiled to the same call. |
| `COMREG(n)` | index evaluated at the call site | Word n of `IMP_CREG`, a 64-word host array standing in for the 2900 common registers; an index outside 0..63 reads 0. `COMREG(n) = v` writes it and ignores an out-of-range index. |
| `IOCP(ep, parm)` | `%edi` = order, `%rsi` = parameter address | Order 15 prints a counted record — the form the compiler lists a source line with: the byte at the address is the record's total length and the text is `length-8` bytes from `+8`. Every other order is reported accepted (0) and its parameter block is untouched. As a statement the order is performed; as an expression the value is 0. |

The header encoding is `(length << 8) | 0x1A`, the same one `IMPSETLEN`, `IMPSCPY` and the
literal descriptors use, so a string written by one path prints from another.

The first four write to file descriptor 1 with raw syscalls, so output appears in program
order and nothing is buffered. The input natives read file descriptor 0 through `IMPGETC`,
one byte per `read`, so a program that has read a symbol has consumed exactly that many
bytes; end of input is `-1` and leaves an empty string.

They are wired in two places in `codegen.c`:

- `xg_call_seq` has an explicit native branch for `PRINTSTRING` that generates its argument
  as a string address (`xg_gen_str`). Without it the generic call path evaluates every
  argument as a number, so `PRINTSTRING("COUNT ")` was refused with "a string where a
  number is expected". The other integer natives take their arguments through the shared sequence.
- `READSYMBOL`/`READLINE` have their own branch: `xg_gen_str_dest` yields the destination
  descriptor and its capacity, which go in `%edi`/`%esi` — the same pair the string copy
  routines take. A `%STRINGNAME` argument uses `IMPSTRCAP` for its capacity.
- `xg_maybe_stub` skips all of these (and `LPUT`) when it scans calls, so a program that
  declares them with `%ROUTINESPEC` does not also get a `ret`-only stub of the same name.

### The heap and `%FREE`

A `%RUNTIMEINTEGERARRAY A(0:N)` declaration takes its block from `IMP_HEAP`, an area inside
the data blob, when the declaration runs — at the top level of `%BEGIN` as well as inside a
block, so the top-level statement loop must generate its code and not treat it as data only.

An array-name cell declared without an address (`%<type>ARRAYNAME NAME`) is bound by
`NAME==ARRAY(addr,format)`: the declaration evaluates `addr` and stores it in the cell, so every
`NAME(i)` and `NAME(i)_field` reads the storage it names. The element width stays the one the
declaration gave, and a `%RUNTIMEINTEGERARRAY` takes its heap block instead of an address. Its size is 64 KB plus the block of every runtime
array whose element count is a compile-time constant (capped at 4 MB), so a declaration that
asks for a large constant-bounded array gets a heap that holds it; a bound known only at run
time relies on that floor.

    movl N(%rip), %eax ; bswap %eax     ! hi
    subl $0, %eax                       ! hi - lo
    addl $1, %eax ; imull $4, %eax      ! bytes
    movl IMP_HEAPNEXT(%rip), %ecx       ! base = next free
    movl %ecx, %edx ; addl %eax, %edx   ! end
    cmpl IMP_HEAPEND(%rip), %edx ; jbe ok
    ... exit syscall ...                ! no room: halt silently
 ok: movl %edx, IMP_HEAPNEXT(%rip)      ! next free = end

`A`'s cell holds the block's base address and the word after it its end, so element access is
the array-name path — `A(i)` is `base + (i-lo)*element` — and `ADDR(A)` yields the base.
Blocks are not zeroed: an element read before it is written sees whatever the block held
before.

A 2-D bound (`%RUNTIMEINTEGERARRAY A(0:N,0:M)`) keeps its stride — dim 0's extent, known only
at run time — in a third cell at `+8`. The block is `stride * (M+1) * element` bytes and
`A(i,j)` is `base + ((i-lo0)*stride + (j-lo1))*element`, the layout the 2900 emitter builds
from its `<name>STRIDE` cell. `%FREE` treats such a block like any other.

Blocks are not zeroed: an element read before it is written sees whatever the block held
before.

`%FREE A` gives the block back when it is the *top* of the heap (its end equals
`IMP_HEAPNEXT`) by resetting next-free to the base; a free of any other block leaves the heap
unchanged, exactly as the 2900 emitter's bump-pointer free does. The cell keeps the address it
held, so a block used after `%FREE` reads memory a later declaration may have reassigned. It
now clears the base and end cells instead, and every access path checks the base, so a use
after the free halts the program silently rather than reading stale memory.

`IMP_HEAP`, `IMP_HEAPNEXT` and `IMP_HEAPEND` are emitted with the data blob and initialised at
the start of `main`; they are reached by label and are not part of any program's addressing.
The block of a runtime array with a constant bound is emitted with an immediate count, so
`%RUNTIMEINTEGERARRAY A(0:39999)` needs no bound variable at all.

### `%ON %EVENT` and `%SIGNAL %EVENT`

A block's event handler is `%ON %EVENT <nlist> %START … %FINISH`. Its body is emitted out of
line at the point of the statement, behind a jump, so entry through the block runs none of
it; only a signal reaches it. A body that falls off its end continues at the statement after
the `%ON`, and `%RETURN`/`%RESULT` inside one leaves the routine as usual.

`%SIGNAL %EVENT <n>` compiles to a jump to the innermost handler of the same activation that
lists event `n`, which is the corpus shape:

    %ROUTINE CONST
      %ON %EVENT 1,2 %START      ! overflow, excess resource
        %RETURN                  ! out of line: reached only by a signal
      %FINISH
      …
      %IF ODD %THEN %SIGNAL %EVENT 1

Handlers belong to an activation: the emitter clears its handler stack at routine entry and
rolls it back at the end of each block, so a nested block sees its own handlers and its
parent's, while a called routine sees neither. A signal with no handler here does nothing —
the manual's trace up the stack would unwind the caller's frames, which the host model does
not have. The host also raises no events of its own (there is no overflow trap), so a handler
runs only when the program signals it. The 2900 backend emits neither statement.

### `.`: concatenation or rotate

`.` is a concatenation when an operand is a string, and otherwise IMP80's rotate — the 2900
emitter's `ROT`. The two readings are told apart at the expression's own node: a `.` whose
operands are both numeric is a rotate, so

    J = I . 4               ! 1 rotated left by 4 = 16
    S = "X'".STRHEX(N)      ! a concatenation: an operand is a string

A rotate's count is taken modulo the width (`roll %cl`), and a `%LONGINTEGER` operand rotates
all 64 bits. `check rotate_bits` pins both (`1 . 4` = 16, `X'80000000' . 1` = 1).

An argument of a routine **stub** — a call to a name with no body in the program, as an
`%EXTERNALROUTINESPEC` declares — is generated from the spec's parameter types when a spec is
known, and as a string descriptor when the argument is a string expression and no spec says
otherwise. In `com40s` the call is `OPMESS3(" 0/ ".MESS)` against
`%EXTERNALROUTINE OPMESS3(%STRING(63) TXT)`; in `tape80s` it is `PKMONREC("TAPE(".MODES(MODE)."): ",P)`.
Both used to read as "string concatenation used as a number".

### Ordering strings

`=`, `#` and their negations compare two string descriptors with `IMPSCMP`/`IMPSCMPI`, which
answer only "equal" or not. `<`, `<=`, `>` and `>=` on a string expression go to `IMPSCMPO`,
which returns -1, 0 or 1: the characters are compared one at a time, and when one string is a
prefix of the other the shorter one orders first. The comparison is set as a flag from the
result, so `%IF STRING(ADDR(COM_SUPVSN))<CHOPID` builds a supervisor-id test without converting
either side to a number. The manual gives the rule — `"AB" < "ABC"` and `"AB" < "C"` are
both true — and `check string_ord` pins all four operators plus a false case for each.

### Built-in maps and functions

Three names in the supervisor have no declaration in its chapter: they are entries in the
compiler's own table of built-ins (`imp8004.imp` lists them with their types, `CHARNO` as
`%BYTEINTEGERMAP CHARNO(%STRINGNAME STR,%INTEGER CHARREQD)`, `LENGTHENI` as
`%LONGINTGEREFN LENGTHENI(%INTEGER VAL)`). Each is recognised only when no declaration of
that spelling exists, so a program may define its own.

- `CHARNO(S,n)` is the nth character of `S`, counting from 1: the descriptor address plus
  `4 + n - 1`. It reads as a byte and, on the left of `=`, stores one — the way `STRPRINT`
  fills a formatted field, one character at a time.
- `LENGTHENI(V)` is `V` sign-extended to 64 bits, and the call counts as a long expression so
  `LENGTHENI(V)<<32` keeps the high word it builds.

### Whole-record assignment and `= 0`

`NAME = R` and `NAME <- R` on a record target copy the whole record with `IMPCOPY`, the same
bytes the record-element form moves (`ALLOUTP=P` in `sup29gs`). `NAME = 0` clears the record
instead, as does `R(i) = 0` on an element: the manual permits zero on the right of `=`,
where the space allocated to the record is set to binary zeros, and only `=` takes that form.
The fill is `IMPZERO(dst, count)`, a byte loop, because the blob has no library `memset`.
`check record_copy_assign` covers the copy and `check record_zero_clear` the clear.

### Shadowed record bases

A record instance is found by the longest declared name that prefixes a field spelling, and
the search now prefers the innermost scope that declares it. `sup29gs` declares
`%CONSTRECORD(IOSTATF)%NAME IOSTAT=X'140048'` at chapter level and a routine declares its own
`%RECORD(IOSTATF)%NAME IOSTAT`; before, the two spellings differed (an address cell against
record storage), the search refused the base as ambiguous, and every `IOSTAT_*` use in that
routine and its siblings was undeclared. Declarations at the same level still resolve to the
first only when they describe the same storage, and a record spelling wins over a plain
scalar of the same name when both are only reachable across routines — a folded branch in
`sup29gs` leaves an `%INTEGER P` behind while every routine that takes `P` takes it as
`%RECORD(PARMF)%NAME`. A whole-record copy takes its other side from a name cell too, so
`ALLOUTP=P` copies the record `P`'s cell addresses. `check record_shadow_field` writes through the
routine's own record and reads the chapter one's word, so the two are shown to be distinct.

### Self-hosting built-ins

Building `imp8004.imp` with this backend needed four names from the manual's predefined set:
`NL` is the constant integer 10 (21, the EBCDIC next-line code, under `--ebcdic`), `INT(L)`
truncates like `INTPT`, `IMOD(I)` is the modulus
(absolute value, which imp8004 uses for INTEGER ABS), and `READ SYMBOL(K)` with an integer
variable reads one character into the cell — end of input reads as NL, so a line reader
terminates. The input natives are emitted as `IMPREADSYMBOL`/`IMPREADLINE` so a program's own
routine of that name (imp8004 defines `READLINE`) cannot collide, and a `<name>_RESULT`
descriptor is emitted once when a `%STRINGFNSPEC` and a `%STRINGFN` share the result name.

### Names another chapter owns

An `%EXTRINSICINTEGER`/`%EXTRINSICLONGINTEGER` variable — or a scalar `%EXTERNAL…SPEC` —
belongs to the module that declares it, so this unit emits no cell for it. A read stands in as
zero and a store is dropped, so a chapter compiles on its own. The store was the one path that
still failed: a name with no x86 declaration goes to `xg_store_field`, which reported
"assignment to undeclared" before consulting the known and extern tables, while the read path
(`xg_gen_expr`'s `EX_NAME` case) already had the check. That is why `SEMATIME=0` in the
supervisor's CLEAR TIME was an error although the `SEMATIME` read in TIMEOUT was accepted.
`check extrinsic_store` pins both (`RUNQ1 = RUNQ1 + 5` leaves the read at 0). A linked program
still needs the owning module.

### Real numbers

A `%LONGREAL` cell is eight bytes and holds an IEEE-754 double, little-endian at its label, so
`X=2.5` stores 2.5 and `2.5*2` is 5. A decimal constant keeps its value: the lexer fills a
`dval`, the parser makes an `EX_INTEGER` with `isreal`, and `xg_is_real_expr` recognises it
(as it does a real name or parameter, arithmetic on one, and `MOD`). `+ - * / **` (`**` with an
integer exponent, square and multiply), the four orderings (`comisd`) and integer/real
conversions (`cvtsi2sd`/`cvttsd2si`, truncating toward zero) are emitted for real operands, and
a `%LONGREAL` parameter travels as its double in an integer argument register and is stored
with `movq`. A 4-byte `%REAL` and a 16-byte `%LONGLONGREAL` keep their 2900 widths but remain
integer cells.

Constant folding is restricted to true integer literals: folding a decimal constant through
`ival` combined its truncated part while the node still carried the double, which made `2.5*2`
emit 2.5 and `3*2.5` emit 6.

`MOD(X)` (`%LONGREALFN MOD(%LONGREAL X)`) is `X - trunc(X)` and `INTPT(X)`
(`%INTEGERFN INTPT(%LONRGREAL X)`, written `INT PT(x)`) the truncated value, which is what
sup29gs' STRPRINT needs (`Y=MOD(X)`, `L=INT PT(Y/Z)`). `check real_arith` pins the arithmetic
and a real parameter, `check_out real_fmt` formats 3.14159 as `3.14`, and `check real_builtins`
pins 7 and 6.

### String-function specs (`%STRINGFNSPEC`) and record-element stores

A string function declared without a body — `%STRING(8)%FNSPEC STRHEX(%INTEGER)`, and the
`%EXTERNALSTRINGFNSPEC` / `%SYSTEMSTRINGFNSPEC` spellings — returns its text through the
descriptor `<name>_RESULT`, the convention the 2900 backend uses for a `%STRINGFN` result.
A call compiles to the ordinary call sequence followed by the address of that descriptor:

    call STRHEX
    leaq STRHEX_RESULT(%rip), %rax
    leaq .Limp80_base(%rip), %rcx
    subq %rcx, %rax          ; base-relative address, as every x86 address is

An x86 program is one self-contained blob, so the descriptor is emitted in its data with the
length the spec gives (255 when it gives none). The routine itself still belongs to the module
that owns it, so such a program compiles but cannot be linked on its own — the same position as
any other call of an `%EXTERNALROUTINESPEC`. `scripts/run-x86-tests.sh` checks that with
`check_compile` (a compile and assembly-inspection check, not a run).

A record-array element takes a store in three shapes, all through the element address the read
path computes:

| Shape | Emitted as |
|---|---|
| `R(i)_F = v` (scalar, byte, halfword, word, long) | store at the field's width |
| `R(i)_F = s` / `R(i)_F = P` (string / record field) | `IMPSCPY` with the field's capacity, or `IMPCOPY` of the field's size |
| `R(i) <- P`, `R(i) == P` (whole element) | `IMPCOPY` of the whole record, `recsize` bytes |
| `R(i) = 0` | `IMPZERO` of `recsize` bytes: the manual's zero form clears the element |
| `P = 0` (record name) | zeroes the whole record P addresses on both targets, and leaves the name cell alone |

A two-dimensional record array — `%RECORD(F)%ARRAY M(0:1,0:2)` — uses the static array layout:
element `(i,j)` is `(i-lo1) + (j-lo2)*stride` with dim 0's extent as the stride, and an
access is the whole record at that index. Both subscripts are kept: the declaration is the
only place that knows the array has two dimensions (a record declaration registers no symbol
for the store and expression parsers to consult), so it records the name in `rec2d_names`,
and the store parser packs both subscripts into one call node for those names. `M(1,2) <- P`
copies a record into that element and `M(1,2)_A` is that element's field; `check
rec_2d_elem_copy` covers both (`7 / 48`).

A record array can instead be *based at an address* rather than laid out here:
`%CONSTRECORD(F)%ARRAYNAME M=addr` (the supervisor's `%CONSTRECORD(STOREF)%ARRAYNAME
STORE=STORE0AD`, one record per epage) and `%CONSTRECORD(F)%NAME X=addr` (a single record)
evaluate the address once at start-up into the name's cell, and `M(i)_FIELD` / `M(i) <- P`
address `cell + (i-lo)*record size`. Since the extent is whatever the address space gives,
no capacity guard applies. `%CONSTINTEGERNAME X=addr` (and the half and byte spellings) is the scalar form: the cell
holds `addr`, evaluated once at start-up, so `X` reads and writes there — the supervisor's
`STORESEMA=STORE0AD+8` points an integer at `STORE(0)_REALAD`. `check const_integer_name`
writes through the name and reads the value back through the array it points into.

The same mechanism gives `%CONSTINTEGERARRAYNAME A=addr` (and the
byte/half/long spellings) an array at a fixed address: the address expression is stored in
the cell and element access is the ordinary array-name path, so `A(i)` writes the element at
that address. `check const_array_name` and `check const_record_array` cover the two forms.

An unbounded name after `%XARRAY` inside a format shares the bounds of the next bounded
name in the group, so `%LONGINTEGERARRAY SERVIT,SERVIC(0:LOCSN0+3)` makes both service
tables the same size and `PERFORM_SERVIT(0)` subscripts the first of them. A record or
array-name declaration registers against its routine, but `xg_find` — and the field-path
search behind `COM_NOCPS` — also use one left in another routine's body when that spelling
is unambiguous — sup29gs declares `ISTP` in one
routine and pokes the tables it addresses from several others. A plain scalar or string
from another routine is shared the same way, unless a constant of that spelling is in scope —
then the constant wins, which is what keeps `check const_shadow` at its block value. A nested routine also sees the declarations of the routine it sits in: the lookup
walks the enclosing-routine chain collected alongside them, which is how `PROCESS` and the
other parameters of a large routine are reached from the routines nested inside it.

An array field whose bound is not a constant in this compilation unit —
`%INTEGERARRAY SERVN(0:LOCSN0+3)` where `LOCSN0` is another chapter's constant — keeps the
format with `RECORD_FIELD_CAP` (64) elements reserved and reports the reservation. The format
therefore parses and a subscript on the field still reads as an array, but the offsets of the
fields after it are not the real ones; the same reading applies to an array initialiser whose
repeat count is not a constant (one element is initialised).

A `%BYTE`/`%BYTEINTEGER` address store, `BYTEINTEGER(addr) = v`, writes one byte (the word form
is `INTEGER(addr) = v`); `BYTE(addr)` and `BYTEINTEGER(addr)` read one back. That is how the
printer sets a sign character.

`INTEGER(addr)` always reads the word at `addr`, exactly as on the 2900: an address kept in a
variable, or one returned by `COMREG`, is an address too, not a value, so there is no
integer-to-integer conversion form. imp8004 relies on this reading its workfile size with
`INTEGER(WKFILEAD+8)`.

`LONGINTEGER(addr) = v` and `LONGREAL(addr) = v` store eight bytes there, and
`LONGINTEGER(addr)` reads them back, in the layout a `%LONGINTEGER` cell uses: the low word
big-endian at `+0` and the high at `+4`. A 32-bit value assigned to the form is sign-extended
first. The supervisor pokes long descriptors this way (`LONG INTEGER(SCTJ30)=X'80F0000000140001'`
in `sup29gs`); `check long_addr_access` stores both words and reads the halves back.

### LPUT — bootstrap object records

`LPUT(type, len, serial, data)` appends one object-module record to the file named by
the program's first argument. Records are written one at a time, and the whole record is
one `write` syscall, so a record is never split across writes.

| Type | Record | Length |
|---|---|---|
| 18 (control) | `[type<<24\|16] [len] [serial] [data]` | 16 bytes |
| 1 (named) | `[type<<24\|n] [serial] [len] [ data bytes ]` | 12 + 4·⌈len/4⌉ |
| 40 (full) | `[type<<24\|n] [serial] [len] [datatype] [ data bytes ]` | 16 + 4·⌈len/4⌉ |

- The header word is `type << 24 | n`, where `n` is the record's total length in bytes;
  it is written last, once the length is known.
- A type of 0 writes nothing, so `LPUT(0,0,0,0)` (the compiler's initial call) is a no-op.
- For a full record, `len` and `datatype` are the bytes of the caller's second argument:
  `len = arg >> 24`, `datatype = arg & 0xFF` — so `X'03000002'` is 3 bytes of data of
  type 2.
- Record words are big-endian, as the 2900 stores them; each word is byte-swapped into
  the buffer as it is placed there.

**Buffer.** `IMP_LREC` is a single 4096-byte static buffer in `.data` (outside the
`.Limp80_base` blob). One record is built in it and written before the next record starts,
so records cannot overlap. Its first four words are cleared per record; the data words are
zeroed and then overwritten by a bytewise copy from the 2900 address in `data` (the bytes
at that address are already the big-endian words, so a plain copy is correct). Because the
header word is `type << 24 | length`, the length taking 24 bits (the system LPUT's
`RECLEN`, read back as `(I<<8)>>8`), so the only limit is the buffer: a data block is capped
at 4080 bytes.

**File descriptor lifetime.** `IMP_LPUTFD` holds the output descriptor.

1. `main` starts by storing `argc`/`argv` in `IMP_ARGC`/`IMP_ARGV` and setting
   `IMP_LPUTFD` to -1, so no file is open until a record actually needs one.
2. The first record whose type is non-zero opens `argv[1]` with
   `open(O_WRONLY|O_CREAT|O_TRUNC, 0644)` and stores the descriptor. Every later record
   reuses it, so the file is opened once per run and earlier records stay in place.
3. With no `argv[1]` (argc < 2), or if the open fails, the routine writes nothing and
   exits with status 1.
4. `IMPCLOSE` closes the descriptor with `close(3)` and sets the cell back to -1. It runs
   at the end of `main` and from `%STOP`, before the exit syscall. It is a no-op when
   nothing was opened, and resetting the cell means a second close cannot act on a
   descriptor number that has since been reused.
5. The exit-1 path above closes nothing, because it never opened anything.

Writes are raw syscalls rather than buffered stdio, so each record's bytes reach the file
as it is emitted; `IMPCLOSE` finalises the descriptor rather than flushing a buffer.

## Files

- `src/imp80/codegen.c` - Main code generator (2900 and x86 backends)
- `src/imp80/imp80.h` - Header with the `gen_imp80`/`gen_imp80_x86` declarations
- `src/imp80/imp80.c` - Main program (`--target x86|2900`, default 2900)
- `docs/CODEGEN_PLAN.md` - Overall plan
- `docs/OMF_FORMAT.md` - OMF object format documentation

### Inline assembler (`*` lines)

A line whose first token is `*NAME_operand…` is an inline 2900 instruction in the original
compiler (`*SUPK_%L=15,0,32`, `*STD_D2`, `*LDA_AD`, …). The lexer emits it as one `*` operator
token and the parser drops the rest of the line, so neither target generates anything for it: a
program that relies on such a line to set a variable leaves that variable alone. imp8004 has 365
of them, and that is what stops the x86 build from running as a compiler — see todo.md section 9
and the AUDIT.md addendum.

### COMREG and the workfile

`COMREG(n)` is a 64-word host array (`IMP_CREG`); an index outside it reads zero. Register 14 is
the 2900 workfile: a 512 KB block inside the data blob whose address `main` stores there, with its
size in bytes at `+8`. The compiler reads `WKFILEAD=COMREG(14)` and `INTEGER(WKFILEAD+8)>>10` for
`WKFILEK`, then maps `CC==ARRAY(WKFILEAD+32)` and its byte array `A` onto it. Register 46 (a clean
source image in the store) stays 0, so a compiler reads its source through `READSYMBOL` instead.

Source input is **ASCII**, not EBCDIC. `GET LINE` maps every input byte through the compiler's own
`ITOI` table, which is the identity over `0x20`-`0x7E` and maps the high half to `X'1A'`; an EBCDIC
letter code is therefore destroyed, and a feed of EBCDIC text reaches the scanner as blanks. Only
the compiler's own *literals* are EBCDIC (`--ebcdic`), which is where its keyword and `CLETT`
codes come from. With ASCII input imp8004 lists all 11011 lines of its own source.

`NL` is the system's integer function for the newline character's code (`%INTEGERFN NL` in the
compiler's symbol table). This backend folds it to the constant 10 in both character sets: a line
of EMAS text ends with `0x0A` and `ITOI(10)` is 10, so the byte the reader stops on and the code it
stores agree. Making `NL` follow `--ebcdic` (21) broke exactly that: the reader stopped at the
wrong byte, stored `ITOI(21)=32` instead of a newline, and `READ LINE` never ended.

### `--ebcdic`: character literals and string text as EBCDIC

A program compiled from an EMAS-era source tests characters against EBCDIC codes: imp8004's
`CLETT`, `ONE CASE` and `ITOI` tables and its keyword comparisons are written for them, so its
literals have to be EBCDIC or nothing matches. `imp80c --target x86 --ebcdic` therefore emits
character literals and the text of string literals as EBCDIC (code page 500); the default is
unchanged, with literals in the source's own bytes. Numbers written by `WRITE` stay ASCII digits,
and so does the *input*: it is fed to the program unchanged, so a compiler built this way still
reads ASCII text (see the `ITOI` note above), which is why `NL` stays 10.

The option is scanned anywhere on the command line, before the `--target` pair, so
`imp80c --target x86 in.imp out.s --ebcdic` and `imp80c --ebcdic --target x86 in.imp out.s` are
the same request.
