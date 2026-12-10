# EMAS 2900

EMAS 2 (the Edinburgh Multi-Access System for the ICL 2900) built from source and run on the `vme` emulator: boot
loader, supervisor, Director, the four executive processes (VOLUMS, SPOOLR, MAILER, FTRANS) and the Edinburgh
Subsystem, on a freshly formatted disc.

## What you need

Linux with `bash`, `gcc`, GNU `as`, `make`, Python 3 (no extra packages) and the ncurses development library.

## Quick start

```sh
make              # builds the emulator, the compilers and a formatted system disc in build/system
make run          # boots a copy of that disc; you type the commands (Ctrl-C stops)
make run OPS=file # or: the commands come from a file
make test         # compiles and runs the test programs on the system
make check        # the emulator's own unit tests (3 checks are known to fail)
make clean        # removes everything built
```

## What is here

| Directory | Contents |
|---|---|
| `emulator/` | the `vme` 2900 emulator (C), its tests, and the 2900 assembler used for the boot loader |
| `compiler/` | `imp80c`, an IMP80 compiler for this PC; it builds the 1984 EMAS compiler, which builds EMAS |
| `emas2/` | the EMAS sources the build uses (a snapshot of about August 1986, from Kent); never modified |
| `tools/` | build, link, disc, run and test scripts |
| `manuals/` | ICL 2900 reference manuals: order code, System Function Language, system programmer's manual |
| `build/` | everything built (not part of the distribution) |

## What the build does

`make` runs `tools/build_system.sh [outdir]` (default `build/system`, called `outdir` below), which does these in order.
Logs go to `outdir/log/`; it stops at the first failure.

| Step | Produces | Using |
|---|---|---|
| 1. Emulator, host compiler | `vme`, `imp80c` | `make` |
| 2. Boot loader | `ipl.hex` | `tools/imp8004-x86.sh` (`IMP8004_CHOP=1`), `tools/build_boot.sh`: CHOPSUPE, `dboot22s.asm`, `tools/chopfix.py` |
| 3. Supervisor | `sup.bin` | `tools/build_supervisor.sh`, `tools/supfix.py` |
| 4. Director | `director.bin` | `tools/build_director.sh`, `tools/dirfix.py` |
| 5. Programs | VOLUMS, MAILER, SPOOLR, FTRANS, Subsystem images | `tools/build_exec.sh`, `tools/build_ss.sh` |
| 6. Format | a formatted disc | `tools/make_disc.py`, then one boot typing `D/CLEARFSYS 1`, `D/EMPTYDVM` |
| 7. Finish | `vol.img` | `tools/stamp_disc.py` (date), then the programs written to their disc sites |

The ICL link and fix tools are not in the source corpus; the Python scripts in `tools/` stand in for them.

## The S series

`make s` (or `tools/build_s.sh`) builds the same system for an S-series machine: an SCU1 2956 with DCU1 discs, tapes, printers
and the front end on SCU streams. It reuses the programs of the P-series build and adds the S-series CHOPSUPE
(`tools/compile_s.sh`, configuration `tools/emas-s.conf`, table `tools/make_sconfig.py`) and supervisor
(`SSERIES=YES tools/build_supervisor.sh`). Output: `build/emas-s` and `build/system-s`. `make run-s` boots it (`make run-s OPS=file`
takes the operator's lines from a file), `make test-s` runs the test programs on it.

### The EMAS sources are not changed

`emas2/` is the original snapshot, byte for byte. The few fixes the build needs are in `patches/*.patch` (what each does is
in `patches/README.md`); `tools/srcpatch.sh` applies them to a copy under `build/src/` and the build uses that copy.

### Where things sit on the disc (4096-byte pages)

| Page | Contents |
|---|---|
| 0 | volume label `EMAS01`; label pointer `X'800'` |
| `X'40'` | supervisor |
| `X'200'` | Director |
| `X'300'` | VOLUMS |
| `X'340'` | MAILER |
| `X'380'` | Subsystem, with the IMP80 compiler (runs on through `X'3C0'` and `X'400'`) |
| `X'480'` | SPOOLR |
| `X'4C0'` | FTRANS |
| `X'800'` onwards | file system |

### Where the build departs from the original

These are choices made to get the system running. Each leaves `emas2/` untouched.

- **SPOOLR, MAILER and FTRANS configuration** is built into their images by `spoolcfg.py`, `mailcfg.py` and
  `ftcfg.py`, because a new disc has no way to create the configuration files. The configurations are minimal: no
  FTRANS stations, a two-station mail network.
- **The Subsystem's base file may take three segments** (`build_director.sh` patches b02direct; our loader puts the
  data at `X'8C0000'`). It holds the IMP80 compiler, prepared by `tools/imp80src.py`.
- **SPOOLR prints on the second printer**; the supervisor takes the first for its log.
- **The compiler** (the 1984 `imp8004`) is patched as it is built (`tools/imp8004-x86.sh`) so that it runs on this PC.
  There are two builds of it. The one for CHOPSUPE (`build/work/x86chop`) also accepts two things CHOPSUPE's older
  source does. The one for everything else (`build/work/sup/x86`, built in step 3) writes 2900-format real constants
  (`tools/realsubs.py`).
- **The Subsystem** has our own loader and basefile (`ssexecldr.imp`, `sspd.py`), and an empty stand-in for the system
  library directory `SUBSYS.SYSTEM`.

## Configuration

`tools/emas.conf` describes the machine and holds its settings. The build copies it to `build/system/emas.conf`; edit
that copy for a quick change, or `tools/emas.conf` and rebuild to keep it.

| Setting | Section | Meaning |
|---|---|---|
| `switches` | `[machine]` | the operator's hand keys; EMAS halts at the end of IPL if the top half is 0 |
| `clock` | `[machine]` | date and time at start, `YYYY-MM-DD HH:MM:SS`; without it, this computer's. Keep before 2000: the original software reads a two-digit year as 19xx |
| `ocp_port` | `[machine]` | the processor's port number, 0 to 3 (default 2) |
| `auto_sload` | `[machine]` | AUTO SLOAD parameters for the loader (not set) |
| `listen` | front end `[device]` | local TCP port for terminals; leave out for none |
| `input` | terminal `[device]` | the operator's commands: a file, or `stdin`. `run_system.sh` sets it |
| `input_after` | terminal `[device]` | how many machine beats to hold that input back, until the system is up |

## Running it

```sh
tools/run_system.sh [-d outdir] [-s steps] [command-file]
```

Each run boots a **copy** of the disc, so nothing you do is kept. (A disc that has been booted once normally refuses a
second boot with `DT SETTING ?`.)

The machine starts at **23 November 1986** (`clock` in the configuration).

What you type, or what is in a command file, is one operator console line per line:

- a plain line is a console command: `D/...` for Director, `S/...` for SPOOLR, `F/...` for FTRANS;
- a line starting `<` is a reply to the prompt of a user process -- this is how you type at the Subsystem.

**Typing live:** run it with no file, wait until the start-up messages stop (about half a minute, the last is
`Reporting on OCP2`), then type. The `<` is still needed when answering the Subsystem or the editor. There is no step
limit; Ctrl-C ends the session.

**From a file:** the commands are typed once the system is up, and the run ends at the step limit (default 1500
million, a few minutes of real time).

### Example: log a user on, make a file, print it

```
S/START LP0
D/NEW USER TESTUS 1 16
D/OPEN USERS
D/START TESTUS 1
<USERS
<FILES *,I,T1
<LIST T1,.LP
<DOCUMENTS .LP
<STOP
S/QS
D/DAY
```

To type a text file, use the editor. Each line the editor reads is another `<` line; the text of an insert runs to the
closing `/`:

```
<EDIT T3
<I/HELLO FROM EDIT
</
<E
```

`EDIT T3` changes an existing file; `EDIT T3,T4` leaves `T3` alone and writes the result to `T4`. Editor commands that
have been tried: `P3` (print three lines), `T` (top), `M/text/` (move to text), `R/text/` (remove it), `I/text/`
(insert), `D1` (delete a line), `E` (save and leave), `Q` then `Y` (leave without saving).

`S/START LP0` starts the spooler's printer; without it documents stay queued. The screen shows the operator console.
The printed document is in `outdir/run/LP_002.txt`, the supervisor's log in
`outdir/run/LP_001.txt`, and everything the emulator reported in `outdir/run/console.txt`.

### Terminals through the front end

```sh
make run          # one window: the operator console
tools/wsc.py      # another: a workstation controller, up to 16 terminals
```

At the console, once the system is up: `D/NEW USER TESTUS 1 16` and `D/OPEN USERS`. A new user's password is `....`.
At the controller: `/logon TESTUS ....`, then type Subsystem commands (no `<`). `/1` selects another terminal,
`/int T` (or A, Q, K) is the terminal's INT:T, `/drop` ends its session, `/quit` closes the line.
`D/PASS user pass` does not set a user's password: it makes one override pair, and each use replaces the last.
`TELL user` takes message lines ended by `*`; the user sees it at once, or at the next log on.

### Example: compile and run a program

At a terminal (see below) or with `<` lines at the console:

```
EDIT HI
I/%BEGIN
PRINTSTRING("HELLO"); NEWLINE
%ENDOFPROGRAM
/
E
IMP80 HI,HIY
RUN HIY
```

The insert ends with a line holding only the delimiter, `/`. A program that contains `/` or `//` needs another one:
`I?` ... `?` (`.` is also accepted). `DEFINE 1,FILE` before `RUN` connects stream 1 to a file. A second file of
`%EXTERNAL` routines is compiled on its own and then loaded with `INSERT objectfile`.

`tools/imptest.py` compiles and runs the programs in `tools/imptests` on the built system and checks their output.
A line typed at a terminal must be under about 80 characters.

### Magnetic tape

There are two decks, `M00` and `M01`. The build makes blank tapes labelled `TAPE01` (`outdir/tape.tap`) and `TAPE02`
(`outdir/tape2.tap`); once the system is up the console says `M00 loaded TAPE01`. Each run works on **copies** in
`outdir/run`; copy one back if you want to keep what was written (the next run deletes `outdir/run`).

- `tools/mktape.py NAME file.tap` makes another blank tape, with a label of up to six characters.
- The image is in the common `.tap` format: each record is a 4-byte little-endian length, the data, and the length
  again; a length of 0 is a tape mark. The label is an 80-byte EBCDIC block starting `VOL1` and the name.
- `V/LABEL M00 TAPE02` at the console relabels the tape (this erases it).
- Only users with the tape permit may use it from a terminal. Users whose names start `JOBR` are created with it:
  `D/NEW USER JOBRTS 1 16`.

A program claims the tape by name and reads or writes blocks (`tools/imptests/TAPE.imp` is a complete example):

```
%EXTERNALROUTINESPEC OPENMT(%STRING(7) VOL)
%EXTERNALROUTINESPEC WRITEMT(%INTEGER AD, LEN, %INTEGERNAME FLAG)
%EXTERNALROUTINESPEC WRITETMMT(%INTEGERNAME FLAG)
%EXTERNALROUTINESPEC READMT(%INTEGER AD, %INTEGERNAME LEN, FLAG)
%EXTERNALROUTINESPEC REWINDMT
%EXTERNALROUTINESPEC UNLOADMT
```

**`OPENMT` leaves the tape before the label block.** Do `SKIPMT(1)` after it, and after `REWINDMT`: writing without
that destroys the label, and the tape then mounts as `NOLABEL`.

A second file on a tape is
file number 2 in `DEFINEMT` (`tools/imptests/SQTWO.imp`); `SQDECKS.imp` uses both decks.

`OPENMT("TAPE01")` mounts it for reading, `OPENMT("TAPE01*")` for writing too. `FLAG` is 0 for success; `READMT`
gives 1 at a tape mark and 3 on a failure, such as reading past the last data. Set `LEN` to the size of the buffer
before `READMT`; it returns the length of the block. `SKIPMT(n)` moves over `n` blocks and `SKIPTMMT(n)` over `n` tape
marks, backwards if negative.

Labelled files are written record by record. Before running the program:

```
DEFINEMT 5,MYFILE,TAPE01*,1,F80,80
```

(stream, file name, tape, file number on the tape, record format and size, block size). The program then uses
`OPENSQ(5)`, `WRITESQ(5, B(1), B(80))` or `READSQ`, and `CLOSESQ(5)`; `tools/imptests/SQTAPE.imp` is an example. To
read an existing file, `DEFINEMT 5,MYFILE,TAPE01*,1` is enough.

**The write ring must match.** The deck is mounted with a ring (`write = yes`), so ask for `TAPE01*` even to read; a
request for `TAPE01` waits while the console says `Set M00 TAPE01 no ring`.

When a program releases a tape the system unloads it. There is no operator to hang it again, so the emulator puts it
back by itself a few seconds later.

## Cards and batch jobs

The card reader is SPOOLR stream `CR0`; its hopper is the text file `cards.txt`, one card a line. `tools/run_system.sh`
copies `outdir/cards.txt` (empty after a build) into `outdir/run`; lines added to `run/cards.txt` while the system runs
are read too. A deck starts with a `//DOC` card and ends with a bare `//DOC`:

```
//DOC USER=TESTUS,PASS=....,DEST=BATCH,TIME=30
USERS
STOP
//DOC
```

`DEST=LP` prints the cards instead. At the operator console, after creating the user:

```
S/START LP0
S/START CR0
S/START JOB0
S/BATCHSTREAMS 1
```

The job's output is printed (`run/LP_002.txt`). A batch job needs the user's *background* password, which is `....` for
a new user (`D/PASS` does not set it). `TIME` is in seconds and must be within the stream's limit of 60.

## Mail

`MAIL` and `COMPOSE` in the Subsystem talk to the MAILER process. Before anyone can use it, create the users and give
the server its message list, at the operator console:

```
D/NEW USER MANAGR 1 16
D/NEW USER TESTUS 1 16
D/NEW USER TESTUB 1 16
D/OPEN USERS
M/MAILLIST 1
```

Only `MANAGR` can register names. Log on as `MANAGR` (password `....`), run `MAIL`, and give `ACCREDIT TESTUS,TESTUS`
and `ACCREDIT TESTUB,TESTUB` (mail name, owning user), then `QUIT`.

To send, as `TESTUS`: `MAIL`, `COMPOSE`, then answer `To:`, `Subject:` and the text, ending with a line `*`, and `Y`.
To receive, as `TESTUB`: `MAIL`, `ACCEPT TESTUB`, then `SCAN` and `NEXT`. Give `ACCEPT` the name: a new user has no
surname, and a bare `ACCEPT` finds nothing.

## What works, and what does not

**Works**

- All four executive processes start; operator commands; users at the console or at front end terminals, several at
  once.
- The Subsystem: `USERS`, `FILES`, `NEWPDFILE`, `NEWDIRECTORY`, `COPY`, `DESTROY`, `ANALYSE`, `CONCAT`, `LIST` (also to
  the printer, tried to four pages), `DOCUMENTS`, `EDIT`, `ECCE`, `DEFINE`, `INSERT`, `TELL`, `STOP`.
- Card decks, to the printer or as batch jobs.
- Mail between users on the machine.
- Magnetic tape from a program: blocks, tape marks and skipping; labelled files with `DEFINEMT` and `WRITESQ`, more than
  one file to a tape, and two decks at once.
- `IMP80`: compiling and running programs -- recursion, strings, records, arrays, switches, reals and the maths
  routines, files, separately compiled routines, `%ON %EVENT`, diagnostics for faults. The programs in
  `tools/imptests` all pass.

**Known problems and gaps**

- Mail: not tried -- other hosts, bulletin boards, replying and the editors inside `MAIL`.
- This IMP80 has no `NEW` or `DISPOSE`; build lists from arrays with `==` and `RECORD(0)` (`tools/imptests/LIST.imp`).
- Arrays live on the user stack: about 75 KB of them works, 200 KB is refused as "Arrays too large".
- `IMP80 source,object,listing` works. Not tried: other compiler options; file transfer between machines.
- Tape: `PRINTSTRING` and other character output to a tape stream never returns (INT:Q ends it): the Subsystem opens
  it but nothing empties its buffer. Use `WRITESQ`.
- Tape: not tried -- Fortran input/output, or exchanging tapes with a running system. End of tape and reading backwards
  are not emulated.
- No paper tape. This supervisor has no local reader or punch driver; SPOOLR handles paper tape only as a device of a
  remote station reached through a front end, which the emulator does not provide.
- A command that calls a routine we have not linked in fails (the real system took such routines from its system
  library, which this disc lacks).
- `ECCE`: `I` answers `Failure` in a new, empty file; create the file with `EDIT` first.
- The compiler's work file is cleared by us on each run (`tools/imp80src.py`); why a real system did not need that is
  not known.
- A terminal connection that drops is ended with INT:Y; a terminal line over about 80 characters is cut.
- `FTRANS` has once failed at start-up (`SIGNAL FAIL 6`), in about 90 boots. Typing `S/Q LP` and `F/Q` before the `D/`
  commands leaves the `D/` commands unanswered.

## When something fails

- **A build step:** read `outdir/log/<step>.log`.
- **The formatting boot:** read `outdir/format/console.txt`; it must contain `FSYS 1 cleared OK`.
- **A run:** in `outdir/run/console.txt`, lines starting `[OP0]` are the console and `[LP1]` the supervisor's log. A
  process that dies prints `SIGNAL FAIL n` there, with a dump and traceback in the log.
