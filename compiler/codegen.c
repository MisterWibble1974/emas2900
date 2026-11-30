/* --ebcdic: emit character literals and the text of string literals as EBCDIC
 * (code page 500), the character set the 2900 and its compilers work in.  A program
 * whose own tables and input are EBCDIC then compares the way its 2900 build does. */
int gen_ebcdic = 0;
static const unsigned char ascii_to_ebcdic[256] = {
    0x00, 0x01, 0x02, 0x03, 0x37, 0x2D, 0x2E, 0x2F, 0x16, 0x05, 0x25, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F,
    0x10, 0x11, 0x12, 0x13, 0x3C, 0x3D, 0x32, 0x26, 0x18, 0x19, 0x3F, 0x27, 0x1C, 0x1D, 0x1E, 0x1F,
    0x40, 0x4F, 0x7F, 0x7B, 0x5B, 0x6C, 0x50, 0x7D, 0x4D, 0x5D, 0x5C, 0x4E, 0x6B, 0x60, 0x4B, 0x61,
    0xF0, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0x7A, 0x5E, 0x4C, 0x7E, 0x6E, 0x6F,
    0x7C, 0xC1, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xD1, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6,
    0xD7, 0xD8, 0xD9, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0x4A, 0xE0, 0x5A, 0x5F, 0x6D,
    0x79, 0x81, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x91, 0x92, 0x93, 0x94, 0x95, 0x96,
    0x97, 0x98, 0x99, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xC0, 0xBB, 0xD0, 0xA1, 0x07,
    0x20, 0x21, 0x22, 0x23, 0x24, 0x15, 0x06, 0x17, 0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x09, 0x0A, 0x1B,
    0x30, 0x31, 0x1A, 0x33, 0x34, 0x35, 0x36, 0x08, 0x38, 0x39, 0x3A, 0x3B, 0x04, 0x14, 0x3E, 0xFF,
    0x41, 0xAA, 0xB0, 0xB1, 0x9F, 0xB2, 0x6A, 0xB5, 0xBD, 0xB4, 0x9A, 0x8A, 0xBA, 0xCA, 0xAF, 0xBC,
    0x90, 0x8F, 0xEA, 0xFA, 0xBE, 0xA0, 0xB6, 0xB3, 0x9D, 0xDA, 0x9B, 0x8B, 0xB7, 0xB8, 0xB9, 0xAB,
    0x64, 0x65, 0x62, 0x66, 0x63, 0x67, 0x9E, 0x68, 0x74, 0x71, 0x72, 0x73, 0x78, 0x75, 0x76, 0x77,
    0xAC, 0x69, 0xED, 0xEE, 0xEB, 0xEF, 0xEC, 0xBF, 0x80, 0xFD, 0xFE, 0xFB, 0xFC, 0xAD, 0xAE, 0x59,
    0x44, 0x45, 0x42, 0x46, 0x43, 0x47, 0x9C, 0x48, 0x54, 0x51, 0x52, 0x53, 0x58, 0x55, 0x56, 0x57,
    0x8C, 0x49, 0xCD, 0xCE, 0xCB, 0xCF, 0xCC, 0xE1, 0x70, 0xDD, 0xDE, 0xDB, 0xDC, 0x8D, 0x8E, 0xDF,
};
static unsigned char xg_ebcdic_char(unsigned char c) {
    return gen_ebcdic ? ascii_to_ebcdic[c] : c;
}

#include "imp80.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <stdarg.h>

/* ---- output state ----------------------------------------------------- */

static FILE *out = NULL;
static int codegen_errors = 0;
static int cur_line = 0;  /* source line of the statement being compiled */
static int codelabel_counter = 0;
static int dataname_counter = 0;

/* ACS (Accumulator Size) tracking: 1=32-bit, 2=64-bit, 3=128-bit. Default is 1 (32-bit).
 * LSS/LSD/LSQ set ACS and load; L/ST use current ACS. */
static int cur_acs = 1;

/* ---- output helpers --------------------------------------------------- */

static void out_write(const char *str) {
    if (out) {
        fwrite(str, 1, strlen(str), out);
    }
}

static void out_writef(const char *fmt, ...) {
    if (out) {
        va_list ap;
        va_start(ap, fmt);
        vfprintf(out, fmt, ap);
        va_end(ap);
    }
}

/* ---- symbol table ----------------------------------------------------- */

#define MAX_SYMS 4096
enum { SYM_NONE, SYM_SCALAR, SYM_ARRAY };

typedef struct sym {
    char name[MAX_IDENT];
    int is_const;
    long const_val;
    int defined;
    int is_global;
    int is_param;
    int offset;
    int kind;   /* SYM_SCALAR or SYM_ARRAY for declared data */
    long count; /* number of elements for SYM_ARRAY */
    int ndims;  /* 0/1 for one subscript, 2 for two */
    int islong; /* %LONGINTEGERARRAY: 8-byte elements */
    int ishalf; /* %HALFINTEGERARRAY: 2-byte elements */
    int isbyte; /* %BYTEINTEGERARRAY: 1-byte elements */
    long lo[2]; /* lower bound of each dimension */
    long dim[2]; /* extent of each dimension; dim[0] is the column-major stride */
    int rt2d;    /* %RUNTIMEINTEGERARRAY 2-D: the stride is in the <name>STRIDE cell, not dim[0] */
    int record_fmt; /* format index if this symbol is a record instance, -1 otherwise */
} sym_t;

static sym_t syms[MAX_SYMS];
static int nsyms = 0;

static sym_t *find_sym(const char *name) {
    for (int i = 0; i < nsyms; i++)
        if (strcmp(syms[i].name, name) == 0) return &syms[i];
    return NULL;
}

static sym_t *add_sym(const char *name, int is_const, long const_val, int is_global, int is_param) {
    if (nsyms >= MAX_SYMS) return NULL;
    sym_t *s = &syms[nsyms++];
    snprintf(s->name, sizeof s->name, "%s", name);
    s->is_const = is_const;
    s->const_val = const_val;
    s->defined = 1;
    s->is_global = is_global;
    s->is_param = is_param;
    s->offset = 0;
    s->kind = SYM_NONE;
    s->count = 0;
    s->ndims = 0;
    s->islong = 0;
    s->ishalf = 0;
    s->isbyte = 0;
    s->lo[0] = s->lo[1] = 0;
    s->dim[0] = s->dim[1] = 1;
    return s;
}

/* Record a declared data name with its kind (creating the entry if needed). */
static void declare_sym(const char *name, int kind, long count) {
    sym_t *s = find_sym(name);
    if (!s) s = add_sym(name, 0, 0, 1, 0);
    if (!s) return;
    /* Symbols are one flat table, so a routine's parameter or local that shares
     * a global array's name must not turn that array into a scalar for the rest
     * of the program (e.g. CUI's parameter CODE vs the global array CODE). */
    if (s->kind == SYM_ARRAY && kind == SYM_SCALAR) return;
    s->kind = kind;
    s->count = count;
    s->record_fmt = -1;
}
#define MAX_RFMTS 64
#define MAX_RINST 512

/* ---- record formats (%RECORDFORMAT) and record instances -------------- */
#define MAX_RFIELDS 128
typedef struct {
    char name[MAX_IDENT];
    long offset; /* byte offset from the start of the record */
    long size;   /* bytes, including array elements */
    int rfmt;    /* record format index if the field is a %RECORD(...), else -1 */
    long count;  /* elements: 1 for a scalar field, N for an array */
    long lo;     /* lower subscript bound of an array field (0 for a scalar) */
    int str;     /* %STRING field: a 4-byte header word, then the n buffer bytes */
    int ptr;     /* %RECORD(F)%NAME field: an 8-byte descriptor of the record it points to */
} rfield_t;

typedef struct {
    char name[MAX_IDENT]; /* "" for anonymous formats */
    int nfields;
    rfield_t fields[MAX_RFIELDS];
    long size;            /* bytes, padded to the largest field alignment */
    int scope;            /* 0 = module level, else the id of the routine that declared it */
    int ok;               /* 0 if the format uses unsupported features (%OR, overlays) */
} rfmt_t;

typedef struct {
    char name[MAX_IDENT];
    int fmt;   /* index into rfmts */
    long count; /* elements: 1 for a scalar record, N for a record array */
    long lo;    /* lower bound of a record array: NAME(lo) is element 0 */
    char lo_var[MAX_IDENT]; /* runtime lower-bound variable of a record array, "" if constant */
    int ptr;    /* 1 for a %RECORD(...)%NAME pointer: its storage holds a descriptor */
    int arrparam; /* 1 for a %RECORD(F)%ARRAYNAME parameter: its cell holds the array's base address */
} rinst_t;

static rfmt_t rfmts[MAX_RFMTS];
static int nrfmts = 0;
/* A %RECORDFORMAT inside a routine body is local to that routine.  Without this, the
 * page-header HF that b01conn's routine DMONW declares replaced the module's HF for
 * every routine after it, so NH_INUTS and the rest of the node header were undefined. */
static int parse_routine_seq = 0;
static int routine_scope_stack[64];
static int routine_scope_depth = 0;
static int fmt_scope_visible(int scope) {
    if (scope == 0) return 1;
    for (int i = 0; i < routine_scope_depth; i++)
        if (routine_scope_stack[i] == scope) return 1;
    return 0;
}
static rinst_t rinsts[MAX_RINST];
static int nrinsts = 0;        /* visible instances: module-level plus the current routine's locals */
static int nglobal_rinsts = 0; /* module-level instances */

static void xg_canon(const char *in, char *out, size_t n);
static int xg_has(const char *hay, const char *needle);

static void register_record(const char *name, int fmt, int global, long count, long lo) {
    if (nrinsts >= MAX_RINST) return;
    /* IMP80 names may contain spaces (LAST FD, DRS LOCKED) but a use site arrives with the
     * words joined (LASTFD_PGS), so instances are registered under the joined name. */
    char canon[2 * MAX_IDENT + 2];
    xg_canon(name, canon, sizeof canon);
    snprintf(rinsts[nrinsts].name, sizeof rinsts[nrinsts].name, "%s", canon);
    rinsts[nrinsts].fmt = fmt;
    rinsts[nrinsts].count = count;
    rinsts[nrinsts].lo = lo;
    rinsts[nrinsts].lo_var[0] = '\0';
    rinsts[nrinsts].ptr = 0;
    rinsts[nrinsts].arrparam = 0;
    nrinsts++;
    if (global) nglobal_rinsts = nrinsts;
    /* A record-valued field of a scalar record is itself an instance named
     * <record>_<field>; its address is <record>+<field offset> (res_name). */
    if (count == 1 && fmt >= 0 && fmt < nrfmts) {
        const rfmt_t *f = &rfmts[fmt];
        for (int k = 0; k < f->nfields; k++) {
            /* a pointer field is reached through its descriptor; expanding it here
             * would recurse through a self-referential format and fill the table */
            if (f->fields[k].rfmt < 0 || f->fields[k].ptr) continue;
            char child[2 * MAX_IDENT + 2];
            snprintf(child, sizeof child, "%s_%s", name, f->fields[k].name);
            register_record(child, f->fields[k].rfmt, global, f->fields[k].count, 0);
        }
    }
}

/* The newest visible format of that name wins: a format may be redeclared in a routine,
 * and then only in that routine and the routines nested in it. */
static int find_rfmt(const char *n) {
    for (int i = nrfmts - 1; i >= 0; i--) {
        if (!rfmts[i].name[0] || strcmp(rfmts[i].name, n) != 0) continue;
        if (fmt_scope_visible(rfmts[i].scope)) return i;
    }
    return -1;
}

/* ---- external routine tracking ---------------------------------------- */

#define MAX_EXTERNS 4096
static char extern_names[MAX_EXTERNS][64];
static int num_externs = 0;

static void add_extern(const char *name) {
    if (num_externs >= MAX_EXTERNS) return;
    for (int i = 0; i < num_externs; i++) {
        if (strcmp(extern_names[i], name) == 0) return;  /* already added */
    }
    snprintf(extern_names[num_externs], sizeof extern_names[num_externs], "%s", name);
    num_externs++;
}

/* Names declared as function specifications (%INTEGERFNSPEC etc.).  A bare
 * reference to one, with no argument list, is a call with no arguments. */
static char fnspec_names[MAX_EXTERNS][64];
static int num_fnspecs = 0;

static void add_fnspec(const char *name) {
    if (num_fnspecs >= MAX_EXTERNS) return;
    snprintf(fnspec_names[num_fnspecs++], sizeof fnspec_names[0], "%s", name);
}

/* A %STRING(n)%FNSPEC (also %EXTERNALSTRINGFNSPEC / %SYSTEMSTRINGFNSPEC) names a string
 * function whose result is the descriptor NAME_RESULT, as a %STRINGFN's is.  The spec gives
 * the result's length; a bare %EXTERNALSTRINGFNSPEC gives none and takes the 255 maximum. */
#define MAX_STRFNSPECS 64
static char strfnspec_names[MAX_STRFNSPECS][64];
static int strfnspec_caps[MAX_STRFNSPECS];
static int num_strfnspecs = 0;

static void add_strfnspec(const char *name, int cap) {
    for (int i = 0; i < num_strfnspecs; i++)
        if (strcasecmp(strfnspec_names[i], name) == 0) {
            if (cap > strfnspec_caps[i]) strfnspec_caps[i] = cap;
            return;
        }
    if (num_strfnspecs >= MAX_STRFNSPECS) return;
    if (cap < 1) cap = 255;
    snprintf(strfnspec_names[num_strfnspecs], sizeof strfnspec_names[0], "%s", name);
    strfnspec_caps[num_strfnspecs++] = cap;
}

/* Length of NAME's %STRINGFNSPEC result, 0 when NAME is not one. */
static int strfnspec_cap(const char *name) {
    for (int i = 0; i < num_strfnspecs; i++)
        if (strcasecmp(strfnspec_names[i], name) == 0) return strfnspec_caps[i];
    return 0;
}

/* NAME_RESULT of a %STRINGFNSPEC: an external string descriptor, like a local
 * %STRING(n), so LENGTH and friends treat it as a string.  Its capacity comes
 * from the spec. */
static int is_spec_result_name(const char *name) {
    size_t n = strlen(name);
    if (n < 8 || strcmp(name + n - 7, "_RESULT") != 0) return 0;
    char base[64];
    if (n - 7 >= sizeof base) return 0;
    memcpy(base, name, n - 7);
    base[n - 7] = '\0';
    return strfnspec_cap(base) > 0;
}

static int is_fnspec(const char *name) {
    for (int i = 0; i < num_fnspecs; i++)
        if (strcmp(fnspec_names[i], name) == 0) return 1;
    return 0;
}

static void emit_externs(void) {
    if (num_externs == 0) return;
    /* asm2900 reads EXTRN operands as a comma-separated list. */
    out_writef("       EXTRN ");
    for (int i = 0; i < num_externs; i++) {
        if (i > 0) out_writef(i % 8 == 0 ? ",\n       EXTRN " : ",");
        out_writef("%s", extern_names[i]);
    }
    out_writef("\n");
}

/* ---- expression AST --------------------------------------------------- */

typedef enum { EX_INTEGER, EX_NAME, EX_BINOP, EX_CALL, EX_FIELD, EX_RESOLVE } expr_kind_t;
/* NAME(i)_FIELD(j)_SUB[(k)]: the record-field segments after the first one.  A record
 * array element's field may itself be a record array (FEPS(i)_FEP DETAILS(p)_OUTPUT
 * CURSOR), so a name carries up to MAX_FSEG further field names, each with an optional
 * subscript. */
#define MAX_FSEG 2
typedef struct fseg {
    char field[MAX_IDENT];
    struct expr *idx;      /* the segment's subscript, NULL when it has none */
} fseg_t;
typedef struct expr {
    expr_kind_t kind;
    char name[MAX_IDENT];
    long ival;
    int isreal;      /* a decimal constant: the value is the double in dval */
    double dval;
    char op[8];
    struct expr *left;
    struct expr *right;
    /* EX_CALL: name(args...) or subscript name(i); args are kept for later resolution */
    struct expr *args;
    int nargs;
    char field[MAX_IDENT]; /* EX_CALL: name(i)_field on a record array; "" otherwise */
    struct expr *fidx;     /* EX_CALL: the subscript of an array field, name(i)_field(j); NULL otherwise */
    int isstr;             /* EX_INTEGER from a "..." literal: name holds its text (cut to MAX_IDENT-1) */
    struct expr *more;     /* EX_RESOLVE: the next link of S -> A.(D).B.(E).C, a resolution of B's scratch string */
    int nfseg;             /* EX_CALL: further field segments after field/fidx */
    fseg_t fseg[MAX_FSEG];
} expr_t;

/* ---- statement AST --------------------------------------------------- */

typedef struct stmt stmt_t;
struct stmt {
    enum { ST_ASSIGN, ST_IF, ST_WHILE, ST_STOP, ST_CALL, ST_LABEL, ST_DECL, ST_CONST, ST_ONEVENT, ST_UNLESS, ST_GOTO, ST_SKIP, ST_ROUTINE,    ST_STORE_ELEM, ST_RESULT, ST_EXIT, ST_CYCLE, ST_RESOLVE, ST_RETURN, ST_FREE, ST_SIGNAL, ST_MONITOR, ST_ASM } kind;
    int line;          /* source line where the statement starts */
    char name[MAX_IDENT];
    char type[MAX_IDENT];
    expr_t rhs;
    expr_t index;      /* ST_STORE_ELEM: the subscript; rhs is the value */
    expr_t limit;      /* ST_CYCLE counted: the limit */
    expr_t until;      /* ST_CYCLE bare: %REPEAT %UNTIL cond (post-test) */
    int has_until;
    int until_pre;     /* ST_WHILE: %UNTIL cond %CYCLE, the test runs after the body */
    char field[MAX_IDENT]; /* ST_STORE_ELEM: record field for name(i)_field = rhs, "" otherwise */
    expr_t *fidx;      /* ST_STORE_ELEM: the subscript of an array field, name(i)_field(j) = rhs */
    int nfseg;         /* ST_STORE_ELEM: further field segments after field/fidx */
    fseg_t fseg[MAX_FSEG];
    int truncate;      /* assignment written with <-: a LONG value keeps only its low 32 bits */
    int alias;         /* ST_ASSIGN written with ==: may copy a value into a by-name field */
    int folded_if;     /* ST_IF: condition known at compile time; thenp/elsesp is the live branch */
    unsigned evmask;   /* ST_ONEVENT: the events it handles, one bit each.  ST_SIGNAL: the one signalled */
    long *vals;        /* ST_DECL array: initial element values, nvals of them */
    int nvals;
    int elem;          /* ST_DECL array: element width in bytes; 0 = take it from the symbol table */
    long lo;           /* ST_DECL record array: lower bound of the subscript */
    long lo2;          /* ST_DECL record array: lower bound of dim 2, 0 when 1-D */
    long stride;       /* ST_DECL record array: dim 0's extent, the stride of dim 1 */
    int ndims;         /* ST_DECL record array: 1 or 2 */
    char lo_var[MAX_IDENT]; /* ST_DECL record array: runtime lower-bound variable, "" if constant */
    char hi_var1[MAX_IDENT]; /* ST_DECL %RUNTIMEARRAY: runtime upper bound of dim 1, "" if constant */
    int is_param;      /* ST_DECL: a routine parameter (the leading decls of the body) */
    expr_t *cargs;     /* ST_CALL: the argument list */
    int ncargs;
    int sw_label;      /* ST_LABEL: NAME(n): a switch label, n is kept in index */
    int sw_jump;       /* ST_GOTO: ->NAME(expr), a computed jump, expr is kept in index */
    int scope_start;   /* first statement of a %BEGIN block: save the renamer's map there */
    int scope_end;     /* last statement of that block: restore it, so the outer name is
                        * visible again after the block (block_scope_real) */
    int sw_decl;       /* ST_SKIP: %SWITCH NAME(...): the first switch name is kept in name */
    stmt_t *scope_parent; /* ST_ROUTINE hoisted out of another routine's block: that routine */
    stmt_t *thenp;
    stmt_t *elsesp;
    stmt_t *body;
    stmt_t *next;
};

/* ---- 2900 instruction mnemonics (for text output) -------------------- */

static void emit_cell_dr(const char *label, int size);
static void emit_insn(const char *mnemonic, const char *operand);

/* Runtime cells reached only through a DR descriptor (see emit_desc_cell_insn). */
static int desc_cell_size(const char *operand) {
    static const char *cells4[] = {"IMPSCB", "IMPSCL"};
    static const char *cells8[] = {"IMPDA", "IMPDB", "IMPDR", "IMPDQ", "IMPDT", "IMPDT2",
                                   "IMPDO", "IMPDZ", "IMPDSA", "IMPDSB", "IMPDSS",
                                   "IMPDONE", "IMPDC"};
    for (size_t k = 0; k < sizeof cells4 / sizeof cells4[0]; k++)
        if (strcmp(operand, cells4[k]) == 0) return 4;
    for (size_t k = 0; k < sizeof cells8 / sizeof cells8[0]; k++)
        if (strcmp(operand, cells8[k]) == 0) return 8;
    return 0;
}

static void last_cell_reset(void);
static int is_long_scalar(const char *name);
static void emit_desc_cell_insn(const char *base, const char *cell, int size) {
    /* The descriptor build (emit_cell_dr) clobbers ACC. A load (LSS, LSD) overwrites
     * ACC anyway, so it needs no save. Every other op reads ACC or stores it, so ACC is
     * parked first and reloaded after the descriptor is built, as emit_store does. */
    int load = strcmp(base, "LSS") == 0 || strcmp(base, "LSD") == 0;
    if (load) {
        /* For loads from descriptor cells, use LNB-relative (.L) form directly on the cell */
        emit_insn(base, cell);
        return;
    }
    /* For stores and ALU ops on descriptor cells, use LNB-relative form directly */
    emit_insn(base, cell);
}

static int in_cell_dr = 0;
static int is_bare_label(const char *op) {
    if (!op || !*op) return 0;
    unsigned char c = (unsigned char)*op;
    if (!( (c>='A'&&c<='Z') || (c>='a'&&c<='z') || c=='_' )) return 0;
    if (*op=='X' && op[1]=='\'') return 0;
    for (const char *p=op; *p; p++) { unsigned char d=(unsigned char)*p;
        if (!((d>='A'&&d<='Z')||(d>='a'&&d<='z')||(d>='0'&&d<='9')||d=='_'||d=='$'||d=='#')) return 0; }
    return 1;
}
static void emit_insn(const char *mnemonic, const char *operand) {
    if (!out) return;
    if (!in_cell_dr && (strcmp(mnemonic, "LDA") == 0 || strcmp(mnemonic, "LDTB") == 0))
        last_cell_reset();
    /* Handle descriptor cells for primary ALU ops - use base mnemonic without .L suffix */
    if (strcmp(mnemonic, "LSS") == 0 || strcmp(mnemonic, "LSD") == 0 ||
        strcmp(mnemonic, "ST") == 0 || strcmp(mnemonic, "ISB") == 0 ||
        strcmp(mnemonic, "IAD") == 0 || strcmp(mnemonic, "OR") == 0 ||
        strcmp(mnemonic, "AND") == 0 || strcmp(mnemonic, "IMY") == 0 ||
        strcmp(mnemonic, "IDV") == 0 || strcmp(mnemonic, "NEQ") == 0 ||
        strcmp(mnemonic, "LB") == 0) {
        int size = desc_cell_size(operand);
        if (size) {
            emit_desc_cell_insn(mnemonic, operand, size);
            return;
        }
    }
    out_writef("       %-8s %s\n", mnemonic, operand);
}

static void emit_label_col1(const char *name) {
    if (!out) return;
    out_writef("%s\n", name);
}

static void emit_label(const char *name) {
    if (!out) return;
    out_writef("%s\n", name);
}

static void emit_directive(const char *dir, const char *arg) {
    if (!out) return;
    out_writef("       %-8s %s\n", dir, arg);
}

/* ACS management: emit load/store with proper ACS setting.
 * LSS/LSD/LSQ set ACS and load; L/ST use current ACS. */
static void emit_load_acs(int target_acs, const char *operand) {
    if (target_acs != cur_acs) {
        switch (target_acs) {
            case 1: emit_insn("LSS", operand); break;
            case 2: emit_insn("LSD", operand); break;
            case 3: emit_insn("LSQ", operand); break;
        }
        cur_acs = target_acs;
    } else {
        emit_insn("L", operand);
    }
}

/* Set ACS using MPSR without affecting ACC. */
static void emit_set_acs(int target_acs) {
    if (target_acs == cur_acs) return;
    /* MPSR operand: bit 27=1 (overwrite ACS), bits 30-31 = ACS value */
    unsigned long mpsr_val = (1UL << 27) | ((unsigned long)target_acs << 30);
    char buf[32];
    snprintf(buf, sizeof buf, "X'%08lX'", mpsr_val);
    emit_insn("MPSR", buf);
    cur_acs = target_acs;
}

static void emit_store_acs(int target_acs, const char *operand) {
    emit_set_acs(target_acs);
    emit_insn("ST", operand);
}

/* Reset ACS to default (32-bit) at routine boundaries */
static void reset_acs(void) {
    cur_acs = 1;
}

static char *new_label(void) {
    char *buf = malloc(64);
    snprintf(buf, 64, "L%d", codelabel_counter++);
    return buf;
}

/* Routine-local names are emitted as <routine>_<name>; see begin_routine(). */
static char cur_routine[MAX_IDENT];
/* Label that %EXIT jumps to: the innermost loop's exit, or "" for the routine's own exit. */
static char cur_exit[2 * MAX_IDENT + 32] = "";
static int cycle_nest = 0;  /* parser: depth of %CYCLE bodies being parsed */

/* An INTEGERFN returns its value through a result word (see emit_routine_storage). */
static int is_fn_type(const char *t) {
    size_t n = strlen(t);
    return n >= 2 && strcasecmp(t + n - 2, "FN") == 0;
}

#define MAX_LOCALS 1024
static char local_names[MAX_LOCALS][MAX_IDENT];
static char local_owner[MAX_LOCALS][MAX_IDENT]; /* routine that declared each local */
static int local_pidx[MAX_LOCALS]; /* parameter position, or -1 when not a parameter */
static int nlocals = 0;

static int is_local_name(const char *n) {
    for (int i = 0; i < nlocals; i++)
        if (strcmp(local_names[i], n) == 0) return 1;
    return 0;
}

/* By-name parameters (%INTEGERNAME, %LONGINTEGERNAME): 0 by value, 1 INTEGER, 2 LONGINTEGER.
 * A by-name cell holds the address of the caller's variable, not its value. */
static int local_byname[MAX_LOCALS];
/* 1 for a plain %INTEGER local (a one-word cell), which a recursive call must preserve */
static int local_int[MAX_LOCALS];
/* 1 for a plain %LONGINTEGER local (a two-word cell), which a recursive call must preserve */
static int local_long[MAX_LOCALS];
static int byname_kind(const char *n) {
    for (int i = nlocals - 1; i >= 0; i--)
        if (strcmp(local_names[i], n) == 0) return local_byname[i];
    return 0;
}

/* Symbol-use dump (IMP80_XREF=<file>): one line per global name use, "name routine".
 * Written only when the variable is set, so a normal compile is unchanged. */
static FILE *xref_out = NULL;
static int xref_checked = 0;
static void xref_note(const char *name) {
    if (!xref_checked) {
        xref_checked = 1;
        const char *path = getenv("IMP80_XREF");
        if (path && *path) xref_out = fopen(path, "w");
    }
    if (xref_out) fprintf(xref_out, "%s %s\n", name, cur_routine[0] ? cur_routine : "<top>");
}

/* Label for a plain (non-field) name; valid until the next call. */
static const char *res_plain(const char *n) {
    static char buf[2 * MAX_IDENT + 2];
    /* Innermost declaration wins; a nested routine's locals are labelled
     * with the routine that declared them, not with the current routine. */
    for (int i = nlocals - 1; i >= 0; i--) {
        if (strcmp(local_names[i], n) == 0) {
            /* A parameter cell is named by position, not by the parameter's
             * source name: the caller's %...SPEC may name the same position
             * differently (OPMESS(%STRING(63) S) vs %STRING(63) MESS), and
             * IMP80 binds by position, so the two must agree.  The "_P"
             * suffix starts with '_' so it cannot clash with a user local
             * named e.g. P1. */
            if (local_pidx[i] >= 0)
                snprintf(buf, sizeof buf, "%s__P%d", local_owner[i], local_pidx[i]);
            else
                snprintf(buf, sizeof buf, "%s_%s", local_owner[i], n);
            return buf;
        }
    }
    xref_note(n);
    return n;
}

/* A record-array parameter (%RECORD(F)%ARRAYNAME P): its cell holds the base address of
 * the caller's array, so P(i) is found by reading the cell, not by addressing it. */
static int is_arrparam_name(const char *name) {
    for (int i = nrinsts - 1; i >= 0; i--)
        if (rinsts[i].arrparam && strcmp(rinsts[i].name, name) == 0) return 1;
    return 0;
}

/* %INTEGERARRAYNAME S: a one-word cell holding an array's base address (set by S==A).
 * Its element access goes through the cell, like a record-array parameter. */
#define MAX_IARRAYNAMES 32
static char iarrayname_cells[MAX_IARRAYNAMES][2 * MAX_IDENT + 32];
static int niarrayname_cells = 0;

static int is_iarrayname_label(const char *label) {
    for (int i = 0; i < niarrayname_cells; i++)
        if (strcmp(iarrayname_cells[i], label) == 0) return 1;
    return 0;
}

static void note_iarrayname(const char *label) {
    if (niarrayname_cells < MAX_IARRAYNAMES && !is_iarrayname_label(label))
        snprintf(iarrayname_cells[niarrayname_cells++], sizeof iarrayname_cells[0], "%s", label);
}

static int is_arrparam_label(const char *label) {
    if (is_iarrayname_label(label)) return 1;
    for (int i = nrinsts - 1; i >= 0; i--)
        if (rinsts[i].arrparam && strcmp(res_plain(rinsts[i].name), label) == 0) return 1;
    return 0;
}

/* The label of a record instance.  A record-valued field of a scalar record is
 * registered as an instance named <record>_<field> (see register_record), and it
 * sits at the record's label plus the field's byte offset, so the offsets of the
 * chain are added up to reach the enclosing record's label.  A field of a %NAME
 * record is reached through the pointer's descriptor, not by a label, so such a
 * name keeps its own label and its accesses go through the pointer instance. */
static const char *inst_label(const char *name) {
    static char buf[2 * MAX_IDENT + 40];
    const char *cur = name;
    long off = 0;
    for (int hop = 0; hop < 8; hop++) {
        const char *parent = NULL;
        long foff = 0;
        for (int i = nrinsts - 1; i >= 0 && !parent; i--) {
            size_t len = strlen(rinsts[i].name);
            if (rinsts[i].count != 1 || rinsts[i].ptr) continue;
            if (strncmp(cur, rinsts[i].name, len) != 0 || cur[len] != '_') continue;
            const rfmt_t *f = &rfmts[rinsts[i].fmt];
            for (int k = 0; k < f->nfields; k++) {
                if (strcmp(f->fields[k].name, cur + len + 1) != 0) continue;
                if (f->fields[k].rfmt < 0) continue;
                parent = rinsts[i].name;
                foff = f->fields[k].offset;
                break;
            }
        }
        if (!parent) break;
        off += foff;
        cur = parent;
    }
    if (!off) return res_plain(cur);
    snprintf(buf, sizeof buf, "%s+%ld", res_plain(cur), off);
    return buf;
}

/* Returns the assembler label for a name; valid until the next call.
 * REC_FIELD resolves to <record label>+<byte offset>. */
static const char *res_name(const char *n) {
    static char fbuf[2 * MAX_IDENT + 32];
    for (int i = nrinsts - 1; i >= 0; i--) {
        size_t len = strlen(rinsts[i].name);
        if (strncmp(n, rinsts[i].name, len) != 0 || n[len] != '_') continue;
        if (rinsts[i].count != 1) continue; /* record arrays need a subscript: see emit_rec_elem_base */
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++) {
            if (strcmp(f->fields[k].name, n + len + 1) == 0) {
                snprintf(fbuf, sizeof fbuf, "%s+%ld", inst_label(rinsts[i].name), f->fields[k].offset);
                return fbuf;
            }
        }
    }
    return res_plain(n);
}

/* A %STRING field of a record instance (R_F for a single instance R): 1 if so. */
static int is_rec_string_name(const char *name) {
    for (int i = 0; i < nrinsts; i++) {
        size_t len = strlen(rinsts[i].name);
        if (strncmp(name, rinsts[i].name, len) != 0 || name[len] != '_') continue;
        if (rinsts[i].count != 1) continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++)
            if (f->fields[k].str && strcmp(f->fields[k].name, name + len + 1) == 0) return 1;
    }
    return 0;
}

/* A %STRING field of a record instance, as a string destination: lab = the
 * field's label+"+"+offset (its header word, since a string field is a header
 * word followed by its buffer bytes, laid out inline) and cap = that buffer's
 * capacity.  Used by compile_assign so that R_S = "text" and R_S = T_MNEM copy
 * the characters instead of storing one word over the header. */
/* A record field NAME_FIELD declared with a non-string type.  Its offset may coincide
 * with a %STRING alternative of an %OR overlay (same label), so the label alone
 * does not show that it is a string. */
static int rec_field_is_nonstr(const char *n) {
    for (int i = nrinsts - 1; i >= 0; i--) {
        size_t len = strlen(rinsts[i].name);
        if (strncmp(n, rinsts[i].name, len) != 0 || n[len] != '_') continue;
        if (rinsts[i].count != 1 || rinsts[i].ptr) continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++)
            if (!f->fields[k].str && strcmp(f->fields[k].name, n + len + 1) == 0) return 1;
    }
    return 0;
}

static int rec_string_field(const char *n, char *lab, size_t lsz, long *cap) {
    for (int i = nrinsts - 1; i >= 0; i--) {
        size_t len = strlen(rinsts[i].name);
        if (strncmp(n, rinsts[i].name, len) != 0 || n[len] != '_') continue;
        if (rinsts[i].count != 1 || rinsts[i].ptr) continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++) {
            if (!f->fields[k].str || strcmp(f->fields[k].name, n + len + 1) != 0) continue;
            if (f->fields[k].size < 5) return 0;
            snprintf(lab, lsz, "%s+%ld", res_name(rinsts[i].name), f->fields[k].offset);
            *cap = f->fields[k].size - 4;
            return 1;
        }
    }
    return 0;
}

/* A %STRING field of a record reached through a %NAME pointer (NAME_FIELD). */
static int is_ptr_string_field(const char *n) {
    for (int i = nrinsts - 1; i >= 0; i--) {
        size_t len = strlen(rinsts[i].name);
        if (strncmp(n, rinsts[i].name, len) != 0 || n[len] != '_') continue;
        if (rinsts[i].count != 1 || !rinsts[i].ptr) continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++)
            if (f->fields[k].str && strcmp(f->fields[k].name, n + len + 1) == 0) return 1;
    }
    return 0;
}

/* Names introduced by declarations and consts; checked by emit_load/emit_store. */
static char known_names[MAX_SYMS][MAX_IDENT];
static int nknown = 0;

static void add_known(const char *name) {
    if (nknown < MAX_SYMS) snprintf(known_names[nknown++], MAX_IDENT, "%s", name);
}

static int is_known(const char *name) {
    for (int i = 0; i < nknown; i++)
        if (strcmp(known_names[i], name) == 0) return 1;
    return 0;
}

static int ptr_field(const char *n, char *label, size_t lsz, long *off, long *size, int *isptr);
static int is_ptr_string_field(const char *n);

/* A plain name must be declared; record fields resolve to <label>+<offset>. */
static void check_known(const char *name) {
    if (is_known(name) || is_local_name(name)) return;
    /* NAME_RESULT of a %STRINGFNSPEC is an extern, defined by the module that owns NAME */
    for (int i = 0; i < num_externs; i++)
        if (strcmp(extern_names[i], name) == 0) return;
    if (strchr(res_name(name), '+')) return;
    /* P_FIELD of a pointer record (%RECORD(F)%NAME P, P == RECORD(a)) has no label of
     * its own: the access goes through the descriptor P holds, so res_name cannot
     * resolve it and ptr_field is the authority on whether the field exists. */
    {
        char lab[2 * MAX_IDENT];
        long off = 0, size = 0;
        int isptr = 0;
        if (ptr_field(name, lab, sizeof lab, &off, &size, &isptr)) return;
        if (is_ptr_string_field(name)) return;
    }
    fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "undefined name %s (in routine %s)\n", name, cur_routine);
    codegen_errors++;
}

/* A direct 1- or 2-byte record field (REC_FIELD, record count 1): returns 1 and sets
 * the record label, the byte offset and the field's size.  Word-sized LSS.L/ST.C would
 * touch the neighbouring bytes, so these fields use the TB/B sequence instead. */
static int rec_byte_field(const char *n, char *label, size_t lsz, long *off, long *size) {
    for (int i = nrinsts - 1; i >= 0; i--) {
        size_t len = strlen(rinsts[i].name);
        if (strncmp(n, rinsts[i].name, len) != 0 || n[len] != '_') continue;
        if (rinsts[i].count != 1) continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++) {
            if (strcmp(f->fields[k].name, n + len + 1) != 0) continue;
            if ((f->fields[k].size != 1 && f->fields[k].size != 2) || rinsts[i].ptr) return 0;
            snprintf(label, lsz, "%s", res_plain(rinsts[i].name));
            *off = f->fields[k].offset;
            *size = f->fields[k].size;
            return 1;
        }
    }
    return 0;
}

static void emit_literal(long val);
static void emit_addr_of(const char *label);
static void globals_dr_invalidate(void);
static void last_cell_reset(void);

/* DR = the field's own address, TB = size bytes, B = 0; then LSS (DR+B) / ST (DR+B).
 * `LDA label` would load the record's FIRST WORD into DR (Order Code 8.5: LDA loads the
 * operand, not its address), which is a phantom address -- zero for a fresh record -- so a
 * narrow field was written near location 0 and read back from there.  The address is built
 * the same way emit_label_elem_dr builds an element address: emit_addr_of for the record,
 * then IAD.L for the field offset, and the transfer stays the field's own size. */
static void emit_rec_byte_base(const char *label, long off, long size) {
    globals_dr_invalidate();
    last_cell_reset();
    char buf[32];
    emit_literal(off);                       /* ACC = byte offset of the field */
    emit_insn("ST", "IMPELI");
    emit_addr_of(label);                     /* ACC = record address */
    emit_insn("IAD", "IMPELI");            /* ACC = field address */
    emit_insn("ST", "IMPIDSH");            /* word holding the field address */
    emit_insn("LSS", "X'0'");
    emit_insn("ST", "IMPELI");
    emit_insn("LB", "IMPELI");             /* B = 0 */
    emit_insn("LDA", "IMPIDSH");             /* DR low half = field address */
    snprintf(buf, sizeof buf, "X'%08lX'", 0x58000000UL | (unsigned long)size);
    emit_insn("LDTB", buf);               /* TB = size bytes */
}

/* Emit load: LSS.L <label> for LNB-relative load */
/* Pointer records: %RECORD(F)%NAME P keeps a 64-bit descriptor in P (two words:
 * word 0 = type and bound, word 1 = address).  P==RECORD(A) stores A in word 1,
 * and P_FIELD loads the descriptor with LD, so DR addresses the record P points to. */
/* A declaration inside a %BEGIN block is renamed NAME_V<n> by resolve_variable_names,
 * while the record instances stay keyed by the name as parsed.  A lookup therefore also
 * tries the name before that suffix, so a record redeclared in a block is still seen as
 * the pointer record it is (b12dap's `%RECORD(TFRF) %NAME T` local). */
static const char *decl_base_name(const char *n) {
    static char base[2 * MAX_IDENT];
    size_t len = strlen(n), i = len;
    while (i > 0 && isdigit((unsigned char)n[i - 1])) i--;
    if (i < len && i >= 2 && n[i - 1] == 'V' && n[i - 2] == '_') {
        snprintf(base, sizeof base, "%.*s", (int)(i - 2), n);
        return base;
    }
    return n;
}

static int is_ptr_name(const char *n) {
    const char *b = decl_base_name(n);
    for (int i = nrinsts - 1; i >= 0; i--)
        if (rinsts[i].ptr && (strcmp(rinsts[i].name, n) == 0 || strcmp(rinsts[i].name, b) == 0)) return 1;
    return 0;
}

/* P_FIELD of a pointer record: returns 1 and sets the label of P, the byte
 * offset of the field and its size (1, 2 or 4 bytes). */
static int ptr_field(const char *n, char *label, size_t lsz, long *off, long *size, int *isptr) {
    for (int i = nrinsts - 1; i >= 0; i--) {
        size_t len = strlen(rinsts[i].name);
        if (!rinsts[i].ptr || rinsts[i].count != 1) continue;
        if (strncmp(n, rinsts[i].name, len) != 0 || n[len] != '_') continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        /* P_SUB_FIELD: a scalar field of a record-valued field SUB of the pointer's format. */
        for (int k = 0; k < f->nfields; k++) {
            if (f->fields[k].rfmt < 0 || f->fields[k].ptr || f->fields[k].count != 1) continue;
            size_t sl = strlen(f->fields[k].name);
            if (strncmp(n + len + 1, f->fields[k].name, sl) != 0 || n[len + 1 + sl] != '_') continue;
            const rfmt_t *sf = &rfmts[f->fields[k].rfmt];
            for (int j = 0; j < sf->nfields; j++) {
                if (strcmp(sf->fields[j].name, n + len + 2 + sl) != 0) continue;
                if (sf->fields[j].ptr || sf->fields[j].rfmt >= 0 || (sf->fields[j].size != 1 && sf->fields[j].size != 2 && sf->fields[j].size != 4)) return 0;
                snprintf(label, lsz, "%s", res_plain(rinsts[i].name));
                *off = f->fields[k].offset + sf->fields[j].offset;
                *size = sf->fields[j].size;
                *isptr = 0;
                return 1;
            }
        }
        for (int k = 0; k < f->nfields; k++) {
            if (strcmp(f->fields[k].name, n + len + 1) != 0) continue;
            /* a pointer field reads as its address word, the second word of its descriptor */
            *isptr = f->fields[k].ptr;
            if (!*isptr && !f->fields[k].str && f->fields[k].size != 1 && f->fields[k].size != 2 && f->fields[k].size != 4) return 0;
            snprintf(label, lsz, "%s", res_plain(rinsts[i].name));
            *off = f->fields[k].offset + (*isptr ? 4 : 0);
            *size = *isptr ? 4 : f->fields[k].size;
            return 1;
        }
    }
    return 0;
}

/* DR = descriptor of the pointer at label, TB = size bytes, B = field byte offset. */
static void emit_ptr_base(const char *label, long off, long size) {
    globals_dr_invalidate();
    last_cell_reset();
    char buf[32];
    snprintf(buf, sizeof buf, "X'%lX'", (unsigned long)off);
    emit_insn("LSS", buf);
    emit_insn("ST", "IMPELI");
    emit_insn("LB", "IMPELI");             /* B = byte offset of the field */
    emit_insn("LD", label);                /* DR = descriptor the pointer holds */
    snprintf(buf, sizeof buf, "X'%08lX'", 0x58000000UL | (unsigned long)size);
    emit_insn("LDTB", buf);               /* TB = field size */
}

/* Globals-base DR cache (disabled during debugging). */
static int globals_dr_ready = 0;
static void globals_dr_invalidate(void) { globals_dr_ready = 0; }
static void globals_dr_setup(void) {
    if (globals_dr_ready) return;
    globals_dr_ready = 1;
}
/* Consecutive repeat cache for emit_cell_dr: if the immediately previous
 * descriptor was for the same cell/size, DR_HI already holds its address
 * and B is still 0, so no pool or LDA/LDTB is needed. */
static char last_cell_label[2 * MAX_IDENT + 32];
static int last_cell_size = 0;
static int last_cell_valid = 0;
static void last_cell_reset(void) { last_cell_valid = 0; last_cell_label[0] = '\0'; last_cell_size = 0; }

/* DR = descriptor of the cell at label (B = 0, TB = size bytes). The cell's address
 * is taken from the code stream by emit_addr_of, so the access does not depend on the
 * LNB window. */
static void emit_cell_dr(const char *label, int size) {
    globals_dr_invalidate();
    char buf[32];
    char *skip = new_label();
    char *word = new_label();
    emit_insn("J", skip);
    out_write("       ALIGNW\n");
    emit_label(word);
    out_writef("       WORD %s\n", label);
    emit_label(skip);
    in_cell_dr = 1;
    emit_insn("LSS", "X'0'");
    emit_insn("ST", "IMPELI");
    emit_insn("LB", "IMPELI");          /* B = 0 */
    emit_insn("LDA", word);                 /* DR low half = the cell's address */
    snprintf(buf, sizeof buf, "X'%08lX'", 0x58000000UL | (unsigned long)size);
    in_cell_dr = 0;
    emit_insn("LDTB", buf);
    free(skip);
    free(word);
    snprintf(last_cell_label, sizeof last_cell_label, "%s", label);
    last_cell_size = size;
    last_cell_valid = 1;
}

/* DR = descriptor for the variable whose address the by-name cell holds. */
static void emit_byname_dr(const char *name, int size) {
    globals_dr_invalidate();
    last_cell_reset();
    char buf[32];
    emit_insn("LSS", res_name(name));   /* ACC = address held by the cell */
    emit_insn("ST", "IMPIDSH");
    emit_insn("LSS", "X'0'");
    emit_insn("ST", "IMPELI");
    emit_insn("LB", "IMPELI");          /* B = 0 */
    emit_insn("LDA", "IMPIDSH");          /* DR low half = variable address */
    snprintf(buf, sizeof buf, "X'%08lX'", 0x58000000UL | (unsigned long)size);
    emit_insn("LDTB", buf);               /* TB = size bytes */
}

/* ACC (32 bits) -> the by-name variable. */
static void emit_byname_store32(const char *name) {
    emit_insn("ST", "IMPELV");
    emit_byname_dr(name, 4);
    emit_insn("LSS", "IMPELV");
    emit_store_acs(1, "(DR+B)");
}

/* ACC_HI:ACC (ACS = 2) -> the by-name LONG variable. */
static void emit_byname_store64(const char *name) {
    /* the value is complete here, so the depth-0 64-bit temp is free to use */
    emit_insn("ST", "IMPQ0");
    emit_byname_dr(name, 8);
    emit_insn("LSD", "IMPQ0");
    emit_store_acs(2, "(DR+B)");
}

static int const_int_value(const char *name, long *out);
static void record_pconst(const char *name, long val);
static void emit_literal(long val);

/* A %RECORD(F)%NAME parameter: its cell holds the address of the caller's record, so a
 * field is reached through that cell -- cell+offset is the neighbouring parameter, not
 * the field.  Returns 1 and the cell label, the field byte offset and its size. */
static int recparam_field(const char *n, char *label, size_t lsz, long *off, long *size) {
    for (int i = nrinsts - 1; i >= 0; i--) {
        size_t len = strlen(rinsts[i].name);
        if (rinsts[i].ptr != 2 || rinsts[i].count != 1) continue;
        if (strncmp(n, rinsts[i].name, len) != 0 || n[len] != '_') continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++) {
            if (strcmp(f->fields[k].name, n + len + 1) != 0) continue;
            if (f->fields[k].size != 1 && f->fields[k].size != 2 && f->fields[k].size != 4) return 0;
            snprintf(label, lsz, "%s", res_plain(rinsts[i].name));
            *off = f->fields[k].offset;
            *size = f->fields[k].size;
            return 1;
        }
    }
    return 0;
}

/* How a record name is held: -1 not a record, 0 storage at the label, 1 a %NAME
 * descriptor (address in word 1), 2 a %NAME parameter (cell holds the address). */
static int rec_hold(const char *n) {
    for (int i = nrinsts - 1; i >= 0; i--)
        if (rinsts[i].count == 1 && strcmp(rinsts[i].name, n) == 0) return rinsts[i].ptr;
    return -1;
}

/* DR = the record address held in the parameter's cell, B = field byte offset, TB = size. */
static void emit_recparam_base(const char *label, long off, long size) {
    globals_dr_invalidate();
    last_cell_reset();
    char buf[32];
    emit_insn("LSS", label);              /* ACC = the caller's record address */
    emit_insn("ST", "IMPIDSH");
    snprintf(buf, sizeof buf, "X'%lX'", (unsigned long)off);
    emit_insn("LSS", buf);                  /* B = byte offset of the field */
    emit_insn("ST", "IMPELI");
    emit_insn("LB", "IMPELI");
    emit_insn("LDA", "IMPIDSH");            /* DR low half = record address */
    snprintf(buf, sizeof buf, "X'%08lX'", 0x58000000UL | (unsigned long)size);
    emit_insn("LDTB", buf);                 /* TB = field size */
}

static void emit_label_elem_dr(const char *label, int size);
static void emit_addr_of(const char *label);
static void emit_load(const char *name) {
    check_known(name);
    /* A %CONSTINTEGER/%CONST name is a value, not a cell: the assembler writes it as an
     * equate, and LSS on an equate loads from the address the value names
     * (LSS ON with ON=1 reads location 1, i.e. zero). Fold it to a literal instead. */
    {
        long cv;
        if (const_int_value(name, &cv)) { emit_literal(cv); return; }
    }
    if (byname_kind(name)) {
        emit_byname_dr(name, byname_kind(name) == 2 ? 8 : 4);
        emit_load_acs(byname_kind(name) == 2 ? 2 : 1, "(DR+B)");
        return;
    }
    char label[2 * MAX_IDENT + 32];
    long off;
    {
        long roff, rsz;
        if (recparam_field(name, label, sizeof label, &roff, &rsz)) {
            emit_recparam_base(label, roff, rsz);
            emit_load_acs(rsz == 8 ? 2 : 1, "(DR+B)");
            if (rsz == 2) emit_insn("USH", "-16");
            else if (rsz == 1) emit_insn("USH", "-24");
            return;
        }
    }
    {
        long fsz;
        if (rec_byte_field(name, label, sizeof label, &off, &fsz)) {
            emit_rec_byte_base(label, off, fsz);
            emit_load_acs(1, "(DR+B)");
            /* a TB-sized transfer leaves its bytes at the top of ACC */
            emit_insn("USH", fsz == 1 ? "-24" : "-16");
            return;
        }
    }
    {
        char plab[2 * MAX_IDENT + 32];
        long poff, psz;
        int isptr;
        if (ptr_field(name, plab, sizeof plab, &poff, &psz, &isptr)) {
            emit_ptr_base(plab, poff, psz);
            emit_load_acs(psz == 8 ? 2 : 1, "(DR+B)");
            return;
        }
    }
    emit_cell_dr(res_name(name), 4);
    emit_load_acs(1, "(DR+B)");
}

/* Emit store: ST.L <label> for LNB-relative store (.C would be CTB-relative).  ACC holds the value. */
/* 1 while compiling an ST_ASSIGN written with == (see stmt alias) */
static int cur_assign_alias = 0;

static void emit_store(const char *name) {
    check_known(name);
    if (byname_kind(name)) {
        emit_byname_store32(name);
        return;
    }
    char label[2 * MAX_IDENT + 32];
    long off;
    {
        long roff, rsz;
        if (recparam_field(name, label, sizeof label, &roff, &rsz)) {
            emit_insn("ST", "IMPELV");
            emit_recparam_base(label, roff, rsz);
            emit_insn("LSS", "IMPELV");
            if (rsz == 2) emit_insn("USH", "16");
            else if (rsz == 1) emit_insn("USH", "24");
            emit_store_acs(rsz == 8 ? 2 : 1, "(DR+B)");
            return;
        }
    }
    {
        long fsz;
        if (rec_byte_field(name, label, sizeof label, &off, &fsz)) {
            emit_insn("ST", "IMPELV");
            emit_rec_byte_base(label, off, fsz);
            emit_insn("LSS", "IMPELV");
            emit_insn("USH", fsz == 1 ? "24" : "16");
            emit_store_acs(1, "(DR+B)");
            return;
        }
    }
    {
        char plab[2 * MAX_IDENT + 32];
        long poff, psz;
        int isptr;
        if (ptr_field(name, plab, sizeof plab, &poff, &psz, &isptr)) {
            if (isptr && !cur_assign_alias) {
                fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "a pointer field is set with ==, not =\n");
                codegen_errors++;
                return;
            }
            /* == to a by-name field copies the value into it (like =) */
            emit_insn("ST", "IMPELV");
            emit_ptr_base(plab, poff, psz);
            emit_insn("LSS", "IMPELV");
            emit_store_acs(psz == 8 ? 2 : 1, "(DR+B)");
            return;
        }
    }
    /* globals via cached DR=0 base: one word ST (DR+label) */
    emit_insn("ST", "IMPELV");
    emit_cell_dr(res_name(name), 4);
    emit_insn("LSS", "IMPELV");
    emit_store_acs(1, "(DR+B)");
}

/* Emit literal load: LSS <value> for literal */
static void emit_literal(long val) {
    char buf[64];
    if (val < 0 && val >= -131072) {
        /* LSS takes an unsigned 18-bit literal, so 0 - |val| is formed with IAD, whose
         * literal is signed (N = 18 bits) */
        emit_insn("LSS", "X'0'");
        snprintf(buf, sizeof buf, "X'%05lX'", (unsigned long)(val & 0x3FFFFL));
        emit_insn("IAD", buf);
        return;
    }
    unsigned long u = (unsigned long)(val & 0xFFFFFFFFL);
    if (u > 0x3FFFFUL) {
        /* LSS takes only an 18-bit literal: a wider value is a WORD in the code
         * stream, jumped over and loaded back, as emit_addr_of does. */
        char *skip = new_label();
        char *word = new_label();
        emit_insn("J", skip);
        out_write("       ALIGNW\n");
        emit_label(word);
        snprintf(buf, sizeof buf, "X'%08lX'", u);
        out_writef("       WORD %s\n", buf);
        emit_label(skip);
        emit_insn("LSS", word);
        free(skip);
        free(word);
        return;
    }
    snprintf(buf, sizeof buf, "X'%08lX'", u);
    emit_insn("LSS", buf);
}

/* Emit an unconditional jump to <label> with an absolute target, so it reaches any
 * address.  The relative J form only reaches +-256 KB.  The target is an inline WORD
 * after the jump: LB.L loads it into B, and J.B jumps to B.  J.B never falls
 * through, so the WORD is never executed as code.  B is clobbered, which is safe:
 * no jump sits between a B load and its (DR+B) access. */
static void emit_jump(const char *label) {
    char *cell = new_label();
    emit_insn("LB", cell);
    out_write("       J.B\n");
    out_write("       ALIGNW\n");
    emit_label(cell);
    out_writef("       WORD %s\n", label);
    free(cell);
}

/* Emit conditional jump: JAF <label>,X'B' for ACC!=0 (fixed point).
 * Far-safe: trampoline through an absolute jump so a distant target does not
 * overflow the relative displacement. */
static void emit_jaf(const char *label) {
    char *tramp = new_label();
    char *skip = new_label();
    char buf[64];
    snprintf(buf, sizeof buf, "%s,X'B'", tramp);
    emit_insn("JAF", buf);
    snprintf(buf, sizeof buf, "%s", skip);
    emit_insn("J", buf);
    emit_label(tramp);
    emit_jump(label);
    emit_label(skip);
    free(tramp);
    free(skip);
}

/* Emit conditional jump: JAT <label>,X'4' for ACC=0 (fixed point).
 * Far-safe: trampoline through an absolute jump. */
static void emit_jat(const char *label) {
    char *tramp = new_label();
    char *skip = new_label();
    char buf[64];
    snprintf(buf, sizeof buf, "%s,X'4'", tramp);
    emit_insn("JAT", buf);
    snprintf(buf, sizeof buf, "%s", skip);
    emit_insn("J", buf);
    emit_label(tramp);
    emit_jump(label);
    emit_label(skip);
    free(tramp);
    free(skip);
}

/* Emit conditional jump: JCC <label>,<mask> */
/* Far-safe: trampoline through an absolute jump. */
static void emit_jcc(const char *label, unsigned mask) {
    char *tramp = new_label();
    char *skip = new_label();
    char buf[64];
    snprintf(buf, sizeof buf, "%s,X'%X'", tramp, mask);
    emit_insn("JCC", buf);
    snprintf(buf, sizeof buf, "%s", skip);
    emit_insn("J", buf);
    emit_label(tramp);
    emit_jump(label);
    emit_label(skip);
    free(tramp);
    free(skip);
}

/* Emit STOP as the emulator's HALT extension (vme #FE, k"=1 form).  asm2900 has
 * no mnemonic for it, so the word is written directly: vme's cpu_extension_word
 * gives (0xFE>>1)<<25 | 3<<23 | 1<<18 = 0xFF840000. */
static void emit_stop(void) {
    emit_insn("WORD", "X'FF840000'");
}

/* ---- expression codegen ----------------------------------------------- */

/* Operators that codegen can compile to non-constant code.  Anything else (for
 * example bitwise or shift operators on variables) must be a hard error: falling
 * through would silently compile it as a comparison. */
static int is_cmp_op(const char *op) {
    return strcmp(op, "<") == 0 || strcmp(op, ">") == 0 || strcmp(op, "<=") == 0 ||
           strcmp(op, ">=") == 0 || strcmp(op, "==") == 0 || strcmp(op, "=") == 0 ||
           strcmp(op, "#") == 0 || strcmp(op, "<>") == 0 || strcmp(op, "\\=") == 0 ||
           strcmp(op, "\\==") == 0;
}

static void unsupported_op(const char *op) {
    fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "operator '%s' is not supported by codegen on non-constant operands\n", op);
    codegen_errors++;
}

static void compile_load_expr(expr_t *e);
static void compile_expr64(expr_t *e);
static void compile_trunc32(expr_t *e);
static int trunc_rhs = 0;     /* set per statement: the right-hand side is truncated to 32 bits */
static void compile_assign(const char *lhs, expr_t *rhs);
static void emit_str_range(const char *dst, const char *src, expr_t off, expr_t len);
static int emit_rec_elem_field_to_rec(const char *dst, expr_t *rhs);
static void read_name_words(char *out, size_t n);
static void emit_addr_of(const char *target);
static void compile_if(expr_t *cond, stmt_t *thenp, stmt_t *elsesp);
static void compile_unless(expr_t *cond, stmt_t *thenp, stmt_t *elsesp);
static void compile_while(expr_t *cond, stmt_t *body, int negate, int post);
static void compile_stop(void);
static void compile_call(const char *name);
static void compile_label_stmt(const char *name, expr_t *val);
static void compile_stmt_list(stmt_t *list);
static void compile_decl_stmt(const char *name, const char *type, long count, const long *vals, int nvals);
static expr_t make_binop(const char *op, expr_t left, expr_t right);
static void compile_call_expr(expr_t *e);
static void emit_integer_base(expr_t *addr, long size);
static void emit_rec_elem_base(const char *name, const char *field, expr_t *index, expr_t *fidx);
static int rec_field_is_long(const char *name, const char *field);
static int rec_field_bytes(const char *name, const char *field);
static int rec_elem_string_addr(const char *name, const char *field, expr_t *index, expr_t *out);
static void emit_str_copy_to_elem(const char *src, expr_t *base);
static void emit_str_src_byte(const char *src, expr_t off);
static const rfield_t *rec_ptr_field(const char *name, const char *field);
static void emit_ptr_field_store(const char *name, const char *field, expr_t *index, expr_t *rhs);
static int eval_const(const expr_t *e, long *v);
static void compile_const_stmt(const char *name, expr_t *e);
static void compile_return(void);
static void compile_one_stmt(stmt_t *s);
static void note_arrayname_const(const char *name, int islong);
static void compile_expr64(expr_t *e);
static int is_long_expr(expr_t *e);
static int is_long_arrayname(const char *name);
static int elem_bytes(const char *name);
static void note_long_scalar(const char *label);
static int is_long_scalar(const char *name);
static void note_string(const char *label, long cap);
static void note_inline_string(const char *label, long cap);
static expr_t *str_buf_expr(const char *name);
static void compile_string_literal_assign(const char *lhs, const char *text);
static void compile_string_literal_assign_ref(const char *lhs, const char *text);
static void note_string(const char *label, long cap);
static int is_string_name(const char *name);
static long string_cap_of(const char *name);
static expr_t lit_expr(long v);
static void emit_elem_base_sz(const char *name, expr_t *index, int size);
static void emit_dr_at_word(const char *word, long boff);

static void compile_expr(expr_t *e);
static void compile_compare(expr_t *e);

static void compile_load_expr(expr_t *e) {
    if (trunc_rhs && is_long_expr(e)) {
        compile_trunc32(e);
        return;
    }
    if (e->kind == EX_INTEGER) {
        emit_literal(e->ival);
    } else if (e->kind == EX_NAME) {
        emit_load(e->name);
    } else if (e->kind == EX_CALL) {
        compile_call_expr(e);
    } else if (e->kind == EX_BINOP) {
        compile_expr(e);
    } else if (e->kind == EX_FIELD) {
        // Handle record field access: load the value of the field
        sym_t *sym = find_sym(e->name);
        if (!sym) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "undefined symbol %s\n", e->name);
            codegen_errors++;
            return;
        }
        if (sym->record_fmt == -1) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "symbol %s is not a record\n", e->name);
            codegen_errors++;
            return;
        }
        int fmt = sym->record_fmt;
        // Find the field offset
        long offset = 0;
        int found = 0;
        for (int i = 0; i < rfmts[fmt].nfields; i++) {
            if (strcmp(rfmts[fmt].fields[i].name, e->field) == 0) {
                offset = rfmts[fmt].fields[i].offset;
                found = 1;
                break;
            }
        }
        if (!found) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "unknown field %s in record %s\n", e->field, e->name);
            codegen_errors++;
            return;
        }
        // Generate code to load the field value
        // We assume the field is a 32-bit word.
        // Steps:
        //   LDA <base_name>
        //   ST    DR, IMPELV
        //   LDA IMPELV
        //   IAD   #<field_offset>
        //   ST    AC, IMPELV
        //   LSS   IMPELV
        emit_insn("LDA", res_name(e->name));
        emit_insn("ST", "IMPELV");
        emit_insn("LDA", "IMPELV");
        char offset_str[32];
        snprintf(offset_str, sizeof offset_str, "#%ld", offset);
        emit_insn("IAD", offset_str);
        emit_insn("ST", "IMPELV");
        emit_insn("LSS", "IMPELV");
    }
}
/* 2900 ALU words are ACC = ACC OP operand (SFL.md 16.4b), so the left operand
 * must be in ACC.  A right operand that is not a bare name is staged in a
 * compiler temporary IMPTMP<depth> first. */
#define MAX_TEMPS 16
static int temp_depth = 0;

static void compile_int_op(const char *mnemonic, expr_t *left, expr_t *right) {
    int d = temp_depth;
    char tmp[32];
    if (d >= MAX_TEMPS) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "expression nested too deeply\n");
        codegen_errors++;
        return;
    }
    snprintf(tmp, sizeof tmp, "IMPTMP%d", d);
    temp_depth++;
    /* Variable and temp operands are LNB-relative cells, so the ALU op takes the
     * .L modifier (k=01). The assembler interprets bare labels as .L form. */
    long rconst;
    /* A variable name is an LNB-relative cell, so the ALU op can read it directly.  A
     * record field is not a cell of its own -- res_name gives REC+offset, and a %BYTE or
     * %HALFINTEGER field keeps its value in the top byte(s) of that word, so reading the
     * word loses it (Q_B2=66 made 1+Q_B2 come out 1).  Those take the general path. */
    if (right->kind == EX_NAME && !const_int_value(right->name, &rconst) &&
        !strchr(res_name(right->name), '+')) {
        /* a %CONSTINTEGER/%CONST name is a value, and taking it as a cell reads the
         * address it names instead */
        compile_load_expr(left);
        emit_insn(mnemonic, res_name(right->name));
    } else {
        compile_load_expr(right);
        emit_insn("ST", tmp);
        compile_load_expr(left);
        emit_insn(mnemonic, tmp);
    }
    temp_depth--;
}

/* `x >> n` and `x << n` are one instruction, ISH, whose count is signed: a negative
 * count shifts right.  Compiling both to `ISH n` shifted x>>20 LEFT by 20, which is
 * how (P_P1>>20)&15 in the tape module read zero for a request whose action digit
 * was 1, sending every attention down the terminate path.  A constant count is
 * negated here; a count in a cell is staged as 0-n, because ISH.L reads the cell. */
static void compile_shift(const char *op, expr_t *left, expr_t *right) {
    if (strcmp(op, ">>") == 0) {
        long k = 0;
        if (eval_const(right, &k) && k >= 0 && k <= 127) {
            compile_load_expr(left);
            char buf[16];
            snprintf(buf, sizeof buf, "-%ld", k);
            emit_insn("ISH", buf);
            return;
        }
        expr_t neg = make_binop("-", lit_expr(0), *right);
        compile_int_op("ISH", left, &neg);
        return;
    }
    compile_int_op("ISH", left, right);
}

/* a ** b (and the long-real spelling ****): ACC = a raised to the power b, with a zero or
 * negative exponent giving 1.  The loop is emitted rather than unrolled because the
 * exponent is usually a runtime value, and it counts down through the exponent's low
 * word, which is ample for any exponent that is not absurd.  The base and the running
 * product sit in IMPQ cells reserved past the current depths, so evaluating either
 * operand cannot overwrite them. */
static void compile_condition(expr_t *cond, const char *tl, const char *fl);
static void compile_lit64(long v);
static void compile_pow(expr_t *left, expr_t *right, int lng) {
    /* a 64-bit value occupies two adjacent words, so it takes a pair of cells */
    int need = lng ? 5 : 3;
    if (temp_depth + need > MAX_TEMPS) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "expression nested too deeply\n");
        codegen_errors++;
        return;
    }
    int dt = temp_depth;
    char base[16], prod[16], cnt[16];
    snprintf(base, sizeof base, "IMPTMP%d", dt);
    snprintf(prod, sizeof prod, "IMPTMP%d", dt + (lng ? 2 : 1));
    snprintf(cnt, sizeof cnt, "IMPTMP%d", dt + (lng ? 4 : 2));
    temp_depth = dt + need;
    /* the loop's cells are read through compile_load_expr, which checks that a name was
     * declared; the IMPTMP cells are not declarations, so register them once here. */
    static int temps_known = 0;
    if (!temps_known) {
        for (int i = 0; i < MAX_TEMPS; i++) {
            char nm[16];
            snprintf(nm, sizeof nm, "IMPTMP%d", i);
            add_known(nm);
        }
        temps_known = 1;
    }

    if (lng) compile_expr64(left); else compile_load_expr(left);
    emit_insn("ST", base);
    if (lng) compile_lit64(1); else emit_literal(1);
    emit_insn("ST", prod);
    if (lng && is_long_expr(right)) compile_trunc32(right); else compile_load_expr(right);
    emit_insn("ST", cnt);

    char *loop = new_label(), *done = new_label();
    expr_t n;
    memset(&n, 0, sizeof n);
    n.kind = EX_NAME;
    snprintf(n.name, sizeof n.name, "%s", cnt);
    expr_t le = make_binop("<=", n, lit_expr(0));
    compile_condition(&le, done, loop);          /* b <= 0: the product stays 1 */
    emit_label(loop);
    if (lng) { emit_insn("LSD", prod); emit_insn("IMY", base); }
    else { emit_insn("LSS", prod); emit_insn("IMY", base); }
    emit_insn("ST", prod);
    expr_t dec = make_binop("-", n, lit_expr(1));
    compile_load_expr(&dec);
    emit_insn("ST", cnt);
    expr_t ne = make_binop("<>", n, lit_expr(0));
    compile_condition(&ne, loop, done);
    emit_label(done);
    if (lng) emit_insn("LSD", prod); else emit_insn("LSS", prod);
    temp_depth = dt;
}

/* Compile expression for assignment (result in ACC) */
static void compile_expr(expr_t *e) {
    if (is_long_expr(e)) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "a LONG (64-bit) expression needs a LONG destination (in routine %s)\n", cur_routine);
        codegen_errors++;
        return;
    }
    if (e->kind == EX_INTEGER) {
        emit_literal(e->ival);
    } else if (e->kind == EX_NAME) {
        emit_load(e->name);
    } else if (e->kind == EX_CALL) {
        compile_call_expr(e);
    } else if (e->kind == EX_BINOP) {
        const char *op = e->op;
        if (strcmp(op, "+") == 0) {
            compile_int_op("IAD", e->left, e->right);
        } else if (strcmp(op, "/") == 0 || strcmp(op, "//") == 0) {
            compile_int_op("IDV", e->left, e->right);
        } else if (strcmp(op, "-") == 0) {
            compile_int_op("ISB", e->left, e->right);
        } else if (strcmp(op, "*") == 0) {
            compile_int_op("IMY", e->left, e->right);
        } else if (strcmp(op, "&") == 0) {
            compile_int_op("AND", e->left, e->right);
        } else if (strcmp(op, "!") == 0 || strcmp(op, "|") == 0) {
            compile_int_op("OR", e->left, e->right);
        } else if (strcmp(op, "^") == 0 || strcmp(op, "!!") == 0) {
            compile_int_op("NEQ", e->left, e->right);
        } else if (strcmp(op, "<<") == 0 || strcmp(op, ">>") == 0) {
            compile_shift(op, e->left, e->right);
        } else if (strcmp(op, ".") == 0) {
            compile_int_op("ROT", e->left, e->right);
        } else if (strcmp(op, "**") == 0 || strcmp(op, "****") == 0) {
            compile_pow(e->left, e->right, 0);
        } else if (is_cmp_op(op)) {
            /* Comparison operators - leave boolean in ACC */
            compile_compare(e);
        } else {
            unsupported_op(op);
        }
    }
}

/* Compile comparison: leaves 1 in ACC if true, 0 if false */
/* Not-equal operators: # <> \= \== */
static int is_ne_op(const char *op) {
    return strcmp(op, "#") == 0 || strcmp(op, "<>") == 0 || strcmp(op, "\\=") == 0 || strcmp(op, "\\==") == 0;
}

static void compile_compare(expr_t *e) {
    const char *op = e->op;
    char *true_label = new_label();
    char *false_label = new_label();
    char *end_label = new_label();

    /* Load left, subtract right: ACC = left - right */
    compile_int_op("ISB", e->left, e->right);  /* ACC = left - right */

    if (is_ne_op(op)) {
        /* zero (equal) gives 0, otherwise 1 */
        emit_jat(false_label);
        emit_literal(1);
        emit_jump(end_label);
        emit_label(false_label);
        emit_literal(0);
        emit_label(end_label);
        return;
    }
    /* JCC masks test the 2-bit CC left by the ISB: CC 0 equal, 1 less, 2 greater.
     * Mask bit for CC=i is 0x8 >> i (see jcc_selected in cpu.c). */
    if (strcmp(op, "<") == 0) {
        emit_jcc(true_label, 0x4);  /* CC = less */
    } else if (strcmp(op, ">") == 0) {
        emit_jcc(true_label, 0x2);  /* CC = greater */
    } else if (strcmp(op, "<=") == 0) {
        emit_jcc(true_label, 0xC);  /* CC = equal or less */
    } else if (strcmp(op, ">=") == 0) {
        emit_jcc(true_label, 0xA);  /* CC = equal or greater */
    } else if (strcmp(op, "==") == 0 || strcmp(op, "=") == 0) {
        /* left == right  =>  left - right == 0  =>  ACC == 0 */
        emit_jat(true_label);  /* JAT with mask 4 for zero */
    } else if (strcmp(op, "#") == 0 || strcmp(op, "<>") == 0) {
        /* left != right  =>  left - right != 0  =>  ACC != 0 */
        emit_jaf(true_label);  /* JAF with mask B for non-zero */
    } else {
        emit_jaf(true_label);
    }

    /* For <, >, <=, >= we already emitted the test and jump to true_label */
    if (strcmp(op, "<") == 0 || strcmp(op, ">") == 0 || 
        strcmp(op, "<=") == 0 || strcmp(op, ">=") == 0) {
        emit_literal(0);
        emit_jump(end_label);
        emit_label(true_label);
        emit_literal(1);
        emit_label(end_label);
    } else if (strcmp(op, ">=") != 0) {
        /* For == and !=, we jumped to true_label, need to emit false path */
        emit_literal(0);
        emit_jump(end_label);

        emit_label(true_label);
        emit_literal(1);

        emit_label(end_label);
    }
}

/* ---- statement codegen ------------------------------------------------ */

/* P==RECORD(A): store A in the pointer's address word and a fixed type/bound word. */
static void compile_addr_expr(expr_t *a);
static int emit_rec_addr(const char *name);
static void compile_addr_of_expr(expr_t *e);

/* True if e is NAME(i) of a record array: its value is an element address. */
static int is_rec_elem_expr(const expr_t *e) {
    if (e->kind != EX_CALL || e->field[0] || e->nargs != 1) return 0;
    for (int i = 0; i < nrinsts; i++)
        if (strcmp(rinsts[i].name, e->name) == 0 && rinsts[i].count != 1) return 1;
    return 0;
}

/* ACC = address: word 1 of the descriptor of pointer NAME gets ACC, word 0 the type and bound. */
static void emit_pointer_store_acc(const char *name) {
    char base[2 * MAX_IDENT + 32], lab[2 * MAX_IDENT + 40];
    snprintf(base, sizeof base, "%s", res_name(name));
    snprintf(lab, sizeof lab, "%s+4", base);
    emit_insn("ST", lab);                 /* descriptor word 1: address */
    emit_literal(0x58000004L);              /* descriptor word 0: type and bound */
    emit_insn("ST", base);
}

static void emit_pointer_set(const char *name, expr_t *addr) {
    compile_addr_of_expr(addr);             /* ACC = record address */
    emit_pointer_store_acc(name);
}

static void compile_str_concat(const char *lhs, expr_t *rhs);
static int is_string_fn_call(const expr_t *e);
static int is_strarr_elem(const expr_t *e);
static void compile_string_from_addr(const char *dst, expr_t *addr);
static int is_rec_arr_string_field(const expr_t *e);
static int is_rec_single_string_arr(const expr_t *e);
static void compile_string_to_addr(expr_t *addr, const char *src);
static void compile_string_to_addr_from_elem(expr_t *addr, expr_t *base);
static void str_operand_to_cell(expr_t *p, const char *cell);
static int rec_chain_off(const char *name, const char *field, expr_t *index, expr_t *fidx,
                         int nseg, const fseg_t *segs, expr_t *off, int *size);
static int emit_rec_chain_base(const char *name, const char *field, expr_t *index, expr_t *fidx,
                               int nseg, const fseg_t *segs);
static expr_t make_call1(const char *fn, expr_t arg);
static expr_t name_expr(const char *n);

static void compile_assign(const char *lhs, expr_t *rhs) {
    /* R_S = <string>: a %STRING field is laid out exactly like a %STRING
     * variable -- a header word, then its buffer inline -- so it is assigned
     * through the same machinery, with the field's label+offset as the name and
     * its declared size (minus the header) as the capacity.  Without this the
     * statement fell through to the single-word store, which wrote a length or
     * an address over the header and left the characters unset. */
    {
        char slab[2 * MAX_IDENT + 32];
        long scap = 0;
        if (rec_string_field(lhs, slab, sizeof slab, &scap)) {
            note_inline_string(slab, scap);
            compile_assign(slab, rhs);
            return;
        }
    }
    if (emit_rec_elem_field_to_rec(lhs, rhs)) return;
    if (is_ptr_string_field(lhs) && is_rec_arr_string_field(rhs)) {
        /* Q_S = PROCA(i)_S, Q a %NAME record: copy the source to the scratch string,
         * then its characters into the pointer-held field's buffer. */
        compile_assign("IMPSTR", rhs);
        expr_t src = name_expr("IMPSTR");
        compile_assign(lhs, &src);
        return;
    }
    if (is_string_name(lhs) && !rec_field_is_nonstr(lhs)) {
        if (rhs->kind == EX_CALL && !rhs->field[0] && strcasecmp(rhs->name, "STRING") == 0 && rhs->nargs == 1) {
            compile_string_from_addr(lhs, &rhs->args[0]);
            return;
        }
        if (rhs->kind == EX_CALL && !rhs->field[0] && strcasecmp(rhs->name, "SUBSTRING") == 0 && rhs->nargs == 3 &&
            rhs->args[0].kind == EX_NAME) {
            char srcname[MAX_IDENT];
            snprintf(srcname, sizeof srcname, "%s", rhs->args[0].name);
            expr_t off = make_binop("-", rhs->args[1], lit_expr(1));
            expr_t len = make_binop("-", make_binop("+", rhs->args[2], lit_expr(1)), rhs->args[1]);
            emit_str_range(lhs, srcname, off, len);
            return;
        }
        if (rhs->kind == EX_INTEGER && rhs->isstr) {
            compile_string_literal_assign(lhs, rhs->name);
            return;
        }
        if (is_rec_single_string_arr(rhs)) {
            /* T = REC_FIELD(i), a %STRING array field of a single record: the element's
             * header word sits at REC + the field's offset + (i - lo) * element size and
             * its characters from there + 4, so it reads like STRING(ADDR(...)).  Without
             * this the piece loop resolved the folded name to the field's first element. */
            expr_t addr = make_call1("ADDR", *rhs);
            compile_string_from_addr(lhs, &addr);
            return;
        }
        if (rhs->kind == EX_NAME || is_string_fn_call(rhs) || is_strarr_elem(rhs) || is_rec_arr_string_field(rhs) || is_rec_single_string_arr(rhs) ||
            (rhs->kind == EX_BINOP && strcmp(rhs->op, ".") == 0)) {
            compile_str_concat(lhs, rhs);
            return;
        }
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "assigning a non-literal value to string %s is not supported\n", lhs);
        codegen_errors++;
        return;
    }
    if (rhs->kind == EX_CALL && !rhs->field[0] && strcasecmp(rhs->name, "RECORD") == 0 &&
        rhs->nargs == 1 && is_ptr_name(lhs)) {
        emit_pointer_set(lhs, &rhs->args[0]);
        return;
    }
    if (is_iarrayname_label(res_name(lhs)) && rhs->kind == EX_NAME && !rhs->field[0]) {
        /* S==A: S's cell takes A's base address */
        emit_addr_of(res_name(rhs->name));
        emit_insn("ST", res_name(lhs));
        return;
    }
    if (is_ptr_name(lhs) && !cur_assign_alias && !trunc_rhs &&
        rhs->kind == EX_INTEGER && !rhs->isstr && rhs->ival == 0) {
        /* P = 0 on a record name clears the record P addresses, as the manual's zero
         * form does for record storage; without this it stored zero into the name cell
         * and every P_field afterwards addressed a null record. */
        for (int i = nrinsts - 1; i >= 0; i--) {
            if (!rinsts[i].ptr || strcmp(rinsts[i].name, lhs) != 0) continue;
            if (rinsts[i].fmt < 0) break;
            long size = rfmts[rinsts[i].fmt].size;
            emit_rec_addr(lhs);
            emit_insn("ST", "IMPELV");
            for (long w = 0; w < size; w += 4) {
                emit_dr_at_word("IMPELV", w);
                emit_literal(0);
                emit_insn("ST", "(DR+B)");
            }
            return;
        }
    }
    if (is_ptr_name(lhs)) {
        /* P==R or P==R_F, a record or one of its fields: the value is the record's
         * address (a record field is stored inline, so a field's address is the
         * record's plus the field's offset). */
        if (rhs->kind == EX_NAME && !rhs->field[0] && emit_rec_addr(rhs->name)) {
            emit_pointer_store_acc(lhs);
            return;
        }
        /* P==A(i) or P==Q_F: the value is an address. */
        compile_addr_of_expr(rhs);
        emit_pointer_store_acc(lhs);
        return;
    }
    {
        /* R_P == R / R_P == R_F, a %NAME field: the value is the address of the record
         * (a record field is inline, so it is the record's address plus the offset),
         * not the first word stored there. */
        char plab[2 * MAX_IDENT + 32];
        long poff, psz;
        int isptr = 0;
        expr_t *addr = rhs;
        if (rhs->kind == EX_CALL && !rhs->field[0] && rhs->nargs == 1 &&
            strcasecmp(rhs->name, "RECORD") == 0) addr = &rhs->args[0];
        if (ptr_field(lhs, plab, sizeof plab, &poff, &psz, &isptr) && isptr &&
            addr->kind == EX_NAME && !addr->field[0] && emit_rec_addr(addr->name)) {
            emit_store(lhs);
            return;
        }
    }
    if (byname_kind(lhs) == 2) {
        compile_expr64(rhs);
        emit_byname_store64(lhs);
        return;
    }
    if (is_long_scalar(lhs)) {
        /* 64-bit value -> ACC_HI:ACC at ACS = 2; ST at ACS = 2 writes both words */
        compile_expr64(rhs);
        emit_store_acs(2, res_name(lhs));
        return;
    }
    compile_load_expr(rhs);
    emit_store(lhs);
}

/* Compile condition: generate code that jumps to true_label if cond is true,
 * false_label if cond is false. */
static void emit_resolve(expr_t *e, const char *true_label, const char *false_label);

static void emit_str_byte_cell(const char *src, expr_t off, const char *cell);
static int str_cmp_literal(expr_t *cond, const char *tl, const char *fl, int ne);
static int str_cmp_names(expr_t *cond, const char *tl, const char *fl, int ne);

static void compile_condition(expr_t *cond, const char *true_label, const char *false_label) {
    if (cond->kind == EX_INTEGER) {   /* constant condition from a dead %AND group */
        emit_jump(cond->ival ? true_label : false_label);
        return;
    }
    if (cond->kind == EX_RESOLVE) {   /* S -> A.(D).B: a condition that also performs the split */
        emit_resolve(cond, true_label, false_label);
        return;
    }
    if (cond->kind == EX_BINOP && is_cmp_op(cond->op) &&
        cond->left->kind == EX_BINOP && is_cmp_op(cond->left->op)) {
        /* chained comparison a<=b<=c means (a<=b) %AND (b<=c) */
        expr_t mid, both;
        memset(&mid, 0, sizeof mid);
        memset(&both, 0, sizeof both);
        mid.kind = EX_BINOP;
        snprintf(mid.op, sizeof mid.op, "%s", cond->op);
        mid.left = cond->left->right;
        mid.right = cond->right;
        both.kind = EX_BINOP;
        snprintf(both.op, sizeof both.op, "%s", "%AND");
        both.left = cond->left;
        both.right = &mid;
        compile_condition(&both, true_label, false_label);
        return;
    }
    if (cond->kind == EX_BINOP && strcmp(cond->op, "%NOT") == 0) {
        /* %NOT c: the operand's true and false exits swap */
        compile_condition(cond->left, false_label, true_label);
        return;
    }
    if (cond->kind == EX_BINOP && strcmp(cond->op, "%OR") == 0) {
        /* a %OR b: a true -> true_label; a false falls through to b */
        char *mid = new_label();
        compile_condition(cond->left, true_label, mid);
        emit_label(mid);
        compile_condition(cond->right, true_label, false_label);
        return;
    }
    if (cond->kind == EX_BINOP && strcmp(cond->op, "%AND") == 0) {
        /* a %AND b: a false -> false_label; a true falls through to b */
        char *mid = new_label();
        compile_condition(cond->left, mid, false_label);
        emit_label(mid);
        compile_condition(cond->right, true_label, false_label);
        return;
    }
    if (cond->kind == EX_BINOP) {
        const char *op = cond->op;
        if (strcmp(op, "<<") == 0 || strcmp(op, ">>") == 0) {
            /* A shift is a value-producing expression, not a comparison: the
             * condition is the truthiness of the shifted value. */
            compile_load_expr(cond);
            emit_insn("IAD", "0");
            emit_jcc(true_label, 0x6);  /* CC 1 or 2 -> non-zero */
            emit_jump(false_label);
            return;
        }
        if (strcmp(op, "&") == 0 || strcmp(op, "!") == 0 || strcmp(op, "|") == 0 || strcmp(op, "^") == 0) {
            compile_load_expr(cond);
            emit_insn("IAD", "0");
            emit_jcc(true_label, 0x6);  /* CC 1 or 2 -> non-zero */
            emit_jump(false_label);
            return;
        }
        if (!is_cmp_op(op)) {
            unsupported_op(op);
            return;
        }
        /* A string compared with a literal (TAPE: %IF T_DSN="NOLABEL") is a
         * character comparison, not an integer one: the literal used to reach the
         * integer path and load as its length, so the test was false whatever the
         * string held. */
        if ((strcmp(op, "=") == 0 || strcmp(op, "==") == 0 || is_ne_op(op)) &&
            str_cmp_literal(cond, true_label, false_label, is_ne_op(op)))
            return;
        /* Load left, subtract right: ACC = left - right */
        if (is_long_expr(cond->left) || is_long_expr(cond->right)) {
            /* 64-bit comparison: ACC_HI:ACC = left - right at ACS = 2, so the flags
             * are those of the full 64-bit difference. */
            expr_t d;
            memset(&d, 0, sizeof d);
            d.kind = EX_BINOP;
            snprintf(d.op, sizeof d.op, "%s", "-");
            d.left = cond->left;
            d.right = cond->right;
            compile_expr64(&d);
        } else {
            compile_int_op("ISB", cond->left, cond->right);  /* ACC = left - right */
        }

        /* JCC masks test the CC left by the ISB/compare: CC 0 equal, 1 less, 2 greater. */
        if (strcmp(op, "<") == 0) {
            emit_jcc(true_label, 0x4);  /* CC = less */
            emit_jump(false_label);
        } else if (strcmp(op, ">") == 0) {
            emit_jcc(true_label, 0x2);  /* CC = greater */
            emit_jump(false_label);
        } else if (strcmp(op, "<=") == 0) {
            emit_jcc(true_label, 0xC);  /* CC = equal or less */
            emit_jump(false_label);
        } else if (strcmp(op, ">=") == 0) {
            emit_jcc(true_label, 0xA);  /* CC = equal or greater */
            emit_jump(false_label);
        } else if (strcmp(op, "==") == 0 || strcmp(op, "=") == 0) {
            emit_jat(true_label);  /* JAT with mask 4 for zero */
            emit_jump(false_label);
        } else if (is_ne_op(op)) {
            emit_jat(false_label);  /* zero: equal, so not-equal is false */
            emit_jump(true_label);
        } else {
            /* Default: treat as boolean expression */
            emit_jaf(true_label);
            emit_jump(false_label);
        }
    } else {
        /* Simple boolean expression (name or integer) */
        compile_load_expr(cond);
        emit_jaf(true_label);  /* Jump if non-zero (true) */
        emit_jump(false_label);
    }
}

static void compile_if(expr_t *cond, stmt_t *thenp, stmt_t *elsesp) {
    char *then_label = new_label();
    char *endif_label = new_label();
    char *elselabel = NULL;

    if (elsesp) {
        elselabel = new_label();
        compile_condition(cond, then_label, elselabel);
    } else {
        compile_condition(cond, then_label, endif_label);
    }

    emit_label(then_label);

    if (thenp) compile_stmt_list(thenp);

    if (elsesp) {
        emit_jump(endif_label);
        emit_label(elselabel);
        if (elsesp) compile_stmt_list(elsesp);
    }

    emit_label(endif_label);
}

/* %UNLESS cond: the body runs when cond is false (an IF with the test negated). */
static void compile_unless(expr_t *cond, stmt_t *thenp, stmt_t *elsesp) {
    char *then_label = new_label();
    char *endif_label = new_label();
    char *elselabel = elsesp ? new_label() : endif_label;

    compile_condition(cond, elselabel, then_label);
    emit_label(then_label);
    if (thenp) compile_stmt_list(thenp);
    if (elsesp) {
        emit_jump(endif_label);
        emit_label(elselabel);
        compile_stmt_list(elsesp);
    }
    emit_label(endif_label);
}

static void compile_while(expr_t *cond, stmt_t *body, int negate, int post) {
    char *start_label = new_label();
    char *exit_label = new_label();
    char outer_exit[sizeof cur_exit];
    snprintf(outer_exit, sizeof outer_exit, "%s", cur_exit);
    snprintf(cur_exit, sizeof cur_exit, "%s", exit_label);

    char *body_label = new_label();
    if (post) {
        /* %UNTIL cond %CYCLE: the body runs first and the test then decides whether to
         * repeat, so the body always runs once and the iteration that makes the test true
         * is included -- imp8004's line reader stores its terminating NL that way. */
        emit_label(body_label);
        if (body) compile_stmt_list(body);
        emit_label(start_label);
        /* repeat while the test is false, so a true test leaves the loop */
        compile_condition(cond, exit_label, body_label);
    } else {
        emit_label(start_label);
        if (negate) compile_condition(cond, exit_label, body_label);
        else compile_condition(cond, body_label, exit_label);

        emit_label(body_label);

        if (body) compile_stmt_list(body);

        emit_jump(start_label);
    }
    emit_label(exit_label);
    snprintf(cur_exit, sizeof cur_exit, "%s", outer_exit);
}

/* %EXIT: leave the innermost loop, or the routine when not in a loop. */
static void compile_exit_stmt(void) {
    if (cur_exit[0]) { emit_jump(cur_exit); return; }
    if (!cur_routine[0]) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "%%EXIT outside a routine\n");
        codegen_errors++;
        return;
    }
    char rexit[2 * MAX_IDENT + 16];
    snprintf(rexit, sizeof rexit, "%s_EXIT", cur_routine);
    emit_jump(rexit);
}

/* %RETURN: leave the routine. Unlike %EXIT it ignores any enclosing loop, and unlike
 * %STOP it does not halt the program -- EMAS IMP80 uses it to end a routine early
 * (imp8004.imp: %RETURN %UNLESS ...). Outside a routine there is nowhere to return
 * to, so it halts, which is what %STOP does. */
static void compile_return_stmt(void) {
    if (!cur_routine[0]) { emit_stop(); return; }
    char rexit[2 * MAX_IDENT + 16];
    snprintf(rexit, sizeof rexit, "%s_EXIT", cur_routine);
    emit_jump(rexit);
}

/* %CYCLE body %REPEAT (bare: loops until %EXIT), or %CYCLE v=a,step,limit (counted). */
static void compile_cycle(stmt_t *s) {
    char outer_exit[sizeof cur_exit];
    snprintf(outer_exit, sizeof outer_exit, "%s", cur_exit);
    char *start_label = new_label();
    char *exit_label = new_label();
    snprintf(cur_exit, sizeof cur_exit, "%s", exit_label);
    if (!s->name[0] && s->has_until) {
        /* %CYCLE body %REPEAT %UNTIL cond: test after each pass, leave when true. */
        emit_label(start_label);
        compile_stmt_list(s->body);
        compile_condition(&s->until, exit_label, start_label);
    } else if (!s->name[0]) {
        emit_label(start_label);
        compile_stmt_list(s->body);
        emit_jump(start_label);
    } else {
        compile_assign(s->name, &s->rhs);
        emit_label(start_label);
        expr_t var;
        memset(&var, 0, sizeof var);
        var.kind = EX_NAME;
        snprintf(var.name, sizeof var.name, "%s", s->name);
        long step = 0;
        int down = eval_const(&s->index, &step) && step < 0;
        expr_t test = make_binop(down ? ">=" : "<=", var, s->limit);
        char *body_label = new_label();
        compile_condition(&test, body_label, exit_label);
        emit_label(body_label);
        compile_stmt_list(s->body);
        expr_t inc = make_binop("+", var, s->index);
        compile_assign(s->name, &inc);
        emit_jump(start_label);
    }
    emit_label(exit_label);
    snprintf(cur_exit, sizeof cur_exit, "%s", outer_exit);
}

static void compile_stop(void) {
    emit_stop();
}

/* Parameter signatures of the routines defined in this file.  A %STRING parameter
 * is a descriptor of its own (header + buffer address); a call copies the caller's
 * descriptor into it, so the callee shares the caller's buffer. */
/* By-name keywords: %INTEGERNAME, and %LONGINTEGERNAME lexed as %LONGINTEGER %NAME.
 * *base is the type word of the names that follow: 0 INTEGER, 1 LONGINTEGER, -1 other.
 * Returns 1 when the names that follow are passed by name. */
static int byname_keyword(const char *kw, int *base) {
    size_t n = strlen(kw);
    if (strcasecmp(kw, "%NAME") == 0) return *base >= 0;
    int named = n > 4 && strcasecmp(kw + n - 4, "NAME") == 0;
    char typ[MAX_IDENT];
    if (named) snprintf(typ, sizeof typ, "%.*s", (int)(n - 4), kw);
    else snprintf(typ, sizeof typ, "%s", kw);
    *base = strcasecmp(typ, "%INTEGER") == 0 ? 0 : strcasecmp(typ, "%LONGINTEGER") == 0 ? 1 : -1;
    return named && *base >= 0;
}

#define MAX_SIG_PARAMS 16
typedef struct {
    char name[MAX_IDENT];
    int np;
    char pname[MAX_SIG_PARAMS][MAX_IDENT];
    char pcell[MAX_SIG_PARAMS][MAX_IDENT]; /* "_P<n>": positional cell suffix */
    int pstr[MAX_SIG_PARAMS];
    int pref[MAX_SIG_PARAMS];   /* %STRINGNAME: passed by name, capacity kept in a NAMECAP cell */
    int pbyname[MAX_SIG_PARAMS];
    int plong[MAX_SIG_PARAMS];  /* %LONGINTEGER value parameter: two words, passed as a 64-bit value */
    int isfn;  /* INTEGERFN: callers load the result word after the call */
    int isstr; /* %STRING(n) %FN: the result is the string NAME_RESULT */
    int islong; /* %LONGINTEGERFN: the result is a 64-bit value in NAME_RESULT (two words) */
} routine_sig_t;
static routine_sig_t sigs[MAX_EXTERNS];
static int nsigs = 0;

/* IMP80 names may contain spaces (SAFE IS READ, DUMP TABLE).  A declaration keeps them but a
 * use site arrives with the words joined, so names are compared with the spaces removed. */
static void xg_canon(const char *in, char *out, size_t n) {
    size_t j = 0;
    for (size_t i = 0; in[i] && j + 1 < n; i++)
        if (in[i] != ' ') out[j++] = in[i];
    out[j] = '\0';
}

static int xg_same_name(const char *a, const char *b) {
    char ca[MAX_IDENT], cb[MAX_IDENT];
    xg_canon(a, ca, sizeof ca);
    xg_canon(b, cb, sizeof cb);
    return strcmp(ca, cb) == 0;
}

/* A name declared by a %...SPEC is an external routine or function, defined in another
 * chapter: a use with an argument list is a call to it. */
static int xg_is_extern_name(const char *name) {
    for (int i = 0; i < num_externs; i++)
        if (xg_same_name(extern_names[i], name)) return 1;
    return 0;
}

static const routine_sig_t *find_sig(const char *name) {
    for (int i = 0; i < nsigs; i++)
        if (xg_same_name(sigs[i].name, name)) return &sigs[i];
    return NULL;
}

/* A by-name scalar parameter's pointee size: 8 for %LONGINTEGERNAME, else 4.
 * Decl storage for a by-ref cell is always a 4-byte pointer; the store/load through
 * it must use the pointee size. */
static int xg_byname_pointee_size(const char *owner, const char *pname) {
    const routine_sig_t *g = find_sig(owner);
    if (!g) return 4;
    for (int i = 0; i < g->np; i++)
        if (xg_same_name(g->pname[i], pname)) return g->pbyname[i] == 2 ? 8 : 4;
    return 4;
}

/* Externals the emulator services on the host (see host_call in src/main.c).  Each gets a stub,
 * EXIT, at its label and the storage for its arguments; the stubs go after the program's STOP,
 * so they are never fallen into.  Defined here because register_host_service_sigs runs before
 * the argument emitters. */
static const char *host_services[] = {"WRITE", "PRINTSTRING", "NEWLINE", NULL};

/* The host services the emulator implements have fixed argument layouts.  Registering them as
 * signatures means a program needs no %ROUTINESPEC to call them: a call stores its arguments
 * into their cells and emit_host_services defines the stub.  Without this the call became a
 * plain EXTRN, nothing defined the label, and the program jumped to address 0 (illegal
 * opcode 0x00) instead of printing.  A routine the program defines itself is already in sigs
 * and is left alone. */
static void register_host_service_sigs(void) {
    for (int h = 0; host_services[h]; h++) {
        if (find_sig(host_services[h]) || nsigs >= MAX_EXTERNS) continue;
        routine_sig_t *g = &sigs[nsigs++];
        memset(g, 0, sizeof *g);
        snprintf(g->name, sizeof g->name, "%s", host_services[h]);
        if (strcmp(host_services[h], "WRITE") == 0) {
            g->np = 2;
            snprintf(g->pname[0], MAX_IDENT, "V");
            snprintf(g->pname[1], MAX_IDENT, "W");
        } else if (strcmp(host_services[h], "PRINTSTRING") == 0) {
            g->np = 1;
            snprintf(g->pname[0], MAX_IDENT, "S");
            g->pstr[0] = 1;
        }
        for (int i = 0; i < g->np; i++)
            snprintf(g->pcell[i], MAX_IDENT, "_P%d", i);
    }
}

/* TOSTRING(c): the built-in one-character string of byte value c. Its value is left in
 * the one-byte cell IMPTOS, which is registered as a %STRING(1) in gen_imp80. */
static int is_tostring_call(const expr_t *e) {
    return e->kind == EX_CALL && !e->field[0] && e->nargs == 1 &&
           strcasecmp(e->name, "TOSTRING") == 0 && !find_sig(e->name);
}

/* STRING(addr): the counted string at addr, read as a string operand. */
static int is_string_addr_call(const expr_t *e) {
    return e->kind == EX_CALL && !e->field[0] && e->nargs == 1 &&
           strcasecmp(e->name, "STRING") == 0 && !find_sig(e->name);
}

/* A call to a %STRING(n) %FN routine, whose value is left in NAME_RESULT. */
static int is_string_fn_call(const expr_t *e) {
    if (e->kind != EX_CALL || e->field[0]) return 0;
    if (is_tostring_call(e)) return 1;
    const routine_sig_t *g = find_sig(e->name);
    if (g && g->isstr) return 1;
    return strfnspec_cap(e->name) > 0;
}

static void emit_addr_of(const char *target);

/* %CONSTSTRING(n) NAME(lo:hi) = "a", "b", ...: a string-literal array, registered so that
 * NAME(i) can be passed where a %STRING is expected. */
typedef struct {
    char name[MAX_IDENT];
    long lo;
    int count;
    long cap;          /* declared character capacity of one element */
    int inline_elem;   /* elements are inline counted strings, not pointers to a descriptor */
    int ndims;         /* 1 or 2 (name(lo:hi, lo2:hi2)) */
    long lo2;          /* lower bound of dim 2, 0 when 1-D */
    long dim2;         /* number of elements along dim 2 = the row stride of the flat table */
} strarr_t;
static strarr_t *strarrs = NULL;
static int nstrarrs = 0;
static const strarr_t *find_string_array(const char *name) {
    for (int i = 0; i < nstrarrs; i++)
        if (strcasecmp(strarrs[i].name, name) == 0) return &strarrs[i];
    return NULL;
}
static void emit_string_copy_from_array(const expr_t *a, const char *dst);
static expr_t sub_lo(expr_t e, long lo);

/* An element NAME(i) of a %CONSTSTRING array, used as a string value. */
static int is_strarr_elem(const expr_t *e) {
    if (e->kind != EX_CALL || e->field[0] || find_sig(e->name)) return 0;
    const strarr_t *sa = find_string_array(e->name);
    if (!sa) return 0;
    return e->nargs == 1 ? (sa->ndims == 1) : (sa->ndims == 2 && e->nargs == 2);
}

/* NN(i)_FIELD read as a string operand, where NN is a record array and FIELD a %STRING
 * field of its format.  Such a read is copied to a cell via STRING(ADDR(...)). */
static int is_rec_arr_string_field(const expr_t *e) {
    if (e->kind != EX_CALL || !e->field[0] || e->nargs != 1 || e->fidx) return 0;
    for (int i = nrinsts - 1; i >= 0; i--) {
        if (strcmp(rinsts[i].name, e->name) != 0) continue;
        /* a %RECORD(F)%ARRAYNAME array keeps its base address in its own cell: AFDS(J) */
        if (rinsts[i].count == 1 && !rinsts[i].arrparam) continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++)
            if (strcmp(f->fields[k].name, e->field) == 0) return f->fields[k].str && f->fields[k].count == 1;
        return 0;
    }
    return 0;
}

/* REC_FIELD(i) read as a string operand, where REC is a single record and FIELD a
 * %STRING array field of its format: the element is a string at offset + (i-lo)*size. */
static int is_rec_single_string_arr(const expr_t *e) {
    if (e->kind != EX_CALL || e->field[0] || e->nargs != 1 || e->fidx) return 0;
    /* the lexer joins REC FIELD(i) into one name, REC_FIELD with the blanks removed */
    for (int i = nrinsts - 1; i >= 0; i--) {
        if (rinsts[i].count != 1) continue;
        size_t len = strlen(rinsts[i].name);
        if (strncmp(e->name, rinsts[i].name, len) != 0 || e->name[len] != '_') continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++)
            if (f->fields[k].str && f->fields[k].count > 1 && strcmp(f->fields[k].name, e->name + len + 1) == 0)
                return 1;
    }
    return 0;
}

/* The lexer folds REC_FIELD(i) into one name.  If NAME is REC_FIELD and REC is a single
 * record with a non-string array field FIELD, split it into REC and FIELD. */
static int split_rec_array_field(const char *name, char *rec, size_t rsz, char *fld, size_t fsz) {
    for (int i = nrinsts - 1; i >= 0; i--) {
        if (rinsts[i].count != 1) continue;
        size_t len = strlen(rinsts[i].name);
        if (strncmp(name, rinsts[i].name, len) != 0 || name[len] != '_') continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++) {
            if (strcmp(f->fields[k].name, name + len + 1) != 0) continue;
            if (f->fields[k].str || f->fields[k].count <= 1) return 0;
            snprintf(rec, rsz, "%s", rinsts[i].name);
            snprintf(fld, fsz, "%s", f->fields[k].name);
            return 1;
        }
    }
    return 0;
}

/* REC_FIELD of a single record REC, where FIELD is a %STRING array field: returns the
 * field (and the record instance through *rout), or NULL.  The lexer folds the name
 * into one token, so REC and FIELD are matched by prefix as in split_rec_array_field. */
static const rfield_t *single_rec_str_arr_field(const char *name, const rinst_t **rout) {
    for (int i = nrinsts - 1; i >= 0; i--) {
        if (rinsts[i].count != 1 || rinsts[i].ptr) continue;
        size_t len = strlen(rinsts[i].name);
        if (strncmp(name, rinsts[i].name, len) != 0 || name[len] != '_') continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++) {
            const rfield_t *fd = &f->fields[k];
            if (!fd->str || fd->count <= 1) continue;
            if (strcmp(fd->name, name + len + 1) != 0) continue;
            if (rout) *rout = &rinsts[i];
            return fd;
        }
    }
    return NULL;
}

/* Integer arguments: evaluate each one and store it into the callee's parameter
 * word (CALLEE_PARAM), which the callee reads as a plain variable. */
/* By-name argument: the callee's cell gets the address of the caller's variable. */
static void extern_param_cell(const char *callee, const char *pname);

static void emit_byname_arg(const routine_sig_t *g, int i, const expr_t *a) {
    char dst[2 * MAX_IDENT + 32];
    if (a->kind == EX_CALL && (a->nargs == 1 || a->nargs == 2)) {
        /* An array element NAME(i) or record element NAME(i)_FIELD is a variable: its address
         * is computed as for ADDR. */
        expr_t e = *a;
        compile_addr_expr(&e);
    } else {
        if (a->kind != EX_NAME || a->field[0]) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "by-name argument %d of %s must be a variable\n", i + 1, g->name);
            codegen_errors++;
            return;
        }
        check_known(a->name);
        if (byname_kind(a->name) || is_arrparam_name(a->name)) emit_insn("LSS", res_name(a->name));
        else emit_addr_of(res_name(a->name));
    }
    snprintf(dst, sizeof dst, "%s_%s", g->name, g->pcell[i]);
    emit_insn("ST", dst);
}

/* ---- the call stack ----
 * A recursive call reuses the caller's static cells, so across a call the caller's own
 * %INTEGER cells and parameters, and the IMPTMP temporaries, are pushed onto a software
 * stack (IMPSTK, top word IMPSP) and popped after it.  Pushes and pops are LIFO, so each
 * activation finds its values again.  The stack is 8192 words; it is not bounds-checked. */

/* DR = descriptor of the word whose address is held in cell */
static void emit_dr_at_addr_cell(const char *cell) {
    globals_dr_invalidate();
    last_cell_reset();
    last_cell_reset();
    last_cell_reset();
    emit_insn("LSS", cell);
    emit_insn("ST", "IMPIDSH");
    emit_insn("LSS", "X'0'");
    emit_insn("ST", "IMPELI");
    emit_insn("LB", "IMPELI");          /* B = 0 */
    emit_insn("LDA", "IMPIDSH");
    emit_insn("LDTB", "X'58000004'");    /* TB = one word */
}

static void emit_jaf_acc(const char *label);

/* Push the word at label onto the stack.  IMPSP moves in steps of 4 from IMPSTK, so it
 * reaches IMPSTKEND exactly when the stack is full: halt there instead of overwriting. */
static void stack_push(const char *word) {
    char *ok = new_label();
    emit_insn("LSS", "IMPSP");
    emit_insn("ISB", "IMPSTKLIM");     /* ACC = IMPSP - IMPSTKEND, zero when full */
    emit_jaf_acc(ok);                    /* not full: ACC != 0, continue */
    emit_stop();
    emit_label(ok);
    free(ok);
    /* IMPSTKA = old IMPSP, IMPSP += 4 (ACC holds the guard's difference, so reload) */
    emit_insn("LSS", "IMPSP");
    emit_insn("ST", "IMPSTKA");
    emit_insn("IAD", "X'4'");
    emit_insn("ST", "IMPSP");
    /* Load value first (descriptor load clobbers DR), stash, then address stack slot */
    emit_insn("LSS", word);
    emit_insn("ST", "IMPQ0");
    emit_dr_at_addr_cell("IMPSTKA");
    emit_insn("LSS", "IMPQ0");
    emit_insn("ST", "(DR+B)");
}

/* Pop the top word of the stack into the word at label */
static void stack_pop(const char *word) {
    emit_insn("LSS", "IMPSP");
    emit_insn("IAD", "X'3FFFC'");         /* -4 */
    emit_insn("ST", "IMPSP");
    emit_insn("ST", "IMPSTKA");
    emit_dr_at_addr_cell("IMPSTKA");
    emit_insn("LSS", "(DR+B)");
    emit_insn("ST", word);
}

/* ---- recursion -----------------------------------------------------------
 * A call from routine C must save C's cells only when the callee can run C again,
 * i.e. C is reachable from its own callees.  The rename pass has already given every
 * routine a unique name, so calls are matched by name over the module AST. */
#define MAX_CALLEE_NAMES 1024
typedef struct { const char *name[MAX_CALLEE_NAMES]; int n; } names_t;
static stmt_t *module_body = NULL;

static int names_has(const names_t *a, const char *s) {
    for (int i = 0; i < a->n; i++)
        if (strcmp(a->name[i], s) == 0) return 1;
    return 0;
}

/* 0 when the list is full */
static int names_add(names_t *a, const char *s) {
    if (a->n >= MAX_CALLEE_NAMES) return 0;
    a->name[a->n++] = s;
    return 1;
}

/* Same fields that rename_refs_expr follows, plus the resolution parts */
static int callees_expr(names_t *out, const expr_t *e) {
    if (!e) return 1;
    switch (e->kind) {
    case EX_BINOP:
        return callees_expr(out, e->left) && callees_expr(out, e->right);
    case EX_CALL:
        if (!names_add(out, e->name)) return 0;
        for (int i = 0; i < e->nargs; i++)
            if (!callees_expr(out, &e->args[i])) return 0;
        return 1;
    case EX_RESOLVE:
        if (!callees_expr(out, e->left) || !callees_expr(out, e->more)) return 0;
        for (int i = 0; i < e->nargs; i++)
            if (!callees_expr(out, &e->args[i])) return 0;
        return 1;
    default:
        return 1;
    }
}

static int callees_list(names_t *out, const stmt_t *list) {
    for (const stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_CALL && !names_add(out, s->name)) return 0;
        for (int i = 0; i < s->ncargs; i++)
            if (!callees_expr(out, &s->cargs[i])) return 0;
        if (!callees_expr(out, &s->rhs) || !callees_expr(out, &s->index) ||
            !callees_expr(out, &s->limit) || !callees_expr(out, &s->until))
            return 0;
        if (!callees_list(out, s->body) || !callees_list(out, s->thenp) || !callees_list(out, s->elsesp))
            return 0;
    }
    return 1;
}

static const stmt_t *find_routine_def(const stmt_t *list, const char *name) {
    for (const stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_ROUTINE && strcmp(s->name, name) == 0) return s;
        const stmt_t *d = find_routine_def(s->body, name);
        if (!d) d = find_routine_def(s->thenp, name);
        if (!d) d = find_routine_def(s->elsesp, name);
        if (d) return d;
    }
    return NULL;
}

/* 1 when name is reachable from its own callees.  On overflow the answer is 1, which
 * keeps the frame saves (the safe choice). */
static int routine_is_recursive(const char *name) {
    const stmt_t *def = find_routine_def(module_body, name);
    if (!def) return 0;
    names_t work, seen;
    memset(&work, 0, sizeof work);
    memset(&seen, 0, sizeof seen);
    if (!callees_list(&work, def->body)) return 1;
    for (int i = 0; i < work.n; i++) {
        const char *n = work.name[i];
        if (strcmp(n, name) == 0) return 1;
        if (names_has(&seen, n)) continue;
        if (!names_add(&seen, n)) return 1;
        const stmt_t *d = find_routine_def(module_body, n);
        if (!d) continue;
        names_t next;
        memset(&next, 0, sizeof next);
        if (!callees_list(&next, d->body)) return 1;
        for (int k = 0; k < next.n; k++)
            if (!names_add(&work, next.name[k])) return 1;
    }
    return 0;
}

/* The cells a call inside the current routine must preserve: its parameters (except
 * string ones, which are descriptors copied by emit_string_args) and its %INTEGER
 * locals.  Main has none: nothing calls back into it. */
static char frame_labs[512][2 * MAX_IDENT + 40];
static char frame_names[512][2 * MAX_IDENT + 40];  /* the cell's name as is_long_scalar sees it */
static int frame_cells_collect(void) {
    int n = 0;
    if (!cur_routine[0]) return 0;
    /* only a routine that a call from itself can re-enter needs its cells saved */
    if (!routine_is_recursive(cur_routine)) return 0;
    const routine_sig_t *g = find_sig(cur_routine);
    if (g)
        for (int i = 0; i < g->np && n < 512; i++)
            if (!g->pstr[i]) {
                snprintf(frame_labs[n], sizeof frame_labs[0], "%s_%s", cur_routine, g->pcell[i]);
                snprintf(frame_names[n], sizeof frame_names[0], "%s", g->pname[i]);
                n++;
            }
    for (int i = 0; i < nlocals && n < 512; i++)
        if ((local_int[i] || local_long[i]) && local_byname[i] == 0 && strcmp(local_owner[i], cur_routine) == 0) {
            snprintf(frame_labs[n], sizeof frame_labs[0], "%s_%s", local_owner[i], local_names[i]);
            snprintf(frame_names[n], sizeof frame_names[0], "%s", local_names[i]);
            n++;
        }
    return n;
}

/* A LONG cell is two words. It is saved through IMPLV as a 64-bit value (LSD.L/ST.L),
 * so both words go on the stack, the high word first, and come back the same way. */
static void frame_push(void) {
    int n = frame_cells_collect();
    for (int i = 0; i < n; i++) {
        if (is_long_scalar(frame_names[i])) {
            emit_insn("LSD", frame_labs[i]);
            emit_insn("ST", "IMPLV");
            stack_push("IMPLVH");
            stack_push("IMPLV");
        } else {
            stack_push(frame_labs[i]);
        }
    }
}

static void frame_pop(void) {
    int n = frame_cells_collect();
    for (int i = n - 1; i >= 0; i--) {
        if (is_long_scalar(frame_names[i])) {
            stack_pop("IMPLV");
            stack_pop("IMPLVH");
            emit_insn("LSD", "IMPLV");
            emit_insn("ST", frame_labs[i]);
        } else {
            stack_pop(frame_labs[i]);
        }
    }
}

static void emit_int_args(const char *callee, const expr_t *args, int nargs) {
    register_host_service_sigs();
    const routine_sig_t *g = find_sig(callee);
    if (!g) return;
    int n = nargs < g->np ? nargs : g->np;
    /* Every value is computed before any parameter is written: an argument may call the
     * callee again (directly or through a recursive call), which overwrites the parameter
     * cells.  So each value goes onto the stack first and is popped into its cell after. */
    for (int i = 0; i < n; i++) {
        extern_param_cell(callee, g->pcell[i]);
        if (g->pbyname[i]) {
            emit_byname_arg(g, i, &args[i]);
            continue;
        }
        if (g->pstr[i]) continue;
        expr_t a = args[i];
        /* A record argument is passed by its address: storage is reached with the label,
         * a %NAME descriptor through its address word, and a %NAME parameter's cell holds
         * the address already.  Loading the name's first word would pass record data. */
        if (a.kind == EX_NAME) {
            int rh = rec_hold(a.name);
            if (rh == 0) {
                emit_addr_of(res_plain(a.name));
                emit_insn("ST", "IMPSTKV");
                stack_push("IMPSTKV");
                continue;
            }
            if (rh == 1) {
                char lbl[2 * MAX_IDENT + 16];
                snprintf(lbl, sizeof lbl, "%s+4", res_name(a.name));
                emit_insn("LSS", lbl);          /* word 1 of the descriptor is the address */
                emit_insn("ST", "IMPSTKV");
                stack_push("IMPSTKV");
                continue;
            }
            if (rh == 2) {
                compile_expr(&a);                  /* the cell already holds the address */
                emit_insn("ST", "IMPSTKV");
                stack_push("IMPSTKV");
                continue;
            }
        }
        if (g->plong[i]) {
            /* 64-bit value: ST.L writes the pair IMPLV (low) and IMPLVH (high); both are pushed */
            compile_expr64(&a);
            emit_insn("ST", "IMPLV");
            stack_push("IMPLVH");
            stack_push("IMPLV");
            continue;
        }
        /* a LONG value passed to a 32-bit parameter keeps its low 32 bits, as in an
         * assignment to a 32-bit variable */
        if (is_long_expr(&a)) compile_trunc32(&a);
        else compile_expr(&a);
        emit_insn("ST", "IMPSTKV");
        stack_push("IMPSTKV");
    }
    for (int i = n - 1; i >= 0; i--) {
        if (g->pbyname[i] || g->pstr[i]) continue;
        char dst[2 * MAX_IDENT + 32];
        snprintf(dst, sizeof dst, "%s_%s", callee, g->pcell[i]);
        if (g->plong[i]) {
            /* the low word is on top of the stack, then the high word; the cell is two
             * adjacent words, so the high word is the word after the low one */
            stack_pop("IMPLV");
            stack_pop("IMPLVH");
            emit_insn("LSD", "IMPLV");          /* ACC_HI:ACC = both words */
            emit_insn("ST", dst);
            continue;
        }
        stack_pop(dst);
    }
}

static int concat_to_scratch(const expr_t *arg, int i, const char *callee);

static void extern_cap_cell(const char *callee, const char *pname);
static void str_operand_to_cell(expr_t *p, const char *cell);
static void emit_str_dst_byte(const char *dst, expr_t off);
static void emit_byte_store_at(expr_t addr);

/* The declared capacity of a %STRING parameter of a routine defined in this module,
 * or -1 when it is not known (an external routine's storage is in its own module). */
static long param_string_cap(const char *callee, const char *pname) {
    const stmt_t *def = find_routine_def(module_body, callee);
    if (!def) return -1;
    for (const stmt_t *d = def->body; d; d = d->next)
        if (d->kind == ST_DECL && strcmp(d->name, pname) == 0 &&
            (strcmp(d->type, "%STRPARAM") == 0 || strcmp(d->type, "%STRING") == 0))
            return d->rhs.ival;
    return -1;
}

static void emit_string_args(const char *callee, const expr_t *args, int nargs) {
    register_host_service_sigs();
    const routine_sig_t *g = find_sig(callee);
    if (!g) return;
    for (int i = 0; i < nargs && i < g->np; i++) {
        extern_param_cell(callee, g->pcell[i]);
        if (!g->pstr[i]) continue;
        if (g->pref[i]) {
            /* %STRINGNAME: the caller's own string, passed by name.  STRING(addr) names a
             * counted string that has no variable: its descriptor (header, then the buffer
             * at addr+4) is built into the callee's cell, as ATT's ATTU(STRING(ADDR(MSG(0)))).
             * The capacity is unknown, so the maximum is passed. */
            if (is_string_addr_call(&args[i])) {
                char d0[2 * MAX_IDENT + 32], d4[2 * MAX_IDENT + 40], dcap[2 * MAX_IDENT + 40];
                snprintf(d0, sizeof d0, "%s_%s", callee, g->pcell[i]);
                snprintf(d4, sizeof d4, "%s_%s+4", callee, g->pcell[i]);
                snprintf(dcap, sizeof dcap, "%s_%sCAP", callee, g->pcell[i]);
                expr_t saddr = args[i].args[0];
                expr_t hdr = make_call1("INTEGER", saddr);
                compile_load_expr(&hdr);
                emit_insn("ST", d0);               /* the counted string's header */
                compile_load_expr(&saddr);
                emit_insn("IAD", "X'4'");          /* its characters start at addr + 4 */
                emit_insn("ST", d4);
                emit_literal(255);
                emit_insn("ST", dcap);
                continue;
            }
            if (is_rec_arr_string_field(&args[i])) {
                /* NAME(i)_FIELD, a %STRING field of a record-array element: its descriptor
                 * is its header word at the field address and its characters at + 4, exactly
                 * like a string found in memory, but the capacity is the field's declared
                 * length, not 255. */
                char d0[2 * MAX_IDENT + 32], d4[2 * MAX_IDENT + 40], dcap[2 * MAX_IDENT + 40];
                snprintf(d0, sizeof d0, "%s_%s", callee, g->pcell[i]);
                snprintf(d4, sizeof d4, "%s_%s+4", callee, g->pcell[i]);
                snprintf(dcap, sizeof dcap, "%s_%sCAP", callee, g->pcell[i]);
                expr_t base;
                expr_t hdr;
                long cap = 255;
                if (rec_elem_string_addr(args[i].name, args[i].field, &args[i].args[0], &base)) {
                    for (int ri = nrinsts - 1; ri >= 0; ri--) {
                        if (strcmp(rinsts[ri].name, args[i].name) != 0) continue;
                        const rfmt_t *f = &rfmts[rinsts[ri].fmt];
                        for (int k = 0; k < f->nfields; k++)
                            if (f->fields[k].str && strcmp(f->fields[k].name, args[i].field) == 0) {
                                if (f->fields[k].size > 0) cap = f->fields[k].size - 4;  /* declared chars */
                                break;
                            }
                        break;
                    }
                    hdr = make_call1("INTEGER", base);
                    compile_load_expr(&hdr);
                    emit_insn("ST", d0);
                    compile_load_expr(&base);
                    emit_insn("IAD", "X'4'");
                    emit_insn("ST", d4);
                    emit_literal(cap);
                    emit_insn("ST", dcap);
                    continue;
                }
            }
            if (args[i].kind != EX_NAME || !(is_string_name(args[i].name) || is_rec_string_name(args[i].name))) {
                fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "argument %d of %s must be a %%STRING variable (passed by name)\n", i + 1, callee);
                codegen_errors++;
                continue;
            }
            extern_cap_cell(callee, g->pcell[i]);
        }
        char src[2 * MAX_IDENT + 32], dst[2 * MAX_IDENT + 32];
        char src4[2 * MAX_IDENT + 40], dst4[2 * MAX_IDENT + 40];
        int rec = 0;   /* a record field: its buffer address is computed, not loaded */
        int lit = 0;   /* a literal: its characters live in the code stream, not in store */
        if (args[i].kind == EX_NAME && is_rec_string_name(args[i].name)) {
            snprintf(src, sizeof src, "%s", res_name(args[i].name));
            rec = 1;
        } else if (args[i].kind == EX_INTEGER && args[i].isstr) {
            /* literal: the characters are copied into the callee's own buffer below
             * (see the `lit` case), so no descriptor is laid out here */
            lit = 1;
        } else if (args[i].kind == EX_CALL && args[i].nargs == 1 && !args[i].field[0] &&
                   find_string_array(args[i].name)) {
            char dstc[2 * MAX_IDENT + 32];
            snprintf(dstc, sizeof dstc, "%s_%s", callee, g->pcell[i]);
            emit_string_copy_from_array(&args[i], dstc);
            continue;
        } else if (args[i].kind == EX_BINOP && strcmp(args[i].op, ".") == 0) {
            /* a concatenation a.b.c: built into the IMPSTR scratch string first */
            if (!concat_to_scratch(&args[i], i, callee)) continue;
            snprintf(src, sizeof src, "IMPSTR");
        } else if (is_string_addr_call(&args[i])) {
            /* STRING(addr): the counted string at addr is copied to a scratch cell first */
            expr_t tmp = args[i];
            str_operand_to_cell(&tmp, "IMPCS0");
            snprintf(src, sizeof src, "IMPCS0");
        } else if (is_string_fn_call(&args[i])) {
            /* a string function result: called and copied to a scratch cell first */
            expr_t tmp = args[i];
            str_operand_to_cell(&tmp, "IMPCS0");
            snprintf(src, sizeof src, "IMPCS0");
        } else if (is_rec_arr_string_field(&args[i]) || is_rec_single_string_arr(&args[i])) {
            /* NAME(i)_FIELD, a %STRING field of a record-array element: copied into IMPCS0
             * from its address, then passed like a plain string variable */
            expr_t addr = make_call1("ADDR", args[i]);
            compile_string_from_addr("IMPCS0", &addr);
            snprintf(src, sizeof src, "IMPCS0");
            rec = 0;
        } else if (is_strarr_elem(&args[i])) {
            /* U(i), an element of a %STRING / %CONSTSTRING array: copied into the
             * callee's own buffer like a STRING(addr) argument */
            char dstc[2 * MAX_IDENT + 32];
            snprintf(dstc, sizeof dstc, "%s_%s", callee, g->pcell[i]);
            emit_string_copy_from_array(&args[i], dstc);
            continue;
        } else {
            if (args[i].kind != EX_NAME || !is_string_name(args[i].name)) {
                fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "argument %d of %s must be a %%STRING variable or literal (kind %d, name %s)\n", i + 1, callee, args[i].kind, (args[i].kind == EX_NAME || args[i].kind == EX_CALL) ? args[i].name : "-");
                codegen_errors++;
                continue;
            }
            snprintf(src, sizeof src, "%s", res_name(args[i].name));
        }
        snprintf(dst, sizeof dst, "%s_%s", callee, g->pcell[i]);
        snprintf(src4, sizeof src4, "%s+4", src);
        snprintf(dst4, sizeof dst4, "%s+4", dst);
        /* A by-value %STRING parameter may be assigned to by the callee (tape_all's
         * REPORT sets its MESS).  The assignment writes through the descriptor, so
         * the buffer must be writable store: a literal's characters live in the code
         * stream, and writing them overwrites the program with the message's text.
         * So a literal is copied into the callee's own buffer and the parameter is
         * pointed there, instead of at the literal. */
        long cap = lit ? param_string_cap(callee, g->pname[i]) : -1;
        long nlit = lit ? (long)strlen(args[i].name) : 0;
        if (cap >= 0 && nlit > cap) nlit = cap;
        if (lit) emit_literal(nlit * 256 + 0x1A);  /* header: length and type */
        else emit_insn("LSS", src);              /* header: length and type */
        emit_insn("ST", dst);
        if (lit) {
            char bufl[2 * MAX_IDENT + 40];
            snprintf(bufl, sizeof bufl, "%s_%sBUF", callee, g->pcell[i]);
            add_extern(bufl);  /* the callee's buffer, defined by the module that owns callee */
            emit_addr_of(bufl);
            emit_insn("ST", dst4);               /* the text goes to the callee's buffer */
            for (long k = 0; k < nlit; k++) {
                /* a string byte sits in the top byte of ACC (see emit_str_dst_byte) */
                emit_literal((long)(unsigned char)args[i].name[k] << 24);
                expr_t kx = lit_expr(k);
                emit_str_dst_byte(dst, kx);
            }
        } else if (rec) {
            emit_addr_of(src4);  /* buffer address: the field's address + 4 */
            emit_insn("ST", dst4);
        } else {
            emit_insn("LSS", src4);   /* buffer address */
            emit_insn("ST", dst4);
        }
        if (g->pref[i]) {
            /* the capacity: a constant for the caller's string, else the NAMECAP cell the
             * caller's own %STRINGNAME parameter holds */
            char dcap[2 * MAX_IDENT + 40];
            snprintf(dcap, sizeof dcap, "%s_%sCAP", callee, g->pcell[i]);
            long c = string_cap_of(args[i].name);
            if (c >= 0) {
                expr_t lc = lit_expr(c);
                compile_load_expr(&lc);
            } else {
                char scap[2 * MAX_IDENT + 40];
                snprintf(scap, sizeof scap, "%sCAP", res_name(args[i].name));
                emit_insn("LSS", scap);
            }
            emit_insn("ST", dcap);
        }
    }
}

/* After a call, the caller's %STRINGNAME string takes the callee's length header. The
 * buffer address is the one copied in, so only the header needs copying back.  A
 * %STRING field of a record-array element (NAME(i)_FIELD) has its header copied back
 * into the field's header word in the element. */
static void emit_string_copy_out(const char *callee, const expr_t *args, int nargs) {
    const routine_sig_t *g = find_sig(callee);
    if (!g) return;
    for (int i = 0; i < nargs && i < g->np; i++) {
        if (!g->pref[i]) continue;
        char src[2 * MAX_IDENT + 32];
        snprintf(src, sizeof src, "%s_%s", callee, g->pcell[i]);
        if (args[i].kind == EX_NAME) {
            char dst[2 * MAX_IDENT + 32];
            snprintf(dst, sizeof dst, "%s", res_name(args[i].name));
            emit_insn("LSS", src);
            emit_insn("ST", dst);
            continue;
        }
        if (is_rec_arr_string_field(&args[i])) {
            expr_t base;
            if (rec_elem_string_addr(args[i].name, args[i].field, &args[i].args[0], &base)) {
                emit_insn("LSS", src);
                emit_insn("ST", "IMPELV");
                expr_t hb = base;
                emit_integer_base(&hb, 4);
                emit_insn("LSS", "IMPELV");
                emit_insn("ST", "(DR+B)");
            }
        }
    }
}

static int is_defined_routine(const char *name);

/* The host service table is defined above, beside register_host_service_sigs, because the
 * argument emitters need the signatures before emit_host_services runs. */

/* An external callee's argument cells (CALLEE_PARAM) are defined by the callee's own
 * module, so they are declared EXTRN like the routine. Host services get their cells
 * from emit_host_services instead. */
static void extern_param_cell(const char *callee, const char *pname) {
    if (is_defined_routine(callee)) return;
    for (size_t h = 0; host_services[h]; h++)
        if (strcmp(host_services[h], callee) == 0) return;
    char cell[2 * MAX_IDENT + 32];
    snprintf(cell, sizeof cell, "%s_%s", callee, pname);
    add_extern(cell);
}

/* The capacity cell of a %STRINGNAME parameter of an external callee (see emit_string_args). */
static void extern_cap_cell(const char *callee, const char *pname) {
    if (is_defined_routine(callee)) return;
    for (size_t h = 0; host_services[h]; h++)
        if (strcmp(host_services[h], callee) == 0) return;
    char cell[2 * MAX_IDENT + 40];
    snprintf(cell, sizeof cell, "%s_%sCAP", callee, pname);
    add_extern(cell);
}

static void emit_host_services(void) {
    for (int h = 0; host_services[h]; h++) {
        int used = 0;
        for (int i = 0; i < num_externs; i++)
            if (strcmp(extern_names[i], host_services[h]) == 0) used = 1;
        const routine_sig_t *g = find_sig(host_services[h]);
        if (!used || !g) continue;
        emit_label_col1(host_services[h]);
        emit_insn("EXIT", "");
        for (int i = 0; i < g->np; i++) {
            char lab[2 * MAX_IDENT + 32];
            snprintf(lab, sizeof lab, "%s_%s", host_services[h], g->pcell[i]);
            emit_label_col1(lab);
            out_write("       WORD 0\n");          /* descriptor word 0: length and type */
            if (g->pstr[i]) {
                /* descriptor word 1: the buffer address the caller points at its own text,
                 * followed by the buffer itself, which a string literal is copied into.  A
                 * literal that was handed the literal's own address in the code stream would
                 * let the host read it, so the caller always copies into this buffer. */
                char buf[2 * MAX_IDENT + 40];
                out_write("       WORD 0\n");
                snprintf(buf, sizeof buf, "%s_%sBUF", host_services[h], g->pcell[i]);
                emit_label_col1(buf);
                for (int k = 0; k < 64; k++) out_write("       WORD 0\n");
            }
        }
        if (strcmp(host_services[h], "NEWLINE") == 0) {
            /* NEWLINE takes no parameters, so the host is given a one-byte string instead:
             * a counted descriptor holding "\n" that the emulator's PRINTSTRING service
             * prints.  The runner wires P at this label, pointing at NEWLINE_S. */
            emit_label_col1("NEWLINE_S");
            out_write("       WORD X'0000011A'\n");   /* length 1, string type */
            out_write("       WORD NEWLINE_SBUF\n");  /* buffer address */
            emit_label_col1("NEWLINE_SBUF");
            out_write("       WORD X'0A000000'\n");   /* byte 10, in the word's top byte */
        }
    }
}

/* A call to a routine not defined in this file (statement or expression) is external. */
/* CALL is relative too, so it reaches only +-256 KB.  The call is a near CALL to a
 * trampoline placed right after it: the trampoline loads the callee's absolute
 * address into B and jumps there with J.B, as emit_jump does.  CALL stacks the
 * address of the word after it, which is a short J over the trampoline, so the
 * callee's EXIT returns past the whole sequence.  B is clobbered: no call sits
 * between a B load and its (DR+B) access. */
static void compile_call(const char *name) {
    if (!is_defined_routine(name)) add_extern(name);
    globals_dr_invalidate(); last_cell_reset(); /* CALL clobbers DR/B */
    char *near = new_label(), *after = new_label(), *cell = new_label();
    emit_insn("CALL", near);
    emit_insn("J", after);
    emit_label(near);
    emit_insn("LB", cell);
    out_write("       J.B\n");
    out_write("       ALIGNW\n");
    emit_label(cell);
    out_writef("       WORD %s\n", name);
    emit_label(after);
    free(near);
    free(after);
    free(cell);
}

/* A callee uses the same global IMPTMP temporaries as its caller, so a call inside an
 * expression would overwrite the caller's pending operands.  The temporaries live at the
 * call are pushed onto the call stack before it and popped after it.  The callee's
 * arguments are built through those same temporaries (a literal's characters, a
 * concatenation, a record-array field), so the save covers the argument setup as well:
 * `I = FLDLEN("AB") + 5` staged the 5 in IMPTMP0 and the literal's character stores then
 * overwrote it, making the sum 2 instead of 7. */
static void compile_call_with_args(const char *name, const expr_t *args, int nargs) {
    int live = temp_depth;
    char tmp[32];
    for (int i = 0; i < live; i++) {
        snprintf(tmp, sizeof tmp, "IMPTMP%d", i);
        stack_push(tmp);
    }
    emit_int_args(name, args, nargs);
    emit_string_args(name, args, nargs);
    compile_call(name);
    for (int i = live - 1; i >= 0; i--) {
        snprintf(tmp, sizeof tmp, "IMPTMP%d", i);
        stack_pop(tmp);
    }
}

/* A user label is scoped to its routine: <routine>_LB_<name>. */
static void label_sym(const char *name, char *buf, size_t n) {
    snprintf(buf, n, "%s_LB_%s", cur_routine[0] ? cur_routine : "MAIN", name);
}

/* ---- switch labels ----
 * NAME(n): defines entry n of switch NAME.  Each one is a label of the routine it sits in.
 * A computed jump ->NAME(expr) compares expr with each entry the routine defines.
 * Index values that match no entry fall through. */
typedef struct { char owner[MAX_IDENT]; char name[MAX_IDENT]; long val; } swlab_t;
static swlab_t *swlabs = NULL;
static int nswlabs = 0;

static void sw_label_name(const char *name, long v, char *buf, size_t n) {
    snprintf(buf, n, "SW_%s_%s%ld", name, v < 0 ? "M" : "P", v < 0 ? -v : v);
}

static void add_switch_label(const char *owner, const char *name, long v) {
    swlabs = realloc(swlabs, (size_t)(nswlabs + 1) * sizeof *swlabs);
    if (!swlabs) { fprintf(stderr, "imp80: out of memory\n"); exit(1); }
    snprintf(swlabs[nswlabs].owner, sizeof swlabs[nswlabs].owner, "%s", owner);
    snprintf(swlabs[nswlabs].name, sizeof swlabs[nswlabs].name, "%s", name);
    swlabs[nswlabs].val = v;
    nswlabs++;
}

/* Before codegen: record every switch label with the routine that defines it. */
static void collect_switch_labels(const stmt_t *list, const char *owner) {
    for (const stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_LABEL && s->sw_label) {
            long v = 0;
            if (eval_const(&s->index, &v)) add_switch_label(owner, s->name, v);
        }
        if (s->kind == ST_ROUTINE) {
            collect_switch_labels(s->body, s->name);
        } else {
            collect_switch_labels(s->thenp, owner);
            collect_switch_labels(s->elsesp, owner);
            collect_switch_labels(s->body, owner);
        }
    }
}

static void compile_switch_label(const stmt_t *s) {
    long v = 0;
    if (!eval_const(&s->index, &v)) {
        fprintf(stderr, "imp80: line %d: switch label '%s' needs a constant subscript\n", cur_line, s->name);
        codegen_errors++;
        return;
    }
    char lbl[2 * MAX_IDENT + 32], sym[2 * MAX_IDENT + 48];
    sw_label_name(s->name, v, lbl, sizeof lbl);
    label_sym(lbl, sym, sizeof sym);
    emit_label(sym);
}

/* ->NAME(expr): compare expr with each entry of NAME that this routine defines. */
static void compile_switch_jump(const char *name, expr_t *idx) {
    int any = 0;
    for (int i = 0; i < nswlabs; i++) {
        if (strcmp(swlabs[i].name, name) != 0 || strcmp(swlabs[i].owner, cur_routine) != 0) continue;
        any = 1;
        char lbl[2 * MAX_IDENT + 32], sym[2 * MAX_IDENT + 48];
        sw_label_name(name, swlabs[i].val, lbl, sizeof lbl);
        label_sym(lbl, sym, sizeof sym);
        char *t = new_label();
        char *f = new_label();
        expr_t cond = make_binop("=", *idx, lit_expr(swlabs[i].val));
        compile_condition(&cond, t, f);
        emit_label(t);
        emit_jump(sym);
        emit_label(f);
    }
    if (!any) {
        fprintf(stderr, "imp80: line %d: switch '%s' has no labels in this routine\n", cur_line, name);
        codegen_errors++;
    }
}

static void compile_goto_stmt(const char *name) {
    char sym[2 * MAX_IDENT + 16];
    label_sym(name, sym, sizeof sym);
    emit_jump(sym);
}

static void compile_label_stmt(const char *name, expr_t *val) {
    if (val && val->kind == EX_INTEGER) {
        char buf[64];
        snprintf(buf, sizeof buf, "X'%08lX'", (unsigned long)val->ival);
        char dir[128];
        snprintf(dir, sizeof dir, "&%s", name);
        emit_directive(dir, buf);
    } else {
        char sym[2 * MAX_IDENT + 16];
        label_sym(name, sym, sizeof sym);
        emit_label(sym);
    }
}

/* %CONSTSTRING(n) NAME = "text": a string descriptor that already holds the text.
 * The buffer is at least `size` characters, or the text length if that is longer. */
static void compile_const_string_decl(const char *name, const char *text, long size) {
    add_known(name);
    size_t n = strlen(text);
    size_t cap = size > (long)n ? (size_t)size : n;
    note_string(res_name(name), (long)cap);
    emit_label_col1(res_name(name));
    out_writef("       WORD X'%08lX'\n", (unsigned long)(n * 256 + 0x1A));
    char bufl[2 * MAX_IDENT + 40];
    snprintf(bufl, sizeof bufl, "%sBUF", res_name(name));
    out_writef("       WORD %s\n", bufl);
    emit_label_col1(bufl);
    size_t nwords = cap ? (cap + 3) / 4 : 1;
    for (size_t w = 0; w < nwords; w++) {
        unsigned long v = 0;
        for (int b = 0; b < 4; b++) {
            size_t k = w * 4 + (size_t)b;
            v = (v << 8) | (k < n ? (unsigned char)text[k] : ' ');
        }
        out_writef("       WORD X'%08lX'\n", v);
    }
}

/* %CONSTSTRING(n) NAME(lo:hi) = "a", ...: a table of 4-byte pointers, one per element,
 * each pointing at a string descriptor (header, buffer pointer, packed text). */
static void compile_string_array_decl(const stmt_t *s) {
    add_known(s->name);
    strarrs = realloc(strarrs, (nstrarrs + 1) * sizeof *strarrs);
    if (!strarrs) { fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "out of memory\n"); exit(1); }
    snprintf(strarrs[nstrarrs].name, sizeof strarrs[nstrarrs].name, "%s", s->name);
    strarrs[nstrarrs].lo = s->lo;
    strarrs[nstrarrs].count = s->nvals;
    strarrs[nstrarrs].cap = s->rhs.ival;
    strarrs[nstrarrs].inline_elem = s->ncargs == 0;
    strarrs[nstrarrs].ndims = s->ndims > 0 ? s->ndims : 1;
    strarrs[nstrarrs].lo2 = s->lo2;
    strarrs[nstrarrs].dim2 = s->stride;
    nstrarrs++;
    int count = s->nvals;
    if (s->ncargs == 0) {
        /* %STRING(n)%ARRAY NAME(lo:hi) with no literals: every element is an inline counted
         * string (a header word, then n characters), so NAME(i) is its own header and
         * ADDR(NAME(i)) is the element's address (MOVE(LN*19, ADDR(U(1)), ADR) in b03user).
         * Before this the whole declaration was dropped, so the name had no storage. */
        emit_label_col1(res_name(s->name));
        long cap = s->rhs.ival;
        long nwords = cap > 0 ? (cap + 3) / 4 : 0;
        for (int i = 0; i < count; i++) {
            out_writef("       WORD X'%08lX'\n", (unsigned long)0x1A);
            for (long w = 0; w < nwords; w++) out_writef("       WORD 0\n");
        }
        return;
    }
    char **desc = calloc((size_t)count + 1, sizeof *desc);
    char **buf = calloc((size_t)count + 1, sizeof *buf);
    if (!desc || !buf) { fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "out of memory\n"); exit(1); }
    emit_label_col1(res_name(s->name));
    for (int i = 0; i < count; i++) {
        desc[i] = new_label();
        out_writef("       WORD %s\n", desc[i]);
    }
    for (int i = 0; i < count; i++) {
        const char *text = i < s->ncargs ? s->cargs[i].name : "";
        size_t n = strlen(text);
        size_t cap = s->rhs.ival > (long)n ? (size_t)s->rhs.ival : n;
        buf[i] = new_label();
        emit_label_col1(desc[i]);
        out_writef("       WORD X'%08lX'\n", (unsigned long)(n * 256 + 0x1A));
        out_writef("       WORD %s\n", buf[i]);
        emit_label_col1(buf[i]);
        size_t nwords = cap ? (cap + 3) / 4 : 1;
        for (size_t w = 0; w < nwords; w++) {
            unsigned long v = 0;
            for (int b = 0; b < 4; b++) {
                size_t k = w * 4 + (size_t)b;
                v = (v << 8) | (k < n ? (unsigned char)text[k] : ' ');
            }
            out_writef("       WORD X'%08lX'\n", v);
        }
    }
    for (int i = 0; i < count; i++) {
        free(desc[i]);
        free(buf[i]);
    }
    free(desc);
    free(buf);
}

/* %RUNTIMEINTEGERARRAY NAME(0:HI): the block is taken from the heap (IMPHEAP, bumped by
 * IMPHEAPNEXT) when the declaration runs. The cell NAME holds the block's base address,
 * and element access reads it through the array-name path (note_iarrayname). The block
 * holds HI+1 words. If the heap is full the program stops. */
static void runtime_array_cell(const stmt_t *s) {
    const char *nm = res_name(s->name);
    add_known(s->name);
    note_iarrayname(nm);
    emit_label_col1(nm);
    out_writef("       WORD(2) 0\n");    /* a long cell: the base is stored and loaded with LSS.L/ST.L */
    char endl[2 * MAX_IDENT + 16];
    snprintf(endl, sizeof endl, "%sEND", nm);
    emit_label_col1(endl);             /* the block's end, for %FREE */
    out_writef("       WORD(2) 0\n");
    if (s->hi_var1[0]) {
        char sname[2 * MAX_IDENT + 16];
        snprintf(sname, sizeof sname, "%sSTRIDE", nm);
        emit_label_col1(sname);         /* 2-D: the dim 0 extent, the element stride */
        out_writef("       WORD(2) 0\n");
    }
}

static void compile_runtime_array_decl(const stmt_t *s) {
    const char *nm = res_name(s->name);
    /* words = HI+1, the block's size; base = IMPHEAPNEXT; IMPHEAPNEXT += words */
    expr_t hi = { .kind = EX_NAME };
    snprintf(hi.name, sizeof hi.name, "%s", s->lo_var);
    compile_load_expr(&hi);
    emit_insn("IAD", "1");                 /* ACC = dim 0 extent (HI0+1) */
    if (s->hi_var1[0]) {
        /* 2-D: the stride is the dim 0 extent; the block holds stride*(HI1+1) words */
        char sname[2 * MAX_IDENT + 16];
        snprintf(sname, sizeof sname, "%sSTRIDE", nm);
        emit_insn("ST", sname);           /* the stride cell */
        expr_t hi1 = { .kind = EX_NAME };
        snprintf(hi1.name, sizeof hi1.name, "%s", s->hi_var1);
        expr_t words = make_binop("*", name_expr(sname), make_binop("+", hi1, lit_expr(1)));
        compile_load_expr(&words);       /* ACC = stride * (HI1+1) = words */
    }
    sym_t *rs = find_sym(s->name);
    int hw = rs && rs->ishalf;             /* %HALFINTEGERARRAY: 2 bytes per element */
    emit_insn("USH", hw ? "1" : "2");      /* bytes: 2 or 4 per element */
    emit_insn("ST", "IMPELV");           /* IMPELV = bytes */
    emit_cell_dr("IMPHEAPNEXT", 4);
    emit_insn("LSS", "(DR+B)");
    emit_insn("ST", nm);                 /* the array cell = base */
    emit_insn("IAD", "IMPELV");          /* ACC = new next-free */
    char endl[2 * MAX_IDENT + 16];
    snprintf(endl, sizeof endl, "%sEND", nm);
    emit_insn("ST", endl);              /* the block's end, for %FREE */
    emit_insn("ST", "IMPELV");
    /* overflow: new next-free above the heap end stops the program */
    emit_insn("LSS", "IMPELV");
    emit_cell_dr("IMPHEAPEND", 4);
    emit_insn("ISB", "(DR+B)");          /* ACC = new next-free - heap end; CC 1 = less */
    char *ok = new_label();
    emit_jcc(ok, 0x4);                     /* CC = less: the block fits */
    emit_stop();
    emit_label(ok);
    free(ok);
    emit_insn("LSS", "IMPELV");
    emit_cell_dr("IMPHEAPNEXT", 4);
    emit_insn("ST", "(DR+B)");
}

/* %FREE A: returns A's block to the heap. The heap is a bump pointer, so the block
 * is reclaimed only when it is the topmost one (the last allocated); its end is the
 * current IMPHEAPNEXT. A free of a block that is not topmost leaves the heap as it is.
 * The block's base is the array cell; its end is recorded in the size cell (the
 * second word of the cell). */
static void emit_label_elem_dr(const char *label, int size);
static void compile_free_stmt(const stmt_t *s) {
    const char *nm = res_name(s->name);
    char endl[2 * MAX_IDENT + 16];
    snprintf(endl, sizeof endl, "%sEND", nm);
    char *skip = new_label();
    emit_insn("LSS", endl);             /* ACC = this block's end */
    emit_insn("ISB", "IMPHEAPNEXT");   /* ACC = end - next-free; equal = topmost */
    emit_jcc(skip, 0x6);                   /* CC 1 or 2 = not equal: not topmost, leave the heap */
    emit_insn("LSS", nm);
    emit_insn("ST", "IMPHEAPNEXT");     /* next-free = base */
    emit_label(skip);
    /* record (base, end) in the free table slot IMPFREEN (8 bytes each) */
    emit_insn("LSS", "IMPFREEN");
    emit_insn("USH", "3");
    emit_label_elem_dr("IMPFREET", 4);
    emit_insn("LSS", nm);
    emit_insn("ST", "(DR+B)");
    emit_insn("LSS", "IMPFREEN");
    emit_insn("USH", "3");
    emit_insn("IAD", "4");
    emit_label_elem_dr("IMPFREET", 4);
    emit_insn("LSS", endl);
    emit_insn("ST", "(DR+B)");
    emit_insn("LSS", "IMPFREEN");
    emit_insn("IAD", "1");
    emit_insn("ST", "IMPFREEN");
    free(skip);
}

static void compile_decl_stmt(const char *name, const char *type, long count, const long *vals, int nvals) {
    add_known(name);
    emit_label_col1(res_name(name));
    if (nvals > 0) {
        /* a long array element is 8 bytes: value as high word then low word, as LSS.L reads it */
        int longarr = strcmp(type, "%CONSTLONGINTEGERARRAY") == 0 || strcmp(type, "%LONGINTEGERARRAY") == 0 ||
                      strcmp(type, "%OWNLONGINTEGERARRAY") == 0 || is_long_arrayname(name);
        for (int i = 0; i < nvals; i++) {
            out_writef("       WORD X'%08lX'\n", (unsigned long)vals[i] & 0xFFFFFFFFUL);
            if (longarr) {
                unsigned long lv = (unsigned long)vals[i];
                out_writef("       WORD X'%08lX'\n", (lv >> 32) & 0xFFFFFFFFUL);
            }
        }
        if (count > nvals) out_writef("       WORD(%ld) 0\n", (count - nvals) * (longarr ? 2 : 1));
    } else if (strcmp(type, "%INTEGERARRAYNAME") == 0 || strcmp(type, "%LONGINTEGERARRAYNAME") == 0) {
        note_iarrayname(res_name(name));
        out_writef("       WORD 0\n");
    } else if (strcmp(type, "%RECORDPTR") == 0) {
        out_writef("       WORD(2) 0\n");
    } else if (strcmp(type, "%RECORDPARAM") == 0) {
        /* %RECORD(F)%NAME parameter: the caller's record address, set by the call */
        out_writef("       WORD 0\n");
    } else if (strcmp(type, "%ARRAY") == 0 || strcmp(type, "%RECORD") == 0) {
        int eb = elem_bytes(name);   /* half-integer elements pack two to a word */
        out_writef("       WORD(%ld) 0\n", eb == 2 ? (count + 1) / 2 : count * (eb == 8 ? 2 : 1));
    } else if (xg_has(type, "STRNAME") || xg_has(type, "STRINGNAME")) {
        /* %STRINGNAME (a %STRNAMEPARAM parameter, or a local/module declaration): the
         * descriptor (header and buffer address) is copied in by each caller;
         * the capacity is a cell of its own, set by the caller and read at runtime. */
        note_string(res_name(name), -1);
        out_writef("       WORD 0\n");
        out_writef("       WORD 0\n");
        char capl[2 * MAX_IDENT + 40];
        snprintf(capl, sizeof capl, "%sCAP", res_name(name));
        add_known(capl);
        emit_label_col1(capl);
        out_writef("       WORD 0\n");
    } else if (strcasecmp(type, "%STRING") == 0 || strcasecmp(type, "%STRPARAM") == 0 ||
               (xg_has(type, "STRING") && !xg_has(type, "ARRAY") && !xg_has(type, "NAME") &&
                !xg_has(type, "FN"))) {
        /* %OWNSTRING and the other storage-class spellings of a %STRING declaration */
        if (count < 1) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "%%STRING %s needs a length\n", name);
            codegen_errors++;
            return;
        }
        note_string(res_name(name), count);
        out_writef("       WORD X'0000001A'\n");   /* type 1, size code 3, length 0 */
        char bufl[2 * MAX_IDENT + 40];
        snprintf(bufl, sizeof bufl, "%sBUF", res_name(name));
        out_writef("       WORD %s\n", bufl);
        emit_label_col1(bufl);
        out_writef("       WORD(%ld) 0\n", (count + 3) / 4);
    } else if (strcmp(type, "%LONGINTEGER") == 0 || strcmp(type, "%LONGPARAM") == 0 ||
               strcmp(type, "%LONGREAL") == 0 || strcmp(type, "%LONGLONGREAL") == 0) {
        if (strcmp(type, "%LONGINTEGER") == 0 || strcmp(type, "%LONGPARAM") == 0) note_long_scalar(res_name(name));
        out_writef("       WORD(2) 0\n");
    } else {
        emit_insn("WORD", "0");
    }
}

static int is_record_decl(const stmt_t *s) {
    return strcmp(s->type, "%RECORD") == 0 || strcmp(s->type, "%RECORDPTR") == 0 ||
           strcmp(s->type, "%RECORDPARAM") == 0 ||
           strcmp(s->type, "%ARRPARAM") == 0;
}

/* Registers a record declaration; a pointer is marked so its fields go through LD. */
static void register_decl_record(const stmt_t *s, int global) {
    int idx = nrinsts;
    register_record(s->name, (int)s->index.ival, global, s->index.nargs, s->lo);
    if (idx < nrinsts) snprintf(rinsts[idx].lo_var, sizeof rinsts[idx].lo_var, "%s", s->lo_var);
    if (strcmp(s->type, "%RECORDPTR") == 0 && idx < nrinsts) rinsts[idx].ptr = 1;
    if (strcmp(s->type, "%RECORDPARAM") == 0 && idx < nrinsts) rinsts[idx].ptr = 2;
    if (strcmp(s->type, "%ARRPARAM") == 0 && idx < nrinsts) rinsts[idx].arrparam = 1;
}

/* Routine: local declarations are collected so their names can be scoped. */
/* Register the routine's record locals.  Declarations nested in IF/WHILE
 * bodies (e.g. inside %IF ... %START) are visible to the whole routine too. */
static void register_routine_records(stmt_t *list) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_DECL && is_record_decl(s) &&
            (s->index.nargs >= 1 || strcmp(s->type, "%ARRPARAM") == 0))
            register_decl_record(s, 0);
        if (s->kind == ST_IF) {
            register_routine_records(s->thenp);
            register_routine_records(s->elsesp);
        }
        if (s->kind == ST_WHILE || s->kind == ST_CYCLE) register_routine_records(s->body);
    }
}

/* Register a routine's local declarations, including those nested in its
 * %IF/%WHILE bodies: in IMP80 a declaration anywhere in the body is visible to
 * the whole routine, so a name declared in a %START block must resolve to this
 * routine's own cell, not to a same-named local of an enclosing routine. */
static void register_routine_locals(const stmt_t *list, const char *owner, int *over_reported, int *pidx) {
    for (const stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_DECL) {
            if (nlocals >= MAX_LOCALS) {
                /* were silently dropped: the name then resolved as a global (AUDIT §2) */
                if (!*over_reported) {
                    fprintf(stderr, "imp80: line %d: ", cur_line),
                            fprintf(stderr, "too many locals in routine %s (over %d)\n", owner, MAX_LOCALS);
                    codegen_errors++;
                    *over_reported = 1;
                }
            } else {
                snprintf(local_names[nlocals], MAX_IDENT, "%s", s->name);
                snprintf(local_owner[nlocals], MAX_IDENT, "%s", owner);
                local_pidx[nlocals] = s->is_param ? (*pidx)++ : -1;
                local_byname[nlocals] = strcmp(s->type, "%NAMEPARAM") == 0 ? 1 + (s->rhs.ival == 1) : 0;
                local_int[nlocals] = strcasecmp(s->type, "%INTEGER") == 0;
                local_long[nlocals] = strcasecmp(s->type, "%LONGINTEGER") == 0;
                nlocals++;
            }
        }
        if (s->kind == ST_IF) {
            register_routine_locals(s->thenp, owner, over_reported, pidx);
            register_routine_locals(s->elsesp, owner, over_reported, pidx);
        }
        if (s->kind == ST_WHILE || s->kind == ST_CYCLE) register_routine_locals(s->body, owner, over_reported, pidx);
    }
}

static void begin_routine(stmt_t *r) {
    globals_dr_invalidate(); last_cell_reset();
    reset_acs();
    /* A routine nested in another sees the enclosing routine's locals and
     * records, so only a top-level routine starts from the module scope. */
    if (cur_routine[0] == '\0') {
        nlocals = 0;
        nrinsts = nglobal_rinsts;
    }
    snprintf(cur_routine, sizeof cur_routine, "%s", r->name);
    int over_reported = 0, pidx0 = 0;
    register_routine_locals(r->body, r->name, &over_reported, &pidx0);
    register_routine_records(r->body);
}

static void end_routine(void) {
    globals_dr_invalidate(); last_cell_reset();
    cur_routine[0] = '\0';
    nlocals = 0;
    nrinsts = nglobal_rinsts;
}

/* Emits the storage of a routine's locals (and those of routines nested in it)
 * into the DATA section, under the same scope rules compile_routine uses. */
/* nm==ARRAY(...) gives its name a one-word array cell. If the same scope already
 * declares nm, that declaration owns the storage, so the alias cell would be a
 * second definition of the same label. */
static int dup_array_alias(const stmt_t *list, const stmt_t *d) {
    if (d->kind != ST_DECL || strcmp(d->type, "%ARRAY") != 0 || d->rhs.ival != 1) return 0;
    for (const stmt_t *s = list; s; s = s->next)
        if (s != d && (s->kind == ST_DECL || s->kind == ST_CONST) && strcmp(s->name, d->name) == 0)
            return 1;
    return 0;
}

/* A routine hoisted out of a block of another routine is still lexically inside it, so
 * the enclosing routine's declarations and parameters must be in scope while it is
 * compiled: imp8004's helpers reach CSS's parameter P this way.  Returns how many
 * scopes were pushed; pop_routine_scope undoes it. */
static int push_routine_scope(stmt_t *r) {
    stmt_t *anc[8];
    int n = 0;
    if (cur_routine[0] != '\0') return 0;
    for (stmt_t *p = r->scope_parent; p && n < 8; p = p->scope_parent) anc[n++] = p;
    for (int i = n - 1; i >= 0; i--) begin_routine(anc[i]);
    return n;
}

static void pop_routine_scope(int n) {
    for (int i = 0; i < n; i++) end_routine();
}

static void emit_routine_storage(stmt_t *r) {
    char outer[MAX_IDENT];
    snprintf(outer, sizeof outer, "%s", cur_routine);
    int outer_nlocals = nlocals, outer_nrinsts = nrinsts;
    int pushed = push_routine_scope(r);
    if (strcmp(r->type, "%STRINGFN") == 0) {
        /* %STRING(n) %FN NAME: the result is the string NAME_RESULT, stored like a %STRING(n) variable */
        char rv[2 * MAX_IDENT + 16], bufl[2 * MAX_IDENT + 40];
        snprintf(rv, sizeof rv, "%s_RESULT", r->name);
        if (r->rhs.ival < 1) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "%%STRING %s needs a length\n", r->name);
            codegen_errors++;
            return;
        }
        note_string(rv, r->rhs.ival);
        add_known(rv);
        snprintf(bufl, sizeof bufl, "%sBUF", rv);
        emit_label_col1(rv);
        out_writef("       WORD X'0000001A'\n");
        out_writef("       WORD %s\n", bufl);
        emit_label_col1(bufl);
        out_writef("       WORD(%ld) 0\n", (r->rhs.ival + 3) / 4);
    } else if (is_fn_type(r->type)) {  /* result word read by callers */
        char rv[2 * MAX_IDENT + 16];
        snprintf(rv, sizeof rv, "%s_RESULT", r->name);
        emit_label_col1(rv);
        if (strcmp(r->type, "%LONGINTEGERFN") == 0 || strcmp(r->type, "%EXTERNALLONGINTEGERFN") == 0) {  /* 64-bit result: two words */
            note_long_scalar(rv);
            out_writef("       WORD(2) 0\n");
        } else {
            emit_insn("WORD", "0");
        }
    }
    begin_routine(r);
    for (stmt_t *d = r->body; d; d = d->next)
        if (d->kind == ST_DECL && !dup_array_alias(r->body, d)) compile_one_stmt(d);
    for (stmt_t *d = r->body; d; d = d->next)
        if (d->kind == ST_ROUTINE) emit_routine_storage(d);
    end_routine();
    pop_routine_scope(pushed);
    if (outer[0] != '\0') {
        snprintf(cur_routine, sizeof cur_routine, "%s", outer);
        nlocals = outer_nlocals;
        nrinsts = outer_nrinsts;
    }
}

static void compile_routine(stmt_t *r) {
    char outer[MAX_IDENT];
    snprintf(outer, sizeof outer, "%s", cur_routine);
    char outer_exit[sizeof cur_exit];
    snprintf(outer_exit, sizeof outer_exit, "%s", cur_exit);
    cur_exit[0] = '\0';
    int outer_nlocals = nlocals, outer_nrinsts = nrinsts;
    int pushed = push_routine_scope(r);
    begin_routine(r);
    emit_label_col1(r->name);
    for (stmt_t *s = r->body; s; s = s->next) {
        if (s->kind != ST_DECL && s->kind != ST_ROUTINE) compile_one_stmt(s);
    }
    char rexit[2 * MAX_IDENT + 16];
    snprintf(rexit, sizeof rexit, "%s_EXIT", r->name);
    emit_label(rexit);  /* %EXIT of this routine lands here */
    emit_insn("EXIT", "");  /* return from routine (asm2900 opcode 0x38) */
    /* Routines nested in this one are emitted after its EXIT, so the body never falls
     * into them. They are compiled while this routine's scope is still current. */
    for (stmt_t *s = r->body; s; s = s->next)
        if (s->kind == ST_ROUTINE) compile_one_stmt(s);
    end_routine();
    pop_routine_scope(pushed);
    snprintf(cur_exit, sizeof cur_exit, "%s", outer_exit);
    if (outer[0] != '\0') {  /* back in the enclosing routine: restore its scope */
        snprintf(cur_routine, sizeof cur_routine, "%s", outer);
        nlocals = outer_nlocals;
        nrinsts = outer_nrinsts;
    }
}

static void compile_const_stmt(const char *name, expr_t *e) {
    add_known(name);
    long v = 0;
    if (eval_const(e, &v)) {
        record_pconst(name, v);
        char buf[64];
        snprintf(buf, sizeof buf, "X'%lx'", (unsigned long)v);
        out_writef("&%s\tEQU %s\n", name, buf);
    } else {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "constant %s is not an integer constant expression\n", name);
        codegen_errors++;
        out_writef("&%s\tEQU 0\n", name);
    }
}

/* Element address for a subscripted access, following imp8004: the byte
 * offset (index * 4) goes into B, DR is loaded with the array address, and
 * TB is set to a 4-byte transfer.  Then LSS/ST use the operand (DR+B).
 * ACC is not touched here, so the caller can load the value after this. */
static void emit_label_elem_dr(const char *label, int size);
static void emit_elem_base_sz(const char *name, expr_t *index, int size) {
    compile_load_expr(index);
    emit_insn("USH", size == 8 ? "3" : size == 2 ? "1" : "2");   /* index * size */
    emit_label_elem_dr(res_name(name), size);   /* DR = array element descriptor */
}

static void emit_elem_base(const char *name, expr_t *index) {
    emit_elem_base_sz(name, index, 4);
}

/* DR = descriptor whose address is held in word `word`: 4-byte transfer at byte offset boff. */
static void emit_dr_at_word(const char *word, long boff) {
    globals_dr_invalidate();
    char lit[32];
    snprintf(lit, sizeof lit, "X'%lX'", boff);
    emit_insn("LSS", lit);
    emit_insn("ST", "IMPELI");
    emit_insn("LB", "IMPELI");
    emit_insn("LDA", word);
    emit_insn("LDTB", "X'58000004'");
}

/* Copy NAME(index) of a string-literal array into the %STRING parameter dst.
 * The table holds a pointer to each element's descriptor (header, buffer pointer). */
/* Bytes per element of a string array: a table slot is one word, an inline element is a
 * header word followed by its characters padded to whole words. */
static int strarr_stride(const strarr_t *sa) {
    if (!sa->inline_elem) return 4;
    return 4 + 4 * (int)((sa->cap + 3) / 4);
}

static void emit_string_copy_from_array(const expr_t *a, const char *dst) {
    const strarr_t *sa = find_string_array(a->name);
    if (sa->inline_elem) {
        /* the element is its own counted string: copy header and characters from its address.
         * The copy is capped by dst's capacity, which compile_string_from_addr reads from the
         * symbol table, and a callee's parameter cell is not a %STRING variable of this
         * module, so the text is built in the IMPCS0 scratch string first and its descriptor
         * is copied into the parameter cell. */
        expr_t e = make_call1("ADDR", *a);
        compile_string_from_addr("IMPCS0", &e);
        char dst4[2 * MAX_IDENT + 40];
        snprintf(dst4, sizeof dst4, "%s+4", dst);
        emit_insn("LSS", "IMPCS0");
        emit_insn("ST", dst);
        emit_insn("LSS", "IMPCS0+4");
        emit_insn("ST", dst4);
        return;
    }
    /* 2-D: flat index (i - lo) * dim2 + (j - lo2) over a row-major table in declaration order */
    expr_t idx = sa->ndims == 2
        ? make_binop("+",
                     make_binop("*", sub_lo(a->args[0], sa->lo), lit_expr(sa->dim2)),
                     sub_lo(a->args[1], sa->lo2))
        : sub_lo(a->args[0], sa->lo);
    char dst4[2 * MAX_IDENT + 40];
    snprintf(dst4, sizeof dst4, "%s+4", dst);
    emit_elem_base(a->name, &idx);
    emit_insn("LSS", "(DR+B)");          /* ACC = address of the element's descriptor */
    emit_insn("ST", "IMPIDSH");
    emit_dr_at_word("IMPIDSH", 0);
    emit_insn("LSS", "(DR+B)");          /* header: length and type */
    emit_insn("ST", dst);
    emit_dr_at_word("IMPIDSH", 4);
    emit_insn("LSS", "(DR+B)");          /* buffer address */
    emit_insn("ST", dst4);
}

/* %RESULT = e: store into the enclosing INTEGERFN's result word.  Returns 0 when the
 * statement is not inside a function of the right kind, so the caller knows there is
 * nothing to return. */
static int compile_result_store(expr_t *e) {
    const routine_sig_t *g = cur_routine[0] ? find_sig(cur_routine) : NULL;
    if (!g || !g->isfn) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "%%RESULT outside an INTEGERFN routine (in '%s')\n", cur_routine);
        codegen_errors++;
        return 0;
    }
    if (g->isstr) {
        char sv[2 * MAX_IDENT + 16];
        snprintf(sv, sizeof sv, "%s_RESULT", cur_routine);
        if (e->kind == EX_INTEGER && e->isstr) {
            /* a literal takes the same direct path as S = "text" */
            compile_string_literal_assign(sv, e->name);
            return 1;
        }
        /* STRING(addr) takes the same path as S = STRING(addr) in compile_assign */
        if (e->kind == EX_CALL && !e->field[0] && strcasecmp(e->name, "STRING") == 0 && e->nargs == 1) {
            compile_string_from_addr(sv, &e->args[0]);
            return 1;
        }
        compile_str_concat(sv, e);
        return 1;
    }
    char rv[2 * MAX_IDENT + 16];
    snprintf(rv, sizeof rv, "%s_RESULT", cur_routine);
    if (g->islong) {
        compile_expr64(e);
        /* 64-bit descriptor store to result cell */
        emit_insn("ST", "IMPQ0");
        emit_cell_dr(rv, 8);
        emit_insn("LSD", "IMPQ0");
        emit_insn("ST", "(DR+B)");
        return 1;
    }
    compile_load_expr(e);
    emit_insn("ST", rv);
    return 1;
}

/* %RESULT also leaves the routine, like %RETURN.  EMAS' own message table is an %IF
 * chain of %RESULT with the default last (emas_message.imp, and message_table.imp
 * from it), which only works if the branch that matches returns: storing and then
 * falling through lets the trailing default overwrite the message that was chosen. */
static void compile_result_stmt(expr_t *e) {
    if (compile_result_store(e)) compile_return_stmt();
}

/* NAME(index)_FIELD = SRC, where FIELD is a record-valued field (%RECORD(F) embedded)
 * and SRC names a record: copy the field's words one at a time. Returns 0 when the
 * target is not such a field, so the caller can use its scalar path. */
static expr_t sub_rec_lo(expr_t e, const rinst_t *r);
static int emit_rec_elem_field_copy(const char *name, const char *field, expr_t *index, const char *src) {
    int ri = -1;
    for (int i = nrinsts - 1; i >= 0 && ri < 0; i--)
        if (strcmp(rinsts[i].name, name) == 0 && rinsts[i].count != 1) ri = i;
    if (ri < 0) return 0;
    const rfmt_t *f = &rfmts[rinsts[ri].fmt];
    for (int k = 0; k < f->nfields; k++) {
        const rfield_t *fd = &f->fields[k];
        if (strcmp(fd->name, field) != 0) continue;
        if (fd->rfmt < 0 || fd->count != 1 || fd->ptr || fd->size % 4 != 0) return 0;
        /* source record address -> IMPIDSH */
        if (!emit_rec_addr(src)) return 0;
        emit_insn("ST", "IMPIDSH");
        /* destination element field address -> IMPELV */
        expr_t off = make_binop("+", make_binop("*", sub_rec_lo(*index, &rinsts[ri]), lit_expr(f->size)),
                                lit_expr(fd->offset));
        compile_load_expr(&off);
        emit_insn("ST", "IMPELV");
        if (rinsts[ri].arrparam) emit_insn("LSS", res_name(name));
        else emit_addr_of(res_name(name));
        emit_insn("IAD", "IMPELV");
        emit_insn("ST", "IMPELV");
        /* one word at a time through IMPQ0 */
        for (long w = 0; w < fd->size; w += 4) {
            emit_dr_at_word("IMPIDSH", w);
            emit_insn("LSS", "(DR+B)");        /* ACC = source word */
            emit_insn("ST", "IMPQ0");
            emit_dr_at_word("IMPELV", w);
            emit_insn("LSS", "IMPQ0");
            emit_insn("ST", "(DR+B)");        /* destination word */
        }
        return 1;
    }
    return 0;
}

/* NAME = ARR(i)_FIELD, where FIELD is a record-valued field and NAME is a record:
 * copy the field's words one at a time into NAME.  Returns 0 when rhs is not such a read. */
static int emit_rec_elem_field_to_rec(const char *dst, expr_t *rhs) {
    if (rhs->kind != EX_CALL || !rhs->field[0] || rhs->nargs != 1 || rhs->fidx) return 0;
    int ri = -1;
    for (int i = nrinsts - 1; i >= 0 && ri < 0; i--)
        if (strcmp(rinsts[i].name, rhs->name) == 0 && rinsts[i].count != 1) ri = i;
    if (ri < 0 || rec_hold(dst) < 0) return 0;
    const rfmt_t *f = &rfmts[rinsts[ri].fmt];
    for (int k = 0; k < f->nfields; k++) {
        const rfield_t *fd = &f->fields[k];
        if (strcmp(fd->name, rhs->field) != 0) continue;
        if (fd->rfmt < 0 || fd->count != 1 || fd->ptr || fd->size % 4 != 0) return 0;
        /* destination record address -> IMPIDSH */
        if (!emit_rec_addr(dst)) return 0;
        emit_insn("ST", "IMPIDSH");
        /* source element field address -> IMPELV */
        expr_t off = make_binop("+", make_binop("*", sub_rec_lo(rhs->args[0], &rinsts[ri]), lit_expr(f->size)),
                                lit_expr(fd->offset));
        compile_load_expr(&off);
        emit_insn("ST", "IMPELV");
        if (rinsts[ri].arrparam) emit_insn("LSS", res_name(rhs->name));
        else emit_addr_of(res_name(rhs->name));
        emit_insn("IAD", "IMPELV");
        emit_insn("ST", "IMPELV");
        for (long w = 0; w < fd->size; w += 4) {
            emit_dr_at_word("IMPELV", w);
            emit_insn("LSS", "(DR+B)");        /* ACC = source word */
            emit_insn("ST", "IMPQ0");
            emit_dr_at_word("IMPIDSH", w);
            emit_insn("LSS", "IMPQ0");
            emit_insn("ST", "(DR+B)");        /* destination word */
        }
        return 1;
    }
    return 0;
}

/* ---- inline assembler ---------------------------------------------------- */

/* IMP80's inline form (`*MNEM_operand`, SFL.md 16.4a-1) is the IMP80 assembler's
 * notation, not asm2900's.  The differences that matter here:
 *
 *   %TOS %B %DR %L   registers, written in asm2900 without the `%`
 *   (expr)           one level of store indirection: the operand's address is the
 *                    *value* of expr, so `(16)` is the store location at address 16
 *                    and `(NAME)` is ((LNB+&NAME)), asm2900's .I form
 *   (0+%B)           the image-store-location-B form: asm2900 writes it .GB, with no
 *                    operand (dboot22s.asm: LSS.GB / ST.GB)
 *   <NAME>           a jump target, written bare
 *
 * and a condition mask is written first: `*JCC_8,<OK>` is asm2900's `JCC OK,8`.
 *
 * Names are the compiler's own symbols, so every identifier is passed through
 * res_plain exactly as a source-level use is (`J` -> `CHOP29_J`); copying the text
 * verbatim would name a symbol nothing defines.
 *
 * A secondary-format operand `%L=n` / `%L=%DR` becomes asm2900's `h,n[,mask,lit]`,
 * h selecting the wide (DR) form -- the assembler's own no-operand MV is exactly
 * h=1, q=1, n=0, i.e. `MV %L=%DR`. */

static int asm_name_char(int c) {
    return isalnum((unsigned char)c) || c == '_';
}

/* The registers an inline operand may name.  LNB, XNB, PC, CTB and L are NOT
 * here: in the CHOP sources they are ordinary %INTEGER cells (`%INTEGER LNB,PC,SF`,
 * `*ST_PC`, `*STD_L`), and the IMP80 assembler names them as variables, so they
 * must resolve to the compiler's label.  Only TOS, B and DR are registers with no
 * storage of their own. */
static int asm_is_register(const char *s) {
    static const char *regs[] = {"TOS", "B", "DR", NULL};
    for (int i = 0; regs[i]; i++)
        if (strcmp(s, regs[i]) == 0) return 1;
    return 0;
}

/* (TOS), (B), (DR), (DR+N), (LNB+N), ... : an address already in register form. */
static int asm_reg_form(const char *inner) {
    static const char *exact[] = {"TOS", "B", "DR", "LNB", "XNB", "PC", "CTB", NULL};
    static const char *pfx[] = {"TOS+", "DR+", "B+", "LNB+", "XNB+", "PC+", "CTB+", NULL};
    for (int i = 0; exact[i]; i++)
        if (strcmp(inner, exact[i]) == 0) return 1;
    for (int i = 0; pfx[i]; i++)
        if (strncmp(inner, pfx[i], strlen(pfx[i])) == 0) return 1;
    return 0;
}

/* A name the program takes from another module (EXTRN) keeps its own label. */
static int asm_is_extern(const char *s) {
    for (int i = 0; i < num_externs; i++)
        if (strcmp(extern_names[i], s) == 0) return 1;
    return 0;
}

static int asm_bare_name(const char *s) {
    if (!*s || !(isalpha((unsigned char)*s) || *s == '_')) return 0;
    for (const char *p = s; *p; p++)
        if (!asm_name_char((unsigned char)*p)) return 0;
    return 1;
}

/* Copy an inline operand in assembler form: blanks and `%` go away, and each
 * name is resolved to the label the compiler emits.  Quoted constants
 * (X'4012') and register names are copied untouched.
 *
 * A name between `<` and `>` is a jump target, so it is always the statement
 * label of this routine: imp8004 has routines with a jump to <SKIP> and a
 * declared cell of the same name elsewhere in the module, and looking the
 * name up as a variable emitted the cell instead of the label. */
static void asm_normalize(const char *in, char *out, size_t osz) {
    size_t o = 0;
    int pct = 0;   /* the name just read was written %NAME, so it is a register */
    int jump_target = 0;   /* the name is inside <...> */
    for (size_t i = 0; in[i] && o + 1 < osz; ) {
        unsigned char c = (unsigned char)in[i];
        if (c == ' ' || c == '\t') { i++; continue; }
        if (c == '<') { jump_target = 1; i++; continue; }
        if (c == '>') { jump_target = 0; i++; continue; }
        if (c == '%') { pct = 1; i++; continue; }
        if (c == '\'') {
            out[o++] = in[i++];
            while (in[i] && o + 1 < osz) {
                char ch = in[i++];
                out[o++] = ch;
                if (ch == '\'') break;
            }
            continue;
        }
        if (isalpha(c) || c == '_') {
            char id[MAX_IDENT];
            size_t n = 0;
            size_t j = i;
            for (;;) {
                while (in[j] && asm_name_char((unsigned char)in[j])) {
                    if (n + 1 < sizeof id) id[n++] = in[j];
                    j++;
                }
                /* IMP80 joins a name written across blanks (`IPL OCP PORT` is declared
                 * IPLOCPPORT), so a blank between two name characters continues it. */
                size_t k = j;
                while (in[k] == ' ' || in[k] == '\t') k++;
                if (k > j && (isalpha((unsigned char)in[k]) || isdigit((unsigned char)in[k]) ||
                              in[k] == '_')) { j = k; continue; }
                break;
            }
            id[n] = '\0';
            const char *lab = id;
            char lbuf[2 * MAX_IDENT + 40];
            if (in[j] == '\'' || pct || asm_is_register(id)) {
                /* the `X` of X'4012' is a literal prefix, not a name */
            } else if (jump_target) {
                /* `<NAME>`: the statement label, never a cell of that name */
                label_sym(id, lbuf, sizeof lbuf);
                lab = lbuf;
            } else if (is_known(id) || is_local_name(id) || asm_is_extern(id)) {
                lab = res_plain(id);
            } else {
                /* a statement label: emitted as <routine>_LB_<name>, exactly as
                 * compile_label_stmt emits it (an undeclared name can be nothing else,
                 * and if it is not a label the assembler reports it) */
                label_sym(id, lbuf, sizeof lbuf);
                lab = lbuf;
            }
            for (size_t k = 0; lab[k] && o + 1 < osz; k++) out[o++] = lab[k];
            pct = 0;
            jump_target = 0;
            i = j;
            continue;
        }
        pct = 0;
        out[o++] = (char)c;
        i++;
    }
    out[o] = '\0';
}

static void emit_asm_stmt(const char *src) {
    if (!out) return;
    char text[2 * MAX_IDENT + 8];
    size_t tn = 0;
    for (size_t k = 0; src[k] && src[k] != '!' && tn + 1 < sizeof text; k++) text[tn++] = src[k];
    text[tn] = '\0';

    /* the mnemonic is hard against the `*`, up to `_`, a blank, or the end */
    size_t i = 0;
    while (text[i] == ' ' || text[i] == '\t') i++;
    char mnem[64];
    size_t mn = 0;
    while (text[i] && isalnum((unsigned char)text[i]) && mn + 1 < sizeof mnem)
        mnem[mn++] = text[i++];
    mnem[mn] = '\0';
    if (!mn) return;
    while (text[i] == ' ' || text[i] == '\t') i++;
    if (text[i] == '_') i++;          /* `*JLK  _<SEAD>`: blanks around the `_` */
    while (text[i] == ' ' || text[i] == '\t') i++;
    const char *rest = text + i;

    char variant[8] = "", operand[2 * MAX_IDENT + 8] = "";
    if (rest[0] == '%' && strchr(rest, '=')) {
        /* secondary-format operand: %L=<n>[,mask,literal] or %L=%DR[,...] */
        const char *p = rest + 2;                  /* past `%L` */
        if (*p == '=') p++;
        int wide = strncmp(p, "%DR", 3) == 0;
        if (wide) p += 3;
        char tail[2 * MAX_IDENT + 8];
        asm_normalize(p, tail, sizeof tail);
        if (wide && !tail[0]) {
            /* %L=%DR: h=1, q=1, n=0 -- the same word the assembler gives a bare MV */
            snprintf(operand, sizeof operand, "1,0,0,0");
        } else if (tail[0] == ',') {
            snprintf(operand, sizeof operand, "%d%s", wide, tail);   /* %L=%DR,0,0 */
        } else {
            snprintf(operand, sizeof operand, "%d,%s", wide, tail);
        }
    } else if ((strcmp(mnem, "JCC") == 0 || strcmp(mnem, "JAT") == 0 ||
                strcmp(mnem, "JAF") == 0) && strchr(rest, ',')) {
        /* `*JCC_8,<OK>`: the IMP form puts the condition mask first */
        char norm[2 * MAX_IDENT + 8];
        asm_normalize(rest, norm, sizeof norm);
        char *comma = strchr(norm, ',');
        *comma = '\0';
        if (strcmp(norm, "15") == 0) {
            /* condition mask 15 is the unconditional jump (asm2900 says so when it
             * refuses it), so the instruction is a plain J/L */
            snprintf(mnem, sizeof mnem, "J");
            snprintf(operand, sizeof operand, "%s", comma + 1);
        } else {
            snprintf(operand, sizeof operand, "%s,%s", comma + 1, norm);
        }
    } else {
        char norm[2 * MAX_IDENT + 8];
        asm_normalize(rest, norm, sizeof norm);
        size_t len = strlen(norm);
        if (strcmp(norm, "(0+B)") == 0) {
            snprintf(variant, sizeof variant, "GB");      /* image store location B */
        } else if (len >= 2 && norm[0] == '(' && norm[len - 1] == ')') {
            char inner[2 * MAX_IDENT + 8];
            snprintf(inner, sizeof inner, "%.*s", (int)(len - 2), norm + 1);
            /* (NAME+B): the store location NAME with B added -- asm2900's
             * .GB, "(IS location N)+B".  Written `*LB_(WORD+%B)` in the IMP
             * source; passing `NAME+B` through as an N expression made the
             * assembler read B as a symbol and report it undefined. */
            size_t il = strlen(inner);
            char base[2 * MAX_IDENT + 8];
            if (il > 2 && strcmp(inner + il - 2, "+B") == 0 &&
                (snprintf(base, sizeof base, "%.*s", (int)(il - 2), inner), asm_bare_name(base))) {
                snprintf(variant, sizeof variant, "GB");
                snprintf(operand, sizeof operand, "%s", base);
            } else if (asm_reg_form(inner)) {
                snprintf(operand, sizeof operand, "%s", norm);
            } else if (asm_bare_name(inner)) {
                /* (NAME): the address is the *value* of NAME -> ((LNB+&NAME)) */
                snprintf(variant, sizeof variant, "I");
                snprintf(operand, sizeof operand, "&%s", inner);
            } else {
                /* (expr): the store location at address expr */
                snprintf(variant, sizeof variant, "G");
                snprintf(operand, sizeof operand, "%s", inner);
            }
        } else {
            snprintf(operand, sizeof operand, "%s", norm);
        }
    }

    char full[80];
    snprintf(full, sizeof full, "%s%s%s", mnem, variant[0] ? "." : "", variant);
    if (operand[0]) out_writef("       %-8s %s\n", full, operand);
    else out_writef("       %s\n", full);
}

static void compile_one_stmt(stmt_t *s) {
    if (!s) return;
    if (s->line) cur_line = s->line;
    trunc_rhs = s->truncate;
    /* P = LONG expr into a 32-bit destination: keep the low 32 bits (exact when the
     * value fits, as in the EMAS CHOPSUP masks, e.g. J=PST(6)&X'3FF80'). */
    if (s->kind == ST_ASSIGN && is_long_expr(&s->rhs) &&
        !is_long_scalar(s->name) && !is_long_arrayname(s->name))
        trunc_rhs = 1;
    switch (s->kind) {
    case ST_ASM:
        emit_asm_stmt(s->name);
        break;
    case ST_ASSIGN:
        cur_assign_alias = s->alias;
        compile_assign(s->name, &s->rhs);
        cur_assign_alias = 0;
        break;
    case ST_IF:
        compile_if(&s->rhs, s->thenp, s->elsesp);
        break;
    case ST_WHILE:
        compile_while(&s->rhs, s->body, s->until_pre, s->until_pre);
        break;
    case ST_STOP:
        compile_stop();
        break;
    case ST_RETURN:
        compile_return_stmt();
        break;
    case ST_FREE:
        compile_free_stmt(s);
        break;
    case ST_CALL:
        frame_push();
        emit_int_args(s->name, s->cargs, s->ncargs);
        emit_string_args(s->name, s->cargs, s->ncargs);
        compile_call(s->name);
        emit_string_copy_out(s->name, s->cargs, s->ncargs);
        frame_pop();
        break;
    case ST_STORE_ELEM:
        if (!s->field[0] && strcasecmp(s->name, "LENGTH") == 0 && s->index.kind == EX_NAME &&
            (is_string_name(s->index.name) || is_rec_string_name(s->index.name))) {
            /* LENGTH(S) = n: header word := n*256 + 0x1A (type 1, size code 3) */
            expr_t hdr = make_binop("+", make_binop("*", s->rhs, lit_expr(256)), lit_expr(0x1A));
            compile_load_expr(&hdr);
            emit_store(s->index.name);
            break;
        }
        if (!s->field[0] && is_long_arrayname(s->name)) {
            /* LONG element: 64-bit value -> IMPELV pair, element address (8-byte stride), STD */
            compile_expr64(&s->rhs);
            emit_insn("ST", "IMPELV");
            emit_elem_base_sz(s->name, &s->index, 8);
            emit_insn("LSD", "IMPELV");
            emit_insn("ST", "(DR+B)");
            break;
        }
        /* INTEGER(addr) = value: store the word at addr */
        if (!s->field[0] && strcasecmp(s->name, "INTEGER") == 0) {
            compile_load_expr(&s->rhs);
            emit_insn("ST", "IMPELV");
            emit_integer_base(&s->index, 4);
            emit_insn("LSS", "IMPELV");
            emit_insn("ST", "(DR+B)");
            break;
        }
        /* STRING(addr) = P: copy the characters of string P to addr, one byte at a time
         * (fixed-width field, no header). */
        if (!s->field[0] && strcasecmp(s->name, "STRING") == 0 && s->rhs.kind == EX_NAME &&
            is_string_name(s->rhs.name)) {
            compile_string_to_addr(&s->index, s->rhs.name);
            break;
        }
        /* STRING(addr) = REC_FIELD, a %STRING field of a single record (CHOPSUPE's
         * STRING(ADDR(P_P5))=DDT_LAB): the parser splits the name and field, or the
         * lexer folds them into one name, so the plain-name test above misses it. */
        if (!s->field[0] && strcasecmp(s->name, "STRING") == 0 && s->rhs.kind == EX_NAME) {
            char joined[2 * MAX_IDENT + 4];
            if (s->rhs.field[0])
                snprintf(joined, sizeof joined, "%s_%s", s->rhs.name, s->rhs.field);
            else
                snprintf(joined, sizeof joined, "%s", s->rhs.name);
            if (is_rec_string_name(joined) || is_ptr_string_field(joined)) {
                compile_string_to_addr(&s->index, joined);
                break;
            }
        }
        /* STRING(addr) = NAME(i)_FIELD, a %STRING field of a record array element:
         * copy its characters to addr (used by DIRECTOR's DAP name lookup). */
        if (!s->field[0] && strcasecmp(s->name, "STRING") == 0 && s->rhs.kind == EX_CALL &&
            s->rhs.field[0] && s->rhs.nargs == 1) {
            expr_t base;
            if (rec_elem_string_addr(s->rhs.name, s->rhs.field, &s->rhs.args[0], &base)) {
                compile_string_to_addr_from_elem(&s->index, &base);
                break;
            }
        }
        /* RECORD(addr) <- value: store the word at addr (record base address) */
        if (!s->field[0] && strcasecmp(s->name, "RECORD") == 0) {
            compile_load_expr(&s->rhs);
            emit_insn("ST", "IMPELV");
            emit_integer_base(&s->index, 4);
            emit_insn("LSS", "IMPELV");
            emit_insn("ST", "(DR+B)");
            break;
        }
        /* CHARNO(S,I) = value: store the low byte of value as character I of string S.
         * CHARNO is 1-based, so the byte offset is I-1. */
        if (!s->field[0] && strcasecmp(s->name, "CHARNO") == 0 && s->index.nargs == 2 &&
            s->index.args[0].kind == EX_NAME && is_string_name(s->index.args[0].name)) {
            compile_load_expr(&s->rhs);
            emit_insn("USH", "24");
            emit_str_dst_byte(s->index.args[0].name,
                              make_binop("-", s->index.args[1], lit_expr(1)));
            break;
        }
        /* BYTE(addr) = value / BYTEINTEGER(addr) = value: store the low byte of value at addr,
         * keeping the word's other three bytes. */
        if (!s->field[0] && (strcasecmp(s->name, "BYTE") == 0 || strcasecmp(s->name, "BYTEINTEGER") == 0)) {
            compile_load_expr(&s->rhs);
            emit_insn("USH", "24");
            emit_insn("ST", "IMPELV");
            emit_byte_store_at(s->index);
            break;
        }
        /* LONGLONGREAL(addr) = value: store the 64-bit value at addr */
        if (!s->field[0] && strcasecmp(s->name, "LONGLONGREAL") == 0) {
            compile_expr64(&s->rhs);
            emit_insn("ST", "IMPELV");
            emit_integer_base(&s->index, 8);
            emit_insn("LSD", "IMPELV");
            emit_insn("ST", "(DR+B)");
            break;
        }
        /* LONGINTEGER(addr) = value: store the 64-bit value at addr */
        if (!s->field[0] && strcasecmp(s->name, "LONGINTEGER") == 0) {
            compile_expr64(&s->rhs);
            emit_insn("ST", "IMPELV");
            emit_integer_base(&s->index, 8);
            emit_insn("LSD", "IMPELV");
            emit_insn("ST", "(DR+B)");
            break;
        }
        if (s->field[0] && rec_ptr_field(s->name, s->field)) {
            emit_ptr_field_store(s->name, s->field, &s->index, &s->rhs);
            break;
        }
        if (s->field[0] && s->nfseg > 0) {
            /* NAME(i)_FIELD(j)_SUB... = value: the value goes to the element's final field,
             * so the chain supplies both the address and the field's own width */
            compile_load_expr(&s->rhs);
            emit_insn("ST", "IMPELV");
            int fw = emit_rec_chain_base(s->name, s->field, &s->index, s->fidx, s->nfseg, s->fseg);
            emit_insn("LSS", "IMPELV");
            if (fw == 2) emit_insn("USH", "16");
            else if (fw == 1) emit_insn("USH", "24");
            emit_insn("ST", "(DR+B)");
            break;
        }
        if (s->field[0] && !s->fidx && s->rhs.kind == EX_NAME && !s->rhs.field[0] &&
            emit_rec_elem_field_copy(s->name, s->field, &s->index, s->rhs.name)) break;
        if (s->field[0] && !s->fidx && rec_elem_string_addr(s->name, s->field, &s->index, NULL) &&
            (is_string_fn_call(&s->rhs) || is_string_addr_call(&s->rhs) || is_strarr_elem(&s->rhs))) {
            /* NAME(i)_FIELD = NEWNAME, a string function (or STRING(addr), or a constant
             * array element): build the value into a scratch cell, then copy its length
             * and characters into the element */
            expr_t base, tmp = s->rhs;
            rec_elem_string_addr(s->name, s->field, &s->index, &base);
            str_operand_to_cell(&tmp, "IMPCS7");
            if (tmp.kind == EX_NAME) emit_str_copy_to_elem(tmp.name, &base);
            break;
        }
        if (s->field[0] && !s->fidx && s->rhs.kind == EX_NAME && !s->rhs.field[0] &&
            is_string_name(s->rhs.name) && rec_elem_string_addr(s->name, s->field, &s->index, NULL)) {
            /* NAME(i)_FIELD = S, S a %STRING variable: the element takes S's length and
             * characters, copied one byte at a time from S's buffer */
            expr_t base;
            rec_elem_string_addr(s->name, s->field, &s->index, &base);
            emit_str_copy_to_elem(s->rhs.name, &base);
            break;
        }
        if (s->field[0] && !s->fidx && s->rhs.kind == EX_INTEGER && s->rhs.isstr) {
            /* NAME(i)_FIELD = "text": header word, then the characters, each byte stored
             * at the element's field address (recomputed for every byte) */
            expr_t base;
            if (rec_elem_string_addr(s->name, s->field, &s->index, &base)) {
                size_t tlen = strlen(s->rhs.name);
                long cap = 0;
                for (int i = 0; i < nrinsts; i++)
                    if (strcmp(rinsts[i].name, s->name) == 0)
                        for (int k = 0; k < rfmts[rinsts[i].fmt].nfields; k++)
                            if (strcmp(rfmts[rinsts[i].fmt].fields[k].name, s->field) == 0)
                                cap = rfmts[rinsts[i].fmt].fields[k].size - 4;
                if ((long)tlen > cap) tlen = (size_t)cap;
                emit_literal((long)tlen * 256 + 0x1A);
                emit_insn("ST", "IMPELV");
                emit_integer_base(&base, 4);      /* DR = header word of the field */
                emit_insn("LSS", "IMPELV");     /* ACC = header, not the address */
                emit_insn("ST", "(DR+B)");
                for (size_t k = 0; k < tlen; k++) {
                    emit_literal((long)(unsigned char)s->rhs.name[k] << 24);
                    emit_insn("ST", "IMPELV");
                    emit_byte_store_at(make_binop("+", base, lit_expr((long)k + 4)));
                }
                break;
            }
        }
        if (!s->field[0]) {
            const strarr_t *sarr = find_string_array(s->name);
            if (sarr && sarr->inline_elem) {
                /* NAME(i) = S: an inline element is its own counted string, so its header and
                 * characters are written in place (capacity = the declared length). */
                if (s->rhs.kind == EX_INTEGER && s->rhs.isstr) {
                    /* NAME(i) = "text": header word, then the characters, each byte stored at
                     * base+4+k.  Without this the literal took the pointer-table layout, which
                     * wrote a descriptor word into the element's characters. */
                    size_t tlen = strlen(s->rhs.name);
                    if ((long)tlen > sarr->cap) tlen = (size_t)(sarr->cap > 0 ? sarr->cap : 0);
                    expr_t base = make_call1("ADDR", make_call1(s->name, s->index));
                    emit_literal((long)tlen * 256 + 0x1A);
                    emit_insn("ST", "IMPELV");
                    emit_integer_base(&base, 4);
                    emit_insn("LSS", "IMPELV");
                    emit_insn("ST", "(DR+B)");
                    for (size_t k = 0; k < tlen; k++) {
                        emit_literal((long)(unsigned char)s->rhs.name[k] << 24);
                        emit_insn("ST", "IMPELV");
                        emit_byte_store_at(make_binop("+", base, lit_expr((long)k + 4)));
                    }
                    break;
                }
                expr_t v = s->rhs;
                int isstr = v.kind == EX_NAME && !v.field[0] && is_string_name(v.name);
                if (isstr || is_string_fn_call(&v) || is_string_addr_call(&v) || is_strarr_elem(&v)) {
                    if (!isstr) {
                        str_operand_to_cell(&v, "IMPCS7");
                        isstr = v.kind == EX_NAME && is_string_name(v.name);
                    }
                    if (isstr) {
                        expr_t elem = make_call1(s->name, s->index);
                        expr_t base = make_call1("ADDR", elem);
                        emit_str_copy_to_elem(v.name, &base);
                        break;
                    }
                }
            }
        }
        /* REC_FIELD(i) = "text" or = S, where REC is a single record and FIELD a %STRING
         * array field: the element is a header word with its characters inline at
         * base+4, where base = REC + the field's offset + (i - lo) * element size.  The
         * lexer folds REC_FIELD into one name, so without this the statement took the
         * plain-array path with a 4-byte stride, which stored element 1 over element
         * 0's characters (b12dap's DIRCOM_DAP USER). */
        if (!s->field[0]) {
            const rinst_t *ri = NULL;
            const rfield_t *fd = single_rec_str_arr_field(s->name, &ri);
            if (fd) {
                long esize = fd->size / fd->count;
                expr_t base = make_binop("+", make_call1("ADDR", name_expr(ri->name)),
                                    make_binop("+", lit_expr(fd->offset),
                                        make_binop("*", sub_lo(s->index, fd->lo), lit_expr(esize))));
                if (s->rhs.kind == EX_NAME && !s->rhs.field[0] && is_string_name(s->rhs.name)) {
                    emit_str_copy_to_elem(s->rhs.name, &base);
                    break;
                }
                if (s->rhs.kind == EX_INTEGER && s->rhs.isstr) {
                    size_t tlen = strlen(s->rhs.name);
                    long cap = esize - 4;
                    if (cap < 0) cap = 0;
                    if ((long)tlen > cap) tlen = (size_t)cap;
                    emit_literal((long)tlen * 256 + 0x1A);
                    emit_insn("ST", "IMPELV");
                    emit_integer_base(&base, 4);
                    emit_insn("LSS", "IMPELV");
                    emit_insn("ST", "(DR+B)");
                    for (size_t k = 0; k < tlen; k++) {
                        emit_literal((long)(unsigned char)s->rhs.name[k] << 24);
                        emit_insn("ST", "IMPELV");
                        emit_byte_store_at(make_binop("+", base, lit_expr((long)k + 4)));
                    }
                    break;
                }
            }
        }
        /* value -> IMPELV, then element address, then ACC -> (DR+B) */
        if (s->field[0] && rec_field_is_long(s->name, s->field)) {
            /* 8-byte field: 64-bit value -> IMPELV pair, element address, STD */
            compile_expr64(&s->rhs);
            emit_insn("ST", "IMPELV");
            emit_rec_elem_base(s->name, s->field, &s->index, s->fidx);
            emit_insn("LSD", "IMPELV");
            emit_insn("ST", "(DR+B)");
            break;
        }
        compile_load_expr(&s->rhs);
        emit_insn("ST", "IMPELV");
        if (s->field[0]) emit_rec_elem_base(s->name, s->field, &s->index, s->fidx);
        else {
            sym_t *st = find_sym(s->name);
            expr_t sidx = (st && st->kind == SYM_ARRAY) ? sub_lo(s->index, st->lo[0]) : s->index;
            if (st && st->kind == SYM_ARRAY && st->ndims == 2 && s->index.kind == EX_CALL && s->index.nargs == 2) {
                /* 2-D: element (i-lo0) + (j-lo1)*stride, the same as the read path */
                expr_t stride = lit_expr(st->dim[0]);
                if (st->rt2d) {
                    char sname[2 * MAX_IDENT + 16];
                    snprintf(sname, sizeof sname, "%sSTRIDE", res_name(s->name));
                    stride = name_expr(sname);
                }
                expr_t col = make_binop("*", sub_lo(s->index.args[1], st->lo[1]), stride);
                sidx = make_binop("+", sub_lo(s->index.args[0], st->lo[0]), col);
            }
            emit_elem_base_sz(s->name, &sidx, elem_bytes(s->name));
        }
        /* A 1- or 2-byte field shares its word with its neighbours, so it is written as a
         * read-modify-write of the word at the field's byte address: keep the bytes after
         * the value and put the value in the top byte(s) (the 2900 is big-endian, so the
         * field's own bytes are the top of that word).  A whole-word field is stored
         * directly. */
        int fw = s->field[0] ? rec_field_bytes(s->name, s->field) : 0;
        if ((s->field[0] ? fw == 2 : elem_bytes(s->name) == 2)) {
            /* halfword: keep the word's low 16 bits, put V in the top 16 */
            emit_insn("LSS", "(DR+B)");
            emit_insn("ST", "IMPTMP0");
            emit_literal(0x0000FFFFL);
            emit_insn("AND", "IMPTMP0");
            emit_insn("ST", "IMPTMP0");
            emit_insn("LSS", "IMPELV");
            emit_insn("USH", "16");
            emit_insn("OR", "IMPTMP0");
            emit_insn("ST", "(DR+B)");
        } else if (s->field[0] && fw == 1) {
            /* byte: keep the word's low 24 bits, put V in the top 8 */
            emit_insn("LSS", "(DR+B)");
            emit_insn("ST", "IMPTMP0");
            emit_literal(0x00FFFFFFL);
            emit_insn("AND", "IMPTMP0");
            emit_insn("ST", "IMPTMP0");
            emit_insn("LSS", "IMPELV");
            emit_insn("USH", "24");
            emit_insn("OR", "IMPTMP0");
            emit_insn("ST", "(DR+B)");
        } else {
            emit_insn("LSS", "IMPELV");
            emit_insn("ST", "(DR+B)");
        }
        break;
    case ST_RESULT:
        compile_result_stmt(&s->rhs);
        break;
    case ST_EXIT:
        compile_exit_stmt();
        break;
    case ST_CYCLE:
        compile_cycle(s);
        break;
    case ST_LABEL:
        if (s->sw_label) compile_switch_label(s);
        else compile_label_stmt(s->name, NULL);
        break;
    case ST_DECL:
        if (cur_routine[0] == '\0' && is_record_decl(s) &&
            (s->index.nargs >= 1 || strcmp(s->type, "%ARRPARAM") == 0))
            register_decl_record(s, 1);
        if (strcmp(s->type, "%RUNTIMEARRAY") == 0) {
            /* nested in a body: the allocation runs here and the cell is jumped over */
            char *over = new_label();
            emit_jump(over);
            runtime_array_cell(s);
            emit_label(over);
            free(over);
            compile_runtime_array_decl(s);
        }
        else if (strcmp(s->type, "%STRINGARRAY") == 0) compile_string_array_decl(s);
        else if (s->rhs.isstr) compile_const_string_decl(s->name, s->rhs.name, s->rhs.ival);
        else compile_decl_stmt(s->name, s->type, s->rhs.ival, s->vals, s->nvals);
        break;
    case ST_CONST:
        if (strcmp(s->type, "%CONSTSTRINGADDR") == 0) {
            /* %CONSTSTRING(n) %NAME NAME=ADDR: a string whose descriptor and buffer sit at ADDR */
            add_known(s->name);
            note_string(res_name(s->name), s->lo);
            long a = 0;
            if (eval_const(&s->rhs, &a)) {
                char buf[64];
                snprintf(buf, sizeof buf, "X'%lx'", (unsigned long)a);
                out_writef("&%s\tEQU %s\n", res_name(s->name), buf);
            } else {
                fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "string address %s is not a constant\n", s->name);
                codegen_errors++;
            }
            break;
        }
        if (s->index.ival < 0 && (strcmp(s->type, "%ARRAYNAME") == 0 || strcmp(s->type, "%LONGARRAYNAME") == 0))
            note_arrayname_const(s->name, strcmp(s->type, "%LONGARRAYNAME") == 0);
        if (s->index.ival >= 0 && (s->index.nargs == 1 || strcmp(s->type, "%ARRAYNAME") == 0))
            register_record(s->name, (int)s->index.ival, cur_routine[0] == '\0', s->index.nargs, s->lo);
        compile_const_stmt(s->name, &s->rhs);
        break;
    case ST_ROUTINE:
        compile_routine(s);
        break;
    case ST_GOTO:
        if (s->sw_jump) compile_switch_jump(s->name, &s->index);
        else compile_goto_stmt(s->name);
        break;
    case ST_RESOLVE:
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "string resolution of '%s' is not supported\n", s->name);
        codegen_errors++;
        break;
    case ST_UNLESS:
        compile_unless(&s->rhs, s->thenp, s->elsesp);
        break;
    case ST_ONEVENT:
    case ST_SIGNAL:
    case ST_MONITOR:
    case ST_SKIP:
        /* No event machinery on the 2900 path: an %ON %EVENT body and a %SIGNAL produce
         * no code, and the body is out of line on x86 only. */
        break;
    }
}

static void compile_stmt_list(stmt_t *list) {
    for (stmt_t *s = list; s; s = s->next) {
        compile_one_stmt(s);
    }
}

static expr_t lit_expr(long v) {
    expr_t e;
    memset(&e, 0, sizeof e);
    e.kind = EX_INTEGER;
    e.ival = v;
    return e;
}

/* e - lo, or e itself when the lower bound is zero. */
static expr_t sub_lo(expr_t e, long lo) {
    return lo == 0 ? e : make_binop("-", e, lit_expr(lo));
}

/* Subscript of a record array element: minus its lower bound, a constant or a
 * runtime variable (A(LB:UB)). */
static expr_t sub_rec_lo(expr_t e, const rinst_t *r) {
    if (!r->lo_var[0]) return sub_lo(e, r->lo);
    expr_t v;
    memset(&v, 0, sizeof v);
    v.kind = EX_NAME;
    snprintf(v.name, sizeof v.name, "%s", r->lo_var);
    return make_binop("-", e, v);
}

/* name(...) is a subscript when name is a declared array, otherwise a call.
 * Element index is column-major (first subscript varies fastest), matching the
 * order of the initialiser lists in the CHOPSUPE sources. */
/* A record array whose upper bound is a runtime variable (e.g. ASLIST(0:ASL)) gets
 * this many elements of fixed storage; the bound itself is not known at compile time. */
#define RECORD_DYN_CAP 16384
/* Elements reserved for an array with a runtime bound.  6144 was too few for imp8004's
 * `LETT(0:DSIZE+20)`: DSIZE reaches 7*2047 = 14329 with the large dictionary, so the store
 * through NEXT overran LETT into the next declaration (CC's descriptor cell) and PNAME then
 * faulted reading CC(Q).  16384 covers the largest bound imp8004 can ask for. */
/* An array field whose bound is not a constant this unit can see (the supervisor's
 * LOCSN0-style chapter constants) reserves this many elements, so the format still parses
 * and a subscript on the field still reads as an array.  Offsets after such a field are
 * not the real ones, which is why the reservation is reported. */
#define RECORD_FIELD_CAP 64
/* NAME(index)_FIELD: DR/B point at the field of element index of record array NAME.
 * Byte offset = index * record size + field offset; the field must be 1, 2 or 4 bytes. */
/* 1 if NAME's record field FIELD is 8 bytes (a %LONGINTEGER or %LONGINTEGERARRAY element). */
static int rec_field_is_long(const char *name, const char *field) {
    for (int i = nrinsts - 1; i >= 0; i--) {
        if (strcmp(rinsts[i].name, name) != 0) continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++)
            if (strcmp(f->fields[k].name, field) == 0)
                return !f->fields[k].ptr && f->fields[k].size / (f->fields[k].count > 0 ? f->fields[k].count : 1) == 8;
        return 0;
    }
    return 0;
}

/* Bytes of one element of a record field: 1 for %BYTE, 2 for %HALF/%HALFINTEGER,
 * 4 for %INTEGER, 8 for %LONGINTEGER (an array field's size is divided by its count). */
static int rec_field_bytes(const char *name, const char *field) {
    for (int i = nrinsts - 1; i >= 0; i--) {
        if (strcmp(rinsts[i].name, name) != 0) continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++)
            if (strcmp(f->fields[k].name, field) == 0) {
                int n = f->fields[k].count > 0 ? (int)f->fields[k].count : 1;
                return (int)(f->fields[k].size / n);
            }
        return 0;
    }
    return 0;
}

/* A runtime-bounded record array has only RECORD_DYN_CAP elements reserved.  An index
 * outside that range would write past the reserve, so halt instead. */
static void emit_rec_dyn_check(const char *name, expr_t *index) {
    int ri = -1;
    for (int i = nrinsts - 1; i >= 0 && ri < 0; i--)
        if (strcmp(rinsts[i].name, name) == 0) ri = i;
    if (ri < 0) return;
    if (rinsts[ri].count != RECORD_DYN_CAP || rinsts[ri].lo_var[0] != '\0') return;
    char *ok = new_label();
    char *bad = new_label();
    expr_t idx = sub_rec_lo(*index, &rinsts[ri]);
    expr_t zero_e = lit_expr(0), cap_e = lit_expr(RECORD_DYN_CAP);
    expr_t lo_ok, hi_ok;
    memset(&lo_ok, 0, sizeof lo_ok);
    memset(&hi_ok, 0, sizeof hi_ok);
    lo_ok.kind = EX_BINOP;
    snprintf(lo_ok.op, sizeof lo_ok.op, "%s", ">=");
    lo_ok.left = &idx;
    lo_ok.right = &zero_e;
    hi_ok.kind = EX_BINOP;
    snprintf(hi_ok.op, sizeof hi_ok.op, "%s", "<");
    hi_ok.left = &idx;
    hi_ok.right = &cap_e;
    expr_t both;
    memset(&both, 0, sizeof both);
    both.kind = EX_BINOP;
    snprintf(both.op, sizeof both.op, "%s", "%AND");
    both.left = &lo_ok;
    both.right = &hi_ok;
    compile_condition(&both, ok, bad);
    emit_label(bad);
    emit_stop();
    emit_label(ok);
    free(ok);
    free(bad);
}

static void emit_rec_elem_base(const char *name, const char *field, expr_t *index, expr_t *fidx) {
    int ri = -1;
    for (int i = nrinsts - 1; i >= 0 && ri < 0; i--)
        if (strcmp(rinsts[i].name, name) == 0) ri = i;
    if (ri < 0) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "undefined record array %s\n", name);
        codegen_errors++;
        return;
    }
    const rfmt_t *f = &rfmts[rinsts[ri].fmt];
    emit_rec_dyn_check(name, index);
    for (int k = 0; k < f->nfields; k++) {
        if (strcmp(f->fields[k].name, field) != 0) continue;
        /* TB encodings as used by the IMP sources: X'58000000' for bytes (sp.imp,
         * spoolrs.imp), X'58000002' for halfwords and X'58000004' for words
         * (imp8004 PCONST, PLANT). */
        /* an array field is addressed one element at a time: fidx picks the element */
        const rfield_t *fd = &f->fields[k];
        long cnt = fd->count > 0 ? fd->count : 1;
        if (cnt > 1 && !fidx) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "array field %s of %s needs a subscript\n", field, name);
            codegen_errors++;
            return;
        }
        long esize = fd->size / cnt;
        /* a pointer field reads as its address word, the second word of the descriptor */
        long fsize = fd->ptr ? 4 : esize;
        long foff = fd->ptr ? 4 : 0;
        const char *tb = NULL;
        if (fsize == 8) tb = "X'58000008'";
        else if (fsize == 4) tb = "X'58000004'";
        else if (fsize == 2) tb = "X'58000002'";
        else if (fsize == 1) tb = "X'58000000'";
        if (!tb) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "field %s of %s is not a 1-, 2- or 4-byte field\n", field, name);
            codegen_errors++;
            return;
        }
        expr_t off = make_binop("+", make_binop("*", sub_rec_lo(*index, &rinsts[ri]), lit_expr(f->size)),
                                lit_expr(fd->offset + foff));
        if (cnt > 1) off = make_binop("+", off, make_binop("*", sub_lo(*fidx, fd->lo), lit_expr(esize)));
        compile_load_expr(&off);
        emit_label_elem_dr(res_name(name), fsize);   /* DR = element descriptor, B = 0 */
        return;
    }
    fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "record %s has no field %s\n", name, field);
    codegen_errors++;
}

/* Byte offset of NAME(index)_FIELD[(fidx)][_SUB[(k)]]... from the base of the record
 * array NAME, and the size of the final field.  FIELD may itself be a record array
 * (FEPS(FE)_FEP DETAILS(PROTOCOL)_OUTPUT CURSOR), which each further segment steps
 * through.  Returns 1 on success. */
static int rec_chain_off(const char *name, const char *field, expr_t *index, expr_t *fidx,
                         int nseg, const fseg_t *segs, expr_t *off, int *size) {
    int ri = -1;
    for (int i = nrinsts - 1; i >= 0 && ri < 0; i--)
        if (strcmp(rinsts[i].name, name) == 0) ri = i;
    if (ri < 0) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "undefined record array %s\n", name);
        codegen_errors++;
        return 0;
    }
    const rfmt_t *f = &rfmts[rinsts[ri].fmt];
    for (int k = 0; k < f->nfields; k++) {
        if (strcmp(f->fields[k].name, field) != 0) continue;
        const rfield_t *fd = &f->fields[k];
        long cnt = fd->count > 0 ? fd->count : 1;
        if (cnt > 1 && !fidx) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "array field %s of %s needs a subscript\n", field, name);
            codegen_errors++;
            return 0;
        }
        long esize = fd->size / cnt;
        *off = make_binop("+", make_binop("*", sub_rec_lo(*index, &rinsts[ri]), lit_expr(f->size)),
                          lit_expr(fd->offset + (fd->ptr ? 4 : 0)));
        if (cnt > 1)
            *off = make_binop("+", *off, make_binop("*", sub_lo(*fidx, fd->lo), lit_expr(esize)));
        *size = (int)(fd->ptr ? 4 : esize);
        const rfield_t *cur = fd;
        for (int s = 0; s < nseg; s++) {
            if (cur->rfmt < 0) {
                fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "field %s of %s is not a record field\n", cur->name, name);
                codegen_errors++;
                return 0;
            }
            const rfmt_t *sf = &rfmts[cur->rfmt];
            const rfield_t *nx = NULL;
            for (int j = 0; j < sf->nfields; j++)
                if (strcmp(sf->fields[j].name, segs[s].field) == 0) { nx = &sf->fields[j]; break; }
            if (!nx) {
                fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "record %s has no field %s\n", cur->name, segs[s].field);
                codegen_errors++;
                return 0;
            }
            long scnt = nx->count > 0 ? nx->count : 1;
            *off = make_binop("+", *off, lit_expr(nx->offset + (nx->ptr ? 4 : 0)));
            if (scnt > 1 && segs[s].idx)
                *off = make_binop("+", *off, make_binop("*", sub_lo(*segs[s].idx, nx->lo), lit_expr(nx->size / scnt)));
            *size = (int)(nx->ptr ? 4 : nx->size / scnt);
            cur = nx;
        }
        return 1;
    }
    fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "record %s has no field %s\n", name, field);
    codegen_errors++;
    return 0;
}

/* DR = the field NAME(index)_FIELD(j)_SUB..., TB = its size.  The offset comes from
 * rec_chain_off, so a field reached through a record-array field is addressed the same
 * way as a direct one.  Returns the final field's size in bytes, 0 on error. */
static int emit_rec_chain_base(const char *name, const char *field, expr_t *index, expr_t *fidx,
                               int nseg, const fseg_t *segs) {
    expr_t off;
    int fsize = 4;
    if (!rec_chain_off(name, field, index, fidx, nseg, segs, &off, &fsize)) return 0;
    emit_rec_dyn_check(name, index);
    compile_load_expr(&off);
    emit_label_elem_dr(res_name(name), fsize);
    return fsize;
}

/* Names declared as %CONST<type>ARRAYNAME NAME=ADDR: NAME(i) reads and writes the
 * element at that address, the same way as a declared array. */
#define MAX_ARRAYNAME_CONSTS 32
static char arrayname_consts[MAX_ARRAYNAME_CONSTS][MAX_IDENT];
static int arrayname_islong[MAX_ARRAYNAME_CONSTS];
static int narrayname_consts = 0;

static void note_arrayname_const(const char *name, int islong) {
    if (narrayname_consts < MAX_ARRAYNAME_CONSTS) {
        arrayname_islong[narrayname_consts] = islong;
        snprintf(arrayname_consts[narrayname_consts++], MAX_IDENT, "%s", name);
    }
}

static int is_arrayname_const(const char *name) {
    for (int i = 0; i < narrayname_consts; i++)
        if (strcasecmp(arrayname_consts[i], name) == 0) return 1;
    return 0;
}

/* Element size in bytes of a declared array: 8 long, 2 half-integer, else 4. */
static int elem_bytes(const char *name) {
    sym_t *as = find_sym(name);
    if (as && as->kind == SYM_ARRAY && as->ishalf) return 2;
    return is_long_arrayname(name) ? 8 : 4;
}

static int is_long_arrayname(const char *name) {
    sym_t *as = find_sym(name);
    if (as && as->kind == SYM_ARRAY && as->islong) return 1;
    for (int i = 0; i < narrayname_consts; i++)
        if (strcasecmp(arrayname_consts[i], name) == 0) return arrayname_islong[i];
    return 0;
}

/* Scalar %LONGINTEGER variables: two words, ACC_HI:ACC at ACS = 2.  Keyed by the
 * assembler label, so a routine's local of the same name is a different entry. */
#define MAX_LONG_SCALARS 64
static char longscalar_labels[MAX_LONG_SCALARS][2 * MAX_IDENT + 32];
static int nlongscalars = 0;

static void note_long_scalar(const char *label) {
    if (nlongscalars < MAX_LONG_SCALARS)
        snprintf(longscalar_labels[nlongscalars++], sizeof longscalar_labels[0], "%s", label);
}

static int is_long_scalar(const char *name) {
    const char *lab = res_name(name);
    for (int i = 0; i < nlongscalars; i++)
        if (strcmp(longscalar_labels[i], lab) == 0) return 1;
    return 0;
}

/* ---- 64-bit (LONG) expressions ------------------------------------------ */
/* A 64-bit value is held in ACC_HI:ACC with ACS = 2, using the emulator's ALU and
 * shift convention (value = ACC_HI<<32 | ACC).  A 64-bit temporary IMPQ<d> is the
 * pair of adjacent words IMPQ<d> (ACC word) and IMPQ<d>H (ACC_HI word), declared
 * in the DATA section, so one LSD/ST at IMPQ<d> moves the whole value. */
#define MAX_QTEMPS 8
static int qdepth = 0;

/* %STRING(n) variables: a type 1 string descriptor (header word + buffer address)
 * followed by an n-byte buffer.  Keyed by the assembler label, like the longs. */
#define MAX_STRINGS 4096
static char string_labels[MAX_STRINGS][2 * MAX_IDENT + 32];
static long string_caps[MAX_STRINGS];   /* declared buffer size in characters */
static int string_inline[MAX_STRINGS];  /* 1 = a record field: buffer bytes inline after the header */
static int nstrings = 0;

static void note_string(const char *label, long cap) {
    if (nstrings >= MAX_STRINGS) {
        fprintf(stderr, "imp80: too many string declarations (over %d)\n", MAX_STRINGS);
        codegen_errors++;
        return;
    }
    {
        string_caps[nstrings] = cap;
        snprintf(string_labels[nstrings++], sizeof string_labels[0], "%s", label);
    }
}

static int is_string_name(const char *name) {
    const char *lab = res_name(name);
    for (int i = 0; i < nstrings; i++)
        if (strcmp(string_labels[i], lab) == 0) return 1;
    if (is_spec_result_name(name)) return 1;
    return 0;
}

static long string_cap_of(const char *name) {
    const char *lab = res_name(name);
    for (int i = 0; i < nstrings; i++)
        if (strcmp(string_labels[i], lab) == 0) return string_caps[i];
    if (is_spec_result_name(name)) {
        size_t n = strlen(name);
        char base[64];
        memcpy(base, name, n - 7);
        base[n - 7] = '\0';
        return strfnspec_cap(base);
    }
    return 0;
}

/* A call NAME(arg) with one argument, built for the lowering below. */
static expr_t make_call1(const char *fn, expr_t arg) {
    expr_t *a = malloc(sizeof *a);
    *a = arg;
    expr_t e;
    memset(&e, 0, sizeof e);
    e.kind = EX_CALL;
    snprintf(e.name, sizeof e.name, "%s", fn);
    e.args = a;
    e.nargs = 1;
    return e;
}

/* S = "text": the header is set to min(len, cap)*256 + 0x1A (as LENGTH(S) = n does),
 * then the buffer words are written, space-padded to the declared capacity, through
 * the descriptor's buffer address (word 1), as INTEGER(addr) = value does. */
static void compile_string_literal_assign(const char *lhs, const char *text) {
    long cap = string_cap_of(lhs);
    if (cap < 0) {
        compile_string_literal_assign_ref(lhs, text);
        return;
    }
    size_t len = strlen(text);
    if ((long)len > cap) len = (size_t)cap;
    expr_t hdr = make_binop("+", make_binop("*", lit_expr((long)len), lit_expr(256)), lit_expr(0x1A));
    compile_load_expr(&hdr);
    emit_store(lhs);

    expr_t nm;
    memset(&nm, 0, sizeof nm);
    nm.kind = EX_NAME;
    snprintf(nm.name, sizeof nm.name, "%s", lhs);
    expr_t bufaddr = *str_buf_expr(lhs);
    /* The descriptor is built once, for the first word: DR stays valid because a
     * literal load does not touch DR. Each word then only sets B to its byte offset. */
    long nwords = cap > 0 ? (cap + 3) / 4 : 1;
    emit_integer_base(&bufaddr, 4);
    for (long w = 0; w < nwords; w++) {
        unsigned long v = 0;
        for (int b = 0; b < 4; b++) {
            long k = w * 4 + b;
            v = (v << 8) | (unsigned char)(k < (long)len ? text[k] : ' ');
        }
        expr_t val = lit_expr((long)v);
        compile_load_expr(&val);
        emit_insn("ST", "IMPELV");
        emit_literal(w * 4);                    /* B = byte offset of word w; DR is kept */
        emit_insn("ST", "IMPELI");
        emit_insn("LB", "IMPELI");
        emit_insn("LSS", "IMPELV");
        emit_insn("ST", "(DR+B)");
    }
}

/* Hidden cells for the string copy loops (declared in gen_imp80):
 * IMPSCN = length of the piece being copied, IMPSCK = index within the piece,
 * IMPSCO = bytes already written to the destination string. */
#define MAX_STR_PARTS 32
#define STR_SCRATCH_CAP 256   /* capacity of the IMPSTR scratch string */

static expr_t name_expr(const char *n) {
    expr_t e;
    memset(&e, 0, sizeof e);
    e.kind = EX_NAME;
    snprintf(e.name, sizeof e.name, "%s", n);
    return e;
}

/* A record field registered as a string destination keeps its characters inline. */
static void note_inline_string(const char *label, long cap) {
    note_string(label, cap);
    if (nstrings > 0) string_inline[nstrings - 1] = 1;
}

/* 1 when NAME's buffer bytes are inline (a %STRING field of a record), 0 when NAME
 * is a %STRING variable whose descriptor word 1 holds the buffer's address. */
static int is_inline_string(const char *name) {
    char lab[2 * MAX_IDENT + 32];
    long cap;
    if (rec_string_field(name, lab, sizeof lab, &cap)) return 1;
    if (is_ptr_string_field(name)) return 1;
    const char *l = res_name(name);
    for (int i = nstrings - 1; i >= 0; i--)
        if (strcmp(string_labels[i], l) == 0) return string_inline[i];
    return 0;
}

/* The buffer address of string NAME, as an expression: descriptor word 1 for a
 * %STRING variable (a pointer), or the inline buffer's own address for a record
 * field, which starts 4 bytes after the field's header word. */
static expr_t *str_buf_expr(const char *name) {
    expr_t ad = make_call1("ADDR", name_expr(name));
    expr_t *p = malloc(sizeof *p);
    if (is_inline_string(name)) *p = make_binop("+", ad, lit_expr(4));
    else *p = make_call1("INTEGER", make_binop("+", ad, lit_expr(4)));
    return p;
}

/* ACC holds a byte in its top byte: store it at byte offset off of string dst's buffer.
 * The store writes a whole 32-bit word from that address, so the three bytes after the
 * byte are first read back from the buffer and merged in. Nothing past the byte changes,
 * so a store near the end of dst cannot overwrite the variable after it. */
/* Byte address of a %STRING field of a record array element NAME(i)_FIELD, as an
 * expression: the element's address plus the field's offset. Returns 0 when the
 * name is not such a field. */
static int rec_elem_string_addr(const char *name, const char *field, expr_t *index, expr_t *out) {
    int ri = -1;
    for (int i = nrinsts - 1; i >= 0 && ri < 0; i--)
        if (strcmp(rinsts[i].name, name) == 0 && rinsts[i].count != 1) ri = i;
    if (ri < 0) return 0;
    const rfmt_t *f = &rfmts[rinsts[ri].fmt];
    for (int k = 0; k < f->nfields; k++) {
        const rfield_t *fd = &f->fields[k];
        if (!fd->str || strcmp(fd->name, field) != 0) continue;
        if (out) {
            expr_t elem = make_call1(name, *index);  /* NAME(i) */
            *out = make_binop("+", make_call1("ADDR", elem), lit_expr(fd->offset));
        }
        return 1;
    }
    return 0;
}

/* Store the top byte of IMPELV at byte address addr, keeping the word's other three bytes. */
static void emit_byte_store_at(expr_t addr) {
    /* The address expression uses IMPTMP cells as temporaries, so the masks are
     * loaded only after it has been computed. */
    emit_integer_base(&addr, 1);
    emit_insn("LSS", "(DR+B)");                  /* old word at the byte's address */
    emit_insn("ST", "IMPTMP0");
    emit_literal(0x00FFFFFFL);
    emit_insn("AND", "IMPTMP0");               /* keep its three low bytes */
    emit_insn("ST", "IMPTMP0");
    emit_literal(0xFF000000L);
    emit_insn("ST", "IMPTMP1");
    emit_insn("LSS", "IMPELV");
    emit_insn("AND", "IMPTMP1");               /* top byte of V only */
    emit_insn("OR", "IMPTMP0");
    emit_insn("ST", "(DR+B)");
}

/* NAME(i)_FIELD = S: copy S's length and characters into the element at *base (the
 * element field's byte address). The header word takes S's length, bits 8-31, and
 * the characters follow at base+4, as in the literal store. */
static void emit_str_copy_to_elem(const char *src, expr_t *base) {
    /* IMPSCN = LENGTH(S), the number of characters to copy */
    expr_t l = make_call1("LENGTH", name_expr(src));
    compile_assign("IMPSCN", &l);
    /* header word of the element field: length in bits 8-31, tag 0x1A */
    expr_t hdr = make_binop("+", make_binop("*", name_expr("IMPSCN"), lit_expr(256)), lit_expr(0x1A));
    compile_load_expr(&hdr);
    emit_insn("ST", "IMPELV");
    expr_t hb = *base;
    emit_integer_base(&hb, 4);                    /* DR = header word of the field */
    emit_insn("LSS", "IMPELV");
    emit_insn("ST", "(DR+B)");
    /* the characters: byte IMPSCL of S goes to base+4+IMPSCL */
    expr_t zero = lit_expr(0);
    compile_assign("IMPSCL", &zero);
    char *top = new_label(), *body = new_label(), *done = new_label();
    emit_label(top);
    expr_t more = make_binop("<", name_expr("IMPSCL"), name_expr("IMPSCN"));
    compile_condition(&more, body, done);
    emit_label(body);
    emit_str_src_byte(src, name_expr("IMPSCL"));
    emit_insn("ST", "IMPELV");
    expr_t dst = make_binop("+", make_binop("+", *base, lit_expr(4)), name_expr("IMPSCL"));
    emit_byte_store_at(dst);
    expr_t inc = make_binop("+", name_expr("IMPSCL"), lit_expr(1));
    compile_assign("IMPSCL", &inc);
    emit_jump(top);
    emit_label(done);
}

/* STRING(addr) = REC(i)_FIELD: copy the characters of a record element's %STRING
 * field (header word at *base, characters from base+4) to memory at *addr.  Like
 * STRING(addr) = S the target is fixed-width, so no header is written. */
static void compile_string_to_addr_from_elem(expr_t *addr, expr_t *base) {
    /* IMPSCN = the field's length, bits 8-31 of the header word */
    expr_t n = make_binop("/", make_call1("INTEGER", *base), lit_expr(256));
    compile_assign("IMPSCN", &n);
    expr_t zero = lit_expr(0);
    compile_assign("IMPSCK", &zero);
    char *top = new_label(), *body = new_label(), *done = new_label();
    emit_label(top);
    expr_t more = make_binop("<", name_expr("IMPSCK"), name_expr("IMPSCN"));
    compile_condition(&more, body, done);
    emit_label(body);
    expr_t sb = make_binop("+", make_binop("+", *base, lit_expr(4)), name_expr("IMPSCK"));
    expr_t sv = make_call1("BYTE", sb);
    compile_load_expr(&sv);
    emit_insn("USH", "24");
    emit_insn("ST", "IMPELV");
    emit_byte_store_at(make_binop("+", *addr, name_expr("IMPSCK")));
    expr_t inc = make_binop("+", name_expr("IMPSCK"), lit_expr(1));
    compile_assign("IMPSCK", &inc);
    emit_jump(top);
    emit_label(done);
}

static void emit_str_dst_byte(const char *dst, expr_t off) {
    emit_insn("ST", "IMPELV");                  /* V: byte in the top byte */
    expr_t buf = *str_buf_expr(dst);
    emit_byte_store_at(make_binop("+", buf, off));
}

/* %IF S = "text" (or S # "text", in either operand order) where S is a %STRING
 * variable or a %STRING field of a record: compare the lengths, then the bytes.
 * The literal is known when the test is compiled, so its characters are
 * constants and no literal is built at run time.  Returns 1 when the condition
 * is such a comparison and the branches have been emitted. */
static int str_cmp_literal(expr_t *cond, const char *tl, const char *fl, int ne) {
    expr_t *lit = NULL, *name = NULL;
    if (cond->right->kind == EX_INTEGER && cond->right->isstr) { lit = cond->right; name = cond->left; }
    else if (cond->left->kind == EX_INTEGER && cond->left->isstr) { lit = cond->left; name = cond->right; }
    if (!lit) return str_cmp_names(cond, tl, fl, ne);
    if (is_string_addr_call(name)) str_operand_to_cell(name, "IMPCS0");
    if (name->kind == EX_CALL && name->nargs == 1 &&
        (name->field[0] || is_rec_single_string_arr(name))) {
        /* NAME(i)_FIELD, or REC_FIELD(i) of a single record: the element's header word is
         * at ADDR(...), its length that word / 256 and its characters from there + 4. */
        /* NAME(i)_FIELD = "text": a record-array string field. Its length is the header
         * word / 256, and its characters are the bytes from header + 4 on. */
        long elen = (long)strlen(lit->name);
        char *etaken = new_label();
        expr_t addr = make_call1("ADDR", *name);
        expr_t el = make_binop("/", make_call1("INTEGER", addr), lit_expr(256));
        compile_load_expr(&el);
        emit_insn("ST", "IMPSCN");
        emit_literal(elen);
        emit_insn("ST", "IMPSCK");
        emit_insn("LSS", "IMPSCN");
        emit_insn("ISB", "IMPSCK");
        emit_jat(etaken);
        emit_jump(ne ? tl : fl);
        emit_label(etaken);
        for (long i = 0; i < elen; i++) {
            expr_t byte = make_call1("BYTE", make_binop("+", make_binop("+", addr, lit_expr(4)), lit_expr(i)));
            compile_load_expr(&byte);
            emit_insn("USH", "24");
            emit_insn("ST", "IMPSCL");
            emit_literal((long)(unsigned char)lit->name[i] << 24);
            emit_insn("ST", "IMPSCK");
            emit_insn("LSS", "IMPSCL");
            emit_insn("ISB", "IMPSCK");
            char *esame = new_label();
            emit_jat(esame);
            emit_jump(ne ? tl : fl);
            emit_label(esame);
        }
        emit_jump(ne ? fl : tl);
        return 1;
    }
    if (!(name->kind == EX_NAME && !name->field[0] &&
          (is_string_name(name->name) || is_rec_string_name(name->name))))
        return 0;
    long len = (long)strlen(lit->name);
    char *taken = new_label();
    /* The header word of S is its length in bits 8-31 (LENGTH(S) tests bits 8-15). */
    expr_t l = make_call1("LENGTH", name_expr(name->name));
    compile_load_expr(&l);
    emit_insn("ST", "IMPSCN");
    emit_literal(len);
    emit_insn("ST", "IMPSCK");
    emit_insn("LSS", "IMPSCN");
    emit_insn("ISB", "IMPSCK");
    emit_jat(taken);                 /* same length: compare the characters */
    emit_jump(ne ? tl : fl);         /* different length decides on its own */
    emit_label(taken);
    for (long i = 0; i < len; i++) {
        emit_str_byte_cell(name->name, lit_expr(i), "IMPSCL");
        emit_literal((long)(unsigned char)lit->name[i] << 24);
        emit_insn("ST", "IMPSCK");
        emit_insn("LSS", "IMPSCL");
        emit_insn("ISB", "IMPSCK");
        char *same = new_label();
        emit_jat(same);
        emit_jump(ne ? tl : fl);     /* the first differing byte decides */
        emit_label(same);
    }
    emit_jump(ne ? fl : tl);
    return 1;
}

/* A = B where both sides are string names (plain or record-array string fields): compare
 * the lengths, then each byte. Returns 0 when the condition is not that shape. */
static int str_operand_ok(const expr_t *e) {
    return (e->kind == EX_NAME && !e->field[0] &&
            (is_string_name(e->name) || is_rec_string_name(e->name) || is_ptr_string_field(e->name))) ||
           is_rec_arr_string_field(e);
}

/* Loads the byte at offset off of a string operand into cell. A plain name uses its buffer;
 * a record-array field uses the element's address, whose characters start at addr + 4. */
static void emit_operand_byte_cell(const expr_t *e, expr_t off, const char *cell) {
    if (e->kind == EX_NAME) {
        emit_str_byte_cell(e->name, off, cell);
        return;
    }
    expr_t addr = make_call1("ADDR", *e);
    expr_t byte = make_call1("BYTE", make_binop("+", make_binop("+", addr, lit_expr(4)), off));
    compile_load_expr(&byte);
    emit_insn("USH", "24");
    emit_insn("ST", cell);
}

static int str_cmp_names(expr_t *cond, const char *tl, const char *fl, int ne) {
    expr_t *a = cond->left, *b = cond->right;
    /* STRING(addr) as an operand: its counted string is copied to a scratch cell
     * first, as for a string argument, so the comparison sees a plain string name. */
    if (is_string_addr_call(a)) str_operand_to_cell(a, "IMPCS0");
    if (is_string_addr_call(b)) str_operand_to_cell(b, "IMPCS1");
    if (!str_operand_ok(a) || !str_operand_ok(b))
        return 0;
    char *taken = new_label();
    expr_t la = (a->kind == EX_NAME) ? make_call1("LENGTH", name_expr(a->name))
                                     : make_call1("LENGTH", *a);
    compile_load_expr(&la);
    emit_insn("ST", "IMPSCN");
    expr_t lb = (b->kind == EX_NAME) ? make_call1("LENGTH", name_expr(b->name))
                                     : make_call1("LENGTH", *b);
    compile_load_expr(&lb);
    emit_insn("ST", "IMPSCK");
    emit_insn("LSS", "IMPSCN");
    emit_insn("ISB", "IMPSCK");
    emit_jat(taken);
    emit_jump(ne ? tl : fl);
    emit_label(taken);
    /* same length: walk the bytes; IMPSCO indexes them and IMPSCN holds the length */
    expr_t zero = lit_expr(0);
    compile_assign("IMPSCO", &zero);
    char *top = new_label(), *body = new_label(), *all_same = new_label();
    emit_label(top);
    expr_t more = make_binop("<", name_expr("IMPSCO"), name_expr("IMPSCN"));
    compile_condition(&more, body, all_same);
    emit_label(body);
    emit_operand_byte_cell(a, name_expr("IMPSCO"), "IMPSCL");
    emit_operand_byte_cell(b, name_expr("IMPSCO"), "IMPSCB");
    expr_t same = make_binop("==", name_expr("IMPSCB"), name_expr("IMPSCL"));
    char *eq = new_label(), *next = new_label();
    compile_condition(&same, eq, next);
    emit_label(next);
    emit_jump(ne ? tl : fl);         /* first differing byte decides */
    emit_label(eq);
    expr_t inc = make_binop("+", name_expr("IMPSCO"), lit_expr(1));
    compile_assign("IMPSCO", &inc);
    emit_jump(top);
    emit_label(all_same);
    emit_jump(ne ? fl : tl);
    return 1;
}

/* ACC = the byte at byte offset off of string src's buffer. */
static void emit_str_src_byte(const char *src, expr_t off) {
    expr_t buf = *str_buf_expr(src);
    expr_t addr = make_binop("+", buf, off);
    emit_integer_base(&addr, 1);
    emit_insn("LSS", "(DR+B)");
}

/* The capacity of a string as an expression: a constant, or for a %STRINGNAME parameter
 * the NAMECAP cell that its caller set. */
static expr_t cap_expr(const char *name) {
    long c = string_cap_of(name);
    if (c >= 0) return lit_expr(c);
    char cell[2 * MAX_IDENT + 40];
    snprintf(cell, sizeof cell, "%sCAP", res_name(name));
    return name_expr(cell);
}

/* S = "text" for a %STRINGNAME parameter, whose capacity is read at runtime. The header is
 * min(len, cap) as for a constant capacity; each byte is written only while its offset is
 * below the capacity, and the spaces run from the end of the text up to it. */
static void compile_string_literal_assign_ref(const char *lhs, const char *text) {
    long len = (long)strlen(text);
    expr_t n = lit_expr(len);
    compile_assign("IMPSCN", &n);
    expr_t capx = cap_expr(lhs);
    expr_t over = make_binop(">", name_expr("IMPSCN"), capx);
    char *tl = new_label(), *el = new_label();
    compile_condition(&over, tl, el);
    emit_label(tl);
    compile_assign("IMPSCN", &capx);
    emit_label(el);
    expr_t hdr = make_binop("+", make_binop("*", name_expr("IMPSCN"), lit_expr(256)), lit_expr(0x1A));
    compile_load_expr(&hdr);
    emit_store(lhs);

    for (long k = 0; k < len; k++) {
        expr_t kx = lit_expr(k);
        compile_assign("IMPSCK", &kx);
        expr_t in = make_binop("<", name_expr("IMPSCK"), cap_expr(lhs));
        char *yes = new_label(), *no = new_label();
        compile_condition(&in, yes, no);
        emit_label(yes);
        expr_t val = lit_expr(((long)(unsigned char)text[k]) << 24);
        compile_load_expr(&val);
        emit_str_dst_byte(lhs, name_expr("IMPSCK"));
        emit_label(no);
    }

    expr_t from = lit_expr(len);
    compile_assign("IMPSCK", &from);
    char *top = new_label(), *body = new_label(), *done = new_label();
    emit_label(top);
    expr_t more = make_binop("<", name_expr("IMPSCK"), cap_expr(lhs));
    compile_condition(&more, body, done);
    emit_label(body);
    expr_t sp = lit_expr(0x20L << 24);
    compile_load_expr(&sp);
    emit_str_dst_byte(lhs, name_expr("IMPSCK"));
    expr_t inc = make_binop("+", name_expr("IMPSCK"), lit_expr(1));
    compile_assign("IMPSCK", &inc);
    emit_jump(top);
    emit_label(done);
}

/* Appends piece p to string dst at offset IMPSCO, truncated to dst's capacity. */
static void emit_str_piece(const char *dst, expr_t *p) {
    int lit = p->kind == EX_INTEGER;
    long litlen = lit ? (long)strlen(p->name) : 0;
    expr_t len = lit ? lit_expr(litlen) : make_call1("LENGTH", name_expr(p->name));
    compile_assign("IMPSCN", &len);

    /* IMPSCN = min(IMPSCN, cap - IMPSCO) */
    expr_t room = make_binop("-", cap_expr(dst), name_expr("IMPSCO"));
    expr_t over = make_binop(">", name_expr("IMPSCN"), room);
    char *tl = new_label(), *el = new_label();
    compile_condition(&over, tl, el);
    emit_label(tl);
    compile_assign("IMPSCN", &room);
    emit_label(el);

    if (lit) {
        /* literal: unrolled, each byte guarded by k < IMPSCN */
        for (long k = 0; k < litlen; k++) {
            /* Compare through IMPSCK: a literal on the left loads with a short LSS, which
             * leaves ACC_HI stale in the 64-bit subtract, so the guard can fail. */
            expr_t kv = lit_expr(k);
            compile_assign("IMPSCK", &kv);
            expr_t kk = make_binop("<", name_expr("IMPSCK"), name_expr("IMPSCN"));
            char *wl = new_label(), *sk = new_label();
            compile_condition(&kk, wl, sk);
            emit_label(wl);
            /* A string byte sits in the top byte of ACC, as a name's byte does
             * (emit_str_src_byte), and emit_str_dst_byte stores that byte. */
            emit_literal((long)(unsigned char)p->name[k] << 24);
            emit_str_dst_byte(dst, make_binop("+", name_expr("IMPSCO"), lit_expr(k)));
            emit_label(sk);
        }
    } else {
        /* string name: byte loop over IMPSCK < IMPSCN */
        expr_t zero = lit_expr(0);
        compile_assign("IMPSCK", &zero);
        char *top = new_label(), *body = new_label(), *exit_l = new_label();
        emit_label(top);
        expr_t more = make_binop("<", name_expr("IMPSCK"), name_expr("IMPSCN"));
        compile_condition(&more, body, exit_l);
        emit_label(body);
        emit_str_src_byte(p->name, name_expr("IMPSCK"));
        emit_str_dst_byte(dst, make_binop("+", name_expr("IMPSCO"), name_expr("IMPSCK")));
        expr_t inc = make_binop("+", name_expr("IMPSCK"), lit_expr(1));
        compile_assign("IMPSCK", &inc);
        emit_jump(top);
        emit_label(exit_l);
    }

    expr_t nl = make_binop("+", name_expr("IMPSCO"), name_expr("IMPSCN"));
    compile_assign("IMPSCO", &nl);
}

/* STRING(addr) = src: copies the characters of named string src to memory at addr,
 * one byte at a time, through IMPSCK. Fixed-width: no header is written. */
static void compile_string_to_addr(expr_t *addr, const char *src) {
    expr_t n = make_call1("LENGTH", name_expr(src));
    compile_assign("IMPSCN", &n);
    expr_t zero = lit_expr(0);
    compile_assign("IMPSCK", &zero);
    char *top = new_label(), *body = new_label(), *exit_l = new_label();
    emit_label(top);
    expr_t more = make_binop("<", name_expr("IMPSCK"), name_expr("IMPSCN"));
    compile_condition(&more, body, exit_l);
    emit_label(body);
    /* byte at src's buffer + IMPSCK. The buffer address is the word at src+4, as
     * emit_str_src_byte reads it; src itself holds the length header. */
    expr_t sbuf = *str_buf_expr(src);
    expr_t soff = make_binop("+", sbuf, name_expr("IMPSCK"));
    expr_t sv = make_call1("BYTE", soff);
    compile_load_expr(&sv);
    emit_insn("USH", "24");
    emit_insn("ST", "IMPELV");
    /* same masked read-modify-write as emit_str_dst_byte, at addr + IMPSCK. The address
     * is built from IMPSCK, so its temporaries run through IMPTMP, not IMPELV. */
    expr_t dst = make_binop("+", *addr, name_expr("IMPSCK"));
    emit_integer_base(&dst, 1);
    emit_insn("LSS", "(DR+B)");
    emit_insn("ST", "IMPTMP0");
    emit_literal(0x00FFFFFFL);
    emit_insn("AND", "IMPTMP0");
    emit_insn("ST", "IMPTMP0");
    emit_literal(0xFF000000L);
    emit_insn("ST", "IMPTMP1");
    emit_insn("LSS", "IMPELV");
    emit_insn("AND", "IMPTMP1");
    emit_insn("OR", "IMPTMP0");
    emit_insn("ST", "(DR+B)");
    expr_t inc = make_binop("+", name_expr("IMPSCK"), lit_expr(1));
    compile_assign("IMPSCK", &inc);
    emit_jump(top);
    emit_label(exit_l);
}

/* S = STRING(addr): copies the counted string at addr (length byte, then the text) into
 * dst. The length is capped at dst's capacity; the header is set first, then the bytes
 * are copied one at a time through IMPSCK. */
static void compile_string_from_addr(const char *dst, expr_t *addr) {
    /* ADDR(NAME(i)_FIELD): a record-array string field, stored as a 4-byte header word
     * (length * 256 + 0x1A) with the characters from header + 4 on. */
    /* An element of a %STRING(n)%ARRAY holds a 4-byte header word too, so ADDR(U(i)) is
     * read like a record-array string field (length from INTEGER/256, characters from +4).
     * Without this the length came from one byte at the element's address, which is 0 for a
     * header word, so the copy was empty. */
    const strarr_t *saelem = (addr->kind == EX_CALL && !addr->field[0] && addr->nargs == 1 &&
                              strcasecmp(addr->name, "ADDR") == 0 &&
                              addr->args[0].kind == EX_CALL && !addr->args[0].field[0] &&
                              addr->args[0].nargs == 1)
                             ? find_string_array(addr->args[0].name) : NULL;
    int elem = addr->kind == EX_CALL && !addr->field[0] && addr->nargs == 1 &&
               strcasecmp(addr->name, "ADDR") == 0 &&
               ((addr->args[0].kind == EX_CALL && addr->args[0].field[0]) ||
                is_rec_single_string_arr(&addr->args[0]) ||
                (saelem && saelem->inline_elem));
    expr_t len = make_call1("BYTE", *addr);
    if (elem || (addr->kind == EX_CALL && !addr->field[0] && addr->nargs == 1 &&
        strcasecmp(addr->name, "ADDR") == 0 && addr->args[0].kind == EX_NAME &&
        is_string_name(addr->args[0].name))) {
        len = make_binop("/", make_call1("INTEGER", *addr), lit_expr(256));
    }
    compile_assign("IMPSCN", &len);
    expr_t room = cap_expr(dst);
    expr_t over = make_binop(">", name_expr("IMPSCN"), room);
    char *tl = new_label(), *el = new_label();
    compile_condition(&over, tl, el);
    emit_label(tl);
    compile_assign("IMPSCN", &room);
    emit_label(el);

    expr_t hdr = make_binop("+", make_binop("*", name_expr("IMPSCN"), lit_expr(256)), lit_expr(0x1A));
    compile_load_expr(&hdr);
    emit_store(dst);

    expr_t zero = lit_expr(0);
    compile_assign("IMPSCK", &zero);
    char *top = new_label(), *body = new_label(), *exit_l = new_label();
    emit_label(top);
    expr_t more = make_binop("<", name_expr("IMPSCK"), name_expr("IMPSCN"));
    compile_condition(&more, body, exit_l);
    emit_label(body);
    /* byte at addr + 1 + IMPSCK, moved to the top byte of ACC for emit_str_dst_byte */
    expr_t off = make_binop("+", make_binop("+", *addr, lit_expr(elem ? 4 : 1)), name_expr("IMPSCK"));
    if (addr->kind == EX_CALL && !addr->field[0] && addr->nargs == 1 &&
        strcasecmp(addr->name, "ADDR") == 0 && addr->args[0].kind == EX_NAME &&
        is_string_name(addr->args[0].name)) {
        off = make_binop("+", str_buf_expr(addr->args[0].name)[0], name_expr("IMPSCK"));
    }
    expr_t bv = make_call1("BYTE", off);
    compile_load_expr(&bv);
    emit_insn("USH", "24");
    emit_insn("ST", "IMPELV");
    emit_str_dst_byte(dst, name_expr("IMPSCK"));
    expr_t inc = make_binop("+", name_expr("IMPSCK"), lit_expr(1));
    compile_assign("IMPSCK", &inc);
    emit_jump(top);
    emit_label(exit_l);
}

/* Flattens a chain of concatenations a.b.c into its pieces. Returns the piece count. */
static int collect_str_parts(expr_t *e, expr_t *parts, int np) {
    if (e->kind == EX_BINOP && strcmp(e->op, ".") == 0) {
        np = collect_str_parts(e->left, parts, np);
        return collect_str_parts(e->right, parts, np);
    }
    if (np < MAX_STR_PARTS) parts[np] = *e;
    return np + 1;
}

static int is_str_part(expr_t *p) {
    if (p->kind == EX_INTEGER) return p->isstr;
    if (p->kind == EX_NAME && !p->field[0] &&
        (is_string_name(p->name) || is_rec_string_name(p->name) || is_ptr_string_field(p->name) || strfnspec_cap(p->name) > 0))
        return 1;
    /* compiler scratch string cells used as temporaries in concatenation/argument building */
    if (p->kind == EX_NAME && !p->field[0] &&
        (strncmp(p->name, "IMPCS", 5) == 0 || strcmp(p->name, "IMPSTR") == 0 || strcmp(p->name, "IMPCSR") == 0 || strcmp(p->name, "IMPTOS") == 0))
        return 1;
    return is_rec_arr_string_field(p) || is_rec_single_string_arr(p);
}

/* Builds the pieces into dst (capacity cap), then sets its header to IMPSCO*256 + 0x1A.
 * The header is written last, so dst must not be one of the pieces. */
static void build_str(const char *dst, expr_t *parts, int n) {
    expr_t zero = lit_expr(0);
    compile_assign("IMPSCO", &zero);
    for (int i = 0; i < n; i++) emit_str_piece(dst, &parts[i]);
    expr_t hdr = make_binop("+", make_binop("*", name_expr("IMPSCO"), lit_expr(256)), lit_expr(0x1A));
    compile_load_expr(&hdr);
    emit_store(dst);
}

#define NUM_STR_CALL_CELLS 8   /* IMPCS0.. cells, one per string function operand of an argument */

/* Makes the string operand *p (a string function call or STRING(addr)) a copy in cell,
 * and replaces *p by a name for that cell. */
/* A bare name of a %STRINGFNSPEC/%EXTERNALSTRINGFNSPEC used as a value (no parens)
 * means call it with no arguments; its result is NAME_RESULT. */
static int is_string_fn_spec_name(const expr_t *e) {
    return e->kind == EX_NAME && !e->field[0] && strfnspec_cap(e->name) > 0;
}

static void str_operand_to_cell(expr_t *p, const char *cell) {
    if (is_string_addr_call(p)) {
        compile_string_from_addr(cell, &p->args[0]);
    } else if (is_rec_arr_string_field(p) || is_rec_single_string_arr(p)) {
        expr_t addr = make_call1("ADDR", *p);
        compile_string_from_addr(cell, &addr);
    } else if (is_strarr_elem(p)) {
        emit_string_copy_from_array(p, cell);
    } else if (is_string_fn_spec_name(p)) {
        /* bare %EXTERNALSTRINGFNSPEC name: call with no arguments */
        expr_t call = (expr_t){0};
        call.kind = EX_CALL;
        snprintf(call.name, sizeof call.name, "%s", p->name);
        call.nargs = 0;
        compile_call_expr(&call);
        char rv[2 * MAX_IDENT + 16];
        snprintf(rv, sizeof rv, "%s_RESULT", p->name);
        expr_t from = name_expr(rv);
        build_str(cell, &from, 1);
    } else {
        compile_call_expr(p);
        char rv[2 * MAX_IDENT + 16];
        if (is_tostring_call(p)) snprintf(rv, sizeof rv, "IMPTOS");
        else snprintf(rv, sizeof rv, "%s_RESULT", p->name);
        expr_t from = name_expr(rv);
        build_str(cell, &from, 1);
    }
    *p = name_expr(cell);
}

/* A concatenation a.b.c passed as string argument i of callee: built into IMPSTR.
 * Returns 1 on success. */
static int concat_to_scratch(const expr_t *arg, int i, const char *callee) {
    expr_t parts[MAX_STR_PARTS];
    expr_t tmp = *arg;
    int n = collect_str_parts(&tmp, parts, 0);
    if (n > MAX_STR_PARTS) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "too many operands in argument %d of %s\n", i + 1, callee);
        codegen_errors++;
        return 0;
    }
    /* Each string function operand (e.g. HTOS(x)) is called, then its result is copied to
     * its own scratch cell IMPCSn, so two calls to one function do not share a result. All
     * calls happen before IMPSTR is built, since a callee may build strings itself. */
    int ncalls = 0;
    for (int k = 0; k < n; k++) {
        if (!is_string_fn_call(&parts[k]) && !is_string_fn_spec_name(&parts[k]) && !is_string_addr_call(&parts[k]) && !is_strarr_elem(&parts[k])) continue;
        if (ncalls >= NUM_STR_CALL_CELLS) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "too many string function operands in argument %d of %s\n", i + 1, callee);
            codegen_errors++;
            return 0;
        }
        char cell[16];
        snprintf(cell, sizeof cell, "IMPCS%d", ncalls++);
        str_operand_to_cell(&parts[k], cell);
        parts[k] = name_expr(cell);
    }
    for (int k = 0; k < n; k++) {
        if (!is_str_part(&parts[k])) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "operand %d of argument %d of %s is not a string\n", k + 1, i + 1, callee);
            codegen_errors++;
            return 0;
        }
    }
    build_str("IMPSTR", parts, n);
    return 1;
}

/* ACC = the byte at offset off of string src, reduced to its top byte and stored in cell. */
static void emit_str_byte_cell(const char *src, expr_t off, const char *cell) {
    emit_str_src_byte(src, off);
    emit_insn("ST", "IMPTMP0");
    emit_literal(0xFF000000L);
    emit_insn("AND", "IMPTMP0");   /* keep only the byte's top byte, so words compare as bytes */
    emit_insn("ST", cell);
}

/* dst = len characters of src starting at off (dst is truncated to its capacity).
 * Uses IMPSCN as the length and IMPSCL as the index. */
static void emit_str_range(const char *dst, const char *src, expr_t off, expr_t len) {
    compile_assign("IMPSCN", &len);
    expr_t room = cap_expr(dst);
    expr_t over = make_binop(">", name_expr("IMPSCN"), room);
    char *tl = new_label(), *el = new_label();
    compile_condition(&over, tl, el);
    emit_label(tl);
    compile_assign("IMPSCN", &room);
    emit_label(el);
    expr_t zero = lit_expr(0);
    compile_assign("IMPSCL", &zero);
    char *top = new_label(), *body = new_label(), *done = new_label();
    emit_label(top);
    expr_t more = make_binop("<", name_expr("IMPSCL"), name_expr("IMPSCN"));
    compile_condition(&more, body, done);
    emit_label(body);
    emit_str_src_byte(src, make_binop("+", off, name_expr("IMPSCL")));
    emit_str_dst_byte(dst, name_expr("IMPSCL"));
    expr_t inc = make_binop("+", name_expr("IMPSCL"), lit_expr(1));
    compile_assign("IMPSCL", &inc);
    emit_jump(top);
    emit_label(done);
    expr_t hdr = make_binop("+", make_binop("*", name_expr("IMPSCN"), lit_expr(256)), lit_expr(0x1A));
    compile_load_expr(&hdr);
    emit_store(dst);
}

/* Store a resolution piece in one scratch cell's text: a plain string name is written
 * directly (emit_str_range); a subscripted piece (S(J), or RECY(i)_FIELD) is built
 * into the scratch cell first and then copied into the element, whose counted
 * string sits at base (header word, then the characters).  The scratch cells
 * IMPCS0/IMPCS1 are free by then: the delimiter parts lived in them only until
 * build_str consumed them. */
static void emit_piece_store(expr_t *p, const char *scratch, const char *src, expr_t off, expr_t len) {
    if (p->kind != EX_CALL) {
        emit_str_range(p->name, src, off, len);
        return;
    }
    emit_str_range(scratch, src, off, len);
    expr_t base;
    if (p->field[0]) {
        if (rec_elem_string_addr(p->name, p->field, &p->args[0], &base))
            emit_str_copy_to_elem(scratch, &base);
        return;
    }
    base = make_call1("ADDR", *p);   /* an inline element is its own counted string */
    emit_str_copy_to_elem(scratch, &base);
}

/* S -> A.(D).B as a condition. D is built into IMPSTR, then S is searched left to right:
 * IMPSCK = start of the candidate match, IMPSCO = index within D. On a match A gets the
 * characters before it and B the characters after it, and the condition is true. Without a
 * match the condition is false and nothing changes. A and B may be omitted. */
static void emit_resolve(expr_t *e, const char *true_label, const char *false_label) {
    char srccell[16];
    const char *src;
    expr_t *a = &e->args[0], *d = &e->args[1], *b = &e->args[2];
    if (e->left->kind == EX_NAME) {
        src = e->left->name;
    } else {
        /* An element of a %CONSTSTRING array (PROC(EP) -> ENT.(",").W1...): copied into its
         * own scratch string, so the pieces below read it like a plain string name. */
        if (!is_strarr_elem(e->left) && !is_string_fn_call(e->left) && !is_string_addr_call(e->left)) {
            fprintf(stderr, "imp80: line %d: ", cur_line),
                    fprintf(stderr, "string resolution of a value that is not a string\n");
            codegen_errors++;
            return;
        }
        str_operand_to_cell(e->left, "IMPCSR");
        snprintf(srccell, sizeof srccell, "%s", "IMPCSR");
        src = srccell;
    }
    if (!is_string_name(src) && !is_rec_string_name(src) && !is_ptr_string_field(src)) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "string resolution of '%s', which is not a string\n", src);
        codegen_errors++;
        return;
    }
    expr_t *pieces[2] = { a, b };
    for (int k = 0; k < 2; k++) {
        if (!pieces[k]->name[0]) continue;
        if (pieces[k]->kind == EX_CALL) {
            /* a subscripted piece (S(J) etc.): a %STRING array element or a %STRING
             * field of a record-array element -- stored through a scratch cell */
            if (!is_rec_arr_string_field(pieces[k]) && !find_string_array(pieces[k]->name)) {
                fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "'%s(i)' in string resolution of %s is not a string element.\n", pieces[k]->name, src);
                codegen_errors++;
                return;
            }
            continue;
        }
        if (!is_string_name(pieces[k]->name) && !is_rec_string_name(pieces[k]->name) &&
            !is_ptr_string_field(pieces[k]->name)) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "'%s' in string resolution of %s is not a string\n", pieces[k]->name, src);
            codegen_errors++;
            return;
        }
    }
    if (a->name[0] && b->name[0] && strcmp(a->name, src) == 0 && strcmp(b->name, src) == 0) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "string resolution of %s cannot store both pieces into %s\n", src, src);
        codegen_errors++;
        return;
    }
    expr_t parts[MAX_STR_PARTS];
    expr_t tmp = *d;
    int n = collect_str_parts(&tmp, parts, 0);
    if (n > MAX_STR_PARTS) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "too many operands in the delimiter of the resolution of %s\n", src);
        codegen_errors++;
        return;
    }
    for (int k = 0; k < n; k++) {
        if (!is_str_part(&parts[k]) && !is_strarr_elem(&parts[k]) && !is_string_addr_call(&parts[k]) && !is_string_fn_call(&parts[k])) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "the delimiter of the resolution of %s has a non-string operand\n", src);
            codegen_errors++;
            return;
        }
    }
    /* a %CONSTSTRING array element is copied into its own scratch cell first */
    for (int k = 0; k < n && k < NUM_STR_CALL_CELLS; k++) {
        if (is_strarr_elem(&parts[k]) || is_string_addr_call(&parts[k]) || is_string_fn_call(&parts[k])) {
            char cell[16];
            snprintf(cell, sizeof cell, "IMPCS%d", k);
            str_operand_to_cell(&parts[k], cell);
            parts[k] = name_expr(cell);
        }
    }
    build_str("IMPSTR", parts, n);

    expr_t zero = lit_expr(0);
    compile_assign("IMPSCK", &zero);
    char *top = new_label(), *init = new_label(), *inner = new_label(), *cmp = new_label();
    char *eq = new_label(), *next = new_label(), *found = new_label(), *fail = new_label();
    emit_label(top);
    expr_t past = make_binop(">",
        make_binop("+", name_expr("IMPSCK"), make_call1("LENGTH", name_expr("IMPSTR"))),
        make_call1("LENGTH", name_expr(src)));
    compile_condition(&past, fail, init);
    emit_label(init);
    compile_assign("IMPSCO", &zero);
    emit_label(inner);
    expr_t more = make_binop("<", name_expr("IMPSCO"), make_call1("LENGTH", name_expr("IMPSTR")));
    compile_condition(&more, cmp, found);
    emit_label(cmp);
    emit_str_byte_cell(src, make_binop("+", name_expr("IMPSCK"), name_expr("IMPSCO")), "IMPSCB");
    emit_str_byte_cell("IMPSTR", name_expr("IMPSCO"), "IMPSCL");
    expr_t same = make_binop("==", name_expr("IMPSCB"), name_expr("IMPSCL"));
    compile_condition(&same, eq, next);
    emit_label(eq);
    expr_t j1 = make_binop("+", name_expr("IMPSCO"), lit_expr(1));
    compile_assign("IMPSCO", &j1);
    emit_jump(inner);
    emit_label(next);
    expr_t i1 = make_binop("+", name_expr("IMPSCK"), lit_expr(1));
    compile_assign("IMPSCK", &i1);
    emit_jump(top);

    /* The piece that is the source itself is written last: the other piece reads the
     * source's original length and text, and a forward copy into the source is safe. */
    emit_label(found);
    int a_first = !(a->name[0] && strcmp(a->name, src) == 0);
    for (int pass = 0; pass < 2; pass++) {
        int do_a = (pass == 0) == (a_first != 0);
        if (do_a) {
            if (a->name[0])
                emit_piece_store(a, "IMPCS0", src, lit_expr(0), name_expr("IMPSCK"));
        } else if (b->name[0]) {
            expr_t off = make_binop("+", name_expr("IMPSCK"), make_call1("LENGTH", name_expr("IMPSTR")));
            emit_piece_store(b, "IMPCS1", src, off, make_binop("-", make_call1("LENGTH", name_expr(src)), off));
        }
    }
    if (e->more) compile_condition(e->more, true_label, false_label); /* the next link of a chain */
    else emit_jump(true_label);
    emit_label(fail);
    emit_jump(false_label);
}

/* S = A.B.C ... (also S = A). When a piece is S itself, the pieces are built into the
 * IMPSTR scratch string first and then copied into S, so every piece is read unchanged. */
static void compile_str_concat(const char *lhs, expr_t *rhs) {
    expr_t parts[MAX_STR_PARTS];
    int n = collect_str_parts(rhs, parts, 0);
    if (n > MAX_STR_PARTS) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "too many operands in the assignment to string %s\n", lhs);
        codegen_errors++;
        return;
    }
    /* Each string function operand is called and its result copied to its own cell
     * (see concat_to_scratch), so two calls to one function do not share a result. */
    int ncalls = 0;
    for (int i = 0; i < n; i++) {
        if (!is_string_fn_call(&parts[i]) && !is_string_addr_call(&parts[i]) && !is_strarr_elem(&parts[i]) &&
            !is_rec_arr_string_field(&parts[i])) continue;
        if (ncalls >= NUM_STR_CALL_CELLS) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "too many string function operands in the assignment to string %s\n", lhs);
            codegen_errors++;
            return;
        }
        char cell[16];
        snprintf(cell, sizeof cell, "IMPCS%d", ncalls++);
        str_operand_to_cell(&parts[i], cell);
        parts[i] = name_expr(cell);
    }
    int self = 0;
    for (int i = 0; i < n; i++) {
        if (!is_str_part(&parts[i])) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "operand %d of the assignment to string %s is not a string (kind %d, name %s)\n", i + 1, lhs, parts[i].kind, (parts[i].kind == EX_NAME || parts[i].kind == EX_CALL) ? parts[i].name : "-");
            codegen_errors++;
            return;
        }
        if (parts[i].kind == EX_NAME && strcmp(parts[i].name, lhs) == 0) self = 1;
    }
    long cap = string_cap_of(lhs);
    if (!self) {
        build_str(lhs, parts, n);
        return;
    }
    if (cap > STR_SCRATCH_CAP) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "string %s is longer than %d and cannot be its own operand\n", lhs, STR_SCRATCH_CAP);
        codegen_errors++;
        return;
    }
    build_str("IMPSTR", parts, n);
    expr_t copy = name_expr("IMPSTR");
    build_str(lhs, &copy, 1);
}

static int is_long_expr(expr_t *e) {
    if (e->kind == EX_NAME) return is_long_scalar(e->name) || byname_kind(e->name) == 2;
    if (e->kind == EX_CALL) {
        if (e->field[0]) return 0;
        const routine_sig_t *g = find_sig(e->name);
        if (g && g->isfn && g->islong) return 1;
        if (e->nargs != 1) return 0;
        return strcasecmp(e->name, "LENGTHENI") == 0 || is_long_arrayname(e->name);
    }
    if (e->kind == EX_BINOP) return is_long_expr(e->left) || is_long_expr(e->right);
    return 0;
}

/* ACC (32 bits) -> ACC_HI:ACC, zero-extended, ACS = 2. */
static void widen_acc_zx(void) {
    char t[16], th[16];
    snprintf(t, sizeof t, "IMPQ%d", qdepth);
    snprintf(th, sizeof th, "IMPQ%dH", qdepth);
    emit_insn("ST", t);
    emit_literal(0);
    emit_insn("ST", th);
    emit_insn("LSD", t);
}

/* 64-bit literal -> ACC_HI:ACC, ACS = 2. */
static void compile_lit64(long v) {
    char t[16], th[16];
    unsigned long u = (unsigned long)v;
    snprintf(t, sizeof t, "IMPQ%d", qdepth);
    snprintf(th, sizeof th, "IMPQ%dH", qdepth);
    /* emit_literal, not a bare LSS: LSS only takes an 18-bit literal */
    emit_literal((long)(u & 0xFFFFFFFFul));
    emit_insn("ST", t);
    emit_literal((long)((u >> 32) & 0xFFFFFFFFul));
    emit_insn("ST", th);
    emit_insn("LSD", t);
}

/* 64-bit shift by a run-time count.  The value is staged in IMPQ<d> first, so the
 * count expression (which may use ACC and the 32-bit temps) cannot clobber it.  USH
 * reads its count from memory (low 7 bits, signed), so the count goes to IMPSHC. */
static void compile_var_shift64(expr_t *left, expr_t *count, int right_shift) {
    if (qdepth >= MAX_QTEMPS) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "64-bit expression nested too deeply\n");
        codegen_errors++;
        return;
    }
    int d = qdepth;
    char t[16];
    snprintf(t, sizeof t, "IMPQ%d", d);
    qdepth = d + 1;
    compile_expr64(left);
    emit_insn("ST", t);
    compile_expr(count);                    /* ACC = count (32 bits) */
    if (right_shift) {
        emit_insn("ST", "IMPSHC");
        emit_literal(0);
        emit_insn("ISB", "IMPSHC");      /* ACC = -count: negative USH is a right shift */
    }
    emit_insn("ST", "IMPSHC");
    emit_insn("LSD", t);
    emit_insn("USH", "IMPSHC");
    qdepth = d;
}

/* x <- LONG expr: keep only the low 32 bits.  ST.L at ACS = 2 writes both words of the
 * IMPQ pair, and LSS.L reads back the ACC word, which holds the low half. */
static void compile_trunc32(expr_t *e) {
    if (qdepth >= MAX_QTEMPS) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "64-bit expression nested too deeply\n");
        codegen_errors++;
        return;
    }
    char t[16];
    snprintf(t, sizeof t, "IMPQ%d", qdepth);
    qdepth++;
    compile_expr64(e);
    qdepth--;
    emit_insn("ST", t);
    emit_insn("LSS", t);
}

/* Compile e as a 64-bit value in ACC_HI:ACC (ACS = 2).  Leaves are 32-bit and are
 * widened by zero-extension; operators work on the full 64 bits. */
/* 64-bit integer division (//), truncating toward zero.  Entry: dividend in ACC_HI:ACC,
 * divisor in the IMPQ cell named by divisor.  Exit: quotient in ACC_HI:ACC, ACS = 2.
 * Restoring shift-subtract over 64 iterations on magnitudes.  The remainder R stays
 * below |divisor| < 2^63 (the divisor magnitude must be < 2^63), so R2 = 2R + bit fits
 * in 64 bits; R2 >= divisor is decided by its top bit (overflow) or the sign of R2 - B. */
/* JAF on ACC != 0: mask X'4' (emit_jaf's X'B' tests DR length, not ACC). */
static void emit_jaf_acc(const char *label) {
    char *tramp = new_label();
    char *skip = new_label();
    char buf[64];
    snprintf(buf, sizeof buf, "%s,X'4'", tramp);
    emit_insn("JAF", buf);
    snprintf(buf, sizeof buf, "%s", skip);
    emit_insn("J", buf);
    emit_label(tramp);
    emit_jump(label);
    emit_label(skip);
    free(tramp);
    free(skip);
}

static void emit_div64(const char *divisor) {
    char *lpa = new_label(), *lpb = new_label(), *lloop = new_label(), *lsub = new_label();
    char *lnext = new_label(), *lp2 = new_label(), *ldone = new_label();
    /* |dividend| into IMPDA; IMPDSA = its sign */
    emit_insn("ST", "IMPDA");
    emit_insn("LSD", "IMPDA");
    emit_insn("USH", "-63");
    emit_insn("ST", "IMPDSA");
    emit_insn("LSD", "IMPDSA");
    emit_jat(lpa);
    emit_insn("LSD", "IMPDZ");
    emit_insn("ISB", "IMPDA");
    emit_insn("ST", "IMPDA");
    emit_label(lpa);
    /* |divisor| into IMPDB; IMPDSB = its sign */
    emit_insn("LSD", divisor);
    emit_insn("ST", "IMPDB");
    emit_insn("USH", "-63");
    emit_insn("ST", "IMPDSB");
    emit_insn("LSD", "IMPDSB");
    emit_jat(lpb);
    emit_insn("LSD", "IMPDZ");
    emit_insn("ISB", "IMPDB");
    emit_insn("ST", "IMPDB");
    emit_label(lpb);
    /* quotient sign = sign(A) + sign(B) - 1 == 0 */
    emit_insn("LSS", "IMPDSA");
    emit_insn("IAD", "IMPDSB");
    emit_insn("ST", "IMPDSS");
    /* R = 0, Q = 0, count = 64 */
    emit_insn("LSD", "IMPDZ");
    emit_insn("ST", "IMPDR");
    emit_insn("ST", "IMPDQ");
    emit_insn("LSS", "X'00000040'");
    emit_insn("ST", "IMPDC");
    emit_label(lloop);
    /* bit = top bit of A; A <<= 1 */
    emit_insn("LSD", "IMPDA");
    emit_insn("USH", "-63");
    emit_insn("ST", "IMPDT");
    emit_insn("LSD", "IMPDA");
    emit_insn("USH", "1");
    emit_insn("ST", "IMPDA");
    /* R2 = 2R + bit; IMPDO = top bit of R2 (R2 >= 2^63) */
    emit_insn("LSD", "IMPDR");
    emit_insn("USH", "1");
    emit_insn("IAD", "IMPDT");
    emit_insn("ST", "IMPDR");
    emit_insn("LSD", "IMPDR");
    emit_insn("USH", "-63");
    emit_insn("ST", "IMPDO");
    /* Q <<= 1 */
    emit_insn("LSD", "IMPDQ");
    emit_insn("USH", "1");
    emit_insn("ST", "IMPDQ");
    /* T2 = R2 - B; subtract if overflow or T2 >= 0 */
    emit_insn("LSD", "IMPDR");
    emit_insn("ISB", "IMPDB");
    emit_insn("ST", "IMPDT2");
    emit_insn("LSS", "IMPDO");
    emit_jaf_acc(lsub);
    emit_insn("LSD", "IMPDT2");
    emit_insn("USH", "-63");
    emit_jat(lsub);
    emit_jump(lnext);
    emit_label(lsub);
    emit_insn("LSD", "IMPDT2");
    emit_insn("ST", "IMPDR");
    emit_insn("LSD", "IMPDQ");
    emit_insn("OR", "IMPDONE");
    emit_insn("ST", "IMPDQ");
    emit_label(lnext);
    /* count--; loop while nonzero */
    emit_insn("LSS", "IMPDC");
    emit_insn("ISB", "IMPDONE");
    emit_insn("ST", "IMPDC");
    emit_jaf_acc(lloop);
    /* quotient is negative iff the signs differ (sum == 1) */
    emit_insn("LSS", "IMPDSS");
    emit_insn("ISB", "IMPDONE");
    emit_jaf_acc(lp2);
    emit_insn("LSD", "IMPDZ");
    emit_insn("ISB", "IMPDQ");
    emit_jump(ldone);
    emit_label(lp2);
    emit_insn("LSD", "IMPDQ");
    emit_label(ldone);
}

static void compile_expr64(expr_t *e) {
    if (e->kind == EX_INTEGER) {
        compile_lit64(e->ival);
        return;
    }
    if (e->kind == EX_CALL && !e->field[0] && e->nargs == 1) {
        if (strcasecmp(e->name, "LENGTHENI") == 0) {
            if (is_long_expr(&e->args[0])) {
                fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "LENGTHENI needs a 32-bit argument\n");
                codegen_errors++;
                return;
            }
            compile_expr(&e->args[0]);
            widen_acc_zx();
            return;
        }
        if (strcasecmp(e->name, "LONGINTEGER") == 0) {
            /* LONGINTEGER(addr): the 64-bit value at addr, the load half of the store above */
            emit_integer_base(&e->args[0], 8);
            emit_insn("LSD", "(DR+B)");
            return;
        }
        if (is_long_arrayname(e->name)) {
            expr_t idx = e->args[0];
            emit_elem_base_sz(e->name, &idx, 8);
            emit_insn("LSD", "(DR+B)");
            return;
        }
    }
    if (e->kind == EX_CALL && !e->field[0]) {
        const routine_sig_t *g = find_sig(e->name);
        if (g && g->isfn && g->islong) {
            /* compile_call_expr loads the 64-bit NAME_RESULT with LSS.L; LSD here so
             * that ACC_HI:ACC holds the full value, the same as a long array element. */
            frame_push();
            compile_call_with_args(e->name, e->args, e->nargs);
            emit_string_copy_out(e->name, e->args, e->nargs);
            frame_pop();
            char rv[2 * MAX_IDENT + 16];
            snprintf(rv, sizeof rv, "%s_RESULT", e->name);
            emit_insn("LSD", rv);
            return;
        }
    }
    if (e->kind == EX_NAME && byname_kind(e->name) == 2) {
        check_known(e->name);
        emit_byname_dr(e->name, 8);
        emit_insn("LSD", "(DR+B)");
        return;
    }
    if (e->kind == EX_NAME && is_long_scalar(e->name)) {
        check_known(e->name);
        emit_insn("LSD", res_name(e->name));
        return;
    }
    if (e->kind == EX_NAME || e->kind == EX_CALL) {
        compile_expr(e);
        widen_acc_zx();
        return;
    }
    if (e->kind != EX_BINOP) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "unsupported 64-bit (LONG) operand\n");
        codegen_errors++;
        return;
    }
    const char *op = e->op;
    if (strcmp(op, "<<") == 0 || strcmp(op, ">>") == 0) {
        long k0 = 0;
        if (!eval_const(e->right, &k0)) {
            compile_var_shift64(e->left, e->right, strcmp(op, ">>") == 0);
            return;
        }
    }
    if (strcmp(op, ">>") == 0) {
        /* USH takes a signed 7-bit count; a negative count is a logical right shift */
        long k = 0;
        if (!eval_const(e->right, &k) || k < 0 || k > 63) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "64-bit shift count must be a constant 0..63\n");
            codegen_errors++;
            return;
        }
        compile_expr64(e->left);
        char buf[16];
        snprintf(buf, sizeof buf, "-%ld", k);
        emit_insn("USH", buf);
        return;
    }
    if (strcmp(op, "<<") == 0) {
        long k = 0;
        if (!eval_const(e->right, &k) || k < 0 || k > 63) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "64-bit shift count must be a constant 0..63\n");
            codegen_errors++;
            return;
        }
        compile_expr64(e->left);
        char buf[16];
        snprintf(buf, sizeof buf, "%ld", k);
        emit_insn("USH", buf);
        return;
    }
    if (strcmp(op, "//") == 0) {
        if (qdepth >= MAX_QTEMPS) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "64-bit expression nested too deeply\n");
            codegen_errors++;
            return;
        }
        /* divisor staged in IMPQ<d>, dividend computed into ACC */
        int d = qdepth;
        char t[16];
        snprintf(t, sizeof t, "IMPQ%d", d);
        qdepth = d + 1;
        compile_expr64(e->right);
        emit_insn("ST", t);
        compile_expr64(e->left);
        emit_div64(t);
        qdepth = d;
        return;
    }
    if (strcmp(op, "**") == 0 || strcmp(op, "****") == 0) {
        compile_pow(e->left, e->right, 1);
        return;
    }
    const char *mn = strcmp(op, "+") == 0 ? "IAD" : strcmp(op, "-") == 0 ? "ISB"
                   : strcmp(op, "&") == 0 ? "AND" : strcmp(op, "!") == 0 ? "OR"
                   : strcmp(op, "!!") == 0 || strcmp(op, "^") == 0 ? "NEQ"
                   : strcmp(op, "*") == 0 ? "IMY" : NULL;
    if (!mn) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "operator '%s' is not supported on 64-bit (LONG) operands\n", op);
        codegen_errors++;
        return;
    }
    if (qdepth >= MAX_QTEMPS) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "64-bit expression nested too deeply\n");
        codegen_errors++;
        return;
    }
    /* right operand is staged in IMPQ<d>, then the left is computed and the op reads it */
    int d = qdepth;
    char t[16];
    snprintf(t, sizeof t, "IMPQ%d", d);
    qdepth = d + 1;
    compile_expr64(e->right);
    emit_insn("ST", t);
    compile_expr64(e->left);
    emit_insn(mn, t);
    qdepth = d;
}

/* DR+B addresses the 32-bit word at the address held in addr: the address is put
 * in a descriptor (IMPIDS) and loaded with LD, as for pointer records.  Clobbers ACC. */
static void emit_integer_base(expr_t *addr, long size) {
    compile_load_expr(addr);                /* ACC = address */
    emit_insn("ST", "IMPIDSH");           /* descriptor word 1: address */
    emit_literal(0x58000000L | size);       /* descriptor word 0: type and bound */
    emit_insn("ST", "IMPIDS");
    emit_ptr_base("IMPIDS", 0, size);      /* B = 0, DR = descriptor, TB = size bytes */
}

/* ACC = the address of target. LDA and LDRL leave the address in DR, not ACC, and
 * LD/LSS of the label read the label's contents. So the assembler's WORD stores the
 * address itself: it sits in the code stream after a jump over it, 8-byte aligned,
 * and LSS reads it back. */
/* A plain symbol name, as opposed to a generated code label (L<n>) or an expression
 * such as "IMPSTR+4" that the assembler evaluates itself. */
static int plain_label_name(const char *s) {
    if (!s || !*s) return 0;
    if (!(isalpha((unsigned char)*s) || *s == '_')) return 0;
    for (const char *p = s; *p; p++)
        if (!(isalnum((unsigned char)*p) || *p == '_')) return 0;
    if (s[0] == 'L' && isdigit((unsigned char)s[1])) return 0;   /* generated code label */
    return 1;
}

static void emit_addr_of(const char *target) {
    /* A WORD in a literal pool names a cell of this module or of another one.  For a
     * name this module does not define -- a record or routine that lives elsewhere --
     * the target must be declared EXTRN, or asm2900 rejects the word as an undefined
     * name and nothing links it (b03user's R3_P and STRING pools). */
    if (plain_label_name(target) && !is_known(target) && !find_sym(target) &&
        !find_sig(target) && !is_defined_routine(target))
        add_extern(target);
    char *skip = new_label();
    char *word = new_label();
    emit_insn("J", skip);
    out_write("       ALIGNW\n");
    emit_label(word);
    out_writef("       WORD %s\n", target);
    emit_label(skip);
    emit_insn("LSS", word);
    free(skip);
    free(word);
}

/* ACC holds an address; ACC := the word at that address.  DR is built from it the
 * same way emit_dr_at_addr_cell builds it from a cell (LDA loads the operand's
 * contents into DR). */
static void emit_word_at_acc(void) {
    globals_dr_invalidate();
    last_cell_reset();
    emit_insn("ST", "IMPIDSH");
    emit_insn("LSS", "X'0'");
    emit_insn("ST", "IMPELI");
    emit_insn("LB", "IMPELI");            /* B = 0 */
    emit_insn("LDA", "IMPIDSH");
    emit_insn("LDTB", "X'58000004'");       /* TB = one word */
    emit_insn("LSS", "(DR+B)");
}

/* ACC = the address of a record: of the record NAME itself (R, P or a %NAME
 * parameter) or of a record field reached through it (R_F, P_F, R_F_G ...).  A
 * record field is stored inline, so each step adds the field's byte offset; a
 * %NAME field is followed to the record its descriptor names, which is the address
 * word of the descriptor (offset + 4).  Returns 1 if NAME is a record or a record
 * field, 0 otherwise.  Used by RECORD(x) and by NAME==FIELD/RECORD, where a pointer
 * takes a record's address (e.g. REQ==T_REQ in the tape module). */
static int emit_rec_addr(const char *name) {
    char cur[2 * MAX_IDENT + 2];
    long foff[8];
    int fptr[8], nstep = 0;
    snprintf(cur, sizeof cur, "%s", name);
    /* Walk from NAME up to the record that holds it: the fields are collected
     * innermost first, so they are applied to the base in reverse order. */
    for (int hop = 0; hop < 8; hop++) {
        int parent = -1;
        long off = 0;
        int ptr = 0;
        for (int i = nrinsts - 1; i >= 0 && parent < 0; i--) {
            size_t len = strlen(rinsts[i].name);
            if (rinsts[i].count != 1) continue;
            if (strncmp(cur, rinsts[i].name, len) != 0 || cur[len] != '_') continue;
            const rfmt_t *f = &rfmts[rinsts[i].fmt];
            for (int k = 0; k < f->nfields; k++) {
                const rfield_t *fl = &f->fields[k];
                if (strcmp(fl->name, cur + len + 1) != 0) continue;
                if (fl->rfmt < 0 || fl->count != 1) return 0;   /* not a scalar record field */
                parent = i;
                off = fl->offset + (fl->ptr ? 4 : 0);           /* a %NAME field: its address word */
                ptr = fl->ptr;
                break;
            }
        }
        if (parent < 0) break;
        foff[nstep] = off;
        fptr[nstep] = ptr;
        nstep++;
        snprintf(cur, sizeof cur, "%s", rinsts[parent].name);
    }
    int ri = -1;
    for (int i = nrinsts - 1; i >= 0 && ri < 0; i--)
        if (rinsts[i].count == 1 && strcmp(rinsts[i].name, cur) == 0) ri = i;
    if (ri < 0) return 0;
    char lab[2 * MAX_IDENT + 40];
    if (rinsts[ri].ptr == 1) {
        snprintf(lab, sizeof lab, "%s+4", res_plain(rinsts[ri].name));
        emit_insn("LSS", lab);              /* the record the pointer names */
    } else if (rinsts[ri].ptr == 2 || rinsts[ri].arrparam) {
        emit_insn("LSS", res_plain(rinsts[ri].name));  /* the address the cell holds */
    } else {
        emit_addr_of(res_plain(rinsts[ri].name));
    }
    for (int i = nstep - 1; i >= 0; i--) {
        if (foff[i]) {
            char buf[32];
            snprintf(buf, sizeof buf, "X'%lX'", (unsigned long)foff[i]);
            emit_insn("IAD", buf);            /* ACC = the field's address */
        }
        if (fptr[i]) emit_word_at_acc();      /* a %NAME field: the record it names */
    }
    return 1;
}

/* ACC = an address: of a record (or one of its fields), of a record-array element,
 * or of a variable that already holds one (RECORD(x) and P==x). */
/* REC_FIELD(i) where FIELD is a %RECORD(...)%ARRAY field of the single record REC:
 * the element is itself a record, so its value is its address, REC's address + the
 * field's offset + (i - lo) * element size.  The lexer folds the name into one
 * token, so it is split back the way split_rec_array_field does.  Returns 1 when e
 * has that shape, with ACC = the element address. */
static int emit_nested_rec_elem_addr(const expr_t *e) {
    if (e->kind != EX_CALL || e->field[0] || e->nargs != 1) return 0;
    for (int i = nrinsts - 1; i >= 0; i--) {
        if (rinsts[i].count != 1) continue;
        size_t len = strlen(rinsts[i].name);
        if (strncmp(e->name, rinsts[i].name, len) != 0 || e->name[len] != '_') continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++) {
            const rfield_t *fd = &f->fields[k];
            if (fd->rfmt < 0 || strcmp(fd->name, e->name + len + 1) != 0) continue;
            long cnt = fd->count > 0 ? fd->count : 1;
            if (cnt <= 1) return 0;
            long esize = fd->size / cnt;
            emit_rec_addr(rinsts[i].name);              /* ACC = the record's address */
            emit_insn("ST", "IMPIDSH");
            expr_t off = make_binop("+", lit_expr(fd->offset),
                                    make_binop("*", sub_lo(e->args[0], fd->lo), lit_expr(esize)));
            compile_load_expr(&off);                    /* ACC = byte offset in the record */
            emit_insn("IAD", "IMPIDSH");             /* ACC = the element's address */
            return 1;
        }
    }
    return 0;
}

static void compile_addr_of_expr(expr_t *e) {
    if (is_rec_elem_expr(e)) compile_addr_expr(e);
    else if (e->kind == EX_CALL && e->field[0] && e->nargs == 1) compile_addr_expr(e);
    /* ADDR(U(i)) of a %STRING(n)%ARRAY element: the element's own address, not its value.
     * Without this branch the element was evaluated as a string into a scratch cell, so a
     * store through the address wrote into that cell and the element stayed empty. */
    else if (e->kind == EX_CALL && !e->field[0] && is_strarr_elem(e))
        compile_addr_expr(e);
    else if (emit_nested_rec_elem_addr(e)) ;
    else if (e->kind == EX_NAME && !e->field[0] && emit_rec_addr(e->name)) ;
    else compile_load_expr(e);
}

/* DR = descriptor for the address (label + ACC) with a size-byte transfer, B = 0.
 * ACC holds the byte offset from label on entry; LDA would load the label's contents
 * (see the emulator's op_lda), so the address is built from the WORD as ADDR does. */
static void emit_label_elem_dr(const char *label, int size) {
    globals_dr_invalidate();
    char buf[32];
    emit_insn("ST", "IMPELI");
    if (is_arrparam_label(label)) emit_insn("LSS", label);  /* ACC = base address held in the cell */
    else emit_addr_of(label);               /* ACC = label address */
    emit_insn("IAD", "IMPELI");          /* ACC = element address */
    emit_insn("ST", "IMPIDSH");          /* word holding the element address */
    emit_insn("LSS", "X'0'");
    emit_insn("ST", "IMPELI");
    emit_insn("LB", "IMPELI");           /* B = 0 */
    emit_insn("LDA", "IMPIDSH");           /* DR low half = element address (as imp8004: LDA X+4) */
    /* the transfer is the field's own size: the address already includes the field
     * offset, so widening to a word would move the field off the top of the transfer
     * and the callers' shift would land the value in the neighbouring field */
    long tb = size;
    snprintf(buf, sizeof buf, "X'%08lX'", 0x58000000UL | (unsigned long)tb);
    emit_insn("LDTB", buf);                /* DR high half = type, TB = size bytes */
}

/* ADDR(x): the address of a name, or of an element of an array (label + index*size). */
static void compile_addr_expr(expr_t *a) {
    if (a->kind == EX_NAME && !a->field[0]) {
        /* ADDR(P_FIELD) of a pointer-held field: the record address is the pointer's
         * address word, plus the field offset. */
        char plab[2 * MAX_IDENT + 40];
        long poff = 0, psz = 0;
        int pisptr = 0;
        if (ptr_field(a->name, plab, sizeof plab, &poff, &psz, &pisptr) && !pisptr) {
            char lab[2 * MAX_IDENT + 48];
            snprintf(lab, sizeof lab, "%s+4", plab);
            emit_insn("LSS", lab);            /* ACC = address the pointer holds */
            emit_insn("ST", "IMPELV");        /* keep it: loading the offset clobbers ACC */
            emit_literal(poff);
            emit_insn("ST", "IMPELI");
            emit_insn("LSS", "IMPELV");
            emit_insn("IAD", "IMPELI");
            return;
        }
        if (byname_kind(a->name) || is_arrparam_name(a->name)) emit_insn("LSS", res_name(a->name));  /* already an address */
        else emit_addr_of(res_name(a->name));
        return;
    }
    if (is_rec_single_string_arr(a)) {
        /* ADDR(REC_FIELD(i)): record base + field offset + (i - lo) * element size */
        const rinst_t *ri = NULL;
        const rfield_t *fd = NULL;
        for (int i = nrinsts - 1; i >= 0 && !ri; i--) {
            if (rinsts[i].count != 1) continue;
            size_t len = strlen(rinsts[i].name);
            if (strncmp(a->name, rinsts[i].name, len) != 0 || a->name[len] != '_') continue;
            const rfmt_t *f = &rfmts[rinsts[i].fmt];
            for (int k = 0; k < f->nfields && !fd; k++)
                if (f->fields[k].str && strcmp(f->fields[k].name, a->name + len + 1) == 0) { fd = &f->fields[k]; ri = &rinsts[i]; }
        }
        long esize = fd->size / fd->count;
        expr_t off = make_binop("+", lit_expr(fd->offset),
                                make_binop("*", sub_lo(a->args[0], fd->lo), lit_expr(esize)));
        compile_load_expr(&off);
        emit_insn("ST", "IMPELI");
        emit_addr_of(res_name(ri->name));
        emit_insn("IAD", "IMPELI");
        return;
    }
    if (a->kind == EX_CALL && !a->field[0] && is_strarr_elem(a)) {
        /* ADDR(NAME(i)) of a %STRING(n)%ARRAY: the element's own address (inline elements) or
         * the table slot (a literal array's slot holds the descriptor's address).  2-D uses the
         * same flat index as the element loads: (i - lo) * dim2 + (j - lo2). */
        const strarr_t *sa = find_string_array(a->name);
        expr_t idx = sa->ndims == 2
            ? make_binop("+",
                         make_binop("*", sub_lo(a->args[0], sa->lo), lit_expr(sa->dim2)),
                         sub_lo(a->args[1], sa->lo2))
            : sub_lo(a->args[0], sa->lo);
        expr_t off = make_binop("*", idx, lit_expr(strarr_stride(sa)));
        compile_load_expr(&off);
        emit_insn("ST", "IMPELI");
        emit_addr_of(res_name(a->name));
        emit_insn("IAD", "IMPELI");
        return;
    }
    int rix = -1;   /* the record array NAME(i), if NAME is one */
    for (int i = nrinsts - 1; i >= 0 && rix < 0; i--)
        if (strcmp(rinsts[i].name, a->name) == 0 && rinsts[i].count != 1) rix = i;
    if (a->kind == EX_CALL && !a->field[0] && a->nargs == 1 && rix >= 0) {
        /* ADDR(R(i)) of a record array: base + (i - lo) * record size */
        expr_t off = make_binop("*", sub_rec_lo(a->args[0], &rinsts[rix]), lit_expr(rfmts[rinsts[rix].fmt].size));
        compile_load_expr(&off);
        emit_insn("ST", "IMPELI");
        if (rinsts[rix].arrparam) emit_insn("LSS", res_name(a->name));
        else emit_addr_of(res_name(a->name));
        emit_insn("IAD", "IMPELI");
        return;
    }
    sym_t *asym = find_sym(a->name);
    /* ndims 0 is a one-dimensional array made by an alias (NAME==ARRAY(...)) or an
     * array name; reads of NAME(i) already treat it as one-dimensional. */
    int sym_array = asym && asym->kind == SYM_ARRAY && asym->ndims <= 1;
    if (a->kind == EX_CALL && !a->field[0] && a->nargs == 1 && (sym_array || is_arrayname_const(a->name))) {
        int shift = elem_bytes(a->name) == 8 ? 3 : elem_bytes(a->name) == 2 ? 1 : 2;
        sym_t *asub = find_sym(a->name);
        expr_t idx = sub_lo(a->args[0], (asub && asub->kind == SYM_ARRAY) ? asub->lo[0] : 0);
        compile_load_expr(&idx);
        char buf[8];
        snprintf(buf, sizeof buf, "%d", shift);
        emit_insn("USH", buf);              /* ACC = index * element size */
        emit_insn("ST", "IMPELI");
        emit_addr_of(res_name(a->name));    /* ACC = array address */
        emit_insn("IAD", "IMPELI");          /* ACC = address + offset */
        return;
    }
    /* NAME(i,j) of a two-dimensional array: element index as in the read path, then as above. */
    if (a->kind == EX_CALL && !a->field[0] && a->nargs == 2 && asym && asym->kind == SYM_ARRAY && asym->ndims == 2) {
        expr_t col = make_binop("*", sub_lo(a->args[1], asym->lo[1]), lit_expr(asym->dim[0]));
        expr_t idx = make_binop("+", sub_lo(a->args[0], asym->lo[0]), col);
        compile_load_expr(&idx);
        emit_insn("USH", "2");              /* ACC = index * element size */
        emit_insn("ST", "IMPELI");
        emit_addr_of(res_name(a->name));    /* ACC = array address */
        emit_insn("IAD", "IMPELI");
        return;
    }
    /* NAME(i) of a record array: address = base + (i - lo) * record size. */
    int ri = -1;
    for (int i = nrinsts - 1; i >= 0 && ri < 0; i--)
        if (strcmp(rinsts[i].name, a->name) == 0) ri = i;
    if (a->kind == EX_CALL && !a->field[0] && a->nargs == 1 && ri >= 0 && rinsts[ri].count != 1) {
        expr_t off = make_binop("*", sub_rec_lo(a->args[0], &rinsts[ri]), lit_expr(rfmts[rinsts[ri].fmt].size));
        compile_load_expr(&off);
        emit_insn("ST", "IMPELI");
        emit_addr_of(res_name(a->name));
        emit_insn("IAD", "IMPELI");
        return;
    }
    /* NAME_FIELD(i) where FIELD is an array field of a record instance: address =
     * field address + (i - lo) * element size. */
    if (!a->field[0] && a->kind == EX_CALL && a->nargs == 1) {
        for (int i = nrinsts - 1; i >= 0; i--) {
            const char *rn = rinsts[i].name;
            size_t rlen = strlen(rn);
            if (rinsts[i].count != 1 || strncmp(a->name, rn, rlen) != 0 || a->name[rlen] != '_') continue;
            const char *fname = a->name + rlen + 1;
            const rfmt_t *f = &rfmts[rinsts[i].fmt];
            for (int k = 0; k < f->nfields; k++) {
                if (strcmp(f->fields[k].name, fname) != 0 || f->fields[k].count <= 1) continue;
                long esz = f->fields[k].size / f->fields[k].count;
                expr_t off = make_binop("*", sub_lo(a->args[0], f->fields[k].lo), lit_expr(esz));
                compile_load_expr(&off);
                char full[2 * MAX_IDENT + 2];
                snprintf(full, sizeof full, "%s", a->name);
                emit_insn("ST", "IMPELI");
                emit_addr_of(res_name(full));       /* ACC = field address */
                emit_insn("IAD", "IMPELI");      /* ACC = address + offset */
                return;
            }
        }
    }
    /* NAME(i)_FIELD(j)_SUB... of a record array: the element's address with the further
     * field segments added (FEPS(FE)_FEP DETAILS(PROTOCOL)_OUTPUT CURSOR). */
    if (a->kind == EX_CALL && a->field[0] && a->nargs == 1 && a->nfseg > 0) {
        expr_t coff;
        int csz = 4;
        if (rec_chain_off(a->name, a->field, &a->args[0], a->fidx, a->nfseg, a->fseg, &coff, &csz)) {
            compile_load_expr(&coff);
            emit_insn("ST", "IMPELI");
            if (is_arrparam_label(res_name(a->name))) emit_insn("LSS", res_name(a->name));
            else emit_addr_of(res_name(a->name));
            emit_insn("IAD", "IMPELI");
            return;
        }
    }
    /* NAME(i)_FIELD of a record array: address = base + (i - lo) * record size + field offset. */
    if (a->kind == EX_CALL && a->field[0] && a->nargs == 1) {
        int rj = -1;
        for (int i = nrinsts - 1; i >= 0 && rj < 0; i--)
            if (strcmp(rinsts[i].name, a->name) == 0) rj = i;
        if (rj >= 0) {
            const rfmt_t *f = &rfmts[rinsts[rj].fmt];
            for (int k = 0; k < f->nfields; k++) {
                if (strcmp(f->fields[k].name, a->field) != 0) continue;
                long foff = f->fields[k].ptr ? 4 : 0;
                expr_t off = make_binop("+", make_binop("*", sub_rec_lo(a->args[0], &rinsts[rj]), lit_expr(f->size)),
                                        lit_expr(f->fields[k].offset + foff));
                compile_load_expr(&off);
                emit_insn("ST", "IMPELI");
                if (is_arrparam_label(res_name(a->name))) emit_insn("LSS", res_name(a->name));
                else emit_addr_of(res_name(a->name));
                emit_insn("IAD", "IMPELI");
                return;
            }
        }
    }
    if (a->kind == EX_CALL && !a->field[0] && a->nargs == 1 && strcasecmp(a->name, "INTEGER") == 0) {
        /* ADDR(INTEGER(p)): INTEGER(p) names the word at address p, so its address is p. */
        compile_load_expr(&a->args[0]);
        return;
    }
    fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "ADDR of '%s%s%s' is not supported (needs a name or an array element)\n",
            a->name, a->field[0] ? "_" : "", a->field);
    codegen_errors++;
}

/* The record-array format field NAME_FIELD if it is a %RECORD(F)%NAME pointer field, else NULL. */
static const rfield_t *rec_ptr_field(const char *name, const char *field) {
    for (int i = nrinsts - 1; i >= 0; i--) {
        if (strcmp(rinsts[i].name, name) != 0) continue;
        const rfmt_t *f = &rfmts[rinsts[i].fmt];
        for (int k = 0; k < f->nfields; k++)
            if (f->fields[k].ptr && strcmp(f->fields[k].name, field) == 0) return &f->fields[k];
        return NULL;
    }
    return NULL;
}

/* NAME(i)_FIELD == rhs for a pointer field. The descriptor is written as the type word
 * (offset 0) and the address word (offset 4). rhs is RECORD(x), a record-array element or 0. */
static void emit_ptr_field_store(const char *name, const char *field, expr_t *index, expr_t *rhs) {
    int ri = -1;
    for (int i = nrinsts - 1; i >= 0 && ri < 0; i--)
        if (strcmp(rinsts[i].name, name) == 0) ri = i;
    const rfield_t *pf = rec_ptr_field(name, field);
    if (ri < 0 || !pf) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "%s_%s is not a pointer field\n", name, field);
        codegen_errors++;
        return;
    }
    expr_t *src = rhs;
    if (rhs->kind == EX_CALL && !rhs->field[0] && rhs->nargs == 1 && strcasecmp(rhs->name, "RECORD") == 0)
        src = &rhs->args[0];
    if (src->kind == EX_NAME && is_ptr_name(src->name)) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "a pointer field can only be set from RECORD(...), a record element or 0\n");
        codegen_errors++;
        return;
    }
    compile_addr_of_expr(src);              /* ACC = the record's address */
    emit_insn("ST", "IMPELV");
    long esz = rfmts[rinsts[ri].fmt].size;
    for (int w = 0; w < 2; w++) {
        expr_t off = make_binop("+", make_binop("*", sub_rec_lo(*index, &rinsts[ri]), lit_expr(esz)),
                                lit_expr(pf->offset + 4 * w));
        compile_load_expr(&off);
        emit_label_elem_dr(res_name(name), 4);
        if (w == 1) emit_insn("LSS", "IMPELV");   /* address word */
        else emit_literal(0x58000004L);             /* type word */
        emit_insn("ST", "(DR+B)");
    }
}

static void compile_call_expr(expr_t *e) {
    if (is_long_expr(e)) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "a LONG (64-bit) value in a 32-bit expression\n");
        codegen_errors++;
        return;
    }
    if (!e->field[0] && e->nargs == 1 && strcasecmp(e->name, "RECORD") == 0) {
        /* RECORD(x) as a value: the address of a record, of a record-array element, or
         * of x itself (an address already held in a variable). */
        compile_addr_of_expr(&e->args[0]);
        return;
    }
    if (!e->field[0] && e->nargs == 1 && !is_defined_routine(e->name) && !find_sig(e->name)) {
        /* NAME(i) of a record array, used as a value and with no field name: the element's
         * address, which is what RECORD(NAME(i)) gives (a record is passed by address).
         * Without this it fell through to the routine-call path, which emitted EXTRN NAME and
         * a call through a zero word, so a subscript such as C(P(0)) trapped at address 0. */
        for (int i = nrinsts - 1; i >= 0; i--) {
            if (rinsts[i].count != 1 && strcmp(rinsts[i].name, e->name) == 0) {
                compile_addr_expr(e);
                return;
            }
        }
    }
    if (!e->field[0] && e->nargs == 1 && strcasecmp(e->name, "LENGTH") == 0 &&
        e->args[0].kind == EX_CALL && e->args[0].field[0] && e->args[0].nargs == 1) {
        /* LENGTH(NAME(i)_FIELD): the header word of the element's string field, / 256 */
        expr_t addr = make_call1("ADDR", e->args[0]);
        expr_t len = make_binop("/", make_call1("INTEGER", addr), lit_expr(256));
        compile_load_expr(&len);
        return;
    }
    if (!e->field[0] && e->nargs == 1 && strcasecmp(e->name, "LENGTH") == 0 &&
        is_strarr_elem(&e->args[0])) {
        /* LENGTH(NAME(i)) of a %STRING / %CONSTSTRING array element: its header word / 256.
         * An inline element keeps the header at its own address; a literal array's slot
         * holds the address of the element's descriptor, whose first word is the header.
         * Without this the call went to the LENGTH host service, which is never emitted
         * (LENGTH is inlined everywhere else), so the call jumped to address 0. */
        const strarr_t *sa = find_string_array(e->args[0].name);
        expr_t addr = make_call1("ADDR", e->args[0]);
        expr_t hdr = (sa && sa->inline_elem) ? make_call1("INTEGER", addr)
                                            : make_call1("INTEGER", make_call1("INTEGER", addr));
        expr_t len = make_binop("/", hdr, lit_expr(256));
        compile_load_expr(&len);
        return;
    }
    if (!e->field[0] && e->nargs == 1 && strcasecmp(e->name, "LENGTH") == 0 &&
        e->args[0].kind == EX_NAME && (is_string_name(e->args[0].name) || is_rec_string_name(e->args[0].name) ||
                                       is_ptr_string_field(e->args[0].name))) {
        /* LENGTH(S): bits 8-31 of the header word, i.e. header / 256 */
        expr_t len = make_binop("/", e->args[0], lit_expr(256));
        compile_load_expr(&len);
        return;
    }
    if (!e->field[0] && e->nargs == 1 && strcasecmp(e->name, "INTEGER") == 0) {
        /* INTEGER(addr): the 32-bit word at addr */
        emit_integer_base(&e->args[0], 4);
        emit_insn("LSS", "(DR+B)");
        return;
    }
    if (!e->field[0] && e->nargs == 2 && strcasecmp(e->name, "CHARNO") == 0 &&
        e->args[0].kind == EX_NAME && is_string_name(e->args[0].name)) {
        /* CHARNO(S,I): character I of string S, 1-based, zero-extended */
        emit_str_src_byte(e->args[0].name, make_binop("-", e->args[1], lit_expr(1)));
        emit_insn("USH", "-24");
        return;
    }
    if (!e->field[0] && e->nargs == 1 &&
        (strcasecmp(e->name, "BYTE") == 0 || strcasecmp(e->name, "BYTEINTEGER") == 0)) {
        /* BYTE(addr) / BYTEINTEGER(addr): the byte at addr, zero-extended (LSS of a byte
         * leaves it top-justified).  The tape module reads sense data this way. */
        emit_integer_base(&e->args[0], 1);
        emit_insn("LSS", "(DR+B)");
        emit_insn("USH", "-24");
        return;
    }
    if (!e->field[0] && e->nargs == 1 && strcasecmp(e->name, "ADDR") == 0) {
        compile_addr_expr(&e->args[0]);
        return;
    }
    if (is_tostring_call(e)) {
        /* TOSTRING(c): the byte c goes into the top byte of ACC, then into IMPTOS */
        compile_load_expr(&e->args[0]);
        emit_insn("USH", "24");
        emit_str_dst_byte("IMPTOS", lit_expr(0));
        return;
    }
    if (!e->field[0] && e->nargs == 1 && is_arrayname_const(e->name)) {
        expr_t idx = sub_lo(e->args[0], 0);
        emit_elem_base(e->name, &idx);
        emit_insn("LSS", "(DR+B)");
        return;
    }        if (e->field[0]) {
        if (e->nfseg > 0) {
            /* NAME(i)_FIELD(j)_SUB...: the field is reached through a record-array field */
            int fw = emit_rec_chain_base(e->name, e->field, &e->args[0], e->fidx, e->nfseg, e->fseg);
            emit_insn("LSS", "(DR+B)");
            if (fw == 2) emit_insn("USH", "-16");
            else if (fw == 1) emit_insn("USH", "-24");
            return;
        }
        if (e->nargs != 1) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "record array %s needs 1 subscript\n", e->name);
            codegen_errors++;
            return;
        }
        emit_rec_elem_base(e->name, e->field, &e->args[0], e->fidx);
        if (rec_field_is_long(e->name, e->field)) {
            emit_insn("LSD", "(DR+B)");
        } else {
            /* a byte or halfword field: load the word holding it, then bring its own
             * bytes down from the top of that word */
            int fw = rec_field_bytes(e->name, e->field);
            emit_insn("LSS", "(DR+B)");
            if (fw == 2) emit_insn("USH", "-16");
            else if (fw == 1) emit_insn("USH", "-24");
        }
        return;
    }
    if (!e->field[0] && e->nargs == 1 && find_sym(e->name) == NULL) {
        /* REC_FIELD(i) read: the lexer folded it into one name, so split it back into a
         * record element field and read it as NAME(i)_FIELD. */
        char rec[MAX_IDENT], fld[MAX_IDENT];
        if (split_rec_array_field(e->name, rec, sizeof rec, fld, sizeof fld)) {
            expr_t zero = lit_expr(0);
            emit_rec_elem_base(rec, fld, &zero, &e->args[0]);
            emit_insn("LSS", "(DR+B)");
            return;
        }
    }
    sym_t *sym = find_sym(e->name);
    if (sym && sym->kind == SYM_ARRAY) {
        int want = sym->ndims == 2 ? 2 : 1;
        if (e->nargs != want) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "array %s needs %d subscript%s\n", e->name, want, want == 2 ? "s" : "");
            codegen_errors++;
            return;
        }
        expr_t idx = sub_lo(e->args[0], sym->lo[0]);
        if (want == 2) {
            expr_t stride = lit_expr(sym->dim[0]);
            if (sym->rt2d) {
                char sname[2 * MAX_IDENT + 16];
                snprintf(sname, sizeof sname, "%sSTRIDE", res_name(e->name));
                stride = name_expr(sname);
            }
            expr_t col = make_binop("*", sub_lo(e->args[1], sym->lo[1]), stride);
            idx = make_binop("+", idx, col);
        }
        /* Subscript: load the element at (DR+B) */
        emit_elem_base_sz(e->name, &idx, elem_bytes(e->name));
        emit_insn("LSS", "(DR+B)");
        if (elem_bytes(e->name) == 2) emit_insn("USH", "-16");   /* halfword: top 16 bits */
    } else {
        frame_push();
        compile_call_with_args(e->name, e->args, e->nargs);
        emit_string_copy_out(e->name, e->args, e->nargs);
        frame_pop();
        const routine_sig_t *g = find_sig(e->name);
        if (g && g->isfn) {  /* the callee's value is in its result word */
            char rv[2 * MAX_IDENT + 16];
            snprintf(rv, sizeof rv, "%s_RESULT", e->name);
            emit_insn("LSS", rv);
        }
    }
}

/* ---- expression parser ------------------------------------------------ */

static token_t *tokens = NULL;
static int ntokens = 0;
static int pos = 0;

/* A %ROUTINESPEC for an external routine gives it the same argument layout as a
 * routine defined in this file, so calls to it pass their arguments. Reads the
 * parameter list starting at token `pos` (its '(') without consuming it. */
static void register_spec_sig(const char *name) {
    if (find_sig(name) || nsigs >= MAX_EXTERNS) return;
    if (pos >= ntokens || tokens[pos].type != TOK_LPAREN) return;
    routine_sig_t g;
    memset(&g, 0, sizeof g);
    snprintf(g.name, sizeof g.name, "%s", name);
    int depth = 0, pstr = 0, pref = 0, pbyname = 0, pbase = -1;
    g.islong = 0;
    for (int j = pos; j < ntokens; j++) {
        token_type_t ty = tokens[j].type;
        if (ty == TOK_NEWLINE || ty == TOK_EOF) break;
        if (ty == TOK_LPAREN) { depth++; continue; }
        if (ty == TOK_RPAREN) { if (--depth == 0) break; continue; }
        if (depth != 1) continue;   /* skip a %STRING(n) size */
        if (ty == TOK_KEYWORD) {
            pref = strcasecmp(tokens[j].text, "%STRINGNAME") == 0;
            pstr = pref || (strstr(tokens[j].text, "STRING") != NULL &&
                            strstr(tokens[j].text, "NAME") == NULL);
            pbyname = byname_keyword(tokens[j].text, &pbase);
        } else if (ty == TOK_NAME && g.np < MAX_SIG_PARAMS) {
            snprintf(g.pname[g.np], MAX_IDENT, "%s", tokens[j].text);
            snprintf(g.pcell[g.np], MAX_IDENT, "_P%d", g.np);
            g.pstr[g.np] = pstr;
            g.pref[g.np] = pref;
            g.pbyname[g.np] = pbyname ? (pbase == 1 ? 2 : 1) : 0;
            g.plong[g.np] = pbase == 1 && !pstr && !pref && !pbyname;
            g.np++;
        }
    }
    sigs[nsigs++] = g;
}
static int is_ty(token_type_t ty) {
    if (pos >= ntokens) return 0;
    return tokens[pos].type == ty;
}
static int is_kw(const char *s) {
    if (!is_ty(TOK_KEYWORD)) return 0;
    return strcasecmp(tokens[pos].text, s) == 0;
}
/* Declaration type keyword: a base type, optionally %CONST/%CONSTANT-prefixed and/or
 * followed by NAME (e.g. %INTEGERNAME, %CONSTANTSTRING). Array types are not matched. */
/* %CONST %INTEGER NAME is written as two keyword tokens; it means %CONSTINTEGER NAME.
 * Returns 1 if the tokens at k are such a pair. */
static int split_const_at(int k) {
    if (k + 1 >= ntokens || tokens[k].type != TOK_KEYWORD || tokens[k + 1].type != TOK_KEYWORD) return 0;
    if (strcasecmp(tokens[k].text, "%CONST") != 0 && strcasecmp(tokens[k].text, "%CONSTANT") != 0) return 0;
    const char *b = tokens[k + 1].text;
    if (b[0] != '%') return 0;
    b++;
    static const char *bases[] = {"LONGINTEGER", "LONGLONGREAL", "LONGREAL", "HALFINTEGER", "HALF", "INTEGER", "REAL", "STRING", "BYTEINTEGER", NULL};
    for (int i = 0; bases[i]; i++)
        if (strcasecmp(b, bases[i]) == 0) return 1;
    return 0;
}

/* %OWN %INTEGER NAME is the same declaration as %OWNINTEGER NAME: the %OWN keyword and
 * the base type are two tokens here, so they are merged in the declaration branch. */
static int split_own_at(int k) {
    if (k + 1 >= ntokens || tokens[k].type != TOK_KEYWORD || tokens[k + 1].type != TOK_KEYWORD) return 0;
    if (strcasecmp(tokens[k].text, "%OWN") != 0) return 0;
    const char *b = tokens[k + 1].text;
    if (b[0] != '%') return 0;
    b++;
    static const char *bases[] = {"LONGINTEGER", "LONGLONGREAL", "LONGREAL", "HALFINTEGER", "HALF", "INTEGER", "REAL", "STRING", "BYTEINTEGER", NULL};
    for (int i = 0; bases[i]; i++)
        if (strcasecmp(b, bases[i]) == 0) return 1;
    return 0;
}

static int is_decl_type_kw(void) {
    if (split_const_at(pos) || split_own_at(pos)) return 1;
    if (!is_ty(TOK_KEYWORD)) return 0;
    const char *s = tokens[pos].text;
    if (s[0] != '%') return 0;
    s++;
    if (strncasecmp(s, "CONSTANT", 8) == 0) s += 8;
    else if (strncasecmp(s, "CONST", 5) == 0) s += 5;
    if (strncasecmp(s, "OWN", 3) == 0 && strlen(s) > 3) s += 3; /* %OWNINTEGER etc. */
    static const char *bases[] = {"LONGINTEGER", "LONGLONGREAL", "LONGREAL", "HALFINTEGER", "HALF", "INTEGER", "REAL", "STRING", "OWN", "BYTEINTEGER", NULL};
    for (int i = 0; bases[i]; i++) {
        size_t n = strlen(bases[i]);
        /* %XNAME is a by-name cell and %XARRAYNAME an array-name cell (a word holding the
         * array's base address): imp8004 declares `%BYTEINTEGERARRAYNAME SP` alone and binds it
         * later with SP==ARRAY(addr,format). */
        if (strncasecmp(s, bases[i], n) == 0 &&
            (s[n] == '\0' || strcasecmp(s + n, "NAME") == 0 || strcasecmp(s + n, "ARRAYNAME") == 0))
            return 1;
    }
    return 0;
}

static int is_op(const char *s) {
    if (!is_ty(TOK_OP)) return 0;
    return strcmp(tokens[pos].text, s) == 0;
}
static int is_comma(void) {
    return is_ty(TOK_COMMA);
}
static void advance(void) { if (pos < ntokens) pos++; }

static void skip_to_eol(void) {
    while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
        if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
            break;
        advance();
    }
}

/* pos is at '(' of (lo:hi). Returns the element count, or -1 if the bounds are not integer constants. */
/* Integer %CONSTINTEGER values seen while parsing, so array and record bounds can name them. */
#define MAX_PCONSTS 256
static struct { char name[MAX_IDENT]; long val; } pconsts[MAX_PCONSTS];
static int npconsts = 0;

static void record_pconst(const char *name, long val) {
    for (int i = 0; i < npconsts; i++)
        if (strcmp(pconsts[i].name, name) == 0) { pconsts[i].val = val; return; }
    if (npconsts < MAX_PCONSTS) {
        snprintf(pconsts[npconsts].name, sizeof pconsts[npconsts].name, "%s", name);
        pconsts[npconsts++].val = val;
    }
}

/* The value of an integer constant declared with %CONSTINTEGER or %CONST, if it has one. */
static int const_int_value(const char *name, long *out) {
    for (int i = 0; i < npconsts; i++)
        if (strcmp(pconsts[i].name, name) == 0) { *out = pconsts[i].val; return 1; }
    return 0;
}

/* The value of a %CONSTREAL, %CONSTLONGREAL or %CONSTLONGLONGREAL, if it is written as a
 * literal.  Without this a real constant had no cell and no integer value, so `X/TEN` folded
 * TEN to 0 and the division became an integer divide by zero. */
#define MAX_PREALS 128
static struct { char name[MAX_IDENT]; double val; } preals[MAX_PREALS];
static int npreals = 0;

static void record_preal(const char *name, double val) {
    for (int i = 0; i < npreals; i++)
        if (strcmp(preals[i].name, name) == 0) { preals[i].val = val; return; }
    if (npreals < MAX_PREALS) {
        snprintf(preals[npreals].name, sizeof preals[npreals].name, "%s", name);
        preals[npreals++].val = val;
    }
}

static int const_real_value(const char *name, double *out) {
    for (int i = 0; i < npreals; i++)
        if (strcmp(preals[i].name, name) == 0) { *out = preals[i].val; return 1; }
    return 0;
}

/* Set while parsing a %IF branch that is folded out at compile time: its errors are not reported. */
static int quiet = 0;

/* The declaration tables as they stood before a folded-out %IF branch was parsed. */
typedef struct {
    int nrfmts, nrinsts, nglobal_rinsts, nknown;
} decl_mark_t;

static void decl_mark(decl_mark_t *m) {
    m->nrfmts = nrfmts;
    m->nrinsts = nrinsts;
    m->nglobal_rinsts = nglobal_rinsts;
    m->nknown = nknown;
}

/* Drops the formats, records and names a folded-out branch declared, so that a
 * dead %RECORDFORMAT cannot replace a live one of the same name. */
static void decl_restore(const decl_mark_t *m) {
    nrfmts = m->nrfmts;
    nrinsts = m->nrinsts;
    nglobal_rinsts = m->nglobal_rinsts;
    nknown = m->nknown;
}

/* Token i as an integer value: a literal or a recorded integer constant. */
static int tok_val(int i, long *v) {
    if (tokens[i].type == TOK_INT) { *v = (long)tokens[i].value; return 1; }
    if (tokens[i].type == TOK_NAME)
        for (int k = 0; k < npconsts; k++)
            if (strcmp(pconsts[k].name, tokens[i].text) == 0) { *v = pconsts[k].val; return 1; }
    return 0;
}

/* Folds a %IF condition over integer constants: NAME, NAME=V or NAME#V (V a literal or constant),
 * for tokens [from, to). Returns 0 if the condition is not one of those forms. */
static int fold_cmp(int from, int to, long *cv) {
    long a = 0, b = 0;
    if (to - from == 1) {
        if (!tok_val(from, &a)) return 0;
        *cv = a != 0;
        return 1;
    }
    if (to - from == 3 && tokens[from + 1].type == TOK_OP) {
        if (!tok_val(from, &a) || !tok_val(from + 2, &b)) return 0;
        const char *op = tokens[from + 1].text;
        if (strcmp(op, "=") == 0) { *cv = a == b; return 1; }
        if (strcmp(op, "#") == 0) { *cv = a != b; return 1; }
    }
    return 0;
}

/* A %IF condition: %AND-joined comparisons.  A side that folds to false makes the
 * whole condition false even if the other side cannot be folded, so a dead arm such
 * as %IF SSERIES=NO %AND OCPTYPE=4 is kept out of the output. */
static int fold_cond(int from, int to, long *cv) {
    /* %NOT is not folded. A single %OR (with no %AND in the condition) folds when one side is
     * known true, or when both sides are known false. */
    int nor = 0, or_at = -1, has_and = 0;
    for (int i = from; i < to; i++) {
        if (tokens[i].type != TOK_KEYWORD) continue;
        if (strcasecmp(tokens[i].text, "%NOT") == 0) return 0;
        if (strcasecmp(tokens[i].text, "%OR") == 0) { if (!nor) or_at = i; nor++; }
        else if (strcasecmp(tokens[i].text, "%AND") == 0) has_and = 1;
    }
    if (nor) {
        if (nor != 1 || has_and) return 0;
        long l = 0, r = 0;
        int lk = fold_cond(from, or_at, &l), rk = fold_cond(or_at + 1, to, &r);
        if ((lk && l) || (rk && r)) { *cv = 1; return 1; }
        if (lk && rk) { *cv = 0; return 1; }
        return 0;
    }
    for (int i = from; i < to; i++) {
        if (tokens[i].type != TOK_KEYWORD || strcasecmp(tokens[i].text, "%AND") != 0) continue;
        long l = 0, r = 0;
        int lk = fold_cond(from, i, &l), rk = fold_cond(i + 1, to, &r);
        if ((lk && !l) || (rk && !r)) { *cv = 0; return 1; }
        if (lk && rk) { *cv = 1; return 1; }
        return 0;
    }
    return fold_cmp(from, to, cv);
}

/* One bound: an integer literal or a recorded integer constant. Returns 0 if neither. */
static int bound_term(long *v) {
    /* An optional leading minus: (-1:1) has a negative lower bound. */
    int neg = 0;
    if (is_op("-")) { neg = 1; advance(); }
    if (is_ty(TOK_INT)) { *v = neg ? -(long)tokens[pos].value : (long)tokens[pos].value; advance(); return 1; }
    if (is_ty(TOK_NAME)) {
        for (int i = 0; i < npconsts; i++)
            if (strcmp(pconsts[i].name, tokens[pos].text) == 0) {
                *v = neg ? -pconsts[i].val : pconsts[i].val;
                advance();
                return 1;
            }
    }
    return 0;
}

/* Integer value of `a op b`. Returns 0 for an unknown operator or a division by zero. */
static int apply_op(const char *op, long a, long b, long *r) {
    if (strcmp(op, "+") == 0) *r = a + b;
    else if (strcmp(op, "-") == 0) *r = a - b;
    else if (strcmp(op, "*") == 0) *r = a * b;
    else if (strcmp(op, "/") == 0 || strcmp(op, "//") == 0) { if (b == 0) return 0; *r = a / b; }
    else if (strcmp(op, "!") == 0 || strcmp(op, "|") == 0) *r = a | b;
    else if (strcmp(op, "&") == 0) *r = a & b;
    else if (strcmp(op, "^") == 0 || strcmp(op, "!!") == 0) *r = a ^ b;
    else if (strcmp(op, "<<") == 0) { if (b < 0 || b >= 64) return 0; *r = (long)((unsigned long)a << b); }
    else if (strcmp(op, ">>") == 0) { if (b < 0 || b >= 64) return 0; *r = (long)((uint32_t)a >> (b & 31)); /* 32-bit logical, like the cell */ }
    else if (strcmp(op, "**") == 0 || strcmp(op, "****") == 0) {
        /* a negative or zero exponent leaves 1, as the runtime form does */
        unsigned long acc = 1;
        long n = b < 0 ? 0 : b > 4096 ? 4096 : b;
        while (n-- > 0) acc *= (unsigned long)a;
        *r = (long)acc;
    }
    else return 0;
    return 1;
}

/* Value of an expression over integer literals and recorded integer constants. */
static int name_is_pconst(const char *name) {
    for (int k = 0; k < npconsts; k++)
        if (strcmp(pconsts[k].name, name) == 0) return 1;
    return 0;
}

static int eval_const(const expr_t *e, long *v) {
    if (e->kind == EX_INTEGER) { *v = e->ival; return 1; }
    if (e->kind == EX_NAME) {
        for (int k = 0; k < npconsts; k++)
            if (strcmp(pconsts[k].name, e->name) == 0) { *v = pconsts[k].val; return 1; }
        return 0;
    }
    if (e->kind == EX_BINOP && e->left && e->right) {
        long a = 0, b = 0;
        if (!eval_const(e->left, &a) || !eval_const(e->right, &b)) return 0;
        return apply_op(e->op, a, b, v);
    }
    return 0;
}

static expr_t parse_expr(void);

/* One bound: a single term as before, or else any constant expression (e.g.
 * 0:LOCSN0+3 or 0:3+1). Returns 0 and leaves pos unchanged if it is not constant. */
static int bound_value(long *v) {
    int save = pos;
    /* a single term, unless an operator follows it (3+1): then it is an expression */
    if (bound_term(v) && !(is_ty(TOK_OP) && !is_op(":"))) return 1;
    pos = save;
    expr_t e = parse_expr();
    if (eval_const(&e, v)) return 1;
    pos = save;
    return 0;
}

static long last_bounds_lo; /* lower bound of the most recent parse_bounds() */
/* Size in 32-bit words of the heap for runtime-bounded arrays. The heap is not part of
 * the image: it lives at IMP_HEAP_BASE (segment 32, X'800000'), which the emulator
 * identity-maps at boot, so it is reached through the IMPHEAPNEXT cell, not an LNB label. */
#define IMP_HEAP_WORDS 98304
#define IMP_HEAP_BASE 8388608L
#define IMP_FREE_SLOTS 16
/* Set when the program declares a runtime array or frees one: only then is the heap
 * (IMPHEAP, 256 KB) and its free table emitted. A program without them leaves it out.
 * Decided from the token stream before any output is written (see codegen_program). */
static int uses_runtime_heap;
static int last_bounds_dyn; /* the most recent parse_bounds() had a runtime upper bound */
static char last_bounds_lo_var[MAX_IDENT]; /* the most recent parse_bounds() lower bound, if a variable */

/* A record array declared with two bounds.  The store parser packs both subscripts into one
 * call node only for a %SYM_ARRAY whose ndims is 2, and a record declaration registers no
 * symbol, so 2-D record arrays are remembered here for it to consult. */
#define MAX_REC2D 64
static char rec2d_names[MAX_REC2D][MAX_IDENT];
static int nrec2d = 0;

static void note_rec2d(const char *name) {
    if (nrec2d >= MAX_REC2D) return;
    snprintf(rec2d_names[nrec2d++], sizeof rec2d_names[0], "%s", name);
}

static int is_rec2d(const char *name) {
    for (int i = 0; i < nrec2d; i++)
        if (strcmp(rec2d_names[i], name) == 0) return 1;
    return 0;
}

/* Is there a comma before the ')' closing the '(' at pos?  Only then does the record
 * declaration take the two-bound form; one bound keeps parse_bounds, which also accepts a
 * run-time lower bound (rt17 declares A(LB:UB)). */
static int bounds_have_comma(void) {
    int depth = 0;
    for (int k = pos; k < ntokens; k++) {
        if (tokens[k].type == TOK_NEWLINE || tokens[k].type == TOK_EOF) return 0;
        if (tokens[k].type == TOK_LPAREN) depth++;
        else if (tokens[k].type == TOK_RPAREN) { if (--depth == 0) return 0; }
        else if (tokens[k].type == TOK_COMMA && depth == 1) return 1;
    }
    return 0;
}

/* Bounds of a two-dimensional record-array declaration, e.g. M(0:1,0:2): the total element
 * count, each dimension's lower bound and dim 0's extent (the stride of dim 1).  Returns 1
 * when both bounds are constant and usable.  pos is at '(' and its ')' is consumed. */
static int parse_record_bounds(long *count, long *lo1, long *lo2, long *stride) {
    long lo = 0, hi = 0, l2 = 0, h2 = 0;
    int ok = 1;
    advance();
    if (!bound_value(&lo) || !is_op(":")) ok = 0;
    if (ok) { advance(); if (!bound_value(&hi) || hi < lo) ok = 0; }
    if (ok) {
        if (!is_ty(TOK_COMMA)) ok = 0;
        else advance();
    }
    if (ok && (!bound_value(&l2) || !is_op(":"))) ok = 0;
    if (ok) { advance(); if (!bound_value(&h2) || h2 < l2) ok = 0; }
    if (ok && is_ty(TOK_RPAREN)) advance();
    else {
        ok = 0;
        while (pos < ntokens && !is_ty(TOK_RPAREN) && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) advance();
        if (is_ty(TOK_RPAREN)) advance();
    }
    if (!ok) return 0;
    *lo1 = lo;
    *lo2 = l2;
    *stride = hi - lo + 1;
    *count = (hi - lo + 1) * (h2 - l2 + 1);
    return 1;
}

static long parse_bounds(void) {
    advance();
    long lo = 0, hi = 0;
    int ok = 0;
    last_bounds_lo = 0;
    last_bounds_dyn = 0;
    last_bounds_lo_var[0] = '\0';
    /* a runtime lower bound (A(LB:UB)): its storage is the element base, so lo is 0 */
    int lo_var = 0;
    if (is_ty(TOK_NAME) && pos + 1 < ntokens && tokens[pos + 1].type == TOK_OP &&
        strcmp(tokens[pos + 1].text, ":") == 0) {
        snprintf(last_bounds_lo_var, sizeof last_bounds_lo_var, "%s", tokens[pos].text);
        advance();
        lo_var = 1;
    }
    if (lo_var || bound_value(&lo)) {
        if (is_op(":")) {
            advance();
            if (bound_value(&hi)) {
                ok = is_ty(TOK_RPAREN) && hi >= lo;
            } else if (is_ty(TOK_NAME)) {
                advance();
                last_bounds_dyn = 1;
                hi = lo + RECORD_DYN_CAP - 1;
                ok = is_ty(TOK_RPAREN);
            }
        }
    }
    while (pos < ntokens && !is_ty(TOK_RPAREN) && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) advance();
    if (is_ty(TOK_RPAREN)) advance();
    last_bounds_lo = lo;
    return ok ? hi - lo + 1 : -1;
}

/* Lays out the field list of a format. pos is at its '('. Natural alignment: each field
 * starts at a multiple of its own size (strings: 1, records: 4). */
static int kwis(const char *kw, const char *s) { return strcasecmp(kw, s) == 0; }

/* Parses the items of one parenthesised group; pos is just past its '(' and the
 * group's closing ')' is consumed here.  Items are separated by commas.  %OR
 * separates alternatives that overlay one another from the group's offset, and
 * the group occupies the size of its largest alternative.  A group may hold
 * further groups, so this recurses.  Field offsets are absolute from the record
 * start. */
static void parse_rec_group(rfmt_t *f, long *off, long *maxalign) {
    long start = *off, cur = *off, best = *off;
    char mod = 0;       /* 'B' %BYTE, 'H' %HALF/%SHORT, 'L' %LONG: applies to the next base type */
    int arr = 0;        /* %ARRAY seen since the last base type */
    long cur_size = 0, cur_align = 1;
    int pend_rfmt = -1; /* record format of the %RECORD(...) awaiting its name */
    int pend_str = 0;   /* the names being declared are %STRING fields */
    int pend_ptr = 0;   /* the %RECORD(...) awaiting its name is a %NAME pointer */
    int nm_sfx = 0;     /* %XNAME (e.g. %INTEGERNAME): base type X, field is a name reference */

    /* a group may continue over several source lines, so line ends are skipped */
    while (pos < ntokens && !is_ty(TOK_EOF) && !is_ty(TOK_RPAREN)) {
        if (is_ty(TOK_COMMA) || is_ty(TOK_NEWLINE)) { advance(); continue; }
        if (is_ty(TOK_LPAREN)) {
            advance();
            parse_rec_group(f, &cur, maxalign);
            mod = 0; arr = 0; pend_rfmt = -1;
            continue;
        }
        if (is_kw("%OR")) {
            /* next alternative starts at the group's offset */
            if (cur > best) best = cur;
            cur = start;
            mod = 0;
            advance();
            continue;
        }

        /* %XARRAY (e.g. %INTEGERARRAY): base type X, and the field is an array. */
        char kw[MAX_IDENT] = "";
        if (is_ty(TOK_KEYWORD)) {
            snprintf(kw, sizeof kw, "%s", tokens[pos].text);
            size_t L = strlen(kw);
            nm_sfx = 0;
            if (L > 4 && strcasecmp(kw + L - 4, "NAME") == 0 && !kwis(kw, "%NAME")) {
                kw[L - 4] = '\0';
                nm_sfx = 1;
                L -= 4;
            }
            if (L > 5 && strcasecmp(kw + L - 5, "ARRAY") == 0 && !kwis(kw, "%ARRAY")) {
                kw[L - 5] = '\0';
                arr = 1;
            } else if (!kwis(kw, "%ARRAY") && !kwis(kw, "%NAME")) {
                arr = 0; /* a plain base type ends any array keyword */
                pend_str = 0;
            }
        }

        if (kwis(kw, "%BYTE")) {
            cur_size = 1; cur_align = 1; mod = 'B';
        } else if (kwis(kw, "%BYTEINTEGER")) {
            cur_size = 1; cur_align = 1; mod = 0;
        } else if (kwis(kw, "%SHORT") || kwis(kw, "%HALF") || kwis(kw, "%HALFINTEGER")) {
            cur_size = 2; cur_align = 2; mod = 'H';
        } else if (kwis(kw, "%LONG")) {
            mod = 'L';
        } else if (kwis(kw, "%INTEGER")) {
            if (mod == 'L') cur_size = 8;
            else if (mod == 0) cur_size = 4;
            cur_align = cur_size; mod = 0;
        } else if (kwis(kw, "%REAL")) {
            cur_size = (mod == 'L') ? 8 : 4; cur_align = cur_size; mod = 0;
        } else if (kwis(kw, "%LONGREAL") || kwis(kw, "%LONGLONGREAL") || kwis(kw, "%LONGINTEGER")) {
            cur_size = 8; cur_align = 8; mod = 0;
        } else if (kwis(kw, "%STRING")) {
            advance();
            cur_size = 0; cur_align = 1; mod = 0;
            if (is_ty(TOK_LPAREN)) {
                advance();
                if (is_ty(TOK_INT)) { cur_size = (long)tokens[pos].value; advance(); }
                else if (is_ty(TOK_NAME) && const_int_value(tokens[pos].text, &cur_size)) { advance(); }
                if (is_ty(TOK_RPAREN)) advance(); else f->ok = 0;
            }
            if (cur_size <= 0) f->ok = 0;
            pend_str = 1;
            cur_size += 4; cur_align = 4;   /* header word, then the buffer */
            continue;
        } else if (kwis(kw, "%RECORD")) {
            advance();
            cur_size = 0; cur_align = 4; mod = 0;
            int fi = -1;
            if (is_ty(TOK_LPAREN)) {
                advance();
                if (is_ty(TOK_NAME)) { fi = find_rfmt(tokens[pos].text); advance(); }
                if (is_ty(TOK_RPAREN)) advance(); else f->ok = 0;
            } else {
                f->ok = 0;
            }
            if (is_kw("%NAME")) {
                /* a pointer may name the format being declared, so its size is not needed yet */
                pend_ptr = 1; cur_size = 8; cur_align = 4;
            } else {
                pend_ptr = 0;
                if (fi >= 0 && rfmts[fi].ok) cur_size = rfmts[fi].size; else f->ok = 0;
            }
            pend_rfmt = fi;
            continue;
        } else if (kwis(kw, "%ARRAY")) {
            arr = 1;
        } else if (kwis(kw, "%NAME")) {
            /* no effect on layout */
        } else if (is_ty(TOK_NAME)) {
            char nm[MAX_IDENT];
            snprintf(nm, sizeof nm, "%s", tokens[pos].text);
            advance();
            long count = 1, flo = 0;
            if (!is_ty(TOK_LPAREN) && arr) {
                /* An unbounded name after %XARRAY takes the bounds the next bounded name in
                 * the group carries: %LONGINTEGERARRAY SERVIT,SERVIC(0:LOCSN0+3) makes both
                 * service tables (PERFORM_SERVIT(0) is the first one's element 0).  Peek at
                 * the next NAME( without consuming it or its bounds. */
                int save = pos;
                long save_lo = last_bounds_lo;
                int save_dyn = last_bounds_dyn;
                int depth = 0;
                while (pos < ntokens) {
                    if (is_ty(TOK_LPAREN)) {
                        depth++;
                        if (depth > 1) break;
                    } else if (is_ty(TOK_RPAREN)) {
                        if (depth == 0) break;
                        depth--;
                    } else if (depth == 0 && is_ty(TOK_NAME) && pos + 1 < ntokens &&
                               tokens[pos + 1].type == TOK_LPAREN) {
                        advance();
                        long c = parse_bounds();
                        long l = last_bounds_lo;
                        int dyn = last_bounds_dyn;
                        if (c > 0 && !dyn) { count = c; flo = l; }
                        break;
                    }
                    advance();
                }
                pos = save;
                last_bounds_lo = save_lo;
                last_bounds_dyn = save_dyn;
            }
            if (is_ty(TOK_LPAREN)) {
                if (!arr) f->ok = 0;
                count = parse_bounds();
                flo = last_bounds_lo;
                if (count < 0 || last_bounds_dyn) {
                    /* The bound is not a constant this unit can see (a chapter constant, say).
                     * The format is kept with one element reserved, so the declarations that
                     * use it still parse; offsets past that field are not the real ones. */
                    if (!quiet) fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "array field %s: bound is not a known constant; %d elements reserved\n", nm, RECORD_FIELD_CAP);
                    count = RECORD_FIELD_CAP;
                }
            }
            /* An unbounded name after %XARRAY (e.g. PR in %INTEGERARRAY PR,PO(0:3)) is a scalar. */
            /* %XNAME: a name is a reference, so it takes a pointer's size */
            long base_size = cur_size, base_align = cur_align;
            if (nm_sfx) { cur_size = 8; cur_align = 4; pend_ptr = 1; }
            nm_sfx = 0;
            if (cur_size <= 0) f->ok = 0;
            if (f->nfields >= MAX_RFIELDS) {
                f->ok = 0;
            } else {
                cur = (cur + cur_align - 1) / cur_align * cur_align;
                rfield_t *fd = &f->fields[f->nfields++];
                snprintf(fd->name, sizeof fd->name, "%s", nm);
                fd->offset = cur;
                fd->size = cur_size * count;
                fd->rfmt = pend_rfmt;
                fd->count = count;
                fd->lo = flo;
                fd->str = pend_str;
                fd->ptr = pend_ptr;
                cur += fd->size;
                if (cur_align > *maxalign) *maxalign = cur_align;
            }
            pend_rfmt = -1; pend_ptr = 0;
            cur_size = base_size; cur_align = base_align;   /* the %XNAME size is for this name only */
            mod = 0; /* the array keyword stays in force for the rest of the list */
            continue;
        } else {
            f->ok = 0; /* other unsupported forms */
        }
        advance();
    }
    if (is_ty(TOK_RPAREN)) advance(); else f->ok = 0;
    if (cur > best) best = cur;
    *off = best;
}

static void parse_record_fields(rfmt_t *f) {
    long off = 0, maxalign = 1;
    f->ok = 1;
    if (!is_ty(TOK_LPAREN)) { f->ok = 0; return; }
    advance();
    parse_rec_group(f, &off, &maxalign);
    f->size = (off + maxalign - 1) / maxalign * maxalign;
    if (f->nfields == 0 || f->size == 0) f->ok = 0;
}

/* pos is at %RECORDFORMAT, or at %RECORD followed by %FORMAT. */
static void parse_record_format(void) {
    advance();
    if (is_kw("%FORMAT")) advance();
    /* The format name may be on the next line (b01conn writes `%RECORDFORMAT %C` and then
     * DRF(...)): the lexer drops the %C continuation itself, so only the newline is left. */
    while (is_kw("%C") || is_ty(TOK_NEWLINE)) advance();
    if (is_ty(TOK_NAME) && nrfmts < MAX_RFMTS) {
        rfmt_t *f = &rfmts[nrfmts++];
        memset(f, 0, sizeof *f);
        f->scope = routine_scope_depth ? routine_scope_stack[routine_scope_depth - 1] : 0;
        snprintf(f->name, sizeof f->name, "%s", tokens[pos].text);
        advance();
        parse_record_fields(f);
    }
    skip_to_eol();
}

static void append_stmt(stmt_t **head, stmt_t **tail, stmt_t *s);

static expr_t parse_expr(void);
static expr_t parse_cond(void);

/* True if pos is at a %<type>ARRAYFORMAT keyword, e.g. %OWNINTEGERARRAYFORMAT. */
static int is_arrayformat_kw(void) {
    if (pos >= ntokens || tokens[pos].type != TOK_KEYWORD) return 0;
    const char *t = tokens[pos].text;
    size_t n = strlen(t);
    return n > 11 && strcasecmp(t + n - 11, "ARRAYFORMAT") == 0;
}

/* True if pos is at a %CONST<type>ARRAYNAME keyword, e.g. %CONSTLONGINTEGERARRAYNAME. */
static int is_const_arrayname_kw(void) {
    if (pos >= ntokens || tokens[pos].type != TOK_KEYWORD) return 0;
    const char *t = tokens[pos].text;
    size_t n = strlen(t);
    return strncasecmp(t, "%CONST", 6) == 0 && n > 15 && strcasecmp(t + n - 9, "ARRAYNAME") == 0;
}

/* pos is at %CONST<type>ARRAYNAME: NAME=ADDRESS. NAME is a constant holding the address of
 * an array of that type; it is not a record instance, so it has no format (index.ival = -1). */
static int kw_has_long(const char *t) {
    for (; *t; t++)
        if (strncasecmp(t, "LONG", 4) == 0) return 1;
    return 0;
}

static void parse_const_arrayname(stmt_t **head, stmt_t **tail) {
    int islong = kw_has_long(tokens[pos].text);
    int isbyte = strcasestr(tokens[pos].text, "BYTE") != NULL;
    int ishalf = strcasestr(tokens[pos].text, "HALF") != NULL;
    advance();
    if (!is_ty(TOK_NAME)) {
        if (!quiet) fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "unsupported %%CONST...ARRAYNAME declaration\n");
        skip_to_eol();
        return;
    }
    char nm[MAX_IDENT];
    snprintf(nm, sizeof nm, "%s", tokens[pos].text);
    advance();
    if (!is_op("=")) {
        if (!quiet) fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "%%CONST...ARRAYNAME %s needs an address\n", nm);
        skip_to_eol();
        return;
    }
    advance();
    stmt_t *s = calloc(1, sizeof *s);
    if (s) {
        s->kind = ST_CONST;
        snprintf(s->name, sizeof s->name, "%s", nm);
        s->rhs = parse_expr();
        s->index.ival = -1;
        s->index.nargs = 0;
        snprintf(s->type, sizeof s->type, "%s",
                 isbyte ? "%BYTEARRAYNAME" : ishalf ? "%HALFARRAYNAME" :
                 islong ? "%LONGARRAYNAME" : "%ARRAYNAME");
        append_stmt(head, tail, s);
    }
    skip_to_eol();
}

/* pos is at %CONSTRECORD: %CONSTRECORD(FORMAT) %NAME NAME=ADDRESS
 * A record at a fixed address. Emitted as a constant (NAME EQU ADDRESS) that also
 * registers NAME as a record instance, so NAME_FIELD resolves to NAME+offset.
 * The statement is ST_CONST with index.nargs = 1 and index.ival = format. */
static void parse_const_record(stmt_t **head, stmt_t **tail) {
    advance();
    int fi = -1;
    if (is_ty(TOK_LPAREN) && pos + 2 < ntokens && tokens[pos + 1].type == TOK_NAME && tokens[pos + 2].type == TOK_RPAREN) {
        fi = find_rfmt(tokens[pos + 1].text);
        pos += 3;
    }
    /* %CONSTRECORD(F) %NAME X=addr is one record; %CONSTRECORD(F)%ARRAYNAME X=addr is an
     * array of records starting at addr (elements are reached only as X(i)_FIELD). */
    int isarr = 0;
    while (is_kw("%NAME") || is_kw("%ARRAYNAME") || is_kw("%ARRAY")) {
        if (!is_kw("%NAME")) isarr = 1;
        advance();
    }
    if (is_op("%")) advance();
    while (is_kw("%NAME") || is_kw("%ARRAYNAME") || is_kw("%ARRAY")) {
        if (!is_kw("%NAME")) isarr = 1;
        advance();
    }
    if (!is_ty(TOK_NAME) || fi < 0 || !rfmts[fi].ok) {
        if (!quiet) fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "unsupported %%CONSTRECORD declaration\n");
        skip_to_eol();
        return;
    }
    char nm[MAX_IDENT];
    snprintf(nm, sizeof nm, "%s", tokens[pos].text);
    advance();
    if (!is_op("=")) {
        if (!quiet) fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "%%CONSTRECORD %s needs an address\n", nm);
        skip_to_eol();
        return;
    }
    advance();
    stmt_t *s = calloc(1, sizeof *s);
    if (s) {
        s->kind = ST_CONST;
        snprintf(s->name, sizeof s->name, "%s", nm);
        s->rhs = parse_expr();
        s->index.ival = fi;
        s->index.nargs = isarr ? 0 : 1;
        if (isarr) snprintf(s->type, sizeof s->type, "%s", "%ARRAYNAME");
        append_stmt(head, tail, s);
    }
    skip_to_eol();
}

/* pos is at %RECORD in a declaration: %RECORD(FORMAT) [%NAME] NAME[(lo:hi)], NAME ...
 * Appends one ST_DECL per name. ST_DECL: rhs.ival = words, index.ival = format, index.nargs = count. */
static void parse_record_decl(stmt_t **head, stmt_t **tail) {
    advance();
    int fi = -1;
    if (is_ty(TOK_LPAREN)) {
        if (pos + 2 < ntokens && tokens[pos + 1].type == TOK_NAME && tokens[pos + 2].type == TOK_RPAREN) {
            fi = find_rfmt(tokens[pos + 1].text);
            pos += 3;
        } else if (nrfmts < MAX_RFMTS) {
            /* anonymous format: %RECORD(%INTEGER I, ...) A */
            fi = nrfmts++;
            memset(&rfmts[fi], 0, sizeof rfmts[fi]);
            parse_record_fields(&rfmts[fi]);
        }
    }
    int isptr = 0, isarrname = 0;
    while (is_kw("%NAME") || is_kw("%ARRAY") || is_kw("%ARRAYNAME")) {
        if (is_kw("%NAME")) isptr = 1;
        if (is_kw("%ARRAYNAME")) isarrname = 1;
        advance();
    }
    if (is_op("%")) advance();

    int fmt_ok = fi >= 0 && rfmts[fi].ok;
    while (is_ty(TOK_NAME)) {
        char nm[MAX_IDENT];
        snprintf(nm, sizeof nm, "%s", tokens[pos].text);
        advance();
        long count = 1, lo = 0, lo2 = 0, stride = 1;
        int ndims = 1;
        int nok = fmt_ok;
        /* %RECORD(F)%ARRAYNAME NAME with no bounds names an array by its base address (set
         * by NAME==ARRAY): its cell holds that address, as for a record-array parameter. */
        int isaddr = isarrname && !is_ty(TOK_LPAREN);
        if (is_ty(TOK_LPAREN)) {
            if (bounds_have_comma()) {
                if (parse_record_bounds(&count, &lo, &lo2, &stride)) ndims = 2;
                else { nok = 0; count = 1; }
            } else {
                count = parse_bounds();
                lo = last_bounds_lo;
                if (count < 0) { nok = 0; count = 1; }
                else if (last_bounds_dyn) {
                    if (!quiet) fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "%s has a runtime bound; reserved %d elements\n", nm, RECORD_DYN_CAP);
                }
            }
        }
        if (!nok) {
            if (!quiet) fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "unsupported record declaration %s\n", nm);
            if (!quiet) codegen_errors++;
        } else {
            stmt_t *s = calloc(1, sizeof *s);
            if (s) {
                s->kind = ST_DECL;
                snprintf(s->name, sizeof s->name, "%s", nm);
                snprintf(s->type, sizeof s->type, "%s", isaddr ? "%ARRPARAM" : isptr ? "%RECORDPTR" : "%RECORD");
                s->rhs.ival = (rfmts[fi].size * count + 3) / 4;
                s->index.ival = fi;
                s->index.nargs = isaddr ? 0 : (int)count;
                s->lo = lo;
                s->lo2 = lo2;
                s->stride = stride;
                s->ndims = isaddr ? 1 : ndims;
                if (!isaddr && ndims == 2) note_rec2d(nm);
            snprintf(s->lo_var, sizeof s->lo_var, "%s", last_bounds_lo_var);
                append_stmt(head, tail, s);
            }
        }
        if (is_ty(TOK_COMMA)) advance(); else break;
    }
    skip_to_eol();
}

static expr_t parse_expr(void);
static expr_t parse_cond(void);

/* R'<hex>': a 2900 long real in radix form.  The hex digits are four 32-bit
 * words; the first holds sign(1), exponent(7) and mantissa(24), and the value is
 * mantissa * 16^(exponent-64), the other words extending the mantissa.  imp8004
 * writes its ten as R'41A00000...': 0x41A00000 is 0.625 * 16^1 = 10.0. */
static double decode_radix_real(const char *text) {
    const char *q = text;
    while (*q && *q != 39) q++;
    if (*q == 39) q++;
    unsigned long w[4] = {0, 0, 0, 0};
    int n = 0;
    for (; *q && *q != 39 && n < 32; q++) {
        int c = (unsigned char)*q, d;
        if (c >= '0' && c <= '9') d = c - '0';
        else if (c >= 'A' && c <= 'F') d = c - 'A' + 10;
        else if (c >= 'a' && c <= 'f') d = c - 'a' + 10;
        else continue;
        w[n / 8] = (w[n / 8] << 4) | (unsigned long)d;
        n++;
    }
    if (n < 8) return 0.0;
    unsigned sign = (unsigned)((w[0] >> 31) & 1);
    int e = (int)((w[0] >> 24) & 0x7F);
    double m = (double)(w[0] & 0xFFFFFFul) / 16777216.0;
    if (n > 8)  m += (double)w[1] / 72057594037927936.0;
    if (n > 16) m += (double)w[2] / 309485009821345068724781056.0;
    if (n > 24) m += (double)w[3] / 1.3292279957849159e36;
    int k = e - 64;
    for (; k > 0; k--) m *= 16.0;
    for (; k < 0; k++) m /= 16.0;
    return sign ? -m : m;
}

/* The segments after a name's first field: _FIELD[(i)] repeated.  The lexer keeps the
 * '_' as an operator and joins each field name's words (FEP DETAILS -> FEPDETAILS). */
static void parse_field_segs(fseg_t *segs, int *nseg) {
    *nseg = 0;
    while (*nseg < MAX_FSEG && is_op("_") && pos + 1 < ntokens && tokens[pos + 1].type == TOK_NAME) {
        fseg_t *g = &segs[*nseg];
        memset(g, 0, sizeof *g);
        snprintf(g->field, sizeof g->field, "%s", tokens[pos + 1].text);
        advance();
        advance();
        if (is_ty(TOK_LPAREN)) {   /* _SUB(k): the segment is an element of an array field */
            advance();
            g->idx = malloc(sizeof *g->idx);
            *g->idx = parse_expr();
            if (is_ty(TOK_RPAREN)) advance();
        }
        (*nseg)++;
    }
}

static expr_t parse_primary(void) {
    expr_t e;
    memset(&e, 0, sizeof e);
    if (is_op("\\")) {
        /* complement: \x is x with every bit inverted (IMP80's NOT).  Without this the
         * operator was dropped and the name after it compiled as a zero-argument call,
         * so the tape module's \ENGINR called the constant's value as a routine. */
        advance();
        expr_t operand = parse_primary();
        if (operand.kind == EX_INTEGER) {
            operand.ival = ~operand.ival;
            return operand;
        }
        return make_binop("^", operand, lit_expr(-1));
    }
    if (is_ty(TOK_OP) && strcmp(tokens[pos].text, "-") == 0) {
        /* unary minus: a literal is negated directly, anything else is 0 - operand */
        advance();
        expr_t operand = parse_primary();
        if (operand.kind == EX_INTEGER) {
            operand.ival = -operand.ival;
            operand.dval = -operand.dval;
            return operand;
        }
        return make_binop("-", lit_expr(0), operand);
    }
    if (is_ty(TOK_DEC)) {
        /* <dec const>: a real literal keeps its fraction.  Read as an integer it became
         * `2 . 5` — the rotate operator — so 2.5 was 64. */
        expr_t r;
        memset(&r, 0, sizeof r);
        r.kind = EX_INTEGER;
        r.isreal = 1;
        r.dval = tokens[pos].dval;
        r.ival = (long)tokens[pos].dval;
        advance();
        return r;
    }
    if (is_ty(TOK_BASE) && (tokens[pos].text[0] == 'R' || tokens[pos].text[0] == 'r') &&
        tokens[pos].text[1] == 39) {
        /* R'<hex>' is a radix real, unlike the base integer X'FF' */
        e.kind = EX_INTEGER;
        e.isreal = 1;
        e.dval = decode_radix_real(tokens[pos].text);
        e.ival = (long)e.dval;
        advance();
        return e;
    }
    if (is_ty(TOK_INT) || is_ty(TOK_BASE)) {
        e.kind = EX_INTEGER;
        e.ival = tokens[pos].value;
        advance();
        return e;
    }
    if (is_ty(TOK_NAME)) {
        char nm[MAX_IDENT];
        snprintf(nm, sizeof nm, "%s", tokens[pos].text);
        advance();
        /* A declared name may be several words (I TO TSN, VOLS REQUEST).  A call is the
         * words followed by '(': join them, as a declaration does.  Otherwise `I TO TSN(x)`
         * parsed as a call to I, which no spec declares, so its result was not a string. */
        if (is_ty(TOK_NAME)) {
            int k = pos;
            while (k < ntokens && tokens[k].type == TOK_NAME) k++;
            if (k < ntokens && tokens[k].type == TOK_LPAREN) {
                char joined[MAX_IDENT], full[MAX_IDENT];
                read_name_words(joined, sizeof joined);   /* the words after the first */
                snprintf(full, sizeof full, "%s%s", nm, joined);
                snprintf(nm, sizeof nm, "%s", full);
            }
        }
        // Check for record field access: % followed by a name
        if (is_ty(TOK_OP) && strcmp(tokens[pos].text, "%") == 0) {
            // Look ahead: need to consume '%' and then a NAME
            // Save current position in case we need to backtrack
            int save_pos = pos;
            advance(); // skip '%'
            if (is_ty(TOK_NAME)) {
                char field_name[MAX_IDENT];
                snprintf(field_name, sizeof field_name, "%s", tokens[pos].text);
                advance();
                expr_t e;
                memset(&e, 0, sizeof e);
                e.kind = EX_FIELD;
                snprintf(e.name, sizeof e.name, "%s", nm);
                snprintf(e.field, sizeof e.field, "%s", field_name);
                return e;
            }
            // Not a field access; rewind to after the base name (i.e., before the '%')
            pos = save_pos;
            // fall through to check for function call, etc.
        }
        if (is_ty(TOK_LPAREN)) {
            /* name(args...): keep the argument list instead of discarding it */
            advance();
            e.kind = EX_CALL;
            snprintf(e.name, sizeof e.name, "%s", nm);
            int cap = 4;
            e.args = malloc((size_t)cap * sizeof *e.args);
            while (!is_ty(TOK_RPAREN) && !is_ty(TOK_EOF) && pos < ntokens) {
                expr_t a = parse_expr();
                if (e.nargs == cap) { cap *= 2; e.args = realloc(e.args, (size_t)cap * sizeof *e.args); }
                e.args[e.nargs++] = a;
                if (is_comma()) advance();
                else break;
            }
            if (is_ty(TOK_RPAREN)) advance();
            e.fidx = NULL;
            if (is_op("_") && pos + 1 < ntokens && tokens[pos + 1].type == TOK_NAME) {
                snprintf(e.field, sizeof e.field, "%s", tokens[pos + 1].text);
                advance();
                advance();
                if (is_ty(TOK_LPAREN)) {   /* name(i)_field(j): subscript of an array field */
                    advance();
                    e.fidx = malloc(sizeof *e.fidx);
                    *e.fidx = parse_expr();
                    if (is_ty(TOK_RPAREN)) advance();
                }
            }
            parse_field_segs(e.fseg, &e.nfseg);
            return e;
        }
        if (is_fnspec(nm)) {   /* bare function name: call with no arguments */
            e.kind = EX_CALL;
            snprintf(e.name, sizeof e.name, "%s", nm);
            e.args = NULL;
            e.nargs = 0;
            e.field[0] = '\0';
            return e;
        }
        e.kind = EX_NAME;
        snprintf(e.name, sizeof e.name, "%s", nm);
        return e;
    }
    if (is_ty(TOK_LPAREN)) {
        advance();
        /* A parenthesised group may hold %AND/%OR terms, e.g. (A=0 %AND B=0). */
        e = parse_cond();
        if (is_ty(TOK_RPAREN)) advance();
        return e;
    }
    if (is_ty(TOK_CHAR)) {
        /* The token text still carries the M of an M'...' literal, so the character is
         * one place further along for those.  Taking text[1] unconditionally gave the
         * opening quote (39) for every M'0', M'9' and M'''' in imp8004, which is how its
         * CONST recognises decimal digits and quoted characters: no constant analysed. */
        const char *tx = tokens[pos].text;
        size_t k = (tx[0] == 'M' || tx[0] == 'm') ? 1 : 0;
        e.kind = EX_INTEGER;
        e.ival = xg_ebcdic_char((unsigned char)tx[k + 1]);
        if (k) {
            /* M'abcd' is a multi-character constant: the characters packed big-endian into one
             * word, the first in the top byte (M' JCC' is the OPC table key, M'    ' the
             * blank mnemonic).  A doubled quote stands for one quote.  Taking only the first
             * character made every OPC entry the same number, so no inline-assembler mnemonic
             * was ever found (FAULT 97 on `*LSS_X`). */
            unsigned long v = 0;
            size_t i = k + 1, n = strlen(tx);
            while (i < n) {
                if (tx[i] == '\'') {
                    if (i + 1 < n && tx[i + 1] == '\'') i++;      /* '' -> ' */
                    else break;                                   /* closing quote */
                }
                v = (v << 8) | xg_ebcdic_char((unsigned char)tx[i]);
                i++;
            }
            e.ival = (long)(int32_t)(uint32_t)v;
        }
        advance();
        return e;
    }
    if (is_ty(TOK_STRING)) {
        e.kind = EX_INTEGER;
        e.ival = (long)strlen(tokens[pos].text) - 2;
        e.isstr = 1;
        snprintf(e.name, sizeof e.name, "%.*s", (int)(strlen(tokens[pos].text) >= 2 ? strlen(tokens[pos].text) - 2 : 0), tokens[pos].text + 1);
        advance();
        return e;
    }
    advance();
    return e;
}

static expr_t make_binop(const char *op, expr_t left, expr_t right) {
    expr_t *l = malloc(sizeof *l);
    expr_t *r = malloc(sizeof *r);
    *l = left;
    *r = right;
    expr_t e = {0};
    e.kind = EX_BINOP;
    snprintf(e.op, sizeof e.op, "%s", op);
    e.left = l;
    e.right = r;
    return e;
}

/* Precedence levels, loosest first (level 0 is parsed outermost; SFL manual ch2 table):
 *   0: + - ! | ^   (! is inclusive or in IMP80)
 *   1: * / &
 *   2: << >>
 *   3: ** ****      (power, tightest)
 * Each level is left-associative except level 3. Relational and other operators are
 * below level 0. */
/* A true integer literal: a decimal constant's ival is only its truncated part, so folding
 * one as an integer would keep the double it also carries (2.5*2 stayed 2.5, 3*2.5 became 6). */
static int is_int_const(const expr_t *e) {
    return e->kind == EX_INTEGER && !e->isreal;
}

static int is_level_op(int level, const char *op) {
    switch (level) {
    case 0: return strcmp(op, "+") == 0 || strcmp(op, "-") == 0 || strcmp(op, "!") == 0 ||
                   strcmp(op, "|") == 0 || strcmp(op, "^") == 0 || strcmp(op, "!!") == 0;
    case 1: return strcmp(op, "*") == 0 || strcmp(op, "/") == 0 || strcmp(op, "//") == 0 || strcmp(op, "&") == 0;
    case 2: return strcmp(op, "<<") == 0 || strcmp(op, ">>") == 0;
    case 3: return strcmp(op, "**") == 0 || strcmp(op, "****") == 0;
    default: return 0;
    }
}

static expr_t parse_level(int level) {
    if (level > 3) return parse_primary();
    expr_t left = parse_level(level + 1);
    while (is_ty(TOK_OP) && is_level_op(level, tokens[pos].text)) {
        const char *op = tokens[pos].text;
        advance();
        /* power is right-associative: 2**3**2 is 2**(3**2) */
        expr_t right = parse_level(level == 3 ? level : level + 1);
        if (is_int_const(&left) && is_int_const(&right)) {
            long r = 0;
            if (apply_op(op, left.ival, right.ival, &r)) {
                left.ival = r;
                left.dval = (double)r;
                continue;
            }
        }
        left = make_binop(op, left, right);
    }
    return left;
}

static expr_t parse_expr(void) {
    expr_t left = parse_level(0);
    for (;;) {
        const char *op = NULL;
        if (is_ty(TOK_OP)) op = tokens[pos].text;
        if (!op ||
            strcmp(op, ".") != 0 &&
            strcmp(op, "==") != 0 && strcmp(op, "=") != 0 &&
            strcmp(op, "#") != 0 && strcmp(op, "<>") != 0 &&
            strcmp(op, "\\=") != 0 && strcmp(op, "\\==") != 0 &&
            strcmp(op, "<") != 0 && strcmp(op, ">") != 0 &&
            strcmp(op, "<=") != 0 && strcmp(op, ">=") != 0 && strcmp(op, "<-") != 0) {
            break;
        }
        advance();
        expr_t right = parse_level(0);
        if (strcmp(op, "<-") == 0) {
            /* `A<-B` in an expression is `A < -B`: `<-` is the truncating assignment only in
             * statement position.  imp8004 tests `OPND2_D<-31`, and read as an assignment the
             * condition left a bare OPND2_D statement behind. */
            op = "<";
            right = make_binop("-", lit_expr(0), right);
        }
        if (is_int_const(&left) && is_int_const(&right)) {
            long r = 0;
            if (apply_op(op, left.ival, right.ival, &r)) {
                left.ival = r;
                left.dval = (double)r;
                continue;
            }
        }
        left = make_binop(op, left, right);
    }
    return left;
}

/* Helper to check if a keyword is a routine/function header (not a SPEC) */
static int is_routine_header_kw(const char *kw);
static void read_name_words(char *out, size_t n);

/* Helper to check if keyword at current pos is a routine header */
static int is_routine_header_at(void);
static int is_string_fn_header_at(void);
static int is_string_fnspec_at(void);

/* ---- statement parser ------------------------------------------------- */

/* Append one statement to a list being built. */
static void append_stmt(stmt_t **head, stmt_t **tail, stmt_t *s) {
    if (!*head) *head = s;
    else (*tail)->next = s;
    *tail = s;
}

static void parse_block(stmt_t **out);

/* The statement kinds the manual's <ui> allows a trailing %IF/%UNLESS on.  A statement
 * that is a unit instruction has to consume its own trailing condition: `%MONITOR %IF c`
 * is a guarded monitor instruction and ends the statement, so the next line is NOT its
 * body (the manual's <restofss> is a condition with no instruction; a conditional whose
 * body is an instruction needs %THEN).  Dropping %MONITOR used to leave the condition
 * behind, and it was then read as a conditional over the following statement. */
static int is_unit_instruction(int kind) {
    return kind == ST_ASSIGN || kind == ST_CALL || kind == ST_STOP || kind == ST_STORE_ELEM ||
           kind == ST_GOTO || kind == ST_RETURN || kind == ST_RESULT || kind == ST_EXIT ||
           kind == ST_MONITOR || kind == ST_SIGNAL;
}
static void parse_else_part(stmt_t **out);
static void parse_then_part(stmt_t **out);

/* The rest of a string resolution S -> A.(D).B, after the "->". A and B are optional
 * names (left empty when omitted); D is any string expression in parentheses. */
/* NAME(...) followed by ':' is a switch label, not a routine call.  p is the NAME token. */
static int paren_label_at(int p) {
    if (p + 1 >= ntokens || tokens[p + 1].type != TOK_LPAREN) return 0;
    int depth = 0;
    for (int q = p + 1; q < ntokens; q++) {
        if (tokens[q].type == TOK_NEWLINE || tokens[q].type == TOK_EOF) return 0;
        if (tokens[q].type == TOK_LPAREN) depth++;
        else if (tokens[q].type == TOK_RPAREN && --depth == 0)
            return q + 1 < ntokens && strcmp(tokens[q + 1].text, ":") == 0;
    }
    return 0;
}

/* Chained resolution S -> A.(D1).B.(D2).C is S -> A.(D1).IMPPRIV0 and IMPPRIV0 -> B.(D2).C,
 * ANDed. Link d stores its B piece in IMPPRIVd. max_resolve_depth is the number of such
 * scratch strings the program needs; they are declared with IMPSTR. */
#define MAX_RESOLVE_CHAIN 4
static int max_resolve_depth = 0;

/* True if the token k places after pos has the given type (and text s, if not NULL). */
static int tok_is(int k, token_type_t ty, const char *s) {
    if (pos + k >= ntokens) return 0;
    if (tokens[pos + k].type != ty) return 0;
    return s == NULL || strcmp(tokens[pos + k].text, s) == 0;
}

static expr_t parse_resolve_at(expr_t src, int depth) {
    expr_t e;
    memset(&e, 0, sizeof e);
    e.kind = EX_RESOLVE;
    e.left = malloc(sizeof(expr_t));
    *e.left = src;
    e.nargs = 3;
    e.args = calloc(3, sizeof(expr_t));
    /* EX_NAME always, and an element/call is checked by emit_resolve: the string-array table
     * is filled while generating declarations, so it is empty here. */
    if (src.kind != EX_NAME && src.kind != EX_CALL) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "string resolution needs a string name or array element on its left\n");
        codegen_errors++;
        return e;
    }
    /* A piece is a string name, or a subscripted name NAME(i) (a %STRING array element) */
    if (is_ty(TOK_NAME)) {
        snprintf(e.args[0].name, sizeof e.args[0].name, "%s", tokens[pos].text);
        e.args[0].kind = EX_NAME;
        advance();
        if (is_ty(TOK_LPAREN)) {
            advance();
            e.args[0].kind = EX_CALL;
            e.args[0].args = calloc(1, sizeof(expr_t));
            e.args[0].args[0] = parse_expr();
            e.args[0].nargs = 1;
            if (!is_ty(TOK_RPAREN)) goto bad;
            advance();
        }
        if (!is_op(".")) goto bad;
        advance();
    }
    if (!is_ty(TOK_LPAREN)) goto bad;
    advance();
    e.args[1] = parse_expr();
    if (!is_ty(TOK_RPAREN)) goto bad;
    advance();
    if (is_op(".") && tok_is(1, TOK_NAME, NULL) && tok_is(2, TOK_OP, ".") && tok_is(3, TOK_LPAREN, NULL)) {
        /* A.(D1).B.(D2).C: B becomes the scratch string IMPPRIVd, and B.(D2).C is parsed as a
         * second resolution of it. emit_resolve ANDs the two. */
        if (depth + 1 >= MAX_RESOLVE_CHAIN) {
            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "too many chained string resolutions (at most %d)\n", MAX_RESOLVE_CHAIN - 1);
            codegen_errors++;
            return e;
        }
        snprintf(e.args[2].name, sizeof e.args[2].name, "IMPPRIV%d", depth);
        e.args[2].kind = EX_NAME;
        if (depth + 1 > max_resolve_depth) max_resolve_depth = depth + 1;
        advance();   /* the '.' before B; B itself is parsed by the next link */
        expr_t priv;
        memset(&priv, 0, sizeof priv);
        priv.kind = EX_NAME;
        snprintf(priv.name, sizeof priv.name, "%s", e.args[2].name);
        e.more = malloc(sizeof(expr_t));
        *e.more = parse_resolve_at(priv, depth + 1);
        return e;
    }
    if (is_op(".")) {
        advance();
        if (!is_ty(TOK_NAME)) goto bad;
        snprintf(e.args[2].name, sizeof e.args[2].name, "%s", tokens[pos].text);
        e.args[2].kind = EX_NAME;
        advance();
        if (is_ty(TOK_LPAREN)) {
            /* ... or a subscripted piece, e.g. S(J+1) */
            advance();
            e.args[2].kind = EX_CALL;
            e.args[2].args = calloc(1, sizeof(expr_t));
            e.args[2].args[0] = parse_expr();
            e.args[2].nargs = 1;
            if (!is_ty(TOK_RPAREN)) goto bad;
            advance();
        }
    }
    if (is_op(".")) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "malformed string resolution, expected S -> A.(D).B\n");
        codegen_errors++;
    }
    return e;
bad:
    fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "malformed string resolution, expected S -> A.(D).B\n");
    codegen_errors++;
    return e;
}

static expr_t parse_resolve(expr_t src) {
    return parse_resolve_at(src, 0);
}

/* A condition term: a comparison, or a string resolution S -> A.(D).B. */
static expr_t parse_cond_term(void) {
    if (is_kw("%NOT")) {
        /* %NOT c: a unary condition node (op "%NOT", operand in left) */
        advance();
        expr_t operand = parse_cond_term();
        expr_t n;
        memset(&n, 0, sizeof n);
        n.kind = EX_BINOP;
        snprintf(n.op, sizeof n.op, "%s", "%NOT");
        n.left = malloc(sizeof(expr_t));
        *n.left = operand;
        return n;
    }
    expr_t e = parse_expr();
    if (is_op("->")) {
        advance();
        e = parse_resolve(e);
    }
    return e;
}

/* True when the tokens in [from,to) are a constant-false condition term. Parentheses
 * around the term are ignored, since a dead %AND side can carry them. */
static int cond_term_is_false(int from, int to) {
    while (from < to && tokens[from].type == TOK_LPAREN) from++;
    while (to > from && tokens[to - 1].type == TOK_RPAREN) to--;
    long v = 0;
    return fold_cond(from, to, &v) && !v;
}

/* True when the tokens in [from,to) are a constant-true condition term. */
static int cond_term_is_true(int from, int to) {
    while (from < to && tokens[from].type == TOK_LPAREN) from++;
    while (to > from && tokens[to - 1].type == TOK_RPAREN) to--;
    long v = 0;
    return fold_cond(from, to, &v) && v;
}

/* A %IF/%UNLESS/%WHILE condition: terms joined by %AND (left-nested binops).
 * A group with a constant-false term is always false, so it becomes the constant 0 and
 * its other terms are never compiled (their names need not be declared). */
static expr_t parse_cond_and(void) {
    int dead = 0;
    int from = pos;
    expr_t e = parse_cond_term();
    if (cond_term_is_false(from, pos)) dead = 1;
    while (is_kw("%AND")) {
        advance();
        from = pos;
        expr_t r = parse_cond_term();
        if (cond_term_is_false(from, pos)) dead = 1;
        e = make_binop("%AND", e, r);
    }
    if (dead) {
        expr_t zero;
        memset(&zero, 0, sizeof zero);
        zero.kind = EX_INTEGER;
        zero.ival = 0;
        return zero;
    }
    return e;
}

/* %OR joins %AND groups; %AND binds tighter. */
static expr_t parse_cond(void) {
    int live = 0, nlive = 0;
    expr_t acc;
    memset(&acc, 0, sizeof acc);
    int from = pos;
    expr_t e = parse_cond_and();
    if (cond_term_is_true(from, pos)) live = 1;
    /* A constant-false term is dropped from the tree, so its names need not be declared. */
    if (!cond_term_is_false(from, pos)) { acc = e; nlive = 1; }
    while (is_kw("%OR")) {
        advance();
        from = pos;
        expr_t r = parse_cond_and();
        if (cond_term_is_true(from, pos)) live = 1;
        if (cond_term_is_false(from, pos)) continue;
        acc = nlive ? make_binop("%OR", acc, r) : r;
        nlive++;
    }
    if (live) {
        /* a constant-true %OR group is always true; its other terms are never compiled */
        expr_t one;
        memset(&one, 0, sizeof one);
        one.kind = EX_INTEGER;
        one.ival = 1;
        return one;
    }
    if (nlive == 0) {
        /* every term is constant-false: the group is false */
        expr_t zero;
        memset(&zero, 0, sizeof zero);
        zero.kind = EX_INTEGER;
        zero.ival = 0;
        return zero;
    }
    return acc;
}

/* block_nest > 0 inside a routine or %START body (ended by %END/%FINISH).
 * one_stmt_mode makes a list stop after one statement (IF/WHILE bodies). */
static int block_nest = 0;
static int one_stmt_mode = 0;
/* no_postfix suppresses the trailing %WHILE/%UNTIL of a statement, so that the siblings of
 * an %AND-joined group do not each take the test the group as a whole is meant to take. */
static int no_postfix = 0;

static void parse_stmt_list(stmt_t **out);

/* Body of %CYCLE ... %REPEAT (the %REPEAT is consumed here). Used by %CYCLE and by %WHILE ... %CYCLE. */
static void parse_cycle_body(stmt_t *s) {
    int saved = one_stmt_mode;
    one_stmt_mode = 0;
    cycle_nest++;
    block_nest++;
    parse_stmt_list(&s->body);
    block_nest--;
    cycle_nest--;
    one_stmt_mode = saved;
    if (is_kw("%REPEAT")) advance();
}

/* A %CYCLE is counted when a comma follows on the same line (v=a,step,limit). */
static int cycle_is_counted(void) {
    int depth = 0;
    for (int k = pos; k < ntokens; k++) {
        if (tokens[k].type == TOK_NEWLINE || tokens[k].type == TOK_EOF) break;
        if (tokens[k].type == TOK_LPAREN) depth++;
        else if (tokens[k].type == TOK_RPAREN) depth--;
        else if (tokens[k].type == TOK_COMMA && depth == 0) return 1;
    }
    return 0;
}

/* A declared name may contain spaces (SAFE IS READ, DUMP TABLE, UPDATE TIME).  A use site
 * arrives with the words joined, so a declaration joins them the same way: read every NAME
 * token in a run and concatenate. */
static void read_name_words(char *out, size_t n) {
    size_t j = 0;
    out[0] = '\0';
    while (is_ty(TOK_NAME)) {
        const char *t = tokens[pos].text;
        for (size_t i = 0; t[i] && j + 1 < n; i++) out[j++] = t[i];
        out[j] = '\0';
        advance();
    }
}

static void parse_stmt_list(stmt_t **out) {
    stmt_t *head = NULL, *tail = NULL;
    for (;;) {
        if (pos >= ntokens) break;
        if (is_ty(TOK_EOF)) break;
        /* %ENDOFLIST is lexed as %END %OFLIST: it closes a constant list, not the body.
         * It is often used with no list open (e.g. at the head of a file), so it is skipped silently
         * and the routines after it are kept. */
        if (is_kw("%END") && pos + 1 < ntokens && tokens[pos + 1].type == TOK_KEYWORD &&
            strcasecmp(tokens[pos + 1].text, "%OFLIST") == 0) {
            advance();
            advance();
            continue;
        }
        /* %ENDOFPROGRAM is lexed as %END %OFPROGRAM: the end of the source, not a statement. */
        if (is_kw("%END") && pos + 1 < ntokens && tokens[pos + 1].type == TOK_KEYWORD &&
            strncasecmp(tokens[pos + 1].text, "%OF", 3) == 0) break;
        /* Inside a routine or %START body, %END/%FINISH ends the body (the caller consumes it). */
        if (block_nest > 0 && (is_kw("%END") || is_kw("%FINISH"))) break;
        /* %REPEAT closes the innermost %CYCLE body (the caller consumes it). */
        if (cycle_nest > 0 && is_kw("%REPEAT")) break;
        /* %START ... %FINISH: parse as a nested block and splice its statements in. */
        if (is_kw("%START") || is_kw("%%START") || is_kw("%BEGIN")) {
            int is_begin = is_kw("%BEGIN");   /* %BEGIN is a scope for the renamer */
            advance();
            stmt_t *sub = NULL;
            int saved = one_stmt_mode;
            one_stmt_mode = 0;
            block_nest++;
            parse_stmt_list(&sub);
            block_nest--;
            one_stmt_mode = saved;
            if (is_kw("%END") || is_kw("%FINISH")) advance();
            if (sub) {
                if (!head) head = sub;
                else tail->next = sub;
                tail = sub;
                while (tail->next) tail = tail->next;
                if (is_begin) {
                    /* Mark the block's extent: a declaration inside it keeps a name of its
                     * own, and the name it hid belongs to the outer block again afterwards. */
                    sub->scope_start = 1;
                    tail->scope_end = 1;
                }
            }
            if (one_stmt_mode) break;
            continue;
        }
        if (is_ty(TOK_NEWLINE)) { advance(); continue; }

        /* Skip punctuation like ; */
        if (is_ty(TOK_OP) && strcmp(tokens[pos].text, ";") == 0) {
            advance();
            continue;
        }

        /* Routine header: parse the name, skip the parameter list, then parse the body */
        if (is_routine_header_at()) {
            stmt_t *r = calloc(1, sizeof *r);
            if (!r) { *out = head; return; }
            r->line = tokens[pos].line;
            r->kind = ST_ROUTINE;
            if (is_string_fn_header_at()) {
                /* %STRING(n) %FN NAME: the result length is kept in rhs */
                snprintf(r->type, sizeof r->type, "%s", "%STRINGFN");
                r->rhs.ival = (long)tokens[pos + 2].value;
                for (int k = 0; k < 5; k++) advance();
                /* The name may be several words (%STRING(255)%FN I TO TSN): reading only
                 * the first left the signature under "I", so calls to it were not string
                 * calls and could not be passed as string arguments (b02direct). */
                if (is_ty(TOK_NAME)) read_name_words(r->name, sizeof r->name);
            } else {
                snprintf(r->type, sizeof r->type, "%s", tokens[pos].text);
                /* IMP80 keywords are case-insensitive: %stringfn is the same routine type as
                 * %STRINGFN.  Kept verbatim, its signature had isstr 0, so calls to it could not
                 * be used where a %STRING was expected (b02direct's `I TO TSN`). */
                for (char *tp = r->type; *tp; tp++) *tp = (char)toupper((unsigned char)*tp);
                /* %EXTERNALINTEGERFUNCTION NAME(params) followed by its body defines the
                 * function: without this the body was compiled as module-level code, so its
                 * parameters and %RESULT were undefined (b01conn's DMODE). */
                if (strcasecmp(r->type, "%EXTERNALINTEGERFUNCTION") == 0 ||
                    strcasecmp(r->type, "%SYSTEMINTEGERFUNCTION") == 0)
                    snprintf(r->type, sizeof r->type, "%s", "%INTEGERFN");
                /* A bare %STRINGFN NAME gives no length. imp8004.imp uses this form with a
                 * %STRING(255) spec, so the result takes the 255-character maximum. */
                /* %EXTERNALSTRINGFN / %SYSTEMSTRINGFN are string functions too (b03user.imp FROMSTRING). */
                if (strcasecmp(r->type, "%EXTERNALSTRINGFN") == 0 || strcasecmp(r->type, "%SYSTEMSTRINGFN") == 0)
                    snprintf(r->type, sizeof r->type, "%s", "%STRINGFN");
                if (strcmp(r->type, "%STRINGFN") == 0) r->rhs.ival = 255;
                advance();
                if (is_ty(TOK_NAME)) read_name_words(r->name, sizeof r->name);
            }
            /* A definition's own name is a known symbol: DDAP(DRAT,0,0) passes the address
             * of the function defined above it in the same module (b01conn). */
            if (r->name[0]) add_known(r->name);
            /* A %...FN body is a function: a bare reference to its name is a call with no arguments. */
            if (is_ty(TOK_NAME)) advance();
            int depth = 0;
            int safety = 0;
            /* Parameters: names at depth 1 that follow '(', ',', ')' or a type keyword. */
            stmt_t *ph = NULL, *pt = NULL;
            int prec = -1;  /* format of a pending %RECORD(FMT) parameter, or -1 */
            int parr = 0;   /* the pending %RECORD(FMT) parameter is %ARRAYNAME */
            int pstr = 0;   /* the current parameter group is %STRING */
            int pref = 0;   /* the current parameter group is %STRINGNAME */
            long pslen = 0; /* its length, from %STRING(n) */
            int pbyname = 0; /* the current group is passed by name */
            int pbase = -1;  /* its type: 0 INTEGER, 1 LONGINTEGER */
            int preal = 0;   /* the current group is %LONGREAL (8-byte double) */
            /* `%RECORD(F)%NAME A,B` declares two record parameters: the format, the %NAME and the
             * %ARRAYNAME of the group stay in force for the names that follow the commas until
             * another type starts.  Only the first name used to be a record; B became a plain
             * integer cell, so passing it on handed the callee the cell's own address. */
            int srec = -1, sarr = 0, sptr = 0;
            while (pos < ntokens && safety < 1000) {
                /* %RECORD(FMT) %NAME P: skip the format name, remember its format for P. */
                if (is_kw("%RECORD") && pos + 3 < ntokens && tokens[pos + 1].type == TOK_LPAREN &&
                    tokens[pos + 2].type == TOK_NAME && tokens[pos + 3].type == TOK_RPAREN) {
                    prec = find_rfmt(tokens[pos + 2].text);
                    parr = pos + 4 < ntokens && tokens[pos + 4].type == TOK_KEYWORD &&
                           strcasecmp(tokens[pos + 4].text, "%ARRAYNAME") == 0;
                    srec = prec; sarr = parr;
                    sptr = pos + 4 < ntokens && tokens[pos + 4].type == TOK_KEYWORD &&
                           strcasecmp(tokens[pos + 4].text, "%NAME") == 0;
                    /* %RECORD(F)%ARRAY is not a parameter spelling.  Left to itself it
                     * becomes a by-value record parameter whose fields address the
                     * argument's first word, so every access in the routine silently reads
                     * and writes the wrong place.  %ARRAYNAME passes the array's address. */
                    if (pos + 4 < ntokens && tokens[pos + 4].type == TOK_KEYWORD &&
                        strcasecmp(tokens[pos + 4].text, "%ARRAY") == 0 &&
                        !(pos + 5 < ntokens && tokens[pos + 5].type == TOK_KEYWORD &&
                          strcasecmp(tokens[pos + 5].text, "%NAME") == 0)) {
                        fprintf(stderr, "imp80: line %d: ", tokens[pos].line);
                        fprintf(stderr, "%%RECORD(F)%%ARRAY is not a record-array parameter "
                                        "(write %%RECORD(F)%%ARRAYNAME)\n");
                        codegen_errors++;
                    }
                    pstr = 0;
                    pref = 0;
                    pos += 4;
                    safety++;
                    continue;
                }
                if (tokens[pos].type == TOK_KEYWORD && depth == 1 &&
                    strcasecmp(tokens[pos].text, "%NAME") != 0 &&
                    strcasecmp(tokens[pos].text, "%ARRAYNAME") != 0 &&
                    strcasecmp(tokens[pos].text, "%ARRAY") != 0) srec = -1;   /* a new type ends the record group */
                if (tokens[pos].type == TOK_KEYWORD && depth == 1) {
                    /* the type keyword applies to the names that follow, up to the next type */
                    pref = strcasecmp(tokens[pos].text, "%STRINGNAME") == 0;
                    pstr = strcasecmp(tokens[pos].text, "%STRING") == 0;
                    pbyname = byname_keyword(tokens[pos].text, &pbase);
                    preal = strcasecmp(tokens[pos].text, "%LONGREAL") == 0 ||
                            strcasecmp(tokens[pos].text, "%REAL") == 0;
                    pslen = 0;
                    if (pstr && pos + 1 < ntokens && tokens[pos + 1].type == TOK_LPAREN) {
                        /* The length is a constant expression: a literal, a %CONSTINTEGER name (as in
                         * `%INTEGERFN EQUSER(%STRING(MAXTCPNAME) USER,PASSU)`), or an expression.
                         * Evaluate it as the declaration path does; tokens past the closing ')'
                         * are left for the scan below, which treats the first name as the
                         * parameter of this group, as it does for a literal length. */
                        pos += 2;   /* the keyword and the '(' */
                        expr_t len = parse_expr();
                        long v = 0;
                        if (eval_const(&len, &v) && v > 0) pslen = v;
                        if (pos < ntokens && tokens[pos].type == TOK_RPAREN) pos++;  /* the ')' */
                    }
                }
                if (tokens[pos].type == TOK_NAME && depth == 1 && pos > 0) {
                    const token_t *pv = &tokens[pos - 1];
                    int is_param = pv->type == TOK_LPAREN || pv->type == TOK_RPAREN || pv->type == TOK_KEYWORD ||
                                   pv->type == TOK_COMMA;
                    int recmore = 0;   /* a further name of a %RECORD(F)%NAME group */
                    if (is_param && prec < 0 && srec >= 0 && pv->type == TOK_COMMA) {
                        prec = srec; parr = sarr; recmore = 1;
                    }
                    stmt_t *pd = is_param ? calloc(1, sizeof *pd) : NULL;
                    if (pd) {
                        pd->kind = ST_DECL;
                        pd->is_param = 1;
                        snprintf(pd->name, sizeof pd->name, "%s", tokens[pos].text);
                        if (prec >= 0) {
                            /* record parameter: a %RECORD decl, registered by begin_routine.
                             * %RECORD(F)%NAME P is by name: the cell holds the caller's
                             * address, so its fields are reached through it. */
                            int pptr = (pv->type == TOK_KEYWORD && strcasecmp(pv->text, "%NAME") == 0) ||
                                       (recmore && sptr);
                            snprintf(pd->type, sizeof pd->type, "%s", parr ? "%ARRPARAM" : pptr ? "%RECORDPARAM" : "%RECORD");
                            pd->index.ival = prec;
                            pd->index.nargs = parr ? 0 : 1;
                            pd->rhs.ival = (rfmts[prec].size + 3) / 4;
                        } else {
                            if (pbyname) {
                                snprintf(pd->type, sizeof pd->type, "%s", "%NAMEPARAM");
                                pd->rhs.ival = pbase;
                            } else {
                                snprintf(pd->type, sizeof pd->type, "%s", pref ? "%STRNAMEPARAM" : pstr ? "%STRPARAM" : preal ? "%REALPARAM" : (pbase == 1 && !pstr && !pref) ? "%LONGPARAM" : "%PARAM");
                                pd->rhs.ival = pstr ? pslen : 0;
                            }
                        }
                        prec = -1;
                        parr = 0;
                        append_stmt(&ph, &pt, pd);
                        declare_sym(pd->name, SYM_SCALAR, 1);
                    }
                }
                if (tokens[pos].type == TOK_LPAREN) depth++;
                else if (tokens[pos].type == TOK_RPAREN) { if (depth > 0) depth--; else break; }
                else if (is_ty(TOK_NEWLINE) && depth == 0) { advance(); break; }
                else if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT")) break;
                advance();
                safety++;
            }
            if (safety >= 1000) fprintf(stderr, "WARNING: header skip safety limit hit at pos=%d\n", pos);
            int saved = one_stmt_mode;
            one_stmt_mode = 0;
            /* The body has a scope of its own: a %RECORDFORMAT declared in it is local. */
            int rid = ++parse_routine_seq;
            if (routine_scope_depth < 64) routine_scope_stack[routine_scope_depth++] = rid;
            block_nest++;
            parse_stmt_list(&r->body);
            block_nest--;
            if (routine_scope_depth > 0) routine_scope_depth--;
            one_stmt_mode = saved;
            if (is_kw("%END") || is_kw("%FINISH")) advance();
            if (ph) { pt->next = r->body; r->body = ph; }
            append_stmt(&head, &tail, r);
            continue;
        }

        stmt_t *s = calloc(1, sizeof *s);
        if (!s) { *out = head; return; }
        s->line = tokens[pos].line;

        /* Inline assembler: the lexer gives the whole instruction as one token whose
         * text starts with `*`.  Keep the text; compile_one_stmt emits it. */
        if (tokens[pos].type == TOK_OP && tokens[pos].text[0] == '*') {
            s->kind = ST_ASM;
            snprintf(s->name, sizeof s->name, "%s", tokens[pos].text + 1);
            advance();
            append_stmt(&head, &tail, s);
            continue;
        }

        if (is_kw("%ONEVENT") || (is_kw("%ON") && pos + 1 < ntokens &&
                                    tokens[pos + 1].type == TOK_KEYWORD &&
                                    strcasecmp(tokens[pos + 1].text, "%EVENT") == 0)) {
            /* %ON and %EVENT are two keywords in the source; a lexer that joins them
             * presents %ONEVENT instead. */
            advance();
            if (is_kw("%EVENT")) advance();
            s->kind = ST_ONEVENT;
            /* %ON %EVENT <nlist> %START ... %FINISH.  The list names the events the body
             * handles, so it is kept rather than skipped; a sub-event or comment on the same
             * line is ignored. */
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                if (is_kw("%START") || is_kw("%%START") || is_kw("%BEGIN") || is_kw("%FINISH")) break;
                if (is_ty(TOK_INT) && tokens[pos].value >= 0 && tokens[pos].value < 32)
                    s->evmask |= 1u << (unsigned)tokens[pos].value;
                advance();
            }
            if (is_kw("%START") || is_kw("%%START") || is_kw("%BEGIN")) {
                advance();
                int saved = one_stmt_mode;
                one_stmt_mode = 0;
                block_nest++;      /* its %FINISH closes the handler, not the enclosing block */
                parse_stmt_list(&s->body);
                block_nest--;
                one_stmt_mode = saved;
                if (is_kw("%FINISH") || is_kw("%END")) advance();
            }
        } else if (is_kw("%SIGNALEVENT") || is_kw("%SIGNAL")) {
            /* %SIGNAL %EVENT <const>[, <exprn>]: force an event.  The sub-event expression is
             * not modelled, so it is skipped. */
            int compound = is_kw("%SIGNALEVENT");
            advance();
            if (!compound && is_kw("%EVENT")) advance();
            s->kind = ST_SIGNAL;
            if (is_ty(TOK_INT) && tokens[pos].value >= 0 && tokens[pos].value < 32)
                s->evmask |= 1u << (unsigned)tokens[pos].value;
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                    break;
                advance();
            }
        } else if (is_kw("%MONITOR")) {
            /* %MONITOR passes control to a run-time diagnostic package; an implementation
             * without one makes it a null instruction (manual 4.2.4).  It is still an
             * instruction, so a trailing %IF/%UNLESS guards it and stops there. */
            advance();
            s->kind = ST_MONITOR;
        } else if (is_kw("%UNLESS")) {
            advance();
            s->kind = ST_UNLESS;
            s->rhs = parse_cond();
            if (is_kw("%THEN")) advance();
            parse_block(&s->thenp);
            if (is_kw("%ELSE") || is_kw("%ELSESTART")) parse_else_part(&s->elsesp);
        } else if (is_kw("%IF")) {
            advance();
            s->kind = ST_IF;
            int cstart = pos;
            s->rhs = parse_cond();
            long cv = 0;
            int folded = fold_cond(cstart, pos, &cv);
            if (is_kw("%THEN")) advance();
            if (!folded) {
                parse_then_part(&s->thenp);
                if (is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%ELSEIF")) parse_else_part(&s->elsesp);
            } else {
                /* Condition known at compile time: keep only the live branch, and parse the
                 * dead one quietly so its declarations are not generated or reported. */
                int dead_then = !cv;
                stmt_t *thenl = NULL, *elsel = NULL;
                /* A dead branch's formats, records and names must not take effect either:
                 * a later %RECORDFORMAT of the same name would otherwise replace the live one. */
                decl_mark_t mark_then;
                decl_mark(&mark_then);
                quiet += dead_then;
                parse_then_part(&thenl);
                quiet -= dead_then;
                if (dead_then) decl_restore(&mark_then);
                if (is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%ELSEIF")) {
                    decl_mark_t mark_else;
                    decl_mark(&mark_else);
                    quiet += !dead_then;
                    parse_else_part(&elsel);
                    quiet -= !dead_then;
                    if (!dead_then) decl_restore(&mark_else);
                }
                s->thenp = cv ? thenl : NULL;
                s->elsesp = cv ? NULL : elsel;
                s->folded_if = 1;
                memset(&s->rhs, 0, sizeof s->rhs);
                s->rhs.kind = EX_INTEGER;
                s->rhs.ival = cv;
            }
        } else if (is_kw("%WHILE") || is_kw("%UNTIL")) {
            /* %WHILE cond %CYCLE tests before the body; %UNTIL cond %CYCLE tests after it
             * (a do-until loop), so the body runs at least once. */
            s->until_pre = is_kw("%UNTIL");
            advance();
            s->kind = ST_WHILE;
            s->rhs = parse_cond();
            if (is_kw("%CYCLE")) {
                advance();
                parse_cycle_body(s);
            } else {
                parse_block(&s->body);
            }
        } else if (is_kw("%RESULT")) {
            advance();
            if (is_ty(TOK_OP) && strcmp(tokens[pos].text, "=") == 0) advance();
            s->kind = ST_RESULT;
            s->rhs = parse_expr();
        } else if (is_kw("%EXIT")) {
            advance();
            s->kind = ST_EXIT;
        } else if (is_kw("%CONTINUE")) {
            /* %CONTINUE: take the loop's next iteration, skipping the rest of the body
             * (ST_SKIP jumps to the enclosing loop's continuation label) */
            advance();
            s->kind = ST_SKIP;
            s->sw_decl = 0;
        } else if (is_kw("%FOR")) {
            /* %FOR v=a,step,limit %CYCLE body %REPEAT: the counted loop, written with
             * %FOR instead of %CYCLE.  Without this the %FOR is skipped and the bare
             * %CYCLE that follows loops until %EXIT -- forever. */
            advance();
            s->kind = ST_CYCLE;
            if (is_ty(TOK_NAME)) {
                snprintf(s->name, sizeof s->name, "%s", tokens[pos].text);
                advance();
                if (is_ty(TOK_OP) && strcmp(tokens[pos].text, "=") == 0) advance();
                s->rhs = parse_expr();
                if (is_ty(TOK_COMMA)) advance();
                s->index = parse_expr();
                if (is_ty(TOK_COMMA)) advance();
                s->limit = parse_expr();
            }
            if (is_kw("%CYCLE")) advance();   /* the body's introducer */
            parse_cycle_body(s);
        } else if (is_kw("%CYCLE")) {
            advance();
            s->kind = ST_CYCLE;
            if (is_ty(TOK_NAME) && cycle_is_counted()) {
                snprintf(s->name, sizeof s->name, "%s", tokens[pos].text);
                advance();
                if (is_ty(TOK_OP) && strcmp(tokens[pos].text, "=") == 0) advance();
                s->rhs = parse_expr();
                if (is_ty(TOK_COMMA)) advance();
                s->index = parse_expr();
                if (is_ty(TOK_COMMA)) advance();
                s->limit = parse_expr();
            }
            parse_cycle_body(s);
            if (!s->name[0] && is_kw("%UNTIL")) {
                advance();
                s->has_until = 1;
                s->until = parse_cond();
            }
        } else if (is_kw("%STOP")) {
            advance();
            s->kind = ST_STOP;
        } else if (is_kw("%FREE")) {
            advance();
            s->kind = ST_FREE;
            if (!is_ty(TOK_NAME)) {
                fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "%%FREE needs an array name\n");
                codegen_errors++;
            }
            snprintf(s->name, sizeof s->name, "%s", tokens[pos].text);
            advance();
        } else if (is_kw("%RETURN")) {
            advance();
            s->kind = ST_RETURN;
        } else if (is_kw("%CONST") && !split_const_at(pos)) {
            advance();
            if (is_ty(TOK_NAME)) {
                char nm[64];
                snprintf(nm, sizeof nm, "%s", tokens[pos].text);
                advance();
                if (is_op(":")) advance();
                if (is_op("=")) advance();
                expr_t val = parse_expr();
                s->kind = ST_CONST;
                snprintf(s->name, sizeof s->name, "%s", nm);
                s->rhs = val;
                /* Record the value while parsing, as the %CONSTINTEGER declaration path
                 * does: a bare %CONST name is otherwise only a statement, so a later
                 * reference to it was reported as undeclared. */
                long cv = 0;
                if (!val.isstr && eval_const(&val, &cv)) record_pconst(nm, cv);
                if (val.kind == EX_INTEGER && val.isreal) record_preal(nm, val.dval);
            }
        } else if (!is_string_fn_header_at() && (is_string_fnspec_at() || is_kw("%EXTERNALROUTINESPEC") || is_kw("%SYSTEMROUTINESPEC") ||
           is_kw("%EXTERNALROUTINE") || is_kw("%SYSTEMROUTINE") ||
           is_kw("%EXTERNALINTEGERFNSPEC") || is_kw("%EXTERNALSTRINGFNSPEC") || is_kw("%SYSTEMSTRINGFNSPEC") ||
           is_kw("%EXTERNALLONGINTEGERFNSPEC") || is_kw("%EXTERNALLONGINTEGERSPEC") ||
           is_kw("%EXTERNALINTEGERSPEC") ||
           is_kw("%EXTERNALLONGREALFNSPEC") ||
           is_kw("%SYSTEMINTEGERMAPSPEC") || is_kw("%EXTERNALINTEGERMAPSPEC") ||
           is_kw("%SYSTEMINTEGERSPEC") || is_kw("%INTEGERFNSPEC") ||
           is_kw("%STRINGFNSPEC") || is_kw("%LONGINTEGERFNSPEC") ||
           is_kw("%BYTEINTEGERFNSPEC") || is_kw("%REALFNSPEC") ||
           is_kw("%LONGREALFNSPEC") || is_kw("%ROUTINESPEC") ||
           is_kw("%%ROUTINESPEC") || is_kw("%%INTEGERFNSPEC"))) {
            int is_str_fn_spec = is_string_fnspec_at();
            int strfnspec_len = 255;
            if (is_str_fn_spec && pos + 2 < ntokens && tokens[pos + 2].type == TOK_INT)
                strfnspec_len = (int)tokens[pos + 2].value;
            if (is_str_fn_spec) pos += 4;   /* skip %STRING(n) to reach %FNSPEC */
            int is_fn = is_str_fn_spec || strstr(tokens[pos].text, "FNSPEC") != NULL;
            int is_str_fn = is_str_fn_spec || strstr(tokens[pos].text, "STRINGFNSPEC") != NULL;
            /* A scalar spec names an external variable, which a plain reference may use. */
            int is_scalar_spec = is_kw("%EXTERNALINTEGERSPEC") || is_kw("%EXTERNALLONGINTEGERSPEC");
            advance();
            /* The declared name may be on the next line (`%EXTERNALSTRINGFNSPEC %C` then the
             * name, as in b02direct): the lexer drops the %C, leaving only the newline. */
            while (is_kw("%C") || is_ty(TOK_NEWLINE)) advance();
            /* Parse routine name */
            if (is_ty(TOK_NAME)) {
                char nm[64];
                read_name_words(nm, sizeof nm);
                add_extern(nm);
                if (is_scalar_spec) add_known(nm);
                if (is_fn) add_fnspec(nm);
                register_spec_sig(nm);
                /* A %STRINGFNSPEC leaves its value in NAME_RESULT, as a %STRINGFN does. */
                if (is_str_fn) {
                    add_strfnspec(nm, strfnspec_len);
                    for (int si = 0; si < nsigs; si++)
                        if (strcmp(sigs[si].name, nm) == 0) sigs[si].isstr = 1;
                    /* the result string is NAME_RESULT, defined by the module that owns NAME */
                    char rname[2 * MAX_IDENT + 16];
                    snprintf(rname, sizeof rname, "%s_RESULT", nm);
                    add_extern(rname);
                }
            }
            /* Skip parameter list and rest until newline or END */
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                    break;
                advance();
            }
            free(s);
            continue;
        } else if (is_kw("%INTEGERFN") || is_kw("%STRINGFN") || is_kw("%LONGINTEGERFN") ||
                   is_kw("%BYTEINTEGERFN") || is_kw("%REALFN") || is_kw("%LONGREALFN")) {
            /* Function specification at module level - just add to externs */
            advance();
            if (is_ty(TOK_NAME)) {
                char nm[64];
                read_name_words(nm, sizeof nm);
                add_extern(nm);
                add_fnspec(nm);
            }
            /* Skip parameter list and rest until newline or END */
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                    break;
                advance();
            }
            free(s);
            continue;
        } else if (is_kw("%RECORDFORMAT") || (is_kw("%RECORD") && pos + 1 < ntokens && tokens[pos + 1].type == TOK_KEYWORD && strcasecmp(tokens[pos + 1].text, "%FORMAT") == 0)) {
            parse_record_format();
            free(s);
            continue;
        } else if (is_kw("%CONSTRECORD")) {
            parse_const_record(&head, &tail);
            free(s);
            continue;
        } else if (is_kw("%INTEGERARRAYNAME") || is_kw("%LONGINTEGERARRAYNAME")) {
            char aname_kw[64];
            snprintf(aname_kw, sizeof aname_kw, "%s", tokens[pos].text);
            advance();
            while (is_ty(TOK_NAME)) {
                stmt_t *ds = calloc(1, sizeof *ds);
                if (ds) {
                    ds->kind = ST_DECL;
                    snprintf(ds->type, sizeof ds->type, "%s", aname_kw);
                    snprintf(ds->name, sizeof ds->name, "%s", tokens[pos].text);
                    declare_sym(tokens[pos].text, SYM_ARRAY, 1);
                    if (strcmp(aname_kw, "%LONGINTEGERARRAYNAME") == 0) {
                        sym_t *as = find_sym(tokens[pos].text);
                        if (as) as->islong = 1;
                    }
                    if (!head) head = ds;
                    else tail->next = ds;
                    tail = ds;
                }
                advance();
                if (!is_comma()) break;
                advance();
            }
            skip_to_eol();
            free(s);
            continue;
        } else if (is_const_arrayname_kw()) {
            parse_const_arrayname(&head, &tail);
            free(s);
            continue;
        } else if (is_kw("%RECORD") || is_kw("%OWNRECORD")) {
            parse_record_decl(&head, &tail);
            free(s);
            continue;
        } else if (is_kw("%EXTERNALINTEGER") || is_kw("%EXTERNALLONGINTEGER")) {
            /* %EXTERNALINTEGER NAME[=0] is a definition, not a spec: one global word
             * (two words for %EXTERNALLONGINTEGER). */
            int is_long = is_kw("%EXTERNALLONGINTEGER");
            advance();
            /* A comma list declares each name: %EXTERNALINTEGER A,B */
            while (is_ty(TOK_NAME)) {
                char nm[64];
                long init_v = 0;
                int has_v = 0;
                snprintf(nm, sizeof nm, "%s", tokens[pos].text);
                advance();
                if (is_op("=")) {
                    advance();
                    expr_t iv = parse_expr();
                    init_v = iv.ival; has_v = 1;
                    if (!(iv.kind == EX_INTEGER && (!is_long || iv.ival == 0))) {
                        fprintf(stderr, "codegen: %%EXTERNAL%s %s: only a zero initial value is supported\n",
                                is_long ? "LONGINTEGER" : "INTEGER", nm);
                        exit(1);
                    }
                }
                stmt_t *ds = calloc(1, sizeof *ds);
                if (ds) {
                    ds->kind = ST_DECL;
                    snprintf(ds->type, sizeof ds->type, "%s", is_long ? "%LONGINTEGER" : "%INTEGER");
                    snprintf(ds->name, sizeof ds->name, "%s", nm);
                    if (has_v && !is_long) {
                        /* the initial value is the word the external is defined with */
                        ds->vals = malloc(sizeof(long));
                        if (ds->vals) { ds->vals[0] = init_v; ds->nvals = 1; }
                    }
                    declare_sym(nm, SYM_SCALAR, 1);
                    if (!head) head = ds;
                    else tail->next = ds;
                    tail = ds;
                }
                if (!is_comma()) break;
                advance();
            }
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                    break;
                advance();
            }
            free(s);
            continue;
        } else if (is_kw("%EXTERNALSTRING") && pos + 4 < ntokens && tokens[pos + 1].type == TOK_LPAREN &&
                   tokens[pos + 2].type == TOK_INT && tokens[pos + 3].type == TOK_RPAREN &&
                   tokens[pos + 4].type == TOK_NAME) {
            /* %EXTERNALSTRING(n) NAME: a string defined here, as %STRING(n) NAME. */
            advance();
            advance();
            long n = 0;
            if (is_ty(TOK_INT)) { n = (long)tokens[pos].value; advance(); }
            if (is_ty(TOK_RPAREN)) advance();
            while (is_ty(TOK_NAME)) {
                stmt_t *ds = calloc(1, sizeof *ds);
                if (ds) {
                    ds->kind = ST_DECL;
                    snprintf(ds->type, sizeof ds->type, "%s", "%STRING");
                    snprintf(ds->name, sizeof ds->name, "%s", tokens[pos].text);
                    ds->rhs.ival = n;
                    declare_sym(ds->name, SYM_SCALAR, 1);
                    if (!head) head = ds;
                    else tail->next = ds;
                    tail = ds;
                }
                advance();
                if (!is_comma()) break;
                advance();
            }
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                    break;
                advance();
            }
            free(s);
            continue;
        } else if ((is_kw("%EXTRINSICRECORD") || is_kw("%EXTERNALRECORD") || is_kw("%SYSTEMRECORD")) &&
                   pos + 3 < ntokens && tokens[pos + 1].type == TOK_LPAREN &&
                   tokens[pos + 2].type == TOK_NAME && tokens[pos + 3].type == TOK_RPAREN) {
            /* %EXTRINSICRECORD(F) NAME: a record defined in another module, reached through
             * its descriptor (EXTRN=3). It emits no storage and is a pointer record. */
            int fi = find_rfmt(tokens[pos + 2].text);
            pos += 4;
            /* %EXTRINSICRECORD(F) %ARRAY NAME(lo:hi): a record array defined in another module.
             * Like the integer form, it emits no storage; the elements are reached through
             * the external label's address, and the bounds are declared here. */
            int earr = 0;
            if (is_kw("%ARRAY")) { earr = 1; advance(); }
            while (is_ty(TOK_NAME)) {
                if (earr) {
                    char enm[MAX_IDENT] = "";
                    read_name_words(enm, sizeof enm);
                    long el = 0, eh = 0;
                    if (is_ty(TOK_LPAREN)) advance();
                    expr_t elo = parse_expr();
                    if (is_op(":")) advance();
                    expr_t ehi = parse_expr();
                    if (is_ty(TOK_RPAREN)) advance();
                    if (fi >= 0 && eval_const(&elo, &el) && eval_const(&ehi, &eh) && eh >= el) {
                        add_extern(enm);
                        add_known(enm);
                        /* global: an extrinsic record instance is module-level, so a routine
                         * body must still see it (b01conn's DRS LOCKED inside DSTOP). */
                        register_record(enm, fi, 1, eh - el + 1, el);
                    } else {
                        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "%%EXTRINSICRECORD %%ARRAY %s needs a known format and constant bounds\n", enm);
                        codegen_errors++;
                    }
                } else if (fi >= 0) {
                    char inm[MAX_IDENT] = "";
                    read_name_words(inm, sizeof inm);
                    add_extern(inm);
                    add_known(inm);
                    register_record(inm, fi, 1, 1, 0);
                    if (nrinsts > 0) rinsts[nrinsts - 1].ptr = 1;
                } else {
                    advance();
                }
                if (!is_comma()) break;
                advance();
            }
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                    break;
                advance();
            }
            free(s);
            continue;
        } else if (is_kw("%EXTRINSICSTRING") && pos + 4 < ntokens && tokens[pos + 1].type == TOK_LPAREN &&
                   tokens[pos + 2].type == TOK_INT && tokens[pos + 3].type == TOK_RPAREN &&
                   tokens[pos + 4].type == TOK_NAME) {
            /* %EXTRINSICSTRING(n) NAME: a string defined in another module. Its descriptor
             * is an external, as for an extrinsic array: no storage here. The declared
             * length is kept so string operations know the capacity. */
            advance();
            advance();
            long n = (long)tokens[pos].value;
            advance();
            advance();
            while (is_ty(TOK_NAME)) {
                add_extern(res_name(tokens[pos].text));
                add_known(tokens[pos].text);
                note_string(res_name(tokens[pos].text), n);
                advance();
                if (!is_comma()) break;
                advance();
            }
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                    break;
                advance();
            }
            free(s);
            continue;
        } else if (is_kw("%EXTRINSICINTEGERARRAY") && pos + 1 < ntokens && tokens[pos + 1].type == TOK_NAME) {
            /* %EXTRINSICINTEGERARRAY NAME(lo:hi): an integer array defined in another module.
             * It emits no storage: an element is reached through the external label's address.
             * The bounds are declared here, so subscripts are laid out as for a local array. */
            advance();
            char enm[MAX_IDENT];
            snprintf(enm, sizeof enm, "%s", tokens[pos].text);
            advance();
            if (is_ty(TOK_LPAREN)) advance();
            expr_t elo = parse_expr();
            if (is_op(":")) advance();
            expr_t ehi = parse_expr();
            if (is_ty(TOK_RPAREN)) advance();
            long el = 0, eh = 0;
            if (eval_const(&elo, &el) && eval_const(&ehi, &eh) && eh >= el) {
                add_extern(enm);
                add_known(enm);
                declare_sym(enm, SYM_ARRAY, eh - el + 1);
                sym_t *as = find_sym(enm);
                if (as) { as->ndims = 1; as->lo[0] = el; as->dim[0] = eh - el + 1; }
            } else {
                fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "%%EXTRINSICINTEGERARRAY %s needs constant bounds\n", enm);
                codegen_errors++;
            }
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                    break;
                advance();
            }
            free(s);
            continue;
        } else if (is_kw("%EXTRINSICINTEGER") || is_kw("%EXTRINSICLONGINTEGER") || is_kw("%EXTRINSICINTEGERNAME")) {
            /* %EXTRINSICINTEGER NAME refers to a scalar defined in another module (an
             * external reference, EXTRN=3 in the reference compiler). It emits no storage. */
            advance();
            while (is_ty(TOK_NAME)) {
                add_extern(tokens[pos].text);
                add_known(tokens[pos].text);
                advance();
                if (!is_comma()) break;
                advance();
            }
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                    break;
                advance();
            }
            free(s);
            continue;
        } else if (is_decl_type_kw()) {
            char typ[64];
            int split = split_const_at(pos);
            int split_own = split_own_at(pos);
            if (split) snprintf(typ, sizeof typ, "%%CONST%s", tokens[pos + 1].text + 1);
            else if (split_own) snprintf(typ, sizeof typ, "%%OWN%s", tokens[pos + 1].text + 1);
            else snprintf(typ, sizeof typ, "%s", tokens[pos].text);
            int is_const_type = (strncasecmp(typ, "%CONST", 6) == 0);
            /* %OWNSTRING(n) NAME is an ordinary string: declared as %STRING(n) NAME */
            if (strcmp(typ, "%OWNSTRING") == 0) snprintf(typ, sizeof typ, "%s", "%STRING");
            long str_n = 0;   /* %STRING(n): the buffer length */
            advance();
            if (split || split_own) advance();
            
            /* Handle %CONSTSTRING(n)%ARRAY special case */
            if (is_ty(TOK_LPAREN) && (strcasestr(typ, "STRING") != NULL)) {
                /* Take the length specifier (n).  It may be a constant expression over
                 * %CONSTINTEGER names, as c03formats' "%STRING(MAX LINE + 1) OUTLINE":
                 * parsed as an expression and folded, the same values the record-format
                 * parser already accepts for a field's %STRING length. */
                advance(); /* skip '(' */
                if (is_ty(TOK_INT)) { str_n = (long)tokens[pos].value; advance(); }
                else {
                    expr_t len = parse_expr();
                    long v = 0;
                    if (eval_const(&len, &v) && v > 0) str_n = v;
                }
                if (is_ty(TOK_RPAREN)) advance();
            }
            
            /* %INTEGER %ARRAY NAME(lo:hi) declares the same array as %INTEGERARRAY NAME(lo:hi).
             * Only the string and constant forms are handled here; leave the %ARRAY keyword
             * for the array branch below, which declares the symbol and its storage. */
            if (is_kw("%ARRAY") && !is_const_type && !strcasestr(typ, "STRING")) {
                free(s);
                continue;
            }
            /* Check if followed by %ARRAY */
            if (is_kw("%ARRAY")) {
                /* This is a %CONSTSTRING(n)%ARRAY declaration - handle as array */
                if (is_kw("%ARRAY")) advance();
                /* Array name */
                char nm[64] = "";
                if (is_ty(TOK_NAME)) {
                    snprintf(nm, sizeof nm, "%s", tokens[pos].text);
                    advance();
                }
                /* Range specification: (low : high) or (low : high , low2 : high2) for a 2-D array;
                 * literals fill the flat table in row-major order. */
                long lo = 0, count = 0, lo2 = 0, dim2 = 0;
                if (is_ty(TOK_LPAREN)) {
                    advance();
                    expr_t low = parse_expr();
                    if (is_op(":")) advance();
                    expr_t high = parse_expr();
                    long hi = 0;
                    if (!eval_const(&low, &lo)) lo = 0;
                    if (eval_const(&high, &hi)) count = hi - lo + 1;
                    if (is_comma()) {
                        advance();
                        expr_t low2 = parse_expr();
                        if (is_op(":")) advance();
                        expr_t high2 = parse_expr();
                        long hi2 = 0;
                        if (!eval_const(&low2, &lo2)) lo2 = 0;
                        if (eval_const(&high2, &hi2) && count > 0) { dim2 = hi2 - lo2 + 1; count *= dim2; }
                    }
                    if (is_ty(TOK_RPAREN)) advance();
                }
                /* a string-literal array keeps its literals (see ST_DECL %STRINGARRAY) */
                int is_strarr = strcasestr(typ, "STRING") != NULL;
                expr_t *strs = NULL;
                int ns = 0;
                /* Initializer: = %C "str1", "str2", ... or = "str1", "str2", ... */
                if (is_op("=")) {
                    advance();
                    if (is_kw("%C")) advance();
                    int last_was_comma = 0;
                    while (pos < ntokens && !is_ty(TOK_EOF)) {
                        if (is_ty(TOK_NEWLINE)) {
                            if (last_was_comma) {
                                advance(); /* skip newline, continue parsing */
                                last_was_comma = 0;
                                continue;
                            } else {
                                break; /* end of initializer */
                            }
                        }
                        if (is_ty(TOK_STRING)) {
                            if (is_strarr) {
                                strs = realloc(strs, (size_t)(ns + 1) * sizeof *strs);
                                if (!strs) { fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "out of memory\n"); exit(1); }
                                expr_t sv = {0};
                                sv.kind = EX_INTEGER;
                                sv.isstr = 1;
                                size_t tl = strlen(tokens[pos].text);
                                snprintf(sv.name, sizeof sv.name, "%.*s", (int)(tl >= 2 ? tl - 2 : 0), tokens[pos].text + 1);
                                sv.ival = (long)strlen(sv.name);
                                strs[ns++] = sv;
                            }
                            advance();
                            last_was_comma = 0;
                        } else if (is_comma()) {
                            advance();
                            last_was_comma = 1;
                        } else {
                            break;
                        }
                    }
                }
                /* Skip any remaining until newline or END */
                while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                    if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%REPEAT"))
                        break;
                    advance();
                }
                if (is_strarr) {
                    stmt_t *sa = calloc(1, sizeof *sa);
                    if (sa) {
                        sa->kind = ST_DECL;
                        snprintf(sa->name, sizeof sa->name, "%s", nm);
                        snprintf(sa->type, sizeof sa->type, "%s", "%STRINGARRAY");
                        sa->rhs.ival = str_n;
                        sa->lo = lo;
                        sa->lo2 = lo2;
                        sa->stride = dim2;
                        sa->ndims = dim2 > 0 ? 2 : 1;
                        sa->nvals = count > ns ? (int)count : ns;
                        sa->cargs = strs;
                        sa->ncargs = ns;
                        if (!head) head = sa;
                        else tail->next = sa;
                        tail = sa;
                    }
                }
                free(s);
                continue;
            }
            
            /* %CONSTSTRING(n) %NAME X=ADDR: the %NAME keyword only marks the name */
            while (is_kw("%NAME")) advance();
            stmt_t *first = NULL, *last = NULL;
            while (pos < ntokens && is_ty(TOK_NAME)) {
                char nm[64];
                snprintf(nm, sizeof nm, "%s", tokens[pos].text);
                advance();
                expr_t init_val = {0};
                int has_init = 0;
                if (is_op("=")) {
                    /* %OWN/plain scalars: the initial value is parsed so the next name in
                     * the list is declared, but it is not applied (ST_DECL has no initialiser). */
                    advance();
                    init_val = parse_expr();
                    has_init = 1;
                }
                stmt_t *ds = calloc(1, sizeof *ds);
                if (!ds) break;
                if (is_const_type && has_init && init_val.kind == EX_INTEGER && init_val.isstr) {
                    /* %CONSTSTRING(n) NAME = "text": a string whose descriptor holds the text */
                    ds->kind = ST_DECL;
                    snprintf(ds->type, sizeof ds->type, "%s", "%STRING");
                    ds->rhs = init_val;
                    ds->rhs.ival = str_n;
                } else if (is_const_type && has_init && strcasestr(typ, "STRING") != NULL) {
                    /* %CONSTSTRING(n) %NAME NAME=ADDR: a string at a fixed address, capacity n */
                    ds->kind = ST_CONST;
                    snprintf(ds->type, sizeof ds->type, "%s", "%CONSTSTRINGADDR");
                    ds->rhs = init_val;
                    ds->lo = str_n;
                } else if (strcasecmp(typ, "%CONSTINTEGERNAME") == 0 ||
                           strcasecmp(typ, "%CONSTHALFINTEGERNAME") == 0 ||
                           strcasecmp(typ, "%CONSTBYTEINTEGERNAME") == 0) {
                    /* %CONSTINTEGERNAME X=addr: an integer at a fixed address. The cell
                     * holds the address, evaluated once at start-up, so X reads and writes
                     * there — the supervisor's STORESEMA=STORE0AD+8. */
                    ds->kind = ST_DECL;
                    snprintf(ds->type, sizeof ds->type, "%s", "%CONSTNAMECELL");
                    ds->rhs = init_val;
                } else if (is_const_type && has_init) {
                    ds->kind = ST_CONST;
                    ds->rhs = init_val;
                    long v = 0;
                    if (eval_const(&init_val, &v)) record_pconst(nm, v);
                    if (init_val.kind == EX_INTEGER && init_val.isreal) record_preal(nm, init_val.dval);
                } else {
                    ds->kind = ST_DECL;
                    snprintf(ds->type, sizeof ds->type, "%s", typ);
                    ds->rhs.ival = str_n;
                }
                snprintf(ds->name, sizeof ds->name, "%s", nm);
                if (!first) first = ds;
                else last->next = ds;
                if (ds->kind == ST_DECL) declare_sym(nm, SYM_SCALAR, 1);
                last = ds;
                if (is_comma()) {
                    advance();
                    /* a list may continue on the next source line after its comma */
                    while (is_ty(TOK_NEWLINE)) advance();
                } else break;
            }
            /* Skip any remaining until newline, ';' or END: a ';' starts the next declaration */
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF) && !is_op(";")) {
                if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                    break;
                advance();
            }
            if (first) {
                if (!head) head = first;
                else tail->next = first;
                tail = last ? last : first;
                free(s);
            } else {
                free(s);
            }
            continue;
        } else if (is_arrayformat_kw()) {
            /* %INTEGERARRAYFORMAT BF(0:127): a template for array descriptors, used as
             * ARRAY(addr,BF). It is not storage, so the declaration emits nothing. */
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                    break;
                advance();
            }
            free(s);
            continue;
        } else if (is_kw("%ARRAY") || is_kw("%INTEGERARRAY") || is_kw("%REALARRAY") ||
                   is_kw("%LONGINTEGERARRAY") || is_kw("%BYTEINTEGERARRAY") ||
                   is_kw("%STRINGARRAY") || is_kw("%LONGREALARRAY") ||
                   is_kw("%CONSTSTRING") || is_kw("%CONSTINTEGERARRAY") ||
                   is_kw("%CONSTLONGINTEGERARRAY") || is_kw("%CONSTBYTEINTEGERARRAY") ||
                   is_kw("%CONSTANTINTEGERARRAY") || is_kw("%CONSTANTLONGINTEGERARRAY") ||
                   is_kw("%CONSTANTBYTEINTEGERARRAY") ||
                   is_kw("%OWNINTEGERARRAY") || is_kw("%OWNBYTEINTEGERARRAY") ||
                   is_kw("%OWNLONGINTEGERARRAY") || is_kw("%OWNREALARRAY") ||
                   is_kw("%OWNSTRINGARRAY") || is_kw("%HALFINTEGERARRAY") ||
                   is_kw("%OWNHALFINTEGERARRAY") || is_kw("%CONSTHALFINTEGERARRAY") ||
                   is_kw("%RUNTIMEINTEGERARRAY")) {
            /* Parse array declaration */
            advance();
            int is_const = false;
            char typ[64];
            snprintf(typ, sizeof typ, "%s", tokens[pos - 1].text);
            if (strncmp(typ, "%CONST", 6) == 0) is_const = true;
            /* a plain array with a runtime bound has no run-time block, so it takes the same
             * fixed static cap as a runtime-bounded record array; -1 would emit WORD(-1) */
            int plain_rt_arr = strcmp(typ, "%RUNTIMEINTEGERARRAY") != 0 && strcmp(typ, "%HALFINTEGERARRAY") != 0;
            int rt_dim = plain_rt_arr ? RECORD_DYN_CAP : -1;
            /* the last bounded name of this declaration: later bare names share its range */
            int decl_has_range = 0, decl_nd = 1;
            long decl_lo[2] = {0, 0}, decl_dim[2] = {1, 1};
            
            array_next_name:;
            int had_init = 0;
            /* Array name */
            char nm[64] = "";
            if (is_ty(TOK_NAME)) {
                snprintf(nm, sizeof nm, "%s", tokens[pos].text);
                advance();
            }
            
            /* Range specification: (low : high), or (lo1 : hi1, lo2 : hi2) */
            long count = 1;
            int nd = 0;
            long lo[2] = {0, 0}, dim[2] = {1, 1};
            char rt_hi_var[MAX_IDENT] = "";   /* %RUNTIMEINTEGERARRAY: the runtime upper bound of dim 0, if a name */
            char rt_hi_var1[MAX_IDENT] = "";  /* %RUNTIMEINTEGERARRAY: the runtime upper bound of dim 1, if a name */
            char lk_rt[2][MAX_IDENT] = {"", ""};   /* runtime upper-bound names found by the shared-range lookahead */
            /* %INTEGERARRAY A,B(0:N,0:N): a name with no range of its own shares the
             * range of the bounded name before it in the same declaration. */
            int share_range = !is_ty(TOK_LPAREN) && decl_has_range;
            if (!is_ty(TOK_LPAREN) && !decl_has_range) {
                /* a bare name before the bounded one: share the range of the next bounded name */
                int t = pos;
                while (t + 1 < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF) && !is_kw("%FINISH")) {
                    if (tokens[t].type == TOK_NAME && tokens[t + 1].type == TOK_LPAREN) break;
                    t++;
                }
                if (t + 1 < ntokens && tokens[t].type == TOK_NAME && tokens[t + 1].type == TOK_LPAREN) {
                    int saved = pos;
                    pos = t + 2;   /* just inside the '(' of the next bounded name */
                    long l0 = 0, h0 = 0, l1 = 0, h1 = 0;
                    int got = 0;
                    for (int d = 0; d < 2 && !is_ty(TOK_RPAREN); d++) {
                        expr_t lo_e = parse_expr();
                        if (is_op(":")) advance();
                        expr_t hi_e = parse_expr();
                        long lv = 0, hv = 0;
                        if (!eval_const(&lo_e, &lv)) break;
                        if (!eval_const(&hi_e, &hv)) {
                            /* a runtime upper bound: the dimension is sized at run time */
                            if (hi_e.kind != EX_NAME || hi_e.field[0]) break;
                            snprintf(lk_rt[d], MAX_IDENT, "%s", hi_e.name);
                            hv = 0;
                        } else if (hv < lv) break;
                        if (d == 0) { l0 = lv; h0 = hv; } else { l1 = lv; h1 = hv; }
                        got = d + 1;
                        if (is_comma()) advance(); else break;
                    }
                    pos = saved;
                    if (got > 0) {
                        nd = got; lo[0] = l0; dim[0] = h0 - l0 + 1;
                        if (got == 2) { lo[1] = l1; dim[1] = h1 - l1 + 1; }
                        if (lk_rt[0][0]) { snprintf(rt_hi_var, sizeof rt_hi_var, "%s", lk_rt[0]); dim[0] = rt_dim; }
                        if (got == 2 && lk_rt[1][0]) { snprintf(rt_hi_var1, sizeof rt_hi_var1, "%s", lk_rt[1]); dim[1] = rt_dim; }
                        count = nd == 2 ? dim[0] * dim[1] : dim[0];
                        share_range = 1;
                    }
                }
            }
            if (share_range && decl_has_range) {
                nd = decl_nd; lo[0] = decl_lo[0]; lo[1] = decl_lo[1];
                dim[0] = decl_dim[0]; dim[1] = decl_dim[1];
                count = nd == 2 ? dim[0] * dim[1] : dim[0];
            }
            long *vals = NULL;
            int nvals = 0, capv = 0;
            if (is_ty(TOK_LPAREN)) {
                advance();
                for (;;) {
                    expr_t low = parse_expr();
                    if (is_op(":")) advance();
                    expr_t high = parse_expr();
                    long l = 0, h = 0;
                    if (nd < 2) {
                        if (eval_const(&low, &l) && eval_const(&high, &h) && h >= l) {
                            lo[nd] = l;
                            dim[nd] = h - l + 1;
                        } else {
                            dim[nd] = rt_dim; /* not a constant range */
                            if (high.kind == EX_NAME && !high.field[0]) {
                                if (nd == 0) snprintf(rt_hi_var, sizeof rt_hi_var, "%s", high.name);
                                else snprintf(rt_hi_var1, sizeof rt_hi_var1, "%s", high.name);
                            }
                        }
                    }
                    nd++;
                    if (is_comma()) advance();
                    else break;
                }
                if (is_ty(TOK_RPAREN)) advance();
                /* a runtime bound (a name) keeps its dimension: the block is sized at run time */
                int rt_nd0 = rt_hi_var[0] != '\0', rt_nd1 = rt_hi_var1[0] != '\0';
                if (nd > 2 || (dim[0] <= 0 && !rt_nd0) || (nd == 2 && dim[1] <= 0 && !rt_nd1)) {
                    /* unsupported or non-constant bounds: keep the old single-element behaviour */
                    nd = 1; lo[0] = 0; dim[0] = 1; dim[1] = 1;
                }
                count = nd == 2 ? dim[0] * dim[1] : dim[0];
                decl_has_range = 1;
                decl_nd = nd;
                decl_lo[0] = lo[0]; decl_lo[1] = lo[1];
                decl_dim[0] = dim[0]; decl_dim[1] = dim[1];
            } else if (!share_range) {
                nd = 1;
            }
            
            /* Initializer: = %C "str1", "str2", ... or = "str1", "str2", ... */
            if (is_op("=")) {
                advance();
                had_init = 1;
                /* %C may be consumed by lexer as line continuation, so check for strings directly */
                if (is_kw("%C")) {
                    advance();
                }
                int last_was_comma = 0;
                while (pos < ntokens && !is_ty(TOK_EOF)) {
                    if (is_ty(TOK_NEWLINE)) {
                        if (last_was_comma) {
                            advance(); /* skip newline, continue parsing */
                            last_was_comma = 0;
                            continue;
                        } else {
                            break; /* end of initializer */
                        }
                    }
                    if (is_ty(TOK_STRING)) {
                        advance();
                        last_was_comma = 0;
                    } else if (is_comma()) {
                        advance();
                        last_was_comma = 1;
                    } else if (is_ty(TOK_NAME) || is_ty(TOK_INT) || is_ty(TOK_BASE) ||
                               is_ty(TOK_CHAR) ||   /* 'A': an element, as in imp8004's ILETT */
                               is_ty(TOK_LPAREN) || is_op("-")) {
                        /* numeric element: a literal (including X'...') or a known constant,
                         * optionally negated */
                        long sign = 1, v = 0;
                        if (is_op("-")) { sign = -1; advance(); }
                        expr_t ve;
                        if (is_ty(TOK_NAME) && pos + 3 < ntokens && tokens[pos + 1].type == TOK_LPAREN &&
                            tokens[pos + 2].type == TOK_OP && strcmp(tokens[pos + 2].text, "*") == 0 &&
                            tokens[pos + 3].type == TOK_RPAREN) {
                            /* NAME(*) is a constant followed by the repeat group, not an application */
                            memset(&ve, 0, sizeof ve);
                            ve.kind = EX_NAME;
                            snprintf(ve.name, sizeof ve.name, "%s", tokens[pos].text);
                            advance();
                        } else if (is_ty(TOK_NAME) && pos + 1 < ntokens && tokens[pos + 1].type == TOK_LPAREN &&
                                   name_is_pconst(tokens[pos].text)) {
                            /* NAME(count) with a constant NAME is that constant repeated count times */
                            memset(&ve, 0, sizeof ve);
                            ve.kind = EX_NAME;
                            snprintf(ve.name, sizeof ve.name, "%s", tokens[pos].text);
                            advance();
                        } else {
                            ve = parse_expr();
                        }
                        if (!eval_const(&ve, &v)) {
                            fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "array %s: initial value is not a known constant\n", nm);
                            codegen_errors++;
                        }
                        /* value(N): the value repeated N times */
                        long rep = 1;
                        if (is_ty(TOK_LPAREN)) {
                            advance();
                            if (is_op("*")) {
                                /* value(*): repeat for the rest of the declared array */
                                advance();
                                rep = count - nvals;
                                if (rep < 0) rep = 0;
                            } else {
                                expr_t re = parse_expr();
                                if (!eval_const(&re, &rep) || rep < 1) {
                                    /* as for an array field's bound: the count names something this
                                     * unit cannot evaluate, so one element is initialised */
                                    if (!quiet) fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "array %s: repeat count is not a known constant; one element initialised\n", nm);
                                    rep = 1;
                                }
                            }
                            if (is_ty(TOK_RPAREN)) advance();
                        }
                        for (long r = 0; r < rep; r++) {
                            if (nvals == capv) {
                                capv = capv ? capv * 2 : 16;
                                vals = realloc(vals, capv * sizeof *vals);
                            }
                            vals[nvals++] = sign * v;
                        }
                        last_was_comma = 0;
                    } else {
                        break;
                    }
                }
            }
            
            if (had_init || !is_comma()) {
                /* Skip any remaining until newline or END */
                while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) {
                    if (is_kw("%FINISH") || is_kw("%END") || is_kw("%ELSE") || is_kw("%ELSESTART") || is_kw("%REPEAT"))
                        break;
                    advance();
                }
            }
            if (nm[0] == '\0') {
                free(vals);
                free(s);
                continue;
            }
            declare_sym(nm, SYM_ARRAY, count);
            {
                sym_t *as = find_sym(nm);
                if (as) {
                    as->ndims = nd;
                    as->islong = strcmp(typ, "%LONGINTEGERARRAY") == 0 || strcmp(typ, "%OWNLONGINTEGERARRAY") == 0 ||
                                 strcmp(typ, "%CONSTLONGINTEGERARRAY") == 0 || strcmp(typ, "%CONSTANTLONGINTEGERARRAY") == 0;
                    as->ishalf = strcmp(typ, "%HALFINTEGERARRAY") == 0;
                    as->isbyte = strcmp(typ, "%BYTEINTEGERARRAY") == 0 ||
                                 strcmp(typ, "%OWNBYTEINTEGERARRAY") == 0 ||
                                 strcmp(typ, "%CONSTBYTEINTEGERARRAY") == 0 ||
                                 strcmp(typ, "%CONSTANTBYTEINTEGERARRAY") == 0;
                    as->lo[0] = lo[0]; as->lo[1] = lo[1];
                    as->dim[0] = dim[0]; as->dim[1] = dim[1];
                }
            }
            s->kind = ST_DECL;
            snprintf(s->name, sizeof s->name, "%s", nm);
            snprintf(s->type, sizeof s->type, "%s", "%ARRAY");
            if (strcmp(typ, "%RUNTIMEINTEGERARRAY") == 0 ||
                (strcmp(typ, "%HALFINTEGERARRAY") == 0 && rt_hi_var[0])) {
                /* block allocated from the heap at the declaration; the emitter reads these */
                snprintf(s->type, sizeof s->type, "%s", "%RUNTIMEARRAY");
                snprintf(s->lo_var, sizeof s->lo_var, "%s", rt_hi_var);
                snprintf(s->hi_var1, sizeof s->hi_var1, "%s", rt_hi_var1);
                if (rt_hi_var1[0]) {
                    sym_t *rs = find_sym(nm);
                    if (rs) rs->rt2d = 1;
                    /* the stride cell is a scalar, so an expression can name it */
                    char sname[2 * MAX_IDENT + 16];
                    snprintf(sname, sizeof sname, "%sSTRIDE", res_name(nm));
                    declare_sym(sname, SYM_SCALAR, 0);
                    add_known(sname);
                }
            }
            /* the emitter sizes a long array from its symbol, so a constant long array must be marked too */
            if (strcmp(typ, "%CONSTLONGINTEGERARRAY") == 0) {
                sym_t *cs = find_sym(nm);
                if (cs) cs->islong = 1;
            }
            s->rhs.ival = count;
            s->vals = vals;
            s->nvals = nvals;
            /* The element width belongs to this declaration, not to the name: imp8004
             * declares LETT globally as a byte array and again inside a routine as a
             * word one, and the globals' uses must keep the byte width. */
            s->elem = strstr(typ, "BYTEINTEGER") ? 1 : strstr(typ, "HALFINTEGER") ? 2 :
                      strstr(typ, "LONGINTEGER") ? 8 : 4;
            append_stmt(&head, &tail, s);
            if (!had_init && is_comma()) {
                /* %INTEGERARRAY A, B(0:9): the next name of the same declaration */
                advance();
                s = calloc(1, sizeof *s);
                if (!s) continue;
                goto array_next_name;
            }
            continue;
        } else if (is_kw("%SWITCH")) {
            /* %SWITCH NAME(lo:hi), ...: the entries are the labels NAME(n): of the routine,
             * so the declaration itself produces no code. */
            advance();
            if (is_ty(TOK_NAME)) {
                snprintf(s->name, sizeof s->name, "%s", tokens[pos].text);
                s->sw_decl = 1;
            }
            while (pos < ntokens && !is_ty(TOK_NEWLINE) && !is_ty(TOK_EOF)) advance();
            s->kind = ST_SKIP;
        } else if (is_op("->") && pos + 1 < ntokens && tokens[pos + 1].type == TOK_NAME) {
            /* ->LABEL: a jump to a label of the current routine; ->NAME(expr): a switch jump */
            advance();
            s->kind = ST_GOTO;
            snprintf(s->name, sizeof s->name, "%s", tokens[pos].text);
            advance();
            if (is_ty(TOK_LPAREN)) {
                advance();
                s->index = parse_expr();
                if (is_ty(TOK_RPAREN)) advance();
                s->sw_jump = 1;
            }
        } else if (is_ty(TOK_NAME) && paren_label_at(pos)) {
            /* NAME(n): a switch label; n is a constant kept in index */
            snprintf(s->name, sizeof s->name, "%s", tokens[pos].text);
            advance();
            advance();
            s->index = parse_expr();
            if (is_ty(TOK_RPAREN)) advance();
            advance();
            s->kind = ST_LABEL;
            s->sw_label = 1;
        } else if (is_ty(TOK_NAME)) {
            char nm[64];
            snprintf(nm, sizeof nm, "%s", tokens[pos].text);
            advance();
            if (is_op("=") || is_op("==") || is_op("<-")) {
                int is_alias = is_op("==");
                s->alias = is_alias;
                s->truncate = is_op("<-");
                advance();
                s->kind = ST_ASSIGN;
                snprintf(s->name, sizeof s->name, "%s", nm);
                s->rhs = parse_expr();
                /* nm==ARRAY(...) declares an array descriptor: give it array storage. */
                if (is_alias && s->rhs.kind == EX_CALL && strcasecmp(s->rhs.name, "ARRAY") == 0) {
                    s->kind = ST_DECL;
                    snprintf(s->type, sizeof s->type, "%s", "%ARRAY");
                    s->rhs.ival = 1;
                    /* the alias keeps the element width of the long array name it shadows */
                    int alias_long = is_long_arrayname(nm);
                    declare_sym(nm, SYM_ARRAY, 1);
                    sym_t *as = find_sym(nm);
                    if (as) as->islong = alias_long;
                }
            } else if (is_op("->")) {
                /* NAME -> ... is string resolution used as a condition: an IF whose test is the
                 * resolution and whose body is any %AND tail (see parse_then_part). A goto is ->LABEL. */
                advance();
                expr_t src;
                memset(&src, 0, sizeof src);
                src.kind = EX_NAME;
                snprintf(src.name, sizeof src.name, "%s", nm);
                s->kind = ST_IF;
                s->rhs = parse_resolve(src);
            } else if (is_op(":") || is_kw(":")) {
                advance();
                s->kind = ST_LABEL;
                snprintf(s->name, sizeof s->name, "%s", nm);
            } else if (is_ty(TOK_LPAREN)) {
                int open = pos;
                advance();
                int depth = 1;
                while (depth > 0 && pos < ntokens) {
                    if (tokens[pos].type == TOK_LPAREN) depth++;
                    else if (tokens[pos].type == TOK_RPAREN) depth--;
                    advance();
                }
                snprintf(s->name, sizeof s->name, "%s", nm);
                char fld[MAX_IDENT] = "";
                expr_t *fidx = NULL;
                if (is_op("_") && pos + 1 < ntokens && tokens[pos + 1].type == TOK_NAME) {
                    snprintf(fld, sizeof fld, "%s", tokens[pos + 1].text);
                    advance();
                    advance();
                    if (is_ty(TOK_LPAREN)) {   /* name(i)_field(j) = rhs: subscript of an array field */
                        advance();
                        fidx = malloc(sizeof *fidx);
                        *fidx = parse_expr();
                        if (is_ty(TOK_RPAREN)) advance();
                    }
                }
                parse_field_segs(s->fseg, &s->nfseg);
                if (is_op("=") || is_op("==") || is_op("<-")) {
                    /* nm(index)[_field] = value: element or record-field store */
                    int after = pos;
                    pos = open + 1;
                    sym_t *ps = find_sym(nm);
                    if (strcasecmp(nm, "CHARNO") == 0 ||
                        (ps && ps->kind == SYM_ARRAY && ps->ndims == 2 && !fld[0]) ||
                        is_rec2d(nm)) {
                        /* CHARNO(S,I) = v, A(I,J) = v for a 2-D array, or M(I,J)[_F] = v for a
                         * 2-D record array: keep both subscripts as the args of an EX_CALL */
                        expr_t *cargs = calloc(2, sizeof *cargs);
                        cargs[0] = parse_expr();
                        if (is_ty(TOK_COMMA)) advance();
                        cargs[1] = parse_expr();
                        memset(&s->index, 0, sizeof s->index);
                        s->index.kind = EX_CALL;
                        snprintf(s->index.name, sizeof s->index.name, "%s", nm);
                        s->index.args = cargs;
                        s->index.nargs = 2;
                    } else {
                        s->index = parse_expr();
                    }
                    pos = after;
                    s->truncate = is_op("<-");
                    advance();
                    s->kind = ST_STORE_ELEM;
                    snprintf(s->field, sizeof s->field, "%s", fld);
                    s->fidx = fidx;
                    s->rhs = parse_expr();
                } else {
                    s->kind = ST_CALL;
                    /* keep the argument list: string arguments are copied into the callee */
                    int call_end = pos;
                    pos = open + 1;
                    int cap = 4;
                    s->cargs = malloc((size_t)cap * sizeof *s->cargs);
                    while (!is_ty(TOK_RPAREN) && !is_ty(TOK_EOF) && pos < ntokens) {
                        expr_t a = parse_expr();
                        if (s->ncargs == cap) { cap *= 2; s->cargs = realloc(s->cargs, (size_t)cap * sizeof *s->cargs); }
                        s->cargs[s->ncargs++] = a;
                        if (is_comma()) advance();
                        else break;
                    }
                    pos = call_end;
                    if (is_op("->")) {
                        /* NAME(args) -> A.(D).B: a string resolution whose source is the
                         * element, as in PROC(EP) -> ENT.(",").W1.(",").W2 where PROC is a
                         * %CONSTSTRING array. */
                        advance();
                        expr_t src;
                        memset(&src, 0, sizeof src);
                        src.kind = EX_CALL;
                        snprintf(src.name, sizeof src.name, "%s", nm);
                        src.nargs = s->ncargs;
                        src.args = s->cargs;
                        s->ncargs = 0;
                        s->cargs = NULL;
                        s->kind = ST_IF;
                        s->rhs = parse_resolve(src);
                    }
                }
            } else {
                s->kind = ST_CALL;
                snprintf(s->name, sizeof s->name, "%s", nm);
            }
        } else {
            advance();
            free(s);
            continue;
        }

        /* A statement whose kind was never set is zeroed, which reads as ST_ASSIGN with no
         * target: an empty statement, so it is a no-op rather than an assignment to "". */
        if (s->kind == ST_ASSIGN && !s->name[0]) s->kind = ST_SKIP;
        /* A trailing modifier: stmt %IF cond wraps the statement in an IF. */
        if (!no_postfix && is_kw("%IF") && is_unit_instruction(s->kind)) {
            advance();
            stmt_t *w = calloc(1, sizeof *w);
            if (!w) { *out = head; return; }
            w->kind = ST_IF;
            w->rhs = parse_cond();
            w->thenp = s;
            s = w;
        } else if (!no_postfix && is_kw("%UNLESS") && is_unit_instruction(s->kind)) {
            /* stmt %UNLESS cond: the statement runs only when cond is false */
            advance();
            stmt_t *w = calloc(1, sizeof *w);
            if (!w) { *out = head; return; }
            w->kind = ST_UNLESS;
            w->rhs = parse_cond();
            w->thenp = s;
            s = w;
        }
        /* A folded %IF is replaced by its live branch, spliced in place (as %START is), so its
         * declarations belong to the enclosing list and are seen by the routine. */
        if (s->kind == ST_IF && s->folded_if) {
            stmt_t *live = s->thenp ? s->thenp : s->elsesp;
            if (live) {
                if (!head) head = live;
                else tail->next = live;
                tail = live;
                while (tail->next) tail = tail->next;
            }
            if (one_stmt_mode) break;
            continue;
        }
        if (!head) head = s;
        else tail->next = s;
        tail = s;
        /* A trailing %WHILE/%UNTIL on the same line repeats the statement(s) just parsed:
         * `s %WHILE c` tests before each pass (so it runs zero times when c is already
         * false), `s %UNTIL c` runs first and then repeats until c holds, and
         * `s1 %AND s2 %WHILE c` applies the test to the whole %AND-joined group.  Both
         * shapes become a loop over the group; %WHILE is a pre-test ST_WHILE and %UNTIL a
         * post-test ST_CYCLE. */
        stmt_t *grpFirst = s;
        int prev = pos - 1;
        while (prev >= 0 && tokens[prev].type == TOK_NEWLINE) prev--;
        while (!no_postfix && pos > 0 && prev >= 0 && tokens[prev].line == tokens[pos].line &&
               (is_kw("%AND") || is_kw("%WHILE") || is_kw("%UNTIL") ||
                is_kw("%IF") || is_kw("%UNLESS"))) {
            /* A label ends its statement: a marker that follows it on the same line starts
             * the next statement, it never modifies the label.  `HOLE: %IF MODE=0 %THEN ..`
             * must keep the label outside the guard (otherwise `->HOLE` ran the %THEN body),
             * and `CHKEN: %WHILE A(P)=1 %CYCLE ... %REPEAT` must keep it outside the loop
             * (otherwise the loop wrapped only the label, its test ran on a stale A(P) and
             * imp8004 faulted on a record it had already consumed). */
            if (s->kind == ST_LABEL) break;
            if (is_kw("%IF") || is_kw("%UNLESS")) {
                /* `s1 %AND s2 %IF c` guards the whole %AND-joined group: the condition is
                 * tested once, before any of the group runs, so BUMP(5) %AND J=J+100 %IF I>5
                 * leaves both the call and the addition undone when I>5 is false. */
                int is_unless = is_kw("%UNLESS");
                advance();
                stmt_t *guard = calloc(1, sizeof *guard);
                if (!guard) break;
                stmt_t *after = tail->next;
                tail->next = NULL;
                guard->line = s->line;
                guard->kind = is_unless ? ST_UNLESS : ST_IF;
                guard->rhs = parse_cond();
                guard->thenp = grpFirst;
                if (grpFirst == head) {
                    head = guard;
                } else {
                    stmt_t *p = head;
                    while (p && p->next != grpFirst) p = p->next;
                    if (p) p->next = guard;
                }
                guard->next = after;
                tail = guard;
                break;
            }
            if (is_kw("%AND")) {
                advance();
                stmt_t *more = NULL;
                int saved_np = no_postfix;
                no_postfix = 1;   /* the marker after the group tests the group, not this part */
                parse_block(&more);
                no_postfix = saved_np;
                if (!more) break;
                tail->next = more;
                while (tail->next) tail = tail->next;
                prev = pos - 1;
                while (prev >= 0 && tokens[prev].type == TOK_NEWLINE) prev--;
                continue;
            }
            int is_while = is_kw("%WHILE");
            advance();
            stmt_t *loop = calloc(1, sizeof *loop);
            if (!loop) break;
            stmt_t *after = tail->next;
            tail->next = NULL;
            loop->line = s->line;
            loop->body = grpFirst;
            if (is_while) {
                loop->kind = ST_WHILE;
                loop->until_pre = 0;      /* test first, as `%WHILE c %CYCLE` does */
                loop->rhs = parse_cond();
            } else {
                loop->kind = ST_CYCLE;
                loop->has_until = 1;      /* run first, then repeat until c holds */
                loop->until = parse_cond();
            }
            if (grpFirst == head) {
                head = loop;
            } else {
                stmt_t *p = head;
                while (p && p->next != grpFirst) p = p->next;
                if (p) p->next = loop;
            }
            loop->next = after;
            tail = loop;
            break;
        }
        if (one_stmt_mode) break;
    }
    *out = head;
}

/* IF/WHILE/UNLESS bodies: one statement, or a %START ... %FINISH block. */
static void parse_block(stmt_t **out) {
    int saved = one_stmt_mode;
    one_stmt_mode = 1;
    parse_stmt_list(out);
    one_stmt_mode = saved;
}

/* ELSE body. %ELSESTART is %ELSE %START: a full block ended by %FINISH, so it must not
 * stop after one statement (parse_block does that), or the rest of it closes the routine. */
/* %IF c %THEN s1 %AND s2: %AND continues the THEN body, so s2 runs only when c is
 * true.  parse_block reads one statement, so the rest of the body is gathered here. */
static void parse_then_part(stmt_t **out) {
    parse_block(out);
    /* S -> A.(D).B as the first part is a condition: the %AND tail goes in its body. */
    int res_cond = *out && (*out)->kind == ST_IF && (*out)->rhs.kind == EX_RESOLVE;
    while (is_kw("%AND")) {
        advance();
        stmt_t *more = NULL;
        parse_block(&more);
        if (!more) break;
        stmt_t **list = res_cond ? &(*out)->thenp : out;
        stmt_t *tail = *list;
        while (tail && tail->next) tail = tail->next;
        if (tail) tail->next = more;
        else *list = more;
    }
}

static void parse_else_part(stmt_t **out) {
    if (is_kw("%ELSEIF")) {
        /* %ELSEIF sc ... is an %IF nested in the ELSE part. Read it as one IF statement,
         * which consumes the rest of the chain and its own %FINISH. */
        snprintf(tokens[pos].text, sizeof tokens[pos].text, "%s", "%IF");
        parse_block(out);
        return;
    }
    if (is_kw("%ELSESTART")) {
        advance();
        int saved = one_stmt_mode;
        one_stmt_mode = 0;
        block_nest++;
        parse_stmt_list(out);
        block_nest--;
        one_stmt_mode = saved;
        if (is_kw("%END") || is_kw("%FINISH")) advance();
        return;
    }
    advance();
    /* %ELSE s1 %AND s2: like %THEN, %AND continues the ELSE body, so s2 runs only when c is false. */
    parse_then_part(out);
}

/* ---- routine body filter ---------------------------------------------- */

static int is_kw_at(const char *s);

static void filter_routine_bodies(void) {
    /* DISABLED - using parse_stmt_list routine skipping instead */
}

/* Helper to check if a keyword is a routine/function header (not a SPEC) */
static int is_routine_header_kw(const char *kw) {
    size_t n = strlen(kw);
    if (strstr(kw, "SPEC")) return 0;
    if (n >= 7 && strcasecmp(kw + n - 7, "ROUTINE") == 0) return 1;
    if (n >= 8 && strcasecmp(kw + n - 8, "FUNCTION") == 0) return 1;
    if (n >= 3 && strcasecmp(kw + n - 2, "FN") == 0) return 1;
    return 0;
}

/* Helper to check if keyword at current pos is a routine header */
/* %STRING(n)%FNSPEC NAME (also %EXTERNALSTRING(n)%FNSPEC): a spec of a string-valued function. */
static int is_string_fnspec_at(void) {
    if (pos + 4 >= ntokens) return 0;
    return tokens[pos].type == TOK_KEYWORD &&
           (strcasecmp(tokens[pos].text, "%STRING") == 0 || strcasecmp(tokens[pos].text, "%EXTERNALSTRING") == 0) &&
           tokens[pos + 1].type == TOK_LPAREN && tokens[pos + 2].type == TOK_INT &&
           tokens[pos + 3].type == TOK_RPAREN && tokens[pos + 4].type == TOK_KEYWORD &&
           strcasecmp(tokens[pos + 4].text, "%FNSPEC") == 0;
}

/* %STRING(n) %FN NAME (also %EXTERNALSTRING / %SYSTEMSTRING): a string-valued function header. */
static int is_string_fn_header_at(void) {
    if (pos + 5 >= ntokens) return 0;
    return tokens[pos].type == TOK_KEYWORD &&
           (strcasecmp(tokens[pos].text, "%STRING") == 0 ||
            strcasecmp(tokens[pos].text, "%EXTERNALSTRING") == 0 ||
            strcasecmp(tokens[pos].text, "%SYSTEMSTRING") == 0) &&
           tokens[pos + 1].type == TOK_LPAREN && tokens[pos + 2].type == TOK_INT &&
           tokens[pos + 3].type == TOK_RPAREN && tokens[pos + 4].type == TOK_KEYWORD &&
           strcasecmp(tokens[pos + 4].text, "%FN") == 0;
}

static int is_routine_header_at(void) {
    if (pos >= ntokens) return 0;
    if (is_string_fn_header_at()) return 1;
    if (!is_ty(TOK_KEYWORD)) return 0;
    return is_routine_header_kw(tokens[pos].text);
}

/* Helper to check keyword at current pos without advancing */
static int is_kw_at(const char *s) {
    if (pos >= ntokens) return 0;
    return tokens[pos].type == TOK_KEYWORD && strcasecmp(tokens[pos].text, s) == 0;
}

/* ---- codegen entry ---------------------------------------------------- */

static void free_stmts(stmt_t *s) {
    while (s) { stmt_t *n = s->next; free(s); s = n; }
}

/* Routines defined in this file; calls to them are not externals. */
static char defined_routines[MAX_EXTERNS][64];
static void hoist_in_list(stmt_t **pl);

static stmt_t **append_chain(stmt_t **tail, stmt_t *chain) {
    if (!chain) return tail;
    *tail = chain;
    while (chain->next) chain = chain->next;
    return &chain->next;
}

/* Unlinks every routine held in the blocks of *pl (at any depth) and returns them
 * as a chain. Each one's own body is hoisted too. */
static stmt_t *take_block_routines(stmt_t **pl) {
    stmt_t *out = NULL;
    stmt_t **tail = &out;
    for (stmt_t **pp = pl; *pp;) {
        stmt_t *s = *pp;
        if (s->kind == ST_ROUTINE) {
            *pp = s->next;
            s->next = NULL;
            hoist_in_list(&s->body);
            tail = append_chain(tail, s);
            continue;
        }
        if (s->kind == ST_IF) {
            tail = append_chain(tail, take_block_routines(&s->thenp));
            tail = append_chain(tail, take_block_routines(&s->elsesp));
        } else if (s->kind == ST_WHILE || s->kind == ST_CYCLE) {
            tail = append_chain(tail, take_block_routines(&s->body));
        }
        pp = &s->next;
    }
    return out;
}

/* A routine declared inside an %IF or %WHILE block is moved out of it, to follow the
 * block in the list that holds the block. Its scope and name are unchanged. */
static void hoist_in_list(stmt_t **pl) {
    for (stmt_t **pp = pl; *pp; pp = &(*pp)->next) {
        stmt_t *s = *pp;
        if (s->kind == ST_ROUTINE) {
            hoist_in_list(&s->body);
        } else if (s->kind == ST_IF || s->kind == ST_WHILE || s->kind == ST_CYCLE) {
            stmt_t *moved = NULL;
            stmt_t **tail = &moved;
            if (s->kind == ST_IF) {
                tail = append_chain(tail, take_block_routines(&s->thenp));
                tail = append_chain(tail, take_block_routines(&s->elsesp));
            } else {
                tail = append_chain(tail, take_block_routines(&s->body));
            }
            if (moved) {
                stmt_t *last = moved;
                while (last->next) last = last->next;
                last->next = s->next;
                s->next = moved;
            }
        }
    }
}

/* A routine declared directly inside another routine's body moves out to follow it, as
 * one declared in an %IF block already does: while it stayed a child of the body, the
 * module-level walk never emitted it, xg_routine_def could not find it, and a call to it
 * became a `ret`-only stub (routine_in_if's INNER).  Only the x86 backend calls this:
 * the 2900 emitter resolves such a routine's names against the enclosing routine, so
 * moving it there would leave those names undefined. */
static void hoist_body_routines(stmt_t **pl) {
    for (stmt_t **pp = pl; *pp; pp = &(*pp)->next) {
        stmt_t *s = *pp;
        if (s->kind == ST_ROUTINE) {
            hoist_body_routines(&s->body);
            stmt_t *moved = take_block_routines(&s->body);
            for (stmt_t *m = moved; m; m = m->next)   /* still lexically inside s */
                if (!m->scope_parent) m->scope_parent = s;
            if (moved) {
                stmt_t *last = moved;
                while (last->next) last = last->next;
                last->next = s->next;
                s->next = moved;
            }
        } else {
            hoist_body_routines(&s->thenp);
            hoist_body_routines(&s->elsesp);
            hoist_body_routines(&s->body);
        }
    }
}

static int ndefined_routines = 0;

static void collect_defined_routines(stmt_t *list) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_ROUTINE && ndefined_routines < MAX_EXTERNS)
            snprintf(defined_routines[ndefined_routines++], sizeof defined_routines[0], "%s", s->name);
        if (s->kind == ST_ROUTINE && nsigs < MAX_EXTERNS) {
            /* A routine declared earlier by a spec (%INTEGERFNSPEC etc.) already has
             * a signature with isfn = 0. The definition here is authoritative, so
             * update that entry rather than let it shadow the definition. */
            routine_sig_t *g = NULL;
            for (int i = 0; i < nsigs && !g; i++)
                if (strcmp(sigs[i].name, s->name) == 0) g = &sigs[i];
            if (!g) g = &sigs[nsigs++];
            snprintf(g->name, sizeof g->name, "%s", s->name);
            g->np = 0;
            g->isfn = is_fn_type(s->type);
            g->isstr = strcmp(s->type, "%STRINGFN") == 0;
            g->islong = strcmp(s->type, "%LONGINTEGERFN") == 0 || strcmp(s->type, "%EXTERNALLONGINTEGERFN") == 0;
            for (stmt_t *d = s->body; d && d->is_param && g->np < MAX_SIG_PARAMS; d = d->next) {
                snprintf(g->pname[g->np], MAX_IDENT, "%s", d->name);
                snprintf(g->pcell[g->np], MAX_IDENT, "_P%d", g->np);
                g->pref[g->np] = strcmp(d->type, "%STRNAMEPARAM") == 0;
                g->pstr[g->np] = g->pref[g->np] || strcmp(d->type, "%STRPARAM") == 0;
                g->pbyname[g->np] = strcmp(d->type, "%NAMEPARAM") == 0 ? (d->rhs.ival == 1 ? 2 : 1) : strcmp(d->type, "%ARRPARAM") == 0 ? 1 : 0;
                g->plong[g->np] = strcmp(d->type, "%LONGPARAM") == 0;
                g->np++;
            }
        }
        collect_defined_routines(s->body);
    }
}

static int is_defined_routine(const char *name) {
    for (int i = 0; i < ndefined_routines; i++)
        if (strcmp(defined_routines[i], name) == 0) return 1;
    return 0;
}

/* Call targets not defined in this file are external (resolved at link time). */
static void collect_call_externs(stmt_t *list) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_CALL && s->name[0] && !is_defined_routine(s->name)) add_extern(s->name);
        collect_call_externs(s->thenp);
        collect_call_externs(s->elsesp);
        collect_call_externs(s->body);
    }
}

/* ---- routine names -----------------------------------------------------
 * Routines nested in different routines may share a name, and their labels
 * would collide. Each definition whose name is used more than once is renamed
 * to NAME_R<n>, and each call is resolved to the definition visible from its
 * scope: the innermost enclosing list that defines the name. */
typedef struct { stmt_t *def; char newname[MAX_IDENT]; } rtn_obj_t;
static rtn_obj_t *rtn_objs = NULL;
static int nrtn_objs = 0, rtn_cap = 0;
#define MAX_RSCOPE 1024
static stmt_t *rscope[MAX_RSCOPE];   /* scope lists searched, innermost last */
static int nrscope = 0;

static void collect_rtn_objs(stmt_t *list) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_ROUTINE) {
            if (nrtn_objs == rtn_cap) {
                rtn_cap = rtn_cap ? rtn_cap * 2 : 64;
                rtn_objs = realloc(rtn_objs, (size_t)rtn_cap * sizeof *rtn_objs);
                if (!rtn_objs) { fprintf(stderr, "imp80: out of memory\n"); exit(1); }
            }
            rtn_objs[nrtn_objs].def = s;
            nrtn_objs++;
        }
        collect_rtn_objs(s->thenp);
        collect_rtn_objs(s->elsesp);
        collect_rtn_objs(s->body);
    }
}

static const char *rtn_newname(const stmt_t *def) {
    for (int i = 0; i < nrtn_objs; i++)
        if (rtn_objs[i].def == def) return rtn_objs[i].newname;
    return def->name;
}

static stmt_t *resolve_routine(const char *name) {
    for (int i = nrscope - 1; i >= 0; i--)
        for (stmt_t *s = rscope[i]; s; s = s->next)
            if (s->kind == ST_ROUTINE && strcmp(s->name, name) == 0) return s;
    return NULL;
}

static void rename_ref(char *name, size_t n) {
    stmt_t *d = resolve_routine(name);
    if (d) snprintf(name, n, "%s", rtn_newname(d));
}

static int tree_has_data(const stmt_t *list, const char *name);

/* 1 if the routine declares a parameter (its leading ST_DECL with is_param) */
static int routine_has_params(const stmt_t *d) {
    for (const stmt_t *s = d->body; s && s->kind == ST_DECL; s = s->next)
        if (s->is_param) return 1;
    return 0;
}

static void rename_refs_expr(expr_t *e) {
    if (!e) return;
    /* parse_primary leaves left/right/args unset for EX_NAME and EX_CALL, so only
     * follow the fields that each kind defines. */
    if (e->kind == EX_BINOP) {
        rename_refs_expr(e->left);
        rename_refs_expr(e->right);
    } else if (e->kind == EX_CALL) {
        if (!e->field[0]) rename_ref(e->name, sizeof e->name);
        for (int i = 0; i < e->nargs; i++) rename_refs_expr(&e->args[i]);
    } else if (e->kind == EX_NAME && !e->field[0]) {
        /* A bare zero-argument %FN name is a call, unless a data item has the same name */
        stmt_t *d = resolve_routine(e->name);
        if (d && is_fn_type(d->type) && !routine_has_params(d) && !tree_has_data(rscope[0], e->name)) {
            e->kind = EX_CALL;
            e->args = NULL;
            e->nargs = 0;
            rename_ref(e->name, sizeof e->name);
        }
    } else if (e->kind == EX_RESOLVE) {
        /* S -> A.(F(i)).B: the subscript and the chained links can call routines */
        rename_refs_expr(e->more);
        for (int i = 0; i < e->nargs; i++) rename_refs_expr(&e->args[i]);
    }
}

static void rename_refs_list(stmt_t *list) {
    for (stmt_t *s = list; s; s = s->next) {
        rename_refs_expr(&s->rhs);
        rename_refs_expr(&s->index);
        rename_refs_expr(&s->limit);
        rename_refs_expr(&s->until);
        for (int i = 0; i < s->ncargs; i++) rename_refs_expr(&s->cargs[i]);
        if (s->kind == ST_CALL) rename_ref(s->name, sizeof s->name);
        if (s->kind == ST_ROUTINE) {
            rscope[nrscope++] = s->body;   /* a routine sees its own locals and nested routines */
            rename_refs_list(s->body);
            nrscope--;
        } else {
            rename_refs_list(s->body);
        }
        rename_refs_list(s->thenp);
        rename_refs_list(s->elsesp);
    }
}

/* 1 if some data declaration (not a routine parameter) in the tree has this name */
static int tree_has_data(const stmt_t *list, const char *name) {
    for (const stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_DECL && !s->is_param && strcmp(s->name, name) == 0) return 1;
        if (tree_has_data(s->thenp, name) || tree_has_data(s->elsesp, name) || tree_has_data(s->body, name))
            return 1;
    }
    return 0;
}

static void resolve_routine_names(stmt_t *body) {
    nrtn_objs = 0;
    collect_rtn_objs(body);
    for (int i = 0; i < nrtn_objs; i++) {
        int count = 0;
        for (int j = 0; j < nrtn_objs; j++)
            if (strcmp(rtn_objs[j].def->name, rtn_objs[i].def->name) == 0) count++;
        /* a routine that shares its name with a data item would clash in the assembler */
        if (count > 1 || tree_has_data(body, rtn_objs[i].def->name)) snprintf(rtn_objs[i].newname, MAX_IDENT, "%s_R%d", rtn_objs[i].def->name, i);
        else snprintf(rtn_objs[i].newname, MAX_IDENT, "%s", rtn_objs[i].def->name);
    }
    nrscope = 0;
    rscope[nrscope++] = body;   /* the module scope */
    rename_refs_list(body);
    for (int i = 0; i < nrtn_objs; i++)
        snprintf(rtn_objs[i].def->name, sizeof rtn_objs[i].def->name, "%s", rtn_objs[i].newname);
    free(rtn_objs);
    rtn_objs = NULL;
    nrtn_objs = rtn_cap = 0;
}

/* ---- variable names -----------------------------------------------------
 * A declaration in a nested block can repeat a name already declared in the same
 * routine (or at module level), and both would get one label. The parser splices
 * %BEGIN blocks into their enclosing list, so the AST has no block boundaries.
 * A repeated name is renamed to NAME_V<n>, and references in the scope of that
 * declaration use the new name. References before it keep the original name. */
typedef struct { char owner[MAX_IDENT]; char name[MAX_IDENT]; } vname_t;
typedef struct { char orig[MAX_IDENT]; char newname[MAX_IDENT]; int isrec; } vmap_t;
static vname_t vnames[MAX_SYMBOLS];
static int nvnames = 0;
static vmap_t vmaps[MAX_SYMBOLS];
static int nvmaps = 0;
static char cur_vowner[MAX_IDENT] = "";
static int vname_seq = 0;

static int vname_declared(const char *name) {
    for (int i = 0; i < nvnames; i++)
        if (strcmp(vnames[i].owner, cur_vowner) == 0 && strcmp(vnames[i].name, name) == 0) return 1;
    return 0;
}

/* Names of module-level constants.  A routine's %BEGIN block that declares a variable of the
 * same name hides the constant only inside the block: without a rename the variable became
 * ROUTINE_NAME for the whole routine and for every routine nested in it, so a later use of the
 * constant (imp8004's LB = X'7A' in GET IN ACC, nested in CSS, whose SW(23) block declares
 * %INTEGER LB) read the variable and compiled LB as 0. */
static char modconst[MAX_SYMBOLS][MAX_IDENT];
static int nmodconst = 0;

static int is_modconst(const char *name) {
    for (int i = 0; i < nmodconst; i++)
        if (strcmp(modconst[i], name) == 0) return 1;
    return 0;
}

static void vname_note(const char *name) {
    if (nvnames >= MAX_SYMBOLS) return;
    snprintf(vnames[nvnames].owner, MAX_IDENT, "%s", cur_vowner);
    snprintf(vnames[nvnames].name, MAX_IDENT, "%s", name);
    nvnames++;
}

static void vname_map(char *name, size_t n) {
    for (int i = nvmaps - 1; i >= 0; i--)
        if (strcmp(vmaps[i].orig, name) == 0) { snprintf(name, n, "%s", vmaps[i].newname); return; }
    /* A field reference REC_FIELD names a record instance by its prefix.  When the record was
     * renamed (a second `%RECORD(F)%NAME LCELL` in a sibling block becomes LCELL_V1), the
     * reference must follow it, or the field is read through the first block's cell while
     * `LCELL==...` stored the address in the second's. */
    for (int i = nvmaps - 1; i >= 0; i--) {
        size_t len = strlen(vmaps[i].orig);
        if (vmaps[i].isrec && strncmp(vmaps[i].orig, name, len) == 0 && name[len] == '_') {
            char tmp[2 * MAX_IDENT];
            snprintf(tmp, sizeof tmp, "%s%s", vmaps[i].newname, name + len);
            snprintf(name, n, "%s", tmp);
            return;
        }
    }
}

static void vrename_expr(expr_t *e) {
    if (!e) return;
    switch (e->kind) {
    case EX_NAME:
    case EX_FIELD:
        vname_map(e->name, sizeof e->name);
        break;
    case EX_CALL:
        vname_map(e->name, sizeof e->name);
        for (int i = 0; i < e->nargs; i++) vrename_expr(&e->args[i]);
        break;
    case EX_BINOP:
        vrename_expr(e->left);
        vrename_expr(e->right);
        break;
    case EX_RESOLVE:
        vrename_expr(e->left);
        vrename_expr(e->more);   /* chained links hold the later pieces (MM in TIME -> ... . MM . ...) */
        for (int i = 0; i < e->nargs; i++) vrename_expr(&e->args[i]);
        break;
    default:
        break;
    }
}

/* Scope marks pushed at a %BEGIN block's first statement and popped at its last, so the
 * renamer's map is rolled back there and the hidden outer name is visible again. */
static int vscope_marks[64];
static int vscope_n = 0;

static void vrename_list(stmt_t *list);

static void vrename_list(stmt_t *list) {
    int mark = nvmaps;
    for (stmt_t *s = list; s; s = s->next) {
        if (s->scope_start && vscope_n < 64) vscope_marks[vscope_n++] = nvmaps;
        switch (s->kind) {
        case ST_DECL: {
            char orig[MAX_IDENT];
            snprintf(orig, sizeof orig, "%s", s->name);
            /* NAME==ARRAY(...) rebinds an array already declared in this routine: it is
             * the same symbol, so keep its (possibly renamed) name rather than a new one. */
            if (s->rhs.kind == EX_CALL && strcasecmp(s->rhs.name, "ARRAY") == 0 && vname_declared(s->name)) {
                vname_map(s->name, sizeof s->name);
                break;
            }
            if (!s->is_param && (vname_declared(s->name) ||
                                 (cur_vowner[0] && is_modconst(s->name))))
                snprintf(s->name, sizeof s->name, "%s_V%d", orig, ++vname_seq);
            vname_note(s->name);
            if (nvmaps < MAX_SYMBOLS) {
                snprintf(vmaps[nvmaps].orig, MAX_IDENT, "%s", orig);
                snprintf(vmaps[nvmaps].newname, MAX_IDENT, "%s", s->name);
                vmaps[nvmaps].isrec = strncmp(s->type, "%RECORD", 7) == 0;
                nvmaps++;
            }
            vname_map(s->lo_var, sizeof s->lo_var);
            break;
        }
        case ST_CONST:
            if (!cur_vowner[0] && s->name[0] && nmodconst < MAX_SYMBOLS && !is_modconst(s->name))
                snprintf(modconst[nmodconst++], MAX_IDENT, "%s", s->name);
            vrename_expr(&s->rhs);
            break;
        case ST_SKIP:
            if (s->sw_decl) {
                /* a repeated %SWITCH name in one routine gets a new name, like a repeated variable */
                char orig[MAX_IDENT];
                snprintf(orig, sizeof orig, "%s", s->name);
                if (vname_declared(s->name))
                    snprintf(s->name, sizeof s->name, "%s_V%d", orig, ++vname_seq);
                vname_note(s->name);
                if (nvmaps < MAX_SYMBOLS) {
                    snprintf(vmaps[nvmaps].orig, MAX_IDENT, "%s", orig);
                    snprintf(vmaps[nvmaps].newname, MAX_IDENT, "%s", s->name);
                    nvmaps++;
                }
            }
            break;
        case ST_ROUTINE: {
            char outer[MAX_IDENT];
            snprintf(outer, sizeof outer, "%s", cur_vowner);
            int rmark = nvmaps;
            snprintf(cur_vowner, sizeof cur_vowner, "%s", s->name);
            vrename_list(s->body);
            nvmaps = rmark;
            snprintf(cur_vowner, sizeof cur_vowner, "%s", outer);
            break;
        }
        default:
            if (s->kind == ST_ASSIGN || s->kind == ST_STORE_ELEM || s->kind == ST_CYCLE ||
                (s->kind == ST_LABEL && s->sw_label) || (s->kind == ST_GOTO && s->sw_jump))
                vname_map(s->name, sizeof s->name);
            vrename_expr(&s->rhs);
            vrename_expr(&s->index);
            vrename_expr(&s->limit);
            vrename_expr(&s->until);
            for (int i = 0; i < s->ncargs; i++) vrename_expr(&s->cargs[i]);
            vrename_list(s->thenp);
            vrename_list(s->elsesp);
            vrename_list(s->body);
            break;
        }
        /* the last statement of a %BEGIN block: the names it hid are current again */
        if (s->scope_end && vscope_n > 0) nvmaps = vscope_marks[--vscope_n];
    }
    nvmaps = mark;
}

static void resolve_variable_names(stmt_t *body) {
    nvnames = 0;
    nvmaps = 0;
    vname_seq = 0;
    vscope_n = 0;
    nmodconst = 0;
    cur_vowner[0] = '\0';
    vrename_list(body);
    nvnames = nvmaps = 0;
}

/* ---- statement labels ---------------------------------------------------
 * A label is local to the block it sits in, but the parser splices blocks into
 * their routine, so a label name can be defined twice in one routine. Each
 * definition after the first gets a new name, NAME_L<n>. A goto binds to the next
 * definition of its name that follows it in the routine, or else to the last one
 * before it. Labels in a nested routine belong to that routine. */
typedef struct { stmt_t *s; int is_def; } lab_ev_t;
static lab_ev_t *lab_evs = NULL;
static int nlab_evs = 0, lab_cap = 0;
static int lab_seq = 0;

static void lab_push(stmt_t *s, int is_def) {
    if (nlab_evs == lab_cap) {
        lab_cap = lab_cap ? lab_cap * 2 : 256;
        lab_evs = realloc(lab_evs, (size_t)lab_cap * sizeof *lab_evs);
        if (!lab_evs) { fprintf(stderr, "imp80: out of memory\n"); exit(1); }
    }
    lab_evs[nlab_evs].s = s;
    lab_evs[nlab_evs].is_def = is_def;
    nlab_evs++;
}

/* Collects the labels and gotos of one routine (or the module), skipping nested routines. */
static void lab_collect(stmt_t *list) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_ROUTINE) continue;
        if (s->kind == ST_LABEL && !s->sw_label) lab_push(s, 1);
        if (s->kind == ST_GOTO && !s->sw_jump) lab_push(s, 0);
        lab_collect(s->thenp);
        lab_collect(s->elsesp);
        lab_collect(s->body);
    }
}

static void lab_owner(stmt_t *body) {
    nlab_evs = 0;
    lab_collect(body);
    int n = nlab_evs;
    if (n == 0) return;
    char (*newname)[MAX_IDENT] = malloc((size_t)n * sizeof *newname);
    int *target = malloc((size_t)n * sizeof *target);
    if (!newname || !target) { fprintf(stderr, "imp80: out of memory\n"); exit(1); }
    /* a definition keeps its name if it is the first in this routine, else gets a new one */
    for (int i = 0; i < n; i++) {
        newname[i][0] = '\0';
        target[i] = -1;
        if (!lab_evs[i].is_def) continue;
        const char *nm = lab_evs[i].s->name;
        int seen = 0;
        for (int j = 0; j < i && !seen; j++)
            if (lab_evs[j].is_def && strcmp(lab_evs[j].s->name, nm) == 0) seen = 1;
        if (seen) snprintf(newname[i], MAX_IDENT, "%s_L%d", nm, ++lab_seq);
        else snprintf(newname[i], MAX_IDENT, "%s", nm);
    }
    /* resolve each goto before any name changes, since matching uses the original names */
    for (int g = 0; g < n; g++) {
        if (lab_evs[g].is_def) continue;
        const char *nm = lab_evs[g].s->name;
        for (int j = g + 1; j < n && target[g] < 0; j++)
            if (lab_evs[j].is_def && strcmp(lab_evs[j].s->name, nm) == 0) target[g] = j;
        for (int j = g - 1; j >= 0 && target[g] < 0; j--)
            if (lab_evs[j].is_def && strcmp(lab_evs[j].s->name, nm) == 0) target[g] = j;
    }
    for (int i = 0; i < n; i++) {
        stmt_t *s = lab_evs[i].s;
        if (lab_evs[i].is_def) {
            snprintf(s->name, sizeof s->name, "%s", newname[i]);
        } else if (target[i] >= 0) {
            snprintf(s->name, sizeof s->name, "%s", newname[target[i]]);
        }
    }
    free(newname);
    free(target);
}

static void lab_routines(stmt_t *list) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_ROUTINE) {
            lab_owner(s->body);
            lab_routines(s->body);
        } else {
            lab_routines(s->thenp);
            lab_routines(s->elsesp);
            lab_routines(s->body);
        }
    }
}

static void resolve_label_names(stmt_t *body) {
    lab_owner(body);
    lab_routines(body);
    free(lab_evs);
    lab_evs = NULL;
    nlab_evs = lab_cap = 0;
}

int gen_imp80(const char *buf, size_t len, FILE *outfile) {
    out = outfile;

    nsyms = 0;
    codelabel_counter = 0;
    dataname_counter = 0;
    nswlabs = 0;
    ndefined_routines = 0;
    nsigs = 0;
    num_externs = 0;

    lexer_t l = { buf, len, 0, 1, 1 };
    l.stmt_start = 1;   /* at the start of the file a statement may begin */
    int cap = (int)len + 16, n = 0;
    tokens = malloc((size_t)cap * sizeof *tokens);
    if (!tokens) return 1;
    for (;;) {
        token_t t = lex_next(&l);
        if (n >= cap) { cap *= 2; tokens = realloc(tokens, (size_t)cap * sizeof *tokens); if (!tokens) { return 1; } }
        tokens[n++] = t;
        if (t.type == TOK_EOF) break;
    }
    /* A line that ends in a comma, an operator or a connective continues the
     * statement on the next line: drop its newline token (as parser.c does). */
    {
        int m = 0;
        for (int k = 0; k < n; k++) {
            if (tokens[k].type == TOK_NEWLINE && m > 0) {
                const token_t *pt = &tokens[m - 1];
                /* An inline assembler instruction is a whole statement even though it is
                 * an operator token: only a real operator continues the line. */
                int cont = pt->type == TOK_COMMA ||
                           (pt->type == TOK_OP && strcmp(pt->text, ";") != 0 &&
                            !(pt->text[0] == '*' && pt->text[1] != '\0')) ||
                           (pt->type == TOK_KEYWORD && (strcasecmp(pt->text, "%AND") == 0 ||
                                strcasecmp(pt->text, "%OR") == 0 || strcasecmp(pt->text, "%ANDC") == 0 ||
                                strcasecmp(pt->text, "%ORC") == 0 || strcasecmp(pt->text, "%THEN") == 0 ||
                                strcasecmp(pt->text, "%RESULT") == 0 || strcasecmp(pt->text, "%IF") == 0 ||
                                strcasecmp(pt->text, "%UNLESS") == 0 || strcasecmp(pt->text, "%ELSE") == 0 ||
                                strcasecmp(pt->text, "%ELSEIF") == 0 || strcasecmp(pt->text, "%WHILE") == 0 ||
                                strcasecmp(pt->text, "%UNTIL") == 0));
                if (cont) continue;
            }
            tokens[m++] = tokens[k];
        }
        n = m;
    }
    ntokens = n;

    /* The heap is needed only by a runtime-bounded array (%RUNTIMEINTEGERARRAY, or a
     * %HALFINTEGERARRAY with a name bound, which becomes %RUNTIMEARRAY) or a %FREE. */
    uses_runtime_heap = 0;
    for (int k = 0; k < ntokens; k++) {
        if (strcasecmp(tokens[k].text, "%RUNTIMEINTEGERARRAY") == 0 ||
            strcasecmp(tokens[k].text, "%RUNTIMEARRAY") == 0 ||
            strcasecmp(tokens[k].text, "%HALFINTEGERARRAY") == 0 ||
            strcasecmp(tokens[k].text, "%FREE") == 0) {
            uses_runtime_heap = 1;
            break;
        }
    }

    pos = 0;
    stmt_t *body = NULL;

    /* Parse module-level statements */
    parse_stmt_list(&body);
    hoist_in_list(&body);
    resolve_routine_names(body);
    module_body = body;
    resolve_variable_names(body);
    resolve_label_names(body);
    /* after the renames, so each entry and jump carries its final switch name */
    collect_switch_labels(body, "");

    if (!out) { fprintf(stderr, "codegen: no output file set\n"); return 1; }

    /* Emit assembly header with DATA section for declarations */
    out_write("DATA\n");
    out_write("       TITLE IMP80_COMPILED\n");
    /* NL is a predefined system constant, the newline character (ISO value 10). */
    add_known("NL");
    out_write("&NL\tEQU X'a'\n");
    for (int i = 0; i < MAX_TEMPS; i++)
        out_writef("IMPTMP%d\n       WORD 0\n", i);
    for (int i = 0; i < MAX_QTEMPS; i++)
        out_writef("IMPQ%d\n       WORD 0\nIMPQ%dH\n       WORD 0\n", i, i);
    out_write("IMPELV\n       WORD 0\nIMPELVH\n       WORD 0\n");
    out_write("IMPELI\n       WORD 0\n");
    /* descriptor for INTEGER(addr): word 0 type/bound, word 1 address (see emit_integer_base) */
    out_write("IMPIDS\n       WORD 0\nIMPIDSH\n       WORD 0\n");
    out_write("IMPSHC\n       WORD 0\n");
    add_known("IMPSCN");
    add_known("IMPSCK");
    add_known("IMPSCO");
    add_known("IMPSCB");
    add_known("IMPSCL");
    add_known("IMPSTR");
    note_string("IMPSTR", STR_SCRATCH_CAP);
    /* scratch string for the source of a resolution of a %CONSTSTRING element (emit_resolve) */
    add_known("IMPCSR");
    note_string("IMPCSR", STR_SCRATCH_CAP);
    /* scratch strings IMPPRIVd for the chained string resolutions (see parse_resolve_at) */
    for (int d = 0; d < max_resolve_depth; d++) {
        char pname[16];
        snprintf(pname, sizeof pname, "IMPPRIV%d", d);
        add_known(pname);
        note_string(pname, STR_SCRATCH_CAP);
    }

    /* The runtime cells and the host-service stubs are emitted BEFORE the user's
     * declarations.  The LNB operand form addresses a cell by its absolute address, so a
     * cell is reachable from anywhere in the image only while it sits below the 18-bit
     * window (256 KB).  Written after a large module's own data these cells were past it
     * (b03user: IMPSTR at X'454AC), and every use from late code was unencodable.  Their
     * buffers move the program's variables up, which is why the test harness reads I and J
     * from the symbol table (VME_RUN_MEM_OFFSET=SYM:I) instead of assuming X'8098'. */
    collect_defined_routines(body);
    collect_call_externs(body);
    register_host_service_sigs();
    /* string copy cells (see emit_str_piece) */
    out_write("IMPSCN\n       WORD 0\nIMPSCK\n       WORD 0\nIMPSCO\n       WORD 0\n");
    /* the call stack's own cells (see stack_push): IMPSP is the top word's address,
     * IMPSTKA/IMPSTKV scratch.  The 32 KB IMPSTK array itself is only reached through a DR
     * descriptor, so it stays after the user's data (see below). */
    out_write("IMPSP\n       WORD IMPSTK\nIMPSTKLIM\n       WORD IMPSTKEND\nIMPSTKA\n       WORD 0\nIMPSTKV\n       WORD 0\nIMPLV\n       WORD 0\nIMPLVH\n       WORD 0\n");
    /* byte cells for the string resolution compare (see emit_resolve), and the 64-bit
     * division work cells (emit_div64: doubleword pairs). */
    out_write("IMPSCB\n       WORD 0\nIMPSCL\n       WORD 0\n");
    {
        static const char *dcells[] = {"IMPDA", "IMPDB", "IMPDR", "IMPDQ", "IMPDT", "IMPDT2", "IMPDO", "IMPDZ", "IMPDSA", "IMPDSB", "IMPDSS"};
        for (size_t k = 0; k < sizeof dcells / sizeof dcells[0]; k++)
            out_writef("%s\n       WORD 0\n%sH\n       WORD 0\n", dcells[k], dcells[k]);
        out_write("IMPDONE\n       WORD 1\nIMPDONEH\n       WORD 0\n");
        out_write("IMPDC\n       WORD 0\nIMPDCH\n       WORD 0\n");
    }
    /* scratch string IMPSTR for a concatenation that refers to its own target */
    out_write("IMPSTR\n       WORD X'0000001A'\n       WORD IMPSTRBUF\nIMPSTRBUF\n       WORD(64) 0\n");
    out_write("IMPCSR\n       WORD X'0000001A'\n       WORD IMPCSRBUF\nIMPCSRBUF\n       WORD(64) 0\n");
    for (int d = 0; d < max_resolve_depth; d++) {
        char pname[16];
        snprintf(pname, sizeof pname, "IMPPRIV%d", d);
        char decl[160];
        snprintf(decl, sizeof decl, "%s\n       WORD X'0000001A'\n       WORD %sBUF\n%sBUF\n       WORD(64) 0\n", pname, pname, pname);
        out_write(decl);
    }
    /* scratch cells for string function results in a concatenation argument (see concat_to_scratch) */
    for (int i = 0; i < NUM_STR_CALL_CELLS; i++) {
        char cname[16];
        snprintf(cname, sizeof cname, "IMPCS%d", i);
        add_known(cname);
        note_string(cname, STR_SCRATCH_CAP);
        out_writef("%s\n       WORD X'0000001A'\n       WORD %sBUF\n%sBUF\n       WORD(64) 0\n", cname, cname, cname);
    }
    /* one-character result cell of TOSTRING (see is_tostring_call) */
    add_known("IMPTOS");
    note_string("IMPTOS", 1);
    out_write("IMPTOS\n       WORD X'0000011A'\n       WORD IMPTOSBUF\nIMPTOSBUF\n       WORD(1) 0\n");
    /* The host services' stubs and argument cells (PRINTSTRING_S and friends): the caller's
     * argument code stores into them, so they need to be in reach too. */
    emit_host_services();

    /* Emit declarations next, including each routine's locals (scoped by routine name) */
    for (stmt_t *s = body; s; s = s->next) {
        if (s->kind == ST_DECL && dup_array_alias(body, s)) {
            continue;
        } else if (s->kind == ST_DECL || s->kind == ST_CONST) {
            compile_one_stmt(s);
        } else if (s->kind == ST_ROUTINE) {
            emit_routine_storage(s);
        }
    }
    /* The 32 KB call stack array, reached only through a DR descriptor. */
    out_write("IMPSTK\n       WORD(8192) 0\nIMPSTKEND\n");
    /* Heap for runtime-bounded arrays: a fixed block, and the next free byte of it.  These
     * are emitted after the declarations because uses_runtime_heap is only known once they
     * have been compiled. */
    if (uses_runtime_heap) {
        out_writef("IMPFREEN\n       WORD 0\nIMPFREEI\n       WORD 0\nIMPFREET\n       WORD(%d) 0\n", IMP_FREE_SLOTS * 2);
        out_writef("IMPHEAPNEXT\n       WORD %ld\nIMPHEAPEND\n       WORD %ld\n", IMP_HEAP_BASE, IMP_HEAP_BASE + IMP_HEAP_WORDS * 4L);
    }
    out_write("IMPENTRY\n");
    out_write("       TITLE IMP80_COMPILED\n");

    /* Generate the executable statements into a buffer first: the calls they make add
     * to the EXTRN list, which must be written before the code. */
    FILE *real_out = out;
    FILE *code_buf = tmpfile();
    if (!code_buf) {
        fprintf(stderr, "imp80: line %d: ", cur_line), fprintf(stderr, "cannot create code buffer\n");
        return 1;
    }
    out = code_buf;
    /* Routine bodies are emitted inline, so the program's entry (IMPENTRY) must jump
     * over them to the first executable statement, IMPMAIN. */
    int has_routine = 0;
    for (stmt_t *s = body; s; s = s->next)
        if (s->kind == ST_ROUTINE) has_routine = 1;
    if (has_routine) {
        emit_jump("IMPMAIN");   /* over every routine body: can be far */
        for (stmt_t *s = body; s; s = s->next)
            if (s->kind == ST_ROUTINE) compile_one_stmt(s);
    }
    emit_label("IMPMAIN");
    for (stmt_t *s = body; s; s = s->next) {
        if (s->kind == ST_DECL && strcmp(s->type, "%RUNTIMEARRAY") == 0) compile_runtime_array_decl(s);
        else if (s->kind != ST_DECL && s->kind != ST_CONST && s->kind != ST_ROUTINE) {
            compile_one_stmt(s);
        }
    }
    /* Falling off the end of the main body ends the program, as STOP does. */
    emit_stop();
    out = real_out;

    emit_externs();
    rewind(code_buf);
    char chunk[4096];
    size_t got;
    while ((got = fread(chunk, 1, sizeof chunk, code_buf)) > 0)
        fwrite(chunk, 1, got, out);
    fclose(code_buf);

    out_write("END\n");
    uses_runtime_heap = 0;

    free_stmts(body);
    free(tokens);
    tokens = NULL;
    ntokens = 0;
    pos = 0;
    return codegen_errors ? 1 : 0;
}
/* ---- x86-64 backend --------------------------------------------------- */
/*
 * Storage. Every declaration is a cell in one .data blob that starts at
 * .Limp80_base, so a 2900 address is a byte offset from that base: ADDR(x) is a
 * label difference and INTEGER(a)/BYTE(a) reach any cell. Words are stored
 * big-endian, as the 2900 stores them, so byte access agrees.
 *
 *   %INTEGER/%REAL        4 bytes           %LONGINTEGER/%LONGREAL   8 bytes
 *   %LONGLONGREAL        16 bytes           %STRING(n)               4 + 4*ceil(n/4)
 *
 * A %STRING is inline: the header word (length in the top byte) at +0 and the
 * characters one per byte from +4, which is what ADDR(S)+4 and LENGTH expect.
 *
 * A record instance is rfmt.size bytes per element; fields sit at the offsets
 * the shared record parser computed.
 *
 * Routine activations share their static cells (as on the 2900), so a call
 * saves the caller's cells on the machine stack and restores them afterwards.
 * Parameters: integers in %rdi..%r9; a %STRING(n) parameter is copied into the
 * callee's own descriptor; a %STRINGNAME / record-name parameter receives the
 * caller's address in its word cell.
 */

static FILE *xg_out = NULL;
static char xg_routine[MAX_IDENT] = "";
static int xg_reentrant = 0;  /* current routine can be re-entered: keep a private frame */
static int xg_problems = 0;

enum { XK_WORD, XK_LONG, XK_HALF, XK_BYTE, XK_STRING, XK_RECORD, XK_PTR, XK_ARRADDR };

/* Bytes of heap for runtime-bounded arrays.  The floor is XG_HEAP_BYTES; a declaration
 * whose element count is a compile-time constant adds its block, so a program that asks for
 * a big runtime array gets a heap that holds it.  A bound that is only known at run time
 * cannot be sized here and relies on the floor. */
#define XG_HEAP_BYTES 65536
#define XG_HEAP_MAX (4 * 1024 * 1024)
static int xg_heap_bytes = XG_HEAP_BYTES;

typedef struct {
    char name[MAX_IDENT];
    char owner[MAX_IDENT];
    char label[2 * MAX_IDENT + 8];
    int kind;
    int size;      /* bytes of storage */
    int elem;      /* element size for an array */
    int count;     /* elements (1 for a scalar) */
    int ndims;
    long lo1, lo2;
    long stride;
    int heap;      /* %RUNTIMEARRAY: the cell holds a block taken from IMP_HEAP, +4 its end */
    int heap2d;    /* that block is 2-D, so +8 holds the stride (dim 0 extent) */
    int fmt;       /* record format index, -1 if not a record */
    int recsize;   /* bytes per record element */
    int cap;       /* string capacity */
    int byref;     /* the cell holds an address (%STRINGNAME, %INTEGERNAME, record name) */
    int strname;   /* byref cell names a string descriptor */
    int isparam;
    int strarr;    /* %CONSTSTRING array: scratch index of element 0, -1 otherwise */
    int baseptr;   /* the record sits at an address held in the cell, not at the label */
    int init_addr; /* %CONST...ARRAYNAME A=addr: the cell is loaded with an address at start */
    int real;      /* a %LONGREAL cell holds an IEEE-754 double, not a 2900-order word pair */
} xdecl_t;

static xdecl_t xg_decls[4096];
static int xg_ndecls = 0;

typedef struct { char name[MAX_IDENT]; char owner[MAX_IDENT]; long val; } xsw_t;
static xsw_t xg_sws[1024];
static int xg_nsws = 0;

/* Extra data: string literals, concatenation scratches and string results. */
typedef struct { char label[64]; int size; int istext; char text[256]; } xextra_t;
static xextra_t xg_extra[1024];
static int xg_nextra = 0;

static void xg_emit(const char *fmt, ...) {
    va_list ap;
    if (!xg_out) return;
    va_start(ap, fmt);
    vfprintf(xg_out, fmt, ap);
    va_end(ap);
}

static void xg_error(int line, const char *fmt, ...) {
    va_list ap;
    fprintf(stderr, "x86: line %d: ", line);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fprintf(stderr, "\n");
    xg_problems++;
}

static int xg_has(const char *hay, const char *needle) {
    return hay && needle && strcasestr(hay, needle) != NULL;
}

static int xg_scratch(int size, int istext, const char *text) {
    if (xg_nextra >= 1024) return -1;
    xextra_t *x = &xg_extra[xg_nextra];
    snprintf(x->label, sizeof x->label, ".Lxs%d", xg_nextra);
    x->size = size;
    x->istext = istext;
    x->text[0] = '\0';
    if (istext && text) snprintf(x->text, sizeof x->text, "%s", text);
    return xg_nextra++;
}

/* ---- declarations ----------------------------------------------------- */

static xdecl_t *xg_find_in(const char *name, const char *owner) {
    for (int i = 0; i < xg_ndecls; i++)
        if (strcmp(xg_decls[i].name, name) == 0 && strcmp(xg_decls[i].owner, owner) == 0)
            return &xg_decls[i];
    return NULL;
}

/* Routines nest: one declared inside another's body is emitted after its parent and scopes
 * lexically, as IMP80 does, so a name is looked up in the current routine, then in each
 * routine it sits in, then at module level.  The chain is collected with the declarations. */
typedef struct { char name[MAX_IDENT]; char parent[MAX_IDENT]; } xparent_t;
static xparent_t xg_parents[512];
static int xg_nparents;

static void xg_note_parent(const char *name, const char *parent) {
    for (int i = 0; i < xg_nparents; i++)
        if (strcmp(xg_parents[i].name, name) == 0) return;
    if (xg_nparents >= 512) return;
    snprintf(xg_parents[xg_nparents].name, sizeof xg_parents[0].name, "%s", name);
    snprintf(xg_parents[xg_nparents].parent, sizeof xg_parents[0].parent, "%s", parent);
    xg_nparents++;
}

static const char *xg_parent_of(const char *name) {
    for (int i = 0; i < xg_nparents; i++)
        if (strcmp(xg_parents[i].name, name) == 0) return xg_parents[i].parent;
    return NULL;
}

/* Is OWNER the routine being emitted, one it nests in, or the module? */
static int xg_scope_has(const char *owner) {
    if (!owner[0]) return 1;
    for (const char *o = xg_routine; o && o[0]; o = xg_parent_of(o))
        if (strcmp(o, owner) == 0) return 1;
    return 0;
}

static xdecl_t *xg_find(const char *name) {
    for (const char *o = xg_routine; o && o[0]; o = xg_parent_of(o)) {
        xdecl_t *d = xg_find_in(name, o);
        if (d) return d;
    }
    xdecl_t *m = xg_find_in(name, "");
    if (m) return m;
    /* A declaration the parser left inside another routine's body (every activation shares
     * its static cells anyway) is used when the name is unambiguous: sup29gs declares ISTP
     * in one routine and pokes the tables it addresses from several others.  An ambiguous
     * name stays unresolved rather than silently meaning some other routine's cell. */
    xdecl_t *only = NULL;
    for (int i = 0; i < xg_ndecls; i++) {
        xdecl_t *d = &xg_decls[i];
        if (strcmp(d->name, name) != 0) continue;
        /* A plain scalar or string in another routine is used too (sup29gs declares its
         * chapter-level integers inside a routine body), but a constant of that spelling still
         * wins: const_shadow's K reads the block constant 2045, not R's local SS. */
        if (d->kind != XK_RECORD && d->kind != XK_PTR && d->kind != XK_ARRADDR) {
            long cv;
            if (const_int_value(name, &cv)) return NULL;
        } else if (d->kind == XK_PTR && d->fmt < 0) {
            /* A by-name parameter of a sibling routine is no more in scope than a plain scalar
             * of one: imp8004's DOPE VECTOR takes %INTEGERNAME LB, and GET IN ACC reads the
             * constant LB = X'7A'; the stray parameter made it compile LB as an address. */
            long cv;
            if (const_int_value(name, &cv)) return NULL;
        }
        if (only) {
            /* Several routines declare this name.  When the declarations describe the same
             * storage (`%RECORD(PARMF) POUT` in two routines), the first stands for all of them:
             * the cells are static anyway.  Differing declarations stay ambiguous. */
            if (only->kind != d->kind || only->fmt != d->fmt || only->size != d->size ||
                only->elem != d->elem || only->count != d->count || only->recsize != d->recsize) {
                /* a by-name record parameter names the same record as a whole record of its
                 * format: take the cell, which is what the routines that use P declare */
                if (only->fmt == d->fmt && (only->kind == XK_PTR) != (d->kind == XK_PTR)) {
                    if (d->kind == XK_PTR) only = d;
                    continue;
                }
                /* A plain scalar left in another routine shares a spelling with a record:
                 * the record is the name being used (P is a %RECORD(PARMF)%NAME parameter in
                 * the routines that take one, and a stray %INTEGER P sits in a folded branch). */
                int only_rec = (only->kind == XK_RECORD || only->kind == XK_PTR) && only->fmt >= 0;
                int d_rec = (d->kind == XK_RECORD || d->kind == XK_PTR) && d->fmt >= 0;
                if (only_rec != d_rec) {
                    if (!only_rec) only = d;
                    continue;
                }
                /* Two tables of one name with different extents: the later declaration is the
                 * one the routines after it mean (imp8004 declares FCOMP as 1:28 and later
                 * as 1:21).  Same element width and rank, so the newer one wins. */
                if (only->elem == d->elem && only->ndims == d->ndims) { only = d; continue; }
                return NULL;
            }
            continue;
        }
        only = d;
    }
    return only;
}

static void xg_add_decl(const stmt_t *s, const char *owner) {
    if (xg_ndecls >= 4096) return;
    if (xg_find_in(s->name, owner)) return;
    xdecl_t *d = &xg_decls[xg_ndecls++];
    memset(d, 0, sizeof *d);
    snprintf(d->name, sizeof d->name, "%s", s->name);
    snprintf(d->owner, sizeof d->owner, "%s", owner);
    if (owner[0]) snprintf(d->label, sizeof d->label, "%s_%s", owner, s->name);
    else snprintf(d->label, sizeof d->label, "%s", s->name);
    d->elem = 4;
    d->count = 1;
    d->stride = 1;
    d->fmt = -1;
    d->strarr = -1;
    d->kind = XK_WORD;

    if (strcmp(s->type, "%RECORD") == 0) {
        d->kind = XK_RECORD;
        d->fmt = (int)s->index.ival;
        d->count = s->index.nargs >= 1 ? s->index.nargs : 1;
        d->recsize = (d->fmt >= 0 && d->fmt < nrfmts) ? (int)rfmts[d->fmt].size : 4;
        d->elem = d->recsize;
        d->size = d->recsize * d->count;
        d->lo1 = s->lo;
        d->lo2 = s->lo2;
        d->ndims = s->ndims > 0 ? s->ndims : 1;
        d->stride = s->stride > 0 ? s->stride : 1;
        d->isparam = s->is_param;
        return;
    }
    if (strcmp(s->type, "%RECORDPTR") == 0 || strcmp(s->type, "%RECORDPARAM") == 0) {
        d->kind = XK_PTR;
        d->fmt = (int)s->index.ival;
        d->size = 4;
        d->isparam = s->is_param;
        /* a %RECORD(F)%NAME parameter is passed by name: its cell holds the caller's
         * record address, so the parameter stands for that record */
        d->byref = strcmp(s->type, "%RECORDPARAM") == 0;
        return;
    }
    if (strcmp(s->type, "%ARRPARAM") == 0) {
        d->kind = XK_ARRADDR;
        d->size = 4;
        d->byref = 1;
        d->isparam = s->is_param;
        if (s->index.ival >= 0) {
            /* %RECORD(F)%ARRAYNAME NAME: the cell holds the array's base address and the
             * elements are whole records, reached as NAME(i)_FIELD */
            d->fmt = (int)s->index.ival;
            if (d->fmt < nrfmts) { d->recsize = (int)rfmts[d->fmt].size; d->elem = d->recsize; }
            d->count = 0;
        }
        return;
    }
    if (strcmp(s->type, "%BYTEARRAYNAME") == 0 || strcmp(s->type, "%HALFARRAYNAME") == 0 ||
        strcmp(s->type, "%ARRAYNAME") == 0 || strcmp(s->type, "%LONGARRAYNAME") == 0) {
        /* %CONSTINTEGERARRAYNAME A=addr, and the byte/half/long spellings: the array lives
         * at an address this unit only knows as an expression, so the start-up code evaluates
         * it into the cell and element access is the array-name path at the declared width.
         * %CONSTRECORD(F)%ARRAYNAME M=addr is the same with whole records as elements. */
        d->kind = XK_ARRADDR;
        d->size = 4;
        d->init_addr = 1;
        d->elem = strcmp(s->type, "%LONGARRAYNAME") == 0 ? 8 :
                  strcmp(s->type, "%HALFARRAYNAME") == 0 ? 2 :
                  strcmp(s->type, "%BYTEARRAYNAME") == 0 ? 1 : 4;
        if (s->index.ival >= 0 && (int)s->index.ival < nrfmts) {
            d->fmt = (int)s->index.ival;
            d->recsize = (int)rfmts[d->fmt].size;
            d->elem = d->recsize;
            d->count = 0;   /* the address space gives the extent, so no bounds check */
        }
        return;
    }
    if (s->kind == ST_CONST && s->index.ival >= 0 && s->index.nargs == 1) {
        /* %CONSTRECORD(F)%NAME X=addr: one record at an address computed at start-up.  The
         * cell holds that address, so field access goes through it (baseptr). */
        d->kind = XK_RECORD;
        d->fmt = (int)s->index.ival;
        d->recsize = d->fmt < nrfmts ? (int)rfmts[d->fmt].size : 4;
        d->elem = d->recsize;
        d->size = 4;
        d->baseptr = 1;
        d->init_addr = 1;
        return;
    }
    if (strcmp(s->type, "%INTEGERARRAYNAME") == 0 || strcmp(s->type, "%LONGINTEGERARRAYNAME") == 0) {
        /* an array name: the cell holds the array's base address */
        d->kind = XK_ARRADDR;
        d->size = 4;
        d->elem = strcmp(s->type, "%LONGINTEGERARRAYNAME") == 0 ? 8 : 4;
        return;
    }
    if (strcmp(s->type, "%STRNAMEPARAM") == 0 || strcmp(s->type, "%NAMEPARAM") == 0) {
        d->kind = XK_PTR;
        d->size = 4;
        d->byref = 1;
        d->strname = strcmp(s->type, "%STRNAMEPARAM") == 0;
        d->isparam = s->is_param;
        return;
    }
    if (strcmp(s->type, "%STRPARAM") == 0) {
        int cap = (int)s->rhs.ival;
        if (cap <= 0) cap = 255;
        d->kind = XK_STRING;
        d->cap = cap;
        d->size = 4 + ((cap + 3) / 4) * 4;
        d->isparam = s->is_param;
        return;
    }
    if (strcmp(s->type, "%LONGPARAM") == 0) {
        d->kind = XK_LONG;
        d->size = 8;
        d->isparam = s->is_param;
        return;
    }
    if (s->nvals > 0 && s->cargs && xg_has(s->type, "STRING") && !s->is_param) {
        /* %CONSTSTRING(n)%ARRAY NAME(lo:hi)="a",...: a table of 4-byte addresses, one per
         * element, each naming the descriptor of that literal. */
        d->kind = XK_WORD;
        d->count = s->nvals;
        d->elem = 4;
        d->size = 4 * s->nvals;
        d->lo1 = s->lo;
        d->strarr = xg_nextra;
        for (int i = 0; i < s->nvals; i++) {
            const char *txt = s->cargs[i].name;
            size_t n = strlen(txt);
            xg_scratch(4 + (int)((n + 3) / 4) * 4, 1, txt);
        }
        return;
    }
    if (strcmp(s->type, "%STRING") == 0 || xg_has(s->type, "STRING")) {
        int cap = (int)s->rhs.ival;
        if (cap <= 0) cap = 255;
        d->kind = XK_STRING;
        d->cap = cap;
        d->size = 4 + ((cap + 3) / 4) * 4;
        d->isparam = s->is_param;
        return;
    }
    if (strcmp(s->type, "%RUNTIMEARRAY") == 0) {
        /* A runtime-bounded array lives in the heap: the cell holds the block's base
         * address, the word after it its end, so %FREE can give the block back, and for a
         * 2-D bound the word after that the stride (dim 0's extent), which is only known at
         * run time.  Element access is the array-name path (XK_ARRADDR). */
        sym_t *as = find_sym(s->name);
        d->kind = XK_ARRADDR;
        d->heap = 1;
        d->heap2d = s->hi_var1[0] != '\0';
        d->elem = s->elem ? s->elem :
                  (as && as->isbyte) ? 1 : (as && as->islong) ? 8 : (as && as->ishalf) ? 2 : 4;
        d->lo1 = as ? as->lo[0] : 0;
        d->lo2 = as ? as->lo[1] : 0;
        d->ndims = d->heap2d ? 2 : 1;
        d->count = 1;
        d->size = d->heap2d ? 12 : 8;
        if (!s->lo_var[0] && s->rhs.ival > 0 && xg_heap_bytes < XG_HEAP_MAX) {
            /* a constant bound: this block's bytes are known now, so the heap can hold it */
            long bytes = s->rhs.ival * d->elem;
            xg_heap_bytes += bytes > XG_HEAP_MAX ? XG_HEAP_MAX : (int)bytes;
            if (xg_heap_bytes > XG_HEAP_MAX) xg_heap_bytes = XG_HEAP_MAX;
        }
        return;
    }
    if (strcmp(s->type, "%ARRAY") == 0 || strcmp(s->type, "%RUNTIMEARRAY") == 0) {
        sym_t *as = find_sym(s->name);
        d->count = s->rhs.ival > 0 ? (int)s->rhs.ival : (as ? (int)as->count : 1);
        if (d->count < 1) d->count = 1;
        d->ndims = as ? as->ndims : 1;
        if (d->ndims < 1) d->ndims = 1;
        int islong = s->elem ? (s->elem == 8) : (as ? as->islong : 0);
        int ishalf = s->elem ? (s->elem == 2) : (as ? as->ishalf : 0);
        int isbyte = s->elem ? (s->elem == 1) : (as ? as->isbyte : 0);
        /* a %BYTEINTEGERARRAY element is one byte: DATA(0)=65 must put 0x41 at the address */
        d->kind = isbyte ? XK_BYTE : islong ? XK_LONG : ishalf ? XK_HALF : XK_WORD;
        d->elem = isbyte ? 1 : islong ? 8 : ishalf ? 2 : 4;
        d->lo1 = as ? as->lo[0] : 0;
        d->lo2 = as ? as->lo[1] : 0;
        d->stride = (as && as->dim[0] > 0) ? as->dim[0] : 1;
        d->size = d->count * d->elem;
        return;
    }
    if (xg_has(s->type, "LONGLONGREAL")) { d->kind = XK_LONG; d->size = 16; d->real = 1; return; }
    if (xg_has(s->type, "LONGREAL")) { d->kind = XK_LONG; d->size = 8; d->real = 1; return; }
    if (strcmp(s->type, "%REALPARAM") == 0) {
        d->kind = XK_LONG;
        d->size = 8;
        d->real = 1;
        d->isparam = s->is_param;
        return;
    }
    if (xg_has(s->type, "LONGINTEGER")) { d->kind = XK_LONG; d->size = 8; return; }
    if (strcmp(s->type, "%CONSTNAMECELL") == 0) {
        d->kind = XK_PTR;
        d->size = 4;
        d->byref = 1;
        d->init_addr = 1;
        return;
    }
    if (strcmp(s->type, "%INTEGERNAME") == 0 || strcmp(s->type, "%HALFINTEGERNAME") == 0 ||
        strcmp(s->type, "%BYTEINTEGERNAME") == 0 || xg_has(s->type, "STRINGNAME") ||
        xg_has(s->type, "NAMEPARAM")) {
        /* A local %INTEGERNAME/%STRINGNAME P is a by-name cell, the same cell a
         * %NAMEPARAM/%STRNAMEPARAM parameter has: it holds the address of the variable it
         * was bound to (P==target), so reading P goes through that address and a by-name
         * argument forwards it.  As a plain word, P==V stored the address but I=P returned
         * it and INC(P) incremented P itself instead of the variable it named. */
        d->kind = XK_PTR;
        d->size = 4;
        d->byref = 1;
        d->strname = xg_has(s->type, "STRINGNAME");
        d->isparam = s->is_param;
        return;
    }
    if (xg_has(s->type, "ARRAYNAME")) {
        /* %<type>ARRAYNAME NAME with no =addr: a one-word cell holding an array's base
         * address, bound at run time by NAME==ARRAY(addr,format).  Element access reads the
         * cell through the array-name path, as a runtime array's does. */
        int el = xg_has(s->type, "BYTEINTEGER") ? 1 : xg_has(s->type, "LONGINTEGER") ? 8 :
                 xg_has(s->type, "HALFINTEGER") ? 2 : 4;
        d->kind = XK_ARRADDR;
        d->heap = 0;
        d->elem = el;
        d->count = 1;
        d->ndims = 1;
        d->size = 8;
        return;
    }
    if (xg_has(s->type, "HALF")) { d->kind = XK_HALF; d->size = 2; return; }
    d->size = 4;
}

static void xg_collect(stmt_t *list, const char *owner) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_DECL) {
            xg_add_decl(s, owner);
        } else if (s->kind == ST_CONST &&
                   (strcmp(s->type, "%ARRAYNAME") == 0 || strcmp(s->type, "%LONGARRAYNAME") == 0 ||
                    strcmp(s->type, "%BYTEARRAYNAME") == 0 || strcmp(s->type, "%HALFARRAYNAME") == 0 ||
                    (s->index.ival >= 0 && s->index.nargs == 1))) {
            /* a %CONST...ARRAYNAME / %CONSTRECORD...=%NAME: these are constants only in the
             * sense that the address is fixed; they name storage, so they get a cell */
            xg_add_decl(s, owner);
        } else if (s->kind == ST_ROUTINE) {
            /* A routine hoisted out of a block of another routine is still lexically inside
             * it: imp8004 declares its analysis helpers inside CSS's blocks and they read
             * CSS's parameter P, so taking the parent from the list position alone made them
             * module-level and P resolved to another routine's cell. */
            const char *par = (s->scope_parent && s->scope_parent->name[0]) ? s->scope_parent->name : owner;
            xg_note_parent(s->name, par);
            xg_collect(s->body, s->name);
        } else {
            xg_collect(s->thenp, owner);
            xg_collect(s->elsesp, owner);
            xg_collect(s->body, owner);
        }
    }
}

static void xg_collect_switches(stmt_t *list, const char *owner) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_LABEL && s->sw_label && xg_nsws < 1024) {
            long v = 0;
            if (eval_const(&s->index, &v)) {
                snprintf(xg_sws[xg_nsws].name, sizeof xg_sws[0].name, "%s", s->name);
                snprintf(xg_sws[xg_nsws].owner, sizeof xg_sws[0].owner, "%s", owner);
                xg_sws[xg_nsws].val = v;
                xg_nsws++;
            }
        }
        if (s->kind == ST_ROUTINE) xg_collect_switches(s->body, s->name);
        else {
            xg_collect_switches(s->thenp, owner);
            xg_collect_switches(s->elsesp, owner);
            xg_collect_switches(s->body, owner);
        }
    }
}

/* The header of a string descriptor whose length is n. */
static unsigned long xg_header(int n) { return ((unsigned long)n << 8) | 0x1AUL; }

/* A word held in 2900 (big-endian) order has to be byte-swapped before it is
 * written as a .long, which the assembler lays out little-endian. */
static unsigned long xg_swap32(unsigned long v) {
    return ((v & 0x000000FFUL) << 24) | ((v & 0x0000FF00UL) << 8) |
           ((v & 0x00FF0000UL) >> 8) | ((v & 0xFF000000UL) >> 24);
}

/* Translate a C string into the packed 4-chars-per-word 2900 order. */
static void xg_emit_chars(const char *text) {
    size_t n = strlen(text);
    size_t words = (n + 3) / 4;
    for (size_t w = 0; w < words; w++) {
        unsigned long v = 0;
        for (int b = 0; b < 4; b++) {
            size_t k = w * 4 + (size_t)b;
            v = (v << 8) | (k < n ? xg_ebcdic_char((unsigned char)text[k])
                                  : (gen_ebcdic ? 0x40 : (unsigned char)' '));
        }
        xg_emit("       .long 0x%08lX\n", xg_swap32(v));
    }
}

static void xg_emit_data(void) {
    xg_emit("       .data\n");
    xg_emit("       .balign 8\n");
    xg_emit(".Limp80_base:\n");
    xg_emit("       .balign 4\n");
    xg_emit("IMPSTRCAP:\n");
    xg_emit("       .space 4\n");
    /* Value-result temporaries for a local handed by name to a call that re-enters the routine. */
    xg_emit("IMPTMPSP:\n");
    xg_emit("       .space 4\n");
    xg_emit("IMPTMP:\n");
    xg_emit("       .space 16384\n");
    for (int i = 0; i < xg_ndecls; i++) {
        xdecl_t *d = &xg_decls[i];
        int align = (d->kind == XK_LONG || d->kind == XK_RECORD) ? 8 : 4;
        xg_emit("       .balign %d\n", align);
        xg_emit("%s:\n", d->label);
        xg_emit("       .space %d\n", d->size);
    }
    /* The heap for %RUNTIMEINTEGERARRAY blocks and %FREE.  It sits inside the blob, so a
     * block's address is a base offset like any other array's. */
    xg_emit("       .balign 8\n");
    xg_emit("IMP_HEAP:\n");
    xg_emit("       .space %d\n", xg_heap_bytes);
    xg_emit("IMP_HEAPLIM:\n");
    xg_emit("       .balign 4\n");
    xg_emit("IMP_HEAPNEXT:\n       .space 4\n");
    xg_emit("IMP_HEAPEND:\n       .space 4\n");
    /* The 2900 workfile: a per-process scratch store that imp8004 maps its source-line and
     * dictionary arrays onto (CC==ARRAY(WKFILEAD+32), A, ...).  It is inside the blob, so its
     * address is a base offset like any other, and the word at +8 holds its size in bytes
     * because the compiler reads WKFILEAD+8 for WKFILEK (size >> 10).  4 MB, not the 512 KB the
     * 2900 gave it: imp8004 raises FAULT 102 when its store pointer passes
     * WKFILEK*768-300 words, and a 512 KB workfile ran out part way through its own source.
     * A WKFILEK above 512 also selects the larger 2047-name dictionary. */
    xg_emit("       .balign 8\n");
    xg_emit("IMP_WORK:\n");
    xg_emit("       .space %d\n", (12 * 1024 * 1024));
    xg_emit("       .balign 8\n");
    xg_emit(".Limp80_limit:\n");
    xg_emit("       .space 8\n");
    /* LPUT's own cells: the command line (main stores it) and its output file. These are
     * reached by label, never by a 2900 address, so they sit outside the data blob. */
    xg_emit("       .balign 4\n");
    xg_emit("IMP_ARGC:\n       .space 4\n");
    xg_emit("       .balign 8\n");
    xg_emit("IMP_ARGV:\n       .space 8\n");
    xg_emit("       .balign 4\n");
    xg_emit("IMP_LPUTFD:\n       .space 4\n");
    xg_emit("       .balign 4\n");
    xg_emit("IMP_LPFULL:\n       .space 4\n");
    /* COMREG's register map: a host-side array standing in for the 2900 common
     * registers, which this machine does not have.  Reached by label only. */
    xg_emit("       .balign 4\n");
    xg_emit("IMP_CREG:\n       .space 256\n");
    xg_emit("       .balign 8\n");
    xg_emit("IMP_LREC:\n       .space 262144\n");
}

/* Literals and scratches are created while code is generated, so they are
 * emitted after it (the references are forward references). */
static void xg_emit_extras(void) {
    if (xg_nextra == 0) return;
    xg_emit("       .data\n");
    for (int i = 0; i < xg_nextra; i++) {
        xextra_t *x = &xg_extra[i];
        xg_emit("       .balign 4\n");
        xg_emit("%s:\n", x->label);
        if (x->istext) {
            int n = (int)strlen(x->text);
            xg_emit("       .long 0x%08lX\n", xg_swap32(xg_header(n)));
            xg_emit_chars(x->text);
        } else {
            xg_emit("       .space %d\n", x->size);
        }
    }
}

/* ---- scalar access ---------------------------------------------------- */

/* A %LONGINTEGER is two 2900-order words: the HIGH (most significant) word at
 * +0, the low word at +4, each stored big-endian -- matching the real 2900's
 * own big-endian word order (ACC is the MS word at the lower address, as
 * LSD/ST/descriptors use throughout this project).  imp8004.imp's own CTOP/
 * EXTRACT routine depends on this directly via raw address arithmetic
 * (INTEGER(ADDR(VAL))=OPND_D; INTEGER(ADDR(VAL)+4)=OPND_XTRA, with OPND_D the
 * high word) -- an earlier "low at +0" convention here was self-consistent
 * for ordinary +/-/* / comparisons (which never inspect the two halves
 * separately) but silently produced the wrong 64-bit value wherever imp8004.imp
 * reads/writes a %LONGINTEGER's two words directly, e.g. a %CONSTLONGINTEGER
 * combined via "!" with another term folded a shifted constant (DIRACR<<56)
 * to zero. */
static void xg_imm(long v) {
    if (v >= -2147483648L && v <= 4294967295L) {
        xg_emit("       movl $%ld, %%eax\n", v & 0xFFFFFFFFL);
        /* movl clears the upper half, so a 32-bit word with its sign bit set
         * (a negative integer, written -2 or X'FFFFFFFE') must be widened
         * back to a negative 64-bit value before it is used as one. */
        if (v & 0x80000000L) xg_emit("       cltq\n");
    } else xg_emit("       movabsq $%ld, %%rax\n", v);
}

static void xg_load(const char *label, int size) {
    if (size == 8) {
        xg_emit("       movl %s(%%rip), %%edx\n       bswap %%edx\n", label);
        xg_emit("       movl %s+4(%%rip), %%eax\n       bswap %%eax\n", label);
        xg_emit("       shlq $32, %%rdx\n       orq %%rdx, %%rax\n");
    } else if (size == 16) {
        xg_emit("       movq %s(%%rip), %%rax\n", label);
        xg_emit("       bswapq %%rax\n");
    } else if (size == 2) {
        xg_emit("       movzwl %s(%%rip), %%eax\n", label);
        xg_emit("       rolw $8, %%ax\n");
    } else if (size == 1) {
        xg_emit("       movzbl %s(%%rip), %%eax\n", label);
    } else {
        xg_emit("       movl %s(%%rip), %%eax\n", label);
        xg_emit("       bswap %%eax\n");
    }
}

static void xg_store(const char *label, int size) {
    if (size == 8) {
        xg_emit("       movq %%rax, %%rdx\n       shrq $32, %%rdx\n       bswap %%edx\n");
        xg_emit("       movl %%edx, %s(%%rip)\n", label);
        xg_emit("       bswap %%eax\n       movl %%eax, %s+4(%%rip)\n", label);
    } else if (size == 16) {
        xg_emit("       bswapq %%rax\n");
        xg_emit("       movq %%rax, %s(%%rip)\n", label);
        /* A %LONGLONGREAL is four words: the value occupies the first two, and the upper
         * half is cleared rather than left holding the previous contents, so X=0 makes
         * INTEGER(ADDR(X)+12) zero. */
        xg_emit("       movq $0, %s+8(%%rip)\n", label);
    } else if (size == 2) {
        xg_emit("       rolw $8, %%ax\n");
        xg_emit("       movw %%ax, %s(%%rip)\n", label);
    } else if (size == 1) {
        xg_emit("       movb %%al, %s(%%rip)\n", label);
    } else {
        xg_emit("       bswap %%eax\n");
        xg_emit("       movl %%eax, %s(%%rip)\n", label);
    }
}

/* Load/store through a base-relative address already in %r11. */
static void xg_load_at(int size) {
    if (size == 8) {
        xg_emit("       movl (%%r11), %%edx\n       bswap %%edx\n");
        xg_emit("       movl 4(%%r11), %%eax\n       bswap %%eax\n");
        xg_emit("       shlq $32, %%rdx\n       orq %%rdx, %%rax\n");
    }
    else if (size == 2) { xg_emit("       movzwl (%%r11), %%eax\n       rolw $8, %%ax\n"); }
    else if (size == 1) { xg_emit("       movzbl (%%r11), %%eax\n"); }
    else { xg_emit("       movl (%%r11), %%eax\n       bswap %%eax\n"); }
}

static void xg_store_at(int size, const char *src32) {
    if (size == 8) {
        /* only a 32-bit value is ever handed in, so the high word is zero */
        xg_emit("       movl $0, (%%r11)\n");
        xg_emit("       movl %s, %%eax\n", src32);
        xg_emit("       bswap %%eax\n       movl %%eax, 4(%%r11)\n");
    } else if (size == 2) {
        xg_emit("       movl %s, %%eax\n", src32);
        xg_emit("       rolw $8, %%ax\n       movw %%ax, (%%r11)\n");
    } else if (size == 1) {
        xg_emit("       movl %s, %%eax\n", src32);
        xg_emit("       movb %%al, (%%r11)\n");
    } else {
        xg_emit("       movl %s, %%eax\n", src32);
        xg_emit("       bswap %%eax\n       movl %%eax, (%%r11)\n");
    }
}

/* Address of a label as a base-relative offset, in %eax. */
static void xg_addr_of_label(const char *label) {
    xg_emit("       leaq %s(%%rip), %%rax\n", label);
    xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
    xg_emit("       subq %%rcx, %%rax\n");
}

/* ---- string helpers --------------------------------------------------- */

static int xg_is_string_expr(expr_t *e);

/* An expression that yields a 2900 address (a plain offset, not a stored word). */
static int xg_is_addrexpr(expr_t *e) {
    if (!e) return 0;
    if (e->kind == EX_CALL && strcasecmp(e->name, "ADDR") == 0) return 1;
    if (e->kind == EX_BINOP && (strcmp(e->op, "+") == 0 || strcmp(e->op, "-") == 0))
        return xg_is_addrexpr(e->left) || xg_is_addrexpr(e->right);
    return 0;
}

/* An address expression built on a string: INTEGER of it keeps the address, and
 * BYTE of it reads at that address. A nested INTEGER of such an address value is
 * a load, so INTEGER(INTEGER(ADDR(S)+4)) gives the word at the characters. */
static int xg_str_addr_expr(expr_t *e) {
    if (!e) return 0;
    if (e->kind == EX_CALL && strcasecmp(e->name, "ADDR") == 0 && e->nargs == 1)
        return xg_is_string_expr(&e->args[0]);
    if (e->kind == EX_CALL && strcasecmp(e->name, "INTEGER") == 0 && e->nargs == 1)
        return xg_str_addr_expr(&e->args[0]);
    if (e->kind == EX_BINOP && (strcmp(e->op, "+") == 0 || strcmp(e->op, "-") == 0))
        return xg_str_addr_expr(e->left) || xg_str_addr_expr(e->right);
    return 0;
}

static int xg_is_intcall(expr_t *e) {
    return e && e->kind == EX_CALL && strcasecmp(e->name, "INTEGER") == 0;
}

static void xg_gen_str(expr_t *e, int line);
static void xg_gen_expr(expr_t *e);
static stmt_t *xg_routine_def(const char *name);
static void xg_elem_offset(const xdecl_t *d, expr_t *idx, expr_t *idx2, int line);
static void xg_heap_off(const xdecl_t *d, expr_t *i1, expr_t *i2);
static void xg_heap_base(const xdecl_t *d);
static void xg_gen_cond(expr_t *e, const char *tl, const char *fl);
static void xg_call_seq(const char *name, expr_t *args, int nargs, int line);
static int xg_is_routine(const char *name);

/* Copy SRC descriptor into DST descriptor, at most CAP characters. */
static void xg_strcpy_regs(const char *dstreg, const char *srcreg, int cap) {
    xg_emit("       movl %s, %%edi\n", dstreg);
    xg_emit("       movl %s, %%esi\n", srcreg);
    if (cap > 0) xg_emit("       movl $%d, %%edx\n", cap);
    else xg_emit("       movl IMPSTRCAP(%%rip), %%edx\n");
    xg_emit("       call IMPSCPY\n");
}

/* Compare two descriptors; a case-insensitive compare when IC. */
static void xg_strcmp_regs(const char *areg, const char *breg, int ic) {
    xg_emit("       movl %s, %%edi\n", areg);
    xg_emit("       movl %s, %%esi\n", breg);
    xg_emit("       call %s\n", ic ? "IMPSCMPI" : "IMPSCMP");
}

/* ---- record field resolution ------------------------------------------ */

typedef struct {
    int ok;
    int kind;      /* XK_WORD/LONG/HALF/BYTE/STRING/RECORD, or XK_PTR for an address field */
    int size;
    int cap;       /* string capacity */
    int fmt;       /* record format of the field */
    int byname;    /* %INTEGERNAME field: the word holds an address to dereference */
    int count;     /* elements when the field is an array */
    long lo;       /* lower bound of an array field */
    int elem;      /* element size of an array field */
} xfield_t;

static const rfield_t *xg_rfield(int fmt, const char *name) {
    if (fmt < 0 || fmt >= nrfmts || !rfmts[fmt].ok) return NULL;
    for (int i = 0; i < rfmts[fmt].nfields; i++)
        if (strcmp(rfmts[fmt].fields[i].name, name) == 0) return &rfmts[fmt].fields[i];
    return NULL;
}

static int xg_rfield_kind(const rfield_t *fd) {
    if (fd->str) return XK_STRING;
    if (fd->rfmt >= 0) return fd->ptr ? XK_PTR : XK_RECORD;
    if (fd->ptr) return XK_PTR;
    if (fd->size == 8) return XK_LONG;
    if (fd->size == 2) return XK_HALF;
    if (fd->size == 1) return XK_BYTE;
    return XK_WORD;
}

/* The record instance whose name is the longest prefix of NAME, with the field
 * path that follows it.  Emits the field's base-relative address in %eax. */
/* The record instance a field spelling belongs to: the longest declared name that is a
 * prefix of NAME followed by '_'.  A routine's own records win; a record declared in another
 * routine is used when its name is unique (sup29gs declares COM and ISTP inside one routine
 * and reads their fields from the others). */
/* How far OWNER is from the routine being emitted: 0 is the routine itself, then its
 * parents, and the module last.  A declaration in an inner scope shadows an outer one. */
static int xg_owner_level(const char *owner) {
    int lvl = 0;
    for (const char *o = xg_routine; o && o[0]; o = xg_parent_of(o), lvl++)
        if (strcmp(o, owner) == 0) return lvl;
    return lvl + 1;
}

static xdecl_t *xg_find_recbase(const char *name, size_t *blen_out, int any_owner) {
    xdecl_t *base = NULL;
    size_t blen = 0;
    int blvl = 0;
    int differ = 0;
    for (int i = 0; i < xg_ndecls; i++) {
        xdecl_t *d = &xg_decls[i];
        if (d->kind != XK_RECORD && d->kind != XK_PTR) continue;
        if (!any_owner && !xg_scope_has(d->owner)) continue;
        size_t n = strlen(d->name);
        if (n < blen || strncasecmp(name, d->name, n) != 0) continue;
        if (name[n] != '_') continue;
        int lvl = xg_owner_level(d->owner);
        if (base && n == blen) {
            /* An inner declaration shadows an outer one of the same spelling: the chapter has
             * %CONSTRECORD(IOSTATF)%NAME IOSTAT and a routine declares its own IOSTAT, and a
             * chapter record P stands behind the by-name record parameter P of every routine
             * that takes one (a 40-byte record against a 4-byte address cell). */
            if (lvl != blvl) {
                if (lvl < blvl) { base = d; blvl = lvl; differ = 0; }
                continue;
            }
            /* The same record declared in two routines (`%RECORD(PARMF) POUT`): when both
             * describe the same storage the first stands for both, as in xg_find, since the
             * cells are static anyway.  Differing declarations stay ambiguous, except that a
             * by-name record parameter (an address cell) stands for the same record as a
             * whole record of its format — sup29gs' chapter record P is 40 bytes while the P
             * of each routine that takes one is the 4-byte cell holding the caller's record. */
            if (base->kind != d->kind || base->fmt != d->fmt || base->size != d->size ||
                base->elem != d->elem || base->count != d->count || base->recsize != d->recsize) {
                if (base->fmt == d->fmt && (base->kind == XK_PTR) != (d->kind == XK_PTR)) {
                    if (d->kind == XK_PTR) base = d;
                    continue;
                }
                differ = 1;
            }
            continue;
        }
        if (!base || n > blen) { base = d; blen = n; blvl = lvl; differ = 0; }
    }
    *blen_out = blen;
    return differ ? NULL : base;
}

static int xg_field_path(const char *name, xfield_t *out, int emit) {
    size_t blen = 0;
    xdecl_t *base = xg_find_recbase(name, &blen, 0);
    if (!base) base = xg_find_recbase(name, &blen, 1);
    if (!base) return 0;
    const char *rest = name + blen + 1;
    int fmt = base->fmt;
    if (base->count > 1) return 0;
    if (emit) {
        if (base->baseptr) {
            /* the record sits at the address its cell holds */
            xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", base->label);
        } else {
            xg_addr_of_label(base->label);
        }
    }
    if (base->kind == XK_PTR) {
        if (emit) {
            xg_emit("       movl %%eax, %%r11d\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
            xg_emit("       addq %%rcx, %%r11\n");
            xg_load_at(4);
        }
        fmt = base->fmt;
    }
    memset(out, 0, sizeof *out);
    out->fmt = fmt;
    char seg[MAX_IDENT];
    while (*rest) {
        size_t n = 0;
        while (rest[n] && rest[n] != '_') n++;
        if (n >= sizeof seg) return 0;
        memcpy(seg, rest, n);
        seg[n] = '\0';
        const rfield_t *fd = xg_rfield(fmt, seg);
        if (!fd) return 0;
        if (emit) xg_emit("       addl $%ld, %%eax\n", fd->offset);
        rest += n;
        if (*rest == '_') rest++;
        out->kind = xg_rfield_kind(fd);
        out->size = (int)fd->size;
        out->fmt = fd->rfmt;
        out->byname = fd->ptr && fd->rfmt < 0;
        out->count = (int)fd->count;
        out->lo = fd->lo;
        out->elem = fd->count > 0 ? (int)(fd->size / fd->count) : (int)fd->size;
        if (out->kind == XK_WORD && fd->count > 1) {
            out->kind = out->elem == 8 ? XK_LONG : out->elem == 2 ? XK_HALF : out->elem == 1 ? XK_BYTE : XK_WORD;
            out->size = out->elem;
        }
        if (out->kind == XK_STRING) { out->cap = (int)fd->size - 4; return 1; }
        if (out->kind == XK_PTR) {
            if (*rest) {
                /* the address is held in the field: dereference it and go on */
                if (emit) {
                    xg_emit("       movl %%eax, %%r11d\n");
                    xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
                    xg_emit("       addq %%rcx, %%r11\n");
                    xg_load_at(4);
                }
                fmt = fd->rfmt;
                out->kind = XK_WORD;
                out->byname = 0;
                if (fmt < 0) return 0;
            }
            return 1;
        }
        if (out->kind == XK_RECORD) {
            if (!*rest) return 1;
            fmt = fd->rfmt;
            if (fmt < 0) return 0;
        } else if (*rest) {
            return 0;
        } else {
            return 1;
        }
    }
    return *name == '\0' ? 0 : 0;
}

static int xg_is_string_expr(expr_t *e) {
    if (!e) return 0;
    switch (e->kind) {
    case EX_INTEGER: return e->isstr;
    case EX_NAME: {
        xdecl_t *d = xg_find(e->name);
        if (d) return d->kind == XK_STRING;
        xfield_t f;
        return xg_field_path(e->name, &f, 0) && f.kind == XK_STRING;
    }
    case EX_BINOP:
        if (strcmp(e->op, ".") != 0) return 0;
        /* `.` is a concatenation only when an operand is a string: A.B on two numbers is
         * IMP80's rotate, which xg_gen_expr emits as ROT does on the 2900 path. */
        return xg_is_string_expr(e->left) || xg_is_string_expr(e->right);
    case EX_CALL:
        /* a %STRINGFNSPEC call returns NAME_RESULT, a string */
        if (strfnspec_cap(e->name) > 0) return 1;
        if (strcasecmp(e->name, "TOSTRING") == 0) return 1;
        if (strcasecmp(e->name, "STRING") == 0) return 1;
        if (strcasecmp(e->name, "LENGTH") == 0) return 0;
        if (e->field[0]) {
            xdecl_t *d = xg_find(e->name);
            if (d && d->kind == XK_RECORD) {
                const rfield_t *fd = xg_rfield(d->fmt, e->field);
                return fd && fd->str;
            }
            return 0;
        }
        if (xg_is_routine(e->name)) {
            stmt_t *r = NULL;
            for (stmt_t *s = module_body; s; s = s->next)
                if (s->kind == ST_ROUTINE && strcmp(s->name, e->name) == 0) r = s;
            return r && strcmp(r->type, "%STRINGFN") == 0;
        }
        xdecl_t *sd = xg_find(e->name);
        if (sd && sd->strarr >= 0 && e->nargs == 1) return 1;
        return 0;
    default: return 0;
    }
}

/* Address of a string expression's descriptor, in %eax. */
static void xg_gen_str(expr_t *e, int line) {
    if (!e) { xg_emit("       xorl %%eax, %%eax\n"); return; }
    if (e->kind == EX_INTEGER && e->isstr) {
        int idx = xg_scratch(4 + ((int)strlen(e->name) + 3) / 4 * 4, 1, e->name);
        xg_addr_of_label(xg_extra[idx].label);
        return;
    }
    if (e->kind == EX_NAME) {
        xdecl_t *d = xg_find(e->name);
        if (d) {
            if (d->kind == XK_PTR && d->byref && d->strname) {
                xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", d->label);
                return;
            }
            if (d->kind == XK_STRING) {
                if (d->byref) {
                    /* %STRINGNAME: the cell holds the caller's address */
                    xg_emit("       movl %s(%%rip), %%eax\n", d->label);
                    xg_emit("       bswap %%eax\n");
                } else {
                    xg_addr_of_label(d->label);
                }
                return;
            }
            xg_error(line, "'%s' is not a string", e->name);
            xg_emit("       xorl %%eax, %%eax\n");
            return;
        }
        xfield_t f;
        if (xg_field_path(e->name, &f, 1) && f.kind == XK_STRING) return;
        xg_error(line, "'%s' is not a string", e->name);
        xg_emit("       xorl %%eax, %%eax\n");
        return;
    }
    if (e->kind == EX_BINOP && strcmp(e->op, ".") == 0) {
        int idx = xg_scratch(4 + 64 * 4, 0, NULL);
        xg_gen_str(e->right, line);
        xg_emit("       pushq %%rax\n");
        xg_gen_str(e->left, line);
        xg_emit("       pushq %%rax\n");
        xg_emit("       popq %%rsi\n");            /* left */
        xg_addr_of_label(xg_extra[idx].label);
        xg_emit("       movl %%eax, %%edi\n");
        xg_emit("       call IMPSCPYC\n");         /* dst=edi, src=esi, cap=255 */
        xg_addr_of_label(xg_extra[idx].label);
        xg_emit("       movl %%eax, %%edi\n");
        xg_emit("       popq %%rsi\n");            /* right */
        xg_emit("       call IMPSCAT\n");
        xg_addr_of_label(xg_extra[idx].label);
        return;
    }
    if (e->kind == EX_CALL) {
        if (strcasecmp(e->name, "TOSTRING") == 0 && e->nargs == 1) {
            int idx = xg_scratch(4 + 8 * 4, 0, NULL);
            xg_gen_expr(&e->args[0]);
            xg_emit("       movl %%eax, %%esi\n");
            xg_addr_of_label(xg_extra[idx].label);
            xg_emit("       movl %%eax, %%edi\n");
            xg_emit("       movl $4, %%edx\n");
            xg_emit("       call IMPSTOSTR\n");
            xg_addr_of_label(xg_extra[idx].label);
            return;
        }
        if (e->field[0]) {
            xfield_t f;
            char full[2 * MAX_IDENT + 2];
            if (e->nargs == 1) {
                xdecl_t *d = xg_find(e->name);
                if (!d || d->kind != XK_RECORD) { xg_error(line, "'%s' is not a record array", e->name); xg_emit("       xorl %%eax, %%eax\n"); return; }
                xg_gen_expr(&e->args[0]);
                if (d->lo1) xg_emit("       subl $%ld, %%eax\n", d->lo1);
                if (d->recsize != 1) xg_emit("       imull $%d, %%eax\n", d->recsize);
                xg_emit("       movslq %%eax, %%rax\n");
                xg_emit("       leaq %s(%%rip), %%rcx\n", d->label);
                xg_emit("       leaq .Limp80_base(%%rip), %%rdx\n");
                xg_emit("       subq %%rdx, %%rcx\n");
                xg_emit("       addq %%rcx, %%rax\n");
                const rfield_t *fd = xg_rfield(d->fmt, e->field);
                if (!fd) { xg_error(line, "field '%s' is not in the format", e->field); return; }
                xg_emit("       addl $%ld, %%eax\n", fd->offset);
                if (fd->str) return;
                xg_error(line, "field '%s' is not a string", e->field);
                return;
            }
            snprintf(full, sizeof full, "%s_%s", e->name, e->field);
            if (xg_field_path(full, &f, 1) && f.kind == XK_STRING) return;
            xg_error(line, "'%s' is not a string", full);
            xg_emit("       xorl %%eax, %%eax\n");
            return;
        }
        if (strfnspec_cap(e->name) > 0) {
            /* A call of a %STRINGFNSPEC: the routine leaves its result in NAME_RESULT (the
             * convention the 2900 path uses too), a descriptor sized by the spec. */
            char res[2 * MAX_IDENT + 8];
            xg_call_seq(e->name, e->args, e->nargs, line);
            snprintf(res, sizeof res, "%s_RESULT", e->name);
            xg_addr_of_label(res);
            return;
        }
        if (xg_is_routine(e->name)) {
            stmt_t *r = NULL;
            for (stmt_t *s = module_body; s; s = s->next)
                if (s->kind == ST_ROUTINE && strcmp(s->name, e->name) == 0) r = s;
            if (!r || strcmp(r->type, "%STRINGFN") != 0) {
                xg_error(line, "'%s' does not return a string", e->name);
                xg_emit("       xorl %%eax, %%eax\n");
                return;
            }
            xg_call_seq(e->name, e->args, e->nargs, line);
            return;
        }
        if (strcasecmp(e->name, "STRING") == 0 && e->nargs == 1) {
            /* STRING(ADDR(v)) where v is already a %STRING: the address is v's own
             * descriptor, so this reads the string back rather than a counted buffer. */
            expr_t *a0 = &e->args[0];
            if (a0->kind == EX_CALL && strcasecmp(a0->name, "ADDR") == 0 && a0->nargs == 1 &&
                a0->args[0].kind == EX_NAME) {
                xdecl_t *ad = xg_find(a0->args[0].name);
                if (ad && ad->kind == XK_STRING) { xg_gen_str(&a0->args[0], line); return; }
            }
            /* the counted string at an address: length in the top byte, chars at +1 */
            int idx = xg_scratch(4 + 64 * 4, 0, NULL);
            /* The address is in host order after xg_gen_expr (from ADDR() or from a
             * variable holding one), so byte-swapping it here read the counted string at
             * base+0xffffffffca622008 and crashed the self-host's warning printer. */
            xg_gen_expr(&e->args[0]);
            xg_emit("       movl %%eax, %%esi\n");
            xg_addr_of_label(xg_extra[idx].label);
            xg_emit("       movl %%eax, %%edi\n");
            xg_emit("       movl $64, %%edx\n");
            xg_emit("       call IMPFROMCNT\n");
            xg_addr_of_label(xg_extra[idx].label);
            return;
        }
        xdecl_t *sa = xg_find(e->name);
        if (sa && sa->strarr >= 0 && e->nargs == 1 && !e->field[0]) {
            /* an element of a string-literal array: the table holds descriptor addresses */
            xg_gen_expr(&e->args[0]);
            if (sa->lo1) xg_emit("       subl $%ld, %%eax\n", sa->lo1);
            xg_emit("       imull $4, %%eax\n       movslq %%eax, %%rax\n");
            xg_emit("       leaq %s(%%rip), %%rcx\n", sa->label);
            xg_emit("       leaq .Limp80_base(%%rip), %%rdx\n       subq %%rdx, %%rcx\n");
            xg_emit("       addq %%rcx, %%rax\n");
            xg_emit("       movl %%eax, %%r11d\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
            xg_emit("       movl (%%r11), %%eax\n       bswap %%eax\n");
            return;
        }
    }
    xg_error(line, "unsupported string expression on x86 (kind %d, '%s')", (int)e->kind, e->name);
    xg_emit("       xorl %%eax, %%eax\n");
}

/* Destination descriptor address of a string store target, in %eax. */
static void xg_gen_str_dest(const char *name, int line, int *cap) {
    xdecl_t *d = xg_find(name);
    xfield_t f;
    *cap = 255;
    if (d && d->kind == XK_PTR && d->byref && d->strname) {
        /* the capacity is the caller's: IMPSTRCAP is set at the call site */
        *cap = 0;
        xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", d->label);
        return;
    }
    if (d && d->kind == XK_STRING) {
        *cap = d->cap;
        if (d->byref) {
            xg_emit("       movl %s(%%rip), %%eax\n", d->label);
            xg_emit("       bswap %%eax\n");
        } else {
            xg_addr_of_label(d->label);
        }
        return;
    }
    if (xg_field_path(name, &f, 1) && f.kind == XK_STRING) {
        *cap = f.cap > 0 ? f.cap : 255;
        return;
    }
    xg_error(line, "'%s' is not a string variable", name);
    xg_emit("       xorl %%eax, %%eax\n");
}

static int xg_field_elem_addr(const char *name, expr_t *idx, const char *field, xfield_t *out, int line);

/* A field address for a record-array element: name(i)_field[(j)], in %eax. */
static int xg_elem_field_addr(const char *name, expr_t *idx, expr_t *idx2, const char *field, expr_t *fidx, xfield_t *out, int line) {
    xdecl_t *d = xg_find(name);
    int byname = d && d->kind == XK_ARRADDR && d->fmt >= 0 && d->recsize > 0;
    if (!d && idx && !idx2 && xg_field_elem_addr(name, idx, field, out, line)) return 1;
    if (!d || (d->kind != XK_RECORD && !byname)) {
        xg_error(line, "'%s' is not a record array", name);
        return 0;
    }
    if (byname && idx2) {
        xg_error(line, "'%s' is an array by name: two subscripts are not supported", name);
        return 0;
    }
    const rfield_t *fd = xg_rfield(d->fmt, field);
    if (!fd) { xg_error(line, "field '%s' is not in the format", field); return 0; }
    if (idx2) {
        /* a 2-D element: the same offset helper the array paths use, with the record's size
         * as the element size and dim 0's extent as the stride */
        xg_elem_offset(d, idx, idx2, line);
        xg_emit("       leaq %s(%%rip), %%rcx\n", d->label);
        xg_emit("       leaq .Limp80_base(%%rip), %%rdx\n");
        xg_emit("       subq %%rdx, %%rcx\n");
        xg_emit("       addq %%rcx, %%rax\n");
        xg_emit("       addl $%ld, %%eax\n", fd->offset);
        goto have_addr;
    }
    xg_gen_expr(idx);
    if (d->lo1) xg_emit("       subl $%ld, %%eax\n", d->lo1);
    if (!byname && d->count >= RECORD_DYN_CAP) {
        /* A runtime-bounded record array has only RECORD_DYN_CAP elements reserved, so an
         * index past that is a fault: halt before the access instead of running off the
         * end of the block (the 2900 emitter checks the same bound).  A negative index is
         * unsigned-huge here, so it halts too. */
        char ok[64];
        snprintf(ok, sizeof ok, ".Lcap%d", codelabel_counter++);
        xg_emit("       cmpl $%d, %%eax\n", d->count);
        xg_emit("       jb %s\n", ok);
        xg_emit("       movl $60, %%eax\n       xorl %%edi, %%edi\n       syscall\n");
        xg_emit("%s:\n", ok);
    }
    if (d->recsize != 1) xg_emit("       imull $%d, %%eax\n", d->recsize);
    xg_emit("       movslq %%eax, %%rax\n");
    if (byname) {
        xg_emit("       movl %s(%%rip), %%ecx\n       bswap %%ecx\n", d->label);
        xg_emit("       movslq %%ecx, %%rcx\n       addq %%rcx, %%rax\n");
    } else {
        xg_emit("       leaq %s(%%rip), %%rcx\n", d->label);
        xg_emit("       leaq .Limp80_base(%%rip), %%rdx\n");
        xg_emit("       subq %%rdx, %%rcx\n");
        xg_emit("       addq %%rcx, %%rax\n");
    }
    xg_emit("       addl $%ld, %%eax\n", fd->offset);
    if (fidx) {
        int esz = fd->size / (fd->count > 0 ? (int)fd->count : 1);
        if (esz <= 0) esz = 4;
        xg_emit("       pushq %%rax\n");
        xg_gen_expr(fidx);
        if (fd->lo) xg_emit("       subl $%ld, %%eax\n", fd->lo);
        if (esz != 1) xg_emit("       imull $%d, %%eax\n", esz);
        xg_emit("       movl %%eax, %%ecx\n");
        xg_emit("       popq %%rax\n");
        xg_emit("       addl %%ecx, %%eax\n");
    }
have_addr:
    memset(out, 0, sizeof *out);
    out->kind = xg_rfield_kind(fd);
    out->size = (int)fd->size;
    out->fmt = fd->rfmt;
    out->byname = fd->ptr && fd->rfmt < 0;
    if (fd->str) {
        out->kind = XK_STRING;
        out->cap = (int)fd->size - 4;
    } else if (fidx && fd->count > 0) {
        int esz = (int)fd->size / (int)fd->count;
        out->size = esz;
        out->kind = esz == 8 ? XK_LONG : esz == 2 ? XK_HALF : esz == 1 ? XK_BYTE : XK_WORD;
    }
    return 1;
}

/* A record-array field of a record, addressed through a subscript: COM_CDR(I), where COM is a
 * record at a fixed address and CDR is declared %RECORD(CDRF)%ARRAY CDR(1:2).  Leaves the
 * element's address in %eax; with FIELD it also adds that field's offset. */
static int xg_field_elem_addr(const char *name, expr_t *idx, const char *field, xfield_t *out, int line) {
    xfield_t bf;
    if (!xg_field_path(name, &bf, 1) || bf.kind != XK_RECORD || bf.count < 2) return 0;
    const rfield_t *fd = field ? xg_rfield(bf.fmt, field) : NULL;
    if (field && !fd) return 0;
    int esz = bf.elem > 0 ? bf.elem : 4;
    xg_emit("       pushq %%rax\n");
    xg_gen_expr(idx);
    if (bf.lo) xg_emit("       subl $%ld, %%eax\n", bf.lo);
    if (esz != 1) xg_emit("       imull $%d, %%eax\n", esz);
    xg_emit("       movl %%eax, %%ecx\n       popq %%rax\n       addl %%ecx, %%eax\n");
    memset(out, 0, sizeof *out);
    if (!field) {
        out->kind = XK_RECORD;
        out->fmt = bf.fmt;
        out->size = esz;
        out->elem = esz;
        out->count = 1;
        return 1;
    }
    out->kind = xg_rfield_kind(fd);
    out->size = (int)fd->size;
    out->fmt = fd->rfmt;
    out->count = (int)fd->count;
    out->lo = fd->lo;
    out->elem = fd->count > 0 ? (int)(fd->size / fd->count) : (int)fd->size;
    out->byname = fd->ptr && fd->rfmt < 0;
    if (fd->str) { out->kind = XK_STRING; out->cap = (int)fd->size - 4; }
    xg_emit("       addl $%ld, %%eax\n", fd->offset);
    return 1;
}

/* Address of a record-array element (whole record), in %eax. */
static int xg_rec_elem_addr(expr_t *e, int line) {
    xdecl_t *d = xg_find(e->name);
    int byname = d && d->kind == XK_ARRADDR && d->fmt >= 0 && d->recsize > 0;
    if (!d && e->nargs == 1 && xg_field_elem_addr(e->name, &e->args[0], NULL, &(xfield_t){0}, line))
        return 1;
    if (!d || (d->kind != XK_RECORD && !byname) || (e->nargs != 1 && e->nargs != 2)) {
        xg_error(line, "'%s' is not a record array", e->name);
        return 0;
    }
    if (e->nargs == 2) {
        /* a 2-D element: the offset helper's element size is the record's size and its
         * stride dim 0's extent, as for a static 2-D array */
        xg_elem_offset(d, &e->args[0], &e->args[1], line);
        xg_emit("       leaq %s(%%rip), %%rcx\n", d->label);
        xg_emit("       leaq .Limp80_base(%%rip), %%rdx\n");
        xg_emit("       subq %%rdx, %%rcx\n");
        xg_emit("       addq %%rcx, %%rax\n");
        return 1;
    }
    xg_gen_expr(&e->args[0]);
    if (d->lo1) xg_emit("       subl $%ld, %%eax\n", d->lo1);
    if (!byname && d->count >= RECORD_DYN_CAP) {
        /* the same reserved-capacity guard as a field access of that element */
        char ok[64];
        snprintf(ok, sizeof ok, ".Lcap%d", codelabel_counter++);
        xg_emit("       cmpl $%d, %%eax\n", d->count);
        xg_emit("       jb %s\n", ok);
        xg_emit("       movl $60, %%eax\n       xorl %%edi, %%edi\n       syscall\n");
        xg_emit("%s:\n", ok);
    }
    if (d->recsize != 1) xg_emit("       imull $%d, %%eax\n", d->recsize);
    xg_emit("       movslq %%eax, %%rax\n");
    if (byname) {
        xg_emit("       movl %s(%%rip), %%ecx\n       bswap %%ecx\n", d->label);
        xg_emit("       movslq %%ecx, %%rcx\n       addq %%rcx, %%rax\n");
    } else {
        xg_emit("       leaq %s(%%rip), %%rcx\n", d->label);
        xg_emit("       leaq .Limp80_base(%%rip), %%rdx\n");
        xg_emit("       subq %%rdx, %%rcx\n");
        xg_emit("       addq %%rcx, %%rax\n");
    }
    return 1;
}

/* Address held by RECORD(expr), an element, or a record name/field: in %eax. */
static int xg_gen_recaddr(expr_t *e, int line) {
    if (!e) return 0;
    if (e->kind == EX_CALL && strcasecmp(e->name, "RECORD") == 0 && e->nargs == 1) {
        /* RECORD(x) is a record address: RECORD(0) is the null address, RECORD(v) is the
         * address v holds, and a record name or element is its own address. */
        expr_t *a = &e->args[0];
        if (a->kind == EX_INTEGER) { xg_imm(a->ival); return 1; }
        if (a->kind == EX_NAME) {
            xdecl_t *ad = xg_find(a->name);
            if (ad && ad->kind == XK_RECORD && ad->count == 1) {
                xg_addr_of_label(ad->label);
                return 1;
            }
        }
        if (a->kind == EX_CALL && !a->field[0]) {
            xdecl_t *rd = xg_find(a->name);
            if (rd && rd->kind == XK_RECORD) return xg_rec_elem_addr(a, line);
        }
        xg_gen_expr(a);
        return 1;
    }
    if (e->kind == EX_CALL && e->field[0]) {
        /* C(1)_P: an inline record field of a record-array element.  Only a record or a
         * record-name field stands for an address here; a scalar field has to go as its
         * value, or WRITE(C(I)_S1,n) printed the field's address (56) instead of what the
         * cell holds (11). */
        xfield_t f;
        if (!xg_elem_field_addr(e->name, &e->args[0], e->nargs == 2 ? &e->args[1] : NULL,
                                e->field, e->fidx, &f, line))
            return 0;
        return f.kind == XK_RECORD || f.kind == XK_PTR;
    }
    if (e->kind == EX_CALL && e->nargs >= 1 && !e->field[0]) {
        xdecl_t *d = xg_find(e->name);
        if (d && (d->kind == XK_RECORD || (d->kind == XK_ARRADDR && d->fmt >= 0)))
            return xg_rec_elem_addr(e, line);
    }
    if (e->kind == EX_NAME) {
        xdecl_t *d = xg_find(e->name);
        if (d && d->kind == XK_PTR) {
            if (d->fmt < 0 && d->byref && !d->strname) {
                /* A by-name integer parameter holds the address of its variable, but where a
                 * value is wanted it stands for that variable: WRITE(B,n) printed the
                 * address word (4) instead of the value (2008).  Read through it here, as an
                 * arithmetic expression already does. */
                xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", d->label);
                xg_emit("       movl %%eax, %%r11d\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
                xg_load_at(4);
                return 1;
            }
            xg_emit("       movl %s(%%rip), %%eax\n", d->label);
            xg_emit("       bswap %%eax\n");
            return 1;
        }
        if (d && d->kind == XK_RECORD && d->count == 1) {
            xg_addr_of_label(d->label);
            return 1;
        }
        xfield_t f;
        if (xg_field_path(e->name, &f, 1)) {
            if (f.kind == XK_PTR) {
                /* the field holds the address: read it */
                xg_emit("       movl %%eax, %%r11d\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
                xg_load_at(4);
            }
            /* a scalar field is passed as its value, not as its address */
            if (f.kind != XK_RECORD && f.kind != XK_PTR) return 0;
            return 1;
        }
    }
    return 0;
}

static int xg_gen_arg_addr(expr_t *e, int line) {
    if (!e) return 0;
    if (e->kind == EX_NAME) {
        xdecl_t *d = xg_find(e->name);
        if (d) {
            if (d->kind == XK_PTR || d->kind == XK_ARRADDR || d->baseptr) {
                /* forward the address this name already stands for: a record name, an
                 * array name or a by-name parameter all hold one */
                xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", d->label);
                return 1;
            }
            xg_addr_of_label(d->label);
            return 1;
        }
        xfield_t f;
        if (xg_field_path(e->name, &f, 1)) {
            /* a %RECORD(F)%NAME field stands for the record address it holds; an inline
             * record or a by-name field is at the field's own address */
            if (f.kind == XK_PTR && !f.byname) {
                xg_emit("       movl %%eax, %%r11d\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
                xg_load_at(4);
            }
            return 1;
        }
        return 0;
    }
    if (e->kind == EX_CALL) {
        if (strcasecmp(e->name, "RECORD") == 0 && e->nargs == 1)
            return xg_gen_recaddr(e, line);
        if (e->field[0]) {
            xfield_t f;
            if (e->nargs == 1)
                return xg_elem_field_addr(e->name, &e->args[0], NULL, e->field, e->fidx, &f, line);
            if (e->nargs == 2) {
                expr_t *both = e->args;
                /* a two-subscript record name in an argument: address the element */
                return xg_elem_field_addr(e->name, &both[0], &both[1], e->field, e->fidx, &f, line);
            }
            return 0;
        }
        xdecl_t *d = xg_find(e->name);
        if (d && d->kind == XK_RECORD) return xg_rec_elem_addr(e, line);
        if (d && d->kind == XK_ARRADDR && e->nargs == (d->heap && d->heap2d ? 2 : 1)) {
            xg_heap_off(d, &e->args[0], (d->heap && d->heap2d) ? &e->args[1] : NULL);
            xg_emit("       movl %%eax, %%ecx\n");
            xg_heap_base(d);
            xg_emit("       addl %%ecx, %%eax\n");
            return 1;
        }
        if (d && (d->ndims > 0 || d->count > 1) && e->nargs >= 1) {
            if (e->nargs == 2) xg_elem_offset(d, &e->args[0], &e->args[1], line);
            else xg_elem_offset(d, &e->args[0], NULL, line);
            xg_emit("       leaq %s(%%rip), %%rcx\n", d->label);
            xg_emit("       leaq .Limp80_base(%%rip), %%rdx\n       subq %%rdx, %%rcx\n");
            xg_emit("       addq %%rcx, %%rax\n");
            return 1;
        }
        return 0;
    }
    return 0;
}

/* True for a value held as a 64-bit %LONGINTEGER: a long cell or element, a
 * %LONGINTEGERFN call, or a shift whose count leaves the 32-bit range. */
static int xg_is_long_expr(expr_t *e) {
    if (!e) return 0;
    /* a constant that does not fit a 32-bit word is a 64-bit value */
    if (e->kind == EX_INTEGER) return e->ival < -2147483648L || e->ival > 2147483647L;
    if (e->kind == EX_NAME) {
        xdecl_t *d = xg_find(e->name);
        if (d) return d->kind == XK_LONG && d->size == 8;
        xfield_t f;
        return xg_field_path(e->name, &f, 0) && f.kind == XK_LONG && f.size == 8;
    }
    if (e->kind == EX_CALL) {
        if (e->field[0]) return 0;
        if (strcasecmp(e->name, "LENGTHENI") == 0) return 1;
        stmt_t *r = xg_routine_def(e->name);
        if (r) return strcmp(r->type, "%LONGINTEGERFN") == 0 ||
                    strcmp(r->type, "%EXTERNALLONGINTEGERFN") == 0;
        xdecl_t *d = xg_find(e->name);
        return d && d->kind == XK_LONG && e->nargs >= 1;
    }
    if (e->kind == EX_BINOP) {
        if (xg_is_long_expr(e->left) || xg_is_long_expr(e->right)) return 1;
        if (strcmp(e->op, "<<") == 0 || strcmp(e->op, ">>") == 0)
            return e->right->kind == EX_INTEGER && e->right->ival > 31 && e->right->ival < 64;
        return 0;
    }
    return 0;
}

/* ---- expressions ------------------------------------------------------ */

static void xg_elem_offset(const xdecl_t *d, expr_t *idx, expr_t *idx2, int line) {
    int elem = d->elem;
    if (idx2) {
        xg_gen_expr(idx);
        if (d->lo1) xg_emit("       subl $%ld, %%eax\n", d->lo1);
        if (elem != 1) xg_emit("       imull $%d, %%eax\n", elem);
        xg_emit("       pushq %%rax\n");
        xg_gen_expr(idx2);
        if (d->lo2) xg_emit("       subl $%ld, %%eax\n", d->lo2);
        xg_emit("       imull $%ld, %%eax\n", d->stride * elem);
        xg_emit("       movl %%eax, %%ecx\n");
        xg_emit("       popq %%rax\n");
        xg_emit("       addl %%ecx, %%eax\n");
    } else {
        xg_gen_expr(idx);
        if (d->lo1) xg_emit("       subl $%ld, %%eax\n", d->lo1);
        if (elem != 1) xg_emit("       imull $%d, %%eax\n", elem);
    }
    xg_emit("       movslq %%eax, %%rax\n");
    (void)line;
}

/* Byte offset of element (i1[, i2]) of a heap array: ((i1-lo1) * stride + (i2-lo2)) * elem.
 * A 2-D array's stride is the cell at +8, since it is only known when the block is taken. */
static void xg_heap_off(const xdecl_t *d, expr_t *i1, expr_t *i2) {
    xg_gen_expr(i1);
    if (d->lo1) xg_emit("       subl $%ld, %%eax\n", d->lo1);
    if (i2) {
        xg_emit("       imull %s+8(%%rip), %%eax\n", d->label);
        xg_emit("       pushq %%rax\n");
        xg_gen_expr(i2);
        if (d->lo2) xg_emit("       subl $%ld, %%eax\n", d->lo2);
        if (d->elem != 1) xg_emit("       imull $%d, %%eax\n", d->elem);
        xg_emit("       movl %%eax, %%ecx\n       popq %%rax\n       addl %%ecx, %%eax\n");
    } else if (d->elem != 1) {
        xg_emit("       imull $%d, %%eax\n", d->elem);
    }
}

/* Load an array-name cell's base address into %eax.  %FREE clears a heap array's cell, so an
 * access through a freed block halts here instead of reading whatever the block holds now. */
static void xg_heap_base(const xdecl_t *d) {
    xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", d->label);
    if (!d->heap) return;   /* a plain array name may legitimately be unbound */
    char ok[32];
    snprintf(ok, sizeof ok, ".Lhb%d", codelabel_counter++);
    xg_emit("       testl %%eax, %%eax\n       jne %s\n", ok);
    xg_emit("       movl $60, %%eax\n       xorl %%edi, %%edi\n       syscall\n");
    xg_emit("%s:\n", ok);
}

static void xg_elem_load(const xdecl_t *d) {
    xg_emit("       leaq %s(%%rip), %%r11\n", d->label);
    if (d->kind == XK_LONG) {
        xg_emit("       movl (%%r11,%%rax), %%edx\n       bswap %%edx\n");
        xg_emit("       movl 4(%%r11,%%rax), %%ecx\n       bswap %%ecx\n");
        xg_emit("       shlq $32, %%rdx\n       movl %%ecx, %%eax\n       orq %%rdx, %%rax\n");
    } else if (d->kind == XK_HALF) {
        xg_emit("       movzwl (%%r11,%%rax), %%eax\n       rolw $8, %%ax\n");
    } else if (d->kind == XK_BYTE) {
        xg_emit("       movzbl (%%r11,%%rax), %%eax\n");
    } else {
        xg_emit("       movl (%%r11,%%rax), %%eax\n       bswap %%eax\n");
    }
}

static void xg_elem_store(const xdecl_t *d) {
    xg_emit("       leaq %s(%%rip), %%r11\n", d->label);
    if (d->kind == XK_LONG) {
        xg_emit("       movq %%rdx, %%rcx\n       shrq $32, %%rcx\n       bswap %%ecx\n");
        xg_emit("       movl %%ecx, (%%r11,%%rax)\n");
        xg_emit("       bswap %%edx\n       movl %%edx, 4(%%r11,%%rax)\n");
    } else if (d->kind == XK_HALF) {
        xg_emit("       rolw $8, %%dx\n       movw %%dx, (%%r11,%%rax)\n");
    } else if (d->kind == XK_BYTE) {
        xg_emit("       movb %%dl, (%%r11,%%rax)\n");
    } else {
        xg_emit("       bswap %%edx\n       movl %%edx, (%%r11,%%rax)\n");
    }
}

/* The length of the string at the base-relative address in %eax, in %eax. */
static void xg_strlen_at(void) {
    xg_emit("       movl %%eax, %%r11d\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
    xg_emit("       addq %%rcx, %%r11\n");
    xg_emit("       movl (%%r11), %%eax\n");
    xg_emit("       bswap %%eax\n");
    xg_emit("       shrl $8, %%eax\n");
    xg_emit("       andl $0xFF, %%eax\n");
}

/* ---- real numbers ------------------------------------------------------ */
/* A %LONGREAL cell holds an IEEE-754 double, little-endian at its label.  An expression is
 * real when it is a real literal, a real variable or parameter, arithmetic on one, or the
 * MOD built-in; anything else is an integer, and a real used where an integer is expected
 * is truncated toward zero, the conversion INTEGER() makes. */
static void xg_gen_real(expr_t *e);

static int xg_is_real_expr(expr_t *e) {
    if (!e) return 0;
    switch (e->kind) {
    case EX_INTEGER: return e->isreal;
    case EX_NAME: {
        xdecl_t *d = xg_find(e->name);
        double rv;
        if (d) return d->real;
        return const_real_value(e->name, &rv);
    }
    case EX_BINOP: {
        const char *op = e->op;
        if (strcmp(op, "+") == 0 || strcmp(op, "-") == 0 || strcmp(op, "*") == 0 ||
            strcmp(op, "/") == 0 || strcmp(op, "**") == 0 || strcmp(op, "****") == 0)
            return xg_is_real_expr(e->left) || xg_is_real_expr(e->right);
        return 0;
    }
    case EX_CALL:
        /* %LONGREALFN MOD(%LONGREAL X): the fractional part */
        return !e->field[0] && !xg_find(e->name) && e->nargs == 1 && xg_same_name(e->name, "MOD");
    default: return 0;
    }
}

static void xg_real_const(double v) {
    union { double d; unsigned long u; } c;
    c.d = v;
    xg_emit("       movabsq $0x%lx, %%rax\n       movq %%rax, %%xmm0\n", c.u);
}

/* A real value in %xmm0. */
static void xg_gen_real(expr_t *e) {
    if (!e) { xg_emit("       pxor %%xmm0, %%xmm0\n"); return; }
    if (e->kind == EX_INTEGER) {
        if (e->isreal) { xg_real_const(e->dval); return; }
        xg_imm(e->ival);
        xg_emit("       cvtsi2sdl %%eax, %%xmm0\n");
        return;
    }
    if (e->kind == EX_NAME) {
        xdecl_t *d = xg_find(e->name);
        double rv;
        if (d && d->real) {
            xg_emit("       movsd %s(%%rip), %%xmm0\n", d->label);
            return;
        }
        if (!d && const_real_value(e->name, &rv)) { xg_real_const(rv); return; }
    }
    if (e->kind == EX_BINOP) {
        const char *op = e->op;
        if (strcmp(op, "**") == 0 || strcmp(op, "****") == 0) {
            /* square and multiply with an integer exponent; zero or negative leaves 1, as the
             * integer form does.  The base and the running product stay in %xmm1/%xmm0. */
            char pw[32];
            snprintf(pw, sizeof pw, ".Lrpw%d", codelabel_counter++);
            xg_gen_real(e->left);
            xg_emit("       movapd %%xmm0, %%xmm1\n");
            xg_gen_expr(e->right);
            xg_emit("       movl %%eax, %%ecx\n");
            xg_emit("       movabsq $0x3FF0000000000000, %%rax\n       movq %%rax, %%xmm0\n");
            xg_emit("%s_loop:\n       cmpl $0, %%ecx\n       jle %s_done\n", pw, pw);
            xg_emit("       testl $1, %%ecx\n       je %s_skip\n", pw);
            xg_emit("       mulsd %%xmm1, %%xmm0\n");
            xg_emit("%s_skip:\n       mulsd %%xmm1, %%xmm1\n       sarl $1, %%ecx\n", pw);
            xg_emit("       jmp %s_loop\n%s_done:\n", pw, pw);
            return;
        }
        if (strcmp(op, "+") == 0 || strcmp(op, "-") == 0 ||
            strcmp(op, "*") == 0 || strcmp(op, "/") == 0) {
            xg_gen_real(e->left);
            xg_emit("       movq %%xmm0, %%rax\n       pushq %%rax\n");
            xg_gen_real(e->right);
            xg_emit("       movq %%xmm0, %%rdx\n       popq %%rax\n       movq %%rax, %%xmm1\n");
            if (strcmp(op, "+") == 0) xg_emit("       addsd %%xmm0, %%xmm1\n");
            else if (strcmp(op, "-") == 0) xg_emit("       subsd %%xmm0, %%xmm1\n");
            else if (strcmp(op, "*") == 0) xg_emit("       mulsd %%xmm0, %%xmm1\n");
            else xg_emit("       divsd %%xmm0, %%xmm1\n");
            xg_emit("       movapd %%xmm1, %%xmm0\n");
            return;
        }
    }
    if (e->kind == EX_CALL && xg_is_real_expr(e)) {
        /* MOD(X) = X - trunc(X) */
        xg_gen_real(&e->args[0]);
        xg_emit("       movapd %%xmm0, %%xmm1\n");
        xg_emit("       cvttsd2sil %%xmm0, %%eax\n");
        xg_emit("       cvtsi2sdl %%eax, %%xmm0\n");
        xg_emit("       subsd %%xmm0, %%xmm1\n       movapd %%xmm1, %%xmm0\n");
        return;
    }
    /* anything else: its integer value converted to a double */
    xg_gen_expr(e);
    xg_emit("       cvtsi2sdl %%eax, %%xmm0\n");
}

static void xg_gen_expr(expr_t *e) {
    /* CPUTIME is a zero-argument system function and is usually written without
     * parentheses (%LONGREALFNSPEC CPUTIME), so it arrives as a plain name. */
    if ((e->kind == EX_NAME || (e->kind == EX_CALL && e->nargs == 0)) &&
        strcasecmp(e->name, "CPUTIME") == 0) {
        xg_emit("       call CPUTIME\n");
        return;
    }
    if (!e) { xg_emit("       xorl %%eax, %%eax\n"); return; }
    if (xg_is_real_expr(e)) {
        /* an integer context takes the truncated value */
        xg_gen_real(e);
        xg_emit("       cvttsd2sil %%xmm0, %%eax\n");
        return;
    }
    switch (e->kind) {
    case EX_INTEGER:
        if (e->isstr) { xg_error(cur_line, "a string where a number is expected"); xg_emit("       xorl %%eax, %%eax\n"); }
        else xg_imm(e->ival);
        break;
    case EX_NAME: {
        long cv = 0;
        xdecl_t *d = xg_find(e->name);
        /* A declared cell wins over a constant of the same spelling: a routine-local
         * %INTEGER SS hides a module %CONSTINTEGER SS (const_shadow), because the
         * declaration is the nearer name.  A %CONSTINTEGER never has a cell, so an
         * undeclared name still folds to its value. */
        if (!d && const_int_value(e->name, &cv)) { xg_imm(cv); break; }
        /* The constant integer NL is predefined: the newline code, ISO 10 (manual ch2).
         * imp8004's source reader ends a line with `%UNTIL K=NL` and maps the raw byte
         * through its own ITOI table, which keeps 10 as NL and blanks 21 (EBCDIC NEL) to a
         * space; so NL stays 10 even for an EBCDIC program, whose text still ends lines
         * with 0x0A.  Only character literals follow --ebcdic. */
        if (!d && strcasecmp(e->name, "NL") == 0) { xg_imm(10); break; }
        if (d) {
            if (d->kind == XK_STRING) { xg_error(cur_line, "string '%s' in an arithmetic expression", e->name); xg_emit("       xorl %%eax, %%eax\n"); break; }
            if (d->kind == XK_RECORD) { xg_error(cur_line, "record '%s' in an arithmetic expression", e->name); xg_emit("       xorl %%eax, %%eax\n"); break; }
            if (d->kind == XK_PTR) {
                /* a record pointer used as a value is its address; an %INTEGERNAME
                 * parameter is a by-name variable, so its cell holds an address to
                 * read the value through */
                xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", d->label);
                if (d->fmt < 0 && d->byref && !d->strname) {
                    xg_emit("       movslq %%eax, %%rax\n");
                    xg_emit("       leaq .Limp80_base(%%rip), %%r11\n       addq %%r11, %%rax\n");
                    if (d->size == 8) {
                        /* two 2900-order words at the address in %rax */
                        xg_emit("       movq %%rax, %%r11\n");
                        xg_emit("       movl (%%r11), %%edx\n       bswap %%edx\n");
                        xg_emit("       movl 4(%%r11), %%eax\n       bswap %%eax\n");
                        xg_emit("       shlq $32, %%rdx\n       orq %%rdx, %%rax\n");
                    } else xg_emit("       movl (%%rax), %%eax\n       bswap %%eax\n");
                }
                break;
            }
            if (d->kind == XK_ARRADDR) {
                xg_error(cur_line, "array name '%s' in an arithmetic expression", e->name);
                xg_emit("       xorl %%eax, %%eax\n");
                break;
            }
            xg_load(d->label, d->size);
            break;
        }
        xfield_t f;
        if (xg_field_path(e->name, &f, 1)) {
            if (f.kind == XK_STRING) { xg_error(cur_line, "string field '%s' in an arithmetic expression", e->name); xg_emit("       xorl %%eax, %%eax\n"); break; }
            if (f.byname) {
                /* %INTEGERNAME: the word holds the address of the value */
                xg_emit("       movl %%eax, %%r11d\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
                xg_emit("       addq %%rcx, %%r11\n");
                xg_load_at(4);
                break;
            }
            if (f.kind == XK_PTR && !f.byname) {
                /* a %RECORD(F)%NAME field read as a value is the address it holds */
                xg_emit("       movl %%eax, %%r11d\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
                xg_load_at(4);
                break;
            }
            if (f.kind == XK_PTR || f.kind == XK_RECORD) {
                /* a name field is the address itself here; a record is not a value */
                if (f.kind == XK_RECORD) xg_emit("       xorl %%eax, %%eax\n");
                break;
            }
            xg_emit("       movl %%eax, %%r11d\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
            xg_emit("       addq %%rcx, %%r11\n");
            xg_load_at(f.size);
            break;
        }
        if (is_known(e->name) || xg_is_extern_name(e->name)) {
            /* An %EXTRINSIC variable (RUNQ1, SEMATIME) or a %...SPEC external is defined in
             * another chapter, so this unit has no storage for it: a read stands in as zero
             * rather than failing the compile.  A linked program needs the owning module. */
            xg_emit("       xorl %%eax, %%eax\n");
            break;
        }
        xg_error(cur_line, "'%s' is not declared", e->name);
        xg_emit("       xorl %%eax, %%eax\n");
        break;
    }
    case EX_BINOP: {
        const char *op = e->op;
        if (strcmp(op, "=") == 0 || strcmp(op, "==") == 0 || strcmp(op, "\\=") == 0 ||
            strcmp(op, "\\==") == 0 || strcmp(op, "#") == 0 || strcmp(op, "<>") == 0) {
            if (xg_is_string_expr(e->left) || xg_is_string_expr(e->right)) {
                int ic = strcmp(op, "\\==") == 0;
                int neg = strcmp(op, "\\=") == 0 || strcmp(op, "\\==") == 0 || strcmp(op, "#") == 0 || strcmp(op, "<>") == 0;
                xg_gen_str(e->left, cur_line);
                xg_emit("       pushq %%rax\n");
                xg_gen_str(e->right, cur_line);
                xg_emit("       movl %%eax, %%esi\n");
                xg_emit("       popq %%rdi\n");
                xg_strcmp_regs("%edi", "%esi", ic);
                xg_emit("       testl %%eax, %%eax\n");
                xg_emit("       sete %%al\n");
                if (neg) xg_emit("       xorb $1, %%al\n");
                xg_emit("       movzbl %%al, %%eax\n");
                break;
            }
        }
        if ((strcmp(op, "<") == 0 || strcmp(op, "<=") == 0 || strcmp(op, ">") == 0 ||
             strcmp(op, ">=") == 0) &&
            (xg_is_string_expr(e->left) || xg_is_string_expr(e->right))) {
            /* Strings order by their characters, a shorter one first when it is a prefix of
             * the other: %IF STRING(ADDR(COM_SUPVSN))<CHOPID is true for supervisor id 22A. */
            const char *cc = strcmp(op, "<") == 0 ? "l" : strcmp(op, "<=") == 0 ? "le" :
                             strcmp(op, ">") == 0 ? "g" : "ge";
            xg_gen_str(e->left, cur_line);
            xg_emit("       pushq %%rax\n");
            xg_gen_str(e->right, cur_line);
            xg_emit("       movl %%eax, %%esi\n");
            xg_emit("       popq %%rdi\n");
            xg_emit("       call IMPSCMPO\n");
            xg_emit("       cmpl $0, %%eax\n");
            xg_emit("       set%s %%al\n", cc);
            xg_emit("       movzbl %%al, %%eax\n");
            break;
        }
        if ((strcmp(op, "<") == 0 || strcmp(op, "<=") == 0 || strcmp(op, ">") == 0 ||
             strcmp(op, ">=") == 0) &&
            (xg_is_real_expr(e->left) || xg_is_real_expr(e->right))) {
            /* Doubles order through comisd: after `comisd right, left` the unsigned-below
             * pair holds left<right, so setb/setbe/seta/setae read as <, <=, >, >=. */
            const char *cc = strcmp(op, "<") == 0 ? "b" : strcmp(op, "<=") == 0 ? "be" :
                             strcmp(op, ">") == 0 ? "a" : "ae";
            xg_gen_real(e->left);
            xg_emit("       movq %%xmm0, %%rax\n       pushq %%rax\n");
            xg_gen_real(e->right);
            xg_emit("       movq %%xmm0, %%rdx\n       popq %%rax\n       movq %%rax, %%xmm1\n");
            xg_emit("       comisd %%xmm0, %%xmm1\n");
            xg_emit("       set%s %%al\n       movzbl %%al, %%eax\n", cc);
            break;
        }
        if (strcmp(op, ".") == 0) {
            /* `.` outside a string context is IMP80's rotate (the 2900 emitter's ROT): the
             * count is taken modulo the width, as `roll %cl` does.  A concatenation never
             * reaches here, since the string paths take it first. */
            int lng = xg_is_long_expr(e);
            xg_gen_expr(e->left);
            xg_emit("       pushq %%rax\n");
            xg_gen_expr(e->right);
            xg_emit("       movl %%eax, %%ecx\n       popq %%rax\n");
            xg_emit(lng ? "       rolq %%cl, %%rax\n" : "       roll %%cl, %%eax\n");
            break;
        }
        if (strcmp(op, "%NOT") == 0) {
            xg_gen_expr(e->left);
            xg_emit("       cmpl $0, %%eax\n       sete %%al\n       movzbl %%al, %%eax\n");
            break;
        }
        /* the node itself decides: a shift count past 31 makes the result 64-bit
         * even when both operands are 32-bit words */
        int lng = xg_is_long_expr(e);
        /* A comparison involving a LONGINTEGER runs in 64 bits, so its 32-bit side must be
         * widened with its sign.  Zero-extended, -1 read as 4294967295: (%IF VAL=VAL1) in
         * imp8004's constant folder never fired for a negative value, which is why an
         * initialiser of -1 was rejected. */
        int lcmp = lng && (strcmp(op, "=") == 0 || strcmp(op, "==") == 0 ||
                           strcmp(op, "\\=") == 0 || strcmp(op, "\\==") == 0 ||
                           strcmp(op, "#") == 0 || strcmp(op, "<>") == 0 ||
                           strcmp(op, "<") == 0 || strcmp(op, ">") == 0 ||
                           strcmp(op, "<=") == 0 || strcmp(op, ">=") == 0);
        xg_gen_expr(e->left);
        if (lcmp && !xg_is_long_expr(e->left)) xg_emit("       cltq\n");
        xg_emit("       pushq %%rax\n");
        xg_gen_expr(e->right);
        if (lcmp && !xg_is_long_expr(e->right)) xg_emit("       cltq\n");
        if (lng) {
            /* 64-bit: the right operand in %rcx, the left popped into %rax */
            xg_emit("       movq %%rax, %%rcx\n       popq %%rax\n");
            if (strcmp(op, "+") == 0) xg_emit("       addq %%rcx, %%rax\n");
            else if (strcmp(op, "-") == 0) xg_emit("       subq %%rcx, %%rax\n");
            else if (strcmp(op, "*") == 0) xg_emit("       imulq %%rcx, %%rax\n");
            else if (strcmp(op, "/") == 0 || strcmp(op, "//") == 0)
                xg_emit("       testq %%rcx, %%rcx\n       je .Ldivzero\n       cqto\n       idivq %%rcx\n");
            else if (strcmp(op, "&") == 0) xg_emit("       andq %%rcx, %%rax\n");
            else if (strcmp(op, "|") == 0 || strcmp(op, "!") == 0)
                xg_emit("       orq %%rcx, %%rax\n");
            else if (strcmp(op, "^") == 0 || strcmp(op, "!!") == 0) xg_emit("       xorq %%rcx, %%rax\n");
            else if (strcmp(op, "<<") == 0) xg_emit("       xorl %%edx, %%edx\n       shlq %%cl, %%rax\n       cmpq $64, %%rcx\n       cmovaeq %%rdx, %%rax\n");
            else if (strcmp(op, ">>") == 0) xg_emit("       xorl %%edx, %%edx\n       shrq %%cl, %%rax\n       cmpq $64, %%rcx\n       cmovaeq %%rdx, %%rax\n");
            else if (strcmp(op, "**") == 0 || strcmp(op, "****") == 0) {
                /* square and multiply; a zero or negative exponent leaves 1 */
                char pw[32];
                snprintf(pw, sizeof pw, ".Lpw%d", codelabel_counter++);
                xg_emit("       movl $1, %%edx\n       testq %%rcx, %%rcx\n       jle %s_done\n", pw);
                xg_emit("%s_loop:\n       testq $1, %%rcx\n       je %s_skip\n", pw, pw);
                xg_emit("       imulq %%rax, %%rdx\n");
                xg_emit("%s_skip:\n       imulq %%rax, %%rax\n       shrq $1, %%rcx\n", pw);
                xg_emit("       jne %s_loop\n%s_done:\n       movq %%rdx, %%rax\n", pw, pw);
            }
            else if (strcmp(op, "%AND") == 0) xg_emit("       andq %%rcx, %%rax\n");
            else if (strcmp(op, "%OR") == 0) xg_emit("       orq %%rcx, %%rax\n");
            else if (strcmp(op, "=") == 0 || strcmp(op, "==") == 0)
                xg_emit("       cmpq %%rcx, %%rax\n       sete %%al\n       movzbl %%al, %%eax\n");
            else if (strcmp(op, "\\=") == 0 || strcmp(op, "\\==") == 0 || strcmp(op, "#") == 0 || strcmp(op, "<>") == 0)
                xg_emit("       cmpq %%rcx, %%rax\n       setne %%al\n       movzbl %%al, %%eax\n");
            else if (strcmp(op, "<") == 0) xg_emit("       cmpq %%rcx, %%rax\n       setl %%al\n       movzbl %%al, %%eax\n");
            else if (strcmp(op, ">") == 0) xg_emit("       cmpq %%rcx, %%rax\n       setg %%al\n       movzbl %%al, %%eax\n");
            else if (strcmp(op, "<=") == 0) xg_emit("       cmpq %%rcx, %%rax\n       setle %%al\n       movzbl %%al, %%eax\n");
            else if (strcmp(op, ">=") == 0) xg_emit("       cmpq %%rcx, %%rax\n       setge %%al\n       movzbl %%al, %%eax\n");
            else { xg_error(cur_line, "operator '%s' is not supported on x86", op); xg_emit("       xorl %%eax, %%eax\n"); }
            break;
        }
        xg_emit("       movl %%eax, %%ecx\n");
        xg_emit("       popq %%rax\n");
        if (strcmp(op, "+") == 0) xg_emit("       addl %%ecx, %%eax\n");
        else if (strcmp(op, "-") == 0) xg_emit("       subl %%ecx, %%eax\n");
        else if (strcmp(op, "*") == 0) xg_emit("       imull %%ecx, %%eax\n");
        else if (strcmp(op, "/") == 0 || strcmp(op, "//") == 0) {
            xg_emit("       cmpl $0, %%ecx\n       je .Ldivzero\n       cltd\n       idivl %%ecx\n");
        }
        else if (strcmp(op, "&") == 0) xg_emit("       andl %%ecx, %%eax\n");
        else if (strcmp(op, "|") == 0 || strcmp(op, "!") == 0) xg_emit("       orl %%ecx, %%eax\n");
        else if (strcmp(op, "^") == 0 || strcmp(op, "!!") == 0) xg_emit("       xorl %%ecx, %%eax\n");
        else if (strcmp(op, "<<") == 0) xg_emit("       xorl %%edx, %%edx\n       shll %%cl, %%eax\n       cmpl $32, %%ecx\n       cmovael %%edx, %%eax\n");
        else if (strcmp(op, ">>") == 0) xg_emit("       xorl %%edx, %%edx\n       shrl %%cl, %%eax\n       cmpl $32, %%ecx\n       cmovael %%edx, %%eax\n"); /* logical: IMAX=(-1)>>1 must be 0x7FFFFFFF */
        else if (strcmp(op, "**") == 0 || strcmp(op, "****") == 0) {
            char pw[32];
            snprintf(pw, sizeof pw, ".Lpw%d", codelabel_counter++);
            xg_emit("       movl $1, %%edx\n       cmpl $0, %%ecx\n       jle %s_done\n", pw);
            xg_emit("%s_loop:\n       testl $1, %%ecx\n       je %s_skip\n", pw, pw);
            xg_emit("       imull %%eax, %%edx\n");
            xg_emit("%s_skip:\n       imull %%eax, %%eax\n       sarl $1, %%ecx\n", pw);
            xg_emit("       jne %s_loop\n%s_done:\n       movl %%edx, %%eax\n", pw, pw);
        }
        else if (strcmp(op, "%AND") == 0) xg_emit("       andl %%ecx, %%eax\n");
        else if (strcmp(op, "%OR") == 0) xg_emit("       orl %%ecx, %%eax\n");
        else if (strcmp(op, "=") == 0 || strcmp(op, "==") == 0)
            xg_emit("       cmpl %%ecx, %%eax\n       sete %%al\n       movzbl %%al, %%eax\n");
        else if (strcmp(op, "\\=") == 0 || strcmp(op, "\\==") == 0 || strcmp(op, "#") == 0 || strcmp(op, "<>") == 0)
            xg_emit("       cmpl %%ecx, %%eax\n       setne %%al\n       movzbl %%al, %%eax\n");
        else if (strcmp(op, "<") == 0) xg_emit("       cmpl %%ecx, %%eax\n       setl %%al\n       movzbl %%al, %%eax\n");
        else if (strcmp(op, ">") == 0) xg_emit("       cmpl %%ecx, %%eax\n       setg %%al\n       movzbl %%al, %%eax\n");
        else if (strcmp(op, "<=") == 0) xg_emit("       cmpl %%ecx, %%eax\n       setle %%al\n       movzbl %%al, %%eax\n");
        else if (strcmp(op, ">=") == 0) xg_emit("       cmpl %%ecx, %%eax\n       setge %%al\n       movzbl %%al, %%eax\n");
        else { xg_error(cur_line, "operator '%s' is not supported on x86", op); xg_emit("       xorl %%eax, %%eax\n"); }
        break;
    }
    case EX_CALL: {
        if (strcasecmp(e->name, "RECORD") == 0 && e->nargs == 1) {
            /* a record address used as a value */
            xg_gen_recaddr(e, cur_line);
            break;
        }
        if (strcasecmp(e->name, "LENGTH") == 0 && e->nargs == 1) {
            xg_gen_str(&e->args[0], cur_line);
            xg_strlen_at();
            break;
        }
        /* COMREG(n): word n of the host's register map.  An index outside it reads 0. */
        if (strcasecmp(e->name, "COMREG") == 0 && e->nargs == 1) {
            char ok[32];
            snprintf(ok, sizeof ok, ".Lcr%d", codelabel_counter++);
            xg_gen_expr(&e->args[0]);
            xg_emit("       cmpl $64, %%eax\n       jb %s\n", ok);
            xg_emit("       xorl %%eax, %%eax\n       jmp %s_done\n", ok);
            xg_emit("%s:\n", ok);
            xg_emit("       movslq %%eax, %%rax\n       leaq IMP_CREG(%%rip), %%rcx\n");
            xg_emit("       movl (%%rcx,%%rax,4), %%eax\n");
            xg_emit("%s_done:\n", ok);
            break;
        }
        /* IOCP(ep, parm): the host has no 2900 peripheral orders, so every order is
         * reported as accepted (0) and its parameter block is left alone. */
        if (strcasecmp(e->name, "IOCP") == 0) {
            xg_emit("       xorl %%eax, %%eax\n");
            break;
        }
        if (e->field[0]) {
            xfield_t f;
            if (!xg_elem_field_addr(e->name, &e->args[0], e->nargs == 2 ? &e->args[1] : NULL,
                                    e->field, e->fidx, &f, cur_line)) { xg_emit("       xorl %%eax, %%eax\n"); break; }
            if (f.kind == XK_STRING) { xg_error(cur_line, "string field in an arithmetic expression"); xg_emit("       xorl %%eax, %%eax\n"); break; }
            if (f.kind == XK_PTR && f.byname) {
                /* an %INTEGERNAME field holds an address: read the address, then
                 * the value it names.  An unset name (0) reads as 0, the word the
                 * 2900 finds below its program. */
                char zero[32];
                snprintf(zero, sizeof zero, ".Lzn%d", codelabel_counter++);
                xg_emit("       movl %%eax, %%r11d\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
                xg_load_at(4);
                xg_emit("       testl %%eax, %%eax\n       je %s\n", zero);
                xg_emit("       movl %%eax, %%r11d\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
                xg_load_at(4);
                xg_emit("%s:\n", zero);
                break;
            }
            if (f.kind == XK_PTR || f.kind == XK_RECORD) { break; }   /* the address itself */
            xg_emit("       movl %%eax, %%r11d\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
            xg_emit("       addq %%rcx, %%r11\n");
            xg_load_at(f.size);
            break;
        }
        /* A spec'd external function is a call too: SAFE IS READ(...) and the like are declared
         * in this chapter and defined in another. */
        if (xg_is_routine(e->name) || find_sig(e->name) || xg_is_extern_name(e->name)) {
            xg_call_seq(e->name, e->args, e->nargs, cur_line);
            break;
        }
        if (strcasecmp(e->name, "TOSTRING") == 0) { xg_error(cur_line, "TOSTRING used as a number"); xg_emit("       xorl %%eax, %%eax\n"); break; }
        if (strcasecmp(e->name, "ADDR") == 0 && e->nargs == 1) {
            expr_t *a = &e->args[0];
            if (a->kind == EX_NAME) {
                xdecl_t *v = xg_find(a->name);
                if (v) {
                    if ((v->kind == XK_STRING && v->isparam && v->owner[0]) ||
                        v->kind == XK_PTR || v->kind == XK_ARRADDR || v->baseptr) {
                        xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", v->label);
                    } else {
                        xg_emit("       leaq %s(%%rip), %%rax\n", v->label);
                        xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       subq %%rcx, %%rax\n");
                    }
                    break;
                }
                xfield_t f;
                if (xg_field_path(a->name, &f, 1)) break;
                xg_error(cur_line, "ADDR of an undeclared name '%s'", a->name);
                xg_emit("       xorl %%eax, %%eax\n");
                break;
            }
            if (a->kind == EX_CALL) {
                if (a->field[0]) {
                    xfield_t f;
                    if (xg_elem_field_addr(a->name, &a->args[0], a->nargs == 2 ? &a->args[1] : NULL,
                                           a->field, a->fidx, &f, cur_line)) break;
                    xg_emit("       xorl %%eax, %%eax\n");
                    break;
                }
                xdecl_t *v = xg_find(a->name);
                if (v && v->kind == XK_RECORD) { xg_rec_elem_addr(a, cur_line); break; }
                if (v && v->kind == XK_ARRADDR &&
                    a->nargs == (v->heap && v->heap2d ? 2 : 1)) {
                    /* ADDR(S(i)) through an array name: the base lives in the name cell at run
                     * time, so the address is that base plus the element offset.  Taking the
                     * address of the cell itself gives the name's own slot (imp8004's
                     * SP==ARRAY(ADDR(A(SAVER)),SPF) then bound SP to A's cell and INIT SPACE
                     * wrote its buffer over the cell area). */
                    xg_heap_off(v, &a->args[0], (v->heap && v->heap2d) ? &a->args[1] : NULL);
                    xg_emit("       movl %%eax, %%ecx\n");
                    xg_heap_base(v);
                    xg_emit("       addl %%ecx, %%eax\n");
                    break;
                }
                if (v) {
                    if (a->nargs == 2) xg_elem_offset(v, &a->args[0], &a->args[1], cur_line);
                    else xg_elem_offset(v, &a->args[0], NULL, cur_line);
                    xg_emit("       leaq %s(%%rip), %%rcx\n", v->label);
                    xg_emit("       leaq .Limp80_base(%%rip), %%rdx\n       subq %%rdx, %%rcx\n");
                    xg_emit("       addq %%rcx, %%rax\n");
                    break;
                }
                xfield_t af;
                if (xg_field_path(a->name, &af, 1) && af.count > 1) {
                    /* ADDR of an element of an array field */
                    xg_emit("       pushq %%rax\n");
                    xg_gen_expr(&a->args[0]);
                    if (af.lo) xg_emit("       subl $%ld, %%eax\n", af.lo);
                    if (af.elem != 1) xg_emit("       imull $%d, %%eax\n", af.elem);
                    xg_emit("       movl %%eax, %%ecx\n       popq %%rax\n       addl %%ecx, %%eax\n");
                    break;
                }
            }
            xg_error(cur_line, "ADDR needs a name or an element");
            xg_emit("       xorl %%eax, %%eax\n");
            break;
        }
        if ((strcasecmp(e->name, "INTEGER") == 0 || strcasecmp(e->name, "BYTE") == 0 ||
             strcasecmp(e->name, "BYTEINTEGER") == 0) && e->nargs == 1) {
            /* BYTEINTEGER(addr) is the byte at addr, exactly as BYTE(addr) is: the tape
             * module reads its sense data that way. */
            int isbyte = strcasecmp(e->name, "INTEGER") != 0;
            expr_t *a = &e->args[0];
            if (xg_str_addr_expr(a)) {
                /* a string address: INTEGER keeps it, a nested INTEGER loads it,
                 * and BYTE reads the byte there */
                xg_gen_expr(a);
                if (!isbyte && !xg_is_intcall(a)) break;
                xg_emit("       movslq %%eax, %%rax\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%r11\n");
                if (isbyte) xg_emit("       movzbl (%%r11,%%rax), %%eax\n");
                else { xg_emit("       movl (%%r11,%%rax), %%eax\n       bswap %%eax\n"); }
                break;
            }
            /* An integer argument is an address, not a value: INTEGER(addr) is the word at
             * addr on the 2900 too, so load through it even when the address came from
             * COMREG or a variable rather than from ADDR. */
            xg_gen_expr(a);
            xg_emit("       movslq %%eax, %%rax\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%r11\n");
            if (isbyte) xg_emit("       movzbl (%%r11,%%rax), %%eax\n");
            else { xg_emit("       movl (%%r11,%%rax), %%eax\n       bswap %%eax\n"); }
            break;
        }
        if ((strcasecmp(e->name, "LONGINTEGER") == 0 || strcasecmp(e->name, "LONGREAL") == 0) &&
            e->nargs == 1) {
            /* LONGINTEGER(addr): the 8-byte value at addr, the load half of the store
             * below.  Two big-endian words in the order a %LONGINTEGER cell holds them:
             * the low word at +0, the high at +4 (sup29gs pokes long descriptors this
             * way with LONG INTEGER(addr)). */
            xg_gen_expr(&e->args[0]);
            xg_emit("       movslq %%eax, %%rax\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%r11\n       addq %%r11, %%rax\n");
            xg_emit("       movl (%%rax), %%ecx\n       bswap %%ecx\n");
            xg_emit("       movl 4(%%rax), %%edx\n       bswap %%edx\n");
            xg_emit("       shlq $32, %%rdx\n       movl %%ecx, %%eax\n       orq %%rdx, %%rax\n");
            break;
        }
        xdecl_t *d = xg_find(e->name);
        if (d && d->kind == XK_ARRADDR && !e->field[0] &&
            e->nargs == (d->heap && d->heap2d ? 2 : 1)) {
            /* S(i[,j]) through an array name: base from the cell, then the element */
            xg_heap_off(d, &e->args[0], (d->heap && d->heap2d) ? &e->args[1] : NULL);
            xg_emit("       movl %%eax, %%ecx\n");
            xg_heap_base(d);
            xg_emit("       addl %%ecx, %%eax\n");
            xg_emit("       movl %%eax, %%r11d\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
            xg_load_at(d->elem);
            break;
        }
        if (d && (d->ndims > 0 || e->nargs > 0) && d->kind != XK_RECORD) {
            if (e->nargs > 2) { xg_error(cur_line, "too many subscripts for '%s'", e->name); xg_emit("       xorl %%eax, %%eax\n"); break; }
            if (e->nargs == 2) xg_elem_offset(d, &e->args[0], &e->args[1], cur_line);
            else xg_elem_offset(d, &e->args[0], NULL, cur_line);
            xg_elem_load(d);
            break;
        }
        if (!d && e->nargs == 1 && !e->field[0]) {
            xfield_t f;
            if (xg_field_path(e->name, &f, 1) && f.count > 1) {
                /* an array field of a record: address + (i-lo)*element */
                xg_emit("       pushq %%rax\n");
                xg_gen_expr(&e->args[0]);
                if (f.lo) xg_emit("       subl $%ld, %%eax\n", f.lo);
                if (f.elem != 1) xg_emit("       imull $%d, %%eax\n", f.elem);
                xg_emit("       movl %%eax, %%ecx\n       popq %%rax\n       addl %%ecx, %%eax\n");
                xg_emit("       movl %%eax, %%r11d\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
                xg_load_at(f.elem);
                break;
            }
        }
        if (!e->field[0] && !xg_find(e->name) && strcasecmp(e->name, "CHARNO") == 0 && e->nargs == 2) {
            /* %BYTEINTEGERMAP CHARNO(%STRINGNAME STR,%INTEGER CHARREQD): the CHARREQDth
             * character of STR, counting from 1, as a byte. */
            xg_gen_str(&e->args[0], cur_line);
            xg_emit("       pushq %%rax\n");
            xg_gen_expr(&e->args[1]);
            xg_emit("       subl $1, %%eax\n");
            xg_emit("       popq %%rcx\n       addl %%ecx, %%eax\n       addl $4, %%eax\n");
            xg_emit("       movl %%eax, %%r11d\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
            xg_emit("       movzbl (%%r11), %%eax\n");
            break;
        }
        if (!e->field[0] && !xg_find(e->name) && strcasecmp(e->name, "LENGTHENI") == 0 && e->nargs == 1) {
            /* %LONGINTGEREFN LENGTHENI(%INTEGER VAL): VAL sign-extended to 64 bits */
            xg_gen_expr(&e->args[0]);
            xg_emit("       movslq %%eax, %%rax\n");
            break;
        }
        /* %INTEGERFN INTPT(%LONRGREAL X), written `INT PT(x)`, and %INTEGERFN INT(%LONGREAL X):
         * the integer part.  A real argument is truncated by the integer path (xg_gen_expr's
         * real conversion), and a plain integer is already its own integer part.  MOD is the
         * real built-in handled by xg_gen_real. */
        if (!e->field[0] && !xg_find(e->name) && e->nargs == 1 &&
            (xg_same_name(e->name, "INTPT") || xg_same_name(e->name, "INT"))) {
            xg_gen_expr(&e->args[0]);
            break;
        }
        /* %INTEGERFN IMOD(%INTEGER I): the modulus (absolute value), which imp8004 uses for
         * the INTEGER ABS opcode (VAL1=IMOD(VAL1)). */
        if (!e->field[0] && !xg_find(e->name) && e->nargs == 1 && xg_same_name(e->name, "IMOD")) {
            char ok[32];
            snprintf(ok, sizeof ok, ".Lim%d", codelabel_counter++);
            xg_gen_expr(&e->args[0]);
            xg_emit("       testl %%eax, %%eax\n       jns %s\n       negl %%eax\n%s:\n", ok, ok);
            break;
        }
        xg_error(cur_line, "'%s' is not a routine or an array", e->name);
        xg_emit("       xorl %%eax, %%eax\n");
        break;
    }
    case EX_FIELD:
        xg_error(cur_line, "record field '%s' is not supported on x86 yet", e->field);
        xg_emit("       xorl %%eax, %%eax\n");
        break;
    case EX_RESOLVE:
        xg_error(cur_line, "string resolution is not supported on x86 yet");
        xg_emit("       xorl %%eax, %%eax\n");
        break;
    default:
        xg_emit("       xorl %%eax, %%eax\n");
        break;
    }
}

/* S -> A.(D).B: split the source at the first occurrence of the delimiter, store the
 * piece before it in A and the rest in B; true when the delimiter was found.  Either
 * name may be omitted, and the delimiter is any string expression. */
static void xg_gen_resolve_link(expr_t *e, const char *tl, const char *fl) {
    int capA = 255, capB = 255;
    xg_gen_str(e->left, cur_line);              /* the source descriptor */
    xg_emit("       pushq %%rax\n");
    xg_gen_str(&e->args[1], cur_line);           /* the delimiter */
    xg_emit("       pushq %%rax\n");
    if (e->args[2].name[0]) xg_gen_str_dest(e->args[2].name, cur_line, &capB);
    else xg_emit("       xorl %%eax, %%eax\n");
    xg_emit("       pushq %%rax\n");
    if (e->args[0].name[0]) xg_gen_str_dest(e->args[0].name, cur_line, &capA);
    else xg_emit("       xorl %%eax, %%eax\n");
    xg_emit("       pushq %%rax\n");
    if (capA <= 0 || capA > 255) capA = 255;
    if (capB <= 0 || capB > 255) capB = 255;
    xg_emit("       movl $%d, %%r8d\n", capA);
    xg_emit("       popq %%rdx\n");              /* A: the piece before the delimiter */
    xg_emit("       popq %%rcx\n");              /* B: the rest */
    xg_emit("       popq %%rsi\n");              /* delimiter */
    xg_emit("       popq %%rdi\n");              /* source */
    xg_emit("       movl $%d, %%r9d\n", capB);
    xg_emit("       call IMPRESOLVE\n");
    xg_emit("       testl %%eax, %%eax\n");
    xg_emit("       jne %s\n", tl);
    xg_emit("       jmp %s\n", fl);
}

/* A chain S -> A.(D1).B.(D2).C is two links: the first stores its tail in IMPPRIV0 and
 * the second resolves that, so the links are ANDed in order. */
static void xg_gen_resolve(expr_t *e, const char *tl, const char *fl) {
    if (e->more) {
        char mid[64];
        snprintf(mid, sizeof mid, ".Lres%d", codelabel_counter++);
        xg_gen_resolve_link(e, mid, fl);
        xg_emit("%s:\n", mid);
        xg_gen_resolve(e->more, tl, fl);
        return;
    }
    xg_gen_resolve_link(e, tl, fl);
}

static void xg_gen_cond(expr_t *e, const char *tl, const char *fl) {
    if (e && e->kind == EX_RESOLVE) {
        /* a condition that also performs the split */
        xg_gen_resolve(e, tl, fl);
        return;
    }
    if (e && e->kind == EX_BINOP && strcmp(e->op, "%AND") == 0) {
        char mid[64];
        snprintf(mid, sizeof mid, ".Land%d", codelabel_counter++);
        xg_gen_cond(e->left, mid, fl);
        xg_emit("%s:\n", mid);
        xg_gen_cond(e->right, tl, fl);
        return;
    }
    if (e && e->kind == EX_BINOP && strcmp(e->op, "%OR") == 0) {
        char mid[64];
        snprintf(mid, sizeof mid, ".Lor%d", codelabel_counter++);
        xg_gen_cond(e->left, tl, mid);
        xg_emit("%s:\n", mid);
        xg_gen_cond(e->right, tl, fl);
        return;
    }
    if (e && e->kind == EX_BINOP && is_cmp_op(e->op) && e->left && e->left->kind == EX_BINOP &&
        is_cmp_op(e->left->op)) {
        /* Chained comparison a<=b<=c means (a<=b) %AND (b<=c), the shape the 2900 backend
         * builds in compile_condition.  Without it the chain is evaluated as a value and the
         * test answers true whatever the operands: imp8004's `%IF 'A'<=I<='Z'` then folded
         * every character, so the newline arrived as NL!128 and READ LINE never ended. */
        expr_t mid, both;
        memset(&mid, 0, sizeof mid);
        memset(&both, 0, sizeof both);
        mid.kind = EX_BINOP;
        snprintf(mid.op, sizeof mid.op, "%s", e->op);
        mid.left = e->left->right;
        mid.right = e->right;
        both.kind = EX_BINOP;
        snprintf(both.op, sizeof both.op, "%s", "%AND");
        both.left = e->left;
        both.right = &mid;
        xg_gen_cond(&both, tl, fl);
        return;
    }
    xg_gen_expr(e);
    xg_emit("       testl %%eax, %%eax\n");
    xg_emit("       jne %s\n", tl);
    xg_emit("       jmp %s\n", fl);
}

/* ---- calls ------------------------------------------------------------ */

static stmt_t *xg_routine_def(const char *name) {
    stmt_t *found = NULL;
    for (stmt_t *s = module_body; s; s = s->next)
        if (s->kind == ST_ROUTINE && strcmp(s->name, name) == 0) found = s;
    return found;
}

static int xg_is_routine(const char *name) { return xg_routine_def(name) != NULL; }

/* A local handed to the callee by name is *meant* to be written, so it is not
 * saved and restored around that call (Torp's operand stack depends on it). */
static xdecl_t *xg_skip[64];
static int xg_nskip = 0;

/* Static name bindings: `P==V` with both names cells of the same routine makes P a name
 * for V, so a call the callee writes V through P holds must not restore V afterwards.
 * The entry is replaced by a later binding of the same name, as the walk is in order. */
static struct { char name[MAX_IDENT]; char target[MAX_IDENT]; } xg_binds[64];
static int xg_nbinds = 0;

static void xg_note_bind(const char *name, const char *target) {
    for (int i = 0; i < xg_nbinds; i++)
        if (strcmp(xg_binds[i].name, name) == 0) {
            snprintf(xg_binds[i].target, sizeof xg_binds[i].target, "%s", target);
            return;
        }
    if (xg_nbinds < 64) {
        snprintf(xg_binds[xg_nbinds].name, sizeof xg_binds[xg_nbinds].name, "%s", name);
        snprintf(xg_binds[xg_nbinds].target, sizeof xg_binds[xg_nbinds].target, "%s", target);
        xg_nbinds++;
    }
}

static const char *xg_bind_target(const char *name) {
    for (int i = 0; i < xg_nbinds; i++)
        if (strcmp(xg_binds[i].name, name) == 0) return xg_binds[i].target;
    return NULL;
}

static int xg_is_skipped(const xdecl_t *d) {
    for (int i = 0; i < xg_nskip; i++) if (xg_skip[i] == d) return 1;
    return 0;
}

/* A plain one-word local of the current routine handed BY NAME to a call that re-enters the routine
 * (TORP(PASSHEAD,PASSBOT,..)).  The routine's locals are static cells, so the callee's own
 * PASSHEAD *is* the cell its HEAD parameter names: the callee's `PASSHEAD=0` overwrote the very
 * variable it was meant to return its list in, and a sub-expression that began with a unary
 * operator lost it (`A&(\(B))` compiled without the NEQ).  Such an argument is passed by
 * value-result instead: the cell's value goes to a temporary, the callee is handed the
 * temporary's address, and the result is copied back after the call.  The cell itself is then an
 * ordinary local that the call-site and entry/exit frames save and restore. */
static xdecl_t *xg_vr_decl(expr_t *a) {
    if (!a || a->kind != EX_NAME || !a->name[0] || !xg_routine[0]) return NULL;
    xdecl_t *d = xg_find(a->name);
    if (!d || !d->owner[0] || strcmp(d->owner, xg_routine) != 0) return NULL;
    if (d->kind != XK_WORD || d->byref || d->baseptr || d->heap || d->ndims > 0 || d->count > 1 || d->size != 4) return NULL;
    return d;
}

/* Locals of the current routine whose address the routine takes (`OLINK(ACCR)=ADDR(R)`).  A callee can write such a
 * local through the pointer it was given -- imp8004's CHANGE RD marks ASSIGN's R "stacked" that way -- so the
 * call-site save/restore must leave it alone, or the restore after the call puts the old value back and the write
 * is lost (the record-copy source descriptor was never reloaded: `RECORD(a+(b)<<18)<-REC`). */
static xdecl_t *xg_addrtaken[64];
static int xg_naddrtaken = 0;

static void xg_addr_expr(expr_t *e) {
    if (!e) return;
    if (e->kind == EX_CALL && strcasecmp(e->name, "ADDR") == 0 && e->nargs >= 1 && e->args) {
        const char *nm = e->args[0].name;
        if (nm[0] && xg_routine[0]) {
            xdecl_t *d = xg_find(nm);
            /* a record local only: a parameter cell is overwritten by the recursive call's arguments and must be restored,
             * and a scalar whose address merely goes to a runtime routine (LPUT(..,ADDR(X))) is not kept as a pointer */
            if (d && d->kind == XK_RECORD && !d->isparam && d->owner[0] && strcmp(d->owner, xg_routine) == 0 && xg_naddrtaken < 64) {
                int dup = 0;
                for (int i = 0; i < xg_naddrtaken; i++) if (xg_addrtaken[i] == d) dup = 1;
                if (!dup) xg_addrtaken[xg_naddrtaken++] = d;
            }
        }
    }
    xg_addr_expr(e->left); xg_addr_expr(e->right); xg_addr_expr(e->more);
    for (int i = 0; i < e->nargs; i++) xg_addr_expr(&e->args[i]);
}

static void xg_addr_stmts(stmt_t *list) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_ROUTINE) continue;
        xg_addr_expr(&s->rhs); xg_addr_expr(&s->index); xg_addr_expr(&s->limit); xg_addr_expr(&s->until);
        for (int i = 0; i < s->ncargs; i++) xg_addr_expr(&s->cargs[i]);
        xg_addr_stmts(s->thenp); xg_addr_stmts(s->elsesp); xg_addr_stmts(s->body);
    }
}

static void xg_note_skip(expr_t *a) {
    const char *nm = NULL;
    if (!a) return;
    if (a->kind == EX_NAME || a->kind == EX_CALL) nm = a->name;
    if (!nm || !nm[0] || !xg_routine[0]) return;
    xdecl_t *d = xg_find(nm);
    if (!d || !d->owner[0] || strcmp(d->owner, xg_routine) != 0) return;
    if (xg_nskip < 64) xg_skip[xg_nskip++] = d;
    /* The argument is a name cell: the callee writes the cell it names through the
     * address in it, so that cell has to survive the restore as well (INC(P) after
     * P==V leaves RUN's V at 11, not 10). */
    if (d->kind == XK_PTR && d->byref && !d->strname) {
        const char *t = xg_bind_target(nm);
        if (t) {
            xdecl_t *td = xg_find(t);
            if (td && td->owner[0] && strcmp(td->owner, xg_routine) == 0 && xg_nskip < 64)
                xg_skip[xg_nskip++] = td;
        }
    }
}

/* The call can also sit inside an expression: imp8004 re-enters COMPARE from the condition
 * of an `%IF COMPARE(ITEM)=0 %THEN ->FAIL`.  The statement walk below sees only
 * statement-level calls, so without this it judged COMPARE not recursive, left its cells
 * unsaved, and the outer invocation resumed with the callee's P and RA -- saw RA=RP and
 * reported a total failure instead of trying the phrase's next alternative. */
static int xg_body_calls(stmt_t *list, const char *target, int depth,
                         char seen[][MAX_IDENT], int *nseen);

static int xg_expr_calls(expr_t *e, const char *target, int depth,
                         char seen[][MAX_IDENT], int *nseen) {
    if (!e) return 0;
    switch (e->kind) {
    case EX_BINOP:
        return xg_expr_calls(e->left, target, depth, seen, nseen) ||
               xg_expr_calls(e->right, target, depth, seen, nseen);
    case EX_CALL:
        if (e->name[0]) {
            if (strcasecmp(e->name, target) == 0) return 1;
            if (depth < 16) {
                int dup = 0;
                for (int i = 0; i < *nseen; i++)
                    if (strcmp(seen[i], e->name) == 0) { dup = 1; break; }
                stmt_t *r = dup ? NULL : xg_routine_def(e->name);
                if (r && *nseen < 1024) {
                    snprintf(seen[*nseen], MAX_IDENT, "%s", e->name);
                    (*nseen)++;
                    if (xg_body_calls(r->body, target, depth + 1, seen, nseen)) return 1;
                }
            }
        }
        for (int i = 0; i < e->nargs; i++)
            if (xg_expr_calls(&e->args[i], target, depth, seen, nseen)) return 1;
        return 0;
    case EX_RESOLVE:
        if (xg_expr_calls(e->left, target, depth, seen, nseen) ||
            xg_expr_calls(e->more, target, depth, seen, nseen)) return 1;
        for (int i = 0; i < e->nargs; i++)
            if (xg_expr_calls(&e->args[i], target, depth, seen, nseen)) return 1;
        return 0;
    default:
        return 0;
    }
}

/* Does the callee reach the routine being emitted, directly or through other routines?
 * A call must keep the caller's cells only then: an ordinary call shares the static cells
 * of earlier routines, and restoring them afterwards would undo what the callee wrote
 * (imp8004's GET LINE sets LL and LP for READ LINE exactly this way).  The seen set must
 * hold every routine reachable on the way: with a small cap the depth-first walk filled it
 * with dead ends before reaching e.g. CSS -> CSTART -> COMPILEASTMNT -> CSS, so CSS and
 * CCYCBODY were judged non-reentrant and got no frame (imp8004 self-compile aborted). */
static int xg_body_calls(stmt_t *list, const char *target, int depth,
                         char seen[][MAX_IDENT], int *nseen) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_ROUTINE) continue;
        if (s->kind == ST_CALL && s->name[0]) {
            if (strcasecmp(s->name, target) == 0) return 1;
            if (depth < 16) {
                int dup = 0;
                for (int i = 0; i < *nseen; i++)
                    if (strcmp(seen[i], s->name) == 0) { dup = 1; break; }
                stmt_t *r = dup ? NULL : xg_routine_def(s->name);
                if (r && *nseen < 1024) {
                    snprintf(seen[*nseen], MAX_IDENT, "%s", s->name);
                    (*nseen)++;
                    if (xg_body_calls(r->body, target, depth + 1, seen, nseen)) return 1;
                }
            }
        }
        if (xg_expr_calls(&s->rhs, target, depth, seen, nseen) ||
            xg_expr_calls(&s->index, target, depth, seen, nseen) ||
            xg_expr_calls(&s->limit, target, depth, seen, nseen) ||
            xg_expr_calls(&s->until, target, depth, seen, nseen)) return 1;
        for (int i = 0; i < s->ncargs; i++)
            if (xg_expr_calls(&s->cargs[i], target, depth, seen, nseen)) return 1;
        if (xg_body_calls(s->thenp, target, depth, seen, nseen) ||
            xg_body_calls(s->elsesp, target, depth, seen, nseen) ||
            xg_body_calls(s->body, target, depth, seen, nseen)) return 1;
    }
    return 0;
}

static void xg_save_locals(void) {
    for (int i = 0; i < xg_ndecls; i++) {
        xdecl_t *d = &xg_decls[i];
        if (!xg_routine[0] || strcmp(d->owner, xg_routine) != 0) continue;
        if (xg_is_skipped(d)) continue;
        int words = (d->size + 3) / 4;
        for (int w = 0; w < words; w++)
            xg_emit("       movl %s+%d(%%rip), %%r11d\n       pushq %%r11\n", d->label, w * 4);
    }
}

static void xg_restore_locals(void) {
    for (int i = xg_ndecls - 1; i >= 0; i--) {
        xdecl_t *d = &xg_decls[i];
        if (!xg_routine[0] || strcmp(d->owner, xg_routine) != 0) continue;
        if (xg_is_skipped(d)) continue;
        int words = (d->size + 3) / 4;
        for (int w = words - 1; w >= 0; w--)
            xg_emit("       popq %%r11\n       movl %%r11d, %s+%d(%%rip)\n", d->label, w * 4);
    }
}

/* The frame saved on entry to a re-entrant routine and restored on every return must leave out
 * the locals the routine hands BY NAME to a call that can re-enter it.  Those cells are the
 * write-through channel (TORP(PASSHEAD,PASSBOT,..) returns its list in them), and in a
 * recursive routine the callee's own PASSHEAD *is* that cell: restoring it on return put back
 * the value it held at entry and threw the result away, so `A//(4)` lost its first operand. */
static xdecl_t *xg_fskip[64];
static int xg_nfskip = 0;

static void xg_collect_fskip(stmt_t *list) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_ROUTINE) continue;
        if (s->kind == ST_CALL && s->name[0]) {
            stmt_t *callee = xg_routine_def(s->name);
            char seen[1024][MAX_IDENT]; int nseen = 0;
            if (callee && (strcasecmp(s->name, xg_routine) == 0 ||
                           xg_body_calls(callee->body, xg_routine, 0, seen, &nseen))) {
                stmt_t *params[16]; int np = 0;
                for (stmt_t *d = callee->body; d && d->kind == ST_DECL && d->is_param && np < 16; d = d->next)
                    params[np++] = d;
                for (int i = 0; i < s->ncargs && i < np; i++) {
                    const char *t = params[i]->type;
                    if (strcmp(t, "%NAMEPARAM") == 0 || strcmp(t, "%STRNAMEPARAM") == 0 ||
                        strcmp(t, "%RECORDPARAM") == 0 || strcmp(t, "%ARRPARAM") == 0) {
                        if (strcmp(t, "%NAMEPARAM") == 0 && xg_vr_decl(&s->cargs[i])) continue;
                        int save = xg_nskip; xg_nskip = 0;
                        xg_note_skip(&s->cargs[i]);
                        for (int k = 0; k < xg_nskip && xg_nfskip < 64; k++) xg_fskip[xg_nfskip++] = xg_skip[k];
                        xg_nskip = save;
                    }
                }
            }
        }
        xg_collect_fskip(s->thenp);
        xg_collect_fskip(s->elsesp);
        xg_collect_fskip(s->body);
    }
}

/* Run the frame save or restore with the frame skip set in force. */
static void xg_frame_op(void (*op)(void)) {
    xdecl_t *keep[64]; int nkeep = xg_nskip;
    for (int i = 0; i < nkeep; i++) keep[i] = xg_skip[i];
    xg_nskip = 0;
    for (int i = 0; i < xg_nfskip; i++) xg_skip[xg_nskip++] = xg_fskip[i];
    op();
    xg_nskip = nkeep;
    for (int i = 0; i < nkeep; i++) xg_skip[i] = keep[i];
}

static void xg_emit_return(void) {
    if (xg_reentrant) xg_frame_op(xg_restore_locals);
    xg_emit("       ret\n");
}

/* Arguments are evaluated first (right to left) and kept on the stack; the
 * caller's cells are then saved, so a recursive callee cannot lose them. */
static void xg_call_seq(const char *name, expr_t *args, int nargs, int line) {
    static const char *argreg32[] = {"%edi", "%esi", "%edx", "%ecx", "%r8d", "%r9d"};
    static const char *argreg64[] = {"%rdi", "%rsi", "%rdx", "%rcx", "%r8", "%r9"};
    /* PRINTSTRING is a runtime routine that takes the address of a counted descriptor, so
     * its argument must be generated as a string: through the integer fallback below a
     * literal argument was reported as "a string where a number is expected" (rt17
     * declares it with %ROUTINESPEC). */
    if (strcasecmp(name, "PRINTSTRING") == 0 && nargs == 1) {
        xg_gen_str(&args[0], line);
        xg_emit("       movl %%eax, %%edi\n");
        xg_emit("       call PRINTSTRING\n");
        return;
    }
    /* READSYMBOL/READLINE fill a string variable from standard input.  The native takes the
     * destination descriptor in %edi and its capacity in %esi, the pair the string copy
     * routines use; the capacity is the variable's own, or IMPSTRCAP for a %STRINGNAME. */
    if ((strcasecmp(name, "READSYMBOL") == 0 || strcasecmp(name, "READLINE") == 0) && nargs == 1) {
        if (args[0].kind != EX_NAME) {
            xg_error(line, "argument of %s must be a string or integer variable", name);
            return;
        }
        /* %INTEGERMAP READ S YMBOL(K): one character into the variable, the form imp8004
         * reads its source with (`READ SYMBOL(K) %UNTIL K=NL`).  The end of the input reads
         * as NL so the reader's loop terminates. */
        if (strcasecmp(name, "READSYMBOL") == 0) {
            xdecl_t *sd = xg_find(args[0].name);
            if (sd && sd->kind != XK_STRING && sd->kind != XK_PTR) {
                char ok[32];
                snprintf(ok, sizeof ok, ".Lrc%d", codelabel_counter++);
                xg_emit("       call IMPGETC\n");
                xg_emit("       cmpl $-1, %%eax\n       jne %s\n       movl $%d, %%eax\n%s:\n",
                        ok, 10, ok);
                if (sd->kind == XK_BYTE) xg_emit("       movb %%al, %s(%%rip)\n", sd->label);
                else { xg_emit("       bswap %%eax\n       movl %%eax, %s(%%rip)\n", sd->label); }
                return;
            }
        }
        int cap = 255;
        xg_gen_str_dest(args[0].name, line, &cap);
        xg_emit("       movl %%eax, %%edi\n");
        if (cap > 0) xg_emit("       movl $%d, %%esi\n", cap);
        else xg_emit("       movl IMPSTRCAP(%%rip), %%esi\n");
        /* The natives carry an IMP prefix: imp8004 defines routines of its own called
         * READLINE, and a bare label would then be defined twice. */
        xg_emit("       call %s\n", strcasecmp(name, "READLINE") == 0 ? "IMPREADLINE" : "IMPREADSYMBOL");
        return;
    }
    /* IOCP(ep, parm): the host has no 2900 peripheral orders, so an order is accepted and
     * leaves its parameter block alone -- except order 15, which prints a record.  The
     * compiler lists a source line that way: TLINE(-8)=LL+8 then IOCP(15, ADDR(TLINE(-8))),
     * so the record's first byte is its total length and the text starts eight bytes in. */
    if (strcasecmp(name, "IOCP") == 0) {
        if (nargs == 2) {
            xg_gen_expr(&args[1]);
            xg_emit("       pushq %%rax\n");
            xg_gen_expr(&args[0]);
            xg_emit("       movl %%eax, %%edi\n       popq %%rsi\n       call IMPIOCP\n");
        } else {
            xg_emit("       xorl %%eax, %%eax\n");
        }
        return;
    }
    stmt_t *r = xg_routine_def(name);
    if (!r) {
        /* A runtime routine or a stub (an %EXTERNALROUTINESPEC): a plain call.  A declared
         * spec says which parameters take strings — com40s calls OPMESS3(%STRING(63)) with
         * a concatenation, tape80s PKMONREC(%STRING(20)) likewise — so those arguments are
         * generated as descriptors.  Without a spec, a string expression is passed as its
         * descriptor too, which is the reading the 2900 emitter takes. */
        const routine_sig_t *ps = find_sig(name);
        for (int i = nargs - 1; i >= 0; i--) {
            int strarg = ps && i < ps->np ? ps->pstr[i] : xg_is_string_expr(&args[i]);
            if (strarg) xg_gen_str(&args[i], line);
            else if (!xg_gen_recaddr(&args[i], line)) xg_gen_expr(&args[i]);
            xg_emit("       pushq %%rax\n");
        }
        for (int i = 0; i < nargs && i < 6; i++) { xg_emit("       popq %%rax\n"); xg_emit("       movl %%eax, %s\n", argreg32[i]); }
        xg_emit("       call %s\n", name);
        if (nargs > 6) xg_emit("       addq $%d, %%rsp\n", (nargs - 6) * 8);
        return;
    }
    stmt_t *params[16];
    int nparams = 0;
    for (stmt_t *d = r->body; d && d->kind == ST_DECL && d->is_param && nparams < 16; d = d->next)
        params[nparams++] = d;
    if (nargs > nparams) { xg_error(line, "'%s' takes %d parameters, given %d", name, nparams, nargs); return; }

    /* Also skip the caller's own by-name parameters.
     * A local passed by name is meant to be written through by the callee, so it must
     * not be restored around that call.  Without this skip, the caller-save restore
     * clobbers the by-name parameter's value, causing 'Label MDEP already set' faults
     * (13 pass-2 faults).  This is a legitimate write-through channel that must survive. */
    /* (disabled: the cell of a by-name parameter holds the ADDRESS of the caller's variable.
     * A recursive call rebinds that cell, so it has to be saved and restored like any other
     * local; the variable it names is a different cell, written through, and unaffected by the
     * restore.  Skipping the cell left the outer invocation bound to the inner call's
     * arguments: TORP(PASSHEAD,PASSBOT,..) made the caller's HEAD/BOT name PASSHEAD/PASSBOT.) */


    /* 1. save the caller's cells first, so the saved values are under the arguments */
    /* Only a call that can reach the current routine saves the caller's cells: an
     * ordinary call shares the static cells of earlier routines, and restoring them
     * would undo what the callee wrote (imp8004's GET LINE sets LL for READ LINE
     * this way).  By-name argument slots stay out of the restore so the callee's
     * intentional write-through is visible; a routine that can be re-entered keeps
     * its own frame with xg_save_locals/xg_restore_locals around its body. */
    char seen[1024][MAX_IDENT];
    int nseen = 0;
    stmt_t *callee = xg_routine_def(name);
    int recursion = (xg_routine[0] && callee)
                        ? xg_body_calls(callee->body, xg_routine, 0, seen, &nseen)
                        : 0;
    /* A routine nested in the caller reads and writes the caller's locals directly (EXPOP's
     * LOADREG is set by its VMY1/VMY helpers).  Saving the caller's cells before such a call and
     * restoring them after it threw those writes away, so the caller carried on with the stale
     * LOADREG and `S=A(N)+A(M)` protected the wrong register (ABORT in CHANGE RD).  The
     * routine's own entry/exit frame already protects its cells from a re-entry, so a call to
     * a descendant needs no call-site frame. */
    if (recursion) {
        for (const char *q = xg_parent_of(name); q && q[0]; q = xg_parent_of(q))
            if (strcmp(q, xg_routine) == 0) { recursion = 0; break; }
    }
    /* a local passed by name is written on purpose: leave it out of the save/restore -- unless the
     * call re-enters this routine and the local is a plain word, which goes by value-result */
    int vr[16] = {0}; int nvr = 0;
    xg_nskip = 0;
    for (int i = 0; i < nargs; i++) {
        const char *t = params[i]->type;
        vr[i < 16 ? i : 15] = 0;
        if (recursion && i < 16 && strcmp(t, "%NAMEPARAM") == 0 && xg_vr_decl(&args[i])) { vr[i] = 1; nvr++; continue; }
        if (strcmp(t, "%NAMEPARAM") == 0 || strcmp(t, "%STRNAMEPARAM") == 0 ||
            strcmp(t, "%RECORDPARAM") == 0 || strcmp(t, "%ARRPARAM") == 0)
            xg_note_skip(&args[i]);
    }
    for (int i = 0; i < xg_naddrtaken && xg_nskip < 64; i++) xg_skip[xg_nskip++] = xg_addrtaken[i];
    if (recursion) xg_save_locals();
    /* value-result temporaries: copy each cell's value to the temporary stack */
    for (int i = 0; i < nargs && i < 16; i++) {
        if (!vr[i]) continue;
        xdecl_t *vd = xg_vr_decl(&args[i]);
        xg_emit("       movl IMPTMPSP(%%rip), %%ecx\n       leaq IMPTMP(%%rip), %%rdx\n       movl %s(%%rip), %%r11d\n", vd->label);
        xg_emit("       movl %%r11d, (%%rdx,%%rcx)\n       addl $4, IMPTMPSP(%%rip)\n");
    }
    /* 2. evaluate each argument (right to left) onto the stack */
    for (int i = nargs - 1; i >= 0; i--) {
        stmt_t *pd = params[i];
        const char *t = pd->type;
        if (strcmp(t, "%STRPARAM") == 0) {
            xg_gen_str(&args[i], line);
        } else if (strcmp(t, "%STRNAMEPARAM") == 0) {
            if (!xg_gen_arg_addr(&args[i], line)) xg_gen_str(&args[i], line);
        } else if (strcmp(t, "%NAMEPARAM") == 0 && i < 16 && vr[i]) {
            int later = 0;                    /* temporaries of the arguments after this one */
            for (int k = i + 1; k < nargs && k < 16; k++) later += vr[k];
            xg_addr_of_label("IMPTMP");
            xg_emit("       movl IMPTMPSP(%%rip), %%ecx\n       addl %%ecx, %%eax\n       subl $%d, %%eax\n", 4 * (later + 1));
        } else if (strcmp(t, "%NAMEPARAM") == 0) {
            if (!xg_gen_arg_addr(&args[i], line)) {
                /* The callee's cell holds an address, so a value here is read through:
                 * V2(2000) made the callee index base+2000.  Require a variable. */
                xg_error(line, "by-name argument %d of %s must be a variable", i + 1, name);
                xg_emit("       xorl %%eax, %%eax\n");
            }
        } else if (strcmp(t, "%RECORDPARAM") == 0 || strcmp(t, "%ARRPARAM") == 0) {
            if (!xg_gen_arg_addr(&args[i], line)) xg_gen_expr(&args[i]);
        } else if (strcmp(t, "%REALPARAM") == 0) {
            xg_gen_real(&args[i]);
            xg_emit("       movq %%xmm0, %%rax\n");
        } else if (!xg_gen_recaddr(&args[i], line)) {
            /* a record handed to a value parameter goes as its address: sup29gs calls
             * SUPPOFF(KSERV,P) and ELAPSEDINT(P) with whole records */
            xg_gen_expr(&args[i]);
        }
        xg_emit("       pushq %%rax\n");
    }
    /* 3. move the arguments out */
    int reg = 0;
    for (int i = 0; i < nargs; i++) {
        stmt_t *pd = params[i];
        const char *t = pd->type;
        xdecl_t *cell = xg_find_in(pd->name, name);
        if (strcmp(t, "%STRNAMEPARAM") == 0 && args[i].kind == EX_NAME) {
            xdecl_t *ad = xg_find(args[i].name);
            if (ad && ad->kind == XK_STRING && ad->cap > 0)
                xg_emit("       movl $%d, IMPSTRCAP(%%rip)\n", ad->cap);
        }
        xg_emit("       popq %%rax\n");
        if (strcmp(t, "%PARAM") == 0 || strcmp(t, "%LONGPARAM") == 0 ||
            strcmp(t, "%REALPARAM") == 0) {
            if (reg < 6) {
                if (strcmp(t, "%LONGPARAM") == 0 || strcmp(t, "%REALPARAM") == 0)
                    xg_emit("       movq %%rax, %s\n", argreg64[reg]);
                else xg_emit("       movl %%eax, %s\n", argreg32[reg]);
            }
            reg++;
        } else if (cell) {
            if (strcmp(t, "%STRPARAM") == 0) {
                /* IMPSCPY takes its destination in %edi, its source in %esi and its
                 * capacity in %edx -- the very registers the earlier integer arguments
                 * were just loaded into, so R(42,S) arrived at R with the address of S's
                 * buffer as A.  Keep them round the copy. */
                xg_emit("       pushq %%rdi\n       pushq %%rsi\n       pushq %%rdx\n");
                xg_emit("       pushq %%rcx\n       pushq %%r8\n       pushq %%r9\n");
                xg_emit("       movl %%eax, %%esi\n");
                xg_addr_of_label(cell->label);
                xg_emit("       movl %%eax, %%edi\n");
                xg_emit("       movl $%d, %%edx\n       call IMPSCPY\n", cell->cap);
                xg_emit("       popq %%r9\n       popq %%r8\n       popq %%rcx\n");
                xg_emit("       popq %%rdx\n       popq %%rsi\n       popq %%rdi\n");
            } else {
                /* a string name, record name or array name: the cell holds the address */
                xg_store(cell->label, 4);
            }
        }
    }
    xg_emit("       call %s\n", name);
    if (recursion) xg_restore_locals();
    if (nvr) {
        int slot = 0;
        for (int i = 0; i < nargs && i < 16; i++) {
            if (!vr[i]) continue;
            xdecl_t *vd = xg_vr_decl(&args[i]);
            xg_emit("       movl IMPTMPSP(%%rip), %%ecx\n       leaq IMPTMP(%%rip), %%rdx\n       movl %d(%%rdx,%%rcx), %%r11d\n", 4 * (slot - nvr));
            xg_emit("       movl %%r11d, %s(%%rip)\n", vd->label);
            slot++;
        }
        xg_emit("       subl $%d, IMPTMPSP(%%rip)\n", 4 * nvr);
    }
}

/* ---- statements ------------------------------------------------------- */

/* Store RHS into a record field named by the whole name (R_F, P_F, T(1)_F ...). */
static void xg_store_field(const char *name, expr_t *rhs, int line, int alias) {
    xfield_t f;
    if (!xg_field_path(name, &f, 1)) {
        /* A store to a name this unit does not own — an %EXTRINSIC variable or a spec'd
         * external, defined by another chapter — has no storage here, so it is dropped,
         * as a read of one already stands in as zero (see the EX_NAME path).  Without
         * this, `SEMATIME=0` in a routine of a chapter that declares it extrinsically was
         * 'assignment to undeclared'. */
        if (is_known(name) || xg_is_extern_name(name)) return;
        xg_error(line, "assignment to undeclared '%s'", name);
        return;
    }
    if (f.kind == XK_STRING) {
        xg_emit("       pushq %%rax\n");
        xg_gen_str(rhs, line);
        xg_emit("       movl %%eax, %%esi\n       popq %%rdi\n");
        xg_strcpy_regs("%edi", "%esi", f.cap > 0 ? f.cap : 255);
        return;
    }
    if (f.kind == XK_RECORD) {
        xg_emit("       pushq %%rax\n");
        if (!xg_gen_recaddr(rhs, line)) {
            xg_emit("       popq %%rax\n");
            xg_error(line, "record '%s' needs a record value", name);
            return;
        }
        xg_emit("       movl %%eax, %%esi\n       popq %%rdi\n");
        xg_emit("       movl $%d, %%edx\n       call IMPCOPY\n", f.size);
        return;
    }
    if (f.kind == XK_PTR && (alias || f.byname)) {
        /* == on a pointer or %INTEGERNAME field stores an address */
        xg_emit("       pushq %%rax\n");
        if (!xg_gen_arg_addr(rhs, line) && !xg_gen_recaddr(rhs, line)) {
            xg_emit("       popq %%rax\n");
            xg_error(line, "a name field takes an address");
            return;
        }
        xg_emit("       movl %%eax, %%edx\n       popq %%rax\n");
        xg_emit("       movl %%eax, %%r11d\n");
        xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
        xg_store_at(4, "%edx");
        return;
    }
    xg_emit("       pushq %%rax\n");
    xg_gen_expr(rhs);
    xg_emit("       movl %%eax, %%edx\n       popq %%rax\n");
    xg_emit("       movl %%eax, %%r11d\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
    xg_store_at(f.size, "%edx");
}

static char xg_exit[64] = "";
static char xg_cont[64] = "";

static void xg_user_label(const char *name, char *buf, size_t n) {
    snprintf(buf, n, ".Lu_%s_%s", xg_routine[0] ? xg_routine : "MAIN", name);
}

static void xg_sw_label(const char *name, const char *owner, long v, char *buf, size_t n) {
    snprintf(buf, n, ".Lsw_%s_%s_%ld", owner[0] ? owner : "MAIN", name, v);
}

static void xg_assign_name(const char *name, int line) {
    xdecl_t *d = xg_find(name);
    if (!d) { xg_error(line, "assignment to undeclared '%s'", name); return; }
    if (d->kind == XK_PTR) {
        xg_emit("       bswap %%eax\n");
        xg_emit("       movl %%eax, %s(%%rip)\n", d->label);
        return;
    }
    xg_store(d->label, d->size);
}

static void xg_gen_stmt(stmt_t *s);

/* %ON %EVENT handlers in scope: innermost last.  A handler is in scope for the statements
 * after its %ON statement in the same block and for every block nested in it, so the depth
 * on entry to a list is restored when the list ends. */
#define XG_MAX_EVH 16
static struct { char label[40]; unsigned mask; } xg_evh[XG_MAX_EVH];
static int xg_nevhs = 0;
static int xg_nevent = 0;   /* serial for the entry/skip labels of each handler */

static void xg_gen_list(stmt_t *list) {
    int depth = xg_nevhs;
    for (stmt_t *s = list; s; s = s->next) xg_gen_stmt(s);
    xg_nevhs = depth;
}

/* A range of words at the base-relative address in %eax, zeroed or copied. */
static void xg_zero_at(long bytes) {
    xg_emit("       movl %%eax, %%r11d\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
    xg_emit("       addq %%rcx, %%r11\n");
    for (long i = 0; i + 4 <= bytes; i += 4)
        xg_emit("       movl $0, %ld(%%r11)\n", i);
}

/* Bytes of the record an expression denotes: a record name, a record-array element, or an
 * inline record field.  0 when the expression is not a record. */
static int xg_rec_size(expr_t *e) {
    if (!e) return 0;
    xdecl_t *d = e->kind == EX_NAME || e->kind == EX_CALL ? xg_find(e->name) : NULL;
    if (e->kind == EX_NAME) {
        /* a %RECORD(F)%NAME pointer holds the record's address: copying it copies the format */
        if (d && d->kind == XK_PTR && d->fmt >= 0 && d->fmt < nrfmts) return (int)rfmts[d->fmt].size;
        return d && d->kind == XK_RECORD && (d->count == 1 || d->baseptr) ? d->recsize : 0;
    }
    if (e->kind != EX_CALL) return 0;
    if (e->field[0]) {
        const rfield_t *fd = d && d->kind == XK_RECORD ? xg_rfield(d->fmt, e->field) : NULL;
        if (!fd || fd->rfmt < 0 || fd->ptr) return 0;
        return (int)fd->size;
    }
    if (d && (d->kind == XK_RECORD || (d->kind == XK_ARRADDR && d->fmt >= 0))) {
        if (d->recsize > 0) return d->recsize;
        if (d->fmt >= 0 && d->fmt < nrfmts) return (int)rfmts[d->fmt].size;
    }
    return 0;
}

static void xg_gen_stmt(stmt_t *s) {
    if (!s) return;
    if (s->line) cur_line = s->line;
    switch (s->kind) {
    case ST_ASSIGN: {
        if (xg_is_string_expr(&s->rhs)) {
            int cap = 255;
            xg_gen_str_dest(s->name, cur_line, &cap);
            xg_emit("       pushq %%rax\n");
            xg_gen_str(&s->rhs, cur_line);
            xg_emit("       movl %%eax, %%esi\n");
            xg_emit("       popq %%rdi\n");
            xg_strcpy_regs("%edi", "%esi", cap);
            break;
        }
        /* a whole record: X = 0 clears it, R = record copies it */
        xdecl_t *d = xg_find(s->name);
        if (d && d->kind == XK_PTR && d->fmt >= 0 && !s->alias && !s->truncate &&
            s->rhs.kind == EX_INTEGER && !s->rhs.isstr && s->rhs.ival == 0) {
            /* A record name holds its record's address, so `C1 = 0` must clear the record it
             * addresses, not the name cell.  imp8004's CCOND clears each comparison record
             * with `C1=0`; storing zero into the cell left SKIP SC writing into a null record,
             * so every %IF compiled its left operand one byte early. */
            xg_emit("       movl %s(%%rip), %%edi\n       bswap %%edi\n", d->label);
            xg_emit("       movl $%d, %%esi\n       call IMPZERO\n", (int)rfmts[d->fmt].size);
            break;
        }
        if (d && d->kind == XK_RECORD) {
            if (s->rhs.kind == EX_INTEGER && s->rhs.ival == 0) {
                xg_addr_of_label(d->label);
                xg_zero_at(d->size);
                break;
            }
            if (xg_gen_recaddr(&s->rhs, cur_line)) {
                xg_emit("       movl %%eax, %%esi\n");
                xg_addr_of_label(d->label);
                xg_emit("       movl %%eax, %%edi\n");
                xg_emit("       movl $%d, %%edx\n", d->size);
                xg_emit("       call IMPCOPY\n");
                break;
            }
            xg_error(cur_line, "cannot assign to record '%s'", s->name);
            break;
        }
        /* == binds a declared name to an address (a pointer, an array name, a %NAME field);
         * a field path target is stored by xg_store_field below */
        if (s->alias && d) {
            if (xg_gen_arg_addr(&s->rhs, cur_line)) {
                /* A name cell bound to a cell of this routine names that cell: remember it
                 * for the save/restore of a call it is later passed on to. */
                if (d->kind == XK_PTR && d->byref && !d->strname && s->rhs.kind == EX_NAME) {
                    xdecl_t *t = xg_find(s->rhs.name);
                    if (t && t->owner[0] && strcmp(t->owner, xg_routine) == 0)
                        xg_note_bind(s->name, s->rhs.name);
                }
                xg_assign_name(s->name, cur_line);
                break;
            }
        }
        if (d && (d->kind == XK_RECORD || (d->kind == XK_PTR && d->fmt >= 0)) &&
            (d->kind != XK_RECORD || d->count == 1) && xg_rec_size(&s->rhs) > 0) {
            /* NAME = R / NAME <- R copies a whole record (ALLOUTP=P in sup29gs), the same
             * bytes the record-element copy moves. */
            expr_t tgt;
            memset(&tgt, 0, sizeof tgt);
            tgt.kind = EX_NAME;
            snprintf(tgt.name, sizeof tgt.name, "%s", s->name);
            if (!xg_gen_recaddr(&tgt, cur_line) && !xg_gen_arg_addr(&tgt, cur_line)) break;
            xg_emit("       pushq %%rax\n");
            if (!xg_gen_recaddr(&s->rhs, cur_line) && !xg_gen_arg_addr(&s->rhs, cur_line)) {
                xg_emit("       popq %%rax\n");
                xg_error(cur_line, "a record takes a whole record ('%s')", s->name);
                break;
            }
            xg_emit("       movl %%eax, %%esi\n       popq %%rdi\n");
            xg_emit("       movl $%d, %%edx\n       call IMPCOPY\n", d->recsize);
            break;
        }
        if (!d) {
            xg_store_field(s->name, &s->rhs, cur_line, s->alias);
            break;
        }
        if (d->kind == XK_ARRADDR) {
            xg_error(cur_line, "array name '%s' must be bound with ==", s->name);
            break;
        }
        if (d->real) {
            /* a %LONGREAL cell stores the double itself, so no byte swap */
            if (xg_is_real_expr(&s->rhs)) xg_gen_real(&s->rhs);
            else { xg_gen_expr(&s->rhs); xg_emit("       cvtsi2sdl %%eax, %%xmm0\n"); }
            xg_emit("       movsd %%xmm0, %s(%%rip)\n", d->label);
            /* a %LONGLONGREAL is four words: the double occupies the first two and the upper
             * two are cleared, so a 16-byte copy or ADDR(X)+12 sees the whole value */
            if (d->size == 16) xg_emit("       movq $0, %s+8(%%rip)\n", d->label);
            break;
        }
        if (d->kind == XK_PTR && d->byref && d->fmt < 0 && !d->strname) {
            /* a by-name integer: plain = writes through to the caller's variable.  The
             * pointer cell is 4 bytes; a %LONGINTEGERNAME points to 8 bytes and a 32-bit
             * value must be sign-extended into both words of the pointee. */
            int ptsz = d->size == 8 ? 8 : xg_byname_pointee_size(xg_routine, s->name);
            xg_gen_expr(&s->rhs);
            /* a 32-bit value widened into a LONGINTEGER keeps its sign */
            if (ptsz == 8 && (s->rhs.kind == EX_NAME || s->rhs.kind == EX_FIELD) &&
            !xg_is_long_expr(&s->rhs)) xg_emit("       cltq\n");
            if (ptsz == 8) xg_emit("       movq %%rax, %%rdx\n");
            else xg_emit("       movl %%eax, %%edx\n");
            xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", d->label);
            xg_emit("       movslq %%eax, %%rax\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%r11\n       addq %%r11, %%rax\n");
            if (ptsz == 8) {
                xg_emit("       movq %%rdx, %%rcx\n       shrq $32, %%rcx\n       bswap %%ecx\n");
                xg_emit("       movl %%ecx, (%%rax)\n");
                xg_emit("       bswap %%edx\n       movl %%edx, 4(%%rax)\n");
            } else xg_emit("       bswap %%edx\n       movl %%edx, (%%rax)\n");
            break;
        }
        xg_gen_expr(&s->rhs);
        /* A LONGINTEGER cell takes a 32-bit value sign-extended.  Without this a negative
         * integer was stored as 0x00000000FFFFFFFF: it printed as -1 and equalled -1 in its
         * low word, but no 64-bit test (L=-1, L<0) saw it, so (%IF VAL=VAL1) in the
         * constant folder never fired and -1 was rejected as a constant. */
        if (d->size == 8 && (s->rhs.kind == EX_NAME || s->rhs.kind == EX_FIELD) &&
            !xg_is_long_expr(&s->rhs)) xg_emit("       cltq\n");
        xg_assign_name(s->name, cur_line);
        break;
    }
    case ST_STORE_ELEM: {
        /* LENGTH(S) = n sets the header length of a string */
        if (strcasecmp(s->name, "LENGTH") == 0 /**/) {
            xg_gen_str(&s->index, cur_line);
            xg_emit("       pushq %%rax\n");
            xg_gen_expr(&s->rhs);
            xg_emit("       movl %%eax, %%edx\n");
            xg_emit("       popq %%rdi\n");
            xg_emit("       call IMPSETLEN\n");
            break;
        }
        /* COMREG(n) = v writes word n of the host register map; an index outside it is
         * ignored, like the 2900's own bounds. */
        if (strcasecmp(s->name, "COMREG") == 0) {
            char ok[32];
            snprintf(ok, sizeof ok, ".Lcs%d", codelabel_counter++);
            xg_gen_expr(&s->index);
            xg_emit("       pushq %%rax\n");
            xg_gen_expr(&s->rhs);
            xg_emit("       movl %%eax, %%esi\n       popq %%rax\n");
            xg_emit("       cmpl $64, %%eax\n       jb %s\n", ok);
            xg_emit("       jmp %s_done\n", ok);
            xg_emit("%s:\n", ok);
            xg_emit("       movslq %%eax, %%rax\n       leaq IMP_CREG(%%rip), %%rcx\n");
            xg_emit("       movl %%esi, (%%rcx,%%rax,4)\n");
            xg_emit("%s_done:\n", ok);
            break;
        }
        /* STRING(addr) = s writes a counted string at an address */
        if (strcasecmp(s->name, "STRING") == 0) {
            xg_gen_expr(&s->index);
            xg_emit("       pushq %%rax\n");
            xg_gen_str(&s->rhs, cur_line);
            xg_emit("       movl %%eax, %%esi\n");
            xg_emit("       popq %%rdi\n");
            xg_emit("       call IMPTOCNT\n");
            break;
        }
        if (strcasecmp(s->name, "LONGLONGREAL") == 0) {
            xg_gen_expr(&s->index);
            xg_emit("       pushq %%rax\n");
            xg_gen_expr(&s->rhs);
            xg_emit("       movl %%eax, %%edx\n");
            xg_emit("       popq %%rax\n");
            xg_emit("       movslq %%eax, %%rax\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%r11\n");
            xg_emit("       addq %%r11, %%rax\n");
            xg_emit("       xorl %%ecx, %%ecx\n");
            xg_emit("       movq %%rcx, (%%rax)\n       movq %%rcx, 8(%%rax)\n");
            break;
        }
        /* LONGINTEGER(addr) = value / LONGREAL(addr) = value: store the 8-byte value at
         * addr as two big-endian words, the low at +0 and the high at +4, which is the
         * layout of a %LONGINTEGER cell and of the load above. */
        if (!s->field[0] && (strcasecmp(s->name, "LONGINTEGER") == 0 ||
                             strcasecmp(s->name, "LONGREAL") == 0)) {
            xg_gen_expr(&s->index);
            xg_emit("       pushq %%rax\n");
            xg_gen_expr(&s->rhs);
            if (!xg_is_long_expr(&s->rhs)) xg_emit("       movslq %%eax, %%rax\n");
            xg_emit("       movq %%rax, %%rdx\n       popq %%rax\n");
            xg_emit("       movslq %%eax, %%rax\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%r11\n       addq %%r11, %%rax\n");
            xg_emit("       movq %%rdx, %%rcx\n       shrq $32, %%rcx\n       bswap %%ecx\n");
            xg_emit("       movl %%ecx, 4(%%rax)\n");
            xg_emit("       bswap %%edx\n       movl %%edx, (%%rax)\n");
            break;
        }
        if (s->field[0]) {
            /* record-array element field, with an optional field subscript */
            xfield_t f;
            if (!xg_elem_field_addr(s->name,
                                    (s->index.kind == EX_CALL && s->index.nargs == 2) ? &s->index.args[0] : &s->index,
                                    (s->index.kind == EX_CALL && s->index.nargs == 2) ? &s->index.args[1] : NULL,
                                    s->field, s->fidx, &f, cur_line)) break;
            if (f.kind == XK_STRING) {
                xg_emit("       pushq %%rax\n");
                xg_gen_str(&s->rhs, cur_line);
                xg_emit("       movl %%eax, %%esi\n");
                xg_emit("       popq %%rdi\n");
                xg_strcpy_regs("%edi", "%esi", f.cap > 0 ? f.cap : 255);
                break;
            }
            if (f.kind == XK_RECORD) {
                xg_emit("       pushq %%rax\n");
                if (xg_gen_recaddr(&s->rhs, cur_line)) {
                    xg_emit("       movl %%eax, %%esi\n");
                    xg_emit("       popq %%rdi\n");
                    xg_emit("       movl $%d, %%edx\n       call IMPCOPY\n", f.size);
                    break;
                }
                xg_emit("       popq %%rax\n");
            }
            if (f.kind == XK_PTR) {
                /* == on a pointer or %INTEGERNAME field stores an address; a plain
                 * variable is passed as the address of its own cell */
                xg_emit("       pushq %%rax\n");
                if (!xg_gen_arg_addr(&s->rhs, cur_line) &&
                    !xg_gen_recaddr(&s->rhs, cur_line)) {
                    xg_error(cur_line, "a pointer field takes an address");
                    xg_emit("       popq %%rax\n");
                    break;
                }
                xg_emit("       movl %%eax, %%edx\n");
                xg_emit("       popq %%rax\n");
                xg_emit("       movl %%eax, %%r11d\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
                xg_store_at(4, "%edx");
                break;
            }
            xg_emit("       pushq %%rax\n");
            xg_gen_expr(&s->rhs);
            xg_emit("       movl %%eax, %%edx\n       popq %%rax\n");
            xg_emit("       movl %%eax, %%r11d\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
            xg_store_at(f.size, "%edx");
            break;
        }
        /* RECORD(addr) <- P copies the whole record P to an address.  sup29gs passes
         * records around as addresses (RECORD(X'80000000'+(I+1)<<18)<-GSSNP1), and a
         * field of such a record is reached the same way as any other. */
        if (strcasecmp(s->name, "RECORD") == 0) {
            int size = xg_rec_size(&s->rhs);
            /* xg_gen_expr leaves an address in host order, whatever it was built from,
             * so a byte-swap here turned 18 into 0x12000000 for `RECORD(P)<-R`. */
            xg_gen_expr(&s->index);
            xg_emit("       pushq %%rax\n");
            if (size <= 0 || !xg_gen_recaddr(&s->rhs, cur_line)) {
                xg_error(cur_line, "RECORD(addr) <- value needs a record to copy");
                xg_emit("       popq %%rax\n");
                break;
            }
            xg_emit("       movl %%eax, %%esi\n       popq %%rdi\n");
            xg_emit("       movl $%d, %%edx\n       call IMPCOPY\n", size);
            break;
        }
        /* INTEGER(addr) = value stores a word at addr; BYTE(addr) = value and
         * BYTEINTEGER(addr) = value store one byte there. A %LONGLONGREAL local is reached
         * this way in real_storage (INTEGER(ADDR(Y)+12)=N+10), and the printer writes a
         * sign with BYTEINTEGER(addr)='-' (print11s.imp). */
        if (strcasecmp(s->name, "INTEGER") == 0 || strcasecmp(s->name, "BYTE") == 0 ||
            strcasecmp(s->name, "BYTEINTEGER") == 0) {
            int isbyte = strcasecmp(s->name, "INTEGER") != 0;
            /* The address is in host order after xg_gen_expr -- from ADDR() and from a
             * variable holding one alike -- so byte-swapping a non-ADDR expression gave
             * BYTEINTEGER(I+2)<-v the address 0x12000000 for I+2 = 18 (imp8004's PLUG
             * writes object bytes that way). */
            xg_gen_expr(&s->index);
            xg_emit("       pushq %%rax\n");
            xg_gen_expr(&s->rhs);
            xg_emit("       movl %%eax, %%edx\n       popq %%rax\n");
            xg_emit("       movl %%eax, %%r11d\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
            xg_store_at(isbyte ? 1 : 4, "%edx");
            break;
        }
        /* CHARNO(S,n) = value stores one byte of S (1-based), as STRPRINT fills a field. */
        if (strcasecmp(s->name, "CHARNO") == 0 && !s->field[0]) {
            expr_t *ix = &s->index;
            if (!(ix->kind == EX_CALL && ix->nargs == 2)) {
                xg_error(cur_line, "CHARNO takes a string and a character position");
                break;
            }
            xg_gen_str(&ix->args[0], cur_line);
            xg_emit("       pushq %%rax\n");
            xg_gen_expr(&ix->args[1]);
            xg_emit("       subl $1, %%eax\n");
            xg_emit("       popq %%rcx\n       addl %%ecx, %%eax\n       addl $4, %%eax\n");
            xg_emit("       movl %%eax, %%r11d\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
            xg_emit("       pushq %%r11\n");
            xg_gen_expr(&s->rhs);
            xg_emit("       popq %%r11\n       movb %%al, (%%r11)\n");
            break;
        }
        /* a name that is a record field: NAME_FIELD = value */
        xdecl_t *d = xg_find(s->name);
        if (!d) {
            xfield_t f;
            if (xg_field_path(s->name, &f, 1) && f.count > 1) {
                /* an element of an array field: NAME(i) = value */
                xg_emit("       pushq %%rax\n");
                xg_gen_expr(&s->index);
                if (f.lo) xg_emit("       subl $%ld, %%eax\n", f.lo);
                if (f.elem != 1) xg_emit("       imull $%d, %%eax\n", f.elem);
                xg_emit("       movl %%eax, %%ecx\n       popq %%rax\n       addl %%ecx, %%eax\n");
                xg_emit("       pushq %%rax\n");
                xg_gen_expr(&s->rhs);
                xg_emit("       movl %%eax, %%edx\n       popq %%rax\n");
                xg_emit("       movl %%eax, %%r11d\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
                xg_store_at(f.elem, "%edx");
                break;
            }
            if (xg_field_path(s->name, &f, 1)) {
                if (f.kind == XK_STRING) {
                    xg_emit("       pushq %%rax\n");
                    xg_gen_str(&s->rhs, cur_line);
                    xg_emit("       movl %%eax, %%esi\n");
                    xg_emit("       popq %%rdi\n");
                    xg_strcpy_regs("%edi", "%esi", f.cap > 0 ? f.cap : 255);
                    break;
                }
                if (f.kind == XK_RECORD) {
                    xg_emit("       pushq %%rax\n");
                    if (xg_gen_recaddr(&s->rhs, cur_line)) {
                        xg_emit("       movl %%eax, %%esi\n");
                        xg_emit("       popq %%rdi\n");
                        xg_emit("       movl $%d, %%edx\n       call IMPCOPY\n", f.size);
                        break;
                    }
                    xg_emit("       popq %%rax\n");
                }
                if (f.kind == XK_PTR) {
                    /* == on a pointer or %INTEGERNAME field stores an address */
                    xg_emit("       pushq %%rax\n");
                    if (!xg_gen_arg_addr(&s->rhs, cur_line) &&
                        !xg_gen_recaddr(&s->rhs, cur_line)) {
                        xg_error(cur_line, "pointer field '%s' needs an address", s->name);
                        xg_emit("       popq %%rax\n");
                        break;
                    }
                    xg_emit("       movl %%eax, %%edx\n");
                    xg_emit("       popq %%rax\n");
                    xg_emit("       movl %%eax, %%r11d\n");
                    xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
                    xg_store_at(4, "%edx");
                    break;
                }
                xg_emit("       pushq %%rax\n");
                xg_gen_expr(&s->rhs);
                xg_emit("       movl %%eax, %%edx\n       popq %%rax\n");
                xg_emit("       movl %%eax, %%r11d\n");
                xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
                xg_store_at(f.size, "%edx");
                break;
            }
            if (is_known(s->name) || xg_is_extern_name(s->name)) break;  /* defined elsewhere */
            xg_error(cur_line, "assignment to undeclared '%s'", s->name);
            break;
        }
        if (d->kind == XK_ARRADDR) {
            if (d->fmt >= 0 && d->recsize > 0 && xg_rec_size(&s->rhs) > 0) {
                /* M(i) <- P on a record array held at an address: copy the whole record
                 * into the element, as the %RECORD array branch below does */
                expr_t dst;
                memset(&dst, 0, sizeof dst);
                dst.kind = EX_CALL;
                snprintf(dst.name, sizeof dst.name, "%s", s->name);
                dst.args = &s->index;
                dst.nargs = 1;
                if (!xg_rec_elem_addr(&dst, cur_line)) break;
                if (!s->alias && !s->truncate && s->rhs.kind == EX_INTEGER && !s->rhs.isstr &&
                    s->rhs.ival == 0) {
                    /* '=' with a literal zero on the right clears the record's space. */
                    xg_emit("       movl %%eax, %%edi\n       movl $%d, %%esi\n       call IMPZERO\n",
                            d->recsize);
                    break;
                }
                xg_emit("       pushq %%rax\n");
                if (!xg_gen_recaddr(&s->rhs, cur_line)) {
                    xg_error(cur_line, "a record element takes a whole record ('%s')", s->name);
                    xg_emit("       popq %%rax\n");
                    break;
                }
                xg_emit("       movl %%eax, %%esi\n       popq %%rdi\n");
                xg_emit("       movl $%d, %%edx\n       call IMPCOPY\n", d->recsize);
                break;
            }
            /* S(i[,j]) = v through an array name.  A two-subscript store arrives as one
             * call node holding both subscripts. */
            expr_t *i1 = &s->index, *i2 = NULL;
            if (d->heap && d->heap2d && s->index.kind == EX_CALL && s->index.nargs == 2) {
                i1 = &s->index.args[0];
                i2 = &s->index.args[1];
            }
            xg_gen_expr(&s->rhs);
            xg_emit("       movl %%eax, %%edx\n       pushq %%rdx\n");
            xg_heap_off(d, i1, i2);
            xg_emit("       movl %%eax, %%ecx\n");
            xg_heap_base(d);
            xg_emit("       addl %%ecx, %%eax\n");
            xg_emit("       movl %%eax, %%r11d\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
            xg_emit("       popq %%rdx\n");
            xg_store_at(d->elem, "%edx");
            break;
        }
        if (s->field[0]) {
            /* R(i)_FIELD = value: the field of one record-array element.  The address comes
             * from the same helper the read path uses. */
            xfield_t f;
            if (!xg_elem_field_addr(s->name,
                                    (s->index.kind == EX_CALL && s->index.nargs == 2) ? &s->index.args[0] : &s->index,
                                    (s->index.kind == EX_CALL && s->index.nargs == 2) ? &s->index.args[1] : NULL,
                                    s->field, s->fidx, &f, cur_line)) break;
            if (f.kind == XK_STRING) {
                xg_emit("       pushq %%rax\n");
                xg_gen_str(&s->rhs, cur_line);
                xg_emit("       movl %%eax, %%esi\n       popq %%rdi\n");
                xg_strcpy_regs("%edi", "%esi", f.cap > 0 ? f.cap : 255);
                break;
            }
            if (f.kind == XK_RECORD) {
                xg_emit("       pushq %%rax\n");
                if (xg_gen_recaddr(&s->rhs, cur_line)) {
                    xg_emit("       movl %%eax, %%esi\n       popq %%rdi\n");
                    xg_emit("       movl $%d, %%edx\n       call IMPCOPY\n", f.size);
                    break;
                }
                xg_emit("       popq %%rax\n");
            }
            xg_emit("       pushq %%rax\n");
            xg_gen_expr(&s->rhs);
            xg_emit("       movl %%eax, %%edx\n       popq %%rax\n");
            xg_emit("       movl %%eax, %%r11d\n");
            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       addq %%rcx, %%r11\n");
            xg_store_at(f.size, "%edx");
            break;
        }
        if (d->kind == XK_RECORD) {
            /* R(i) <- P copies the whole record P into element i (oper38s stores a CCT
             * buffer with CCTBUFFER(CCTBPTR)<-P); == on a record element is the same copy. */
            expr_t dst;
            memset(&dst, 0, sizeof dst);
            dst.kind = EX_CALL;
            snprintf(dst.name, sizeof dst.name, "%s", s->name);
            if (s->index.kind == EX_CALL && s->index.nargs == 2) {
                dst.args = s->index.args;
                dst.nargs = 2;
            } else {
                dst.args = &s->index;
                dst.nargs = 1;
            }
            if (!xg_rec_elem_addr(&dst, cur_line)) break;
            if (!s->alias && !s->truncate && s->rhs.kind == EX_INTEGER && !s->rhs.isstr &&
                s->rhs.ival == 0) {
                xg_emit("       movl %%eax, %%edi\n       movl $%d, %%esi\n       call IMPZERO\n",
                        d->recsize);
                break;
            }
            xg_emit("       pushq %%rax\n");
            if (!xg_gen_recaddr(&s->rhs, cur_line)) {
                xg_error(cur_line, "a record element takes a whole record ('%s')", s->name);
                xg_emit("       popq %%rax\n");
                break;
            }
            xg_emit("       movl %%eax, %%esi\n       popq %%rdi\n");
            xg_emit("       movl $%d, %%edx\n       call IMPCOPY\n", d->recsize);
            break;
        }
        xg_gen_expr(&s->rhs);
        xg_emit("       movq %%rax, %%rdx\n");
        xg_emit("       pushq %%rdx\n");
        if (s->index.kind == EX_CALL && s->index.nargs == 2)
            xg_elem_offset(d, &s->index.args[0], &s->index.args[1], cur_line);
        else
            xg_elem_offset(d, &s->index, NULL, cur_line);
        xg_emit("       popq %%rdx\n");
        xg_elem_store(d);
        break;
    }
    case ST_IF: {
        char lt[64], lf[64], le[64];
        snprintf(lt, sizeof lt, ".Lthen%d", codelabel_counter++);
        snprintf(lf, sizeof lf, ".Lelse%d", codelabel_counter++);
        snprintf(le, sizeof le, ".Lend%d", codelabel_counter++);
        xg_gen_cond(&s->rhs, lt, lf);
        xg_emit("%s:\n", lt);
        xg_gen_list(s->thenp);
        xg_emit("       jmp %s\n", le);
        xg_emit("%s:\n", lf);
        xg_gen_list(s->elsesp);
        xg_emit("%s:\n", le);
        break;
    }
    case ST_UNLESS: {
        char lt[64], lf[64];
        snprintf(lt, sizeof lt, ".Lthen%d", codelabel_counter++);
        snprintf(lf, sizeof lf, ".Lelse%d", codelabel_counter++);
        xg_gen_cond(&s->rhs, lf, lt);
        xg_emit("%s:\n", lt);
        xg_gen_list(s->thenp);
        xg_emit("%s:\n", lf);
        break;
    }
    case ST_WHILE: {
        char top[64], body[64], out[64], saved_exit[64], saved_cont[64];
        snprintf(top, sizeof top, ".Lwh%d", codelabel_counter++);
        snprintf(body, sizeof body, ".Lwb%d", codelabel_counter++);
        snprintf(out, sizeof out, ".Lwe%d", codelabel_counter++);
        snprintf(saved_exit, sizeof saved_exit, "%s", xg_exit);
        snprintf(saved_cont, sizeof saved_cont, "%s", xg_cont);
        snprintf(xg_exit, sizeof xg_exit, "%s", out);
        snprintf(xg_cont, sizeof xg_cont, "%s", top);
        if (s->until_pre) {
            /* %UNTIL cond %CYCLE: body first, then repeat while the test is false.  The
             * iteration that satisfies the test is part of the body's work (imp8004's line
             * reader stores the terminating NL this way). */
            xg_emit("%s:\n", body);
            xg_gen_list(s->body);
            xg_emit("%s:\n", top);
            /* repeat while the test is false, so a true test leaves the loop */
            xg_gen_cond(&s->rhs, out, body);
        } else {
            xg_emit("%s:\n", top);
            xg_gen_cond(&s->rhs, body, out);
            xg_emit("%s:\n", body);
            xg_gen_list(s->body);
            xg_emit("       jmp %s\n", top);
        }
        xg_emit("%s:\n", out);
        snprintf(xg_exit, sizeof xg_exit, "%s", saved_exit);
        snprintf(xg_cont, sizeof xg_cont, "%s", saved_cont);
        break;
    }
    case ST_CYCLE: {
        char top[64], body[64], out[64], cont[64], saved_exit[64], saved_cont[64];
        snprintf(top, sizeof top, ".Lcy%d", codelabel_counter++);
        snprintf(body, sizeof body, ".Lcyb%d", codelabel_counter++);
        snprintf(out, sizeof out, ".Lcye%d", codelabel_counter++);
        snprintf(cont, sizeof cont, ".Lcyc%d", codelabel_counter++);
        snprintf(saved_exit, sizeof saved_exit, "%s", xg_exit);
        snprintf(saved_cont, sizeof saved_cont, "%s", xg_cont);
        snprintf(xg_exit, sizeof xg_exit, "%s", out);
        snprintf(xg_cont, sizeof xg_cont, "%s", cont);
        if (s->name[0]) {
            xg_gen_expr(&s->rhs);
            xg_assign_name(s->name, cur_line);
            xg_emit("%s:\n", top);
            xg_gen_expr(&s->limit);
            xg_emit("       movl %%eax, %%r9d\n");
            xg_gen_expr(&s->index);
            xg_emit("       movl %%eax, %%r10d\n");
            xdecl_t *d = xg_find(s->name);
            if (!d) { xg_error(cur_line, "loop variable '%s' is not declared", s->name); break; }
            xg_load(d->label, d->size);
            xg_emit("       testl %%r10d, %%r10d\n");
            char neg[64];
            snprintf(neg, sizeof neg, ".Lcyneg%d", codelabel_counter++);
            xg_emit("       js %s\n", neg);
            xg_emit("       cmpl %%r9d, %%eax\n       jg %s\n       jmp %s\n", out, body);
            xg_emit("%s:\n", neg);
            xg_emit("       cmpl %%r9d, %%eax\n       jl %s\n", out);
        } else {
            xg_emit("%s:\n", top);
        }
        xg_emit("%s:\n", body);
        xg_gen_list(s->body);
        xg_emit("%s:\n", cont);
        if (s->name[0]) {
            /* The step is evaluated again here rather than carried in %r10d from the top of
             * the loop: the body may call a routine, and the runtime routines use %r9d/%r10d
             * themselves (WRITE's padding loop counts down in %r10d).  With the step read from
             * a clobbered register the counter never moved and the loop never ended. */
            xdecl_t *d = xg_find(s->name);
            xg_gen_expr(&s->index);
            xg_emit("       movl %%eax, %%ecx\n");
            xg_load(d->label, d->size);
            xg_emit("       addl %%ecx, %%eax\n");
            xg_store(d->label, d->size);
        }
        if (!s->name[0] && s->has_until) {
            char back[64];
            snprintf(back, sizeof back, ".Lcyn%d", codelabel_counter++);
            xg_gen_cond(&s->until, out, back);
            xg_emit("%s:\n", back);
        }
        xg_emit("       jmp %s\n", top);
        xg_emit("%s:\n", out);
        snprintf(xg_exit, sizeof xg_exit, "%s", saved_exit);
        snprintf(xg_cont, sizeof xg_cont, "%s", saved_cont);
        break;
    }
    case ST_EXIT:
        if (xg_exit[0]) xg_emit("       jmp %s\n", xg_exit);
        else xg_emit_return();
        break;
    case ST_MONITOR:
        /* a null instruction: no run-time diagnostic package is provided */
        break;
    case ST_SKIP:
        if (s->sw_decl) break;
        if (xg_cont[0]) xg_emit("       jmp %s\n", xg_cont);
        break;
    case ST_STOP:
        /* the program is stopping: finalise LPUT's stream before the exit syscall */
        xg_emit("       call IMPCLOSE\n");
        xg_emit("       movl $60, %%eax\n       xorl %%edi, %%edi\n       syscall\n");
        break;
    case ST_CALL:
        xg_call_seq(s->name, s->cargs, s->ncargs, cur_line);
        break;
    case ST_LABEL: {
        char lbl[2 * MAX_IDENT + 40];
        if (s->sw_label) {
            long v = 0;
            if (!eval_const(&s->index, &v)) { xg_error(cur_line, "switch label '%s' needs a constant", s->name); break; }
            xg_sw_label(s->name, xg_routine, v, lbl, sizeof lbl);
        } else {
            xg_user_label(s->name, lbl, sizeof lbl);
        }
        xg_emit("%s:\n", lbl);
        break;
    }
    case ST_GOTO: {
        char lbl[2 * MAX_IDENT + 40];
        if (s->sw_jump) {
            xg_gen_expr(&s->index);
            for (int i = 0; i < xg_nsws; i++) {
                if (strcmp(xg_sws[i].name, s->name) != 0) continue;
                if (strcmp(xg_sws[i].owner, xg_routine) != 0) continue;
                xg_sw_label(s->name, xg_routine, xg_sws[i].val, lbl, sizeof lbl);
                xg_emit("       cmpl $%ld, %%eax\n       je %s\n", xg_sws[i].val & 0xFFFFFFFFL, lbl);
            }
        } else {
            xg_user_label(s->name, lbl, sizeof lbl);
            xg_emit("       jmp %s\n", lbl);
        }
        break;
    }
    case ST_RESULT: {
        stmt_t *r = xg_routine_def(xg_routine);
        int strfn = r && strcmp(r->type, "%STRINGFN") == 0;
        if (strfn) {
            char res[2 * MAX_IDENT + 8];
            snprintf(res, sizeof res, "%s_RESULT", xg_routine);
            xg_gen_str(&s->rhs, cur_line);
            xg_emit("       movl %%eax, %%esi\n");
            xg_addr_of_label(res);
            xg_emit("       movl %%eax, %%edi\n");
            xg_emit("       movl $%ld, %%edx\n", r->rhs.ival > 0 ? r->rhs.ival : 255);
            xg_emit("       call IMPSCPY\n");
            xg_addr_of_label(res);
            xg_emit_return();
            break;
        }
        xg_gen_expr(&s->rhs);
        xg_emit_return();
        break;
    }
    case ST_RETURN:
        xg_emit_return();
        break;
    case ST_ONEVENT: {
        /* The body runs only when one of its events is signalled, so entry through the block
         * jumps over it: the handler sits out of line at the point of the %ON statement. */
        char entry[40], skip[40];
        snprintf(entry, sizeof entry, ".Loev%d", xg_nevent);
        snprintf(skip, sizeof skip, ".Loevx%d", xg_nevent);
        xg_nevent++;
        xg_emit("       jmp %s\n", skip);
        xg_emit("%s:\n", entry);
        if (xg_nevhs < XG_MAX_EVH) {
            snprintf(xg_evh[xg_nevhs].label, sizeof xg_evh[0].label, "%s", entry);
            xg_evh[xg_nevhs].mask = s->evmask;
            xg_nevhs++;
        }
        xg_gen_list(s->body);
        /* A body that falls off its end continues after the %ON statement. */
        xg_emit("%s:\n", skip);
        break;
    }
    case ST_SIGNAL: {
        /* Branch to the innermost handler of this activation that covers the event.  An event
         * with no handler here leaves the statement as a no-op: unwinding to an outer
         * activation's handler is not modelled (see CodeGen.md). */
        for (int i = xg_nevhs - 1; i >= 0; i--) {
            if (xg_evh[i].mask & s->evmask) {
                xg_emit("       jmp %s\n", xg_evh[i].label);
                break;
            }
        }
        break;
    }
    case ST_DECL: {
        /* %CONSTSTRING(n) NAME = "text": the parser keeps the text as the declaration's rhs, and
         * the data section is all zeros, so the string stayed empty (imp8004's MDEP="S#NDIAG"
         * went out as a reference with no name).  Assign it where the declaration runs. */
        if (strcmp(s->type, "%STRING") == 0 && s->rhs.kind == EX_INTEGER && s->rhs.isstr) {
            xdecl_t *sd = xg_find(s->name);
            if (sd && sd->kind == XK_STRING) {
                xg_gen_str(&s->rhs, cur_line);
                xg_emit("       movl %%eax, %%esi\n");
                xg_addr_of_label(sd->label);
                xg_emit("       movl %%eax, %%edi\n");
                xg_strcpy_regs("%edi", "%esi", sd->cap > 0 ? sd->cap : 255);
                break;
            }
        }
        /* NAME==ARRAY(addr,format) on an array name declared without `=addr` (imp8004's
         * `%BYTEINTEGERARRAYNAME CC` then `CC==ARRAY(...)`): the cell takes the address, so
         * NAME(i) reads the storage it names.  A %RUNTIMEARRAY takes its block below instead. */
        if (strcmp(s->type, "%ARRAY") == 0 && s->rhs.kind == EX_CALL && s->rhs.nargs >= 1 &&
            strcasecmp(s->rhs.name, "ARRAY") == 0) {
            xdecl_t *ad = xg_find(s->name);
            if (ad && ad->kind == XK_ARRADDR && !ad->heap) {
                xg_gen_expr(&s->rhs.args[0]);    /* the address, blob-relative like every cell */
                xg_store(ad->label, 4);
            }
            break;
        }
        /* A runtime-bounded array takes its block from the heap when its declaration runs. */
        if (strcmp(s->type, "%RUNTIMEARRAY") != 0) break;
        xdecl_t *d = xg_find(s->name);
        if (!d || !d->heap) break;
        char ok[32];
        snprintf(ok, sizeof ok, ".Lhp%d", codelabel_counter++);
        /* elements = (hi0 - lo0 + 1) for one dimension, stride * (hi1 + 1) for two; the
         * block is the top of the heap, and a 2-D stride is kept for the element path. */
        if (s->lo_var[0]) {
            xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", s->lo_var);
            if (s->lo) xg_emit("       subl $%ld, %%eax\n", s->lo);
            xg_emit("       addl $1, %%eax\n");
        } else {
            /* a constant bound: the element count is known here */
            xg_emit("       movl $%ld, %%eax\n", s->rhs.ival > 0 ? s->rhs.ival : 1);
        }
        if (d->heap2d) {
            xg_emit("       movl %%eax, %s+8(%%rip)\n", d->label);
            xg_emit("       pushq %%rax\n");
            xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", s->hi_var1);
            xg_emit("       addl $1, %%eax\n");
            xg_emit("       movl %%eax, %%ecx\n       popq %%rax\n       imull %%ecx, %%eax\n");
        }
        if (d->elem != 1) xg_emit("       imull $%d, %%eax\n", d->elem);
        xg_emit("       movl IMP_HEAPNEXT(%%rip), %%ecx\n");
        xg_emit("       movl %%ecx, %%edx\n       addl %%eax, %%edx\n");
        xg_emit("       cmpl IMP_HEAPEND(%%rip), %%edx\n       jbe %s\n", ok);
        /* no room: halt silently, as the runtime-bounded record array guard does */
        xg_emit("       movl $60, %%eax\n       xorl %%edi, %%edi\n       syscall\n");
        xg_emit("%s:\n", ok);
        xg_emit("       movl %%edx, IMP_HEAPNEXT(%%rip)\n");
        xg_emit("       bswap %%ecx\n       movl %%ecx, %s(%%rip)\n", d->label);
        xg_emit("       bswap %%edx\n       movl %%edx, %s+4(%%rip)\n", d->label);
        break;
    }
    case ST_FREE: {
        xdecl_t *d = xg_find(s->name);
        if (!d || d->kind != XK_ARRADDR || !d->heap) break;   /* not a heap block: nothing to give back */
        char skip[32];
        snprintf(skip, sizeof skip, ".Lfr%d", codelabel_counter++);
        /* The heap is a bump pointer, so the block is reclaimed only when it is the topmost
         * one (its end is the current next-free); any other free leaves the heap alone, as
         * the 2900 emitter does. */
        xg_emit("       movl %s+4(%%rip), %%eax\n       bswap %%eax\n", d->label);
        xg_emit("       cmpl IMP_HEAPNEXT(%%rip), %%eax\n       jne %s\n", skip);
        xg_emit("       movl %s(%%rip), %%eax\n       bswap %%eax\n", d->label);
        xg_emit("       movl %%eax, IMP_HEAPNEXT(%%rip)\n");
        xg_emit("%s:\n", skip);
        /* the block is gone either way: clearing the cells makes a later use halt in
         * xg_heap_base instead of reading memory that may since have been reallocated */
        xg_emit("       movl $0, %s(%%rip)\n       movl $0, %s+4(%%rip)\n", d->label, d->label);
        break;
    }
    case ST_CONST:
    case ST_ROUTINE:
        break;
    default:
        xg_error(cur_line, "statement kind %d is not supported on x86", (int)s->kind);
        break;
    }
}

/* ---- program emission ------------------------------------------------- */

static void xg_emit_routine(stmt_t *r) {
    snprintf(xg_routine, sizeof xg_routine, "%s", r->name);
    xg_nbinds = 0;   /* name bindings are per activation of the routine */
    xg_nevhs = 0;    /* so are the %ON %EVENT handlers: a call starts a fresh activation */
    {
        char seen[1024][MAX_IDENT]; int nseen = 0;
        xg_reentrant = xg_body_calls(r->body, r->name, 0, seen, &nseen);
    }
    xg_nfskip = 0;
    if (xg_reentrant) xg_collect_fskip(r->body);
    xg_naddrtaken = 0;
    if (xg_reentrant) xg_addr_stmts(r->body);
    xg_emit("       .balign 4\n");
    xg_emit("%s:\n", r->name);
    /* A routine the program can re-enter shares its static locals across activations, so
     * keep the outer activation's cells on the machine stack (imp8004's EXPOP/CANAME cycle
     * corrupted ASLIST/TWSPHEAD without this).  The frame is saved before the new
     * activation's parameters overwrite the cells and restored on every return. */
    if (xg_reentrant) xg_frame_op(xg_save_locals);
    static const char *argreg32[] = {"%edi", "%esi", "%edx", "%ecx", "%r8d", "%r9d"};
    static const char *argreg64[] = {"%rdi", "%rsi", "%rdx", "%rcx", "%r8", "%r9"};
    int reg = 0;
    for (stmt_t *d = r->body; d && d->kind == ST_DECL && d->is_param; d = d->next) {
        xdecl_t *cell = xg_find_in(d->name, r->name);
        if (!cell) continue;
        /* only value parameters occupy registers; the caller counts them the same way */
        if (strcmp(d->type, "%PARAM") == 0 || strcmp(d->type, "%LONGPARAM") == 0 ||
            strcmp(d->type, "%REALPARAM") == 0) {
            if (reg < 6) {
                if (strcmp(d->type, "%LONGPARAM") == 0 || strcmp(d->type, "%REALPARAM") == 0)
                    xg_emit("       movq %s, %%rax\n", argreg64[reg]);
                else xg_emit("       movl %s, %%eax\n", argreg32[reg]);
                if (cell->real) xg_emit("       movq %%rax, %s(%%rip)\n", cell->label);
                else xg_store(cell->label, cell->size);
            }
            reg++;
        }
    }
    xg_gen_list(r->body);
    xg_emit_return();
    xg_reentrant = 0;
    xg_routine[0] = '\0';
}

typedef struct { char name[MAX_IDENT]; } xstub_t;
static xstub_t xg_stubs[512];
static int xg_nstubs = 0;

static int xg_stub_seen(const char *n) {
    for (int i = 0; i < xg_nstubs; i++) if (strcmp(xg_stubs[i].name, n) == 0) return 1;
    return 0;
}

static void xg_scan_calls_expr(expr_t *e);

static void xg_maybe_stub(const char *n) {
    if (xg_nstubs >= 512 || !n[0]) return;
    if (xg_is_routine(n) || xg_find(n) || xg_stub_seen(n)) return;
    if (!strcmp(n, "WRITE") || !strcmp(n, "NEWLINE") || !strcmp(n, "PRINTSTRING") ||
        !strcmp(n, "SPACES") || !strcmp(n, "LPUT"))
        return;   /* provided by the emitted runtime, not a stub */
    if (!strcasecmp(n, "READSYMBOL") || !strcasecmp(n, "READLINE"))
        return;   /* ditto: the input natives below */
    if (!strcasecmp(n, "CPUTIME") || !strcasecmp(n, "COMREG") || !strcasecmp(n, "IOCP") ||
        !strcasecmp(n, "NL"))
        return;   /* system services the host provides itself */
    if (!strcasecmp(n, "ADDR") || !strcasecmp(n, "INTEGER") || !strcasecmp(n, "BYTE") ||
        !strcasecmp(n, "LENGTH") || !strcasecmp(n, "TOSTRING") || !strcasecmp(n, "STRING") ||
        !strcasecmp(n, "RECORD") || !strcasecmp(n, "LONGLONGREAL"))
        return;
    if (xg_find(n)) return;
    xfield_t f;
    if (xg_field_path(n, &f, 0)) return;
    snprintf(xg_stubs[xg_nstubs++].name, MAX_IDENT, "%s", n);
}

static void xg_scan_calls_list(stmt_t *list) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_CALL) xg_maybe_stub(s->name);
        xg_scan_calls_expr(&s->rhs);
        xg_scan_calls_expr(&s->index);
        xg_scan_calls_expr(&s->limit);
        xg_scan_calls_expr(&s->until);
        for (int i = 0; i < s->ncargs; i++) xg_scan_calls_expr(&s->cargs[i]);
        xg_scan_calls_list(s->thenp);
        xg_scan_calls_list(s->elsesp);
        xg_scan_calls_list(s->body);
    }
}

static void xg_scan_calls_expr(expr_t *e) {
    if (!e) return;
    if (e->kind == EX_CALL) {
        xg_maybe_stub(e->name);
        for (int i = 0; i < e->nargs; i++) xg_scan_calls_expr(&e->args[i]);
        if (e->fidx) xg_scan_calls_expr(e->fidx);
    } else if (e->kind == EX_BINOP) {
        xg_scan_calls_expr(e->left);
        xg_scan_calls_expr(e->right);
    } else if (e->kind == EX_RESOLVE) {
        xg_scan_calls_expr(e->left);
        xg_scan_calls_expr(e->more);
        for (int i = 0; i < e->nargs; i++) xg_scan_calls_expr(&e->args[i]);
    }
}

static void xg_emit_runtime(void) {
    xg_emit("       .text\n");
    xg_emit("       .globl WRITE\n");
    xg_emit("WRITE:\n");
    xg_emit("       pushq %%rbp\n       movq %%rsp, %%rbp\n       pushq %%rbx\n       subq $64, %%rsp\n");
    /* the field width, kept clear of the digit buffer at -16(%rbp), which grows down
     * to -28; the manual's second parameter is the number of positions to use */
    xg_emit("       movl %%esi, -48(%%rbp)\n");
    xg_emit("       movl %%edi, %%eax\n");
    xg_emit("       leaq -16(%%rbp), %%rbx\n");
    xg_emit("       movq %%rbx, %%rdi\n");
    xg_emit("       xorl %%r9d, %%r9d\n");
    xg_emit("       testl %%eax, %%eax\n       jns .Lwr_pos\n");
    xg_emit("       negl %%eax\n       movl $1, %%r9d\n");
    xg_emit(".Lwr_pos:\n");
    xg_emit("       movl $10, %%ecx\n       xorl %%r8d, %%r8d\n");
    xg_emit(".Lwr_loop:\n");
    xg_emit("       xorl %%edx, %%edx\n       divl %%ecx\n");
    xg_emit("       addl $48, %%edx\n       decq %%rdi\n       movb %%dl, (%%rdi)\n");
    xg_emit("       incl %%r8d\n       testl %%eax, %%eax\n       jne .Lwr_loop\n");
    xg_emit("       testl %%r9d, %%r9d\n       je .Lwr_nosign\n");
    xg_emit("       decq %%rdi\n       movb $45, (%%rdi)\n       incl %%r8d\n");
    xg_emit(".Lwr_nosign:\n");
    /* right-justify in the field: pad on the left with spaces.  A value that needs more
     * positions than the field uses them all, and a width of 0 pads nothing. */
    xg_emit("       movl -48(%%rbp), %%eax\n       subl %%r8d, %%eax\n       jle .Lwr_emit\n");
    xg_emit("       movl %%eax, %%r10d\n       pushq %%rdi\n");
    xg_emit(".Lwr_pad:\n");
    xg_emit("       subq $8, %%rsp\n       movb $32, (%%rsp)\n");
    xg_emit("       movq %%rsp, %%rsi\n       movl $1, %%edx\n       movl $1, %%edi\n");
    xg_emit("       movl $1, %%eax\n       syscall\n       addq $8, %%rsp\n");
    xg_emit("       decl %%r10d\n       jne .Lwr_pad\n");
    xg_emit("       popq %%rdi\n");
    xg_emit(".Lwr_emit:\n");
    xg_emit("       movq %%rdi, %%rsi\n       movl %%r8d, %%edx\n");
    xg_emit("       movl $1, %%edi\n       movl $1, %%eax\n       syscall\n");
    xg_emit("       addq $64, %%rsp\n       popq %%rbx\n       popq %%rbp\n       ret\n");
    xg_emit("       .globl NEWLINE\n");
    xg_emit("NEWLINE:\n");
    xg_emit("       subq $8, %%rsp\n       movb $10, (%%rsp)\n");
    xg_emit("       movq %%rsp, %%rsi\n       movl $1, %%edx\n       movl $1, %%edi\n");
    xg_emit("       movl $1, %%eax\n       syscall\n       addq $8, %%rsp\n       ret\n");
    xg_emit("       .globl PRINTSTRING\n");
    xg_emit("PRINTSTRING:\n");
    xg_emit("       pushq %%rbx\n       pushq %%r12\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movl %%edi, %%eax\n");
    /* the header is (length << 8) | 0x1A, the encoding IMPSETLEN and the literal
     * descriptors use, so the length is the second byte -- reading the top byte printed
     * zero bytes for every string */
    xg_emit("       movl (%%rbx,%%rax), %%ecx\n       bswap %%ecx\n       shrl $8, %%ecx\n       andl $0xFF, %%ecx\n");
    xg_emit("       movl %%ecx, %%r12d\n");
    xg_emit("       addl $4, %%eax\n");
    xg_emit("       leaq (%%rbx,%%rax), %%rsi\n");
    xg_emit("       movl %%r12d, %%edx\n       movl $1, %%edi\n       movl $1, %%eax\n       syscall\n");
    xg_emit("       popq %%r12\n       popq %%rbx\n       ret\n");
    xg_emit("       .globl SPACES\n");
    xg_emit("SPACES:\n");
    xg_emit("       pushq %%rbx\n       movl %%edi, %%ebx\n");
    xg_emit(".Lsp_loop:\n");
    xg_emit("       testl %%ebx, %%ebx\n       jle .Lsp_done\n");
    xg_emit("       subq $8, %%rsp\n       movb $32, (%%rsp)\n");
    xg_emit("       movq %%rsp, %%rsi\n       movl $1, %%edx\n       movl $1, %%edi\n");
    xg_emit("       movl $1, %%eax\n       syscall\n       addq $8, %%rsp\n");
    xg_emit("       decl %%ebx\n       jmp .Lsp_loop\n");
    xg_emit(".Lsp_done:\n       popq %%rbx\n       ret\n");

    /* --- string helpers. Addresses are base-relative offsets.
     * A descriptor is: header word (length in the top byte), then characters. */
    xg_emit("IMPSTRLEN:\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rcx, %%rdi\n");
    xg_emit("       movl (%%rdi), %%eax\n       bswap %%eax\n       shrl $8, %%eax\n       andl $0xFF, %%eax\n       ret\n");
    xg_emit("IMPSCPYC:\n");
    xg_emit("       movl $255, %%edx\n");
    xg_emit("IMPSCPY:\n");
    /* edi=dst, esi=src, edx=cap; returns the copied length in eax */
    xg_emit("       pushq %%rbx\n       pushq %%r12\n       pushq %%r13\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rbx, %%rdi\n");
    xg_emit("       movslq %%esi, %%rsi\n       addq %%rbx, %%rsi\n");
    xg_emit("       movl (%%rsi), %%eax\n       bswap %%eax\n       shrl $8, %%eax\n       andl $0xFF, %%eax\n");
    xg_emit("       cmpl %%edx, %%eax\n       jle .Lsc_n\n       movl %%edx, %%eax\n");
    xg_emit(".Lsc_n:\n");
    xg_emit("       movl %%eax, %%r12d\n");
    xg_emit("       movl %%eax, %%r13d\n       shll $8, %%r13d\n       orl $0x1A, %%r13d\n");
    xg_emit("       bswap %%r13d\n       movl %%r13d, (%%rdi)\n");
    xg_emit("       xorl %%r9d, %%r9d\n");
    xg_emit(".Lsc_loop:\n");
    xg_emit("       cmpl %%r12d, %%r9d\n       jge .Lsc_done\n");
    xg_emit("       movzbl 4(%%rsi,%%r9), %%r10d\n");
    xg_emit("       movb %%r10b, 4(%%rdi,%%r9)\n");
    xg_emit("       incl %%r9d\n       jmp .Lsc_loop\n");
    xg_emit(".Lsc_done:\n");
    xg_emit("       movl %%r12d, %%eax\n");
    xg_emit("       popq %%r13\n       popq %%r12\n       popq %%rbx\n       ret\n");
    xg_emit("IMPSCAT:\n");
    /* edi=dst (already holding some text), esi=src */
    xg_emit("       pushq %%rbx\n       pushq %%r12\n       pushq %%r13\n       pushq %%r14\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rbx, %%rdi\n");
    xg_emit("       movslq %%esi, %%rsi\n       addq %%rbx, %%rsi\n");
    xg_emit("       movl (%%rdi), %%eax\n       bswap %%eax\n       shrl $8, %%eax\n       andl $0xFF, %%eax\n");
    xg_emit("       movl %%eax, %%r12d\n");                     /* dst length */
    xg_emit("       movl (%%rsi), %%eax\n       bswap %%eax\n       shrl $8, %%eax\n       andl $0xFF, %%eax\n");
    xg_emit("       movl %%eax, %%r13d\n");                     /* src length */
    xg_emit("       addl %%r12d, %%r13d\n");
    xg_emit("       cmpl $255, %%r13d\n       jle .Lca_n\n       movl $255, %%r13d\n");
    xg_emit(".Lca_n:\n");
    xg_emit("       xorl %%r9d, %%r9d\n");
    xg_emit(".Lca_loop:\n");
    xg_emit("       movl %%r12d, %%eax\n       addl %%r9d, %%eax\n");
    xg_emit("       cmpl %%r13d, %%eax\n       jge .Lca_done\n");
    xg_emit("       movzbl 4(%%rsi,%%r9), %%r10d\n");
    xg_emit("       movl %%r12d, %%r11d\n       addl %%r9d, %%r11d\n");
    xg_emit("       movb %%r10b, 4(%%rdi,%%r11)\n");
    xg_emit("       incl %%r9d\n       jmp .Lca_loop\n");
    xg_emit(".Lca_done:\n");
    xg_emit("       movl %%r13d, %%r14d\n       shll $8, %%r14d\n       orl $0x1A, %%r14d\n");
    xg_emit("       bswap %%r14d\n       movl %%r14d, (%%rdi)\n");
    xg_emit("       movl %%r13d, %%eax\n");
    xg_emit("       popq %%r14\n       popq %%r13\n       popq %%r12\n       popq %%rbx\n       ret\n");
    /* IMPZERO(dst, count): fill COUNT bytes at DST with zeros (record '= 0') */
    xg_emit("IMPZERO:\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rcx, %%rdi\n");
    xg_emit("       xorl %%eax, %%eax\n");
    xg_emit(".Lz_loop:\n       testl %%esi, %%esi\n       jle .Lz_done\n");
    xg_emit("       movb %%al, (%%rdi)\n       incq %%rdi\n       decl %%esi\n       jmp .Lz_loop\n");
    xg_emit(".Lz_done:\n       ret\n");
    /* IMPSCMP(a, b) / IMPSCMPI(a, b): 0 when equal */
    xg_emit("IMPSCMPI:\n       movl $1, %%edx\n       jmp IMPSCMPN\n");
    xg_emit("IMPSCMP:\n       xorl %%edx, %%edx\n");
    xg_emit("IMPSCMPN:\n");
    xg_emit("       pushq %%rbx\n       pushq %%r12\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rbx, %%rdi\n");
    xg_emit("       movslq %%esi, %%rsi\n       addq %%rbx, %%rsi\n");
    xg_emit("       movl (%%rdi), %%eax\n       bswap %%eax\n       shrl $8, %%eax\n       andl $0xFF, %%eax\n");
    xg_emit("       movl %%eax, %%r8d\n");
    xg_emit("       movl (%%rsi), %%eax\n       bswap %%eax\n       shrl $8, %%eax\n       andl $0xFF, %%eax\n");
    xg_emit("       cmpl %%r8d, %%eax\n       jne .Lcm_diff\n");
    xg_emit("       xorl %%r9d, %%r9d\n");
    xg_emit(".Lcm_loop:\n");
    xg_emit("       cmpl %%r8d, %%r9d\n       jge .Lcm_same\n");
    xg_emit("       movzbl 4(%%rdi,%%r9), %%r10d\n");
    xg_emit("       movzbl 4(%%rsi,%%r9), %%r11d\n");
    xg_emit("       testl %%edx, %%edx\n       je .Lcm_cmp\n");
    xg_emit("       cmpl $65, %%r10d\n       jl .Lcm_a2\n       cmpl $90, %%r10d\n       jg .Lcm_a2\n       addl $32, %%r10d\n");
    xg_emit(".Lcm_a2:\n");
    xg_emit("       cmpl $65, %%r11d\n       jl .Lcm_cmp\n       cmpl $90, %%r11d\n       jg .Lcm_cmp\n       addl $32, %%r11d\n");
    xg_emit(".Lcm_cmp:\n");
    xg_emit("       cmpl %%r11d, %%r10d\n       jne .Lcm_diff\n");
    xg_emit("       incl %%r9d\n       jmp .Lcm_loop\n");
    xg_emit(".Lcm_same:\n       xorl %%eax, %%eax\n       jmp .Lcm_out\n");
    xg_emit(".Lcm_diff:\n       movl $1, %%eax\n");
    xg_emit(".Lcm_out:\n       popq %%r12\n       popq %%rbx\n       ret\n");
    /* IMPSCMPO(a, b): -1, 0 or 1 as string a orders before, with or after b.  IMPSCMP only
     * reports equality, and ordering compares the characters, then the shorter string first. */
    xg_emit("IMPSCMPO:\n");
    xg_emit("       pushq %%rbx\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rbx, %%rdi\n");
    xg_emit("       movslq %%esi, %%rsi\n       addq %%rbx, %%rsi\n");
    xg_emit("       movl (%%rdi), %%eax\n       bswap %%eax\n       shrl $8, %%eax\n       andl $0xFF, %%eax\n");
    xg_emit("       movl %%eax, %%r8d\n");
    xg_emit("       movl (%%rsi), %%eax\n       bswap %%eax\n       shrl $8, %%eax\n       andl $0xFF, %%eax\n");
    xg_emit("       movl %%eax, %%r9d\n");
    xg_emit("       movl %%r8d, %%ecx\n       cmpl %%r9d, %%ecx\n       jle .Lco_min\n       movl %%r9d, %%ecx\n");
    xg_emit(".Lco_min:\n       xorl %%r10d, %%r10d\n");
    xg_emit(".Lco_loop:\n       cmpl %%ecx, %%r10d\n       jge .Lco_len\n");
    xg_emit("       movzbl 4(%%rdi,%%r10), %%r11d\n       movzbl 4(%%rsi,%%r10), %%edx\n");
    xg_emit("       cmpl %%edx, %%r11d\n       jl .Lco_less\n       jg .Lco_more\n");
    xg_emit("       incl %%r10d\n       jmp .Lco_loop\n");
    xg_emit(".Lco_len:\n       cmpl %%r9d, %%r8d\n       jl .Lco_less\n       jg .Lco_more\n");
    xg_emit("       xorl %%eax, %%eax\n       jmp .Lco_out\n");
    xg_emit(".Lco_less:\n       movl $-1, %%eax\n       jmp .Lco_out\n");
    xg_emit(".Lco_more:\n       movl $1, %%eax\n");
    xg_emit(".Lco_out:\n       popq %%rbx\n       ret\n");
    /* IMPSTOSTR(dst, value, cap): the characters of a value, high byte first,
     * with the leading zero bytes of the 2900 word dropped (66 gives "B"). */
    xg_emit("IMPSTOSTR:\n");
    xg_emit("       pushq %%rbx\n       pushq %%r12\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rbx, %%rdi\n");
    xg_emit("       movl %%esi, %%eax\n");
    xg_emit("       movl $1, %%r12d\n");
    xg_emit("       cmpl $0x100, %%eax\n       jb .Lts_have\n");
    xg_emit("       incl %%r12d\n       cmpl $0x10000, %%eax\n       jb .Lts_have\n");
    xg_emit("       incl %%r12d\n       cmpl $0x1000000, %%eax\n       jb .Lts_have\n");
    xg_emit("       incl %%r12d\n");
    xg_emit(".Lts_have:\n");
    xg_emit("       movl $4, %%ecx\n       subl %%r12d, %%ecx\n       shll $3, %%ecx\n");
    xg_emit("       shll %%cl, %%eax\n");          /* the significant bytes at the top */
    xg_emit("       movl %%r12d, %%r11d\n       shll $8, %%r11d\n       orl $0x1A, %%r11d\n");
    xg_emit("       bswap %%r11d\n       movl %%r11d, (%%rdi)\n");
    xg_emit("       xorl %%r9d, %%r9d\n");
    xg_emit(".Lts_loop:\n");
    xg_emit("       cmpl %%r12d, %%r9d\n       jge .Lts_done\n");
    xg_emit("       movl %%eax, %%r10d\n       shrl $24, %%r10d\n");
    xg_emit("       movb %%r10b, 4(%%rdi,%%r9)\n");
    xg_emit("       shll $8, %%eax\n       incl %%r9d\n       jmp .Lts_loop\n");
    xg_emit(".Lts_done:\n       movl %%r12d, %%eax\n");
    xg_emit("       popq %%r12\n       popq %%rbx\n       ret\n");
    /* IMPFROMCNT(dst, addr, cap): a counted string at addr, chars from addr+1 */
    xg_emit("IMPFROMCNT:\n");
    xg_emit("       pushq %%rbx\n       pushq %%r12\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rbx, %%rdi\n");
    xg_emit("       movslq %%esi, %%rsi\n       addq %%rbx, %%rsi\n");
    xg_emit("       movzbl (%%rsi), %%eax\n");
    xg_emit("       cmpl %%edx, %%eax\n       jle .Lfc_n\n       movl %%edx, %%eax\n");
    xg_emit(".Lfc_n:\n");
    xg_emit("       movl %%eax, %%r12d\n");
    xg_emit("       movl %%eax, %%r11d\n       shll $8, %%r11d\n       orl $0x1A, %%r11d\n");
    xg_emit("       bswap %%r11d\n       movl %%r11d, (%%rdi)\n");
    xg_emit("       xorl %%r9d, %%r9d\n");
    xg_emit(".Lfc_loop:\n");
    xg_emit("       cmpl %%r12d, %%r9d\n       jge .Lfc_done\n");
    xg_emit("       movzbl 1(%%rsi,%%r9), %%r10d\n");
    xg_emit("       movb %%r10b, 4(%%rdi,%%r9)\n");
    xg_emit("       incl %%r9d\n       jmp .Lfc_loop\n");
    xg_emit(".Lfc_done:\n       movl %%r12d, %%eax\n");
    xg_emit("       popq %%r12\n       popq %%rbx\n       ret\n");
    /* IMPTOCNT(addr, src): write a counted string at addr from a descriptor */
    xg_emit("IMPTOCNT:\n");
    xg_emit("       pushq %%rbx\n       pushq %%r12\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rbx, %%rdi\n");
    xg_emit("       movslq %%esi, %%rsi\n       addq %%rbx, %%rsi\n");
    xg_emit("       movl (%%rsi), %%eax\n       bswap %%eax\n       shrl $8, %%eax\n       andl $0xFF, %%eax\n");
    xg_emit("       movl %%eax, %%r12d\n");
    /* A counted string has its count FIRST, then the text (STRING(addr) reads it that way in
     * IMPFROMCNT, and the 2900 does too).  This used to write the text and then the count,
     * so imp8004's diagnostic tables got names with no length byte. */
    xg_emit("       movb %%r12b, (%%rdi)\n");
    xg_emit("       xorl %%r9d, %%r9d\n");
    xg_emit(".Ltc_loop:\n");
    xg_emit("       cmpl %%r12d, %%r9d\n       jge .Ltc_done\n");
    xg_emit("       movzbl 4(%%rsi,%%r9), %%r10d\n");
    xg_emit("       movb %%r10b, 1(%%rdi,%%r9)\n");
    xg_emit("       incl %%r9d\n       jmp .Ltc_loop\n");
    xg_emit(".Ltc_done:\n");
    xg_emit("       popq %%r12\n       popq %%rbx\n       ret\n");
    /* IMPSETLEN(addr, n): set the header length, keeping the text */
    xg_emit("IMPSETLEN:\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rcx, %%rdi\n");
    xg_emit("       movl %%edx, %%eax\n       shll $8, %%eax\n       orl $0x1A, %%eax\n");
    xg_emit("       bswap %%eax\n       movl %%eax, (%%rdi)\n       ret\n");
    /* IMPIOCP(code, record): order 15 prints a counted record to standard output, which is
     * how imp8004 lists a source line.  The record's first byte is its total length, of which
     * the first eight bytes are the header, so the text is (length - 8) bytes from +8.  imp8004's
     * GET LINE stores the line terminator at TLINE(LL), offset = length from the record base (one
     * past that nominal range), so print length-7 bytes to include it.  Any other order is accepted
     * and does nothing. */
    xg_emit("IMPIOCP:\n");
    xg_emit("       cmpl $15, %%edi\n       jne .Lio_done\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%r11\n");
    xg_emit("       movslq %%esi, %%rsi\n       addq %%rsi, %%r11\n");
    xg_emit("       movzbl (%%r11), %%edx\n       subl $7, %%edx\n       jle .Lio_done\n");
    xg_emit("       leaq 8(%%r11), %%rsi\n       movl $1, %%edi\n       movl $1, %%eax\n       syscall\n");
    xg_emit(".Lio_done:\n       ret\n");
    /* IMPGETC: one byte of standard input in %eax, or -1 at end of input.  Reading a byte at
     * a time keeps the input natives unbuffered, like the output ones: a program that reads
     * a symbol may still be interrupted before the next one is wanted. */
    xg_emit("IMPGETC:\n");
    xg_emit("       subq $8, %%rsp\n");
    xg_emit("       movq %%rsp, %%rsi\n       movl $1, %%edx\n");
    xg_emit("       xorl %%edi, %%edi\n       xorl %%eax, %%eax\n       syscall\n");
    xg_emit("       testq %%rax, %%rax\n       jz .Lgc_eof\n");
    xg_emit("       movzbl (%%rsp), %%eax\n       addq $8, %%rsp\n       ret\n");
    xg_emit(".Lgc_eof:\n");
    /* Word 30 of the register map says standard input is exhausted.  imp8004 reads its own
     * source a character at a time and would otherwise keep seeing the newline that
     * end-of-input returns, analysing blank lines until its workfile fills, so its reader
     * watches this word and stops there. */
    xg_emit("       movl $1, IMP_CREG+120(%%rip)\n");
    xg_emit("       movl $-1, %%eax\n       addq $8, %%rsp\n       ret\n");
    /* READSYMBOL(dst, cap): skip blanks, tabs and newlines, then take characters up to the
     * next blank or newline.  READLINE(dst, cap): take the rest of the line, dropping the
     * newline and a carriage return before it.  Both stop at cap characters and then set the
     * descriptor's length with IMPSETLEN. */
    xg_emit("IMPREADSYMBOL:\n");
    xg_emit("       pushq %%rbx\n       pushq %%r12\n       pushq %%r13\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rdi, %%rbx\n");
    xg_emit("       xorl %%r12d, %%r12d\n       movl %%esi, %%r13d\n");
    xg_emit(".Lrs_skip:\n");
    xg_emit("       call IMPGETC\n");
    xg_emit("       cmpl $-1, %%eax\n       je .Lrs_done\n");
    xg_emit("       cmpl $32, %%eax\n       je .Lrs_skip\n");
    xg_emit("       cmpl $9, %%eax\n       je .Lrs_skip\n");
    xg_emit("       cmpl $10, %%eax\n       je .Lrs_skip\n");
    xg_emit("       cmpl $13, %%eax\n       je .Lrs_skip\n");
    xg_emit(".Lrs_copy:\n");
    xg_emit("       cmpl %%r13d, %%r12d\n       jl .Lrs_store\n");
    /* full: the rest of the symbol is read and dropped, so the next read starts after it */
    xg_emit(".Lrs_drain:\n");
    xg_emit("       call IMPGETC\n");
    xg_emit("       cmpl $-1, %%eax\n       je .Lrs_done\n");
    xg_emit("       cmpl $32, %%eax\n       je .Lrs_done\n");
    xg_emit("       cmpl $9, %%eax\n       je .Lrs_done\n");
    xg_emit("       cmpl $10, %%eax\n       je .Lrs_done\n");
    xg_emit("       cmpl $13, %%eax\n       je .Lrs_done\n");
    xg_emit("       jmp .Lrs_drain\n");
    xg_emit(".Lrs_store:\n");
    xg_emit("       movb %%al, 4(%%rbx,%%r12)\n       incl %%r12d\n");
    xg_emit("       call IMPGETC\n");
    xg_emit("       cmpl $-1, %%eax\n       je .Lrs_done\n");
    xg_emit("       cmpl $32, %%eax\n       je .Lrs_done\n");
    xg_emit("       cmpl $9, %%eax\n       je .Lrs_done\n");
    xg_emit("       cmpl $10, %%eax\n       je .Lrs_done\n");
    xg_emit("       cmpl $13, %%eax\n       je .Lrs_done\n");
    xg_emit("       jmp .Lrs_copy\n");
    xg_emit(".Lrs_done:\n");
    xg_emit("       movl %%r12d, %%edx\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rax\n");
    xg_emit("       movq %%rbx, %%rdi\n       subq %%rax, %%rdi\n");
    xg_emit("       call IMPSETLEN\n");
    xg_emit("       popq %%r13\n       popq %%r12\n       popq %%rbx\n       ret\n");
    xg_emit("IMPREADLINE:\n");
    xg_emit("       pushq %%rbx\n       pushq %%r12\n       pushq %%r13\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rdi, %%rbx\n");
    xg_emit("       xorl %%r12d, %%r12d\n       movl %%esi, %%r13d\n");
    xg_emit(".Lrl_copy:\n");
    xg_emit("       call IMPGETC\n");
    xg_emit("       cmpl $-1, %%eax\n       je .Lrl_cr\n");
    xg_emit("       cmpl $10, %%eax\n       je .Lrl_cr\n");
    xg_emit("       cmpl %%r13d, %%r12d\n       jge .Lrl_copy\n");   /* full: read on, discard */
    xg_emit("       movb %%al, 4(%%rbx,%%r12)\n       incl %%r12d\n       jmp .Lrl_copy\n");
    xg_emit(".Lrl_cr:\n");
    xg_emit("       testl %%r12d, %%r12d\n       jz .Lrl_done\n");
    xg_emit("       cmpb $13, 3(%%rbx,%%r12)\n       jne .Lrl_done\n");
    xg_emit("       decl %%r12d\n");
    xg_emit(".Lrl_done:\n");
    xg_emit("       movl %%r12d, %%edx\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rax\n");
    xg_emit("       movq %%rbx, %%rdi\n       subq %%rax, %%rdi\n");
    xg_emit("       call IMPSETLEN\n");
    xg_emit("       popq %%r13\n       popq %%r12\n       popq %%rbx\n       ret\n");
    /* CPUTIME: process CPU time in centiseconds (10 ms, the unit the emulator stub uses for
     * the same function), from clock_gettime(CLOCK_PROCESS_CPUTIME_ID).  Monotonic, so two
     * readings never go backwards; a failing syscall leaves 0. */
    xg_emit("CPUTIME:\n");
    xg_emit("       subq $16, %%rsp\n");
    xg_emit("       movq $0, (%%rsp)\n       movq $0, 8(%%rsp)\n");
    xg_emit("       movl $2, %%edi\n       movq %%rsp, %%rsi\n       movl $228, %%eax\n");
    xg_emit("       syscall\n");
    xg_emit("       movq (%%rsp), %%r8\n");            /* seconds */
    xg_emit("       movq 8(%%rsp), %%rax\n");          /* nanoseconds */
    xg_emit("       xorl %%edx, %%edx\n       movl $10000000, %%ecx\n       divq %%rcx\n");
    xg_emit("       imulq $100, %%r8, %%r8\n       addq %%r8, %%rax\n");
    xg_emit("       addq $16, %%rsp\n       ret\n");
    /* IMPCOPY(dst, src, bytes) */
    xg_emit("IMPCOPY:\n");
    xg_emit("       pushq %%rbx\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movslq %%edi, %%rdi\n       addq %%rbx, %%rdi\n");
    xg_emit("       movslq %%esi, %%rsi\n       addq %%rbx, %%rsi\n");
    xg_emit("       xorl %%r9d, %%r9d\n");
    xg_emit(".Lcp_loop:\n");
    xg_emit("       cmpl %%edx, %%r9d\n       jge .Lcp_done\n");
    xg_emit("       movzbl (%%rsi,%%r9), %%eax\n       movb %%al, (%%rdi,%%r9)\n");
    xg_emit("       incl %%r9d\n       jmp .Lcp_loop\n");
    xg_emit(".Lcp_done:\n       popq %%rbx\n       ret\n");
    /* IMPRESOLVE(src, delim, dstA, dstB, capA, capB) -> 1 when the delimiter was found.
     * dstA takes the text before it, dstB the text after it.  dstB is filled first, so a
     * piece that is the source itself can also be a destination. */
    xg_emit("IMPRESOLVE:\n");
    xg_emit("       pushq %%rbx\n       pushq %%r12\n       pushq %%r13\n       pushq %%r14\n       pushq %%r15\n");
    xg_emit("       pushq %%rdx\n       pushq %%rcx\n");   /* dstA, dstB */
    xg_emit("       leaq .Limp80_base(%%rip), %%rbx\n");
    xg_emit("       movslq %%edi, %%r12\n       addq %%rbx, %%r12\n");
    xg_emit("       movslq %%esi, %%r13\n       addq %%rbx, %%r13\n");
    xg_emit("       movl (%%r12), %%eax\n       bswap %%eax\n       shrl $8, %%eax\n       andl $0xFF, %%eax\n       movl %%eax, %%r14d\n");
    xg_emit("       movl (%%r13), %%eax\n       bswap %%eax\n       shrl $8, %%eax\n       andl $0xFF, %%eax\n       movl %%eax, %%r15d\n");
    xg_emit("       testl %%r15d, %%r15d\n       jle .Lrs_fail\n");
    xg_emit("       movl %%r14d, %%r10d\n       subl %%r15d, %%r10d\n       incl %%r10d\n");
    xg_emit("       testl %%r10d, %%r10d\n       jle .Lrs_fail\n");
    xg_emit("       xorl %%r11d, %%r11d\n");
    xg_emit(".Lrs_outer:\n");
    xg_emit("       cmpl %%r10d, %%r11d\n       jge .Lrs_fail\n");
    xg_emit("       xorl %%ecx, %%ecx\n");
    xg_emit(".Lrs_cmp:\n");
    xg_emit("       cmpl %%r15d, %%ecx\n       jge .Lrs_hit\n");
    xg_emit("       movl %%r11d, %%eax\n       addl %%ecx, %%eax\n");
    xg_emit("       movzbl 4(%%r12,%%rax), %%edx\n");
    xg_emit("       movzbl 4(%%r13,%%rcx), %%eax\n");
    xg_emit("       cmpl %%eax, %%edx\n       jne .Lrs_next\n");
    xg_emit("       incl %%ecx\n       jmp .Lrs_cmp\n");
    xg_emit(".Lrs_next:\n       incl %%r11d\n       jmp .Lrs_outer\n");
    xg_emit(".Lrs_hit:\n");
    xg_emit("       movl %%r11d, %%r10d\n");       /* i: where the delimiter starts */
    xg_emit("       movl %%r10d, %%esi\n       addl %%r15d, %%esi\n");
    xg_emit("       movl %%r14d, %%edi\n       subl %%esi, %%edi\n");
    xg_emit("       movl (%%rsp), %%edx\n       movl %%r9d, %%ecx\n");
    xg_emit("       call .Lrscopy\n");
    xg_emit("       xorl %%esi, %%esi\n       movl %%r10d, %%edi\n");
    xg_emit("       movl 8(%%rsp), %%edx\n       movl %%r8d, %%ecx\n");
    xg_emit("       call .Lrscopy\n");
    xg_emit("       movl $1, %%eax\n       jmp .Lrs_out\n");
    xg_emit(".Lrs_fail:\n       xorl %%eax, %%eax\n");
    xg_emit(".Lrs_out:\n");
    xg_emit("       popq %%rcx\n       popq %%rdx\n");
    xg_emit("       popq %%r15\n       popq %%r14\n       popq %%r13\n       popq %%r12\n       popq %%rbx\n       ret\n");
    /* .Lrscopy: edx=dst, esi=start, edi=len, ecx=cap; keeps r8-r10 and r12-r15 */
    xg_emit(".Lrscopy:\n");
    xg_emit("       cmpl %%ecx, %%edi\n       jle .Lrsc_ok\n       movl %%ecx, %%edi\n");
    xg_emit(".Lrsc_ok:\n");
    xg_emit("       movslq %%edx, %%rdx\n       addq %%rbx, %%rdx\n");
    xg_emit("       movl %%edi, %%eax\n       shll $8, %%eax\n       orl $0x1A, %%eax\n");
    xg_emit("       bswap %%eax\n       movl %%eax, (%%rdx)\n");
    xg_emit("       xorl %%r11d, %%r11d\n");
    xg_emit(".Lrsc_loop:\n");
    xg_emit("       cmpl %%edi, %%r11d\n       jge .Lrsc_done\n");
    xg_emit("       movl %%esi, %%eax\n       addl %%r11d, %%eax\n");
    xg_emit("       movzbl 4(%%r12,%%rax), %%eax\n");
    xg_emit("       movb %%al, 4(%%rdx,%%r11)\n");
    xg_emit("       incl %%r11d\n       jmp .Lrsc_loop\n");
    xg_emit(".Lrsc_done:\n       ret\n");
    xg_emit(".Ldivzero:\n       movl $60, %%eax\n       movl $4, %%edi\n       syscall\n");
    for (int i = 0; i < xg_nstubs; i++) {
        xg_emit("%s:\n       ret\n", xg_stubs[i].name);
    }
}

static void xg_emit_array_init(stmt_t *list, const char *owner) {
    for (stmt_t *s = list; s; s = s->next) {
        if (s->kind == ST_CONST || s->kind == ST_DECL) {
            /* %CONST...ARRAYNAME A=addr / %CONSTRECORD(F)%NAME X=addr / %CONSTINTEGERNAME
             * X=addr: the address is an expression, so it is evaluated once at start and
             * stored in the name's cell. */
            xdecl_t *d = xg_find_in(s->name, owner);
            if (d && d->init_addr) {
                xg_gen_expr(&s->rhs);
                xg_store(d->label, 4);
            }
        }
        if (s->kind == ST_DECL && s->nvals > 0) {
            xdecl_t *d = xg_find_in(s->name, owner);
            if (d && d->kind != XK_RECORD) {
                for (int i = 0; i < s->nvals; i++) {
                    if (d->strarr >= 0) {
                        /* a string-literal array: each element names its descriptor */
                        if (d->strarr + i < xg_nextra) {
                            xg_emit("       leaq %s(%%rip), %%rax\n", xg_extra[d->strarr + i].label);
                            xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n       subq %%rcx, %%rax\n");
                            xg_emit("       bswap %%eax\n       movl %%eax, %s+%d(%%rip)\n", d->label, i * 4);
                        }
                        continue;
                    }
                    if (!s->vals) break;
                    xg_emit("       movl $%ld, %%eax\n", s->vals[i] & 0xFFFFFFFFL);
                    if (d->kind == XK_LONG) {
                        xg_emit("       movl $0, %s+%d(%%rip)\n", d->label, i * 8);
                        xg_emit("       bswap %%eax\n       movl %%eax, %s+%d(%%rip)\n", d->label, i * 8 + 4);
                    } else if (d->kind == XK_HALF) {
                        xg_emit("       rolw $8, %%ax\n       movw %%ax, %s+%d(%%rip)\n", d->label, i * 2);
                    } else if (d->kind == XK_BYTE) {
                        /* one byte per element, the width a %BYTEINTEGERARRAY is read at */
                        xg_emit("       movb $%ld, %s+%d(%%rip)\n", s->vals[i] & 0xFFL, d->label, i);
                    } else {
                        xg_emit("       bswap %%eax\n       movl %%eax, %s+%d(%%rip)\n", d->label, i * 4);
                    }
                }
            }
        }
        if (s->kind == ST_ROUTINE) xg_emit_array_init(s->body, s->name);
        else {
            xg_emit_array_init(s->thenp, owner);
            xg_emit_array_init(s->elsesp, owner);
            xg_emit_array_init(s->body, owner);
        }
    }
}

/* LPUT(type, len, serial, data): the bootstrap object record writer. It appends one record
 * to the file named by argv[1]:
 *   control (18): [type<<24|16][len][serial][data]                    16 bytes
 *   named   ( 1): [type<<24|n][serial][len][ data bytes ]             12 + 4*ceil(len/4)
 *   full    (40): [type<<24|n][serial][len][datatype][ data bytes ]   16 + 4*ceil(len/4)
 *   fill    (44): [type<<24|20][serial][4][size<<24|count][ the word ]  20 bytes
 * A type of 0 writes nothing. The header word is type << 24 | the record length in bytes,
 * the length taking the low 24 bits, and the data block is the raw bytes at the 2900
 * address, which are already the big-endian words. The record buffer is 262144 bytes, so a
 * data block is capped at 262128 of them. Running with no output path exits non-zero before
 * writing anything. */
static void xg_emit_lput(void) {
    /* Finalise the record stream: close the output file if LPUT opened one, so the last
     * record is not left to the kernel's process teardown. Called at the end of main and
     * on %STOP; with no file open (-1) it does nothing. */
    /* NL: the system function that answers the newline character's code.  A compiler reading
     * EBCDIC source compares every character with NL, so a zero answer never ends a line. */
    xg_emit("       .globl NL\n");
    xg_emit("NL:\n");
    xg_emit("       movl $%d, %%eax\n       ret\n", 10);
    xg_emit("IMPCLOSE:\n");
    xg_emit("       movl IMP_LPUTFD(%%rip), %%edi\n       cmpl $-1, %%edi\n       je .Lic_done\n");
    xg_emit("       movl $3, %%eax\n       syscall\n");        /* close(fd) */
    xg_emit("       movl $-1, IMP_LPUTFD(%%rip)\n");
    xg_emit(".Lic_done:\n");
    xg_emit("       ret\n");
    xg_emit("       .globl LPUT\n");
    xg_emit("LPUT:\n");
    xg_emit("       pushq %%rbx\n       pushq %%r12\n       pushq %%r13\n       pushq %%r14\n       pushq %%r15\n");
    xg_emit("       movl %%edi, %%r12d\n       movl %%esi, %%r13d\n       movl %%edx, %%r14d\n       movl %%ecx, %%r15d\n");
    xg_emit("       testl %%r12d, %%r12d\n       je .Llput_done\n");
    xg_emit("       cmpl $-1, IMP_LPUTFD(%%rip)\n       jne .Llput_ready\n");
    xg_emit("       cmpl $2, IMP_ARGC(%%rip)\n       jl .Llput_nofile\n");
    xg_emit("       movq IMP_ARGV(%%rip), %%rax\n       movq 8(%%rax), %%rdi\n");
    xg_emit("       movl $577, %%esi\n       movl $420, %%edx\n       movl $2, %%eax\n       syscall\n");
    xg_emit("       testq %%rax, %%rax\n       js .Llput_nofile\n");
    xg_emit("       movl %%eax, IMP_LPUTFD(%%rip)\n");
    xg_emit(".Llput_ready:\n");
    xg_emit("       leaq IMP_LREC(%%rip), %%rbx\n");
    xg_emit("       movl $0, (%%rbx)\n       movl $0, 4(%%rbx)\n       movl $0, 8(%%rbx)\n       movl $0, 12(%%rbx)\n");
    /* 18 (add to an address field) and 19 (relocate a word by an area's base) pass three plain
     * numbers, not a data block: P3 of a type 19 is the base AREA, so treating it as a pointer
     * recorded two bytes of whatever sat at that address instead. */
    xg_emit("       cmpl $18, %%r12d\n       je .Llput_ctl\n       cmpl $19, %%r12d\n       jne .Llput_data\n");
    xg_emit(".Llput_ctl:\n");
    /* control record: three payload words, in the caller's order */
    xg_emit("       movl %%r13d, %%eax\n       bswap %%eax\n       movl %%eax, 4(%%rbx)\n");
    xg_emit("       movl %%r14d, %%eax\n       bswap %%eax\n       movl %%eax, 8(%%rbx)\n");
    xg_emit("       movl %%r15d, %%eax\n       bswap %%eax\n       movl %%eax, 12(%%rbx)\n");
    xg_emit("       movl $16, %%r10d\n       jmp .Llput_write\n");
    xg_emit(".Llput_data:\n");
    /* The area records (1 CODE .. 5 UST) with a data "address" below 256 are a FILL, not a copy:
     * lput63s.imp EP(1..5): `%IF 0<=P3<256 ... R0_DATALEN = -P1; R0_FILLER = P3`.  An own array with no
     * initial values is written LPUT(5,len,at,0), and copying from address 0 put the host's
     * banner buffer into the zero-initialised arrays (CHOPSUPE's SERVA). */
    xg_emit("       leal -1(%%r12d), %%eax\n       cmpl $4, %%eax\n       ja .Llput_notfill\n");
    xg_emit("       cmpl $256, %%r15d\n       jae .Llput_notfill\n");
    xg_emit("       movl %%r14d, %%eax\n       bswap %%eax\n       movl %%eax, 4(%%rbx)\n");
    xg_emit("       movl %%r13d, %%eax\n       negl %%eax\n       bswap %%eax\n       movl %%eax, 8(%%rbx)\n");
    xg_emit("       movl %%r15d, %%eax\n       bswap %%eax\n       movl %%eax, 12(%%rbx)\n");
    xg_emit("       movl $16, %%r10d\n       jmp .Llput_write\n");
    xg_emit(".Llput_notfill:\n");
    xg_emit("       movl $0, IMP_LPFULL(%%rip)\n");
    xg_emit("       movl %%r13d, %%r8d\n       xorl %%r9d, %%r9d\n");
    /* The records that name something (entries 11/24/14/17, references 10/12/13/15/22) carry a
     * counted string at P3 and use P1 for flags or an area, not a length: keep P1 in the
     * extra word and the whole name, count first, as the data.  Taking P1 as a length cut
     * every name short and dropped the flags the linker needs. */
    xg_emit("       cmpl $10, %%r12d\n       je .Llput_name\n       cmpl $11, %%r12d\n       je .Llput_name\n");
    xg_emit("       cmpl $12, %%r12d\n       je .Llput_name\n       cmpl $13, %%r12d\n       je .Llput_name\n");
    xg_emit("       cmpl $14, %%r12d\n       je .Llput_name\n       cmpl $15, %%r12d\n       je .Llput_name\n");
    xg_emit("       cmpl $17, %%r12d\n       je .Llput_name\n       cmpl $22, %%r12d\n       je .Llput_name\n");
    xg_emit("       cmpl $24, %%r12d\n       jne .Llput_notname\n");
    xg_emit(".Llput_name:\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rsi\n       movslq %%r15d, %%rax\n       movzbl (%%rsi,%%rax), %%r8d\n       incl %%r8d\n");
    xg_emit("       movl %%r13d, %%r9d\n       movl $1, IMP_LPFULL(%%rip)\n       jmp .Llput_dl\n");
    xg_emit(".Llput_notname:\n");
    /* 44 (fill a table with one word, a %SWITCH's default entries): P1 is the element size << 24 | the
     * count, not a length, and the data is the one word to repeat.  Record P1 in the extra word
     * and that single word as the data. */
    xg_emit("       cmpl $44, %%r12d\n       jne .Llput_not44\n");
    xg_emit("       movl $4, %%r8d\n       movl %%r13d, %%r9d\n       movl $1, IMP_LPFULL(%%rip)\n       jmp .Llput_dl\n");
    xg_emit(".Llput_not44:\n");
    xg_emit("       cmpl $40, %%r12d\n       jne .Llput_dl\n");
    xg_emit("       shrl $24, %%r8d\n       movl %%r13d, %%r9d\n       andl $0xFF, %%r9d\n       movl $1, IMP_LPFULL(%%rip)\n");
    xg_emit(".Llput_dl:\n");
    xg_emit("       testl %%r8d, %%r8d\n       jns .Llput_dpos\n       xorl %%r8d, %%r8d\n");
    xg_emit(".Llput_dpos:\n");
    xg_emit("       cmpl $262128, %%r8d\n       jle .Llput_dclamp\n       movl $262128, %%r8d\n");
    xg_emit(".Llput_dclamp:\n");
    xg_emit("       movl %%r14d, %%eax\n       bswap %%eax\n       movl %%eax, 4(%%rbx)\n");
    xg_emit("       movl %%r8d, %%eax\n       bswap %%eax\n       movl %%eax, 8(%%rbx)\n");
    xg_emit("       movl $12, %%r10d\n");
    xg_emit("       cmpl $0, IMP_LPFULL(%%rip)\n       je .Llput_words\n");
    xg_emit("       movl %%r9d, %%eax\n       bswap %%eax\n       movl %%eax, 12(%%rbx)\n       movl $16, %%r10d\n");
    xg_emit(".Llput_words:\n");
    /* zero the data words, then copy the bytes over them */
    xg_emit("       movl %%r8d, %%r11d\n       addl $3, %%r11d\n       shrl $2, %%r11d\n");
    xg_emit("       xorl %%ecx, %%ecx\n");
    xg_emit(".Llput_zero:\n");
    xg_emit("       cmpl %%r11d, %%ecx\n       jge .Llput_copy\n");
    xg_emit("       movl %%r10d, %%edx\n       leal (%%rdx,%%rcx,4), %%edx\n       movl $0, (%%rbx,%%rdx)\n");
    xg_emit("       incl %%ecx\n       jmp .Llput_zero\n");
    xg_emit(".Llput_copy:\n");
    xg_emit("       leaq .Limp80_base(%%rip), %%rsi\n       movslq %%r15d, %%rax\n       addq %%rax, %%rsi\n");
    xg_emit("       leaq (%%rbx,%%r10), %%rdi\n       xorl %%ecx, %%ecx\n");
    xg_emit(".Llput_copy_loop:\n");
    xg_emit("       cmpl %%r8d, %%ecx\n       jge .Llput_total\n");
    xg_emit("       movzbl (%%rsi,%%rcx), %%eax\n       movb %%al, (%%rdi,%%rcx)\n");
    xg_emit("       incl %%ecx\n       jmp .Llput_copy_loop\n");
    xg_emit(".Llput_total:\n");
    xg_emit("       leal (%%r10,%%r11,4), %%r10d\n");
    xg_emit(".Llput_write:\n");
    /* header word = type << 24 | record length in bytes.  The length is 24 bits, as the
     * system LPUT's RECLEN is (lput63s.imp: `R0_TYPE = TYPE<<24!I`, read back as
     * `RECLEN = (I<<8)>>8`), so it is not limited to one byte. */
    xg_emit("       movl %%r10d, %%eax\n       andl $0x00FFFFFF, %%eax\n");
    xg_emit("       movl %%r12d, %%ecx\n       shll $24, %%ecx\n       orl %%ecx, %%eax\n");
    xg_emit("       bswap %%eax\n       movl %%eax, (%%rbx)\n");
    xg_emit("       movl IMP_LPUTFD(%%rip), %%edi\n       leaq IMP_LREC(%%rip), %%rsi\n");
    xg_emit("       movl %%r10d, %%edx\n       movl $1, %%eax\n       syscall\n");
    xg_emit(".Llput_done:\n");
    xg_emit("       popq %%r15\n       popq %%r14\n       popq %%r13\n       popq %%r12\n       popq %%rbx\n       ret\n");
    xg_emit(".Llput_nofile:\n");
    xg_emit("       movl $60, %%eax\n       movl $1, %%edi\n       syscall\n");
}

int gen_imp80_x86(const char *buf, size_t len, FILE *outfile) {
    xg_out = outfile;
    xg_routine[0] = '\0';
    xg_ndecls = 0;
    xg_nsws = 0;
    xg_nstubs = 0;
    xg_nextra = 0;
    xg_problems = 0;
    xg_exit[0] = '\0';
    xg_cont[0] = '\0';
    xg_heap_bytes = XG_HEAP_BYTES;

    nsyms = 0; codelabel_counter = 0; dataname_counter = 0;
    nswlabs = 0; ndefined_routines = 0; nsigs = 0; num_externs = 0;

    lexer_t l = { buf, len, 0, 1, 1 };
    l.stmt_start = 1;   /* at the start of the file a statement may begin */
    int cap = (int)len + 16, n = 0;
    tokens = malloc((size_t)cap * sizeof *tokens);
    if (!tokens) return 1;
    for (;;) {
        token_t t = lex_next(&l);
        if (n >= cap) { cap *= 2; tokens = realloc(tokens, (size_t)cap * sizeof *tokens); if (!tokens) return 1; }
        tokens[n++] = t;
        if (t.type == TOK_EOF) break;
    }
    ntokens = n; pos = 0;

    stmt_t *body = NULL;
    parse_stmt_list(&body);
    /* Variables are renamed BEFORE routines are lifted out of their blocks: a routine written
     * inside a %BEGIN block reads that block's locals (imp8004's STAG reads the declaration
     * block's EXTRN, which shadows CSS's own).  Lifted first, it was renamed after the block's
     * names had gone out of scope and silently read the outer EXTRN, so external data
     * definitions never produced an LPUT 14 record.  That holds for the lift out of %IF,
     * %WHILE and %CYCLE bodies too, so it comes before hoist_in_list. */
    resolve_variable_names(body);
    hoist_in_list(&body);
    resolve_routine_names(body);
    hoist_body_routines(&body);
    module_body = body;
    resolve_label_names(body);
    collect_defined_routines(body);

    if (!outfile) { fprintf(stderr, "x86 codegen: no output file\n"); return 1; }
    out = outfile;

    xg_collect(body, "");
    xg_collect_switches(body, "");

    /* Scratch strings for chained string resolutions (IMPPRIV0.. in parse_resolve_at).
     * They are added after collection so no user cell changes address. */
    for (int d = 0; d < max_resolve_depth && xg_ndecls < 4096; d++) {
        xdecl_t *p = &xg_decls[xg_ndecls++];
        memset(p, 0, sizeof *p);
        snprintf(p->name, sizeof p->name, "IMPPRIV%d", d);
        snprintf(p->label, sizeof p->label, "IMPPRIV%d", d);
        p->kind = XK_STRING;
        p->cap = 64;
        p->size = 4 + ((64 + 3) / 4) * 4;
        p->elem = 4;
        p->count = 1;
        p->stride = 1;
        p->fmt = -1;
    }

    /* A %STRINGFN returns its text through a descriptor of its own. */
    for (stmt_t *s = body; s; s = s->next) {
        if (s->kind != ST_ROUTINE || strcmp(s->type, "%STRINGFN") != 0) continue;
        int c = s->rhs.ival > 0 ? (int)s->rhs.ival : 255;
        /* One descriptor per name: a %STRINGFNSPEC and the %STRINGFN that fills it can name the
         * same result (imp8004's PRINTNAME and MESSAGE), and two labels of one name do not
         * assemble. */
        char rlf[2 * MAX_IDENT + 16];
        snprintf(rlf, sizeof rlf, "%s_RESULT", s->name);
        int dupf = 0;
        for (int e = 0; e < xg_nextra; e++)
            if (strcmp(xg_extra[e].label, rlf) == 0) { dupf = 1; break; }
        if (!dupf) {
            xg_scratch(4 + ((c + 3) / 4) * 4, 0, NULL);
            /* name the scratch after the routine so ST_RESULT can find it */
            if (xg_nextra > 0) snprintf(xg_extra[xg_nextra - 1].label, sizeof xg_extra[0].label, "%s", rlf);
        }
    }

    /* A %STRINGFNSPEC keeps its result in NAME_RESULT too, and the spec gives its length.
     * An x86 program is one self-contained blob, so the descriptor is defined here; the
     * routine that fills it is still the owning module's, so a link would need it. */
    for (int i = 0; i < num_strfnspecs; i++) {
        int c = strfnspec_caps[i] > 0 ? strfnspec_caps[i] : 255;
        char rls[2 * MAX_IDENT + 16];
        snprintf(rls, sizeof rls, "%s_RESULT", strfnspec_names[i]);
        int dups = 0;
        for (int e = 0; e < xg_nextra; e++)
            if (strcmp(xg_extra[e].label, rls) == 0) { dups = 1; break; }
        if (!dups) {
            xg_scratch(4 + ((c + 3) / 4) * 4, 0, NULL);
            if (xg_nextra > 0)
                snprintf(xg_extra[xg_nextra - 1].label, sizeof xg_extra[0].label, "%s", rls);
        }
    }

    xg_scan_calls_list(body);

    xg_emit_data();
    xg_emit_runtime();
    xg_emit_lput();

    xg_emit("       .text\n");
    for (stmt_t *s = body; s; s = s->next)
        if (s->kind == ST_ROUTINE) xg_emit_routine(s);

    xg_emit("       .globl main\n");
    xg_emit("main:\n");
    xg_emit("       pushq %%rbp\n       movq %%rsp, %%rbp\n");
    xg_emit("       movl $255, IMPSTRCAP(%%rip)\n");
    /* the command line, for LPUT's output path, and its file still unopened */
    xg_emit("       movl %%edi, IMP_ARGC(%%rip)\n");
    xg_emit("       movq %%rsi, IMP_ARGV(%%rip)\n");
    xg_emit("       movl $-1, IMP_LPUTFD(%%rip)\n");
    /* The heap starts empty: next-free and end are base offsets, computed here so the
     * blob's layout stays the assembler's business. */
    xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
    xg_emit("       leaq IMP_HEAP(%%rip), %%rax\n       subq %%rcx, %%rax\n");
    xg_emit("       movl %%eax, IMP_HEAPNEXT(%%rip)\n");
    xg_emit("       leaq IMP_HEAPLIM(%%rip), %%rax\n       subq %%rcx, %%rax\n");
    xg_emit("       movl %%eax, IMP_HEAPEND(%%rip)\n");
    /* COMREG(14) is the workfile address, blob-relative, with its size in bytes at +8. */
    xg_emit("       leaq .Limp80_base(%%rip), %%rcx\n");
    xg_emit("       leaq IMP_WORK(%%rip), %%rax\n       subq %%rcx, %%rax\n");
    xg_emit("       movl %%eax, IMP_CREG+56(%%rip)\n");          /* word 14 */
    /* COMREG(27) holds the compiler's parameter bits.  Bit X'80000' is FREE FORMAT: without it
     * GET LINE cuts every source line at column 72 (`LL>73 -> TLINE(73)=10`), which silently
     * drops the tail of a long statement -- the supervisor's `%OWNINTEGER ... ERRORS OFF=X'C02'`
     * lost its closing quote and failed to analyse.  The supervisor modules are free-format
     * source, so the hosted compiler runs with the bit set.  COMREG words are host-order
     * integers (word 14 holds a plain address), so the value is stored as is. */
    {
        /* Extra compiler parameter bits for the hosted compiler, from the build environment:
         * IMP80_PARMBITS=8 is the `stack` option, 2 is `nolist` (see imp8004's COMREG(27)
         * decoding).  The default, free format only, is what the harness has always used. */
        const char *pb = getenv("IMP80_PARMBITS");
        unsigned extra = pb ? (unsigned)strtoul(pb, NULL, 0) : 0u;
        xg_emit("       movl $%u, IMP_CREG+108(%%rip)\n", 0x80000u | extra);
    }
    /* stored byte-swapped: the runtime's words are big-endian, and imp8004 reads this one
     * back with INTEGER(WKFILEAD+8) */
    xg_emit("       movl $%u, IMP_WORK+8(%%rip)\n",
            (unsigned)__builtin_bswap32(4u * 1024 * 1024));
    xg_emit_array_init(body, "");
    for (stmt_t *s = body; s; s = s->next) {
        /* A runtime-bounded array takes its block from the heap where its declaration runs, so a
         * top-level %RUNTIMEARRAY has to generate code here; every other declaration is data
         * only.  Skipping them all left imp8004's `%RUNTIMEINTEGERARRAY WORD,TAGS(0:NNAMES)`
         * with a zero cell, and the first element access halted silently in xg_heap_base. */
        if (s->kind == ST_DECL) {
            xg_gen_stmt(s);
            continue;
        }
        if (s->kind == ST_CONST || s->kind == ST_ROUTINE) continue;
        xg_gen_stmt(s);
    }
    /* main is returning: finalise LPUT's output stream first */
    xg_emit("       call IMPCLOSE\n");
    xg_emit("       popq %%rbp\n       xorl %%eax, %%eax\n       ret\n");

    xg_emit_extras();

    free_stmts(body);
    free(tokens);
    tokens = NULL;
    ntokens = 0;
    pos = 0;
    return xg_problems ? 1 : 0;
}
