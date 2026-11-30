/*
 * IMP80 parser.
 *
 * Pass 1: split the program into statements (cha.txt <s>: ';' or a newline,
 *         a newline inside open parentheses does not end the statement) and
 *         check parentheses per statement.
 * Pass 2: block structure: %START/%FINISH, %CYCLE/%REPEAT, and routine bodies
 *         closed by %END.
 * Pass 3: each statement is checked against the grammar in cha.txt:
 *         expressions (<expr>, <operand>, <app>, <recel>), conditions (<sc>,
 *         %AND/%OR/%NOT), and statements (<ui>, <ci>, <restofiu>, <wf>).
 *         Declarations and routine headers are checked by token class only;
 *         their full grammar (<decln>, <owndec>, <fpdel>) is not implemented.
 *
 * The expression functions do not report errors: they return 0 and leave the
 * cursor where it was, so that a caller can backtrack (a '(' may open either a
 * condition or an expression).  Only the statement check reports.
 */
#include <strings.h>
#include "imp80.h"

typedef enum { BLK_START, BLK_CYCLE, BLK_ROUTINE } blk_kind_t;

typedef struct {
    blk_kind_t kind;
    int line;
    int col;
} blk_t;

#define MAX_DEPTH 256
#define MAX_NEST 64

typedef struct {
    token_t *tok;
    int n;
    int errors;
    blk_t stack[MAX_DEPTH];
    int sp;
    parse_stats_t *st;
} parser_t;

static void err_at(parser_t *p, int line, int col, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "%d:%d: ", line, col);
    vfprintf(stderr, fmt, ap);
    fprintf(stderr, "\n");
    va_end(ap);
    p->errors++;
}

static const char *kind_name(blk_kind_t k) {
    switch (k) {
    case BLK_START: return "%START";
    case BLK_CYCLE: return "%CYCLE";
    default: return "routine body";
    }
}

static void push(parser_t *p, blk_kind_t k, const token_t *t) {
    if (p->sp >= MAX_DEPTH) { err_at(p, t->line, t->col, "blocks nested too deeply"); return; }
    p->stack[p->sp].kind = k;
    p->stack[p->sp].line = t->line;
    p->stack[p->sp].col = t->col;
    p->sp++;
    if (p->sp > p->st->max_depth) p->st->max_depth = p->sp;
    if (k == BLK_START) p->st->starts++;
    else if (k == BLK_CYCLE) p->st->cycles++;
    else p->st->routines++;
}

/* Close the innermost block of kind `want`, or for %FINISH, the innermost
 * BLK_START or BLK_ROUTINE. */
static void pop(parser_t *p, blk_kind_t want, const token_t *t, const char *closer) {
    if (p->sp == 0) {
        err_at(p, t->line, t->col, "%s with no open block", closer);
        return;
    }
    if (want == BLK_START && closer[0] == '%' && strcasecmp(closer, "%FINISH") == 0) {
        /* %FINISH can close either %START or a routine body */
        for (int i = p->sp - 1; i >= 0; i--) {
            if (p->stack[i].kind == BLK_START || p->stack[i].kind == BLK_ROUTINE) {
                if (i != p->sp - 1) {
                    err_at(p, t->line, t->col, "%s closes a %s opened at line %d (intervening blocks discarded)", closer, kind_name(p->stack[i].kind), p->stack[i].line);
                }
                p->sp = i;
                return;
            }
        }
        err_at(p, t->line, t->col, "%s with no open %%START or routine body", closer);
        return;
    }
    blk_t *top = &p->stack[p->sp - 1];
    if (top->kind != want) {
        err_at(p, t->line, t->col, "%s closes a %s opened at line %d", closer, kind_name(top->kind), top->line);
        return;
    }
    p->sp--;
}

/* A routine or function header: a %...ROUTINE or %...FN keyword that is not a
 * SPEC (a SPEC declares a routine, it does not start a body). */
static int is_routine_header(const char *kw) {
    size_t n = strlen(kw);
    if (strstr(kw, "SPEC")) return 0;
    if (n >= 7 && strcasecmp(kw + n - 7, "ROUTINE") == 0) return 1;
    if (n >= 2 && strcasecmp(kw + n - 2, "FN") == 0) return 1;
    if (n >= 8 && strcasecmp(kw + n - 8, "FUNCTION") == 0) return 1;   /* %INTEGERFUNCTION */
    if (n >= 3 && strcasecmp(kw + n - 3, "MAP") == 0) return 1;         /* %INTEGERMAP A(...) %RESULT = ... %END */
    if (strcasecmp(kw, "BEGIN") == 0) return 1;  /* %BEGIN starts main program body */
    if (strcasecmp(kw, "PREDICATE") == 0) return 1;  /* %PREDICATE is a routine returning a boolean */
    return 0;
}

/* Keyword effects on the block stack, in source order within a statement. */
static void apply_keyword(parser_t *p, const token_t *t, int allow_header) {
    const char *kw = t->text;
    if (strcasecmp(kw, "%START") == 0 || strcasecmp(kw, "%%START") == 0) push(p, BLK_START, t);
    else if (strcasecmp(kw, "%CYCLE") == 0 || strcasecmp(kw, "%%CYCLE") == 0) push(p, BLK_CYCLE, t);
    else if (strcasecmp(kw, "%FINISH") == 0) pop(p, BLK_START, t, "%FINISH");
    else if (strcasecmp(kw, "%REPEAT") == 0) pop(p, BLK_CYCLE, t, "%REPEAT");
    else if (strcasecmp(kw, "%END") == 0) pop(p, BLK_ROUTINE, t, "%END");
    else if (strcasecmp(kw, "%ELSESTART") == 0) push(p, BLK_START, t);
    else if (allow_header && is_routine_header(kw + 1)) push(p, BLK_ROUTINE, t);
}

/* True if a token at the end of a line means the statement goes on. */
static int continues_line(const token_t *t) {
    if (t->type == TOK_COMMA) return 1;
    if (t->type == TOK_OP) return strcmp(t->text, ";") != 0;
    if (t->type == TOK_KEYWORD) {
        static const char *kws[] = { "%AND", "%OR", "%ANDC", "%ORC", "%THEN", "%RESULT",
                                     "%IF", "%UNLESS", "%ELSE", "%ELSEIF", "%WHILE", "%UNTIL", NULL };
        for (int i = 0; kws[i]; i++) if (strcasecmp(t->text, kws[i]) == 0) return 1;
    }
    return 0;
}

static int is_separator(const token_t *t) {
    return t->type == TOK_NEWLINE || (t->type == TOK_OP && strcmp(t->text, ";") == 0);
}

/* ---- grammar ------------------------------------------------------------ */

/* Cursor over the tokens of one statement: [pos, end). */
typedef struct {
    const token_t *t;
    int pos;
    int end;
    int depth;          /* recursion guard */
} cur_t;

static int done(const cur_t *c) { return c->pos >= c->end; }
static int at(const cur_t *c, token_type_t ty) { return !done(c) && c->t[c->pos].type == ty; }
static int at_op(const cur_t *c, const char *s) { return at(c, TOK_OP) && strcmp(c->t[c->pos].text, s) == 0; }
static int at_kw(const cur_t *c, const char *s) { return at(c, TOK_KEYWORD) && strcasecmp(c->t[c->pos].text, s) == 0; }

/* Binary arithmetic and bit operators of <op>.  '!' and '!!' are not in the
 * lexer's operator set (they start comments), so they are not listed. */
static int is_bin_op(const cur_t *c) {
    static const char *ops[] = { "*", "/", "//", "+", "-", "**", "****", "\\", "\\\\", ">>", "<<", "&", ".", "!", "!!", "|", "^", NULL };
    if (!at(c, TOK_OP)) return 0;
    for (int i = 0; ops[i]; i++) {
        if (strcmp(c->t[c->pos].text, ops[i]) == 0) {
            return 1;
        }
    }
    return 0;
}

/* Comparison operators of <comp1> and <comp2>. */
static int is_cmp_op(const cur_t *c) {
    static const char *ops[] = { "=", "==", "\\==", "##", "->", "<-", "#", "\\=", "<>", ">", ">=", "<", "<=", NULL };
    if (!at(c, TOK_OP)) return 0;
    for (int i = 0; ops[i]; i++) if (strcmp(c->t[c->pos].text, ops[i]) == 0) return 1;
    return 0;
}

static int p_expr(cur_t *c);

/* <app> ::= ( <expr> [, <expr>]... ) */
static int p_app(cur_t *c) {
    if (!at(c, TOK_LPAREN)) return 0;
    c->pos++;
    if (at_op(c, "*") && c->pos + 1 < c->end && c->t[c->pos + 1].type == TOK_RPAREN) {
        c->pos += 2;          /* (*) : an open subscript, as in ACT(*): */
        return 1;
    }
    if (!p_expr(c)) return 0;
    while (at(c, TOK_COMMA)) { c->pos++; if (!p_expr(c)) return 0; }
    if (!at(c, TOK_RPAREN)) return 0;
    c->pos++;
    return 1;
}

/* <operand> ::= <name> [<app>] [<recel>]... | <const> | ( <expr> ) | (*)
 * <recel>   ::= _ <name> [<app>] */
static int p_operand(cur_t *c) {
    if (++c->depth > MAX_NEST) return 0;
    int ok = 0;
    if (at(c, TOK_NAME)) {
        c->pos++;
        if (at(c, TOK_LPAREN) && !p_app(c)) goto out;
        while (at_op(c, "_")) {
            c->pos++;
            if (!at(c, TOK_NAME)) goto out;
            c->pos++;
            if (at(c, TOK_LPAREN) && !p_app(c)) goto out;
        }
        ok = 1;
    } else if (at(c, TOK_INT) || at(c, TOK_DEC) || at(c, TOK_BASE) || at(c, TOK_CHAR) || at(c, TOK_STRING)) {
        c->pos++;
        ok = 1;
    } else if (at_kw(c, "%TRUE") || at_kw(c, "%FALSE") || at_kw(c, "%NULL")) {
        c->pos++;
        ok = 1;
    } else if (at(c, TOK_LPAREN)) {
        c->pos++;
        if (at_op(c, "*") && c->pos + 1 < c->end && c->t[c->pos + 1].type == TOK_RPAREN) {
            c->pos += 2;          /* (*) : an open count */
            ok = 1;
        } else if (p_expr(c) && at(c, TOK_RPAREN)) {
            c->pos++;
            ok = 1;
        }
    }
out:
    c->depth--;
    return ok;
}

/* <unop> ::= + | - | \ | ~ */
static int at_unop(const cur_t *c) {
    return at_op(c, "+") || at_op(c, "-") || at_op(c, "\\") || at_op(c, "~");
}

/* <expr> ::= [<unop>] <operand> [<op> [<unop>] <operand>]...
 * A sign may prefix any operand, not just the first: `5 * -2` and `2 ** -1` are ordinary
 * IMP80, and refusing them cost the whole statement.
 * Syntax only: the operators form a flat sequence here. Precedence (SFL.md) is applied in codegen.c. */
static int p_expr(cur_t *c) {
    if (at_unop(c)) c->pos++;
    if (!p_operand(c)) return 0;
    while (is_bin_op(c)) {
        c->pos++;
        if (at_unop(c)) c->pos++;
        if (!p_operand(c)) return 0;
    }
    return 1;
}

static int p_sc(cur_t *c);

/* <sc> term: %NOT <sc> | ( <sc> ) | <expr> [<comp> <expr>]... */
static int p_term(cur_t *c) {
    if (++c->depth > MAX_NEST) return 0;
    int ok = 0;
    if (at_kw(c, "%NOT")) {
        c->pos++;
        ok = p_term(c);
        goto out;
    }
    if (at(c, TOK_LPAREN)) {
        /* '(' may open a parenthesised condition or an expression: try the condition */
        int save = c->pos;
        c->pos++;
        if (p_sc(c) && at(c, TOK_RPAREN)) {
            /* Check if next token is a binary operator (not %AND/%OR/comparison).
             * If so, this was a parenthesized subexpression, not a condition. */
            int after_paren = c->pos + 1;
            if (after_paren < c->end && (is_bin_op(&(cur_t){c->t, after_paren, c->end, 0}) ||
                                         is_cmp_op(&(cur_t){c->t, after_paren, c->end, 0}))) {
                c->pos = save;  /* backtrack and parse as expression */
            } else {
                c->pos++;
                ok = 1;
                goto out;
            }
        } else {
            c->pos = save;
        }
    }
    if (!p_expr(c)) goto out;
    while (is_cmp_op(c)) {
        c->pos++;
        if (!p_expr(c)) goto out;
    }
    ok = 1;
out:
    c->depth--;
    return ok;
}

/* <sc> ::= <term> [(%AND|%OR) <term>]... */
static int p_sc(cur_t *c) {
    if (!p_term(c)) return 0;
    while (at_kw(c, "%AND") || at_kw(c, "%OR")) {
        c->pos++;
        if (!p_term(c)) return 0;
    }
    return 1;
}

/* <restofss>: a modifier after a simple statement: %FOR forspec, %IF/%UNLESS/%WHILE/%UNTIL sc,
 * or a condition continued on the next line (%ANDC, %ORC).  Ends the statement, or
 * leaves a %ELSE for the enclosing %IF. */
static int stmt_end(cur_t *c);
static int p_forspec(cur_t *c);

static int p_restofss(cur_t *c) {
    if (at_kw(c, "%FOR")) { c->pos++; return p_forspec(c); }
    if (at_kw(c, "%IF") || at_kw(c, "%UNLESS") || at_kw(c, "%WHILE") || at_kw(c, "%UNTIL")) {
        c->pos++;
        return p_sc(c) && stmt_end(c);
    }
    if (at_kw(c, "%ANDC") || at_kw(c, "%ORC")) {
        c->pos++;
        if (done(c)) return 1;            /* the condition continues on the next line */
        return p_sc(c) && stmt_end(c);
    }
    return stmt_end(c);
}

/* Statements.  p_statement reads one statement from the cursor to its end. */
static int p_statement(cur_t *c);

/* What follows %THEN, %ELSE, or a %FINISH %ELSE: a block opener or a statement. */
/* A simple statement may end at end of statement or where %ELSE follows it in
 * %IF c %THEN s %ELSE t. */
static int stmt_end(cur_t *c) { return done(c) || at_kw(c, "%ELSE") || at_kw(c, "%ELSESTART"); }

static int p_tail(cur_t *c) {
    if (done(c)) return 1;
    if (at_kw(c, "%START")) { c->pos++; return done(c); }
    return p_statement(c);
}

/* %CYCLE name = expr , expr [, expr] */
static int p_forspec(cur_t *c) {
    if (!at(c, TOK_NAME)) return 0;
    c->pos++;
    if (!at_op(c, "=")) return 0;
    c->pos++;
    if (!p_expr(c)) return 0;
    if (!at(c, TOK_COMMA)) return 0;
    c->pos++;
    if (!p_expr(c)) return 0;
    if (at(c, TOK_COMMA)) { c->pos++; if (!p_expr(c)) return 0; }
    return done(c);
}

/* Declarations and routine headers: token classes only (see the header comment). */
static int p_decl_tokens(cur_t *c) {
    for (; !done(c); c->pos++) {
        const token_t *t = &c->t[c->pos];
        switch (t->type) {
        case TOK_NAME: case TOK_KEYWORD: case TOK_INT: case TOK_DEC: case TOK_BASE:
        case TOK_CHAR: case TOK_STRING: case TOK_COMMA: case TOK_LPAREN: case TOK_RPAREN:
        case TOK_NEWLINE:
            break;
        case TOK_OP:
            /* initialisers are expressions (PUBLIC0+11), so any operator is allowed here;
               declarations are checked at token level only */
            break;
        default:
            return 0;
        }
    }
    return 1;
}

static int is_control_kw(const char *k) {
    static const char *kws[] = {
        "%IF", "%UNLESS", "%THEN", "%ELSE", "%ELSESTART", "%WHILE", "%UNTIL", "%CYCLE", "%%CYCLE", "%REPEAT", "%FINISH",
        "%START", "%END", "%RETURN", "%STOP", "%EXIT", "%CONTINUE", "%RESULT", "%AND", "%OR", "%NOT", "%ANDC", NULL
    };
    for (int i = 0; kws[i]; i++) if (strcasecmp(k, kws[i]) == 0) return 1;
    return 0;
}

static int p_statement(cur_t *c) {
    if (++c->depth > MAX_NEST) return 0;
    int ok = 0;
    if (done(c)) { ok = 1; goto out; }

    const token_t *t = &c->t[c->pos];
    
    /* Assembly mnemonics prefixed with * (e.g., *LB_LP) - skip to end of statement.
     * The lexer delivers the whole instruction in the token's text. */
    if (t->type == TOK_OP && t->text[0] == '*') {
        while (!done(c) && c->t[c->pos].type != TOK_NEWLINE &&
               !(c->t[c->pos].type == TOK_OP && strcmp(c->t[c->pos].text, ";") == 0)) c->pos++;
        ok = 1;
        goto out;
    }

    if (t->type == TOK_KEYWORD && !is_control_kw(t->text)) {
        /* declaration or routine header */
        ok = p_decl_tokens(c);
        goto out;
    }

    if (t->type == TOK_KEYWORD) {
        const char *k = t->text;
        c->pos++;
        if (!strcasecmp(k, "%IF") || !strcasecmp(k, "%UNLESS")) {
            if (!p_sc(c)) goto out;
            if (at_kw(c, "%THEN")) c->pos++;
            ok = p_tail(c);
            while (ok && at_kw(c, "%ELSEIF")) {
                c->pos++;
                ok = p_sc(c);
                if (ok && at_kw(c, "%THEN")) c->pos++;
                if (ok) ok = p_tail(c);
            }
            if (ok && (at_kw(c, "%ELSE") || at_kw(c, "%ELSESTART"))) { c->pos++; ok = p_tail(c); }
        } else if (!strcasecmp(k, "%WHILE")) {
            if (!p_sc(c)) goto out;
            if (at_kw(c, "%THEN")) { c->pos++; ok = p_tail(c); goto out; }
            if (at_kw(c, "%CYCLE") || at_kw(c, "%%CYCLE")) c->pos++;
            ok = done(c);
        } else if (!strcasecmp(k, "%CYCLE") || !strcasecmp(k, "%%CYCLE")) {
            ok = done(c) || p_forspec(c);
        } else if (!strcasecmp(k, "%REPEAT")) {
            if (done(c)) ok = 1;
            else if (at_kw(c, "%UNTIL")) { c->pos++; ok = p_sc(c) && done(c); }
        } else if (!strcasecmp(k, "%UNTIL")) {
            if (!p_sc(c)) goto out;
            if (at_kw(c, "%THEN")) { c->pos++; ok = p_tail(c); goto out; }
            if (at_kw(c, "%CYCLE") || at_kw(c, "%%CYCLE")) c->pos++;     /* %UNTIL sc %CYCLE opens a loop */
            ok = done(c);
        } else if (!strcasecmp(k, "%FINISH")) {
            if (done(c)) { ok = 1; goto out; }
            /* %FINISH %ELSEIF sc [%THEN] tail ... [%ELSE tail] closes an %IF chain */
            ok = 1;
            while (ok && at_kw(c, "%ELSEIF")) {
                c->pos++;
                ok = p_sc(c);
                if (ok && at_kw(c, "%THEN")) c->pos++;
                if (ok) ok = p_tail(c);
            }
            if (ok && (at_kw(c, "%ELSE") || at_kw(c, "%ELSESTART"))) { c->pos++; ok = p_tail(c); }
            else if (at_kw(c, "%ELSEIF")) {
                /* %FINISH %ELSEIF sc [%THEN] s ... : an if-chain closing a %START block */
                while (ok && at_kw(c, "%ELSEIF")) {
                    c->pos++;
                    ok = p_sc(c);
                    if (ok && at_kw(c, "%THEN")) c->pos++;
                    if (ok) ok = p_tail(c);
                }
                if (ok && (at_kw(c, "%ELSE") || at_kw(c, "%ELSESTART"))) { c->pos++; ok = p_tail(c); }
            }
        } else if (!strcasecmp(k, "%ELSE") || !strcasecmp(k, "%ELSESTART")) {
            ok = p_tail(c);
        } else if (!strcasecmp(k, "%START") || !strcasecmp(k, "%%START") || !strcasecmp(k, "%RETURN") || !strcasecmp(k, "%STOP") ||
                   !strcasecmp(k, "%EXIT") || !strcasecmp(k, "%CONTINUE") || !strcasecmp(k, "%END")) {
            if (!strcasecmp(k, "%END")) { while (!done(c)) c->pos++; ok = 1; }   /* %END %OF %FILE etc. */
            else if (at_kw(c, "%IF") || at_kw(c, "%UNLESS")) { c->pos++; ok = p_sc(c) && done(c); }
            else ok = stmt_end(c);
        } else if (!strcasecmp(k, "%RESULT")) {
            if (at_op(c, "=") || at_op(c, "==") || at_op(c, "<-")) c->pos++;
            else goto out;
            if (!p_expr(c)) goto out;
            if (at_kw(c, "%IF") || at_kw(c, "%UNLESS") || at_kw(c, "%WHILE") || at_kw(c, "%UNTIL")) {
                c->pos++;
                ok = p_sc(c) && stmt_end(c);
            } else {
                ok = stmt_end(c);     /* may be followed by %ELSE ... */
            }
        } else if (!strcasecmp(k, "%AND") || !strcasecmp(k, "%OR") || !strcasecmp(k, "%ANDC")) {
            /* Continuation of condition from previous line (after %C line continuation) */
            c->pos++;
            /* Parse as expression with comparisons (like p_term but without p_sc lookahead) */
            if (!p_expr(c)) goto out;
            while (is_cmp_op(c)) {
                c->pos++;
                if (!p_expr(c)) goto out;
            }
            ok = done(c);
        } else if (!strcasecmp(k, "%NOT") || !strcasecmp(k, "%THEN")) {
            goto out;                           /* a continuation keyword cannot start a statement */
        }
        goto out;
    }

    if (t->type == TOK_NAME) {
        /* label: name :  (may be followed by a statement on the same line)
         * Also supports labels with apps: name(args): */
        if (c->pos + 1 < c->end && c->t[c->pos + 1].type == TOK_OP && strcmp(c->t[c->pos + 1].text, ":") == 0) {
            c->pos += 2;
            if (done(c)) { ok = 1; goto out; }
            /* Label followed by statement - parse the statement */
            ok = p_statement(c);
            goto out;
        }
        /* label with app: name(args): */
        if (c->pos + 1 < c->end && c->t[c->pos + 1].type == TOK_LPAREN) {
            int save_pos = c->pos;
            c->pos++; /* skip name */
            if (p_app(c)) {
                if (!done(c) && c->t[c->pos].type == TOK_OP && strcmp(c->t[c->pos].text, ":") == 0) {
                    c->pos++; /* skip : */
                    if (done(c)) { ok = 1; goto out; }
                    ok = p_statement(c);
                    goto out;
                }
            }
            c->pos = save_pos; /* backtrack */
        }
        /* assignment or call: <name> [<app>] [<recel>]... [<assop> <expr>] [<restofss>] */
        if (!p_operand(c)) goto out;
        if (stmt_end(c)) { ok = 1; goto out; }              /* a call of a routine */
        if (at_op(c, "=") || at_op(c, "==") || at_op(c, "<-") || at_op(c, "->")) {
            c->pos++;
            if (!p_expr(c)) goto out;
        }
        /* %AND can follow a statement: %IF c %THEN call %AND stmt */
        if (at_kw(c, "%AND")) { c->pos++; ok = p_statement(c); goto out; }
        ok = p_restofss(c);
        goto out;
    }

    if (at_op(c, "->")) {                                    /* -> name [app] */
        c->pos++;
        if (!at(c, TOK_NAME)) goto out;
        c->pos++;
        if (at(c, TOK_LPAREN) && !p_app(c)) goto out;
        if (at_kw(c, "%IF") || at_kw(c, "%UNLESS")) { c->pos++; ok = p_sc(c) && done(c); }
        else ok = stmt_end(c);
        goto out;
    }

out:
    c->depth--;
    return ok;
}

/* ---- driver ------------------------------------------------------------- */

static void check_statement(parser_t *p, int i, int j, int cont_decl) {
    cur_t c = { p->tok, i, j, 0 };
    int is_decl = cont_decl || (p->tok[i].type == TOK_KEYWORD && !is_control_kw(p->tok[i].text));
    int ok = cont_decl ? p_decl_tokens(&c) : p_statement(&c);
    if (ok && done(&c)) {
        if (is_decl) p->st->declarations++;
        else p->st->expr_statements++;
        return;
    }
    p->st->rejected++;
    int at_tok = c.pos < j ? c.pos : i;
    err_at(p, p->tok[at_tok].line, p->tok[at_tok].col, "statement does not parse here");
}

int parse_imp80(const char *buf, size_t len, parse_stats_t *stats) {
    parse_stats_t local;
    parse_stats_t *st = stats ? stats : &local;
    memset(st, 0, sizeof *st);

    /* Lex everything first; an invalid character is an error at its position. */
    int cap = (int)len + 16, n = 0;
    token_t *tok = malloc((size_t)cap * sizeof *tok);
    if (!tok) return 1;
    parser_t p;
    memset(&p, 0, sizeof p);
    p.st = st;
    p.tok = tok;

    lexer_t l = { buf, len, 0, 1, 1 };
    l.stmt_start = 1;   /* at the start of the file a statement may begin */
    for (;;) {
        token_t t = lex_next(&l);
        if (t.type == TOK_ERROR) err_at(&p, t.line, t.col, "invalid character '%s'", t.text);
        if (n >= cap) { cap *= 2; tok = realloc(tok, (size_t)cap * sizeof *tok); if (!tok) return 1; p.tok = tok; }
        tok[n++] = t;
        if (t.type == TOK_EOF) break;
    }
    /* A line that ends in a comma, an operator or a connective continues the
     * statement on the next line: drop its newline token. */
    {
        int m = 0;
        for (int k = 0; k < n; k++) {
            if (tok[k].type == TOK_NEWLINE && m > 0 && continues_line(&tok[m - 1])) continue;
            tok[m++] = tok[k];
        }
        n = m;
    }
    p.n = n;

    int i = 0;
    int last_decl = 0;   /* the previous statement was a declaration or routine header */
    while (i < n && tok[i].type != TOK_EOF) {
        if (is_separator(&tok[i])) { i++; continue; }

        /* One statement: up to a separator at parenthesis depth 0.
         * For declarations (non-control keywords at start), a newline preceded
         * by a comma does not end the statement (IMP80 array initializers). */
        int j = i, depth = 0;
        int is_decl = tok[i].type == TOK_KEYWORD && !is_control_kw(tok[i].text);
        for (; tok[j].type != TOK_EOF; j++) {
            if (depth == 0 && is_separator(&tok[j])) {
                if (is_decl && tok[j].type == TOK_NEWLINE && j > 0 && tok[j-1].type == TOK_COMMA) {
                    /* continuation line in declaration */
                } else {
                    break;
                }
            }
            if (tok[j].type == TOK_LPAREN) depth++;
            if (tok[j].type == TOK_RPAREN) {
                if (depth == 0) err_at(&p, tok[j].line, tok[j].col, "unmatched )");
                else depth--;
            }
        }
        if (depth != 0) err_at(&p, tok[i].line, tok[i].col, "statement has %d unclosed (", depth);

        st->statements++;
        /* A parameter list on the line after a routine header: `%routine X` NL `( ... )`. */
        int cont_decl = tok[i].type == TOK_LPAREN && last_decl;
        /* A routine header opens a body only if it is not a declaration (%SPEC, %EXTERNAL)
         * and not inside a parameter list (a parameter may be a routine: %ROUTINE F).
         * %EXTERNAL alone does not declare: %external %routine X ... %end is a body. */
        int is_spec = 0;
        for (int k = i; k < j; k++)
            if (tok[k].type == TOK_KEYWORD && strcasecmp(tok[k].text, "%SPEC") == 0)
                is_spec = 1;
        int pdepth = 0;
        for (int k = i; k < j; k++) {
            if (tok[k].type == TOK_LPAREN) pdepth++;
            else if (tok[k].type == TOK_RPAREN) pdepth--;
            /* %END %OF %FILE / %ENDOFPROGRAM: the end of the program, not a routine end */
            if (tok[k].type == TOK_KEYWORD && strcasecmp(tok[k].text, "%END") == 0 &&
                k + 1 < j && tok[k + 1].type == TOK_KEYWORD && strcasecmp(tok[k + 1].text, "%OFLIST") == 0) {
                /* %ENDOFLIST closes a constant list: it is not a block end */
                k++;
                continue;
            }
            if (tok[k].type == TOK_KEYWORD && strcasecmp(tok[k].text, "%END") == 0 &&
                k + 1 < j && tok[k + 1].type == TOK_KEYWORD && strncasecmp(tok[k + 1].text, "%OF", 3) == 0) {
                /* closes the %BEGIN main body if one is open; a file end with no open block is fine */
                if (p.sp > 0 && p.stack[p.sp - 1].kind == BLK_ROUTINE) p.sp--;
                continue;
            }
            if (tok[k].type == TOK_KEYWORD) apply_keyword(&p, &tok[k], !is_spec && pdepth == 0);
        }
        last_decl = tok[i].type == TOK_KEYWORD && !is_control_kw(tok[i].text);
        check_statement(&p, i, j, cont_decl);
        i = j;
    }

    for (int k = 0; k < p.sp; k++)
        err_at(&p, p.stack[k].line, p.stack[k].col, "%s is never closed", kind_name(p.stack[k].kind));

    free(tok);
    return p.errors;
}
