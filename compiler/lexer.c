/*
 * IMP80 lexer, following the lexical rules of doc/manual/cha.txt (Appendix A):
 *   <name>        letter [letdig]...           (letters and digits only)
 *   %word         a reserved word
 *   <int const>   digits
 *   <dec const>   int [. digits] [@ int]      (contains . or @)
 *   <base const>  int _ letdig...  |  letter ' letdig... '
 *   <char const>  ' c '  |  M' c... '
 *   <str const>   " ... "
 *   comments      ! to end of line  |  %comment to end of line  |  { ... }
 *   continuation  %c at the end of a line: the newline is not a token
 *   newline       TOK_NEWLINE: a statement terminator (with ';')
 * Anything else is returned as TOK_ERROR so that unsupported input is seen,
 * not silently skipped.
 */
#include <strings.h>
#include "imp80.h"

extern int x86_target;
#include "ebcdic_tab.h"

static int is_letter(int c) { return isalpha((unsigned char)c); }
static int is_letdig(int c) { return isalnum((unsigned char)c); }

/* IMP80 source files sometimes use CR-only or CRLF line endings.
 */
static int is_line_terminator(int c) {
    return c == '\n' || c == '\r';
}

/* If a %c continuation (followed by a line break) starts at p, return the position
 * after the break and the next line's leading blanks.  Otherwise return p. */
static size_t cont_end(const lexer_t *l, size_t p) {
    if (p + 2 > l->len || l->buf[p] != '%' || (l->buf[p + 1] != 'C' && l->buf[p + 1] != 'c')) return p;
    if (p + 2 < l->len && !isspace((unsigned char)l->buf[p + 2])) return p;
    size_t q = p + 2;
    while (q < l->len && (l->buf[q] == ' ' || l->buf[q] == '\t')) q++;
    /* A {...} comment may follow %C on the same line, e.g. "%C    {KENT}". */
    if (q < l->len && l->buf[q] == '{') {
        while (q < l->len && l->buf[q] != '}' && !is_line_terminator(l->buf[q])) q++;
        if (q < l->len && l->buf[q] == '}') q++;
        while (q < l->len && (l->buf[q] == ' ' || l->buf[q] == '\t')) q++;
    }
    if (q < l->len && l->buf[q] == '\r') q++;
    if (q < l->len && l->buf[q] == '\n') q++;
    else return p;
    while (q < l->len && (l->buf[q] == ' ' || l->buf[q] == '\t')) q++;
    return q;
}

const char *token_type_name(token_type_t t) {
    switch (t) {
    case TOK_EOF: return "EOF";
    case TOK_ERROR: return "ERROR";
    case TOK_NAME: return "NAME";
    case TOK_KEYWORD: return "KEYWORD";
    case TOK_INT: return "INT";
    case TOK_DEC: return "DEC";
    case TOK_BASE: return "BASE";
    case TOK_CHAR: return "CHAR";
    case TOK_STRING: return "STRING";
    case TOK_OP: return "OP";
    case TOK_LPAREN: return "LPAREN";
    case TOK_RPAREN: return "RPAREN";
    case TOK_COMMA: return "COMMA";
    case TOK_NEWLINE: return "NEWLINE";
    default: return "?";
    }
}

/* Operators, longest first so that the first match is the longest one.
 * `!` is an operator (bitwise OR with base constants) when followed by X';
 * otherwise it starts a comment.
 *
 * IMP80 inline assembler lines are written with a leading `*` (e.g. `*ICP_10`,
 * `*JCC_12,<RLL1>`, `*LSS_(%DR+%B)`, `*LDTB_X'18000000'`).  The `*` itself is
 * the statement-level operator, but the mnemonic that follows is a single name
 * token.  We therefore treat `*` as an operator only when it is not followed by
 * a letter; a `*` followed by a letter starts an inline-mnemonic name token.
 */
static const char *ops[] = {
    "****", "\\==", "**", "//", "\\\\", ">>", "<<", "==", "<-", "->", "##", "\\=", "<>", ">=", "<=",
    "=", "#", ">", "<", "*", "/", "+", "-", "\\", "~", "&", ".", "_", "!!", "!", "|", "^",
    ";", ":", NULL   /* statement separator and label/range punctuation */
};

/* Keyword spellings that the grammar treats as a plain keyword: %ELSEC is an
 * %ELSE that continues on the next line, %ANDEXITIF is an %AND condition. */
static const struct {
    const char *from;
    const char *to;
} kw_alias[] = {
    {"%ELSEC", "%ELSE"},
    {"%ANDEXITIF", "%AND"},
    {NULL, NULL}
};

/* Known concatenated keywords and their splits */
static const struct {
    const char *concat;
    const char *first;
    const char *second;
} concat_keywords[] = {
    {"%FINISHELSE", "%FINISH", "%ELSE"},
    {"%LONGINTEGERNAME", "%LONGINTEGER", "%NAME"},
    {"%LONGLONGREALNAME", "%LONGLONGREAL", "%NAME"},
    {"%ENDOFPROGRAM", "%END", "%OFPROGRAM"},
    {"%REPEATUNTIL", "%REPEAT", "%UNTIL"},
    {NULL, NULL, NULL}
};

static void set_text(token_t *t, const char *src, size_t n);

/* Try to split a concatenated keyword.  Returns 2 if it became two keywords
 * (first in *first, second in *second), 1 if it became only the first keyword
 * (the rest was a %C continuation, which the line handling covers), 0 if not. */
static int split_concat_keyword(token_t *t, token_t *first, token_t *second) {
    /* Bare %RETURNIF / %EXITUNLESS etc.: control word plus condition word. */
    static const char *bctls[] = { "%RETURN", "%EXIT", "%CONTINUE", "%STOP", NULL };
    static const char *bconds[] = { "IF", "UNLESS", NULL };
    for (int c = 0; bctls[c]; c++) {
        size_t cl = strlen(bctls[c]);
        if (strncasecmp(t->text, bctls[c], cl) != 0) continue;
        for (int d = 0; bconds[d]; d++) {
            if (strcasecmp(t->text + cl, bconds[d]) != 0) continue;
            *first = *t;
            set_text(first, bctls[c], cl);
            *second = *t;
            set_text(second, "%", 1);
            {
                char sec[16];
                snprintf(sec, sizeof sec, "%%%s", bconds[d]);
                set_text(second, sec, strlen(sec));
            }
            return 2;
        }
    }
    for (int i = 0; concat_keywords[i].concat; i++) {
        if (strcasecmp(t->text, concat_keywords[i].concat) == 0) {
            *first = *t;
            set_text(first, concat_keywords[i].first, strlen(concat_keywords[i].first));
            *second = *t;
            set_text(second, concat_keywords[i].second, strlen(concat_keywords[i].second));
            return 2;
        }
    }
    /* %THENxxx -> %THEN %xxx ; %FINISHELSExxx -> %FINISH %ELSExxx ; %ELSExxx -> %ELSE %xxx ;
     * %ENDOFxxx -> %END %OFxxx.  %THENC and %ELSEC are a %C continuation. */
    static const struct { const char *prefix; const char *first; const char *second_pre; } rules[] = {
        {"%FINISHELSE", "%FINISH", "%ELSE"},
        {"%THEN", "%THEN", "%"},
        {"%ELSE", "%ELSE", "%"},
        {"%ENDOF", "%END", "%OF"},
        {NULL, NULL, NULL}
    };
    /* %ANDRETURN, %ANDEXIT, %ORRETURN ... -> %AND / %OR then the control word;
     * %IFC, %ANDC-style %C continuations -> the keyword alone. */
    /* %ANDRESULT -> %AND %RESULT (keyword): sets the function result in a condition */
    if (strncasecmp(t->text, "%AND", 4) == 0 && strcasecmp(t->text + 4, "RESULT") == 0) {
        *first = *t;
        set_text(first, "%AND", 4);
        *second = *t;
        set_text(second, "%RESULT", 7);
        second->type = TOK_KEYWORD;
        return 2;
    }
    /* %UNLESSC, %WHILEC: a keyword followed by the %C continuation marker */
    if (strcasecmp(t->text, "%UNLESSC") == 0 || strcasecmp(t->text, "%WHILEC") == 0) {
        *first = *t;
        set_text(first, t->text, strlen(t->text) - 1);
        return 1;
    }
    static const char *ctl_rests[] = { "RETURN", "EXIT", "CONTINUE", "STOP", NULL };
    static const char *ctl_pres[] = { "%AND", "%OR", "%IF", NULL };
    for (int i = 0; ctl_pres[i]; i++) {
        size_t pl = strlen(ctl_pres[i]);
        if (strlen(t->text) <= pl || strncasecmp(t->text, ctl_pres[i], pl) != 0) continue;
        const char *rest = t->text + pl;
        if (strcasecmp(rest, "C") == 0) {
            *first = *t;
            set_text(first, ctl_pres[i], pl);
            return 1;
        }
        if (i == 2) break;   /* %IF has no other split */
        for (int k = 0; ctl_rests[k]; k++) {
            if (strcasecmp(rest, ctl_rests[k]) == 0) {
                char second_text[MAX_IDENT];
                snprintf(second_text, sizeof second_text, "%%%s", rest);
                *first = *t;
                set_text(first, ctl_pres[i], pl);
                *second = *t;
                set_text(second, second_text, strlen(second_text));
                return 2;
            }
        }
    }
    for (int i = 0; rules[i].prefix; i++) {
        size_t pl = strlen(rules[i].prefix);
        if (strlen(t->text) <= pl || strncasecmp(t->text, rules[i].prefix, pl) != 0) continue;
        const char *rest = t->text + pl;
        if (strcasecmp(rest, "C") == 0) {
            *first = *t;
            set_text(first, rules[i].first, strlen(rules[i].first));
            return 1;
        }
        /* %ELSESTART and %ELSEIF are keywords of their own */
        if (i == 2 && (strcasecmp(rest, "START") == 0 || strcasecmp(rest, "IF") == 0)) return 0;
        char second_text[MAX_IDENT];
        snprintf(second_text, sizeof second_text, "%s%s", rules[i].second_pre, rest);
        *first = *t;
        set_text(first, rules[i].first, strlen(rules[i].first));
        *second = *t;
        set_text(second, second_text, strlen(second_text));
        return 2;
    }
    return 0;
}

/* Index of the closing quote q for a quoted constant whose body starts at k, or
 * (size_t)-1.  A doubled quote is an escaped quote.  Without multiline the body
 * stops at a newline. */
static size_t find_quote_end(lexer_t *l, size_t k, char q, int multiline) {
    while (k < l->len && (multiline || l->buf[k] != '\n')) {
        if (l->buf[k] == q) {
            if (k + 1 < l->len && l->buf[k + 1] == q) { k += 2; continue; }
            return k;
        }
        k++;
    }
    return (size_t)-1;
}

/* %ANDRETURNIF, %ORSTOPUNLESS, ... -> %AND  %RETURN  %IF (three tokens). */
static int split_cond_ctl(const token_t *t, token_t out[3]) {
    static const char *pres[] = { "%AND", "%OR", NULL };
    static const char *ctls[] = { "%RETURN", "%EXIT", "%CONTINUE", "%STOP", NULL };
    static const char *conds[] = { "%IF", "%UNLESS", NULL };
    for (int p = 0; pres[p]; p++) {
        size_t pl = strlen(pres[p]);
        if (strncasecmp(t->text, pres[p], pl) != 0) continue;
        for (int c = 0; ctls[c]; c++) {
            size_t cl = strlen(ctls[c]);
            if (strncasecmp(t->text + pl, ctls[c], cl) != 0) continue;
            for (int d = 0; conds[d]; d++) {
                if (strcasecmp(t->text + pl + cl, conds[d]) != 0) continue;
                out[0] = *t; set_text(&out[0], pres[p], pl);
                out[1] = *t; set_text(&out[1], ctls[c], cl);
                out[2] = *t; set_text(&out[2], conds[d], strlen(conds[d]));
                return 1;
            }
        }
    }
    return 0;
}

static void adv(lexer_t *l, size_t n) {
    for (size_t i = 0; i < n && l->pos < l->len; i++) {
        if (l->buf[l->pos] == '\n') { l->line++; l->col = 1; }
        else l->col++;
        l->pos++;
    }
}

static void set_text(token_t *t, const char *src, size_t n) {
    if (n > MAX_IDENT - 1) n = MAX_IDENT - 1;
    memcpy(t->text, src, n);
    t->text[n] = '\0';
}

/* '!' is both a comment introducer and a binary operator, and cha.txt separates
 * them by position: <comment> is a statement (so a comment can only begin where a
 * statement can), while <op> includes `!` and `!!`.  The lexer therefore decides
 * from l->stmt_start alone (a newline, ';' or ':' just passed): a '!' there starts
 * a comment to end of line; anywhere else it is the bitwise-or operator, spaced or
 * not, as in `P_DEST=X'FFFF0000' ! DACT`, `%IF PENDG CLO FES ! PENDG CLO FSYS` or
 * `CBTA(C)_TAGS = (LEN-1) ! NOTDRUM ! NEWCOPY`.  A spaced OR used to be silently
 * read as a comment and the term dropped (see todo.md section 101).  The ops table
 * below carries "!!" before "!", so the longest match wins. */

/* Skip a '!' comment.  A comment whose text ends in %C continues on the next line. */
static void skip_comment(lexer_t *l) {
    for (;;) {
        while (l->pos < l->len && l->buf[l->pos] != '\n') adv(l, 1);
        size_t e = l->pos;
        while (e > 0 && isspace((unsigned char)l->buf[e - 1])) e--;
        int cont = e >= 2 && strncasecmp(l->buf + e - 2, "%c", 2) == 0;
        if (!cont || l->pos >= l->len) return;
        adv(l, 1);   /* the newline */
    }
}

static int at_line_comment(lexer_t *l) {
    /* %comment is the only %-form that is a comment. */
    if (l->pos + 8 > l->len) return 0;
    return strncasecmp(l->buf + l->pos, "%comment", 8) == 0;
}

token_t lex_next(lexer_t *l) {
    token_t t;
    memset(&t, 0, sizeof t);

    /* Return pending tokens first */
    if (l->npending > 0) {
        t = l->pending[0];
        for (int i = 0; i < l->npending - 1; i++) {
            l->pending[i] = l->pending[i + 1];
        }
        l->npending--;
        if (t.type == TOK_NEWLINE) l->stmt_start = 1;
        else if (t.type == TOK_OP && (t.text[0] == ';' || t.text[0] == ':') && t.text[1] == '\0') l->stmt_start = 1;
        else l->stmt_start = 0;
        return t;
    }

    for (;;) {
        /* Advance over blanks that are not line terminators (a newline is a token). */
        while (l->pos < l->len && !is_line_terminator(l->buf[l->pos]) && isspace((unsigned char)l->buf[l->pos])) adv(l, 1);
        /* DOS EOF ^Z ends the file only when nothing but whitespace follows it. A ^Z with
         * source after it is skipped: OBEY concatenation (+) joins CHOPSUPE's source files,
         * and each of those files ends in ^Z. */
        if (l->pos < l->len && l->buf[l->pos] == 0x1A) {
            size_t k = l->pos + 1;
            while (k < l->len && isspace((unsigned char)l->buf[k])) k++;
            if (k >= l->len) l->pos = l->len;
            else { adv(l, 1); continue; }
        }
        if (l->pos >= l->len) { t.type = TOK_EOF; t.line = l->line; t.col = l->col; l->stmt_start = 1; return t; }
        if (is_line_terminator(l->buf[l->pos])) {
            t.type = TOK_NEWLINE; t.line = l->line; t.col = l->col;
            set_text(&t, "\n", 1);
            if (l->buf[l->pos] == '\r' && l->pos + 1 < l->len && l->buf[l->pos + 1] == '\n') adv(l, 1);
            adv(l, 1);
            l->stmt_start = 1;
            return t;
        }
        /* '!' starts a comment only where a statement may begin (see above);
         * elsewhere it is an operator, so fall through to operator matching. */
        if (l->buf[l->pos] == '!') {
            if (l->stmt_start) {
                skip_comment(l);
                continue;
            }
        } else if (l->buf[l->pos] == '%' && at_line_comment(l)) {
            while (l->pos < l->len && !is_line_terminator(l->buf[l->pos])) adv(l, 1);
            continue;
        }
        if (l->buf[l->pos] == '%') {
            /* %C continuation: the break after it is whitespace, and a {...} comment may precede it */
            size_t q = cont_end(l, l->pos);
            if (q > l->pos) { while (l->pos < q) adv(l, 1); continue; }
        }
        if (l->buf[l->pos] == '{') {
            /* { ... } is a comment, also ended by a newline */
            while (l->pos < l->len && !is_line_terminator(l->buf[l->pos]) && l->buf[l->pos] != '}') adv(l, 1);
            if (l->pos < l->len && l->buf[l->pos] == '}') adv(l, 1);
            continue;
        }
        break;
    }

    t.line = l->line;
    t.col = l->col;
    char c = l->buf[l->pos];
    size_t start = l->pos;

    /* %keyword, or %c (line continuation, not a token) */
    if (c == '%') {
        size_t j = l->pos + 1;
        /* Handle %%keyword (system/privileged keywords) */
        if (j < l->len && l->buf[j] == '%' && j + 1 < l->len && is_letter(l->buf[j + 1])) {
            j += 2;
            while (j < l->len && is_letter(l->buf[j])) j++;
            t.type = TOK_KEYWORD;
            set_text(&t, l->buf + start, j - start);
            /* imp8004 itself writes `%WHILE Q>=96 %%CYCLE` (and `%WHILE I=NL %%CYCLE`): the
             * doubled percent is the same keyword to the compiler that built it.  Left as
             * %%CYCLE the statement parser did not see a cycle at all, so the loop body ran
             * once, unconditionally. */
            if (strcasecmp(t.text, "%%CYCLE") == 0) set_text(&t, "%CYCLE", 6);
            adv(l, j - start);
            l->stmt_start = 0;
            l->stmt_start = 0;
            return t;
        }
        /* Handle %c: line continuation */
        if (j < l->len && (l->buf[j] == 'C' || l->buf[j] == 'c') && (j + 1 >= l->len || isspace((unsigned char)l->buf[j + 1]))) {
            /* Consume the %C */
            adv(l, 2);
            /* Skip whitespace on the rest of the line */
            while (l->pos < l->len && l->buf[l->pos] != '\n' && isspace((unsigned char)l->buf[l->pos])) adv(l, 1);
            /* Skip the newline and any blank lines */
            while (l->pos < l->len && l->buf[l->pos] == '\n') {
                adv(l, 1);  /* skip the newline */
                /* Skip whitespace on the next line */
                while (l->pos < l->len && l->buf[l->pos] != '\n' && isspace((unsigned char)l->buf[l->pos])) adv(l, 1);
                /* If we reached EOF or a non-newline, stop skipping */
                if (l->pos >= l->len || l->buf[l->pos] != '\n') {
                    break;
                }
                /* Otherwise we have another blank line, continue skipping */
            }
        /* If we stopped because we found a non-newline, we're ready to lex it */
        if (l->pos < l->len && l->buf[l->pos] != '\n' && l->buf[l->pos] != '\r') {
            return lex_next(l);
        }
            /* If we reached EOF, fall through to normal processing */
        }
            while (j < l->len && is_letter(l->buf[j])) j++;
            /* a bare % (no keyword after it) is ignored: "LAB % %THEN" in imp8004.imp, nrimp10s.imp */
            if (j == l->pos + 1) { adv(l, 1); return lex_next(l); }
            t.type = TOK_KEYWORD;
            set_text(&t, l->buf + start, j - start);
            adv(l, j - start);
            for (int a = 0; kw_alias[a].from; a++)
                if (strcasecmp(t.text, kw_alias[a].from) == 0) set_text(&t, kw_alias[a].to, strlen(kw_alias[a].to));
            /* Check for concatenated keywords and split them */
            token_t first, second;
            token_t tri[3];
            if (split_cond_ctl(&t, tri) && l->npending + 2 <= 4) {
                l->pending[l->npending++] = tri[1];
                l->pending[l->npending++] = tri[2];
                l->stmt_start = 0;
            return tri[0];
            }
            int nsplit = split_concat_keyword(&t, &first, &second);
            if (nsplit == 2 && l->npending < 4) {
                l->pending[l->npending++] = second;
                l->stmt_start = 0;
                l->stmt_start = 0;
            return first;
            }
            if (nsplit == 1) { l->stmt_start = 0; return first; }
            l->stmt_start = 0;
            return t;
        /* A lone % (not a keyword): seen after a record declaration in cfix7as.imp
         * (`%RECORD(CONRECF)% RR`).  Its meaning is not in the appendix, so it is a
         * distinct punctuation token for the parser to interpret, not an error. */
        t.type = TOK_OP; set_text(&t, "%", 1); adv(l, 1);
        return t;
    }

    /* E"...": EBCDIC string constant (original IMP80 NOTQUOTE rule).  The text is
     * translated to EBCDIC at scan time, so the token holds EBCDIC bytes. */
    if (c == 'E' && l->pos + 1 < l->len && l->buf[l->pos + 1] == '"') {
        size_t k = find_quote_end(l, l->pos + 2, '"', 0);
        int multiline = k == (size_t)-1;
        if (multiline) k = find_quote_end(l, l->pos + 2, '"', 1);
        if (k != (size_t)-1) {
            size_t n = 0;
            t.type = TOK_STRING;
            t.text[n++] = '"';
            for (size_t p = l->pos + 2; p < k && n < MAX_IDENT - 2; p++)
                t.text[n++] = (char)ITOETAB[(unsigned char)l->buf[p]];
            t.text[n++] = '"';
            t.text[n] = '\0';
            adv(l, k + 1 - l->pos);
            l->stmt_start = 0;
            return t;
        }
    }

    /* name, base const (X'FF'), inline assembler mnemonic, or char const (M'..') */
    if (is_letter(c)) {
        size_t start = l->pos;
        size_t j = l->pos + 1;
        /* Spaces are not significant in IMP80 outside constants and keywords (manual,
         * lexical rules), so a name continues across blanks when a letter follows:
         * CODE DR RELAD is one name.  The stored text has the blanks removed.
         *
         * IMPORTANT EDGE CASE SEEN IN imp8004.imp: a name can be exactly two uppercase
         * letters and end at end-of-line or before a non-letter (e.g. ERROR, FAULT,
         * FAIL, SUCC).  A pure 2-letter uppercase name whose first letter begins a new
         * token is therefore best handled from the very start of the name path, before
         * the normal letdigit loop, so it is never split.
         */
        if (j < l->len && isupper((unsigned char)l->buf[j])) {
            j++;
        }
        for (;;) {
            while (j < l->len && is_letdig(l->buf[j])) j++;
            /* '_' joins a record name to a sub-field name: R_FIELD (manual ch1, ch2).
             * A %C line continuation may sit between the underscore and the field name. */
            if (j + 1 < l->len && l->buf[j] == '_') {
                size_t _k = j + 1;
                while (_k < l->len && (l->buf[_k] == ' ' || l->buf[_k] == '\t')) _k++;
                size_t _q = cont_end(l, _k);
                int _ok = (_k < l->len && is_letter(l->buf[_k])) ||
                          (_q > _k && _q < l->len && is_letter(l->buf[_q]));
                if (_ok) { j++; continue; }
            }
            size_t k = j;
            while (k < l->len && (l->buf[k] == ' ' || l->buf[k] == '\t')) k++;
            { size_t q = cont_end(l, k); if (q > k) k = q; }
            if (k > j && k < l->len && (is_letter(l->buf[k]) || isdigit((unsigned char)l->buf[k]))) j = k;
            else break;
        }
        if (j < l->len && l->buf[j] == '\'' && (j - start) == 1 && (c != 'M' && c != 'm')) {
            /* letter ' letdig... ' : a base constant, e.g. X'FF' */
            size_t k = j + 1;
            while (k < l->len && is_letdig(l->buf[k])) k++;
            if (k < l->len && l->buf[k] == '\'') {
                t.type = TOK_BASE;
                set_text(&t, l->buf + start, k + 1 - start);
                if (toupper((unsigned char)c) == 'X')
                    t.value = strtol(t.text + 2, NULL, 16);
                /* B'1100001' is a binary constant and K'777' an octal one.  Only X was
                 * evaluated, so `%IF B'1100001'&1<<ALT#0` in imp8004's CLOOP read 0 and the
                 * continue label L3 of every %FOR %CYCLE was left 0: nested loops then set
                 * label 0 twice (FAULT 2). */
                else if (toupper((unsigned char)c) == 'B')
                    t.value = strtol(t.text + 2, NULL, 2);
                else if (toupper((unsigned char)c) == 'K')
                    t.value = strtol(t.text + 2, NULL, 8);
                adv(l, k + 1 - start);
                l->stmt_start = 0;
                l->stmt_start = 0;
            return t;
            }
        }
        if (j < l->len && l->buf[j] == '\'' && (j - start) == 1 && (c == 'M' || c == 'm')) {
            /* M' ... ' : a multi-character char constant */
            size_t k = j + 1;
            while (k < l->len && l->buf[k] != '\n' && l->buf[k] != '\r') {
                if (l->buf[k] == '\'') {
                    if (k + 1 < l->len && l->buf[k + 1] == '\'') {
                        /* Escaped quote: skip both and continue */
                        k += 2;
                    } else {
                        /* Closing quote found */
                        break;
                    }
                } else {
                    k++;
                }
            }
            if (k < l->len && l->buf[k] == '\'') {
                t.type = TOK_CHAR;
                set_text(&t, l->buf + start, k + 1 - start);
                adv(l, k + 1 - start);
                l->stmt_start = 0;
                l->stmt_start = 0;
            return t;
            }
        }
        size_t nlen = j - start;
        if (nlen == 1 && j < l->len && isupper((unsigned char)l->buf[j])) {
            j++;
        }
        nlen = j - start;
        t.type = TOK_NAME;
        {
            char nb[MAX_IDENT];
            size_t n = 0;
            for (size_t p = start; p < j && n < sizeof nb - 1; ) {
                size_t q = cont_end(l, p);
                if (q > p) { p = q; continue; }
                if (l->buf[p] != ' ' && l->buf[p] != '\t') nb[n++] = (char)toupper((unsigned char)l->buf[p]);
                p++;
            }
            set_text(&t, nb, n);
        }
        adv(l, nlen);
        l->stmt_start = 0;
        return t;
    }

    /* If we reach here with a single uppercase letter that is immediately followed
     * by another uppercase letter, the source has a two-(or more)-letter uppercase
     * name whose first letter began a new token.  Consume the whole run of uppercase
     * (plus any trailing letdigits) as one name so we never emit a TOK_ERROR for the
     * second letter.  This is the case for ERROR / FAULT / FAIL / SUCC in imp8004.imp.
     *
     * This is intentionally AFTER the normal name path so that an isolated single
     * letter that is not part of such a run still falls through to the operator/error
     * handling below.
     *
     * We now apply this broadly to any uppercase run that begins a token, not only
     * the previously-failing columns from the imp8004.imp token dump.
     * Those were: 3838:13, 3842:1, 3848:20, 3854:13, 3859:21, 3936:1, 3943:15,
     * 3946:66, 3947:32, 3948:51, 3952:12, 3963:48, 3966:12.
     */
    if (isupper((unsigned char)c) && l->pos + 1 < l->len && isupper((unsigned char)l->buf[l->pos + 1])) {
        size_t j = l->pos + 2;
        while (j < l->len && is_letdig((unsigned char)l->buf[j])) j++;
        size_t nlen = j - l->pos;
        t.type = TOK_NAME;
        {
            char nb[MAX_IDENT];
            size_t n = 0;
            for (size_t p = l->pos; p < j && n < sizeof nb - 1; p++)
                if (l->buf[p] != ' ' && l->buf[p] != '\t') nb[n++] = (char)toupper((unsigned char)l->buf[p]);
            set_text(&t, nb, n);
        }
        adv(l, nlen);
        l->stmt_start = 0;
        return t;
    }

    /* numbers: <int const>, <base const> (16_FF), <dec const> */
    if (isdigit((unsigned char)c)) {
        size_t j = l->pos;
        while (j < l->len && isdigit((unsigned char)l->buf[j])) j++;
        if (j + 1 < l->len && l->buf[j] == '_' && is_letdig(l->buf[j + 1])) {
            /* radix _ digits : e.g. 16_FF; the radix is the integer before _ */
            size_t k = j + 1;
            while (k < l->len && is_letdig(l->buf[k])) k++;
            t.type = TOK_BASE;
            set_text(&t, l->buf + start, k - start);
            long radix = strtol(l->buf + start, NULL, 10);
            if (radix >= 2 && radix <= 36) t.value = strtol(l->buf + j + 1, NULL, (int)radix);
            adv(l, k - start);
            l->stmt_start = 0;
            return t;
        }
        int dec = 0;
        /* a fraction only when a digit follows the dot; a lone dot is the operator */
        if (j + 1 < l->len && l->buf[j] == '.' && isdigit((unsigned char)l->buf[j + 1])) {
            dec = 1; j++;
            while (j < l->len && isdigit((unsigned char)l->buf[j])) j++;
        }
        if (j < l->len && l->buf[j] == '@') {
            size_t k = j + 1;
            if (k < l->len && (l->buf[k] == '+' || l->buf[k] == '-')) k++;
            if (k < l->len && isdigit((unsigned char)l->buf[k])) {
                dec = 1; j = k;
                while (j < l->len && isdigit((unsigned char)l->buf[j])) j++;
            }
        }
        t.type = dec ? TOK_DEC : TOK_INT;
        set_text(&t, l->buf + start, j - start);
        t.value = strtol(t.text, NULL, 10);
        t.dval = (double)t.value;
        if (dec) {
            /* <dec const> int [. digits] [@ int]: `@` is a decimal exponent, so the text is
             * handed to strtod with the `@` written as `e`.  The fraction is kept: without
             * this the digits after the dot lexed as the rotate operator. */
            char num[MAX_IDENT];
            size_t n = 0;
            for (size_t k = 0; k < (size_t)(j - start) && n + 2 < sizeof num; k++)
                num[n++] = t.text[k] == '@' ? 'e' : t.text[k];
            num[n] = '\0';
            t.dval = strtod(num, NULL);
        }
        adv(l, j - start);
        l->stmt_start = 0;
        return t;
    }

    /* Inline assembler mnemonic: a `*` followed by a letter starts a single
     * name token for the mnemonic and any trailing `_<operand>`/underscores.
     * The parser already skips a `*`-prefixed statement as a whole, so we only
     * need to avoid returning TOK_ERROR for the mnemonic name.
     *
     * Inline mnemonics observed in imp8004.imp include forms like:
     *   *ICP_10   *JCC_12,<RLL1>   *LSS_(%DR+%B)   *LDTB_X'18000000'
     *   *CPB_LL   *MV_%L=%DR       *STB_DEL        *OR_DEL
     *   *CYD_0    *INCA_R          *LDB_NEXT       *ST_%TOS
     * The part after `*` is lexed as one name (letters, digits, `_`), with
     * IMP80's cross-blank name continuation applied so that spaced mnemonics
     * such as `*L D` are not broken.  Anything after that name is left for the
     * normal operator/constant/quote lexing on the next call.
     */
    /* A `*` hard against a mnemonic at statement start is an inline assembler
     * instruction (SFL.md 16.4a-1); a `*` followed by a blank is a comment.  The
     * whole instruction, up to the next `;` or the line end, is one token whose text
     * is the instruction itself, so the back end can emit it.  Dropping the text here
     * is what made every inline instruction vanish without a diagnostic. */
    if (c == '*' && l->pos + 1 < l->len && l->stmt_start && is_letter((unsigned char)l->buf[l->pos + 1])) {
        char line[MAX_IDENT];
        size_t n = 0;
        char q = 0;
        line[n++] = '*';
        adv(l, 1);                                 /* past the `*` */
        while (l->pos < l->len && !is_line_terminator(l->buf[l->pos])) {
            char ch = l->buf[l->pos];
            if (q) { if (ch == q) q = 0; }
            else if (ch == '\'' || ch == '"') q = ch;
            else if (ch == ';' || ch == '!') break;   /* statement end / comment */
            if (n + 1 < sizeof line) line[n++] = ch;
            adv(l, 1);
        }
        line[n] = '\0';
        if (l->pos < l->len && !is_line_terminator(l->buf[l->pos]) &&
            l->buf[l->pos] != ';' && l->buf[l->pos] != '!')
            fprintf(stderr, "imp80: line %d: inline assembler instruction longer than %d characters\n",
                    l->line, MAX_IDENT - 1);
        t.type = TOK_OP;
        set_text(&t, line, n);
        l->stmt_start = 0;
        return t;
    }
    if (c == '*' && l->pos + 1 < l->len && l->stmt_start) {
        unsigned char nc = (unsigned char)l->buf[l->pos + 1];
        if (is_letter(nc)) {
            /* Inline assembler mnemonic: a `*` followed by a letter or digit starts
             * a single name token for the mnemonic and any trailing `_<operand>`
             * /underscores/digits.
             *
             * Inline mnemonics observed in imp8004.imp include forms like:
             *   *ICP_10   *JCC_12,<RLL1>   *LSS_(%DR+%B)   *LDTB_X'18000000'
             *   *CPB_LL   *MV_%L=%DR       *STB_DEL        *OR_DEL
             *   *CYD_0    *INCA_R          *LDB_NEXT       *ST_%TOS
             *   *JCC_7    *JCC_8           *ADB_1          *ICP_10
             *   *LDTB_X   *LSS_OPCODE      *ST_%TOS        *OR_KP
             * The part after `*` is lexed as one name (letters, digits, `_`), with
             * IMP80's cross-blank name continuation applied so that spaced mnemonics
             * such as `*L D` are not broken.  Anything after that name is left for
             * the normal operator/constant/quote lexing on the next call.
             */
            size_t j = l->pos + 2;
            for (;;) {
                while (j < l->len && is_letdig((unsigned char)l->buf[j])) j++;
                /* `_` joins a mnemonic to its operand name, e.g. LSS_OPCODE, JCC_7. */
                if (j + 1 < l->len && l->buf[j] == '_' && (is_letter((unsigned char)l->buf[j + 1]) || isdigit((unsigned char)l->buf[j + 1]))) {
                    j++;
                    continue;
                }
                size_t k = j;
                while (k < l->len && (l->buf[k] == ' ' || l->buf[k] == '\t')) k++;
                if (k > j && k < l->len && (is_letter((unsigned char)l->buf[k]) || isdigit((unsigned char)l->buf[k]))) { j = k; continue; }
                break;
            }
            size_t nlen = j - l->pos - 1;
            if (nlen > 0) {
                t.type = TOK_NAME;
                {
                    char nb[MAX_IDENT];
                    size_t n = 0;
                    for (size_t p = l->pos + 1; p < j && n < sizeof nb - 1; p++)
                        if (l->buf[p] != ' ' && l->buf[p] != '\t') nb[n++] = l->buf[p];
                    set_text(&t, nb, n);
                }
                adv(l, (size_t)(j - l->pos));
                l->stmt_start = 0;
                l->stmt_start = 0;
            return t;
            }
            /* otherwise fall through to the normal operator/error path below */
        }
    }

    /* <char const> ' c ' -- IMP80 uses '' to escape a single quote within a char const */
    if (c == '\'' || c == '"') {
        /* Same-line quote first; if it does not close on its line, the quoted text
         * may run over several lines (string literals in the EMAS sources do this). */
        size_t k = find_quote_end(l, l->pos + 1, c, 0);
        int multiline = k == (size_t)-1;
        if (multiline) k = find_quote_end(l, l->pos + 1, c, 1);
        if (k != (size_t)-1) {
            t.type = (c == '\'' && !multiline) ? TOK_CHAR : TOK_STRING;
            set_text(&t, l->buf + start, k + 1 - start);
            adv(l, k + 1 - start);
            l->stmt_start = 0;
            l->stmt_start = 0;
            return t;
        }
        t.type = TOK_ERROR; set_text(&t, l->buf + start, 1); adv(l, 1);
        return t;
    }

    if (c == '(') { t.type = TOK_LPAREN; set_text(&t, "(", 1); adv(l, 1); l->stmt_start = 0; return t; }
    if (c == ')') { t.type = TOK_RPAREN; set_text(&t, ")", 1); adv(l, 1); l->stmt_start = 0; return t; }
    if (c == ',') { t.type = TOK_COMMA; set_text(&t, ",", 1); adv(l, 1); l->stmt_start = 0; return t; }

    /* `- >` (blanks between the two characters) is the goto arrow `->`. */
    if (c == '-') {
        size_t k = l->pos + 1;
        while (k < l->len && (l->buf[k] == ' ' || l->buf[k] == '\t')) k++;
        if (k < l->len && l->buf[k] == '>') {
            t.type = TOK_OP;
            set_text(&t, "->", 2);
            adv(l, k + 1 - l->pos);
            l->stmt_start = 0;
            return t;
        }
    }

    /* operators, longest match.  `*` is matched here only when it is not the
     * start of an inline mnemonic (handled above). */
    for (int i = 0; ops[i]; i++) {
        size_t n = strlen(ops[i]);
        if (l->pos + n <= l->len && strncmp(l->buf + l->pos, ops[i], n) == 0) {
            t.type = TOK_OP;
            set_text(&t, ops[i], n);
            adv(l, n);
            /* `;` ends a statement and `:` ends a label; a `*` after either is an inline mnemonic. */
            l->stmt_start = (n == 1 && (ops[i][0] == ';' || ops[i][0] == ':'));
            return t;
        }
    }

    t.type = TOK_ERROR;
    set_text(&t, l->buf + start, 1);
    adv(l, 1);
    l->stmt_start = 0;
    return t;
}
