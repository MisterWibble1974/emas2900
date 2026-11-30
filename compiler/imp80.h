#ifndef IMP80_H
#define IMP80_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <stdint.h>
#include <stdarg.h>

#define MAX_IDENT 256
#define MAX_STRING 1024
#define MAX_LINE 4096
#define MAX_SYMBOLS 4096

/* Token classes, per doc/manual/cha.txt (Appendix A, IMP80 syntax). */
typedef enum {
    TOK_EOF = 0,
    TOK_ERROR,       /* a character the grammar does not allow */
    TOK_NAME,        /* <name>: letter [letdig]...          */
    TOK_KEYWORD,     /* %word: a reserved word, text includes the %  */
    TOK_INT,         /* <int const>: digits                  */
    TOK_DEC,         /* <dec const>: digits with . or @      */
    TOK_BASE,        /* <base const>: 16_FF or X'FF'         */
    TOK_CHAR,        /* <char const>: 'C' or M'...'          */
    TOK_STRING,      /* <str const>: "..."                   */
    TOK_OP,          /* operator or punctuation; text holds it */
    TOK_LPAREN, TOK_RPAREN,
    TOK_COMMA,
    TOK_NEWLINE      /* end of line: a statement terminator (cha.txt <s>) */
} token_type_t;

typedef struct {
    token_type_t type;
    char text[MAX_IDENT];   /* the exact source text of the token */
    long value;             /* INT/BASE value */
    double dval;            /* DEC value: the decimal constant as a double */
    int line;
    int col;
} token_t;

typedef struct {
    const char *buf;
    size_t len;
    size_t pos;
    int line;
    int col;
    /* Pending tokens for keyword splitting */
    token_t pending[4];
    int npending;
    int stmt_start; /* true if at start of statement (a newline, ';' or ':' just passed) */
} lexer_t;

/* lexer.c */
token_t lex_next(lexer_t *l);
const char *token_type_name(token_type_t t);

/* parser.c */
typedef struct {
    int statements;      /* statements seen */
    int routines;        /* routine / function bodies (closed by %END) */
    int starts;          /* %START ... %FINISH blocks */
    int cycles;          /* %CYCLE ... %REPEAT loops */
    int max_depth;       /* deepest block nesting */
    int expr_statements; /* statements accepted by the expression/statement grammar */
    int declarations;    /* declarations and headers (token-class check only) */
    int rejected;        /* statements the grammar does not accept */
} parse_stats_t;

/* Structural parse.  Returns the number of errors (0 = well formed); each error
 * is printed with its line.  Fills *stats when non-NULL. */
int parse_imp80(const char *buf, size_t len, parse_stats_t *stats);

/* codegen.c */
extern int gen_ebcdic;   /* --ebcdic: character literals and string text as EBCDIC */
int gen_imp80(const char *buf, size_t len, FILE *outfile);
int gen_imp80_x86(const char *buf, size_t len, FILE *outfile);

#endif
