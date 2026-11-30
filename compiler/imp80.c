#include <strings.h>

#include "imp80.h"

extern int gen_imp80(const char *buf, size_t len, FILE *outfile);
extern int gen_imp80_x86(const char *buf, size_t len, FILE *outfile);

static char *read_all(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    if (sz < 0) { fclose(f); return NULL; }
    fseek(f, 0, SEEK_SET);
    char *buf = malloc((size_t)sz + 1);
    if (!buf) { fclose(f); return NULL; }
    size_t got = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    buf[got] = '\0';
    *len = got;
    return buf;
}

/* Expands each %INCLUDE "PD22S_NAME" line into the text of NAME.imp, found in the
 * directory of the including file (the PD22S_ prefix is dropped and the name is
 * lowercased). Expansion is recursive, to a depth of 8. Returns a new buffer, or NULL
 * if an include cannot be read. */
static char *expand_includes(const char *buf, size_t len, const char *dir, int depth, size_t *outlen);

static char *expand_includes(const char *buf, size_t len, const char *dir, int depth, size_t *outlen) {
    size_t cap = len + 1, n = 0;
    char *out = malloc(cap);
    if (!out) return NULL;
    size_t p = 0;
    while (p < len) {
        size_t e = p;
        while (e < len && buf[e] != '\n') e++;
        size_t eol = e < len ? e + 1 : e;
        /* a line whose first non-blank text is %INCLUDE "NAME" */
        size_t q = p;
        while (q < e && (buf[q] == ' ' || buf[q] == '\t')) q++;
        int is_inc = 0;
        char name[256] = "";
        if (e - q >= 8 && strncasecmp(buf + q, "%INCLUDE", 8) == 0 && depth < 8) {
            size_t r = q + 8;
            while (r < e && (buf[r] == ' ' || buf[r] == '\t')) r++;
            if (r < e && buf[r] == '"') {
                size_t s = ++r;
                while (r < e && buf[r] != '"') r++;
                if (r < e && r - s < sizeof name - 8) {
                    snprintf(name, sizeof name, "%.*s", (int)(r - s), buf + s);
                    is_inc = 1;
                }
            }
        }
        if (is_inc) {
            /* PD22S_B05PROCS -> b05procs.imp */
            char *base = name;
            if (strncasecmp(base, "PD22S_", 6) == 0) base += 6;
            char path[1024];
            for (char *c = base; *c; c++) *c = (char)tolower((unsigned char)*c);
            int need = snprintf(path, sizeof path, "%s/%s.imp", dir, base);
            if (need < 0 || (size_t)need >= sizeof path) {
                fprintf(stderr, "include path too long: %s/%s.imp\n", dir, base);
                free(out);
                return NULL;
            }
            size_t ilen = 0;
            char *ibuf = read_all(path, &ilen);
            if (!ibuf) { fprintf(stderr, "cannot read include %s\n", path); free(out); return NULL; }
            char *iexp = expand_includes(ibuf, ilen, dir, depth + 1, &ilen);
            free(ibuf);
            if (!iexp) { free(out); return NULL; }
            if (n + ilen + 1 > cap) {
                while (n + ilen + 1 > cap) cap *= 2;
                char *grown = realloc(out, cap);
                if (!grown) { free(iexp); free(out); return NULL; }
                out = grown;
            }
            memcpy(out + n, iexp, ilen);
            n += ilen;
            free(iexp);
        } else {
            if (n + (eol - p) + 1 > cap) {
                while (n + (eol - p) + 1 > cap) cap *= 2;
                char *grown = realloc(out, cap);
                if (!grown) { free(out); return NULL; }
                out = grown;
            }
            memcpy(out + n, buf + p, eol - p);
            n += eol - p;
        }
        p = eol;
    }
    out[n] = '\0';
    *outlen = n;
    return out;
}

/* Directory part of a path ("." if none). */
static void dir_of(const char *path, char *dir, size_t dsz) {
    const char *slash = strrchr(path, '/');
    if (!slash) snprintf(dir, dsz, ".");
    else snprintf(dir, dsz, "%.*s", (int)(slash - path), path);
}

/* Lex the whole buffer.  Prints tokens when `show` is set.  Returns the
 * number of TOK_ERROR tokens. */
static int lex_all(const char *buf, size_t len, int show) {
    lexer_t l = { .buf = buf, .len = len, .line = 1, .col = 1, .stmt_start = 1 };
    int errors = 0;
    for (;;) {
        token_t t = lex_next(&l);
        if (t.type == TOK_EOF) break;
        if (t.type == TOK_ERROR) {
            errors++;
            fprintf(stderr, "%d:%d: invalid character '%s'\n", t.line, t.col, t.text);
        }
        if (show) printf("%d:%d %-8s %s\n", t.line, t.col, token_type_name(t.type), t.text);
    }
    return errors;
}

static void print_stats(const parse_stats_t *s) {
    printf("statements %d (accepted %d, declarations %d, rejected %d), routine bodies %d, "
           "%%START blocks %d, %%CYCLE loops %d, max nesting %d\n",
           s->statements, s->expr_statements, s->declarations, s->rejected,
           s->routines, s->starts, s->cycles, s->max_depth);
}

int main(int argc, char **argv) {
    int target_x86 = 0;
    for (int i = 1; i < argc; ) {   /* --ebcdic: literals as EBCDIC */
        if (strcmp(argv[i], "--ebcdic") == 0) {
            gen_ebcdic = 1;
            for (int j = i; j + 1 < argc; j++) argv[j] = argv[j + 1];
            argc--;
        } else i++;
    }
    if (argc >= 4 && strcmp(argv[1], "--target") == 0) {
        if (strcmp(argv[2], "x86") == 0) target_x86 = 1;
        else if (strcmp(argv[2], "2900") == 0) target_x86 = 0;
        else {
            fprintf(stderr, "Usage: %s <input.imp> <output.s> [--target x86|2900] [--ebcdic]\n       %s --tokens <input.imp>\n       %s --parse <input.imp>\n",
                    argv[0], argv[0], argv[0]);
            return 1;
        }
        argc -= 2; argv += 2;
    }
    if (argc == 3 && strcmp(argv[1], "--tokens") == 0) {
        size_t len = 0;
        char *buf = read_all(argv[2], &len);
        if (!buf) { fprintf(stderr, "cannot read %s\n", argv[2]); return 1; }
        int errors = lex_all(buf, len, 1);
        free(buf);
        if (errors) { fprintf(stderr, "%d invalid token(s)\n", errors); return 1; }
        return 0;
    }
    if (argc == 3 && strcmp(argv[1], "--parse") == 0) {
        size_t len = 0;
        char *buf = read_all(argv[2], &len);
        if (!buf) { fprintf(stderr, "cannot read %s\n", argv[2]); return 1; }
        parse_stats_t st;
        int errors = parse_imp80(buf, len, &st);
        free(buf);
        print_stats(&st);
        if (errors) { fprintf(stderr, "%d structural error(s)\n", errors); return 1; }
        return 0;
    }
    if (argc < 3) {
        fprintf(stderr, "Usage: %s <input.imp> <output.s> [--target x86|2900] [--ebcdic]\n       %s --tokens <input.imp>\n       %s --parse <input.imp>\n",
                argv[0], argv[0], argv[0]);
        return 1;
    }
    size_t len = 0;
    char *buf = read_all(argv[1], &len);
    if (!buf) { fprintf(stderr, "cannot read %s\n", argv[1]); return 1; }
    char dir[1024];
    dir_of(argv[1], dir, sizeof dir);
    size_t xlen = 0;
    char *xbuf = expand_includes(buf, len, dir, 0, &xlen);
    free(buf);
    if (!xbuf) { fprintf(stderr, "%s: include expansion failed\n", argv[1]); return 1; }
    buf = xbuf;
    len = xlen;
    parse_stats_t st;
    int errors = parse_imp80(buf, len, &st);
    if (errors) {
        fprintf(stderr, "%s: %d error(s), no output written\n", argv[1], errors);
        free(buf);
        return 1;
    }
    if (target_x86) {
        FILE *outfile = fopen(argv[2], "w");
        if (!outfile) { fprintf(stderr, "cannot open %s for writing\n", argv[2]); free(buf); return 1; }
        int gen_rc = gen_imp80_x86(buf, len, outfile);
        fclose(outfile);
        if (gen_rc) fprintf(stderr, "x86 code generation failed\n");
        free(buf);
        return gen_rc ? 1 : 0;
    }
    FILE *outfile = fopen(argv[2], "w");
    if (!outfile) { fprintf(stderr, "cannot open %s for writing\n", argv[2]); free(buf); return 1; }
    int gen_rc = gen_imp80(buf, len, outfile);
    fclose(outfile);
    free(buf);
    if (gen_rc) fprintf(stderr, "%s: code generation failed, output is incomplete\n", argv[2]);
    return gen_rc ? 1 : 0;
}
