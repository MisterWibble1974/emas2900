CC = gcc
CFLAGS = -Wall -Wextra -O2 -g -I.
LDFLAGS =

SRC = imp80.c lexer.c parser.c codegen.c
OBJ = $(SRC:.c=.o)
TARGET = imp80c

all: $(TARGET)

$(TARGET): $(OBJ)
	$(CC) $(LDFLAGS) -o $@ $^

%.o: %.c imp80.h
	$(CC) $(CFLAGS) -c -o $@ $<

# Regression checks.
#  1. token classes, against a saved expected output
#  2. CHOPFIX source parses structurally with no errors
#  3. a malformed program is rejected (must exit non-zero)
#  4. a record array with a non-zero lower bound compiles (CLIST(1:30))
check: $(TARGET)
	./$(TARGET) --tokens tests/lex_classes.imp > tests/lex_classes.actual 2>&1
	diff -u tests/lex_classes.expected tests/lex_classes.actual
	./$(TARGET) --tokens tests/lex_comments.imp > tests/lex_comments.actual 2>&1
	diff -u tests/lex_comments.expected tests/lex_comments.actual
	./$(TARGET) --tokens cfix7as.imp > /dev/null
	./$(TARGET) --parse cfix7as.imp
	./$(TARGET) --parse tests/bang_or_nested_else.imp
	if ./$(TARGET) --parse tests/parse_bad.imp > /dev/null 2>&1; then echo "parse_bad.imp was accepted"; exit 1; fi
	if ./$(TARGET) --parse tests/parse_bad_expr.imp > /dev/null 2>&1; then echo "parse_bad_expr.imp was accepted"; exit 1; fi
	./$(TARGET) --tokens tests/ebcdic_string.imp | cat -v | grep -q 'STRING   "@"' || { echo "E\" \" not EBCDIC 0x40"; exit 1; }
	./$(TARGET) --tokens tests/ebcdic_string.imp | cat -v | grep -q 'STRING   "M-A"' || { echo "E\"A\" not EBCDIC 0xC1"; exit 1; }
	./$(TARGET) --tokens tests/percent_c_join.imp | grep -q 'NAME     DEVICE$$' || { echo "DEV %c / ICE did not join"; exit 1; }
	./$(TARGET) tests/record_array_lo.imp /tmp/imp80_record_array_lo.29
	./$(TARGET) tests/array_comma_decl.imp /tmp/imp80_array_comma_decl.29
	./$(TARGET) tests/array_param_shadow.imp /tmp/imp80_array_param_shadow.29
	./$(TARGET) tests/record_array_addr.imp /tmp/imp80_record_array_addr.29
	./$(TARGET) tests/longlongreal_decl.imp /tmp/imp80_longlongreal_decl.29
	./$(TARGET) tests/extrinsic_ref.imp /tmp/imp80_extrinsic_ref.29
	grep -q 'EXTRN FM' /tmp/imp80_extrinsic_ref.29
	./$(TARGET) tests/extrinsic_record.imp /tmp/imp80_extrinsic_record.29
	grep -q 'EXTRN R$$' /tmp/imp80_extrinsic_record.29
	grep -q 'LD       R$$' /tmp/imp80_extrinsic_record.29
	./$(TARGET) tests/extrinsic_string.imp /tmp/imp80_extrinsic_string.29
	grep -q 'EXTRN PROCUSER' /tmp/imp80_extrinsic_string.29
	./$(TARGET) tests/extrinsic_forms.imp /tmp/imp80_extrinsic_forms.29
	grep -q 'EXTRN PC,LI' /tmp/imp80_extrinsic_forms.29
	./$(TARGET) tests/externalstring_def.imp /tmp/imp80_externalstring_def.29
	grep -q 'WORD X' /tmp/imp80_externalstring_def.29
	./$(TARGET) tests/extern_stringfnspec_result.imp /tmp/imp80_extern_stringfnspec_result.29
	./$(TARGET) tests/integer_name_arg.imp /tmp/imp80_integer_name_arg.29
	./$(TARGET) tests/owninteger_star_init.imp /tmp/imp80_owninteger_star_init.29
	./$(TARGET) tests/owninteger_star_init_split.imp /tmp/imp80_owninteger_star_init_split.29
	./$(TARGET) tests/inline_asm.imp /tmp/imp80_inline_asm.29
	grep -q 'LSS.G    16' /tmp/imp80_inline_asm.29 || { echo "inline assembler: LSS_(16) was not emitted"; exit 1; }
	grep -q 'ST       J' /tmp/imp80_inline_asm.29 || { echo "inline assembler: ST_J was not emitted"; exit 1; }
	grep -q 'JAT      T_LB_OK,4' /tmp/imp80_inline_asm.29 || { echo "inline assembler: JAT mask/target order wrong"; exit 1; }
	grep -q 'ST.GB' /tmp/imp80_inline_asm.29 || { echo "inline assembler: (0+%B) was not emitted as .GB"; exit 1; }
	grep -q 'LB.GB    ARR' /tmp/imp80_inline_asm.29 || { echo "inline assembler: (NAME+%B) was not emitted as .GB NAME"; exit 1; }
	grep -q 'JAT      T_LB_OK,4' /tmp/imp80_inline_asm.29 || { echo "inline assembler: <OK> resolved to the cell, not the label"; exit 1; }
	./$(TARGET) tests/ownstring_record_arg.imp /tmp/imp80_ownstring_record_arg.29
	./$(TARGET) --target x86 tests/block_hides_const.imp /tmp/imp80_block_hides_const.s
	awk '/^INNER:/,/ret/' /tmp/imp80_block_hides_const.s | grep -q 'movl \$$122' || { echo "a %BEGIN block's %INTEGER LB hid the constant LB in a nested routine"; exit 1; }
	if ./$(TARGET) tests/stringname_nonstring.imp /tmp/imp80_stringname_nonstring.29 > /dev/null 2>&1; then echo "stringname_nonstring.imp was accepted"; exit 1; fi
	if ./$(TARGET) tests/record_param_array_spelling.imp /tmp/imp80_record_param_array_spelling.29 > /tmp/imp80_recparr.log 2>&1; then echo "record_param_array_spelling.imp was accepted"; exit 1; fi
	grep -q 'ARRAYNAME' /tmp/imp80_recparr.log || { echo "%RECORD(F)%ARRAY rejected without the ARRAYNAME hint"; exit 1; }
	./$(TARGET) --target x86 tests/byname_local_recursion.imp /tmp/imp80_byname_rec.s
	as /tmp/imp80_byname_rec.s -o /tmp/imp80_byname_rec.o && gcc /tmp/imp80_byname_rec.o -o /tmp/imp80_byname_rec
	/tmp/imp80_byname_rec | cmp - tests/byname_local_recursion.expected || { echo "a local passed by name to a re-entering call aliased the callee's own copy"; exit 1; }
	./$(TARGET) --target x86 tests/addr_taken_local_recursion.imp /tmp/imp80_addr_taken.s
	as /tmp/imp80_addr_taken.s -o /tmp/imp80_addr_taken.o && gcc /tmp/imp80_addr_taken.o -o /tmp/imp80_addr_taken
	/tmp/imp80_addr_taken | cmp - tests/addr_taken_local_recursion.expected || { echo "a local whose address the routine takes was restored over a callee's write"; exit 1; }
	cat ../../../emas2/supervisor/ctopt.imp ../../../emas2/supervisor/oper38s.imp > /tmp/imp80_oper38s_full.imp
	./$(TARGET) /tmp/imp80_oper38s_full.imp /tmp/imp80_oper38s_full.29

clean:
	rm -f $(OBJ) $(TARGET) tests/lex_classes.actual tests/lex_comments.actual

.PHONY: all clean check
