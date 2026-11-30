#!/usr/bin/env python3
"""Rewrite the old (IMP9) record declarations still present in some EMAS sources into the IMP80 forms.

    %RECORD X(F)                  -> %RECORD(F) X
    %RECORDNAME X(F)              -> %RECORD(F)%NAME X
    %RECORDARRAY X(bounds)(F)     -> %RECORD(F)%ARRAY X(bounds)
    parameter %RECORDNAME X       -> %RECORD(F)%NAME X       F from the following `%RECORDSPEC X(F)`, else %NAME X
    parameter %RECORDARRAYNAME X  -> %RECORD(F)%ARRAYNAME X  else that of the file's record array
    %RECORDSPEC X(F)              -> removed

A %RECORDFORMAT that a routine heading now needs must precede it; if it comes later it is moved above the first use.
Usage: imp9rec.py <file>   (rewrites in place; IMP80 text is left alone)
"""
import re
import sys

I = re.IGNORECASE
SPEC = re.compile(r'^\s*%RECORDSPEC\s+(\w+)\s*\((\w+)\)\s*$', I)
PARAM = re.compile(r'%RECORD(ARRAY)?NAME\s+(\w+)(?!\w)(?!\s*\()', I)


OLD = re.compile(r'^(?![ \t]*!).*%RECORD(?:(?:ARRAY)?NAME\s+\w|(?:ARRAY)?\s+\w+\s*\()', I | re.M)


def convert(text):
    if not OLD.search(text):
        return text
    lines = text.split('\n')
    found = re.search(r'%RECORDARRAY\s+\w+\s*\([^()]*\)\s*\((\w+)\)', text, I)
    array_fmt = found.group(1) if found else None
    # A heading's formats come from the %RECORDSPEC lines that follow it, before the next heading using the same name.
    for i, line in enumerate(lines):
        if not PARAM.search(line) or not re.search(r'(ROUTINE|FN|MAP)', line, I):
            continue
        is_spec = re.search(r'(ROUTINE|FN|MAP)\s*SPEC\b', line, I)

        def sub(m, i=i, is_spec=is_spec):
            fmt = None
            if not is_spec:
                for later in lines[i + 1:i + 15]:
                    s = SPEC.match(later)
                    if s and s.group(1).upper() == m.group(2).upper():
                        fmt = s.group(2)
                        break
            if m.group(1):                          # an array parameter needs a format: that of the array declared here
                fmt = fmt or array_fmt
                return '%%RECORD(%s)%%ARRAYNAME %s' % (fmt, m.group(2))
            return '%%RECORD(%s)%%NAME %s' % (fmt, m.group(2)) if fmt else '%%NAME %s' % m.group(2)
        lines[i] = PARAM.sub(sub, line)
    lines = ['' if SPEC.match(l) else l for l in lines]
    # %ROUTINESPEC headings carry untyped names; give them the format of the body's heading so that the two agree.
    bodies = {}
    for l in lines:
        m = re.match(r'\s*%(?:\w+\s*%?)?ROUTINE\s+([\w ]+?)\s*\((.*%RECORD\(\w+\).*)\)\s*$', l, I)
        if m:
            bodies[m.group(1).replace(' ', '').upper()] = m.group(2)
    for i, l in enumerate(lines):
        m = re.match(r'(\s*%ROUTINESPEC\s+)([\w ]+?)\s*(?=\().*[(,]\s*%NAME \w.*\)\s*$', l, I)
        if m and m.group(2).replace(' ', '').upper() in bodies:
            lines[i] = '%s%s(%s)' % (m.group(1), m.group(2), bodies[m.group(2).replace(' ', '').upper()])
    text = '\n'.join(lines)
    text = re.sub(r'%RECORDARRAY\s+(\w+)\s*(\([^()]*\))\s*\((\w+)\)', r'%RECORD(\3)%ARRAY \1\2', text, flags=I)
    text = re.sub(r'%RECORDNAME\s+(\w+(?: \w+)*)\s*\((\w+)\)', r'%RECORD(\2)%NAME \1', text, flags=I)
    text = re.sub(r'%RECORD\s+(\w+)\s*\((\w+)\)', r'%RECORD(\2) \1', text, flags=I)
    # Move formats that a heading now names above that heading.
    lines = text.split('\n')
    for name in set(re.findall(r'%RECORD\((\w+)\)%(?:ARRAY)?NAME', text, I)):
        use = next(i for i, l in enumerate(lines) if re.search(r'%%RECORD\(%s\)' % name, l, I))
        decl = [i for i, l in enumerate(lines) if re.match(r'\s*%%RECORDFORMAT\s+%s\s*\(' % name, l, I)]
        if decl and decl[0] > use:
            end = decl[0] + 1
            while re.search(r'%C\s*$', lines[end - 1], I):         # continuation lines move with it
                end += 1
            block = lines[decl[0]:end]
            del lines[decl[0]:end]
            lines[use:use] = block
    return '\n'.join(lines)


if __name__ == '__main__':
    p = sys.argv[1]
    s = open(p, encoding='latin1').read()
    t = convert(s)
    if t != s:
        open(p, 'w', encoding='latin1').write(t)
