#!/usr/bin/env python3
"""
ap_param_db.py - build an ArduPilot parameter database (docs + data type)
straight from a source tree, without compiling or running firmware.

  python3 ap_param_db.py --src /path/to/ardupilot --vehicle Copter --out copter.json [--csv copter.csv]

What it does
  1. Docs: runs ArduPilot's own Tools/autotest/param_metadata/param_parse.py
     in-process with a capturing emitter -> name, DisplayName, Description,
     Units, Range, Values, Bitmask, Increment, User, RebootRequired, ...
     plus each param's source file and group prefix.
  2. Types: indexes every var_info table in the tree (AP_GROUPINFO*,
     AP_SUBGROUP*, AP_NESTEDGROUPINFO, GSCALAR/ASCALAR/GOBJECT* ...) and every
     AP_Int8/Int16/Int32/Float/Vector3f/AP_Enum member declaration, then
     resolves each documented param -> table entry -> member -> C++ type.
     Lua applet/driver params are always FLOAT (AP_Param::add_param).

Not handled on purpose: default values, #if feature guards (every documented
param is listed regardless of build options).
"""
import argparse
import csv
import json
import os
import re
import runpy
import sys
import types
from collections import defaultdict

TYPE_MAP = {
    'AP_Int8': 'INT8', 'AP_Int16': 'INT16', 'AP_Int32': 'INT32',
    'AP_Float': 'FLOAT', 'AP_Vector3f': 'VECTOR3F',
}

# ---------------------------------------------------------------- docs ----


def run_param_parse(src, vehicle):
    """Run param_parse.py with a capturing JSON emitter; return list of dicts."""
    pm_dir = os.path.join(src, 'Tools', 'autotest', 'param_metadata')
    captured = []

    emit_mod = types.ModuleType('jsonemit')

    class CaptureEmit:
        def __init__(self, *a, **k):
            pass

        def start_libraries(self):
            pass

        def close(self):
            pass

        def should_emit_field(self, param, field):
            return field not in ['Legacy']

        def emit(self, g):
            prefix = getattr(g, 'name', '')
            is_vehicle = not hasattr(g, 'params') or g.__class__.__name__ == 'Vehicle'
            for p in g.params:
                d = {k: v for k, v in p.__dict__.items()
                     if not k.startswith('_') and k not in ('SortValues',)}
                name = d.pop('name')
                if ':' in name:            # vehicle params are "Copter:NAME"
                    name = name.split(':', 1)[1]
                    local = name
                    prefix_used = ''
                else:
                    prefix_used = prefix
                    local = name[len(prefix):] if name.startswith(prefix) else name
                d['name'] = name
                d['_local'] = local
                d['_prefix'] = prefix_used
                d['_file'] = d.pop('real_path', None)
                d['_group_ref'] = getattr(g, 'reference', prefix)
                d.pop('path', None)
                captured.append(d)

    emit_mod.JSONEmit = CaptureEmit
    sys.modules['jsonemit'] = emit_mod
    sys.path.insert(0, pm_dir)
    old_argv, old_cwd = sys.argv, os.getcwd()
    sys.argv = ['param_parse.py', '--vehicle', vehicle, '--format', 'json']
    os.chdir(pm_dir)
    try:
        runpy.run_path(os.path.join(pm_dir, 'param_parse.py'), run_name='__main__')
    except SystemExit as e:
        if e.code:
            print("note: param_parse reported %s doc error(s) (same as upstream build); continuing" % e.code,
                  file=sys.stderr)
    finally:
        sys.argv = old_argv
        os.chdir(old_cwd)
        sys.path.remove(pm_dir)
    return captured

# --------------------------------------------------------- code index ----


_strip_re = re.compile(r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'', re.S)


def strip_comments(text):
    return _strip_re.sub(lambda m: m.group(0) if m.group(0)[0] in '"\'' else
                         ('\n' * m.group(0).count('\n')), text)


def last_ident(expr):
    expr = re.sub(r'\[[^\]]*\]', '', expr).strip()
    expr = re.split(r'\.|->', expr)[-1]
    m = re.match(r'\s*(\w+)', expr)
    return m.group(1) if m else expr


def split_args(s):
    """split a macro argument string on top-level commas"""
    out, depth, cur = [], 0, ''
    for ch in s:
        if ch in '([{<':
            depth += 1
        elif ch in ')]}>':
            depth -= 1
        if ch == ',' and depth == 0:
            out.append(cur.strip())
            cur = ''
        else:
            cur += ch
    if cur.strip():
        out.append(cur.strip())
    return out


MACRO_RE = re.compile(r'\b(AP_GROUPINFO\w*|AP_SUBGROUP\w+|AP_NESTEDGROUPINFO|GSCALAR|GARRAY|ASCALAR|'
                      r'GOBJECT\w*|GGROUP)\s*\(')
TABLE_RE = re.compile(r'GroupInfo\s+([\w:]+?)::(\w+)\s*\[\s*\]\s*=')
DECL_RE = re.compile(r'\b(AP_Int8|AP_Int16|AP_Int32|AP_Float|AP_Vector3f|AP_Enum16\s*<[^;>]*>|AP_Enum\s*<[^;>]*>)'
                     r'\s+([^;(){}]+);')
WRAP_RE = re.compile(r'\b\w+\s*<\s*(AP_Int8|AP_Int16|AP_Int32|AP_Float|AP_Vector3f)\s*,[^;{}()]*>\s+([^;(){}]+);')
GEN_RE = re.compile(r'(?<![\w:<,])([A-Za-z_][\w:]*)\s+(\w+)\s*(?:\[[^\]]*\])?\s*;')
SCOPE_RE = re.compile(r'\b(?:class|struct)\s+(\w+)\s*(?:final\s*)?(?::\s*([^;{]*))?\{|\{|\}')


def norm_type(t):
    t = t.replace(' ', '')
    if t.startswith('AP_Enum16'):
        return 'INT16'
    if t.startswith('AP_Enum'):
        return 'INT8'
    return TYPE_MAP[t]


class CodeIndex:
    def __init__(self, src, dirs):
        self.src = src
        # per-file table entries: file -> list of entry dicts
        self.file_entries = defaultdict(list)
        # class -> list of entries (by clazz of GROUPINFO, or table class for subgroups)
        self.class_entries = defaultdict(list)
        self.decls = defaultdict(list)       # member -> [(type, class_chain, file)]
        self.bases = defaultdict(set)        # class -> base classes
        self.gen = defaultdict(list)         # member -> [(type_name, class_chain)]
        self.aparm_cls = None
        self.files = []
        for d in dirs:
            for dp, _, fs in os.walk(os.path.join(src, d)):
                for f in fs:
                    if f.endswith(('.cpp', '.h', '.hpp')):
                        self.files.append(os.path.join(dp, f))
        for f in self.files:
            if self.aparm_cls is None and f.endswith('.h') and os.sep + dirs[0] + os.sep in f:
                mm = re.search(r'\b(\w+)\s+aparm\s*;', open(f, errors='replace').read())
                if mm:
                    self.aparm_cls = mm.group(1)
            try:
                text = strip_comments(open(f, errors='replace').read())
            except OSError:
                continue
            self._index_tables(f, text)
            self._index_decls(f, text)

    # --- var_info tables
    def _index_tables(self, f, text):
        tables = [(m.start(), m.group(1).split('::')[-1]) for m in TABLE_RE.finditer(text)]
        for m in MACRO_RE.finditer(text):
            # find matching paren
            i, depth = m.end(), 1
            while i < len(text) and depth:
                if text[i] == '(':
                    depth += 1
                elif text[i] == ')':
                    depth -= 1
                i += 1
            args = split_args(text[m.end():i - 1])
            macro = m.group(1)
            if macro.startswith('AP_GROUPINFO') and macro in ('AP_GROUPINFO', 'AP_GROUPINFO_FLAGS', 'AP_GROUPINFO_FRAME',
                                                              'AP_GROUPINFO_FLAGS_FRAME',
                                                              'AP_GROUPINFO_FLAGS_DEFAULT_POINTER'):
                pass
            table_cls = None
            for pos, cls in tables:
                if pos < m.start():
                    table_cls = cls
            e = None
            try:
                if macro in ('AP_GROUPINFO', 'AP_GROUPINFO_FLAGS', 'AP_GROUPINFO_FRAME', 'AP_GROUPINFO_FLAGS_FRAME',
                             'AP_GROUPINFO_FLAGS_DEFAULT_POINTER'):
                    e = dict(kind='scalar', name=args[0].strip('"'), cls=args[2].split('::')[-1],
                             member=last_ident(args[3]), expr=args[3])
                elif macro in ('AP_SUBGROUPINFO', 'AP_SUBGROUPPTR'):
                    e = dict(kind='group', name=args[1].strip('"'), cls=args[3].split('::')[-1],
                             sub=args[4].split('::')[-1])
                elif macro == 'AP_SUBGROUPEXTENSION':
                    e = dict(kind='group', name=args[0].strip('"'), cls=args[2].split('::')[-1],
                             sub=args[2].split('::')[-1])
                elif macro == 'AP_SUBGROUPVARPTR':
                    e = dict(kind='groupvar', name=args[1].strip('"'), cls=args[3].split('::')[-1], sub=None)
                elif macro == 'AP_NESTEDGROUPINFO':
                    e = dict(kind='group', name='', cls=table_cls, sub=args[0].split('::')[-1])
                elif macro == 'GSCALAR':
                    e = dict(kind='scalar', name=args[1].strip('"'), cls='Parameters', member=last_ident(args[0]), expr=args[0])
                elif macro == 'GARRAY':
                    e = dict(kind='scalar', name=args[2].strip('"'), cls='Parameters', member=last_ident(args[0]), expr=args[0])
                elif macro == 'ASCALAR':
                    e = dict(kind='scalar', name=args[1].strip('"'), cls='aparm', member=last_ident(args[0]), expr=args[0])
                elif macro in ('GOBJECT', 'GGROUP', 'GOBJECTPTR'):
                    e = dict(kind='group', name=args[1].strip('"'), cls='Parameters', sub=args[2].split('::')[-1])
                elif macro == 'GOBJECTN':
                    e = dict(kind='group', name=args[2].strip('"'), cls='Parameters', sub=args[3].split('::')[-1])
                elif macro == 'GOBJECTVARPTR':
                    e = dict(kind='groupvar', name=args[1].strip('"'), cls='Parameters', sub=None)
            except IndexError:
                e = None
            if not e or not re.fullmatch(r'\w*', e['name']):
                continue          # macro definitions themselves, odd uses
            e['file'] = f
            e['table_cls'] = table_cls
            self.file_entries[f].append(e)
            if e['cls']:
                self.class_entries[e['cls']].append(e)
            if table_cls and table_cls != e['cls']:
                self.class_entries[table_cls].append(e)

    # --- member declarations with class scope
    def _index_decls(self, f, text):
        events = []
        for m in SCOPE_RE.finditer(text):
            events.append((m.start(), 'scope', m))
        for m in DECL_RE.finditer(text):
            events.append((m.start(), 'decl', m))
        for m in WRAP_RE.finditer(text):
            events.append((m.start(), 'decl', m))
        for m in GEN_RE.finditer(text):
            events.append((m.start(), 'gen', m))
        events.sort(key=lambda x: x[0])
        stack = []     # list of class name or None (plain brace)
        for _, kind, m in events:
            if kind == 'scope':
                tok = m.group(0)
                if tok == '}':
                    if stack:
                        stack.pop()
                elif tok == '{':
                    stack.append(None)
                else:
                    cls = m.group(1)
                    stack.append(cls)
                    if m.group(2):
                        for b in re.findall(r'(?:public|protected|private)?\s*([\w:]+)', m.group(2)):
                            if b not in ('public', 'protected', 'private', 'virtual'):
                                self.bases[cls].add(b.split('::')[-1])
            elif kind == 'gen':
                chain = tuple(c for c in stack if c)
                if chain and m.group(1) not in ('return', 'delete', 'goto', 'else', 'case', 'new'):
                    self.gen[m.group(2)].append((m.group(1).split('::')[-1], chain))
                    if m.group(2) == 'aparm':
                        pass
            else:
                t = norm_type(m.group(1))
                chain = tuple(c for c in stack if c)
                for decl in split_args(m.group(2)):
                    name = last_ident(decl.split('=')[0].replace('*', ''))
                    if name:
                        self.decls[name].append((t, chain, f))

    def all_bases(self, cls, seen=None):
        seen = seen or set()
        for b in self.bases.get(cls, ()):
            if b not in seen:
                seen.add(b)
                self.all_bases(b, seen)
        return seen

    def _in_class(self, cands, cls):
        want = {cls} | self.all_bases(cls)
        return [c for c in cands if want & set(c[1])]

    def member_type(self, cls, expr, table_file=None):
        if cls == 'aparm':
            cls = self.aparm_cls or cls
        segs = [last_ident(x) for x in re.split(r'\.|->', re.sub(r'\[[^\]]*\]', '', expr))]
        cur = cls
        for i, seg in enumerate(segs):
            hit = {t for t, _, _ in self._in_class(self.decls.get(seg, []), cur)}
            if len(hit) == 1:
                return hit.pop(), 'class' if i == 0 else 'class-path'
            if i == len(segs) - 1:
                break
            nxt = {t for t, _ in self._in_class(self.gen.get(seg, []), cur)}
            if len(nxt) != 1:
                break
            cur = nxt.pop()
        member = segs[-1]
        cands = self.decls.get(member, [])
        if not cands:
            return None, 'no-decl'
        types_ = {t for t, _, _ in cands}
        if len(types_) == 1:
            return types_.pop(), 'name-unique'
        if table_file:
            d = os.path.dirname(table_file)
            near = {t for t, _, f in cands if os.path.dirname(f) == d}
            if len(near) == 1:
                return near.pop(), 'same-dir'
        return None, 'ambiguous:%s' % sorted(types_)

    # --- resolution
    def _resolve_in_entries(self, entries, name, depth, via):
        if depth > 8:
            return None
        for e in entries:
            if e['kind'] == 'scalar' and e['name'] == name:
                t, how = self.member_type(e['cls'], e['expr'], e['file'])
                return dict(type=t, how=how, cls=e['cls'], member=e['member'], via=via)
            if e['kind'] == 'scalar' and name.startswith(e['name']) and name[len(e['name']):] in ('_X', '_Y', '_Z', 'X', 'Y', 'Z'):
                t, how = self.member_type(e['cls'], e['expr'], e['file'])
                if t == 'VECTOR3F':
                    return dict(type='FLOAT', how=how + '+vec3', cls=e['cls'], member=e['member'], via=via)
        # longest matching subgroup prefix first
        groups = [e for e in entries if e['kind'] == 'group' and name.startswith(e['name'])]
        groups.sort(key=lambda e: -len(e['name']))
        for e in groups:
            rem = name[len(e['name']):]
            if not rem:
                continue
            r = self._resolve_in_entries(self.class_entries.get(e['sub'], []), rem, depth + 1,
                                         via + ['%s%s' % (e['name'], e['sub'])])
            if r and r.get('type'):
                return r
        return None

    def resolve(self, file_hint, local):
        files = self.match_files(file_hint)
        entries = [e for f in files for e in self.file_entries.get(f, [])]
        r = self._resolve_in_entries(entries, local, 0, [])
        if r and r.get('type'):
            return r
        # fallback: entries of every class whose table lives in these files
        clss = {e['table_cls'] for e in entries if e['table_cls']} | {e['cls'] for e in entries if e['cls']}
        for c in clss:
            r2 = self._resolve_in_entries(self.class_entries.get(c, []), local, 0, [c])
            if r2 and r2.get('type'):
                return r2
        return r

    _fcache = {}

    def match_files(self, hint):
        if not hint:
            return []
        if hint in self._fcache:
            return self._fcache[hint]
        if os.path.isabs(hint):
            ap_ = os.path.realpath(hint)
            res = [f for f in self.files if os.path.realpath(f) == ap_]
            self._fcache[hint] = res
            return res
        h = os.path.normpath(hint).replace('\\', '/')
        while h.startswith('../'):
            h = h[3:]
        h = re.sub(r'^libraries/', '', h)
        res = [f for f in self.files if f.replace('\\', '/').endswith('/' + h)]
        self._fcache[hint] = res
        return res

# ---------------------------------------------------------------- main ----


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--src', required=True, help='ArduPilot source root')
    ap.add_argument('--vehicle', default='Copter')
    ap.add_argument('--out', required=True, help='output JSON')
    ap.add_argument('--csv', help='optional CSV output')
    a = ap.parse_args()
    src = os.path.abspath(a.src)

    docs = run_param_parse(src, a.vehicle)
    vdir = {'Copter': 'ArduCopter', 'Plane': 'ArduPlane', 'Rover': 'Rover', 'Sub': 'ArduSub',
            'Tracker': 'AntennaTracker', 'Blimp': 'Blimp'}.get(a.vehicle, a.vehicle)
    idx = CodeIndex(src, [vdir, 'libraries'])

    out, unresolved = {}, []
    for d in docs:
        name = d['name']
        f = d['_file'] or ''
        if d.get('Legacy'):
            r = dict(type='LEGACY', how='doc-only @Legacy (renamed, not in firmware)')
        elif f.endswith('.lua'):
            r = dict(type='FLOAT', how='lua-add_param')
        else:
            r = idx.resolve(f, d['_local']) or dict(type=None, how='no-table-entry')
        rec = {k: v for k, v in d.items() if not k.startswith('_')}
        rec['Type'] = r.get('type')
        rec['_source'] = os.path.relpath(idx.match_files(f)[0], src) if idx.match_files(f) else f
        rec['_resolve'] = r.get('how')
        if r.get('member'):
            rec['_member'] = '%s::%s' % (r.get('cls'), r.get('member'))
        if name in out and out[name].get('Type') and not rec['Type']:
            continue
        out[name] = rec
        if not rec['Type']:
            unresolved.append(rec)

    with open(a.out, 'w') as fh:
        json.dump(dict(sorted(out.items())), fh, indent=1, ensure_ascii=False)
    if a.csv:
        cols = ['name', 'Type', 'DisplayName', 'Units', 'Range', 'Values', 'Bitmask', 'Increment', 'User',
                'RebootRequired', 'ReadOnly', 'Description', '_source', '_member', '_resolve']
        with open(a.csv, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=cols, extrasaction='ignore')
            w.writeheader()
            for k in sorted(out):
                w.writerow(out[k])
    ok = len(out) - len(unresolved)
    print('params: %d  typed: %d  unresolved: %d' % (len(out), ok, len(unresolved)), file=sys.stderr)
    for r in unresolved[:40]:
        print('  UNRESOLVED %-22s %-12s %s' % (r['name'], r['_resolve'], r['_source']), file=sys.stderr)


if __name__ == '__main__':
    main()
