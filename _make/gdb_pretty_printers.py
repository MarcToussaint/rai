# GDB pretty printers for rai data structures.
#
# Port of qtcreator_debuggingHelpers.py to the standard gdb Python API, so they
# work in any gdb frontend (VS Code cpptools, plain gdb, Qt Creator, ...).
#
# Load from ~/.gdbinit:
#   python
#   import sys
#   sys.path.insert(0, '/home/mtoussai/git/rai/_make')
#   from gdb_pretty_printers import register_rai_printers
#   register_rai_printers()
#   end

import math
import gdb
import gdb.printing

MAX_CHILDREN = 100   # max array/list elements shown when expanding

_ERR = (gdb.MemoryError, gdb.error)


def _str(s):
    """Python str from a rai::String value."""
    N = int(s['N'])
    p = s['p']
    if N == 0 or int(p) == 0:
        return ''
    return p.string(length=N)


def _complete(val):
    """If val's type is only a declaration here (full debug info lives in another
    shared lib), cast to the complete type found via lookup."""
    if val.type.strip_typedefs().code in (gdb.TYPE_CODE_REF, gdb.TYPE_CODE_RVALUE_REF):
        val = val.referenced_value()
    t = val.type.strip_typedefs()
    if not t.fields() and t.name:
        try:
            return val.cast(gdb.lookup_type(t.name))
        except _ERR:
            pass
    return val


def _fields(val):
    """Yield (name, value) for base classes and non-static data members."""
    val = _complete(val)
    for f in val.type.strip_typedefs().fields():
        if f.artificial or f.name is None:
            continue
        if not f.is_base_class and not hasattr(f, 'bitpos'):  # static member
            continue
        try:
            yield (f.name, val[f])
        except _ERR:
            pass


def _safe(fn):
    """Show <invalid> instead of failing on uninitialized memory."""
    def wrapped(self):
        try:
            return fn(self)
        except _ERR as e:
            return '<invalid: %s>' % e
    return wrapped


def _more(n):
    return ('...', gdb.Value('%i more' % n))


class StringPrinter:
    def __init__(self, val):
        self.val = val

    @_safe
    def to_string(self):
        return "'%s' [%i]" % (_str(self.val), int(self.val['N']))


class EnumPrinter:
    def __init__(self, val):
        self.val = val

    def to_string(self):
        return str(self.val['x'])


def _unique_ptr_get(u):
    """Raw pointer held by a std::unique_ptr (libstdc++ or libc++), found as the first
    pointer-typed member when descending its fields; None if not found."""
    def search(v, depth):
        t = v.type.strip_typedefs()
        if t.code == gdb.TYPE_CODE_PTR:
            return v
        if depth > 6 or t.code not in (gdb.TYPE_CODE_STRUCT, gdb.TYPE_CODE_UNION):
            return None
        for f in t.fields():
            if not f.is_base_class and not hasattr(f, 'bitpos'):  # static member
                continue
            try:
                r = search(v[f], depth + 1)
            except _ERR:
                continue
            if r is not None:
                return r
        return None
    try:
        return search(u, 0)
    except _ERR:
        return None


def _array_jac(v):
    """The attached Jacobian (rai::Array<double> value) of an array, or None."""
    try:
        ptr = _unique_ptr_get(v['jac'])
    except _ERR:  # no 'jac' member
        return None
    if ptr is None or int(ptr) == 0:
        return None
    return ptr.dereference()


_SPECIAL_NAMES = {'sparseVectorST': 'sparseVec', 'sparseMatrixST': 'sparse',
                  'diagST': 'diag', 'RowShiftedST': 'rowShifted'}


def _special_tag(v):
    """' sparse' etc. if the array is a special (e.g. sparse) array, else ''."""
    try:
        sp = v['special']
        if int(sp) == 0:
            return ''
        name = str(sp.dereference()['type']).split('::')[-1]
        return ' ' + _SPECIAL_NAMES.get(name, name)
    except _ERR:
        return ''


def _dims_str(v):
    nd = int(v['nd'])
    dims = [int(v['d0']), int(v['d1']), int(v['d2'])][:min(nd, 3)]
    s = '<' + ' '.join(str(d) for d in dims) + '>'
    if nd > 3:
        s += ' (nd=%i)' % nd
    return s


def _sparse_elems(v):
    """For a sparse matrix array: the (row,col) index pairs of its non-zeros (int pointer
    into SparseMatrix::elems, 2 ints per non-zero), else None."""
    try:
        sp = v['special']
        if int(sp) == 0 or str(sp.dereference()['type']).split('::')[-1] != 'sparseMatrixST':
            return None
        sm = sp.dereference().cast(gdb.lookup_type('rai::SparseMatrix'))
        el = sm['elems']
        if int(el['N']) < 2 * int(v['N']):
            return None
        return el['p']
    except _ERR:
        return None


def _index_label(i, nd, d1, d2):
    if nd == 2:
        return '(%i,%i)' % (i // d1, i % d1)
    if nd == 3:
        return '(%i,%i,%i)' % (i // (d1 * d2), (i // d2) % d1, i % d2)
    return '(%i)' % i


class ArrayPrinter:
    def __init__(self, val):
        self.val = val

    @_safe
    def to_string(self):
        v = self.val
        s = _dims_str(v) + _special_tag(v)
        # inline preview for small numeric arrays
        N = int(v['N'])
        T = v['p'].type.target().strip_typedefs()
        if 0 < N <= 6 and T.code in (gdb.TYPE_CODE_FLT, gdb.TYPE_CODE_INT):
            p = v['p']
            s += ' [' + ' '.join('%.4g' % float(p[i]) for i in range(N)) + ']'
        # attached Jacobian (autodiff)
        J = _array_jac(v)
        if J is not None:
            try:
                s += ' +J' + _dims_str(J) + _special_tag(J)
            except _ERR:
                s += ' +J'
        return s

    def children(self):
        v = self.val
        try:
            N, nd = int(v['N']), int(v['nd'])
            d1, d2 = int(v['d1']), int(v['d2'])
            p = v['p']
        except _ERR:
            return
        yield ('N', v['N'])
        elems = _sparse_elems(v)
        for i in range(min(N, MAX_CHILDREN)):
            if elems is not None:  # sparse: label non-zeros by their (row,col)
                label = '(%i,%i)' % (int(elems[2 * i]), int(elems[2 * i + 1]))
            else:
                label = _index_label(i, nd, d1, d2)
            yield (label, p[i])
        if N > MAX_CHILDREN:
            yield _more(N - MAX_CHILDREN)
        J = _array_jac(v)
        if J is not None:
            yield ('jac', J)
        for name in ('p', 'isReference', 'M', 'special'):
            yield (name, v[name])


class GraphPrinter:
    def __init__(self, val):
        self.val = val

    @_safe
    def to_string(self):
        return '<%i nodes>' % int(self.val['N'])

    def children(self):
        v = self.val
        try:
            N, p = int(v['N']), v['p']
        except _ERR:
            return
        for i in range(min(N, MAX_CHILDREN)):
            label = '(%i)' % i
            try:
                k = _str(p[i].dereference()['key'])
                if k:
                    label += ' ' + k
            except _ERR:
                pass
            yield (label, p[i])
        if N > MAX_CHILDREN:
            yield _more(N - MAX_CHILDREN)
        for name in ('isNodeOfGraph', 'isIndexed', 'isDoubleLinked'):
            yield (name, v[name])


def _node_name(n):
    k = _str(n['key'])
    return k if k else '(%i)' % int(n['index'])


class NodePrinter:
    """rai::Node / rai::Node_typed<T>, shown as 'key(parent1 parent2)'."""
    def __init__(self, val):
        try:  # a Node is really a Node_typed<T>: cast to see 'value'
            val = val.cast(val.dynamic_type)
        except _ERR:
            pass
        self.val = val

    @_safe
    def to_string(self):
        pars = self.val['parents']
        names = [_node_name(pars['p'][i].dereference()) for i in range(int(pars['N']))]
        return '%s(%s)' % (_node_name(self.val), ' '.join(names))

    def children(self):
        v = self.val
        try:
            yield ('value', v['value'])   # only in Node_typed<T>
        except gdb.error:
            pass
        for name in ('key', 'parents', 'numChildren', 'children', 'index', 'container'):
            yield (name, v[name])


class VectorPrinter:
    def __init__(self, val):
        self.val = val

    @_safe
    def to_string(self):
        v = self.val
        return '[%.3g %.3g %.3g]' % (float(v['x']), float(v['y']), float(v['z']))

    def children(self):
        v = self.val
        for name in ('x', 'y', 'z', 'isZero'):
            yield (name, v[name])
        try:
            x, y, z = float(v['x']), float(v['y']), float(v['z'])
            yield ('length', gdb.Value(math.sqrt(x * x + y * y + z * z)))
        except _ERR:
            pass


class QuaternionPrinter:
    def __init__(self, val):
        self.val = val

    @_safe
    def to_string(self):
        v = self.val
        return '[%.3f %.3f %.3f %.3f]' % tuple(float(v[c]) for c in 'wxyz')

    def children(self):
        v = self.val
        for name in ('w', 'x', 'y', 'z', 'isZero'):
            yield (name, v[name])
        try:
            w = max(-1., min(1., float(v['w'])))
            yield ('degrees', gdb.Value(360.0 / math.pi * math.acos(abs(w))))
        except _ERR:
            pass


class TransformationPrinter:
    def __init__(self, val):
        self.val = val

    @_safe
    def to_string(self):
        p, q = self.val['pos'], self.val['rot']
        return '[%.3g %.3g %.3g | %.3f %.3f %.3f %.3f]' % (
            float(p['x']), float(p['y']), float(p['z']),
            float(q['w']), float(q['x']), float(q['y']), float(q['z']))

    def children(self):
        yield ('pos', self.val['pos'])
        yield ('rot', self.val['rot'])


class FramePrinter:
    def __init__(self, val):
        self.val = val

    @_safe
    def to_string(self):
        return '(%i) %s' % (int(self.val['ID']), _str(self.val['name']))

    def children(self):
        return _fields(self.val)


class FramePtrPrinter:
    """rai::Frame* shown as '(ID) name' instead of the address; expands to the frame's fields."""
    def __init__(self, val):
        self.val = val

    @_safe
    def to_string(self):
        if int(self.val) == 0:
            return '0x0'
        f = _complete(self.val.dereference())
        return '(%i) %s' % (int(f['ID']), _str(f['name']))

    def children(self):
        try:
            if int(self.val) == 0:
                return
            f = self.val.dereference()
        except _ERR:
            return
        yield from _fields(f)


class PointerPrinters(gdb.printing.PrettyPrinter):
    """The regexp collection only matches struct names, so pointers need their own lookup."""
    def __init__(self):
        super().__init__('rai-pointers')

    def __call__(self, val):
        t = val.type.strip_typedefs()
        if t.code != gdb.TYPE_CODE_PTR:
            return None
        target = t.target().strip_typedefs()
        if target.name == 'rai::Frame' or target.tag == 'rai::Frame':
            return FramePtrPrinter(val)
        return None


def build_printer():
    pp = gdb.printing.RegexpCollectionPrettyPrinter('rai')
    pp.add_printer('String', '^rai::String$', StringPrinter)
    pp.add_printer('Enum', '^rai::Enum<.*>$', EnumPrinter)
    pp.add_printer('Graph', '^rai::Graph$', GraphPrinter)
    pp.add_printer('Array', '^rai::Array<.*>$', ArrayPrinter)
    pp.add_printer('ArrayDouble', '^rai::ArrayDouble$', ArrayPrinter)
    pp.add_printer('Node', '^rai::Node$', NodePrinter)
    pp.add_printer('Node_typed', '^rai::Node_typed<.*>$', NodePrinter)
    pp.add_printer('Vector', '^rai::Vector$', VectorPrinter)
    pp.add_printer('Quaternion', '^rai::Quaternion$', QuaternionPrinter)
    pp.add_printer('Transformation', '^rai::Transformation$', TransformationPrinter)
    pp.add_printer('Frame', '^rai::Frame$', FramePrinter)
    return pp


def register_rai_printers(objfile=None):
    gdb.printing.register_pretty_printer(objfile, build_printer(), replace=True)
    gdb.printing.register_pretty_printer(objfile, PointerPrinters(), replace=True)
