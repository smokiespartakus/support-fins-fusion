"""Support Fins - Fusion add-in.

For plates (or any flat-faced part) that will be printed tilted, resting on
one edge, at an angle such as 45 degrees. You pick:

  * the face that will face down toward the print bed, and
  * the edge of that face that rests on the bed.

The add-in then fills the wedge between the bed and that face with thin
triangular fins, spread along the edge. Each fin has one side along the
face, one side square to the face, and its long side flat on the bed, so
it prints without supports and holds the part up.

The part's orientation in Fusion does not matter: the print orientation is
worked out from the face and edge alone. Turn the part in the slicer.

Each fin stands a little off the part and is held to it by small tabs (at
least one at the top and one at the bottom), so it breaks off after
printing. An optional snap-off gap between the tabs and the part makes that
even easier. Each fin also has a flat foot on the bed for stability.
"""

import json
import math
import os
import traceback

import adsk.core
import adsk.fusion

CMD_ID = 'SupportFins_AddFinsCmd'
CMD_NAME = 'Support Fins'
CMD_DESC = ('Add triangular support fins under a face that will be printed '
            'tilted, resting on one of its edges.')
PANEL_ID = 'SolidCreatePanel'

OP_NEW = 'New bodies (separate fins)'
OP_JOIN = 'Join to part'
PLACE_EVEN = 'Evenly spread'
PLACE_ENDS = 'Outer fins near the ends'
SHAPE_DOWN = 'Straight down to the bed'
SHAPE_SQUARE = 'Square to the part'

_app = None
_ui = None
_handlers = []

# Last-used settings, so the dialog reopens with what you used before.
# Lengths are in cm and angles in radians (Fusion's internal units).
_last = {
    'tilt': math.radians(45.0),
    'shape': SHAPE_DOWN,
    'count': 3,
    'placement': PLACE_EVEN,
    'inset': 0.3,
    'reach': 100,
    'thickness': 0.12,
    'foot_w': 1.2,
    'foot_h': 0.06,
    'gap': 0.0,
    'tab_len': 0.2,
    'tabs': 2,
    'tab_size': 0.2,
    'op': OP_NEW,
}


def _version():
    """Version from the manifest, so it is defined in one place."""
    try:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            'SupportFins.manifest')
        with open(path, encoding='utf-8') as f:
            return json.load(f).get('version', '?')
    except Exception:
        return '?'


# --------------------------------------------------------------------------
# Small vector helpers on plain tuples
# --------------------------------------------------------------------------

def _add(*vs):
    return (sum(v[0] for v in vs), sum(v[1] for v in vs), sum(v[2] for v in vs))


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _mul(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _len(a):
    return math.sqrt(_dot(a, a))


def _norm(a):
    n = _len(a)
    return _mul(a, 1.0 / n) if n > 1e-12 else None


def _pt(a):
    return adsk.core.Point3D.create(a[0], a[1], a[2])


def _vec(a):
    return adsk.core.Vector3D.create(a[0], a[1], a[2])


def _tup(p):
    return (p.x, p.y, p.z)


# --------------------------------------------------------------------------
# Geometry
# --------------------------------------------------------------------------

class _Frame:
    """Print frame worked out from the chosen face and edge.

    s, e  : start of the edge and its unit direction (fins are spaced along it)
    length: edge length
    w     : unit direction in the face, square to the edge, into the face
    n     : unit face normal, pointing out of the part (toward the bed)
    width : how far the face reaches from the edge along w
    body  : the part the face belongs to
    """


def _make_frame(face, edge):
    """Return (_Frame, error message)."""
    if face.geometry.surfaceType != adsk.core.SurfaceTypes.PlaneSurfaceType:
        return None, 'The face must be flat.'
    if edge.geometry.curveType != adsk.core.Curve3DTypes.Line3DCurveType:
        return None, 'The edge must be straight.'

    f = _Frame()
    f.body = face.body
    f.s = _tup(edge.startVertex.geometry)
    t = _tup(edge.endVertex.geometry)
    f.length = _len(_sub(t, f.s))
    f.e = _norm(_sub(t, f.s))
    if f.e is None:
        return None, 'The edge is too short.'

    plane = face.geometry
    n = _norm(_tup(plane.normal))
    origin = _tup(plane.origin)
    # The edge has to lie in the face's plane.
    for p in (f.s, t):
        if abs(_dot(_sub(p, origin), n)) > 1e-4:
            return None, 'Pick an edge that belongs to the selected face.'

    # Make the normal point out of the part.
    c = _tup(face.centroid)
    probe = _add(c, _mul(n, 0.01))
    if f.body.pointContainment(_pt(probe)) == \
            adsk.fusion.PointContainment.PointInsidePointContainment:
        n = _mul(n, -1.0)
    f.n = n

    # In-face direction from the edge toward the rest of the face.
    w = _cross(n, f.e)
    if _dot(_sub(c, f.s), w) < 0:
        w = _mul(w, -1.0)
    f.w = w

    f.width = 0.0
    for i in range(face.vertices.count):
        v = _tup(face.vertices.item(i).geometry)
        f.width = max(f.width, _dot(_sub(v, f.s), w))
    if f.width <= 1e-4:
        return None, 'The face does not extend away from that edge.'
    return f, None


def _subtract_body(tbm, fin, body, out_dir, side_dir, gap):
    """Cut the part out of the fin. With a gap, also cut copies of the part
    shifted by `gap` in a half-circle around `out_dir` (within the fin's
    plane), which approximates growing the part by the gap."""
    offsets = [None]
    if gap > 0:
        steps = 8
        for i in range(steps + 1):
            a = -math.pi / 2.0 + math.pi * i / steps
            offsets.append(_add(_mul(out_dir, gap * math.cos(a)),
                                _mul(side_dir, gap * math.sin(a))))
    for off in offsets:
        tool = tbm.copy(body)
        if off is not None:
            m = adsk.core.Matrix3D.create()
            m.translation = _vec(off)
            tbm.transform(tool, m)
        tbm.booleanOperation(fin, tool,
                             adsk.fusion.BooleanTypes.DifferenceBooleanType)


def _fin_positions(length, count, placement, inset, thickness):
    """Distances along the edge for the fin centres."""
    if placement == PLACE_ENDS:
        lo = inset + thickness / 2.0
        hi = length - lo
        if count == 1 or hi <= lo:
            return [length / 2.0] * (1 if hi <= lo else count)
        return [lo + (hi - lo) * i / (count - 1) for i in range(count)]
    return [length * (i + 0.5) / count for i in range(count)]


def _tab_positions(a, tan_t, clear, tabs, tab_size, vertical=False):
    """Distances up the face for the tabs: always one at the bottom (near
    the bed edge, where the fin is just deep enough to hold a tab) and one
    at the top, with any others spread evenly between. A vertical fin
    tapers to a point at the top too, so its top tab sits a little lower."""
    lo = (clear + 0.1) / tan_t + tab_size / 2.0
    hi = a - tab_size / 2.0
    if vertical:
        hi -= (clear + 0.1) * tan_t
    if hi <= lo:
        return [a / 2.0]
    tabs = max(tabs, 2)
    return [lo + (hi - lo) * k / (tabs - 1) for k in range(tabs)]


def _rounded_pad(tbm, center, l_dir, w_dir, h_dir, length, width, height,
                 radius):
    """A flat pad with rounded corners (seen from above): two crossing boxes
    plus a cylinder at each corner. The temporary B-Rep API has no fillet,
    so this builds the filleted shape directly."""
    def box(l, w):
        return tbm.createBox(adsk.core.OrientedBoundingBox3D.create(
            _pt(center), _vec(l_dir), _vec(w_dir), l, w, height))

    r = min(radius, length / 2.0, width / 2.0) - 1e-4
    if r <= 1e-3:
        return box(length, width)

    pad = box(length - 2.0 * r, width)
    union = adsk.fusion.BooleanTypes.UnionBooleanType
    tbm.booleanOperation(pad, box(length, width - 2.0 * r), union)
    for sl in (-1.0, 1.0):
        for sw in (-1.0, 1.0):
            c = _add(center, _mul(l_dir, sl * (length / 2.0 - r)),
                     _mul(w_dir, sw * (width / 2.0 - r)))
            cyl = tbm.createCylinderOrCone(
                _pt(_add(c, _mul(h_dir, -height / 2.0))), r,
                _pt(_add(c, _mul(h_dir, height / 2.0))), r)
            tbm.booleanOperation(pad, cyl, union)
    return pad


def _build_fins(fr, tilt, count, reach, thickness, gap, tabs, tab_len,
                tab_size, foot_w, foot_h, placement, inset, shape):
    """Create the fins as temporary B-Rep bodies in world coordinates.

    In the fin's plane we use (w, n): w runs along the face away from the
    edge, n points out of the face. With the part tilted by `tilt`, the bed
    is the line through the edge at angle `tilt` from the face, so a fin is
    the triangle with corners O = edge, P = a along the face, and Q on the
    bed, whose side O-Q lies on the bed. Q is either
        square to the part:  P + a*tan(tilt) out of the face, or
        straight down:       right below P, so P-Q is vertical.

    The fin stands `tab_len + gap` off the part. Tabs `tab_len` long reach
    from the fin toward the part and stop `gap` short of it (0 = touching).

    Returns (fins, messages)."""
    tbm = adsk.fusion.TemporaryBRepManager.get()
    messages = []

    sin_t, cos_t = math.sin(tilt), math.cos(tilt)
    up = _sub(_mul(fr.w, sin_t), _mul(fr.n, cos_t))      # away from the bed
    along_bed = _add(_mul(fr.w, cos_t), _mul(fr.n, sin_t))

    a = fr.width * reach / 100.0
    b = a * math.tan(tilt)
    clear = tab_len + gap                   # fin's distance from the part
    if b <= clear + 1e-3:
        return [], ['The fins would be too small: raise the reach or angle.']
    big = 4.0 * (a + b + fr.length) + 1.0

    positions = _fin_positions(fr.length, count, placement, inset, thickness)
    spacing = min((positions[i + 1] - positions[i]
                   for i in range(len(positions) - 1)), default=fr.length)
    if max(thickness, foot_w) > spacing:
        messages.append('Fins or feet are wider than their spacing and '
                        'will overlap.')
    vertical = shape == SHAPE_DOWN
    # Length of the fin's bed side, O to Q.
    foot_len = a * cos_t if vertical else a / cos_t
    p_rel = _mul(fr.w, a)                   # P, relative to O

    fins = []
    for c in positions:
        o = _add(fr.s, _mul(fr.e, c))       # where the fin meets the edge

        def bed_half_space():
            # Everything on the part's side of the bed.
            return tbm.createBox(adsk.core.OrientedBoundingBox3D.create(
                _pt(_add(o, _mul(up, big / 2.0))), _vec(along_bed),
                _vec(fr.e), big, big, big))

        # Plate from the face (plus clearance) out to b, and along the
        # face to a.
        rect = tbm.createBox(adsk.core.OrientedBoundingBox3D.create(
            _pt(_add(o, _mul(fr.w, a / 2.0), _mul(fr.n, (clear + b) / 2.0))),
            _vec(fr.w), _vec(fr.e), a, thickness, b - clear))
        # Trim to the triangle: keep only what is above the bed.
        tbm.booleanOperation(rect, bed_half_space(),
                             adsk.fusion.BooleanTypes.IntersectionBooleanType)
        if vertical:
            # ...and only what is on the edge's side of the vertical
            # plane through P.
            behind_p = tbm.createBox(adsk.core.OrientedBoundingBox3D.create(
                _pt(_add(o, p_rel, _mul(along_bed, -big / 2.0))),
                _vec(up), _vec(fr.e), big, big, big))
            tbm.booleanOperation(
                rect, behind_p,
                adsk.fusion.BooleanTypes.IntersectionBooleanType)

        # Foot: a flat pad on the bed under the fin's bed side, wider than
        # the fin so it stands steady, but cut off at the ends of the edge
        # so it never sticks out past the part's sides. It starts where the
        # part's face (plus the clearance) is higher than the foot, so the
        # cut below does not chop off its rounded end.
        f_lo = max(c - foot_w / 2.0, 0.0)
        f_hi = min(c + foot_w / 2.0, fr.length)
        s0 = (clear + foot_h * cos_t) / sin_t + 0.01
        if foot_w > thickness and foot_h > 0 and f_hi - f_lo > 1e-4 \
                and foot_len - s0 > 1e-3:
            f_mid = (f_lo + f_hi) / 2.0 - c
            foot = _rounded_pad(
                tbm, _add(o, _mul(fr.e, f_mid),
                          _mul(along_bed, (s0 + foot_len) / 2.0),
                          _mul(up, foot_h / 2.0)),
                along_bed, fr.e, up, foot_len - s0, f_hi - f_lo, foot_h,
                (foot_w - thickness) / 2.0)
            tbm.booleanOperation(rect, foot,
                                 adsk.fusion.BooleanTypes.UnionBooleanType)

        # Keep clear of the rest of the part (lips, ribs, holes...).
        _subtract_body(tbm, rect, fr.body, fr.n, fr.w, clear)

        if tab_len > 0:
            for wk in _tab_positions(a, math.tan(tilt), clear, tabs, tab_size,
                                     vertical):
                # From just inside the part out into the fin; the part
                # (grown by the snap-off gap) is cut away below.
                n0, n1 = -0.05, clear + 0.05
                tab = tbm.createBox(adsk.core.OrientedBoundingBox3D.create(
                    _pt(_add(o, _mul(fr.w, wk), _mul(fr.n, (n0 + n1) / 2.0))),
                    _vec(fr.w), _vec(fr.e), tab_size, thickness, n1 - n0))
                tbm.booleanOperation(
                    tab, bed_half_space(),
                    adsk.fusion.BooleanTypes.IntersectionBooleanType)
                _subtract_body(tbm, tab, fr.body, fr.n, fr.w, gap)
                if tab.faces.count:
                    tbm.booleanOperation(
                        rect, tab, adsk.fusion.BooleanTypes.UnionBooleanType)

        if rect.faces.count:
            fins.append(rect)

    if len(fins) < len(positions):
        messages.append('{} fin(s) came out empty and were skipped.'
                        .format(len(positions) - len(fins)))
    return fins, messages


def _apply(inputs):
    """Read the dialog, build the fins and add them to the design."""
    face = adsk.fusion.BRepFace.cast(inputs.itemById('face').selection(0).entity)
    edge = adsk.fusion.BRepEdge.cast(inputs.itemById('edge').selection(0).entity)
    fr, err = _make_frame(face, edge)
    if fr is None:
        return False, [err]

    vals = dict(
        tilt=inputs.itemById('tilt').value,
        count=inputs.itemById('count').value,
        reach=inputs.itemById('reach').value,
        thickness=inputs.itemById('thickness').value,
        gap=inputs.itemById('gap').value,
        tab_len=inputs.itemById('tabLen').value,
        tabs=inputs.itemById('tabs').value,
        tab_size=inputs.itemById('tabSize').value,
        foot_w=inputs.itemById('footW').value,
        foot_h=inputs.itemById('footH').value,
        placement=inputs.itemById('placement').selectedItem.name,
        shape=inputs.itemById('shape').selectedItem.name,
        inset=inputs.itemById('inset').value,
    )
    op = inputs.itemById('op').selectedItem.name
    _last.update(vals, op=op)

    fins, messages = _build_fins(fr, **vals)
    if not fins:
        return False, messages or ['No fins could be created.']

    tbm = adsk.fusion.TemporaryBRepManager.get()
    design = adsk.fusion.Design.cast(_app.activeProduct)

    # Fins were built in world coordinates; move them into the part's
    # component if it lives inside an occurrence.
    body = fr.body
    native = body
    if body.assemblyContext:
        native = body.nativeObject
        m = body.assemblyContext.transform2.copy()
        m.invert()
        for f in fins:
            tbm.transform(f, m)
    comp = native.parentComponent

    created = []
    if design.designType == adsk.fusion.DesignTypes.ParametricDesignType:
        bf = comp.features.baseFeatures.add()
        bf.name = 'Support Fins'
        bf.startEdit()
        for f in fins:
            comp.bRepBodies.add(f, bf)
        bf.finishEdit()
        for i in range(bf.bodies.count):
            created.append(bf.bodies.item(i))
    else:
        for f in fins:
            created.append(comp.bRepBodies.add(f))

    for i, b in enumerate(created):
        b.name = 'Support Fin {}'.format(i + 1)

    if op == OP_JOIN:
        tools = adsk.core.ObjectCollection.create()
        for b in created:
            tools.add(b)
        ci = comp.features.combineFeatures.createInput(native, tools)
        ci.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation
        ci.isKeepToolBodies = False
        comp.features.combineFeatures.add(ci)

    return True, messages


# --------------------------------------------------------------------------
# Command handlers
# --------------------------------------------------------------------------

class CommandCreatedHandler(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        try:
            cmd = args.command
            inputs = cmd.commandInputs

            ver = inputs.addTextBoxCommandInput(
                'version', 'Version', 'v' + _version(), 1, True)
            ver.isFullWidth = False

            face = inputs.addSelectionInput(
                'face', 'Bottom face',
                'The flat face that will face down toward the print bed')
            face.addSelectionFilter('PlanarFaces')
            face.setSelectionLimits(1, 1)

            edge = inputs.addSelectionInput(
                'edge', 'Bed edge',
                'The straight edge of that face that rests on the print bed')
            edge.addSelectionFilter('LinearEdges')
            edge.setSelectionLimits(1, 1)

            tilt = inputs.addValueInput(
                'tilt', 'Print angle', 'deg',
                adsk.core.ValueInput.createByReal(_last['tilt']))
            tilt.tooltip = ('Angle between the face and the print bed. The '
                            'fins\' sides on the bed follow this angle.')

            shape = inputs.addDropDownCommandInput(
                'shape', 'Fin shape',
                adsk.core.DropDownStyles.TextListDropDownStyle)
            shape.listItems.add(SHAPE_DOWN, _last['shape'] == SHAPE_DOWN)
            shape.listItems.add(SHAPE_SQUARE, _last['shape'] == SHAPE_SQUARE)
            shape.tooltip = ('Straight down: the fin\'s outer edge drops '
                             'vertically from the part to the bed. Square to '
                             'the part: the outer edge stands at 90 degrees to '
                             'the face, so the fin reaches further out.')

            inputs.addIntegerSpinnerCommandInput(
                'count', 'Number of fins', 1, 50, 1, _last['count'])
            place = inputs.addDropDownCommandInput(
                'placement', 'Placement',
                adsk.core.DropDownStyles.TextListDropDownStyle)
            place.listItems.add(PLACE_EVEN, _last['placement'] == PLACE_EVEN)
            place.listItems.add(PLACE_ENDS, _last['placement'] == PLACE_ENDS)
            place.tooltip = ('Evenly spread: equal spacing, with half a '
                             'space at each end. Outer fins near the ends: '
                             'the first and last fin sit "End inset" from the '
                             'ends of the edge, the rest evenly between.')
            inset = inputs.addValueInput(
                'inset', 'End inset', 'mm',
                adsk.core.ValueInput.createByReal(_last['inset']))
            inset.tooltip = ('Distance from each end of the edge to the side '
                             'of the outermost fin.')
            reach = inputs.addIntegerSpinnerCommandInput(
                'reach', 'Fin reach (%)', 5, 100, 5, _last['reach'])
            reach.tooltip = ('How far up the face the fins go, as a share of '
                             'the face\'s width measured from the bed edge.')
            inputs.addValueInput(
                'thickness', 'Fin thickness', 'mm',
                adsk.core.ValueInput.createByReal(_last['thickness']))
            foot_w = inputs.addValueInput(
                'footW', 'Foot width', 'mm',
                adsk.core.ValueInput.createByReal(_last['foot_w']))
            foot_w.tooltip = ('Width of the flat foot under each fin, on the '
                              'bed. Its corners are rounded with a radius of '
                              '(foot width - fin thickness) / 2, so they meet '
                              'the fin\'s sides. Set it to the fin thickness '
                              'or less for no foot.')
            foot_h = inputs.addValueInput(
                'footH', 'Foot height', 'mm',
                adsk.core.ValueInput.createByReal(_last['foot_h']))
            foot_h.tooltip = 'Thickness of the foot. A few layers is plenty.'

            tabs = inputs.addIntegerSpinnerCommandInput(
                'tabs', 'Tabs per fin', 2, 20, 1, max(2, _last['tabs']))
            tabs.tooltip = ('Small bridges that hold each fin to the part. '
                            'There is always one at the top and one at the '
                            'bottom; extra tabs go between.')
            tab_len = inputs.addValueInput(
                'tabLen', 'Tab length', 'mm',
                adsk.core.ValueInput.createByReal(_last['tab_len']))
            tab_len.tooltip = ('How far each tab reaches from the fin toward '
                               'the part, which sets how far the fin stands '
                               'off the part. 0 puts the fin against the '
                               'part with no tabs.')
            tab_size = inputs.addValueInput(
                'tabSize', 'Tab width', 'mm',
                adsk.core.ValueInput.createByReal(_last['tab_size']))
            tab_size.tooltip = ('Width of each tab along the face. Narrower '
                                'snaps off easier.')
            gap = inputs.addValueInput(
                'gap', 'Snap-off gap', 'mm',
                adsk.core.ValueInput.createByReal(_last['gap']))
            gap.tooltip = ('Gap between the end of each tab and the part. '
                           '0 makes the tabs touch the part.')

            op = inputs.addDropDownCommandInput(
                'op', 'Result', adsk.core.DropDownStyles.TextListDropDownStyle)
            op.listItems.add(OP_NEW, _last['op'] == OP_NEW)
            op.listItems.add(OP_JOIN, _last['op'] == OP_JOIN)

            _update_tab_inputs(inputs)

            for cls, event in ((ExecuteHandler, cmd.execute),
                               (PreviewHandler, cmd.executePreview),
                               (ValidateHandler, cmd.validateInputs),
                               (InputChangedHandler, cmd.inputChanged)):
                h = cls()
                event.add(h)
                _handlers.append(h)
        except Exception:
            _ui.messageBox('Failed:\n{}'.format(traceback.format_exc()))


class ExecuteHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            ok, messages = _apply(args.command.commandInputs)
            if not ok:
                args.executeFailed = True
                args.executeFailedMessage = '\n'.join(messages)
            elif messages:
                _ui.messageBox('\n'.join(messages), CMD_NAME)
        except Exception:
            args.executeFailed = True
            _ui.messageBox('Failed:\n{}'.format(traceback.format_exc()))


class PreviewHandler(adsk.core.CommandEventHandler):
    def notify(self, args):
        try:
            _apply(args.command.commandInputs)
            # Do not reuse the preview as the result, so that OK always runs
            # the full command and reports any warnings.
            args.isValidResult = False
        except Exception:
            pass


class ValidateHandler(adsk.core.ValidateInputsEventHandler):
    def notify(self, args):
        inputs = args.inputs
        try:
            ok = (inputs.itemById('face').selectionCount == 1 and
                  inputs.itemById('edge').selectionCount == 1)
            tilt = inputs.itemById('tilt')
            ok = ok and tilt.isValidExpression and \
                math.radians(5) <= tilt.value <= math.radians(85)
            th = inputs.itemById('thickness')
            ok = ok and th.isValidExpression and th.value > 0
            for vid in ('gap', 'tabLen', 'footW', 'footH', 'inset'):
                v = inputs.itemById(vid)
                ok = ok and v.isValidExpression and v.value >= 0
            tab_size = inputs.itemById('tabSize')
            if ok and inputs.itemById('tabLen').value > 0:
                ok = tab_size.isValidExpression and tab_size.value > 0
            args.areInputsValid = ok
        except Exception:
            args.areInputsValid = False


class InputChangedHandler(adsk.core.InputChangedEventHandler):
    def notify(self, args):
        try:
            inputs = args.inputs
            # After picking the face, move straight on to picking the edge.
            if args.input.id == 'face' and \
                    inputs.itemById('face').selectionCount == 1:
                inputs.itemById('edge').hasFocus = True
            _update_tab_inputs(inputs)
        except Exception:
            pass


def _update_tab_inputs(inputs):
    """Grey out settings that do not apply: tab settings need a tab length,
    and the end inset only applies to the 'near the ends' placement."""
    try:
        tl = inputs.itemById('tabLen')
        has_tabs = tl.isValidExpression and tl.value > 0
        inputs.itemById('tabs').isEnabled = has_tabs
        inputs.itemById('tabSize').isEnabled = has_tabs
        inputs.itemById('inset').isEnabled = (
            inputs.itemById('placement').selectedItem.name == PLACE_ENDS)
    except Exception:
        pass


# --------------------------------------------------------------------------
# Add-in entry points
# --------------------------------------------------------------------------

def run(context):
    global _app, _ui
    try:
        _app = adsk.core.Application.get()
        _ui = _app.userInterface

        res = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           'resources')
        if not os.path.isdir(res):
            res = ''

        cmd_def = _ui.commandDefinitions.itemById(CMD_ID)
        if cmd_def:
            cmd_def.deleteMe()
        cmd_def = _ui.commandDefinitions.addButtonDefinition(
            CMD_ID, CMD_NAME, '{} (v{})'.format(CMD_DESC, _version()), res)

        on_created = CommandCreatedHandler()
        cmd_def.commandCreated.add(on_created)
        _handlers.append(on_created)

        panel = _ui.allToolbarPanels.itemById(PANEL_ID)
        if panel:
            ctrl = panel.controls.itemById(CMD_ID)
            if ctrl:
                ctrl.deleteMe()
            panel.controls.addCommand(cmd_def)
    except Exception:
        if _ui:
            _ui.messageBox('Failed:\n{}'.format(traceback.format_exc()))


def stop(context):
    try:
        panel = _ui.allToolbarPanels.itemById(PANEL_ID)
        if panel:
            ctrl = panel.controls.itemById(CMD_ID)
            if ctrl:
                ctrl.deleteMe()
        cmd_def = _ui.commandDefinitions.itemById(CMD_ID)
        if cmd_def:
            cmd_def.deleteMe()
    except Exception:
        if _ui:
            _ui.messageBox('Failed:\n{}'.format(traceback.format_exc()))
