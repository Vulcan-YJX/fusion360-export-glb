"""Fusion script entry point. Reads the active design without changing or saving it."""
from datetime import datetime
import json
import math
from pathlib import Path
import re
import tempfile
import traceback

import adsk.core as core
import adsk.fusion as fusion

from . import sim_format as fmt

CM_TO_M = .01
JOINT_TYPES = fusion.JointTypes
MOTION_TYPES = fusion.JointMotionTypes
K300_TITLE = 'Ultron CNC K300 - Motor Linked 5-Axis'


def matrix(m):
    if not m:
        raise ValueError('Fusion did not provide a transform.')
    out = [m.getCell(r, c) * (CM_TO_M if c == 3 and r < 3 else 1)
           for c in range(4) for r in range(4)]
    axes = [out[c:c+3] for c in (0, 4, 8)]
    a, b, c = axes
    det = sum(a[i]*(b[(i+1)%3]*c[(i+2)%3]-b[(i+2)%3]*c[(i+1)%3]) for i in range(3))
    if (not math.isclose(det, 1, abs_tol=1e-7) or
            any(abs(sum(x*y for x,y in zip(v,w))-(i == j)) > 1e-7
                for i,v in enumerate(axes) for j,w in enumerate(axes))):
        raise ValueError('Non-rigid or reflected occurrence/joint transform is not supported.')
    return out


def native(obj):
    return obj.nativeObject or obj


def check_feature(obj, warnings):
    if not obj.isValid:
        raise ValueError('Fusion returned an invalid constraint object.')
    if obj.isSuppressed:
        return False
    health = getattr(obj, 'healthState', None)
    if health is not None and health != fusion.FeatureHealthStates.HealthyFeatureHealthState:
        msg = f'{obj.name}: {getattr(obj, "errorOrWarningMessage", "") or "Fusion health state " + str(health)}'
        if health != fusion.FeatureHealthStates.WarningFeatureHealthState:
            raise ValueError(msg)
        warnings.append(msg)
    return True


def lims(limits, scale):
    return {key: getattr(limits, key + 'Value')*scale if getattr(limits, 'is'+key.title()+'ValueEnabled') else None
            for key in ('minimum', 'maximum', 'rest')}


def direction(v):
    xyz = v.asArray() if v else ()
    if not xyz or not (norm := math.hypot(*xyz)):
        raise ValueError('Fusion did not provide a usable joint axis.')
    return [x/norm for x in xyz]


def joint_data(j, part_ids, owner_id, identifier):
    endpoints = [j.occurrenceOne, j.occurrenceTwo]
    if any(not o for o in endpoints):
        raise ValueError(f'{j.name}: missing occurrence endpoint.')
    parts = [part_ids[o.fullPathName] for o in endpoints]
    if parts[0] == parts[1]:
        raise ValueError(f'{j.name}: both endpoints resolve to the same occurrence.')
    out = {'id': identifier, 'name': j.name, 'owner': owner_id, 'parts': parts,
           'source': 'asBuiltJoint' if j.objectType == fusion.AsBuiltJoint.classType() else 'joint'}
    m = j.jointMotion
    if not m:
        raise ValueError(f'{j.name}: joint motion unavailable.')
    kind = m.jointType
    if kind == JOINT_TYPES.RigidJointType:
        return dict(out, type='fixed')
    if kind == JOINT_TYPES.RevoluteJointType:
        m = fusion.RevoluteJointMotion.cast(m)
        out.update(type='revolute', unit='rad', referenceValue=m.rotationValue,
                   limits=lims(m.rotationLimits, 1), axisWorldAtReference=direction(m.rotationAxisVector))
    elif kind == JOINT_TYPES.SliderJointType:
        m = fusion.SliderJointMotion.cast(m)
        out.update(type='prismatic', unit='m', referenceValue=m.slideValue*CM_TO_M,
                   limits=lims(m.slideLimits, CM_TO_M), axisWorldAtReference=direction(m.slideDirectionVector))
    else:
        raise ValueError(f'{j.name}: unsupported Fusion joint type {kind}; no motion was silently discarded.')
    if out['source'] == 'asBuiltJoint':
        geom = matrix(j.transform)
    else:
        # Occurrence Two is the reference side of the ordinary Joint.
        geom = matrix(j.geometryTwoTransform)
    out['pivotWorldAtReferenceM'] = geom[12:15]
    return out


def body_color(body):
    try:
        props = body.appearance.appearanceProperties
        for key in ('opaque_albedo', 'transparent_color', 'metal_color', 'layered_diffuse'):
            p = core.ColorProperty.cast(props.itemById(key))
            if p:
                c = p.value
                # Fusion colors are display RGB; glTF baseColorFactor is linear RGB.
                def linear(v):
                    v = v/255
                    return v/12.92 if v <= .04045 else ((v+.055)/1.055)**2.4
                return (linear(c.red), linear(c.green), linear(c.blue), c.opacity/255)
    except (RuntimeError, AttributeError):
        pass
    return (.45, .47, .50, 1.)


def part_mesh(component, owner, glb, include_hidden):
    primitives = []
    for body in component.bRepBodies:
        proxy = body.createForAssemblyContext(owner) if owner else body
        if not proxy:
            raise ValueError(f'{body.name}: could not create a body proxy.')
        if not include_hidden and not proxy.isVisible:
            continue
        # Tessellate the native body: vertices stay in component-local space.
        calc = body.meshManager.createMeshCalculator()
        if not calc.setQuality(fusion.TriangleMeshQualityOptions.NormalQualityTriangleMesh):
            raise ValueError(f'{body.name}: could not configure mesh calculator.')
        mesh = calc.calculate()
        if not mesh or not mesh.triangleCount:
            raise ValueError(f'{body.name}: Fusion returned an empty mesh.')
        try:
            primitives.append(glb.primitive([v*CM_TO_M for v in mesh.nodeCoordinatesAsDouble],
                                            mesh.normalVectorsAsFloat, mesh.nodeIndices, body_color(proxy)))
        except ValueError as e:
            raise ValueError(f'{body.name}: {e}') from e
    return primitives


def resolve_joint(ref, owner_path, lookup, link_name):
    # A nested MotionLink cannot always be proxied by Fusion. Resolve each reference
    # against the native joint and the instance path instead of resolving by name alone.
    target = native(ref)
    candidates = [(path, data) for j, path, data in lookup if j == target]
    if len(candidates) == 1:
        return candidates[0][1]
    ctx = ref.assemblyContext
    path = ctx.fullPathName if ctx else ''
    intended = [p for p in (path, '+'.join(filter(None, (owner_path, path)))) if p]
    for p in dict.fromkeys(reversed(intended)):
        matches = [data for key, data in candidates if key == p]
        if len(matches) == 1:
            return matches[0]
    raise ValueError(f'{link_name}: cannot uniquely resolve linked joint {ref.name!r}.')


def link_data(link, owner_path, lookup, identifier):
    result = {'id': identifier, 'name': link.name}
    refs = [link.jointOne, link.jointTwo]
    if not all(refs):
        raise ValueError(f'{link.name}: a multi-DOF or missing Motion Link endpoint is not supported.')
    params = [link.valueOne, link.valueTwo]
    for i, (ref, motion, param) in enumerate(zip(refs, (link.motionOne, link.motionTwo), params), 1):
        j = resolve_joint(ref, owner_path, lookup, link.name)
        motion_kind = {MOTION_TYPES.RevoluteJointRotateMotionType: ('revolute', 1),
                       MOTION_TYPES.SliderJointSlideMotionType: ('prismatic', CM_TO_M)}.get(motion)
        if not motion_kind or motion_kind[0] != j['type'] or not param:
            raise ValueError(f'{link.name}: incompatible Motion Link endpoint {j["name"]!r}.')
        result['one' if i == 1 else 'two'] = {'joint': j['id'], 'amount': param.value*motion_kind[1],
                                              'unit': j['unit'], 'expression': param.expression}
    a, b = result['one']['amount'], result['two']['amount']
    if not a or not b:
        raise ValueError(f'{link.name}: zero motion link amount.')
    result['twoPerOne'] = (-1 if link.isReversed else 1)*b/a
    result['reversed'] = link.isReversed
    return result


def k300_profile(root, parts, joints, links, tree, warnings):
    tag = root.attributes.itemByName('Ultron', 'title')
    if not tag or tag.value != K300_TITLE:
        return None
    by_label = {}
    for j in joints:
        by_label.setdefault(j['name'].split()[0], []).append(j)
    expected = dict.fromkeys(('X', 'Y', 'Z', 'DRAWER'), 'prismatic')
    expected.update(dict.fromkeys(('A', 'C', 'MX', 'MY', 'MZ', 'MA', 'MC', 'YS', 'ZN'), 'revolute'))
    if any(len(by_label.get(label, [])) != 1 or by_label[label][0]['type'] != kind
           for label, kind in expected.items()):
        warnings.append('K300 detected but the V5 drawer joint signature did not match; profile not assigned.')
        return None
    joint_ids = {label: by_label[label][0]['id'] for label in expected}
    def locate(prefix):
        found = [p['id'] for p in parts if p['name'].startswith(prefix+' ')]
        return found[0] if len(found) == 1 else None
    tcp, stock = locate('02.3b'), locate('03.2b')
    expected_links = [('MX', 'X'), ('MY', 'Y'), ('MY', 'YS'), ('MZ', 'ZN'),
                      ('ZN', 'Z'), ('MA', 'A'), ('MC', 'C')]
    connections = {(l['one']['joint'], l['two']['joint']) for l in links}
    if not tcp or not stock or not all((joint_ids[a], joint_ids[b]) in connections for a,b in expected_links):
        warnings.append('K300 V5 drawer frames or motion links did not match; profile not assigned.')
        return None
    incoming = {e['child']: e for e in tree['edges']}

    def branch(part):
        active = []
        while part in incoming:
            e = incoming[part]
            if e.get('joint') in joint_ids.values():
                active.append(e['joint'])
            part = e['parent']
        return active[::-1]

    if branch(tcp) != [joint_ids[k] for k in 'YXZ'] or branch(stock) != [joint_ids[k] for k in 'AC']:
        raise ValueError('K300 tool or workpiece kinematic branch does not match the authored machine.')
    k300_frames = {'tcp': (tcp, [0, 0, -.086]), 'stockBaseCenter': (stock, [0, 0, 0]),
                   'machineBase': (tree['root'], [0, 0, 0])}
    frames = {key: {'part': part, 'partFromFrame': fmt.IDENTITY[:12] + offset + [1]}
              for key, (part, offset) in k300_frames.items()}
    return {'id': 'ultron-k300-v5-drawer', 'feedAxes': {k: joint_ids[k] for k in 'XYZAC'},
            'auxiliaryAxes': {'drawer': joint_ids['DRAWER']},
            'driveJoints': {axis: joint_ids['M'+axis] for axis in 'XYZAC'},
            'passiveJoints': {k: joint_ids[k] for k in ('YS', 'ZN')}, 'frames': frames,
            'parkJointValues': {j: 0 for j in joint_ids.values()},
            'workOffset': None, 'machineHomeOffsets': None,
            'homeOnlyGeometry': [p['id'] for p in parts if p['name'].startswith('07 ')]}


def capture(design, include_hidden):
    root = design.rootComponent
    owners, parts, ids, fixed = [], [], {}, []
    warnings, joints, rigid_groups, lookup = [], [], [], []

    def visit(component, occ, cad_parent):
        pid = f'p{len(parts)}'
        name = component.name
        part = {'id': pid, 'name': name, 'cadParent': cad_parent,
                'occurrencePath': occ.fullPathName if occ else None,
                'worldFromPartAtReference': matrix(occ.transform2) if occ else fmt.IDENTITY,
                'visibleInFusion': bool(occ.isVisible) if occ else True}
        parts.append(part)
        owners.append((component, occ, part))
        if occ:
            if occ.fullPathName in ids:
                raise ValueError(f'Duplicate Fusion occurrence path: {occ.fullPathName}')
            ids[occ.fullPathName] = pid
            if occ.isGroundToParent:
                fixed.append((cad_parent, pid, 'groundToParent'))
            if occ.isGrounded:
                fixed.append(('p0', pid, 'pinned'))
        for child in (occ.childOccurrences if occ else component.occurrences):
            visit(child.component, child, pid)

    visit(root, None, None)
    for comp, occ, part in owners:
        path = part['occurrencePath'] or ''
        for original in (*comp.joints, *comp.asBuiltJoints):
            if not check_feature(original, warnings):
                continue
            j = original.createForAssemblyContext(occ) if occ else original
            if not j:
                raise ValueError(f'{original.name}: missing assembly-context joint.')
            item = joint_data(j, ids, part['id'], f'j{len(joints)}')
            a, b = (parts[int(p[1:])]['worldFromPartAtReference'] for p in item['parts'])
            item['oneFromTwoAtReference'] = fmt.multiply(fmt.inverse(a), b)
            joints.append(item)
            lookup.append((native(original), path, item))
        for g in comp.rigidGroups:
            if not check_feature(g, warnings):
                continue
            proxy = g.createForAssemblyContext(occ) if occ else g
            if not proxy:
                raise ValueError(f'{g.name}: missing assembly-context rigid group.')
            pids = list(dict.fromkeys(ids[o.fullPathName] for o in proxy.occurrences))
            rigid_groups.append({'name': g.name, 'owner': part['id'], 'parts': pids})
            if pids:
                fixed.extend((pids[0], p, 'rigidGroup') for p in pids[1:])

    links = []
    for comp, occ, _ in owners:
        for link in comp.motionLinks:
            if check_feature(link, warnings):
                links.append(link_data(link, occ.fullPathName if occ else '', lookup, f'ml{len(links)}'))

    tree = fmt.build_tree(parts, joints, fixed)
    for e in tree['edges']:
        if e.get('source') == 'assumedCadParent':
            warnings.append(f'{e["child"]}: unattached subassembly kept fixed to CAD parent at export pose.')
    profile = k300_profile(root, parts, joints, links, tree, warnings)

    glb = fmt.GLB()
    for comp, occ, part in owners:
        visible = include_hidden or part['visibleInFusion']
        primitives = part_mesh(comp, occ, glb, include_hidden) if visible else []
        part['glbNode'] = glb.node(part, primitives)
        part['hasMesh'] = bool(primitives)
        if getattr(comp, 'meshBodies', None) and comp.meshBodies.count:
            warnings.append(f'{part["id"]}: imported mesh bodies are not exported; only B-rep is supported.')
    doc = design.parentDocument
    data_file = doc.dataFile
    source = {'name': doc.name, 'version': data_file.versionNumber if data_file else None,
              'modifiedInFusion': doc.isModified}
    return ({'schema': 'fusion360-export-glb/machine', 'version': 1,
             'source': source,
             'geometry': {'file': 'machine.glb', 'includeHidden': include_hidden,
                          'glbFromMachineWorld': fmt.GLTF_FROM_FUSION},
             'units': {'length': 'm', 'angle': 'rad'}, 'matrixLayout': 'column-major',
             'parts': parts, 'joints': joints, 'rigidGroups': rigid_groups, 'motionLinks': links,
             'kinematicTree': tree, 'profile': profile, 'warnings': warnings}, glb)


def export_design(design, output, *, include_hidden=False):
    """Programmatic entry point; output must be a new directory under an existing directory."""
    output = Path(output)
    if output.exists():
        raise FileExistsError(f'Output already exists: {output}')
    data, glb = capture(design, include_hidden)
    with tempfile.TemporaryDirectory(prefix='.fusion-export-', dir=output.parent) as tmp:
        staged = Path(tmp) / 'bundle'
        staged.mkdir()
        glb.write(staged / 'machine.glb')
        with (staged / 'machine.json').open('w', encoding='utf-8') as f:
            json.dump(data, f, ensure_ascii=False, indent=2, allow_nan=False)
            f.write('\n')
        if output.exists():
            raise FileExistsError(f'Output already exists: {output}')
        staged.rename(output)
    return data


def run(_context):
    app = core.Application.get()
    ui = app.userInterface
    try:
        design = fusion.Design.cast(app.activeProduct)
        if not design:
            ui.messageBox('请先打开一个 Fusion Design 装配。')
            return
        folder = ui.createFolderDialog()
        folder.title = '选择仿真包的输出位置'
        if folder.showDialog() != core.DialogResults.DialogOK:
            return
        result = ui.messageBox('是否导出隐藏的 B-rep 几何？\n是：包含护罩等隐藏件；否：只导出可见几何。\n无论哪种选择，都保留关节和装配结构。',
                               'Fusion Export GLB', core.MessageBoxButtonTypes.YesNoCancelButtonType)
        if result not in (core.DialogResults.DialogYes, core.DialogResults.DialogNo):
            return
        name = re.sub(r'[^\w.-]+', '-', app.activeDocument.name).strip('.-') or 'Fusion'
        output = Path(folder.folder) / f'{name}-{datetime.now():%Y%m%d-%H%M%S-%f}'
        data = export_design(design, output, include_hidden=result == core.DialogResults.DialogYes)
        ui.messageBox(f'已导出到：\n{output}\n\n关节：{len(data["joints"])}；传动链接：{len(data["motionLinks"])}；'
                      f'非树约束：{len(data["kinematicTree"]["closureConstraints"])}。\n'
                      f'警告：{len(data["warnings"])} 条，详见 machine.json。')
    except Exception:
        ui.messageBox('导出失败；没有修改 Fusion 装配。\n\n' + traceback.format_exc())
