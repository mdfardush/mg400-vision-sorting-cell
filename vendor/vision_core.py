"""Named RGB signals and a bounded conditional robot-program interpreter."""
from copy import deepcopy
import json
from pathlib import Path
import cv2
from camera_tools import DEFAULTS, validate_limits
from lidar_monitor import UNKNOWN, ZONES
from mg400_core import Cancelled, ROLES, finite, integer, new_project, validate_project, validate_steps

STABLE_FRAMES = 3
END_FOR = {'If': 'EndIf', 'Repeat': 'EndRepeat', 'While': 'EndWhile'}
CONVEYOR_OUTPUTS = {3: 'Conveyor CTL A (DO3) — Run/Stop', 4: 'Conveyor CTL B (DO4) — Direction'}
OUTPUT_LABELS = {1: 'Vacuum (DO1)', 2: 'Pressure (DO2)', **CONVEYOR_OUTPUTS}


class StopProgram(Exception):
    """The running program reached a Stop row."""


def new_config():
    return dict(version=2, cameras={}, areas=[], robot=new_project(), program=[])


def robot_project(config):
    project = deepcopy(config['robot'])
    project['program'] = []
    return project


SENSOR_KEY = '@sensor'  # where the distance reading sits in a pass snapshot


def check_condition(step, areas):
    source = step.get('source', 'camera')
    if source == 'camera' and step.get('signal') in areas and type(step.get('equals')) is int and step['equals'] in (0, 1):
        return
    if source == 'zone' and step.get('equals') in ZONES:
        return
    if source == 'sensor' and step.get('equals') in ('Object', 'Clear'):
        return
    if source == 'run' and step['type'] == 'While':
        return
    raise ValueError(f"{step['type']} needs a camera signal and 0/1, a LiDAR zone, the distance sensor, or Run requested for While.")


def condition_result(step, snapshot, zone):
    source = step.get('source', 'camera')
    if source == 'zone':
        return 'LiDAR zone', zone, None if zone == UNKNOWN else zone == step['equals']
    if source == 'sensor':
        value = snapshot.get(SENSOR_KEY)
        return 'Distance sensor', value, None if value is None else value == step['equals']
    if source == 'run':
        return 'Run requested', True, True
    signal = step['signal']
    value = snapshot.get(signal)
    return signal, value, None if value is None else value == step['equals']


def parse_program(config):
    """Return a tree; validate structure before any hardware action."""
    ids = {p['id'] for p in config['robot']['points']}
    areas = {a['name'] for a in config['areas']}
    root, stack = [], []
    current = root
    if len(config['program']) > 1000:
        raise ValueError('At most 1000 program rows are allowed.')
    for row, original in enumerate(config['program']):
        step = deepcopy(original)
        kind = step.get('type')
        if kind in END_FOR:
            if len(stack) >= (5 if stack and stack[0][0] == 'While' else 4):
                raise ValueError('At most four nested IF/Repeat blocks are allowed.')
            if kind == 'While' and row != 0:
                raise ValueError('Use one While block to enclose the entire program.')
            if kind in ('If', 'While'):
                check_condition(step, areas)
            else:
                validate_steps([step, {'type':'EndRepeat'}], ids)
            node = dict(step=step, row=row, children=[])
            current.append(node)
            stack.append((kind, current, node))
            current = node['children']
        elif kind in END_FOR.values():
            if not stack or END_FOR[stack[-1][0]] != kind:
                raise ValueError(f'Row {row+1}: mismatched {kind}.')
            if kind == 'EndWhile' and row != len(config['program']) - 1:
                raise ValueError('EndWhile must be the last row.')
            _, parent, node = stack.pop()
            if not current:
                raise ValueError('Blocks must contain actions.')
            current = parent
        else:
            if kind not in ('MoveJ', 'MoveL', 'DO', 'Wait', 'Set speed', 'Stop program'):
                raise ValueError(f'Unsupported action: {kind}')
            if kind == 'Set speed':
                step['percent'] = integer(step.get('percent'), 1, 100, 'Percent of base speed')
            elif kind == 'DO':
                step['channel'] = integer(step.get('channel'), 1, 4, 'DO channel')
                step['on'] = integer(step.get('on'), 0, 1, 'DO state')
            elif kind != 'Stop program':
                validate_steps([step], ids)
                if kind == 'Wait':
                    step['seconds'] = finite(step['seconds'], 'Wait')
            current.append(dict(step=step, row=row))
    if stack:
        raise ValueError('Close every block with its matching END.')
    return root


def validate_config(config, complete=False):
    if config.get('version') != 2:
        raise ValueError('Open a sorting cell project or use Import taught points for an MG400 points project.')
    config['robot']['settings'] = validate_project(robot_project(config))['settings']
    if any(point['source'] != 'real' for point in config['robot']['points']):
        raise ValueError('Use points recorded from the real MG400. Synthetic point projects are unsupported.')
    areas = config['areas']
    if not isinstance(areas, list):
        raise ValueError('Areas must be a list.')
    names = set()
    cameras = config.get('cameras')
    if not isinstance(cameras, dict):
        raise ValueError('Cameras must be listed by number.')
    for key, size in cameras.items():
        if not 0 <= int(key) <= 99 or len(size) != 2 or any(type(v) is not int or not 1 <= v <= 8192 for v in size):
            raise ValueError('Invalid camera profile.')
    for area in areas:
        name = area['name']
        if not isinstance(name,str) or not name.strip() or len(name)>40 or name in names:
            raise ValueError('Area names must be unique and 1-40 characters.')
        names.add(name)
        area['rgb'] = validate_limits(area['rgb'])
        rect = area['rect']
        size = cameras.get(str(area.get('camera')))
        if not size or len(rect)!=4 or any(type(v) is not int for v in rect):
            raise ValueError('Draw an area on a camera image first.')
        w, h = size
        x0,y0,x1,y1=rect
        if not 0 <= x0 < x1 <= w or not 0 <= y0 < y1 <= h:
            raise ValueError('Area must lie inside the original image.')
        if type(area['min_pixels']) is not int or not 1 <= area['min_pixels'] <= (x1-x0)*(y1-y0):
            raise ValueError('Minimum pixels must be between 1 and the area pixel count.')
    config.pop('ready', None)  # Ignore the former version-2 Ready assignment.
    tree=parse_program(config)
    if complete and not tree:
        raise ValueError('Add at least one action in Logic.')
    # Bound worst-case expansion, including false branches, before execution.
    def work(nodes):
        total=0
        for n in nodes:
            total += work(n['children'])*(n['step'].get('count',1)) if 'children' in n else 1
            if total>10000:
                raise ValueError('Expanded program exceeds 10000 actions.')
        return total
    work(tree)
    return config


def add_pick_place_route(config, signal, points):
    """Insert an editable If block for a camera signal and four taught point IDs."""
    taught = {point['id'] for point in config['robot']['points']}
    if set(points) != set(ROLES) or any(point not in taught for point in points.values()):
        raise ValueError('Choose a taught point for each pickup and placement position.')

    settings = config['robot']['settings']
    gripper = {
        'Grip': [{'type': 'DO', 'channel': 1, 'on': 1},
                 {'type': 'Wait', 'seconds': settings['grip_wait']}],
        'Release': [{'type': 'DO', 'channel': 1, 'on': 0},
                    {'type': 'DO', 'channel': 2, 'on': 1},
                    {'type': 'Wait', 'seconds': settings['pressure_wait']},
                    {'type': 'DO', 'channel': 2, 'on': 0}],
    }
    route = [{'type': 'If', 'signal': signal, 'equals': 1}]
    for step in new_project()['transfer']:
        if step['type'] in gripper:
            route.extend(gripper[step['type']])
        else:
            route.append(dict(step, point=points[step['point'].removeprefix('@')]))
    route.append({'type': 'EndIf'})

    candidate = deepcopy(config)
    program = candidate['program']
    insert_at = len(program) - bool(program and program[-1]['type'] == 'EndWhile')
    program[insert_at:insert_at] = route
    validate_config(candidate, complete=True)
    config['program'] = program
    return insert_at


def analyse(frame, areas):
    rgb=cv2.cvtColor(frame,cv2.COLOR_BGR2RGB)
    results={}
    for a in areas:
        x0,y0,x1,y1=a['rect']; limits=a['rgb']
        mask=cv2.inRange(rgb[y0:y1,x0:x1],tuple(limits[c+'_min'] for c in 'rgb'),tuple(limits[c+'_max'] for c in 'rgb'))
        count=cv2.countNonZero(mask)
        results[a['name']]=dict(count=count, raw=int(count>=a['min_pixels']), mask=mask)
    return results


class SignalPolicy:
    def __init__(self):
        self.reset()

    def reset(self):
        self.history={}; self.signals={}; self.frame_id=None

    def observe(self, results, frame_id):
        if self.frame_id is not None and frame_id <= self.frame_id:
            return
        self.frame_id=frame_id
        self.signals={}
        for name,r in results.items():
            value = r['raw']
            previous_value, count = self.history.get(name, (None, 0))
            count = count + 1 if value == previous_value else 1
            self.history[name] = (value, count)
            self.signals[name] = value if count >= STABLE_FRAMES else None

    def snapshot(self, names):
        waiting = sorted(name for name in names if self.signals.get(name) is None)
        if waiting:
            raise ValueError('Waiting for stable camera signals: ' + ', '.join(waiting))
        return {n:self.signals[n] for n in names}



def referenced_signals(config):
    return {s['signal'] for s in config['program']
            if s['type'] in ('If', 'While') and s.get('source', 'camera') == 'camera'}


def uses_sensor(config):
    return any(step['type'] in ('If', 'While') and step.get('source') == 'sensor'
               for step in config['program'])


def uses_lidar(config):
    return any(step['type'] in ('If', 'While') and step.get('source') == 'zone'
               for step in config['program'])


def execute_pass(config, snapshot, runner, notify=lambda event: None,
                 *, zone=lambda: UNKNOWN, guard=lambda: None):
    """Execute one pass. The caller evaluates While at each pass boundary."""
    validate_config(config,complete=True)
    snapshot=deepcopy(snapshot)
    if any(snapshot.get(n) not in (0,1) for n in referenced_signals(config)):
        raise ValueError('A referenced signal is Unknown.')
    points = {point['id']: point for point in config['robot']['points']}
    base_speed = config['robot']['settings']['speed']
    branches=0

    def check_active():
        if runner.cancel.is_set():
            raise Cancelled('Program cancelled.')
        guard()

    def run(nodes):
        nonlocal branches
        for node in nodes:
            check_active()
            step=node['step']; kind=step['type']
            if kind=='If':
                current_zone = zone() if step.get('source') == 'zone' else UNKNOWN
                label, value, match = condition_result(step, snapshot, current_zone)
                notify(dict(kind='condition', row=node['row'], match=match, signal=label, value=value))
                if match:
                    run(node['children'])
                    branches+=1
            elif kind=='Repeat':
                for _ in range(step['count']): run(node['children'])
            else:
                event = dict(kind='action', row=node['row'], action=step)
                if kind in ('MoveJ', 'MoveL'):
                    event['speed'] = runner.project['settings']['speed']
                notify(event)
                check_active()
                if kind in ('MoveJ', 'MoveL'):
                    runner.robot.set_speed(event['speed'])
                    check_active()
                    runner.robot.motion(kind, points[step['point']], runner.cancel)
                elif kind == 'Set speed':
                    runner.project['settings']['speed'] = max(1, base_speed * step['percent'] // 100)
                elif kind == 'DO':
                    channel, level = step['channel'], step['on']
                    if channel in CONVEYOR_OUTPUTS:
                        runner.robot.output(channel, level)
                        notify(dict(kind='output', row=node['row'], channel=channel, level=level))
                    else:
                        runner.output(channel, level)
                elif kind == 'Wait':
                    runner.wait(step['seconds'])
                elif kind == 'Stop program':
                    raise StopProgram(f"Stopped by program row {node['row'] + 1}.")

    tree = parse_program(config)
    run(tree[0]['children'] if tree[0]['step']['type'] == 'While' else tree)
    return branches


def validate_draft(config):
    """Check areas, points and each row by itself; block nesting is checked at Start."""
    validate_config(dict(deepcopy(config), program=[]))
    for step in config['program']:
        kind = step['type']
        if kind in END_FOR.values():
            continue
        rows = [step, {'type': 'Stop program'}, {'type': END_FOR[kind]}] if kind in END_FOR else [step]
        parse_program(dict(config, program=rows))


def upgrade(config):
    """Projects saved with one camera get the list of cameras."""
    if 'cameras' not in config:
        old = config.pop('camera', None)
        if old and old.get('source') != 'real':
            raise ValueError('Use a real USB camera profile; synthetic camera projects are unsupported.')
        config['cameras'] = {str(int(old['index'])): old['size']} if old else {}
        for area in config['areas']:
            area['camera'] = int(old['index']) if old else 0


def save_config(path, config):
    validate_draft(config)
    Path(path).write_text(json.dumps(config,indent=2,allow_nan=False),encoding='utf-8')


def load_config(path):
    if Path(path).stat().st_size>5_000_000: raise ValueError('Project is too large.')
    data=json.loads(Path(path).read_text(encoding='utf-8'))
    if 'configuration' in data: raise ValueError('Older eight-region projects are unsupported; recreate the areas and program.')
    try:
        upgrade(data)
        validate_draft(data)
    except (KeyError, TypeError, AttributeError) as error:
        raise ValueError(f'This file is not a valid project (problem near {error}).') from error
    return data
