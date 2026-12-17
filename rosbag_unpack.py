"""Inspect and export recorded ROS 2 topics, including CARLA teleop streams."""

import csv
from collections import Counter
from contextlib import ExitStack
from dataclasses import dataclass
from itertools import groupby
import json
from operator import itemgetter
import os
from pathlib import Path
import re
import sqlite3
from tempfile import TemporaryDirectory, mkdtemp
import wave

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message


STORAGE_TYPES = {'.db3': 'sqlite3', '.mcap': 'mcap'}
VOICE_TYPES = {'audio_common_msgs/msg/AudioData', 'audio_common_msgs/msg/AudioDataStamped'}
AUDIO_INFO = 'audio_common_msgs/msg/AudioInfo'
STRING = 'std_msgs/msg/String'


@dataclass(frozen=True)
class Topic:
    name: str
    message_type: str
    count: int

    @property
    def category(self):
        if self.name == '/action/driver_controls' and self.message_type == STRING:
            return 'Driver controls'
        if self.message_type in VOICE_TYPES or self.message_type == AUDIO_INFO:
            return 'Voice'
        if self.message_type == 'sensor_msgs/msg/CompressedImage':
            return 'Camera'
        if self.message_type == 'sensor_msgs/msg/PointCloud2':
            return 'LiDAR'
        if (self.name.startswith(('/teleop/', '/carla/'))
                and self.message_type in {
                    STRING, 'geometry_msgs/msg/Point', 'geometry_msgs/msg/PoseStamped',
                    'geometry_msgs/msg/PoseArray', 'geometry_msgs/msg/AccelStamped',
                    'nav_msgs/msg/Odometry',
                }):
            return 'CARLA telemetry'
        return 'Unsupported'


def voice_group(topic):
    return topic.name.rsplit('/', 1)[0]


@dataclass(frozen=True)
class Bag:
    path: Path
    storage: str
    compression: str
    duration_ns: int
    topics: tuple[Topic, ...]
    start_ns: int = 0

    @property
    def kind(self):
        categories = {topic.category for topic in self.topics if topic.count}
        action = bool(categories & {'Driver controls', 'Voice'})
        vehicle = bool(categories & {'CARLA telemetry', 'Camera', 'LiDAR'})
        if action and vehicle:
            return 'Action + vehicle'
        if action:
            return 'Action'
        if vehicle:
            return 'Vehicle'
        return 'No supported data'

    @property
    def export_topics(self):
        stamped = {
            voice_group(topic) for topic in self.topics
            if topic.count and topic.message_type == 'audio_common_msgs/msg/AudioDataStamped'
        }
        return {
            topic.name: topic for topic in self.topics
            if topic.count and topic.category != 'Unsupported'
            and not (topic.message_type == 'audio_common_msgs/msg/AudioData'
                     and voice_group(topic) in stamped)
        }


def find_bags(source):
    requested_path = Path(source).expanduser()
    try:
        source = requested_path.resolve(strict=True)
    except (OSError, RuntimeError) as error:
        raise ValueError(f'Cannot open {requested_path}: {error}') from error
    if source.is_file() and source.name == 'metadata.yaml':
        return [source.parent]
    if source.is_file() and source.suffix.lower() in STORAGE_TYPES:
        return [source]
    if source.is_dir():
        bags = []
        # Resolve the selected directory link before walking. Nested links are
        # selectable separately and won't cause cycles or duplicate visits.
        for directory, children, files in os.walk(source):
            if 'metadata.yaml' in files:
                bags.append(Path(directory))
                children.clear()
        if bags:
            return sorted(bags)
    raise ValueError('Choose a ROS 2 bag file or a folder containing recordings.')


def inspect_bag(path):
    path = Path(path).resolve()
    metadata = rosbag2_py.Info().read_metadata(str(path), STORAGE_TYPES.get(path.suffix.lower(), ''))
    if path.is_dir():
        for member in metadata.relative_file_paths:
            file = (path / member).resolve()
            if not file.is_relative_to(path) or not file.is_file():
                raise ValueError(f'Invalid or missing bag member {member!r} in {path}')
    topics = tuple(sorted((Topic(row.topic_metadata.name, row.topic_metadata.type, row.message_count)
                           for row in metadata.topics_with_message_count), key=lambda topic: topic.name))
    return Bag(path, metadata.storage_identifier, metadata.compression_mode,
               metadata.duration.nanoseconds, topics, start_ns=metadata.starting_time.nanoseconds)


def inspect_bags(source):
    bags = []
    skipped = []
    for path in find_bags(source):
        try:
            bags.append(inspect_bag(path))
        except (OSError, RuntimeError, ValueError) as error:
            skipped.append((path, str(error)))
    if not bags:
        path, reason = skipped[0]
        raise ValueError(f'Cannot open bag {path}: {reason}')
    return bags, skipped


def topic_path(root, topic):
    parts = topic.strip('/').split('/')
    if not all(re.fullmatch(r'[A-Za-z0-9_]+', part) for part in parts):
        raise ValueError(f'Cannot export an invalid ROS topic name {topic!r}')
    return root.joinpath(*parts)


def source_stamp(message):
    header = getattr(message, 'header', None)
    if header is None:
        return None
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def json_line(file, data):
    file.write(json.dumps(data, separators=(',', ':')) + '\n')


def string_payload(data):
    try:
        return json.loads(data)
    except json.JSONDecodeError:
        return data


def csv_file(stack, path, fields):
    path.parent.mkdir(parents=True, exist_ok=True)
    writer = csv.DictWriter(stack.enter_context(path.open('w', newline='', encoding='utf-8')), fields)
    writer.writeheader()
    return writer


CONTROL_FIELDS = ('steer', 'throttle', 'brake', 'gear', 'reverse', 'hand_brake', 'manual_gear_shift')
AXIS_FIELDS = ('steering', 'throttle', 'brake')


def controls_row(message, bag_stamp):
    payload = string_payload(message.data)
    row = payload if isinstance(payload, dict) else {}
    axes = row.get('raw_axes') or {}
    controls = row.get('control') or {}
    return {
        'bag_stamp_ns': bag_stamp,
        'source_stamp_ns': row.get('stamp_ns'),
        'actor_id': row.get('actor_id'),
        'role_name': row.get('role_name'),
        'gear_status': row.get('gear_status'),
        **{f'raw_{key}': axes.get(key) for key in AXIS_FIELDS},
        **{key: controls.get(key) for key in CONTROL_FIELDS},
        'buttons_json': json.dumps(row.get('buttons')),
        'payload_json': json.dumps(payload, separators=(',', ':')),
    }


def flatten_telemetry(value, prefix, fields):
    if isinstance(value, dict) and value:
        for key, item in value.items():
            flatten_telemetry(item, f'{prefix}.{key}', fields)
    else:
        fields[prefix] = (json.dumps(value, separators=(',', ':'))
                          if isinstance(value, (dict, list, tuple)) else value)


def position_key(message_type, data):
    if message_type == 'nav_msgs/msg/Odometry':
        point = data['pose']['pose']['position']
    elif message_type == 'geometry_msgs/msg/PoseStamped':
        point = data['pose']['position']
    elif message_type == 'geometry_msgs/msg/Point':
        point = data
    else:
        return None
    return json.dumps([point['x'], point['y'], point['z']], separators=(',', ':'))


class TelemetryCsv:
    """Group telemetry by recorded frame without keeping the entire bag in memory."""

    POSITION_MATCH_NS = 25_000_000
    BASE_COLUMNS = ('stamp_ns', 'namespace', 'vehicle', 'timestamp_source')

    def __init__(self, path, stack):
        self.db = sqlite3.connect(path)
        stack.callback(self.db.close)
        self.db.execute('''
            CREATE TABLE samples (
                namespace TEXT, vehicle TEXT, stream TEXT, stamp_ns INTEGER,
                timestamp_source TEXT, bag_stamp_ns INTEGER, xyz TEXT, fields TEXT
            )
        ''')
        self.columns = set()

    def add(self, topic, data, stamp, bag_stamp):
        namespace, *parts = topic.name.strip('/').split('/')
        vehicle = ''
        if len(parts) >= 3 and parts[0] == 'vehicle':
            _, vehicle, *parts = parts
        stream = '.'.join(parts) or 'telemetry'
        stamped = type(stamp) is int and stamp != 0
        fields = {}
        if isinstance(data, dict):
            for key, value in data.items():
                flatten_telemetry(value, f'{stream}.{key}', fields)
        else:
            flatten_telemetry(data, f'{stream}.data', fields)
        fields[f'{stream}.bag_stamp_ns'] = bag_stamp
        self.columns.update(fields)
        self.db.execute('INSERT INTO samples VALUES (?, ?, ?, ?, ?, ?, ?, ?)', (
            namespace, vehicle, stream, stamp if stamped else bag_stamp, 'source' if stamped else 'bag',
            bag_stamp, position_key(topic.message_type, data), json.dumps(fields, separators=(',', ':')),
        ))

    def match_unstamped_positions(self, cancelled):
        # CARLA publishes the unheadered Point beside a stamped pose of the same XYZ.
        query = "timestamp_source = 'source' AND stream IN ('pose', 'odometry') AND xyz IS NOT NULL"
        self.db.execute(f'CREATE INDEX poses ON samples(namespace, vehicle, xyz, bag_stamp_ns) WHERE {query}')
        positions = self.db.execute('''
            SELECT rowid, namespace, vehicle, bag_stamp_ns, xyz FROM samples
            WHERE timestamp_source = 'bag' AND stream = 'position' AND vehicle != '' AND xyz IS NOT NULL
        ''')
        for rowid, namespace, vehicle, receipt, xyz in positions:
            if cancelled():
                raise ExportCancelled()
            references = self.db.execute(f'''
                SELECT stamp_ns, bag_stamp_ns FROM samples
                WHERE {query} AND namespace = ? AND vehicle = ? AND xyz = ?
                AND bag_stamp_ns BETWEEN ? AND ?
            ''', (namespace, vehicle, xyz, receipt - self.POSITION_MATCH_NS, receipt + self.POSITION_MATCH_NS))
            nearest = min(references, key=lambda row: abs(row[1] - receipt), default=None)
            if nearest is not None:
                self.db.execute("UPDATE samples SET stamp_ns = ?, timestamp_source = 'source' WHERE rowid = ?",
                                (nearest[0], rowid))

    def write(self, path, stack, cancelled):
        if not self.columns:
            return
        self.match_unstamped_positions(cancelled)
        order = {'state': 0, 'odometry': 1, 'accel': 2, 'pose': 3, 'position': 4}
        columns = sorted(self.columns, key=lambda name: (order.get(name.split('.')[0], 5), name))
        writer = csv_file(stack, path, (*self.BASE_COLUMNS, *columns))
        samples = self.db.execute('''
            SELECT stamp_ns, namespace, vehicle, timestamp_source, stream, fields FROM samples
            ORDER BY stamp_ns, namespace, vehicle, timestamp_source, bag_stamp_ns, rowid
        ''')
        for key, samples_at_stamp in groupby(samples, key=itemgetter(0, 1, 2, 3)):
            if cancelled():
                raise ExportCancelled()
            base = dict(zip(self.BASE_COLUMNS, key))
            members = list(samples_at_stamp)
            if len({row[4] for row in members}) == len(members):
                for row in members:
                    base.update(json.loads(row[5]))
                writer.writerow(base)
            else:
                # Repeated streams at the same stamp can belong to actors sharing a role.
                for row in members:
                    writer.writerow({**base, **json.loads(row[5])})


class TopicExports:
    def __init__(self, root, stack, telemetry=None):
        self.root = root
        self.stack = stack
        self.files = {}
        self.voice = {}
        self.telemetry = telemetry

    def table(self, path, fields):
        if path not in self.files:
            self.files[path] = csv_file(self.stack, path, fields)
        return self.files[path]

    def json_record(self, path, data):
        if path not in self.files:
            path.parent.mkdir(parents=True, exist_ok=True)
            self.files[path] = self.stack.enter_context(path.open('w', encoding='utf-8'))
        json_line(self.files[path], data)

    def write(self, topic, message, bag_stamp, sequence):
        path = topic_path(self.root, topic.name)
        stamp = source_stamp(message)
        if topic.category == 'Driver controls':
            row = controls_row(message, bag_stamp)
            self.table(path.with_suffix('.csv'), row.keys()).writerow(row)
        elif topic.category == 'Voice':
            prefix = topic_path(self.root, voice_group(topic))
            if prefix not in self.voice:
                self.voice[prefix] = VoiceExport(prefix, self.stack)
            voice = self.voice[prefix]
            if topic.message_type == AUDIO_INFO:
                info = message_to_ordereddict(message)
                voice.set_format(message)
                self.json_record(path.with_suffix('.jsonl'), {'bag_stamp_ns': bag_stamp, 'data': info})
            else:
                voice.write(message, bag_stamp, stamp, sequence)
        elif topic.category in {'Camera', 'LiDAR'}:
            path.mkdir(parents=True, exist_ok=True)
            basename = f'{sequence:07d}_{stamp if stamp is not None else bag_stamp}'
            if topic.category == 'Camera':
                data = bytes(message.data)
                extension = image_extension(data)
                filename = basename + extension
                (path / filename).write_bytes(data)
            else:
                filename = basename + '.pcd'
                write_pcd(path / filename, message)
            row = {'file': filename, 'bag_stamp_ns': bag_stamp, 'source_stamp_ns': stamp,
                   'frame_id': message.header.frame_id}
            self.table(path / 'index.csv', row.keys()).writerow(row)
        else:
            data = string_payload(message.data) if topic.message_type == STRING else message_to_ordereddict(message)
            if isinstance(data, dict) and stamp is None:
                stamp = data.get('stamp_ns')
            if self.telemetry is not None:
                self.telemetry.add(topic, data, stamp, bag_stamp)
            else:
                self.json_record(path.with_suffix('.jsonl'),
                                 {'bag_stamp_ns': bag_stamp, 'source_stamp_ns': stamp, 'data': data})


def image_extension(data):
    if data.startswith(b'\xff\xd8'):
        return '.jpg'
    if data.startswith(b'\x89PNG\r\n\x1a\n'):
        return '.png'
    return '.bin'


# Code, size and PCD field type for each ROS PointField datatype.
POINT_TYPES = {
    1: ('i1', 'I'), 2: ('u1', 'U'), 3: ('i2', 'I'), 4: ('u2', 'U'),
    5: ('i4', 'I'), 6: ('u4', 'U'), 7: ('f4', 'F'), 8: ('f8', 'F'),
}


def write_pcd(path, cloud):
    names, formats, offsets, counts, sizes, types = [], [], [], [], [], []
    byte_order = '>' if cloud.is_bigendian else '<'
    for field in cloud.fields:
        if not re.fullmatch(r'[A-Za-z0-9_]+', field.name) or field.count < 1:
            raise ValueError(f'Invalid PointCloud2 field {field.name!r}')
        code, pcd_type = POINT_TYPES[field.datatype]
        names.append(field.name)
        formats.append(np.dtype((byte_order + code, (field.count,))))
        offsets.append(field.offset)
        counts.append(field.count)
        sizes.append(np.dtype(code).itemsize)
        types.append(pcd_type)
    source = np.dtype({'names': names, 'formats': formats, 'offsets': offsets,
                       'itemsize': cloud.point_step})
    packed = np.dtype([(name, fmt.newbyteorder('<')) for name, fmt in zip(names, formats)])
    if cloud.width and cloud.height:
        points = np.ndarray((cloud.height, cloud.width), buffer=cloud.data, dtype=source,
                            strides=(cloud.row_step, cloud.point_step)).astype(packed, copy=False)
    else:
        points = np.empty(0, dtype=packed)
    header = [
        'VERSION 0.7', 'FIELDS ' + ' '.join(names), 'SIZE ' + ' '.join(map(str, sizes)),
        'TYPE ' + ' '.join(types), 'COUNT ' + ' '.join(map(str, counts)),
        f'WIDTH {cloud.width}', f'HEIGHT {cloud.height}', 'VIEWPOINT 0 0 0 1 0 0 0',
        f'POINTS {cloud.width * cloud.height}', 'DATA binary',
    ]
    with path.open('wb') as file:
        file.write(('\n'.join(header) + '\n').encode('ascii'))
        file.write(points.tobytes())


class VoiceExport:
    """Save captured audio in timestamped clips and index every original chunk."""

    def __init__(self, path, stack):
        self.path = path
        self.index = csv_file(stack, path / 'chunks.csv',
                              ('file', 'bag_stamp_ns', 'source_stamp_ns', 'byte_offset', 'bytes'))
        self.format = None
        self.handle = None
        self.last_stamp = None
        stack.callback(self.close)

    def set_format(self, info):
        sample_width = {'U8': 1, 'S16LE': 2, 'S24LE': 3, 'S32LE': 4}.get(info.sample_format.upper())
        audio_format = None
        if (info.coding_format.lower() in {'wave', 'wav', 'pcm', ''} and sample_width
                and info.channels > 0 and info.sample_rate > 0):
            audio_format = info.channels, sample_width, info.sample_rate
        if audio_format != self.format:
            self.close()
            self.format = audio_format

    def write(self, message, bag_stamp, stamp, sequence):
        data = bytes(getattr(message, 'audio', message).data)
        timestamp = stamp or bag_stamp
        if self.last_stamp is not None and (timestamp < self.last_stamp
                                             or timestamp - self.last_stamp > 500_000_000):
            self.close()
        pcm = self.format is not None and len(data) % (self.format[0] * self.format[1]) == 0
        if self.handle is not None and pcm != self.pcm:
            self.close()
        if self.handle is None:
            self.pcm = pcm
            self.filename = f'clip_{sequence:07d}_{timestamp}' + ('.wav' if pcm else '.bin')
            self.byte_offset = 0
            path = self.path / self.filename
            if pcm:
                self.handle = wave.open(str(path), 'wb')
                channels, sample_width, rate = self.format
                self.handle.setparams((channels, sample_width, rate, 0, 'NONE', 'not compressed'))
            else:
                self.handle = path.open('wb')
        if pcm:
            self.handle.writeframesraw(data)
        else:
            self.handle.write(data)
        self.index.writerow({'file': self.filename, 'bag_stamp_ns': bag_stamp,
                             'source_stamp_ns': stamp, 'byte_offset': self.byte_offset, 'bytes': len(data)})
        self.byte_offset += len(data)
        self.last_stamp = timestamp

    def close(self):
        if self.handle is not None:
            self.handle.close()
            self.handle = None


class ExportCancelled(Exception):
    pass


def export_bag(bag, destination, *, telemetry_format='jsonl',
               on_progress=lambda done, total: None, cancelled=lambda: False):
    if telemetry_format not in {'jsonl', 'csv'}:
        raise ValueError(f'Unknown telemetry export format {telemetry_format!r}')
    topics = bag.export_topics
    if not topics:
        raise ValueError(f'There are no supported messages in {bag.path}')
    types = {}
    for name, topic in topics.items():
        try:
            types[name] = get_message(topic.message_type)
        except (ImportError, AttributeError) as error:
            raise ValueError(f'Missing ROS message type {topic.message_type}. Source the workspace '
                             f'that recorded {name} and try again.') from error
    destination = Path(destination).expanduser().resolve()
    destination.mkdir(parents=True, exist_ok=True)
    reader_type = rosbag2_py.SequentialCompressionReader if bag.compression else rosbag2_py.SequentialReader
    reader = reader_type()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag.path), storage_id=bag.storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    total = sum(topic.count for topic in topics.values())
    counts = Counter()
    seen = 0
    with TemporaryDirectory(prefix='.rosbag_unpack_', dir=destination) as temporary:
        stage = Path(temporary)
        export = stage / 'export'
        export.mkdir()
        with ExitStack() as stack:
            telemetry = None
            if telemetry_format == 'csv' and any(topic.category == 'CARLA telemetry' for topic in topics.values()):
                telemetry = TelemetryCsv(stage / 'telemetry.sqlite3', stack)
            files = TopicExports(export, stack, telemetry)
            on_progress(0, total)
            while reader.has_next():
                if cancelled():
                    raise ExportCancelled()
                name, data, stamp = reader.read_next()
                try:
                    files.write(topics[name], deserialize_message(data, types[name]), stamp, counts[name] + 1)
                except (ValueError, TypeError, RuntimeError, KeyError) as error:
                    raise ValueError(f'{name} at bag timestamp {stamp}: {error}') from error
                counts[name] += 1
                seen += 1
                if seen % 250 == 0:
                    on_progress(seen, total)
            if telemetry is not None:
                telemetry.write(export / 'vehicle_telemetry.csv', stack, cancelled)
        manifest = {
            'source': str(bag.path), 'storage': bag.storage, 'bag_type': bag.kind,
            'exported_messages': seen, 'telemetry_format': telemetry_format,
            'topics': [
                {'name': topic.name, 'type': topic.message_type, 'category': topic.category,
                 'recorded': topic.count, 'exported': counts[topic.name],
                 'status': ('exported' if topic.name in topics else 'empty' if not topic.count
                            else 'unsupported' if topic.category == 'Unsupported' else 'duplicate_audio')}
                for topic in bag.topics
            ],
        }
        (export / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
        if cancelled():
            raise ExportCancelled()
        label_path = bag.path if bag.path.is_dir() else bag.path.with_suffix('')
        label = '_'.join(part for part in label_path.parts[-3:] if part != label_path.anchor)
        output = Path(mkdtemp(prefix=f'{label[:120]}_unpacked_', dir=destination))
        try:
            export.replace(output)
        except OSError:
            output.rmdir()
            raise
    on_progress(seen, total)
    return output
