"""Exercise extraction against real ROS 2 storage and serialized messages."""

from array import array
import csv
import json
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import unittest
import wave

import rosbag2_py
from audio_common_msgs.msg import AudioData, AudioDataStamped, AudioInfo
from builtin_interfaces.msg import Time
from geometry_msgs.msg import AccelStamped, Point, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage, PointCloud2, PointField
from std_msgs.msg import Header, String

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rosbag_unpack import ExportCancelled, export_bag, find_bags, inspect_bag, inspect_bags
from rosbag_unpacker import local_bag_path


def make_bag(path, records, storage='sqlite3'):
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    registered = set()
    for name, message, stamp in records:
        if name not in registered:
            package = message.__class__.__module__.split('.')[0]
            message_type = f'{package}/msg/{type(message).__name__}'
            writer.create_topic(rosbag2_py.TopicMetadata(
                name=name, type=message_type, serialization_format='cdr'))
            registered.add(name)
        writer.write(name, serialize_message(message), stamp)
    del writer


class TestBagUnpacker(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.run = self.root / 'town03_run99'
        self.pair = self.run / 'recording_0001'
        self.pair.mkdir(parents=True)
        self.destination = self.root / 'exports'

    def test_pasted_paths_preserve_link_names_and_decode_local_file_urls(self):
        self.assertEqual(local_bag_path('  ~/Desktop/ros2_bags_LIVE  '),
                         Path.home() / 'Desktop/ros2_bags_LIVE')
        self.assertEqual(local_bag_path('file:///tmp/Bags%20and%20%23notes'),
                         Path('/tmp/Bags and #notes'))
        with self.assertRaisesRegex(ValueError, 'local'):
            local_bag_path('file://another-machine/tmp/ros2_bags')

    def test_loads_linked_archive_with_nested_pairs_and_legacy_bags(self):
        archive = self.root / 'ros2_bags'
        segment = archive / 'town03_run22/recording_0002'
        segment.mkdir(parents=True)
        action = segment / 'action'
        vehicle = segment / 'teleop_vehicle'
        legacy = archive / 'town03_run1'
        make_bag(action, [('/action/driver_controls', String(data='{}'), 10)])
        make_bag(vehicle, [('/teleop/vehicle/hero/state', String(data='{}'), 20)])
        make_bag(legacy, [('/carla/vehicle/hero/state', String(data='{}'), 1)])
        alias = self.root / 'ros2_bags_LIVE'
        alias.symlink_to(archive, target_is_directory=True)
        (archive / 'cycle').symlink_to(archive, target_is_directory=True)
        incomplete = segment / 'incomplete'
        incomplete.mkdir()
        (incomplete / 'metadata.yaml').write_bytes((vehicle / 'metadata.yaml').read_bytes())

        bags, skipped = inspect_bags(alias)

        self.assertEqual({bag.path for bag in bags}, {action, vehicle, legacy})
        self.assertEqual(len(bags), 3)
        self.assertEqual([path for path, _ in skipped], [incomplete])
        self.assertEqual({bag.path: bag.start_ns for bag in bags}, {action: 10, vehicle: 20, legacy: 1})

    def test_detects_bag_contents_and_writes_aligned_voice_and_controls(self):
        bag_path = self.pair / 'renamed_driver'
        audio = AudioData(data=array('B', b'\x01\x00' * 80))
        info = AudioInfo(channels=1, sample_rate=800, sample_format='S16LE', coding_format='wave')
        driver = String(data='{"stamp_ns":1000,"raw_axes":{"steering":0.25},"control":{"brake":0.4}}')
        make_bag(bag_path, [
            ('/action/voice/audio_info', info, 10),
            ('/action/driver_controls', driver, 20),
            ('/action/voice/audio', audio, 30),
            ('/action/voice/audio_stamped',
             AudioDataStamped(header=Header(stamp=Time(sec=1)), audio=audio), 40),
            ('/action/voice/audio_stamped',
             AudioDataStamped(header=Header(stamp=Time(sec=2)), audio=audio), 50),
        ])
        self.assertEqual(find_bags(self.run), [bag_path])
        bag = inspect_bag(find_bags(bag_path / 'metadata.yaml')[0])
        self.assertEqual(bag.kind, 'Action')
        output = export_bag(bag, self.destination)
        with (output / 'action/driver_controls.csv').open() as file:
            row, = csv.DictReader(file)
        self.assertEqual((row['bag_stamp_ns'], row['source_stamp_ns'], row['raw_steering'], row['brake']),
                         ('20', '1000', '0.25', '0.4'))
        voice = output / 'action/voice'
        with (voice / 'chunks.csv').open() as file:
            chunks = list(csv.DictReader(file))
        self.assertEqual([chunk['source_stamp_ns'] for chunk in chunks], ['1000000000', '2000000000'])
        for chunk in chunks:
            with wave.open(str(voice / chunk['file']), 'rb') as clip:
                self.assertEqual((clip.getframerate(), clip.getnframes()), (800, 80))
        manifest = json.loads((output / 'manifest.json').read_text())
        self.assertEqual(manifest['exported_messages'], 4)
        self.assertIn('duplicate_audio', {topic['status'] for topic in manifest['topics']})

    def test_exports_vehicle_telemetry_camera_and_padded_big_endian_point_cloud(self):
        bag_path = self.pair / 'renamed_vehicle'
        header = Header(stamp=Time(sec=2, nanosec=3), frame_id='sensor')
        fields = [PointField(name=name, offset=4 * index, datatype=PointField.FLOAT32, count=1)
                  for index, name in enumerate(('x', 'y', 'z', 'intensity'))]
        cloud = PointCloud2(header=header, height=2, width=1, fields=fields, is_bigendian=True,
                            point_step=20, row_step=24,
                            data=array('B', struct.pack('>4f8x4f8x', 1, 2, 3, 4, 5, 6, 7, 8)))
        image = CompressedImage(header=header, format='jpeg', data=array('B', b'\xff\xd8fixture'))
        make_bag(bag_path, [
            ('/teleop/vehicle/hero/lidar/points', cloud, 100),
            ('/teleop/vehicle/hero/camera/front/image_raw/compressed', image, 110),
            ('/teleop/vehicle/hero/state', String(data='{"stamp_ns":300,"speed_kmh":10}'), 120),
        ])
        db_file, = bag_path.glob('*.db3')
        bag = inspect_bag(find_bags(db_file)[0])
        self.assertEqual(bag.kind, 'Vehicle')
        output = export_bag(bag, self.destination)
        hero = output / 'teleop/vehicle/hero'
        jpg, = hero.rglob('*.jpg')
        self.assertEqual(jpg.read_bytes(), bytes(image.data))
        pcd, = hero.rglob('*.pcd')
        header, binary = pcd.read_bytes().split(b'DATA binary\n')
        self.assertIn(b'FIELDS x y z intensity\n', header)
        self.assertEqual(struct.unpack('<8f', binary), (1, 2, 3, 4, 5, 6, 7, 8))
        record = json.loads((hero / 'state.jsonl').read_text())
        self.assertEqual((record['bag_stamp_ns'], record['source_stamp_ns'], record['data']['speed_kmh']),
                         (120, 300, 10))

    def test_combined_csv_aligns_telemetry_by_vehicle_and_source_time(self):
        bag_path = self.pair / 'teleop_vehicle'
        frame_ns = 2_000_000_003
        header = Header(stamp=Time(sec=2, nanosec=3), frame_id='map')
        point = Point(x=3.0, y=4.0, z=5.0)
        pose = PoseStamped(header=header)
        pose.pose.position = point
        odometry = Odometry(header=header, child_frame_id='hero')
        odometry.pose.pose.position = point
        odometry.twist.twist.linear.x = 10.0
        accel = AccelStamped(header=header)
        accel.accel.linear.x = 1.5
        stamped_state = String(data=json.dumps({'stamp_ns': frame_ns, 'speed_kmh': 36, 'lane': {'road_id': 7}}))
        traffic_state = String(data=json.dumps({'stamp_ns': frame_ns, 'speed_kmh': 22}))
        scene_state = String(data=json.dumps({'stamp_ns': frame_ns, 'vehicles': [{'id': 4}]}))
        duplicate_stamp = frame_ns + 50_000_000
        duplicate_a = String(data=json.dumps({'stamp_ns': duplicate_stamp, 'speed_kmh': 6}))
        duplicate_b = String(data=json.dumps({'stamp_ns': duplicate_stamp, 'speed_kmh': 8}))
        receipt = frame_ns + 20_000_000
        make_bag(bag_path, [
            ('/teleop/vehicle/hero/position', point, receipt),
            ('/teleop/vehicle/traffic_1/state', traffic_state, receipt + 2),
            ('/teleop/vehicle/hero/pose', pose, receipt + 7),
            ('/teleop/vehicle/hero/odometry', odometry, receipt + 9),
            ('/teleop/intersection/approaching', scene_state, receipt + 12),
            ('/teleop/vehicle/hero/accel', accel, receipt + 15),
            ('/teleop/vehicle/hero/state', stamped_state, receipt + 22),
            ('/teleop/vehicle/hero/position', Point(x=9.0), receipt + 24),
            ('/teleop/vehicle/hero/state', duplicate_a, receipt + 50_000_000),
            ('/teleop/vehicle/hero/state', duplicate_b, receipt + 50_000_001),
        ])

        output = export_bag(inspect_bag(bag_path), self.destination, telemetry_format='csv')
        with (output / 'vehicle_telemetry.csv').open() as file:
            rows = list(csv.DictReader(file))
        self.assertEqual(len(rows), 6)
        scene, hero, traffic, unmatched, duplicate_a, duplicate_b = rows
        self.assertEqual((hero['vehicle'], hero['stamp_ns'], hero['timestamp_source']),
                         ('hero', str(frame_ns), 'source'))
        self.assertEqual((hero['state.speed_kmh'], hero['state.lane.road_id'],
                          hero['odometry.twist.twist.linear.x'], hero['accel.accel.linear.x'],
                          hero['pose.pose.position.y'], hero['position.z']),
                         ('36', '7', '10.0', '1.5', '4.0', '5.0'))
        self.assertEqual(hero['position.bag_stamp_ns'], str(receipt))
        self.assertEqual(len(json.loads(hero['odometry.twist.covariance'])), 36)
        self.assertEqual((traffic['state.speed_kmh'], traffic['accel.accel.linear.x']), ('22', ''))
        self.assertEqual(json.loads(scene['intersection.approaching.vehicles']), [{'id': 4}])
        self.assertEqual((unmatched['stamp_ns'], unmatched['timestamp_source'], unmatched['position.x']),
                         (str(receipt + 24), 'bag', '9.0'))
        self.assertEqual([row['state.speed_kmh'] for row in (duplicate_a, duplicate_b)], ['6', '8'])
        self.assertEqual(list(output.rglob('*.jsonl')), [])
        self.assertEqual(list(output.rglob('*.sqlite3')), [])

    def test_cancel_cleans_partial_exports(self):
        bag_path = self.pair / 'action'
        make_bag(bag_path, [('/action/driver_controls', String(data='{}'), 1)] * 2)
        calls = iter((False, True))
        with self.assertRaises(ExportCancelled):
            export_bag(inspect_bag(bag_path), self.destination, cancelled=lambda: next(calls))
        self.assertEqual(list(self.destination.iterdir()), [])


if __name__ == '__main__':
    unittest.main()
