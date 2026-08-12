"""Start the image-free compressed recorder for real-hardware experiments."""

import argparse
import os
from pathlib import Path
import shlex


RAW_COLOR_TOPIC = '/d435/camera/color/image_raw'
COMPRESSED_COLOR_TOPIC = RAW_COLOR_TOPIC + '/compressed'
MAX_BAG_SIZE_BYTES = 1_073_741_824

DEFAULT_TOPICS = (
    '/d435/camera/color/camera_info',
    '/joint_states',
    '/joint_states_feedback',
    '/joint_commands',
    '/arm_status',
    '/piper_real_trajectory_bridge/status',
    '/aruco_single/pose',
    '/aruco_single/pixel',
    '/aruco_single/transform',
    '/takeaway_perception/marker_pose_camera',
    '/takeaway_perception/handle_pose_camera',
    '/takeaway_perception/handle_pose_base_raw',
    '/takeaway_perception/handle_pose_base',
    '/takeaway_perception/handle_status',
    '/takeaway_platform/top_center_pose_base_raw',
    '/takeaway_platform/top_center_pose_base',
    '/takeaway_platform/status',
    '/piper_active_observation/status',
    '/piper_active_observation/target',
    '/takeaway_pick_input/status',
    '/takeaway_pick/target_pose',
    '/piper_takeaway_real_demo/status',
    '/pick_takeaway_bag/carry_status',
    '/takeaway_pick_task/result',
    '/tf',
    '/tf_static',
)


def build_record_command(output, extra_topics=()):
    """Build a bounded real-experiment bag command without camera images."""
    topics = list(DEFAULT_TOPICS)
    for topic in extra_topics:
        normalized = topic.rstrip('/')
        if (
            normalized in {RAW_COLOR_TOPIC, COMPRESSED_COLOR_TOPIC}
            or (
                normalized.startswith('/d435/')
                and '/image' in normalized
            )
        ):
            raise ValueError(
                'D435 image recording is disabled for real experiments; '
                'keep the live camera viewer separate from rosbag recording'
            )
        if topic not in topics:
            topics.append(topic)

    return [
        'ros2',
        'bag',
        'record',
        '--storage',
        'sqlite3',
        '--compression-mode',
        'file',
        '--compression-format',
        'zstd',
        '--compression-queue-size',
        '2',
        '--compression-threads',
        '2',
        '--max-bag-size',
        str(MAX_BAG_SIZE_BYTES),
        '--output',
        str(output),
        *topics,
    ]


def make_argument_parser():
    parser = argparse.ArgumentParser(
        description=(
            'Record standard real PiPER experiment telemetry without camera '
            'image payloads, using zstd rosbag files.'
        )
    )
    parser.add_argument(
        '--output',
        required=True,
        help='New rosbag output directory; its parent must already exist.',
    )
    parser.add_argument(
        '--extra-topic',
        action='append',
        default=[],
        help='Additional non-image topic to record; may be repeated.',
    )
    parser.add_argument(
        '--dry-run',
        action='store_true',
        help='Print the ros2 bag command without starting the recorder.',
    )
    return parser


def main(argv=None):
    parser = make_argument_parser()
    args = parser.parse_args(argv)
    output = Path(args.output).expanduser()
    if output.exists():
        parser.error(f'output already exists: {output}')
    if not output.parent.is_dir():
        parser.error(f'output parent does not exist: {output.parent}')

    try:
        command = build_record_command(output, args.extra_topic)
    except ValueError as exc:
        parser.error(str(exc))

    if args.dry_run:
        print(shlex.join(command))
        return 0

    os.execvp(command[0], command)


if __name__ == '__main__':
    main()
