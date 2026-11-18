"""Pure Python trace using simulated outcomes: no ROS, Gazebo, or hardware.

Simulates a full mission: explore, find three blocks, register bins on the way,
deliver each block, then stop. Use --fail to inject a failure, or --missing to leave
one block undiscovered (search exhausted: the robot stops searching and returns to the start, RQ4.4.1).
"""
import argparse
import json

from .core import Bin, Pose, Scheduler, Target

BLOCKS = [
    Target('block_1', 'orange', Pose(3, 2, 0), Pose(2.7, 2, 0)),
    Target('block_2', 'purple', Pose(4, -1, 0), Pose(3.7, -1, 0)),
    Target('block_3', 'yellow', Pose(1, 4, 0), Pose(1, 3.7, 1.57)),
]
BINS = {
    'orange': Bin('orange', Pose(-0.5, 0.4, 0), Pose(-0.2, 0.4, 3.14)),
    'purple': Bin('purple', Pose(-0.5, 0.0, 0), Pose(-0.2, 0.0, 3.14)),
    'yellow': Bin('yellow', Pose(-0.5, -0.4, 0), Pose(-0.2, -0.4, 3.14)),
}


def main():
    """Run a simulated mission on the core scheduler and print each command and outcome.

    Options: --fail navigation|pick|place injects a failure; --missing leaves one block
    undiscovered (search exhausted, RQ4.4.1).
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fail', choices=['navigation', 'pick', 'place'])
    parser.add_argument('--missing', action='store_true',
                        help='only two blocks are ever found')
    args = parser.parse_args()
    s = Scheduler()  # colours are not known in advance
    s.register_bin(BINS['orange'])   # seen at the start; the others are seen later
    s.start()
    to_find = BLOCKS[:2] if args.missing else list(BLOCKS)
    for _ in range(100):
        command = s.next_command()
        if command is None:
            if s.state == 'SEARCHING' and not to_find and not s.closed:
                print('  explorer: no unexplored reachable area left (RQ4.4.1)')
                s.close_input()
                continue
            if s.state == 'WAITING_FOR_BIN':
                print('  perception: all bins seen at the start area')
                for item in BINS.values():
                    s.register_bin(item)
                continue
            break
        label = command.target.object_id if command.target else '-'
        print(f'{s.state:24} {command.operation:14} {label:8} {command.pose}')
        success = not (args.fail == command.operation or
                       (args.fail == 'navigation' and command.operation == 'navigate'))
        holding = (command.operation == 'pick') if success else None
        s.finish(command.token, success, holding, 'Injected demo failure')
        if command.operation == 'explore' and not to_find and not s.closed:
            print('  explorer: no unexplored reachable area left (RQ4.4.1)')
            s.close_input()
        if command.operation == 'explore' and to_find:
            block = to_find.pop(0)
            print(f'  perception: found {block.object_id} ({block.color})')
            s.submit(block)
    print(json.dumps(s.snapshot(), indent=2))


if __name__ == '__main__':
    main()
