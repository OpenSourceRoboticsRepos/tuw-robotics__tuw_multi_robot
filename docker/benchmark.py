#!/usr/bin/env python3
"""Headless benchmark driver for the tuw multi robot router (MRRP, IROS 2019).

Publishes RobotInfo messages (name + circular shape) for the robots, then sends
RobotGoalsArray problems to the running router for several router variants
(switched with dynamic_reconfigure) and records success / planning time from
/planner_status (tuw_multi_robot_msgs/RouterStatus).

Problem sources:
  --mode random    : random start+goal pairs sampled in the free space of the
                     map (clearance >= radius), same problems for every variant
                     (as in the thesis/paper: "randomly selecting start and goal
                     positions ... executed for every planner in the same order").
                     Start is passed as destinations[0], goal as destinations[1].
  --mode goalfiles : the bundled goal sets goals_NNN_robots_KKK.txt; robot start
                     poses are read from the map's stage.world.
"""
import argparse, csv, math, os, random, re, sys, time
import numpy as np
import cv2, yaml
import rospy
import dynamic_reconfigure.client
from geometry_msgs.msg import Pose
from nav_msgs.msg import OccupancyGrid
from tuw_multi_robot_msgs.msg import RobotInfo, RobotGoals, RobotGoalsArray, RouterStatus, Graph

# name: (collision_resolver, priority_rescheduling, speed_rescheduling, label)
VARIANTS = {
    'pp_none': (0, False, False, 'Simple planner (PP, no collision resolution)'),
    'pp_bt':   (1, False, False, 'Simple planner with waiting steps (backtracking)'),
    'srrp':    (2, False, False, 'SRRP (avoidance resolver, no rescheduling)'),
    'pp_pr':   (0, True,  False, 'Simple planner + priority rescheduling'),
    'nosr':    (2, True,  False, 'MRRP without speed rescheduling'),
    'full':    (2, True,  True,  'MRRP (avoidance + priority + speed rescheduling)'),
}


def yaw_to_quat(yaw, p):
    p.orientation.z = math.sin(yaw / 2.0)
    p.orientation.w = math.cos(yaw / 2.0)


def make_pose(x, y, yaw):
    p = Pose(); p.position.x = x; p.position.y = y; yaw_to_quat(yaw, p); return p


class Bench:
    def __init__(self, a):
        self.a = a
        self.status = None
        self.pub_info = rospy.Publisher('robot_info', RobotInfo, queue_size=10000)
        self.pub_goals = rospy.Publisher('goals', RobotGoalsArray, queue_size=1)
        rospy.Subscriber('planner_status', RouterStatus, self.cb_status)

    def cb_status(self, msg):
        self.status = msg

    def publish_infos(self, names):
        for n in names:
            ri = RobotInfo()
            ri.header.stamp = rospy.Time.now(); ri.header.frame_id = 'map'
            ri.robot_name = n
            ri.pose.pose.orientation.w = 1.0
            ri.shape = RobotInfo.SHAPE_CIRCLE
            ri.shape_variables = [self.a.radius]
            ri.sync.robot_id = n
            self.pub_info.publish(ri)

    def solve(self, robots):
        """robots: list of (name, start(x,y,yaw) or None, goal(x,y,yaw))"""
        msg = RobotGoalsArray(); msg.header.stamp = rospy.Time.now(); msg.header.frame_id = 'map'
        for name, s, g in robots:
            rg = RobotGoals(); rg.robot_name = name
            if s is not None:
                rg.destinations.append(make_pose(*s))
            rg.destinations.append(make_pose(*g))
            msg.robots.append(rg)
        self.status = None
        t0 = time.time()
        self.pub_goals.publish(msg)
        deadline = t0 + self.a.time_limit * 3 + 30
        while self.status is None and time.time() < deadline and not rospy.is_shutdown():
            time.sleep(0.002)
        wall = (time.time() - t0) * 1000.0
        if self.status is None:
            return None, None, wall, None
        st = self.status
        return bool(st.success), st.duration, wall, st


def load_map(yaml_path):
    m = yaml.safe_load(open(yaml_path))
    img = cv2.imread(os.path.join(os.path.dirname(yaml_path), m['image']), cv2.IMREAD_GRAYSCALE)
    free = (img.astype(np.float32) / 255.0) > (1.0 - m['free_thresh'])
    if m.get('negate', 0):
        free = ~free
    dist = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * m['resolution']
    return m, img.shape, dist


def sample_positions(rng, dist, shape, m, n, clearance, min_sep):
    h, w = shape
    ys, xs = np.where(dist >= clearance)
    pts = []
    tries = 0
    while len(pts) < n:
        tries += 1
        if tries > 200000:
            raise RuntimeError('cannot place robots')
        i = rng.randrange(len(xs))
        x = m['origin'][0] + (xs[i] + 0.5) * m['resolution']
        y = m['origin'][1] + (h - 1 - ys[i] + 0.5) * m['resolution']
        if all((x - px) ** 2 + (y - py) ** 2 >= min_sep ** 2 for px, py in pts):
            pts.append((x, y))
    return [(x, y, rng.uniform(-math.pi, math.pi)) for x, y in pts]


def stage_starts(world):
    txt = open(world).read()
    starts = {}
    for name, x, y, a in re.findall(r'name\s+"(robot_\d+)"[^)]*?pose\s*\[\s*([-\d.]+)\s+([-\d.]+)\s+[-\d.]+\s+([-\d.]+)\s*\]', txt, re.S):
        starts[name] = (float(x), float(y), math.radians(float(a)))
    return starts


def read_goalfile(path):
    robots = []
    lines = open(path).read().splitlines()[3:]
    name = None
    for ln in lines:
        c = [v.strip() for v in ln.split(',')]
        if len(c) == 1 and c[0]:
            name = c[0]
        elif len(c) == 7 and name:
            x, y = float(c[0]), float(c[1])
            yaw = 2 * math.atan2(float(c[5]), float(c[6]))
            robots.append((name, (x, y, yaw)))
            name = None
    return robots


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True, help='map yaml (for sampling / labels)')
    ap.add_argument('--label', default='')
    ap.add_argument('--mode', choices=['random', 'goalfiles'], default='random')
    ap.add_argument('--robots', default='4 8 14 18 24')
    ap.add_argument('--trials', type=int, default=20)
    ap.add_argument('--variants', default='pp_none,pp_bt,srrp,pp_pr,full')
    ap.add_argument('--radius', type=float, default=0.45)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--goal_dir', default='')
    ap.add_argument('--stage_world', default='')
    ap.add_argument('--time_limit', type=float, default=10.0)
    ap.add_argument('--out', default='/results/results.csv')
    a = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node('mrrp_benchmark', anonymous=True, disable_signals=True)
    b = Bench(a)
    counts = [int(v) for v in a.robots.split()]
    variants = [v for v in a.variants.split(',') if v]

    # --- build problem list (identical for all variants) ---
    problems = []  # (n, trial, [(name, start, goal)])
    m, shape, dist = load_map(a.map)
    if a.mode == 'random':
        rng = random.Random(a.seed)
        for n in counts:
            for t in range(a.trials):
                s = sample_positions(rng, dist, shape, m, n, a.radius + 0.15, 2 * a.radius + 0.3)
                g = sample_positions(rng, dist, shape, m, n, a.radius + 0.15, 2 * a.radius + 0.3)
                problems.append((n, t, [('robot_%d' % i, s[i], g[i]) for i in range(n)]))
        names = ['robot_%d' % i for i in range(max(counts))]
    else:
        starts = stage_starts(a.stage_world)
        names = sorted(starts, key=lambda s: int(s.split('_')[1]))
        for n in counts:
            for t in range(a.trials):
                f = os.path.join(a.goal_dir, 'goals_%03d_robots_%03d.txt' % (n, t))
                if not os.path.exists(f):
                    continue
                gl = read_goalfile(f)
                problems.append((n, t, [(nm, starts[nm], g) for nm, g in gl]))
    rospy.loginfo('[bench] %s: %d problems x %d variants, robots=%s', a.label, len(problems), len(variants), counts)

    # --- wait for router + graph ---
    rospy.wait_for_message('map', OccupancyGrid, timeout=120)
    while b.pub_info.get_num_connections() == 0 or b.pub_goals.get_num_connections() == 0:
        time.sleep(0.2)
    b.publish_infos(names)
    time.sleep(1.0)
    b.publish_infos(names)
    t0 = time.time()
    rospy.loginfo('[bench] waiting for voronoi graph ...')
    rospy.wait_for_message('segments', Graph, timeout=600)
    rospy.wait_for_message('segments', Graph, timeout=600)   # router has graph with robot widths
    rospy.loginfo('[bench] graph ready after %.1f s', time.time() - t0)
    client = dynamic_reconfigure.client.Client('multi_robot_router', timeout=60)

    newfile = not os.path.exists(a.out)
    fo = open(a.out, 'a', newline='')
    wr = csv.writer(fo)
    if newfile:
        wr.writerow(['map', 'variant', 'robots', 'trial', 'success', 'router_ms', 'wall_ms',
                     'overall_path_length', 'longest_path_length', 'prio_attempts', 'speed_attempts'])
    summary = {}
    for v in variants:
        cr, pr, sr, label = VARIANTS[v]
        client.update_configuration({'collision_resolver': cr, 'priority_rescheduling': pr,
                                     'speed_rescheduling': sr, 'router_time_limit_s': a.time_limit,
                                     'publish_routing_table': True})
        time.sleep(0.5)
        for n, t, robots in problems:
            ok, dur, wall, st = b.solve(robots)
            if ok is None:
                rospy.logwarn('[bench] %s n=%d trial=%d: no planner_status (timeout)', v, n, t)
                ok = False
            wr.writerow([a.label, v, n, t, int(ok), dur, '%.1f' % wall,
                         st.overall_path_length if st else '', st.longest_path_length if st else '',
                         st.priority_scheduling_attemps if st else '', st.speed_scheduling_attemps if st else ''])
            fo.flush()
            summary.setdefault((v, n), []).append((ok, dur if dur is not None else wall))
        for n in counts:
            r = summary.get((v, n), [])
            if not r:
                continue
            succ = sum(1 for o, _ in r if o)
            tw = [w for o, w in r if o]
            print('[bench] %-10s %-8s n=%3d  solved %3d/%3d = %5.1f%%  mean router time(solved) %7.1f ms  median %7.1f ms' % (
                a.label, v, n, succ, len(r), 100.0 * succ / len(r),
                float(np.mean(tw)) if tw else float('nan'), float(np.median(tw)) if tw else float('nan')), flush=True)
    fo.close()
    rospy.signal_shutdown('done')


if __name__ == '__main__':
    main()
