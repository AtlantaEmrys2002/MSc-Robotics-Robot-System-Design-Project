"""Build the Gazebo Sim (Harmonic) world SDF from config/layout.yaml (no ROS).

One layout file is the single description of the test arena: the world is generated from
it at launch time, and the fake arm (sim_arm_node.py) reads the same file to know where the
blocks and bins are. Model names: block_<colour>, podium_<colour>, bin_<colour>.
"""
import yaml

SDF_HEADER = """<?xml version="1.0"?>
<sdf version="1.10">
  <world name="{name}">
    <physics name="4ms" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.8 0.8 0.8 1</background>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material>{grey}</material>
        </visual>
      </link>
    </model>
"""


def material(rgb):
    """SDF material body (ambient + diffuse, low specular) for an RGB colour."""
    r, g, b = rgb
    return ('<ambient>%.3f %.3f %.3f 1</ambient><diffuse>%.3f %.3f %.3f 1</diffuse>'
            '<specular>0.05 0.05 0.05 1</specular>' % (r, g, b, r, g, b))


def box_shape(sx, sy, sz):
    """SDF box geometry."""
    return '<geometry><box><size>%.3f %.3f %.3f</size></box></geometry>' % (sx, sy, sz)


def static_box(name, x, y, z, sx, sy, sz, rgb):
    """A static box model (walls, obstacles)."""
    shape = box_shape(sx, sy, sz)
    return ('    <model name="%s"><static>true</static><pose>%.3f %.3f %.3f 0 0 0</pose>'
            '<link name="link"><collision name="c">%s</collision>'
            '<visual name="v">%s<material>%s</material></visual></link></model>\n'
            % (name, x, y, z, shape, shape, material(rgb)))


def podium(name, x, y, radius, height):
    """A static grey cylinder the block stands on."""
    shape = ('<geometry><cylinder><radius>%.3f</radius><length>%.3f</length></cylinder>'
             '</geometry>' % (radius, height))
    return ('    <model name="%s"><static>true</static><pose>%.3f %.3f %.3f 0 0 0</pose>'
            '<link name="link"><collision name="c">%s</collision>'
            '<visual name="v">%s<material>%s</material></visual></link></model>\n'
            % (name, x, y, height / 2, shape, shape, material((0.45, 0.45, 0.45))))


def block(name, x, y, z, size, rgb, mass=0.05):
    """A dynamic cube (so the fake arm can move it with set_pose and it settles)."""
    shape = box_shape(size, size, size)
    inertia = mass * size * size / 6.0
    return ('    <model name="%s"><pose>%.3f %.3f %.3f 0 0 0</pose><link name="link">'
            '<inertial><mass>%.3f</mass><inertia><ixx>%.6f</ixx><iyy>%.6f</iyy>'
            '<izz>%.6f</izz></inertia></inertial>'
            '<collision name="c">%s<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2>'
            '</ode></friction></surface></collision>'
            '<visual name="v">%s<material>%s</material></visual></link></model>\n'
            % (name, x, y, z, mass, inertia, inertia, inertia, shape, shape, material(rgb)))


def open_bin(name, x, y, size, height, wall, rgb):
    """A static open-top box: floor and four walls in one link."""
    parts = [('floor', 0, 0, wall / 2, size, size, wall),
             ('n', 0, (size - wall) / 2, height / 2, size, wall, height),
             ('s', 0, -(size - wall) / 2, height / 2, size, wall, height),
             ('e', (size - wall) / 2, 0, height / 2, wall, size, height),
             ('w', -(size - wall) / 2, 0, height / 2, wall, size, height)]
    body = ''
    for part, px, py, pz, sx, sy, sz in parts:
        shape = box_shape(sx, sy, sz)
        pose = '<pose>%.3f %.3f %.3f 0 0 0</pose>' % (px, py, pz)
        body += ('<collision name="c_%s">%s%s</collision>'
                 '<visual name="v_%s">%s%s<material>%s</material></visual>'
                 % (part, pose, shape, part, pose, shape, material(rgb)))
    return ('    <model name="%s"><static>true</static><pose>%.3f %.3f 0 0 0 0</pose>'
            '<link name="link">%s</link></model>\n' % (name, x, y, body))


def load_layout(path):
    """Read a layout YAML file into a dict."""
    with open(path) as f:
        return yaml.safe_load(f)


def block_rest_z(layout):
    """Height of a block's centre when it stands on its podium."""
    return layout['podium']['height'] + layout['block_size'] / 2


def build_world(layout):
    """Return the world SDF (string) for a layout dict."""
    grey, wall_grey = (0.7, 0.7, 0.7), (0.55, 0.55, 0.6)
    out = SDF_HEADER.format(name=layout['world_name'], grey=material(grey))
    a = layout['arena']
    h, t = a['wall_height'], a['wall_thickness']
    w, d = a['x_max'] - a['x_min'], a['y_max'] - a['y_min']
    cx, cy = (a['x_min'] + a['x_max']) / 2, (a['y_min'] + a['y_max']) / 2
    out += static_box('boundary_n', cx, a['y_max'] + t / 2, h / 2, w + 2 * t, t, h, wall_grey)
    out += static_box('boundary_s', cx, a['y_min'] - t / 2, h / 2, w + 2 * t, t, h, wall_grey)
    out += static_box('boundary_e', a['x_max'] + t / 2, cy, h / 2, t, d, h, wall_grey)
    out += static_box('boundary_w', a['x_min'] - t / 2, cy, h / 2, t, d, h, wall_grey)
    for name, (ox, oy, sx, sy) in (layout.get('obstacles') or {}).items():
        out += static_box(name, ox, oy, h / 2, sx, sy, h, wall_grey)
    p = layout['podium']
    for colour, (bx, by) in layout['blocks'].items():
        out += podium('podium_' + colour, bx, by, p['radius'], p['height'])
        out += block('block_' + colour, bx, by, block_rest_z(layout) + 0.002,
                     layout['block_size'], layout['colours'][colour])
    b = layout['bin']
    for colour, (bx, by) in layout['bins'].items():
        out += open_bin('bin_' + colour, bx, by, b['size'], b['height'], b['wall'],
                        layout['colours'][colour])
    return out + '  </world>\n</sdf>\n'


def main():
    """CLI: world_gen <layout.yaml> <out.sdf>."""
    import sys
    if len(sys.argv) != 3:
        sys.exit('usage: world_gen <layout.yaml> <out.sdf>')
    with open(sys.argv[2], 'w') as f:
        f.write(build_world(load_layout(sys.argv[1])))


if __name__ == '__main__':
    main()
