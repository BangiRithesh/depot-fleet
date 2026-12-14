"""Build a relocatable Harmonic world from original Fuel visuals."""
from itertools import count
from math import pi
from xml.etree import ElementTree as ET

from scenario import CART_WIDTH, cart_pose, slide_pose, traffic
from assets import CACHE, prepare
from fleet import BAYS, DECK, HOMES, JOBS, PICK, ROBOTS, WALL, SCANNER

COLORS = ('0.04 0.66 0.87', '1 0.42 0.04', '0.19 0.82 0.49')
STEEL, WHITE = '0.09 0.14 0.19', '0.82 0.87 0.89'
BELT = 'conveyor_block/meshes/conveyor_block_visual.glb'
serial = count()


def pose(x, y, z, yaw=0, roll=0):
    return f'<pose>{x} {y} {z} {roll} 0 {yaw}</pose>'


def box(x, y, z, sx, sy, sz, color, solid=False):
    shape = pose(x, y, z) + f'<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
    n = next(serial)
    visual = (f'<visual name="v{n}">{shape}<material><ambient>{color} 1</ambient>'
              f'<diffuse>{color} 1</diffuse></material></visual>') if color else ''
    return visual + (f'<collision name="c{n}">{shape}</collision>' if solid else '')


def mesh(path, x=0, y=0, z=0, yaw=0, scale='1 1 1'):
    return f"""<visual name="mesh{next(serial)}">{pose(x,y,z,yaw)}
    <geometry><mesh><uri>{path}</uri><scale>{scale}</scale></mesh></geometry></visual>"""


def plugin(lib, system, config=''):
    return f'<plugin filename="gz-sim-{lib}-system" name="gz::sim::systems::{system}">{config}</plugin>'


def depot():
    model = ET.parse(CACHE / 'Depot/model.sdf').find('model')
    for material in model.findall('.//material[script]'):
        material.remove(material.find('script'))  # Classic fallback, PBR remains
    # Cut away the overhead fans and pillar assembly that obscure the camera.
    model.find('static').text = 'true'
    for child in list(model):
        if child.tag in ('plugin', 'joint') or (child.tag == 'link' and child.get('name') != 'main'):
            model.remove(child)
    main = model.find('link')
    for part in ('PILLERS_visual', 'FANS_visual', 'ROOF_visual', 'BOXSET_visual', 'crates', 'STAIRS_visual'):
        main.remove(main.find(f"visual[@name='{part}']"))
    for tag in model.iter():
        if tag.text and tag.text.startswith(('materials/', 'meshes/')):
            tag.text = 'Depot/' + tag.text
    return ET.tostring(model, encoding='unicode')


def carton(x=0, y=0, z=0):
    return mesh('Cardboard_box/meshes/cardboard_box.dae', x, y, z, scale='.96 .76 .74')


def robot(i):
    name, color = f'amr{i+1}', COLORS[i]
    body = mesh('MiR100/meshes/body.obj')
    body += box(0, 0, .215, .88, .57, .28, None, True)
    body += box(0, 0, .362, .85, .566, .032, color)
    wheels = ''
    for side, sign in [('left', 1), ('right', -1)]:
        y = sign * .25
        for x in (-.334, .262):
            body += mesh('MiR100/meshes/WheelMain.obj', x, sign*.22, .062)
        body += box(0, sign*.273, .433, .83, .022, .106, color)
        wheels += f"""
        <link name="{side}">{pose(0,y,.062)}
          <inertial><mass>2</mass><inertia><ixx>.005</ixx><iyy>.005</iyy><izz>.005</izz></inertia></inertial>
          {mesh('MiR100/meshes/WheelSide.obj')}
          <collision name="tire">{pose(0,0,0,roll=pi/2)}
            <geometry><cylinder><radius>.062</radius><length>.038</length></cylinder></geometry>
          </collision>
        </link>
        <joint name="{side}_wheel" type="revolute"><parent>base</parent><child>{side}</child>
          <axis><xyz>0 1 0</xyz></axis></joint>"""
    for x in (-.31, .31):
        body += f"""<collision name="caster{next(serial)}">{pose(x,0,.039)}
        <geometry><sphere><radius>.039</radius></sphere></geometry>
        <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>"""
    for x in (-.21, .21):
        body += mesh('DeliveryRobotWithConveyor/meshes/agv_conveyor_visual.glb',
                     x, 0, .376, pi/2, '1 .82 .25')
    for k in range(10):
        body += box(-.36+.08*k, 0, .502, .018, .46, .004, '.29 .34 .39')
    for side in (-1, 1):
        body += box(0, side*.27, .498, .84, .028, .018, color)
    body += box(.435, 0, .36, .045, .135, .072, STEEL)
    body += f"""<sensor name="imu" type="imu"><topic>/{name}/imu</topic>
        <always_on>true</always_on><update_rate>50</update_rate></sensor>"""
    # Open-ended deck. A 0.382 x 0.302 carton sweeps a 0.487 m circle.
    for side in (-1, 1):
        body += box(side*.445, 0, .48, .05, .50, .048, STEEL)
        body += box(side*.451, 0, .502, .02, .46, .004, WHITE)
        body += box(0, side*.277, .671, .042, .032, .35, STEEL)
    body += f"""<visual name="turntable">{pose(0,0,.503)}
        <geometry><cylinder><radius>.248</radius><length>.004</length></cylinder></geometry>
        <material><ambient>.22 .28 .32 1</ambient><diffuse>.22 .28 .32 1</diffuse></material></visual>"""
    body += box(0, 0, .858, .052, .586, .028, STEEL)
    body += box(0, 0, .895, .105, .105, .05, color)
    body += f"""<sensor name="scanner" type="gpu_lidar">{pose(SCANNER,0,.94)}
      <topic>/{name}/scan</topic><gz_frame_id>{name}/laser</gz_frame_id>
      <update_rate>8</update_rate><always_on>true</always_on>
      <lidar><scan><horizontal><samples>540</samples><resolution>1</resolution>
      <min_angle>{-pi}</min_angle><max_angle>{pi}</max_angle></horizontal></scan>
      <range><min>0.08</min><max>35</max><resolution>.01</resolution></range></lidar></sensor>"""
    drive = plugin('diff-drive', 'DiffDrive', f"""
        <left_joint>left_wheel</left_joint><right_joint>right_wheel</right_joint>
        <wheel_separation>.5</wheel_separation><wheel_radius>.062</wheel_radius>
        <topic>/{name}/cmd_vel</topic><odom_topic>/{name}/wheel</odom_topic>
        <odom_publish_frequency>40</odom_publish_frequency>""")
    reference = plugin('odometry-publisher', 'OdometryPublisher',
                       f'<odom_topic>/{name}/fix</odom_topic><odom_publish_frequency>30</odom_publish_frequency>')
    return f"""<model name="{name}">{pose(*HOMES[i],.002)}
        <link name="base"><inertial>{pose(0,0,.18)}<mass>58</mass>
        <inertia><ixx>2.7</ixx><iyy>4.6</iyy><izz>5.5</izz></inertia></inertial>
        {body}</link>{wheels}{drive}{reference}</model>"""


def workcell():
    floor = ''
    # Solid perimeter with a continuous high-contrast strip in the laser plane.
    for s in (-1, 1):
        for x, y, w, h in ((s*(WALL[0]+.05), 0, .1, 14.6), (0, s*(WALL[1]+.05), 29.8, .1)):
            floor += box(x, y, .65, w, h, 1.30, None, True)
            floor += box(x, y, .92, w, h, .19, STEEL)
            floor += box(x, y, 1.03, w, h, .04, COLORS[1])
    for y in (-5.08, -.135, 4.81):
        floor += box(-15.07, y, 1.67, .09, 3.36, 3.34, '.42 .48 .54')
        for row in range(1, 13):
            floor += box(-15.01, y, row*.25, .035, 3.34, .024, STEEL)
        floor += box(-14.98, y, 2.87, .06, 3.34, .27, '.025 .43 .43')
    for i, home in enumerate(HOMES):
        x, y = home
        for sign in (-1, 1):
            floor += box(x, y + sign*.51, .005, 1.12, .047, .006, COLORS[i])
            floor += box(x + sign*.54, y, .005, .047, 1, .006, COLORS[i])
        for k in range(i+1):
            floor += box(x-.1*k, y-.405, .005, .055, .11, .006, COLORS[i])
    for s in (-1, 1):
        floor += box(0, s*6.6, .005, 28, .05, .006, WHITE)
    for k in range(7):
        floor += mesh(BELT, PICK[0]-.9-.5*k, 0, 0, pi/2)
    for s in (-1, 1):
        floor += box(PICK[0]-2.4, s*.26, .44, 3.5, .035, .075, COLORS[1])
    floor += box(PICK[0]-2.4, 0, .23, 3.5, .48, .45, STEEL, True)
    for i, (x, y) in enumerate(BAYS):
        rack = x + 1.85
        floor += mesh('Pallet_Rack/base_visual.glb', rack, y, 0, pi/2)
        floor += box(rack, y, .24, 1.46, 2.54, .48, STEEL, True)
        floor += box(rack+.7, y, 1.52, .04, 2.54, 3.04, STEEL, True)
        floor += box(rack, y, 1.53, 1.44, 2.5, .04, STEEL)
        floor += box(rack, y, 3.04, 1.44, 2.5, .04, STEEL)
        floor += box(rack-.75, y, 1.49, .047, 2.5, .1, COLORS[i])
        floor += box(x+1.4, y, .25, 1.5, .5, .5, None, True)
        for k in range(3):
            floor += mesh(BELT, x+.9+k*.5, y, 0, pi/2)
        for k in range(4):
            floor += carton(rack-.25, y-.84+.55*k, 1.55)
    return f'<model name="sortation"><static>true</static><link name="floor">{floor}</link></model>'


def slide(index, point):
    body = box(0, 0, .482, .26, .455, .04, STEEL)
    for k in range(8):
        body += box(-.112+.032*k, 0, .503, .016, .445, .002, WHITE)
    return f"""<model name="slide{index}">{pose(*slide_pose(point))}
        <link name="extension"><gravity>false</gravity>{body}</link></model>"""


def trolley(index, track):
    # Solid rolling bins with a high-visibility band in the laser plane.
    w = CART_WIDTH
    body = box(0, 0, .62, w, w, 1., '.11 .19 .26', True)
    for z in (.18, .96, 1.1):
        body += box(0, 0, z, w+.012, w+.012, .065, '1 .51 .025')
    for s in (-1, 1):
        for t in (-1, 1):
            body += box(s*.32, t*.32, .065, .095, .12, .13, '.045 .05 .065')
            body += box(s*.38, t*.38, .57, .05, .05, .7, '.41 .51 .59')
    return f"""<model name="cart{index}">{pose(*cart_pose(track, 0))}
        <link name="bin"><gravity>false</gravity>{body}</link></model>"""


def build(rate=1, camera=False, seed=0):
    prepare()
    systems = (plugin('physics', 'Physics') + plugin('user-commands', 'UserCommands') +
               plugin('scene-broadcaster', 'SceneBroadcaster') + plugin('imu', 'Imu'))
    systems += plugin('sensors', 'Sensors', '<render_engine>ogre2</render_engine>')
    if camera:
        for name, location, fov, hz, width, height in [
                ('overview', '0 -9.3 17 0 1.075 1.5707963', 1.50, 1, 1440, 900),
                ('pickup', '-10.83 -1.75 1.62 0 .515 1.43', 1.08, 4, 1040, 660),
                ('handoff', '9.02 3.30 1.48 0 .46 1.73', 1.15, 4, 1040, 660)]:
            systems += f"""<model name="{name}"><static>true</static><link name="mount">
              <sensor name="camera" type="camera"><pose>{location}</pose>
              <topic>/{name}</topic><update_rate>{hz}</update_rate><always_on>true</always_on>
              <camera><horizontal_fov>{fov}</horizontal_fov><image><width>{width}</width>
              <height>{height}</height><format>R8G8B8</format></image><clip><near>.05</near><far>60</far></clip>
              </camera></sensor></link></model>"""
    plates = ''.join(slide(k, p) for k, p in enumerate((PICK, *BAYS)))
    carts = ''.join(trolley(k, track) for k, track in enumerate(traffic(seed)))
    boxes = ''.join(f"""<model name="box{j}">{pose(PICK[0]-1.2-.52*j,0,DECK)}
        <link name="package"><gravity>false</gravity>{carton()}</link></model>""" for j in range(JOBS))
    path = CACHE / 'warehouse.sdf'
    path.write_text(f"""<sdf version="1.10"><world name="depot">
      <physics name="dart" type="ignored"><max_step_size>.004</max_step_size>
        <real_time_factor>{rate}</real_time_factor></physics>
      {systems}
      <scene><ambient>.56 .59 .64 1</ambient><background>.16 .19 .24 1</background><shadows>false</shadows></scene>
      <light type="directional" name="skylight">{pose(0,0,7)}
        <diffuse>.54 .53 .50 1</diffuse><specular>.18 .19 .21 1</specular>
        <direction>-.3 .35 -1</direction><cast_shadows>false</cast_shadows></light>
      <light type="spot" name="aisle">{pose(0,-1,6.7)}
        <diffuse>.65 .68 .72 1</diffuse><specular>.35 .38 .4 1</specular>
        <attenuation><range>16</range><constant>1</constant><linear>.05</linear><quadratic>.008</quadratic></attenuation>
        <direction>0 .1 -1</direction><spot><inner_angle>.65</inner_angle><outer_angle>1.25</outer_angle><falloff>1</falloff></spot>
        <cast_shadows>true</cast_shadows></light>
      {depot()}{workcell()}{boxes}{plates}{carts}{''.join(robot(i) for i in ROBOTS)}
      </world></sdf>""")
    return path


if __name__ == '__main__':
    print(build())
