"""Two cars on a highway as a Gazebo world. The automated car stands on four sprung wheels, and the
grip of the road acts through its tyres."""

STEP = 0.001  # s
LENGTH, WIDTH = 4.8, 1.9  # m, as in the engine
BODY_MASS, WHEEL_MASS = 1600.0, 22.0  # kg
MASS = BODY_MASS + 4 * WHEEL_MASS
RADIUS = 0.33  # m, of a wheel
WHEELBASE, TRACK, HEIGHT = 2.8, 1.6, 0.55  # m, the last one of the center of mass
SPRING, DAMPER = 35_000.0, 3_500.0  # N/m and Ns/m at every wheel
WHEEL_INERTIA = 0.5 * WHEEL_MASS * RADIUS**2
WHEELS = {
    "front_left": (WHEELBASE / 2, TRACK / 2),
    "front_right": (WHEELBASE / 2, -TRACK / 2),
    "rear_left": (-WHEELBASE / 2, TRACK / 2),
    "rear_right": (-WHEELBASE / 2, -TRACK / 2),
}


def world(grip, lead_ahead, lead_side):
    wheels = "\n".join(wheel(name, *place, grip) for name, place in WHEELS.items())
    return f"""<?xml version="1.0"?>
<sdf version="1.10">
  <world name="highway">
    <physics name="fine" type="dart">
      <max_step_size>{STEP}</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <light type="directional" name="sun"><direction>-0.5 0.4 -0.9</direction></light>
    <model name="road">
      <static>true</static>
      <link name="road">
        <collision name="surface">
          <geometry><plane><normal>0 0 1</normal><size>2000 20</size></plane></geometry>
          {surface(grip)}
        </collision>
        <visual name="surface">
          <geometry><plane><normal>0 0 1</normal><size>2000 20</size></plane></geometry>
        </visual>
      </link>
    </model>
    <model name="ego">
      <link name="body">
        <pose>0 0 {HEIGHT} 0 0 0</pose>
        <inertial><mass>{BODY_MASS}</mass>{box_inertia(BODY_MASS)}</inertial>
        {box("ego", "0.13 0.16 0.42 1")}
      </link>
{wheels}
    </model>
    <model name="lead">
      <pose>{lead_ahead:.6f} {lead_side:.6f} {HEIGHT} 0 0 0</pose>
      <link name="body">
        <gravity>false</gravity>
        <inertial><mass>{MASS}</mass>{box_inertia(MASS)}</inertial>
        {box("lead", "0.9 0.35 0.25 1")}
      </link>
    </model>
  </world>
</sdf>
"""


def box_inertia(mass, height=1.2):
    x, y, z = LENGTH**2, WIDTH**2, height**2
    values = (mass / 12 * (y + z), mass / 12 * (x + z), mass / 12 * (x + y))
    terms = "".join(
        f"<{n}>{v:.6g}</{n}>" for n, v in zip(("ixx", "iyy", "izz"), values, strict=True)
    )
    return f"<inertia>{terms}</inertia>"


def box(name, color):
    return f"""<visual name="{name}">
          <geometry><box><size>{LENGTH} {WIDTH} 0.8</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>"""


def surface(grip):
    return (
        f"""<surface><friction><ode><mu>{grip}</mu><mu2>{grip}</mu2></ode></friction></surface>"""
    )


def wheel(name, ahead, left, grip):
    """A wheel on its own strut. The strut starts out carrying its share of the car."""
    spin, side = WHEEL_INERTIA, WHEEL_MASS * RADIUS**2 / 4
    sag = BODY_MASS * 9.81 / 4 / SPRING
    return f"""      <link name="{name}_strut">
        <pose>{ahead} {left} {RADIUS} 0 0 0</pose>
        <inertial><mass>4</mass>
          <inertia><ixx>0.05</ixx><iyy>0.05</iyy><izz>0.05</izz></inertia></inertial>
      </link>
      <joint name="{name}_spring" type="prismatic">
        <parent>body</parent><child>{name}_strut</child>
        <axis><xyz>0 0 1</xyz><dynamics>
          <spring_reference>{-sag:.6f}</spring_reference>
          <spring_stiffness>{SPRING}</spring_stiffness><damping>{DAMPER}</damping>
        </dynamics></axis>
      </joint>
      <link name="{name}">
        <pose>{ahead} {left} {RADIUS} 0 0 0</pose>
        <inertial><mass>{WHEEL_MASS - 4}</mass>
          <inertia><ixx>{side:.4f}</ixx><iyy>{spin:.4f}</iyy><izz>{side:.4f}</izz></inertia>
        </inertial>
        <collision name="tyre">
          <geometry><sphere><radius>{RADIUS}</radius></sphere></geometry>{surface(grip)}
        </collision>
        <visual name="tyre">
          <pose>0 0 0 1.5708 0 0</pose>
          <geometry><cylinder><radius>{RADIUS}</radius><length>0.22</length></cylinder></geometry>
        </visual>
      </link>
      <joint name="{name}_axle" type="revolute">
        <parent>{name}_strut</parent><child>{name}</child>
        <axis><xyz>0 1 0</xyz></axis>
      </joint>"""
