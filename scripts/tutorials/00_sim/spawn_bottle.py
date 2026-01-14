# Copyright (c) 2022-2025, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""This script demonstrates how to spawn prims into the scene.

.. code-block:: bash

    # Usage
    ./isaaclab.sh -p scripts/tutorials/00_sim/spawn_prims.py

"""

"""Launch Isaac Sim Simulator first."""


import argparse

from isaaclab.app import AppLauncher


# create argparser
parser = argparse.ArgumentParser(description="Tutorial on spawning prims into the scene.")
# append AppLauncher cli args
AppLauncher.add_app_launcher_args(parser)
# parse the arguments
args_cli = parser.parse_args()
# launch omniverse app
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app
"""Rest everything follows."""

import isaacsim.core.utils.prims as prim_utils

import isaaclab.sim as sim_utils
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
from isaaclab.assets import RigidObjectCfg, RigidObject
from isaaclab.sensors import FrameTransformerCfg
from isaaclab.sensors.frame_transformer.frame_transformer_cfg import OffsetCfg
from isaaclab.sim.schemas.schemas_cfg import RigidBodyPropertiesCfg
from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg


def design_scene():
    """Designs the scene by spawning ground plane, light, objects and meshes from usd files."""
    # Ground-plane
    cfg_ground = sim_utils.GroundPlaneCfg()
    cfg_ground.func("/World/defaultGroundPlane", cfg_ground)

    # spawn distant light
    cfg_light_distant = sim_utils.DistantLightCfg(
        intensity=3000.0,
        color=(0.75, 0.75, 0.75),
    )
    cfg_light_distant.func("/World/lightDistant", cfg_light_distant, translation=(1, 0, 10))

    # create a new xform prim for all objects to be spawned under
    prim_utils.create_prim("/World/Objects", "Xform")

    #mason_jar_lid_cfg = RigidObjectCfg(
    #        prim_path="/World/Objects/Mason",
    #        init_state=RigidObjectCfg.InitialStateCfg(pos=[0.5, 0, 0.055], rot=[1, 0, 0, 0]),
    #        spawn=UsdFileCfg(
    #            usd_path=f"/home/dgargan2/bottle_open/assets/bottle.usda",
    #            scale=(0.8, 0.8, 0.8),
    #        ))
    # spawn a red cone
    #mason_jar_lid = sim_utils.UsdFileCfg(usd_path=f"/home/dgargan2/bottle_open/Containers/MasonJar.usd",  deformable_props=sim_utils.DeformableBodyPropertiesCfg())
    #prim_path = '/World/Objects/'
    #mason_jar_lid = RigidObject(cfg=mason_jar_lid_cfg)
    #mason_jar_lid = print(mason_jar_lid.body_names())


    #jar.func(prim_path ,jar, translation=(0.0, 0.0, 1.05))

        # spawn a usd file of a table into the scene
   # cfg_can = sim_utils.UsdFileCfg(
   #     usd_path=f"/home/dgargan2/bottle_open/Lightwheel_wGh4WeBwpD_chips_can_berkeley_meshes/chips_can_berkeley_meshes.usd",
   #     deformable_props=sim_utils.DeformableBodyPropertiesCfg())
   # cfg_can.func("/World/Objects/Bottle", cfg_can, translation=(0.0, 0.0, 1.05))
    #bottle_cfg = ArticulationCfg(
    #    prim_path = "/World/Objects/Bottle",
    #    spawn = sim_utils.UrdfFileCfg(
    #        asset_path=f"/home/dgargan2/bottle_open/assets/twisting_lid_paper/0Z8R7wXjis/model2.urdf",
    #        rigid_props=sim_utils.RigidBodyPropertiesCfg(
    #            disable_gravity=True,
    #            max_depenetration_velocity=5.0,
    #            linear_damping=0.0,
    #            angular_damping=0.0,
    #            max_linear_velocity=1000.0,
    #            max_angular_velocity=3666.0,
    #            enable_gyroscopic_forces=True,
    #            solver_position_iteration_count=192,
    #            solver_velocity_iteration_count=1,
    #            max_contact_impulse=1e32,
    #        ),
    #        fix_base = True,
    #        joint_drive = UrdfConverterCfg.JointDriveCfg(
    #            gains = UrdfConverterCfg.JointDriveCfg.PDGainsCfg(
    #                stiffness=0.0
    #            )
    #        )
    #    ),
    #    init_state=ArticulationCfg.InitialStateCfg(
    #        pos=(0.0, 0.4, 0.1), rot=(1.0, 0.0, 0.0, 0.0), joint_pos={}, joint_vel={}
    #    ),
    #    actuators={},
#
    #)

    #bottle = Articulation(bottle_cfg)

    cone_cfg = RigidObjectCfg(
        prim_path="/World/Objects/Cone",
        spawn=sim_utils.CylinderCfg(
            radius=0.1,
            height=0.2,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                solver_position_iteration_count=16,
                    solver_velocity_iteration_count=1,
                    max_angular_velocity=1000.0,
                    max_linear_velocity=1000.0,
                    max_depenetration_velocity=5.0,
                    disable_gravity=False,
                    ),
            mass_props=sim_utils.MassPropertiesCfg(mass=1.0),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.0, 1.0, 0.0), metallic=0.2),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=[0.5, 0, 0.055], rot=[1, 0, 0, 0]),
    )
    cone_object = RigidObject(cfg=cone_cfg)

def main():
    """Main function."""

    # Initialize the simulation context
    sim_cfg = sim_utils.SimulationCfg(dt=0.01, device=args_cli.device)
    sim = sim_utils.SimulationContext(sim_cfg)
    # Set main camera
    sim.set_camera_view([2.0, 0.0, 2.5], [-0.5, 0.0, 0.5])

    # Design scene
    design_scene()
    # Play the simulator
    sim.reset()
    # Now we are ready!
    print("[INFO]: Setup complete...")

    # Simulate physics
    while simulation_app.is_running():
        # perform step
        sim.step()


if __name__ == "__main__":
    # run the main function
    main()
    # close sim app
    simulation_app.close()
