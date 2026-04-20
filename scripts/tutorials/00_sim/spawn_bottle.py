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
from isaaclab.sim.spawners.spawner_cfg import RigidObjectSpawnerCfg
from isaaclab.assets import RigidObjectCfg, RigidObject
from isaaclab.sensors import FrameTransformerCfg
from isaaclab.sensors.frame_transformer.frame_transformer_cfg import OffsetCfg
from isaaclab.sim.schemas.schemas_cfg import RigidBodyPropertiesCfg
from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg
import test_assets as ta
from isaaclab.sim.utils import clone
from pxr import Usd, UsdGeom, UsdPhysics


@clone
def spawn_func(prim_path, spawn, translation, orientation):
    stage = sim_utils.get_current_stage()
    print("spawning",prim_path)
    restul = stage.GetPrimAtPath(prim_path)
    return restul

def check_prim_exists(prim: Usd.Prim) -> bool:
    if prim.IsValid():
        return True
    return False

def design_scene(sim_cfg):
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
    #prim_utils.create_prim("/World/Objects", "Xform")

    usd_path = "/home/dgargan2/bottle_open/assets/bottle.usda"
    stage = ta.get_stage(usd_path)
    prims = ta.get_all_prims(stage)
    articulation_sub_prims = list()
    create_attr_record = dict()
    for prim in prims:
        if ta.is_rigidbody(prim) and ta.match_specific_name(prim.GetPath().pathString, None, None):
            if prim in articulation_sub_prims:
                continue
            pos, rot = ta.get_prim_pos_rot(prim)
            orin_prim_path = prim.GetPath().pathString
            name = orin_prim_path.split("/")[-1]
            if name not in create_attr_record:
                create_attr_record[name] = 0
            else:
                create_attr_record[name] += 1
                name = f"{name}_{create_attr_record[name]}"
            sub_prim_path = orin_prim_path[orin_prim_path.find("/", 1) + 1 :]
            prim_path = f"/World/Objects/{sub_prim_path}"
            print(prim_path, prim.GetPath().pathString)
            print("existis", check_prim_exists(prim))
            prim_utils.create_prim(prim_path)
            rigidcfg = RigidObjectCfg(
                prim_path=prim_path,
                spawn=RigidObjectSpawnerCfg(func=spawn_func),
                init_state=RigidObjectCfg.InitialStateCfg(
                    pos=pos,
                    rot=rot,
                ),
            )


            thing = RigidObject(cfg=rigidcfg)

    

    return



def main():
    """Main function."""

    # Initialize the simulation context
    sim_cfg = sim_utils.SimulationCfg(dt=0.01, device=args_cli.device)
    sim = sim_utils.SimulationContext(sim_cfg)
    # Set main camera
    sim.set_camera_view([2.0, 0.0, 2.5], [-0.5, 0.0, 0.5])

    # Design scene
    design_scene(sim_cfg)
    # Play the simulator
    sim.reset()
    # Now we are ready!
    print("[INFO]: Setup complete...")

    # Simulate physics
    while simulation_app.is_running():
        # perform step
        sim.step()
    print("stoped")


if __name__ == "__main__":
    # run the main function
    main()
    # close sim app
    simulation_app.close()
