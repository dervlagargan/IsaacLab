# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab.assets import RigidObjectCfg, AssetBaseCfg, ArticulationCfg
from isaaclab.sensors import FrameTransformerCfg
from isaaclab.sensors.frame_transformer.frame_transformer_cfg import OffsetCfg
from isaaclab.sim.schemas.schemas_cfg import RigidBodyPropertiesCfg
from isaaclab.sim.spawners.from_files.from_files_cfg import UsdFileCfg
import isaaclab.sim as sim_utils
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
import isaacsim.core.utils.prims as prim_utils
from isaaclab.sim.utils import clone
from pxr import Usd, UsdGeom, UsdPhysics
from isaaclab.sim.spawners.spawner_cfg import RigidObjectSpawnerCfg

from isaaclab_tasks.manager_based.manipulation.lift import mdp
from isaaclab_tasks.manager_based.manipulation.lift.lift_env_cfg import LiftEnvCfg

##
# Pre-defined configs
##
from isaaclab.markers.config import FRAME_MARKER_CFG  # isort: skip
from isaaclab_assets.robots.franka import FRANKA_PANDA_CFG  # isort: skip

@clone
def spawn_func(prim_path, spawn, translation, orientation):
    stage = sim_utils.get_current_stage()
    restul = stage.GetPrimAtPath(prim_path)
    return restul

def get_all_prims(stage, prim=None, prims_list=None):
    if prims_list is None:
        prims_list = []
    if prim is None:
        prim = stage.GetPseudoRoot()
    for child in prim.GetChildren():
        prims_list.append(child)
        get_all_prims(stage, child, prims_list)
    return prims_list

def get_stage(usd_path):
    stage = Usd.Stage.Open(usd_path)
    return stage

def get_prim_pos_rot(prim):
    xformable = UsdGeom.Xformable(prim)
    if not xformable:
        return None, None
    matrix = xformable.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    if matrix.Orthonormalize(issueWarning=True):
        rot = matrix.ExtractRotationQuat()
        rot_list = [rot.GetReal(), rot.GetImaginary()[0], rot.GetImaginary()[1], rot.GetImaginary()[2]]
    else:
        rot_list = [1, 0, 0, 0]
    pos = matrix.ExtractTranslation()
    pos_list = list(pos)

    return pos_list, rot_list

def is_rigidbody(prim):
    return prim.HasAPI(UsdPhysics.RigidBodyAPI)

def match_specific_name(prim_path, specific_name_list, exlude_name_list):
    match_specific = (
        True
        if specific_name_list is None
        else any([specific_name in prim_path for specific_name in specific_name_list])
    )
    match_exclude = False if exlude_name_list is None else any([exclude in prim_path for exclude in exlude_name_list])

    return match_specific and not match_exclude



def spawn_bottle(env_cfg):
    usd_path = "/home/dgargan2/bottle_open/assets/bottle.usda"
    stage = get_stage(usd_path)
    prims = get_all_prims(stage)
    articulation_sub_prims = list()
    create_attr_record = dict()
    prims_cfg = []
    for prim in prims:
        if is_rigidbody(prim) and match_specific_name(prim.GetPath().pathString, None, None):
            if prim in articulation_sub_prims:
                continue
            pos, rot = get_prim_pos_rot(prim)
            orin_prim_path = prim.GetPath().pathString
            name = orin_prim_path.split("/")[-1]
            if name not in create_attr_record:
                create_attr_record[name] = 0
            else:
                create_attr_record[name] += 1
                name = f"{name}_{create_attr_record[name]}"
            sub_prim_path = orin_prim_path[orin_prim_path.find("/", 1) + 1 :]
            
            prim_path = f"/Object/{sub_prim_path}"   
            prim_v = "{ENV_REGEX_NS}" + prim_path

            print(prim_path, prim.GetPath().pathString)
           # prim_utils.create_prim(prim_path)
            rigidcfg = RigidObjectCfg(
                prim_path=prim_path,
                spawn=RigidObjectSpawnerCfg(func=spawn_func),
                init_state=RigidObjectCfg.InitialStateCfg(
                    pos=pos,
                    rot=rot,
                ),
            )

            prims_cfg.append(rigidcfg)


    return prims_cfg[0]

def print_spawn_bottle():
    return RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/Object",
        init_state=RigidObjectCfg.InitialStateCfg(pos=[0.5, 0, 0.055], rot=[1, 0, 0, 0]),
        spawn=UsdFileCfg(
            usd_path=f"/home/dgargan2/bottle_open/assets/bottle.usda",
            scale=(0.8, 0.8, 0.8),
            rigid_props=RigidBodyPropertiesCfg(
                solver_position_iteration_count=16,
                solver_velocity_iteration_count=1,
                max_angular_velocity=1000.0,
                max_linear_velocity=1000.0,
                max_depenetration_velocity=5.0,
                disable_gravity=False,
            ),
        ),
    )


from pxr import Usd
from isaaclab.sim.utils.stage import get_current_stage

def print_prim_paths_under(root_prim_path: str):
    """
    Prints the prim paths for everything at or below `root_prim_path` in the current stage.
    """
    stage: Usd.Stage = get_current_stage()
    root_prim = stage.GetPrimAtPath(root_prim_path)
    if not root_prim.IsValid():
        print(f"[WARN] Prim not found: {root_prim_path}")
        return

    print(f"[INFO] Listing prims under: {root_prim_path}")
    # Include the root itself
    print(root_prim.GetPath().pathString)
    # Depth-first traversal of children
    for prim in root_prim.GetChildren():
        _print_children_recursive(prim)

def _print_children_recursive(prim: Usd.Prim):
    print(prim.GetPath().pathString)
    for child in prim.GetChildren():
        _print_children_recursive(child)


def print_tree():
    stage = get_current_stage()
    root = stage.GetPrimAtPath("/World/envs/env_0/ObjectRoot")
    if not root.IsValid():
        carb.log_info("ObjectRoot missing!")
        return
    for child in root.GetDescendants():
        carb.log_info(child.GetPath().pathString)




@configclass
class FrankaCubeLiftEnvCfg(LiftEnvCfg):
    def __post_init__(self):
        # post init of parent
        super().__post_init__()

        # Set Franka as robot
        self.scene.robot = FRANKA_PANDA_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

        # Set actions for the specific robot type (franka)
        self.actions.arm_action = mdp.JointPositionActionCfg(
            asset_name="robot", joint_names=["panda_joint.*"], scale=0.5, use_default_offset=True
        )
        self.actions.gripper_action = mdp.BinaryJointPositionActionCfg(
            asset_name="robot",
            joint_names=["panda_finger.*"],
            open_command_expr={"panda_finger_.*": 0.04},
            close_command_expr={"panda_finger_.*": 0.0},
        )
        # Set the body name for the end effector
        self.commands.object_pose.body_name = "panda_hand"

        cfg_cone = sim_utils.ConeCfg(
            radius=0.15,
            height=0.5,
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(1.0, 0.0, 0.0)),
        )
        
        #Set Cube as object
        self.scene.object = RigidObjectCfg(
            prim_path="{ENV_REGEX_NS}/Object",
            init_state=RigidObjectCfg.InitialStateCfg(pos=[0.5, 0, 0.055], rot=[1, 0, 0, 0]),
            spawn=UsdFileCfg(
                usd_path=f"{ISAAC_NUCLEUS_DIR}/Props/Blocks/DexCube/dex_cube_instanceable.usd",
                scale=(0.8, 0.8, 0.8),
                rigid_props=RigidBodyPropertiesCfg(
                    solver_position_iteration_count=16,
                    solver_velocity_iteration_count=1,
                    max_angular_velocity=1000.0,
                    max_linear_velocity=1000.0,
                    max_depenetration_velocity=5.0,
                    disable_gravity=False,
                ),
            ),
        )


        marker_cfg = FRAME_MARKER_CFG.copy()
        marker_cfg.markers["frame"].scale = (0.1, 0.1, 0.1)
        marker_cfg.prim_path = "/Visuals/FrameTransformer"
        self.scene.ee_frame = FrameTransformerCfg(
            prim_path="{ENV_REGEX_NS}/Robot/panda_link0",
            debug_vis=False,
            visualizer_cfg=marker_cfg,
            target_frames=[
                FrameTransformerCfg.FrameCfg(
                    prim_path="{ENV_REGEX_NS}/Robot/panda_hand",
                    name="end_effector",
                    offset=OffsetCfg(
                        pos=[0.0, 0.0, 0.1034],
                    ),
                ),
            ],
        )

@configclass
class FrankaCubeLiftEnvCfg_PLAY(FrankaCubeLiftEnvCfg):
    def __post_init__(self):
        # post init of parent
        super().__post_init__()

        # make a smaller scene for play
        self.scene.num_envs = 50
        self.scene.env_spacing = 2.5
        # disable randomization for play
        self.observations.policy.enable_corruption = False
