"""Create the AMR Fleet Twin map (Unreal Editor Python).

The map only holds lighting; the warehouse is built at runtime from layouts/<id>.json by the game mode, so the
binary asset can always be regenerated from this script:

    UnrealEditor-Cmd.exe <path>/AmrFleetTwin.uproject -run=pythonscript -script="<path>/Scripts/Editor/create_maps.py" -unattended -nullrhi

Assets (recreated on every run):
- /Game/Maps/B_Warehouse   sun + sky atmosphere + sky light, manual exposure (no eye adaptation)
"""

import unreal

MAP_PATH = "/Game/Maps/B_Warehouse"

SUN_LUX = 20000.0
SUN_PITCH_DEG = -55.0
SUN_YAW_DEG = 30.0
EXPOSURE_EV100 = 12.5

eal = unreal.EditorAssetLibrary


def log(message):
    unreal.log(f"[create_maps] {message}")


def spawn(actor_class, location=(0.0, 0.0, 0.0), rotation=(0.0, 0.0, 0.0), label=None):
    pitch, yaw, roll = rotation
    actor = unreal.EditorLevelLibrary.spawn_actor_from_class(
        actor_class, unreal.Vector(*location), unreal.Rotator(roll=roll, pitch=pitch, yaw=yaw)
    )
    if actor is None:
        raise RuntimeError(f"could not spawn {actor_class}")
    if label:
        actor.set_actor_label(label)
    return actor


def create_map():
    if eal.does_asset_exist(MAP_PATH):
        eal.delete_asset(MAP_PATH)
    world = unreal.EditorLoadingAndSavingUtils.new_blank_map(False)
    if world is None:
        raise RuntimeError("could not create a blank map")

    sun = spawn(unreal.DirectionalLight, (0.0, 0.0, 1500.0), (SUN_PITCH_DEG, SUN_YAW_DEG, 0.0), "Sun")
    light = sun.get_component_by_class(unreal.DirectionalLightComponent)
    light.set_editor_property("mobility", unreal.ComponentMobility.MOVABLE)
    light.set_editor_property("intensity", SUN_LUX)
    light.set_editor_property("atmosphere_sun_light", True)
    light.set_editor_property("cast_shadows", True)

    spawn(unreal.SkyAtmosphere, label="SkyAtmosphere")

    sky = spawn(unreal.SkyLight, (0.0, 0.0, 1000.0), label="SkyLight")
    sky_light = sky.get_component_by_class(unreal.SkyLightComponent)
    sky_light.set_editor_property("mobility", unreal.ComponentMobility.MOVABLE)
    sky_light.set_editor_property("real_time_capture", True)

    volume = spawn(unreal.PostProcessVolume, label="PostProcess")
    volume.set_editor_property("unbound", True)
    settings = volume.get_editor_property("settings")
    for name, value in (
        ("auto_exposure_method", unreal.AutoExposureMethod.AEM_MANUAL),
        ("auto_exposure_apply_physical_camera_exposure", False),
        ("auto_exposure_bias", -EXPOSURE_EV100),  # manual mode: EV100 = -bias
        ("motion_blur_amount", 0.0),
    ):
        settings.set_editor_property(f"override_{name}", True)
        settings.set_editor_property(name, value)
    volume.set_editor_property("settings", settings)

    if not unreal.EditorLoadingAndSavingUtils.save_map(world, MAP_PATH):
        raise RuntimeError(f"could not save {MAP_PATH}")
    log(f"saved {MAP_PATH}")


create_map()
log("done")
