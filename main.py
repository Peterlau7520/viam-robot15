import asyncio
import os

from dotenv import load_dotenv
from viam.robot.client import RobotClient
from viam.components.arm import Arm
from viam.components.gripper import Gripper
from viam.components.camera import Camera
from viam.services.generic import Generic as GenericService
from viam.services.motion import Motion
from viam.proto.common import Pose, PoseInFrame

from viam.proto.component.arm import JointPositions
from viam.components.switch import Switch
from viam.services.motion import Motion
from viam.proto.common import PoseInFrame, Pose
from viam.services.vision import VisionClient

load_dotenv()

# point A, the arm's rest/start position
POINT_A = PoseInFrame(
    reference_frame="world",
    pose=Pose(
        x=474.9497435618739, #
        y=-55.570324915597766,# 
        z=517.5931444491939, #height
        o_x=0.046534759760605664,
        o_y=-0.062078252583740126,
        o_z=-0.9969858608276104,
        theta=126.27567483203609,
    ),
)

# point B, captured from the arm's end position with object held
POINT_B = PoseInFrame(
    reference_frame="world",
    pose=Pose(
        x=676.2768377518769,
        y=-7.987998161257907,
        z=215.29080505838482,
        o_x=0.042427363170471924,
        o_y=-0.04773083711889546,
        o_z=-0.9979587596901639,
        theta=125.90843267173628,
    ),
)

async def move_to_point_b(motion: Motion):
    success = await motion.move(component_name="arm-1", destination=POINT_B)
    print(f"move to point B success: {success}")
    if not success:
        raise RuntimeError("arm-1 failed to move to point B")
async def move_to_start_pos(motion: Motion):
    success = await motion.move(component_name="arm-1", destination=POINT_A)
    print(f"move to start pos success: {success}")
    if not success:
        raise RuntimeError("arm-1 failed to move to start pos")

async def connect():
    opts = RobotClient.Options.with_api_key(
        api_key=os.environ['VIAM_API_KEY'],
        api_key_id=os.environ['VIAM_API_KEY_ID']
    )
    # A flaky connection makes the safety-session heartbeats miss, which expires
    # the session and rejects the next arm command with SESSION_EXPIRED. Disabling
    # sessions stops that from killing our commands. NOTE: this also turns off the
    # safety feature that auto-stops the arm if this client dies — fine for dev/
    # testing, but re-enable (remove this line) for unattended operation.
    opts.disable_sessions = True

    return await RobotClient.at_address('robot15-main.ag9khwy6jn.viam.cloud', opts)

async def discover(
    machine,
    arm,
    point_b_joint_values=None,  # unused now; kept so existing callers still work
    camera_name="cam-1",
    tilt_joint=None,            # default: the second-to-last joint
    tilt_min=-35.0,
    tilt_max=35.0,
):
    """Scan for the object by tilting a single joint through its range while
    polling the segmenter. Every other joint stays put, so the search perimeter is
    limited to that one arc. The sweep is one continuous move; we stop the instant
    an object is detected and return its pose (in the camera frame).
    """
    start_values = list((await arm.get_joint_positions()).values)

    # default to the second-to-last joint (e.g. the wrist tilt on a 6-DOF arm)
    if tilt_joint is None:
        tilt_joint = len(start_values) - 2

    # move to the start of the sweep, fully settled (single move in flight)
    sweep_values = list(start_values)
    sweep_values[tilt_joint] = tilt_min
    await arm.move_to_joint_positions(JointPositions(values=sweep_values))

    # sweep to the far end as one continuous move, polling concurrently
    sweep_values[tilt_joint] = tilt_max
    move_task = asyncio.create_task(
        arm.move_to_joint_positions(JointPositions(values=sweep_values))
    )

    while not move_task.done():
        target = await detection(machine, camera_name)
        if target is None:
            # nothing seen yet — don't hammer the connection with a transform
            await asyncio.sleep(0.2)
            continue

        in_world = await machine.transform_pose(target, "world")
        if in_world is not None:
            pos = await arm.get_joint_positions()
            print(f"object found at tilt={pos.values[tilt_joint]:.1f}")
            await arm.stop()
            # cancel the in-flight sweep and retire it cleanly so it doesn't
            # surface later as an orphaned "task exception never retrieved"
            move_task.cancel()
            try:
                await move_task
            except (asyncio.CancelledError, Exception):
                pass
            return in_world

    await move_task
    return None

async def detection(machine, camera_name="cam-1", segmenter_name="segmenter-1",
                    target_label="red"):
        segmenter = VisionClient.from_robot(machine, segmenter_name)

        # The segmenter returns detected objects already localized in 3D. Each
        # object carries a bounding geometry (the "boundaries" of the box) with a
        # center + dimensions, expressed in the CAMERA frame.
        objects = await segmenter.get_object_point_clouds(camera_name)

        if not objects:
            return None

        # Log every segment's label + center so we can see exactly what the
        # segmenter is producing (this is what tells us why nothing matched).
        for i, obj in enumerate(objects):
            g = obj.geometries.geometries[0]
            c = g.center
            print(
                f"  segment[{i}] label={g.label!r} "
                f"center(cam mm) x={c.x:.1f} y={c.y:.1f} z={c.z:.1f}"
            )

        # Pick the target. If target_label is set, match it case-insensitively;
        # otherwise just take the first object.
        chosen = None
        for obj in objects:
            g = obj.geometries.geometries[0]
            label = (g.label or "").lower()
            if not target_label or target_label.lower() in label:
                chosen = g
                break

        if chosen is None:
            print(f"  (no segment label contained {target_label!r})")
            return None

        c = chosen.center
        print(f"Found target '{chosen.label}' at x={c.x:.1f}, y={c.y:.1f}, z={c.z:.1f}")
        return PoseInFrame(
            reference_frame=camera_name,
            pose=Pose(
                x=c.x,
                y=c.y,
                z=c.z,
                o_x=0.0,
                o_y=0.0,
                o_z=-1.0,  # approach straight down (must be non-zero)
                theta=0.0,
            ),
        )

async def main():
    async with await connect() as machine:
        print('Resources:')
        print(machine.resource_names)

        motion = Motion.from_robot(machine, "builtin")
        arm_1 = Arm.from_robot(machine, "arm-1")
        gripper_1 = Gripper.from_robot(machine, "gripper-1")

        # (1) start from the elevated viewing pose so the camera sees the workspace,
        # and open the gripper before we go looking.
        await move_to_start_pos(motion)
        await gripper_1.open()

        # scan for the object (tilts the second-to-last joint until it's seen)
        in_world = await discover(machine, arm_1)
        if in_world is None:
            print("no object found")
            await machine.close()
            return

        # (2) re-detect while the arm is stationary for a cleaner reading; the
        # sweep reading was taken while the camera was moving.
        await asyncio.sleep(0.5)  # let the arm settle
        fresh = await detection(machine, "cam-1")
        if fresh is not None:
            in_world = await machine.transform_pose(fresh, "world")

        p = in_world.pose
        print(f"object at world x={p.x:.1f}, y={p.y:.1f}, z={p.z:.1f}")

        # (3) grasp pose: object's POSITION from vision, but a known-good top-down
        # ORIENTATION (reuse POINT_B's, which already held the object reliably).
        grab_pose = PoseInFrame(
            reference_frame="world",
            pose=Pose(
                x=p.x, y=p.y, z=p.z,
                o_x=POINT_B.pose.o_x,
                o_y=POINT_B.pose.o_y,
                o_z=POINT_B.pose.o_z,
                theta=POINT_B.pose.theta,
            ),
        )

        # (4) hover above the object, then descend straight down onto it.
        pre_grasp = PoseInFrame(
            reference_frame="world",
            pose=Pose(
                x=p.x, y=p.y, z=p.z + 100,  # 100 mm above
                o_x=POINT_B.pose.o_x,
                o_y=POINT_B.pose.o_y,
                o_z=POINT_B.pose.o_z,
                theta=POINT_B.pose.theta,
            ),
        )

        print("moving to pre-grasp (hover)...")
        await motion.move(component_name="gripper-1", destination=pre_grasp)
        print("descending onto object...")
        await motion.move(component_name="gripper-1", destination=grab_pose)

        # (5) close and verify the grab actually caught something.
        grabbed = await gripper_1.grab()
        print(f"holding object: {grabbed}")

        # carry it to the drop-off (point B)
        # await move_to_point_b(motion)
        # await gripper_1.open()

        await machine.close()

if __name__ == '__main__':
    asyncio.run(main())