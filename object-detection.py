import asyncio
import os

from dotenv import load_dotenv
from viam.robot.client import RobotClient
from viam.services.vision import VisionClient

load_dotenv()

CAMERA_NAME = "cam-1"
SEGMENTER_NAME = "segmenter-1"


async def connect():
    opts = RobotClient.Options.with_api_key(
        api_key=os.environ['VIAM_API_KEY'],
        api_key_id=os.environ['VIAM_API_KEY_ID']
    )

    return await RobotClient.at_address('robot15-main.ag9khwy6jn.viam.cloud', opts)


async def main():
    async with await connect() as machine:
        segmenter = VisionClient.from_robot(machine, SEGMENTER_NAME)

        # The segmenter returns detected objects already localized in 3D. Each
        # object carries a bounding geometry (the "boundaries" of the box) with a
        # center + dimensions, expressed in the CAMERA frame.
        objects = await segmenter.get_object_point_clouds(CAMERA_NAME)

        if not objects:
            print("No objects detected. Make sure the camera is pointed at the box.")
            return

        print(f"Detected {len(objects)} object(s):\n")

        for i, obj in enumerate(objects):
            g = obj.geometries.geometries[0]  # bounding geometry of the segment
            c = g.center

            # Report the box's size (its boundaries) from the bounding geometry.
            shape = g.WhichOneof("geometry_type")
            if shape == "box":
                d = g.box.dims_mm
                size = f"box dims (mm): x={d.x:.1f}, y={d.y:.1f}, z={d.z:.1f}"
            elif shape == "sphere":
                size = f"sphere radius (mm): {g.sphere.radius_mm:.1f}"
            else:
                size = f"geometry type: {shape}"

            label = g.label or f"object-{i}"
            print(f"[{label}]")
            print(f"  {size}")
            print(
                f"  center in camera frame (mm): "
                f"x={c.x:.1f}, y={c.y:.1f}, z={c.z:.1f}\n"
            )

        await machine.close()


if __name__ == '__main__':
    asyncio.run(main())
