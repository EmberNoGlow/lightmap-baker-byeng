#!/usr/bin/env python3
"""
MIT License

Copyright (c) 2026 EmberNoGlow
(see LICENSE file)

Lightmap baker with C acceleration via ctypes.
Usage:
  1. Compile:
    - Windows:
        gcc -shared -fPIC -O3 -o lightmap_baker.dll native/lightmap_baker.c -lm
    - Linux:
        gcc -shared -fPIC -O3 -o lightmap_baker.so native/lightmap_baker.c -lm
  2. Example command (PowerShell):
    python main.py `
                --input meshes/lvl.obj `
                --out_dir out `
                --size 512 `
                --shadow_samples 16 `
                --light_radius 0.2 `
                --light "point,0,5,0,1,1,1,40" `
                --dilation 2
"""

import argparse
import os
import sys
import ctypes
import numpy as np
from PIL import Image


class Vec3(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_float),
        ("y", ctypes.c_float),
        ("z", ctypes.c_float),
    ]


class Light(ctypes.Structure):
    _fields_ = [
        ("pos", Vec3),
        ("dir", Vec3),
        ("color", Vec3),
        ("intensity", ctypes.c_float),
        ("type", ctypes.c_int),
    ]


# Load C library
def load_c_library():
    lib_name = "lightmap_baker"

    if sys.platform.startswith("win"):
        ex = "dll"
    elif sys.platform.startswith("linux"):
        ex = "so"
    elif sys.platform == "darwin":
        ex = "dylib"

    path = f"./{lib_name}.{ex}"

    if os.path.exists(path):
        return ctypes.CDLL(path)

    raise RuntimeError(
        f"Could not find compiled {lib_name} library. Run: gcc -shared -fPIC -O3 -o {lib_name}.{ex} native/{lib_name}.c -lm"
    )


class LightmapBaker:
    def __init__(self):
        self.lib = load_c_library()

        # Define C function signature
        self.lib.bake_lightmap.argtypes = [
            ctypes.c_char_p,            # obj_path
            np.ctypeslib.ndpointer(     # out_image
                    ctypes.c_float, 
                    ndim=1, 
                    flags="C_CONTIGUOUS"
                ),
            ctypes.c_int,               # size
            ctypes.c_int,               # shadow_samples
            ctypes.c_float,             # light_radius
            ctypes.POINTER(Light),      # Lights
            ctypes.c_int,               # light_count
            ctypes.c_int,               #dilation_iterations
        ]
        self.lib.bake_lightmap.restype = None

    def bake(self, obj_path, size=512, shadow_samples=4, light_radius=0.1, lights=None, dilation_iterations = 2):
        """Bake lightmap using C library."""
        # Create lights if None
        if lights is None:
            lights = [
                Light(
                    pos=Vec3(2.0, 4.0, 2.0),
                    dir=Vec3(0.0, -1.0, 0.0),
                    color=Vec3(1.0, 1.0, 1.0),
                    intensity=10.0,
                    type=0,
                ),
                Light(
                    pos=Vec3(0.0, 0.0, 0.0),
                    dir=Vec3(-1.0, -1.0, -1.0),
                    color=Vec3(1.0, 0.95, 0.8),
                    intensity=1.0,
                    type=1,
                ),
            ]

        # Convert to C array
        LightArray = Light * len(lights)
        light_array = LightArray(*lights)

        obj_path_bytes = obj_path.encode("utf-8")

        # Allocate output buffer (size x size x 3 floats)
        out_image = np.zeros((size * size * 3,), dtype=np.float32)

        print(
            f"Calling C bake function ({size}x{size}, {shadow_samples} shadow samples, light radius = {light_radius})..."
        )
        self.lib.bake_lightmap(
            obj_path_bytes,
            out_image,
            size,
            shadow_samples,
            light_radius,
            light_array,
            len(lights),
            dilation_iterations,
        )

        # Reshape to (height, width, 3)
        lightmap = out_image.reshape((size, size, 3))
        lightmap = np.clip(lightmap, 0.0, 1.0)

        # Convert to uint8
        lightmap_uint8 = (lightmap * 255).astype(np.uint8)

        return lightmap_uint8


def bake(obj_path, out_dir, size=512, shadow_samples=16, light_radius=0.1, lights=None, dilation_iterations=2):
    """Main bake function."""
    os.makedirs(out_dir, exist_ok=True)

    if not os.path.exists(obj_path):
        raise RuntimeError(f"Input OBJ not found: {obj_path}")

    baker = LightmapBaker()
    lightmap = baker.bake(obj_path, size, shadow_samples, light_radius, lights, dilation_iterations)

    # Save image
    img = Image.fromarray(lightmap)
    img = img.transpose(Image.FLIP_TOP_BOTTOM)
    out_img_path = os.path.join(out_dir, "lightmap.png")
    img.save(out_img_path)
    print(f"Saved: {out_img_path}")

    return out_img_path


def parse_light(s):
    parts = s.split(",")

    kind = parts[0].lower()

    if kind == "point":
        if len(parts) != 8:
            raise ValueError("Point light format: point,x,y,z,r,g,b,intensity")

        x, y, z = map(float, parts[1:4])
        r, g, b = map(float, parts[4:7])
        intensity = float(parts[7])

        return Light(
            pos=Vec3(x, y, z),
            dir=Vec3(0, 0, 0),
            color=Vec3(r, g, b),
            intensity=intensity,
            type=0,
        )

    elif kind == "directional":
        if len(parts) != 8:
            raise ValueError("Directional format: directional,dx,dy,dz,r,g,b,intensity")

        dx, dy, dz = map(float, parts[1:4])
        r, g, b = map(float, parts[4:7])
        intensity = float(parts[7])

        return Light(
            pos=Vec3(0, 0, 0),
            dir=Vec3(dx, dy, dz),
            color=Vec3(r, g, b),
            intensity=intensity,
            type=1,
        )

    else:
        raise ValueError(f"Unknown light type: {kind}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()

    # Arguments
    parser.add_argument("--input", required=True)
    parser.add_argument("--out_dir", required=True)
    parser.add_argument("--size", type=int, default=512)
    parser.add_argument("--shadow_samples", type=int, default=4)
    parser.add_argument("--light_radius", type=float, default=0.1)
    parser.add_argument(
        "--light",
        action="append",
        default=None,
        help=(
            "Light definition:\n"
            "point,x,y,z,r,g,b,intensity\n"
            "directional,dx,dy,dz,r,g,b,intensity"
        ),
    )
    parser.add_argument("--dilation", type=int, default=2)

    # Parsings
    args = parser.parse_args()
    if args.light is not None:
        lights = [parse_light(s) for s in args.light]
    else:
        lights = None

    # Call main function
    bake(
        args.input,
        args.out_dir,
        size=args.size,
        shadow_samples=args.shadow_samples,
        light_radius=args.light_radius,
        lights=lights,
        dilation_iterations=args.dilation,
    )
