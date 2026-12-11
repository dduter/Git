"""Draw contamination on the object's own material (Isaac Sim only).

The albedo texture of each contaminated GeomSubset's material is replaced,
in the session layer, by an omni.ui DynamicTextureProvider (dynamic://name).
Every update a Warp kernel composes, per display pixel,

    albedo = C * Dirty + (1 - C) * Clean      (linear colour, then sRGB)

with C bilinearly sampled from the contamination map (u wraps for a
cylinder side), and uploads the result from the GPU as RGBA8_SRGB, so the
colours match the original texture (checked: mean difference 1.3/255).
Roughness, metallic and normal maps of the material stay untouched.

A class heat-map mode draws the five contamination classes instead.
restore() puts the original texture back.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

CLASS_COLORS = ((.20, .70, .30), (.95, .85, .15), (1., .55, .10), (.90, .20, .10), (.55, .05, .45))


def find_albedo_input(material):
    """The UsdShade.Input holding the base-colour texture file of a material:
    UsdPreviewSurface.diffuseColor <- UsdUVTexture.file, or OmniPBR diffuse_texture."""
    from pxr import UsdShade
    surface = material.ComputeSurfaceSource('')[0] or material.ComputeSurfaceSource('mdl')[0]
    if not surface:
        raise ValueError(f'{material.GetPath()}: no surface shader')
    diffuse = surface.GetInput('diffuseColor')
    if diffuse and diffuse.HasConnectedSource():
        source = diffuse.GetConnectedSource()[0]
        texture = UsdShade.Shader(source.GetPrim())
        if texture and texture.GetInput('file'):
            return texture.GetInput('file')
    for name in ('diffuse_texture', 'base_color_texture'):
        found = surface.GetInput(name)
        if found:
            return found
    raise ValueError(f'{material.GetPath()}: no albedo texture input found')


def _load_rgb(path, shape):
    from PIL import Image
    height, width = shape
    image = Image.open(path).convert('RGB').resize((width, height), Image.BILINEAR)
    return np.asarray(image, dtype=np.float32) / 255.


def srgb_to_linear(c):
    c = np.asarray(c, dtype=np.float32)
    return np.where(c <= .04045, c / 12.92, ((c + .055) / 1.055) ** 2.4).astype(np.float32)


class _Kernels:
    compose = None
    grime = None
    scatter = None

    @classmethod
    def build(cls, wp):
        if cls.compose is not None:
            return cls

        @wp.func
        def encode(c: float):
            c = wp.clamp(c, 0.0, 1.0)
            if c <= 0.0031308:
                return c * 12.92
            return 1.055 * wp.pow(c, 1.0 / 2.4) - 0.055

        @wp.func
        def sample(mask: wp.array2d(dtype=float), x: float, y: float, wrap_u: int):
            h = mask.shape[0]
            w = mask.shape[1]
            fx = x - 0.5
            fy = y - 0.5
            x0 = int(wp.floor(fx))
            y0 = int(wp.floor(fy))
            tx = fx - float(x0)
            ty = fy - float(y0)
            y0c = wp.clamp(y0, 0, h - 1)
            y1c = wp.clamp(y0 + 1, 0, h - 1)
            x1 = x0 + 1
            if wrap_u != 0:
                x0 = ((x0 % w) + w) % w
                x1 = ((x1 % w) + w) % w
            else:
                x0 = wp.clamp(x0, 0, w - 1)
                x1 = wp.clamp(x1, 0, w - 1)
            top = mask[y0c, x0] * (1.0 - tx) + mask[y0c, x1] * tx
            bottom = mask[y1c, x0] * (1.0 - tx) + mask[y1c, x1] * tx
            return top * (1.0 - ty) + bottom * ty

        @wp.kernel
        def compose(mask: wp.array2d(dtype=float), clean: wp.array2d(dtype=wp.vec3),
                    dirty: wp.array2d(dtype=wp.vec3), wrap_u: int, mode: int,
                    bounds: wp.array(dtype=float), colors: wp.array(dtype=wp.vec3),
                    out: wp.array3d(dtype=wp.uint8)):
            y, x = wp.tid()
            h = clean.shape[0]
            w = clean.shape[1]
            mx = (float(x) + 0.5) * float(mask.shape[1]) / float(w)
            my = (float(y) + 0.5) * float(mask.shape[0]) / float(h)
            c = wp.clamp(sample(mask, mx, my, wrap_u), 0.0, 1.0)
            base = clean[y, x]
            color = c * dirty[y, x] + (1.0 - c) * base
            if mode == 1:
                k = int(0)
                for j in range(bounds.shape[0] - 1):
                    if c > bounds[j]:
                        k = j + 1
                gray = 0.2126 * base[0] + 0.7152 * base[1] + 0.0722 * base[2]
                g = wp.vec3(gray, gray, gray)
                color = g
                if k > 0:
                    color = 0.25 * g + 0.75 * colors[k]
            out[y, x, 0] = wp.uint8(int(encode(color[0]) * 255.0 + 0.5))
            out[y, x, 1] = wp.uint8(int(encode(color[1]) * 255.0 + 0.5))
            out[y, x, 2] = wp.uint8(int(encode(color[2]) * 255.0 + 0.5))
            out[y, x, 3] = wp.uint8(255)

        @wp.kernel
        def scatter(fill: wp.array2d(dtype=int), values: wp.array(dtype=float), mask: wp.array2d(dtype=float)):
            y, x = wp.tid()
            k = fill[y, x]
            if k >= 0:
                mask[y, x] = values[k]
            else:
                mask[y, x] = 0.0

        @wp.kernel
        def grime(clean: wp.array2d(dtype=wp.vec3), seed: int, scale: float, aspect: float,
                  dark: wp.vec3, light: wp.vec3, darken: float, opacity: float,
                  out: wp.array2d(dtype=wp.vec3)):
            y, x = wp.tid()
            h = clean.shape[0]
            w = clean.shape[1]
            u = (float(x) + 0.5) / float(w) * aspect
            v = (float(y) + 0.5) / float(h)
            state = wp.rand_init(seed)
            n1 = 0.0
            n2 = 0.0
            amplitude = 0.5
            frequency = scale
            for octave in range(5):
                n1 += amplitude * wp.noise(state, wp.vec2(u * frequency, v * frequency))
                n2 += amplitude * wp.noise(state, wp.vec2(u * frequency * 2.3 + 17.0, v * frequency * 2.3 + 5.0))
                amplitude *= 0.5
                frequency *= 2.0
            n1 = wp.clamp(0.5 + n1, 0.0, 1.0)
            n2 = wp.clamp(0.5 + n2, 0.0, 1.0)
            sludge = (1.0 - n1) * dark + n1 * light
            stained = clean[y, x] * darken
            a = wp.clamp(opacity * (0.55 + 0.45 * n2), 0.0, 1.0)
            out[y, x] = (1.0 - a) * stained + a * sludge

        cls.compose, cls.grime, cls.scatter = compose, grime, scatter
        return cls


class ContaminationRenderer:
    """Dynamic albedo for the contaminated subsets of one object.

    subsets: {subset: subset prim path (GeomSubset with a material binding)}
    display: {subset: (H, W)} texture size on screen (independent of the map)
    """

    def __init__(self, stage, name, subsets, display=None, wrap=None, dirty=None, mode='blend', device='cuda:0'):
        import omni.ui as ui
        import warp as wp
        from pxr import Sdf, UsdShade
        wp.init()
        self.wp, self.stage, self.device = wp, stage, device
        self.kernels = _Kernels.build(wp)
        self.mode = mode
        dirty = dict(dirty or {})
        self.layers = {}
        session = stage.GetSessionLayer()
        for subset, prim_path in subsets.items():
            prim = stage.GetPrimAtPath(prim_path)
            material = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
            if not material:
                raise ValueError(f'{prim_path}: no bound material')
            file_input = find_albedo_input(material)
            original = file_input.Get()
            source = original.resolvedPath or original.path
            if not source or not Path(source).exists():
                raise FileNotFoundError(f'{prim_path}: albedo texture {original} not found')
            shape = tuple((display or {}).get(subset, (1024, 1024)))
            clean = srgb_to_linear(_load_rgb(source, shape))
            clean_gpu = wp.array(clean, dtype=wp.vec3, device=device)
            dirty_gpu = wp.empty(shape, dtype=wp.vec3, device=device)
            wp.launch(self.kernels.grime, dim=shape, device=device, inputs=[
                clean_gpu, int(dirty.get('seed', 7)) + len(self.layers), float(dirty.get('scale', 6.)),
                float(shape[1]) / float(shape[0]),
                wp.vec3(*srgb_to_linear(dirty.get('dark', (.16, .12, .07)))),
                wp.vec3(*srgb_to_linear(dirty.get('light', (.42, .36, .20)))),
                float(dirty.get('darken', .45)), float(dirty.get('opacity', .75)), dirty_gpu])
            provider_name = f'decon_{name}_{subset}'.replace('/', '_')
            provider = ui.DynamicTextureProvider(provider_name)
            self.layers[subset] = dict(
                prim_path=prim_path, input=file_input, original=original, provider=provider, name=provider_name,
                clean=clean_gpu, dirty=dirty_gpu, out=wp.empty((shape[0], shape[1], 4), dtype=wp.uint8, device=device),
                mask=None, shape=shape, wrap_u=int(bool((wrap or {}).get(subset, (False, False))[0])), version=None,
                source=str(source))
            with_session = Sdf.AssetPath(f'dynamic://{provider_name}')
            from pxr import Usd
            with Usd.EditContext(stage, session):
                file_input.Set(with_session)
        self.colors = None
        self.bounds = None
        self.uploads = 0

    def set_mode(self, mode):
        if mode not in ('blend', 'classes'):
            raise ValueError("mode must be 'blend' or 'classes'")
        self.mode = mode
        for layer in self.layers.values():
            layer['version'] = None

    def update(self, maps, classifier, force=False):
        """Compose and upload the subsets whose map changed; True if any was uploaded."""
        from omni.gpu_foundation_factory import TextureFormat
        wp = self.wp
        if self.bounds is None:
            self.bounds = wp.array(np.asarray(classifier.bounds, dtype=np.float32), dtype=float, device=self.device)
            count = len(classifier.bounds)
            if count == len(CLASS_COLORS):
                colors = np.array(CLASS_COLORS, dtype=np.float32)
            else:   # other class counts: green -> yellow -> red -> purple ramp
                ramp = np.array(CLASS_COLORS, dtype=np.float32)
                position = np.linspace(0, len(ramp) - 1, count)
                colors = np.array([np.interp(position, np.arange(len(ramp)), ramp[:, i]) for i in range(3)]).T
            self.colors = wp.array(srgb_to_linear(colors), dtype=wp.vec3, device=self.device)
        uploaded = False
        for subset, layer in self.layers.items():
            surface = maps[subset]
            if not force and layer['version'] == surface.version:
                continue
            if layer['mask'] is None:
                # Texel index per map pixel incl. the gutter around UV islands (no seams).
                layer['fill'] = wp.array(surface.atlas.fill.astype(np.int32), dtype=int, device=self.device)
                layer['mask'] = wp.zeros(surface.atlas.shape, dtype=float, device=self.device)
                layer['values'] = wp.zeros(surface.atlas.count, dtype=float, device=self.device)
            layer['values'].assign(surface.c.astype(np.float32))
            wp.launch(self.kernels.scatter, dim=surface.atlas.shape, device=self.device,
                      inputs=[layer['fill'], layer['values'], layer['mask']])
            shape = layer['shape']
            wp.launch(self.kernels.compose, dim=shape, device=self.device, inputs=[
                layer['mask'], layer['clean'], layer['dirty'], layer['wrap_u'], 1 if self.mode == 'classes' else 0,
                self.bounds, self.colors, layer['out']])
            wp.synchronize_device(self.device)
            layer['provider'].set_bytes_data_from_gpu(layer['out'].ptr, [shape[1], shape[0]],
                                                      format=TextureFormat.RGBA8_SRGB)
            layer['version'] = surface.version
            uploaded = True
            self.uploads += 1
        return uploaded

    def save(self, directory, prefix):
        """Write the composed textures as PNG (for reports)."""
        from PIL import Image
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        paths = []
        for subset, layer in self.layers.items():
            path = directory / f'{prefix}_{subset}.png'
            Image.fromarray(layer['out'].numpy()).save(path)
            paths.append(str(path))
        return paths

    def restore(self):
        from pxr import Usd
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for layer in self.layers.values():
                layer['input'].Set(layer['original'])
