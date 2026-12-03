"""Create the image generator's materials in /Game/AzosIG/Materials (no binary assets in git).

Run by ig/unreal/setup.ps1 through the editor's Python commandlet:
    UnrealEditor-Cmd.exe AzosIG.uproject -run=pythonscript -script=<abs path>/generate_assets.py
Every material is rebuilt from scratch each run. A material that fails is reported and skipped;
the C++ code then uses its stand-in (AzosAssets.h). Python 3.9 syntax.
"""
import unreal

ROOT = "/Game/AzosIG/Materials"
MEL = unreal.MaterialEditingLibrary
ASSET_TOOLS = unreal.AssetToolsHelpers.get_asset_tools()
EAL = unreal.EditorAssetLibrary

# Look of the effects (dimensionless unless stated)
WET_DARKEN = 0.4            # wet paint and ground lose 40 % of their albedo
WET_ROUGHNESS = 0.1         # and become glossy
GLASS_OPACITY = 0.3
GLASS_ROUGHNESS = 0.05
DISC_OPACITY = 0.12         # default; the C++ sets 0.10..0.16 with rotor speed
DISC_HUB_EDGE = 0.06        # blades start at 6 % of the radius
DISC_EDGE_SHARPNESS = 20.0
DISC_TIP_WEIGHT = 0.4       # the disc is denser towards the tips
RAIN_OPACITY = 0.25
DUST_OPACITY = 0.6
DUST_FADE_CM = 200.0        # soft intersection with the ground
HAZE_STRENGTH = 0.006       # screen-space offset at full engine power
HAZE_WAVES = 40.0           # ripples across the quad
HAZE_SPEED = 2.0            # ripples per second
WET_UP_START = 0.6          # surfaces whose normal is above this z get wet
WET_UP_RAMP = 2.5
SCREEN_BASE = (0.004, 0.004, 0.005)  # a dark display behind its cover glass
SCREEN_ROUGHNESS = 0.12             # the cover glass: a faint, slightly soft reflection of the cabin
SCREEN_SPECULAR = 0.15              # F0 about 1 %: an anti-glare coated display

GRID = 220                   # node spacing in the material graph (editor only)
WHITE_TEXTURE = "/Engine/EngineResources/WhiteSquareTexture"  # BaseTexture when a material has none
BLACK_TEXTURE = "/Engine/EngineResources/Black"                # Display before the first picture


def enum_value(enum_type, *names):
    """First enum member that exists in this engine version (names change between releases)."""
    for name in names:
        if hasattr(enum_type, name):
            return getattr(enum_type, name)
    raise AttributeError("%s has none of %s" % (enum_type.__name__, ", ".join(names)))


def new_material(name):
    path = ROOT + "/" + name
    if EAL.does_asset_exist(path):
        EAL.delete_asset(path)
    material = ASSET_TOOLS.create_asset(name, ROOT, unreal.Material, unreal.MaterialFactoryNew())
    if material is None:
        raise RuntimeError("cannot create " + path)
    return material


class Graph(object):
    """Small helper over MaterialEditingLibrary: nodes are laid out left to right."""

    def __init__(self, material):
        self.m = material
        self.n = 0

    def node(self, cls, **props):
        self.n += 1
        e = MEL.create_material_expression(self.m, cls, -GRID * (1 + self.n // 6), GRID * (self.n % 6))
        for key, value in props.items():
            e.set_editor_property(key, value)
        return e

    def scalar(self, name, value):
        return self.node(unreal.MaterialExpressionScalarParameter, parameter_name=name, default_value=value)

    def vector(self, name, rgb):
        return self.node(unreal.MaterialExpressionVectorParameter, parameter_name=name,
                         default_value=unreal.LinearColor(rgb[0], rgb[1], rgb[2], 1.0))

    def const(self, value):
        return self.node(unreal.MaterialExpressionConstant, r=value)

    def color(self, rgb):
        return self.node(unreal.MaterialExpressionConstant3Vector, constant=unreal.LinearColor(rgb[0], rgb[1], rgb[2], 1.0))

    def op(self, cls, a, b, a_out="", b_out="", **props):
        e = self.node(cls, **props)
        self.link(a, e, "A", a_out)
        self.link(b, e, "B", b_out)
        return e

    def mul(self, a, b, **kw):
        return self.op(unreal.MaterialExpressionMultiply, a, b, **kw)

    def add(self, a, b, **kw):
        return self.op(unreal.MaterialExpressionAdd, a, b, **kw)

    def sub(self, a, b, **kw):
        return self.op(unreal.MaterialExpressionSubtract, a, b, **kw)

    def one(self, cls, x, x_out="", **props):
        e = self.node(cls, **props)
        self.link(x, e, "", x_out)
        return e

    def lerp(self, a, b, alpha):
        e = self.node(unreal.MaterialExpressionLinearInterpolate)
        self.link(a, e, "A")
        self.link(b, e, "B")
        self.link(alpha, e, "Alpha")
        return e

    def link(self, src, dst, dst_in, src_out=""):
        if not MEL.connect_material_expressions(src, src_out, dst, dst_in):
            raise RuntimeError("cannot connect %s.%s -> %s.%s" % (src.get_name(), src_out, dst.get_name(), dst_in))

    def out(self, src, prop, src_out=""):
        if not MEL.connect_material_property(src, src_out, prop):
            raise RuntimeError("cannot connect %s to %s" % (src.get_name(), prop))

    def uv_radius(self):
        """2 x distance from UV (0.5, 0.5): 0 at the centre, 1 at the rim of a disc or quad."""
        uv = self.node(unreal.MaterialExpressionTextureCoordinate)
        centred = self.sub(uv, self.node(unreal.MaterialExpressionConstant2Vector, r=0.5, g=0.5))
        length = self.one(unreal.MaterialExpressionLength, centred)
        return self.mul(length, self.const(2.0))


def set_props(material, **props):
    for key, value in props.items():
        material.set_editor_property(key, value)


def translucent(material, lit=True):
    set_props(material, blend_mode=unreal.BlendMode.BLEND_TRANSLUCENT, two_sided=True)
    if not lit:
        material.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)


def build_paint(m):
    g = Graph(m)
    set_props(m, used_with_instanced_static_meshes=True)
    color = g.vector("Color", (0.5, 0.5, 0.5))
    rough = g.scalar("Roughness", 0.45)
    metal = g.scalar("Metallic", 0.0)
    wet = g.scalar("Wetness", 0.0)
    keep = g.one(unreal.MaterialExpressionOneMinus, g.mul(wet, g.const(WET_DARKEN)))
    g.out(g.mul(color, keep), unreal.MaterialProperty.MP_BASE_COLOR)
    g.out(g.lerp(rough, g.const(WET_ROUGHNESS), wet), unreal.MaterialProperty.MP_ROUGHNESS)
    g.out(metal, unreal.MaterialProperty.MP_METALLIC)


def build_glass(m):
    g = Graph(m)
    translucent(m)
    m.set_editor_property("translucency_lighting_mode", enum_value(
        unreal.TranslucencyLightingMode, "TLM_SURFACE_PER_PIXEL_LIGHTING", "TLM_SURFACE"))
    g.out(g.color((0.02, 0.03, 0.035)), unreal.MaterialProperty.MP_BASE_COLOR)
    g.out(g.const(GLASS_ROUGHNESS), unreal.MaterialProperty.MP_ROUGHNESS)
    g.out(g.const(1.0), unreal.MaterialProperty.MP_SPECULAR)
    g.out(g.const(GLASS_OPACITY), unreal.MaterialProperty.MP_OPACITY)


def build_emissive(m):
    g = Graph(m)
    m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    g.out(g.mul(g.vector("Color", (1.0, 1.0, 1.0)), g.scalar("Intensity", 10.0)), unreal.MaterialProperty.MP_EMISSIVE_COLOR)


def build_overlay(m):
    """Lines drawn into the scene as a display draws them (the FMS route): unlit, not fogged (a
    translucent material that skips the fog and the aerial perspective, so that a line far away
    keeps its colour), and divided by the eye adaptation, so that they look the same on the screen
    by day and by night (Color x Intensity is the value shown before the tone mapper)."""
    g = Graph(m)
    m.set_editor_property("shading_model", unreal.MaterialShadingModel.MSM_UNLIT)
    m.set_editor_property("blend_mode", unreal.BlendMode.BLEND_TRANSLUCENT)
    m.set_editor_property("use_translucency_vertex_fog", False)
    shown = g.mul(g.vector("Color", (1.0, 1.0, 1.0)), g.scalar("Intensity", 1.0))
    exposure = g.node(unreal.MaterialExpressionEyeAdaptation)
    g.out(g.op(unreal.MaterialExpressionDivide, shown, exposure), unreal.MaterialProperty.MP_EMISSIVE_COLOR)


def build_rotor_disc(m):
    g = Graph(m)
    translucent(m)
    r = g.uv_radius()
    inner = g.one(unreal.MaterialExpressionSaturate, g.mul(g.sub(r, g.const(DISC_HUB_EDGE)), g.const(DISC_EDGE_SHARPNESS)))
    outer = g.one(unreal.MaterialExpressionSaturate, g.mul(g.sub(g.const(1.0), r), g.const(DISC_EDGE_SHARPNESS)))
    tip = g.add(g.const(1.0 - DISC_TIP_WEIGHT), g.mul(r, g.const(DISC_TIP_WEIGHT)))
    alpha = g.mul(g.mul(g.mul(inner, outer), tip), g.scalar("Opacity", DISC_OPACITY))
    g.out(g.color((0.04, 0.04, 0.04)), unreal.MaterialProperty.MP_BASE_COLOR)
    g.out(alpha, unreal.MaterialProperty.MP_OPACITY)


def build_rain(m):
    g = Graph(m)
    translucent(m)
    set_props(m, used_with_instanced_static_meshes=True)
    g.out(g.color((0.7, 0.72, 0.75)), unreal.MaterialProperty.MP_BASE_COLOR)
    g.out(g.const(RAIN_OPACITY), unreal.MaterialProperty.MP_OPACITY)


def build_dust(m):
    g = Graph(m)
    translucent(m)
    set_props(m, used_with_instanced_static_meshes=True)
    fade = g.node(unreal.MaterialExpressionPerInstanceCustomData, data_index=0)
    soft = g.one(unreal.MaterialExpressionSaturate, g.sub(g.const(1.0), g.uv_radius()))
    alpha = g.mul(g.mul(g.mul(soft, soft), fade), g.const(DUST_OPACITY))
    depth = g.node(unreal.MaterialExpressionDepthFade, fade_distance_default=DUST_FADE_CM)
    g.link(alpha, depth, "Opacity")
    g.out(g.color((0.45, 0.38, 0.28)), unreal.MaterialProperty.MP_BASE_COLOR)
    g.out(depth, unreal.MaterialProperty.MP_OPACITY)


def build_heat_haze(m):
    g = Graph(m)
    translucent(m, lit=False)
    set_props(m, used_with_instanced_static_meshes=True)
    m.set_editor_property("refraction_method", enum_value(unreal.RefractionMode, "RM_2D_OFFSET", "RM_2DOFFSET", "RM_PIXEL_NORMAL_OFFSET"))
    power = g.node(unreal.MaterialExpressionPerInstanceCustomData, data_index=0)
    soft = g.one(unreal.MaterialExpressionSaturate, g.sub(g.const(1.0), g.uv_radius()))
    uv = g.node(unreal.MaterialExpressionTextureCoordinate)
    t = g.mul(g.node(unreal.MaterialExpressionTime), g.const(HAZE_SPEED))
    u = g.one(unreal.MaterialExpressionComponentMask, uv, r=True, g=False, b=False, a=False)
    v = g.one(unreal.MaterialExpressionComponentMask, uv, r=False, g=True, b=False, a=False)
    wave_u = g.one(unreal.MaterialExpressionSine, g.add(g.mul(v, g.const(HAZE_WAVES)), t))
    wave_v = g.one(unreal.MaterialExpressionSine, g.sub(g.mul(u, g.const(HAZE_WAVES * 0.8)), t))
    offset = g.op(unreal.MaterialExpressionAppendVector, wave_u, wave_v)
    strength = g.mul(g.mul(soft, power), g.const(HAZE_STRENGTH))
    g.out(g.mul(offset, strength), unreal.MaterialProperty.MP_REFRACTION)
    g.out(g.const(0.0), unreal.MaterialProperty.MP_OPACITY)
    g.out(g.color((0.0, 0.0, 0.0)), unreal.MaterialProperty.MP_EMISSIVE_COLOR)


def build_wet_ground(m):
    g = Graph(m)
    set_props(m, material_domain=unreal.MaterialDomain.MD_POST_PROCESS,
              blendable_location=enum_value(unreal.BlendableLocation, "BL_SCENE_COLOR_BEFORE_DOF", "BL_BEFORE_TONEMAPPING"))
    scene = g.node(unreal.MaterialExpressionSceneTexture,
                   scene_texture_id=enum_value(unreal.SceneTextureId, "PPI_POST_PROCESS_INPUT0"))
    normal = g.node(unreal.MaterialExpressionSceneTexture,
                    scene_texture_id=enum_value(unreal.SceneTextureId, "PPI_WORLD_NORMAL"))
    nz = g.one(unreal.MaterialExpressionComponentMask, normal, "Color", r=False, g=False, b=True, a=False)
    up = g.one(unreal.MaterialExpressionSaturate, g.mul(g.sub(nz, g.const(WET_UP_START)), g.const(WET_UP_RAMP)))
    wet = g.mul(up, g.scalar("Wetness", 0.0))
    keep = g.one(unreal.MaterialExpressionOneMinus, g.mul(wet, g.const(WET_DARKEN)))
    rgb = g.one(unreal.MaterialExpressionComponentMask, scene, "Color", r=True, g=True, b=True, a=False)
    g.out(g.mul(rgb, keep), unreal.MaterialProperty.MP_EMISSIVE_COLOR)


def model_surface(g, wet=True):
    """The glTF helicopter's metallic-roughness surface (AAzosHelicopter sets the parameters from
    each glTF material): base colour = Color x BaseTexture x vertex colour; Glow > 0 makes it
    self-lit (KHR_materials_unlit, light bulbs, displays: emissive = colour x Glow, no diffuse).
    Returns the opacity (texture alpha x Color alpha)."""
    color = g.vector("Color", (1.0, 1.0, 1.0))
    tex = g.node(unreal.MaterialExpressionTextureSampleParameter2D, parameter_name="BaseTexture",
                 texture=unreal.load_asset(WHITE_TEXTURE), sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR)
    vertex = g.node(unreal.MaterialExpressionVertexColor)
    rgb = g.mul(g.mul(color, tex), vertex)
    glow = g.scalar("Glow", 0.0)
    lit = g.one(unreal.MaterialExpressionOneMinus, g.one(unreal.MaterialExpressionSaturate, glow))
    base = g.mul(rgb, lit)
    rough = g.scalar("Roughness", 0.5)
    if wet:
        wetness = g.scalar("Wetness", 0.0)
        base = g.mul(base, g.one(unreal.MaterialExpressionOneMinus, g.mul(wetness, g.const(WET_DARKEN))))
        rough = g.lerp(rough, g.const(WET_ROUGHNESS), wetness)
    g.out(base, unreal.MaterialProperty.MP_BASE_COLOR)
    g.out(rough, unreal.MaterialProperty.MP_ROUGHNESS)
    g.out(g.scalar("Metallic", 0.0), unreal.MaterialProperty.MP_METALLIC)
    g.out(g.mul(rgb, glow), unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    return g.mul(tex, color, a_out="A", b_out="A")


def build_model(m):
    model_surface(Graph(m))


def build_model_two_sided(m):
    set_props(m, two_sided=True)
    model_surface(Graph(m))


def build_model_masked(m):
    set_props(m, blend_mode=unreal.BlendMode.BLEND_MASKED, opacity_mask_clip_value=0.5)
    g = Graph(m)
    g.out(model_surface(g), unreal.MaterialProperty.MP_OPACITY_MASK)


def build_model_glass(m):
    translucent(m)
    m.set_editor_property("translucency_lighting_mode", enum_value(
        unreal.TranslucencyLightingMode, "TLM_SURFACE_PER_PIXEL_LIGHTING", "TLM_SURFACE"))
    g = Graph(m)
    g.out(model_surface(g, wet=False), unreal.MaterialProperty.MP_OPACITY)


def build_screen(m):
    """A live cockpit display (AzosCockpitDisplays): emissive = Display x Brightness (cd/m2, the
    C++ sets 0 for a dark screen) under a glossy, nearly black cover glass."""
    g = Graph(m)
    picture = g.node(unreal.MaterialExpressionTextureSampleParameter2D, parameter_name="Display",
                     texture=unreal.load_asset(BLACK_TEXTURE), sampler_type=unreal.MaterialSamplerType.SAMPLERTYPE_COLOR)
    g.out(g.color(SCREEN_BASE), unreal.MaterialProperty.MP_BASE_COLOR)
    g.out(g.const(SCREEN_ROUGHNESS), unreal.MaterialProperty.MP_ROUGHNESS)
    g.out(g.const(SCREEN_SPECULAR), unreal.MaterialProperty.MP_SPECULAR)
    g.out(g.mul(picture, g.scalar("Brightness", 0.0)), unreal.MaterialProperty.MP_EMISSIVE_COLOR)


MATERIALS = [
    ("M_AzosModel", build_model),
    ("M_AzosModelTwoSided", build_model_two_sided),
    ("M_AzosModelMasked", build_model_masked),
    ("M_AzosModelGlass", build_model_glass),
    ("M_AzosScreen", build_screen),
    ("M_AzosPaint", build_paint),
    ("M_AzosGlass", build_glass),
    ("M_AzosEmissive", build_emissive),
    ("M_AzosOverlay", build_overlay),
    ("M_AzosRotorDisc", build_rotor_disc),
    ("M_AzosRain", build_rain),
    ("M_AzosDust", build_dust),
    ("M_AzosHeatHaze", build_heat_haze),
    ("M_AzosWetGround", build_wet_ground),
]


def main():
    if not EAL.does_directory_exist(ROOT):
        EAL.make_directory(ROOT)
    made = []
    failed = []
    for name, build in MATERIALS:
        try:
            material = new_material(name)
            build(material)
            MEL.layout_material_expressions(material)
            MEL.recompile_material(material)
            if not EAL.save_loaded_asset(material, False):
                raise RuntimeError("cannot save")
            made.append(name)
        except Exception as exc:  # report and keep going: the C++ has stand-ins
            failed.append(name)
            unreal.log_error("AZOS generate_assets: %s failed: %s" % (name, exc))
    unreal.log("AZOS generate_assets: made %d of %d materials: %s" % (len(made), len(MATERIALS), ", ".join(made)))
    if failed:
        unreal.log_error("AZOS generate_assets: FAILED: %s" % ", ".join(failed))


main()
